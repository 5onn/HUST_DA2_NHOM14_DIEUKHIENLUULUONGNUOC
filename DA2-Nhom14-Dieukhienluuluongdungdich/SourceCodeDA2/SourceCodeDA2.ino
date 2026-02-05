// ================= 1. CẤU HÌNH BLYNK & WIFI =================
#define BLYNK_TEMPLATE_ID "TMPL6NCGknRei"
#define BLYNK_TEMPLATE_NAME "BLYNK WATER CONTROL"
#define BLYNK_AUTH_TOKEN "z_ZdS7YWhthtqHD5vTRWyoo_s6kxsRA2"

#include <WiFi.h>
#include <BlynkSimpleEsp32.h>
#include <HTTPClient.h>

char auth[] = "z_ZdS7YWhthtqHD5vTRWyoo_s6kxsRA2";
char ssid[] = "Trà Xanh Không Độ";  // <--- ĐIỀN WIFI
char pass[] = "suonsaochuangot";     // <--- ĐIỀN PASS

const char* GScriptId = "AKfycbwAhwYpUh-UbTH4qXdZZwHd8kIRUJwnMn-feTAS43A-nUI5PDBQi-czKPwHTkAOiyjwkw";

// ================= 2. CODE GỐC (GIỮ NGUYÊN) =================
#include <Arduino.h>
#include "driver/pcnt.h"
#include "esp_timer.h"

// ===== PINS (your wiring) =====
static const int FLOW_PIN  = 34;   // SEN OUT (3.3V)
static const int IN1_PIN   = 25;   // DRV8833 AIN1
static const int IN2_PIN   = 26;   // DRV8833 AIN2
static const int SLEEP_PIN = 27;   // DRV8833 nSLEEP (pulldown 10k -> GND)

// ===== Calibration =====
static float pulses_per_ml = 17.0f;     // <<< CHANGE after calibration

// ===== PWM (LEDC) =====
static const uint32_t PWM_FREQ = 20000;
static const uint8_t  PWM_RES  = 10;        // 0..1023
static const int      PWM_MAX  = (1 << PWM_RES) - 1;

static const int      KICK_DUTY = 900;       // start immediately
static const uint32_t KICK_MS   = 1200;
static const int      MIN_DUTY  = 260;       // floor to overcome stiction

// ===== Control tick =====
static const float  DT   = 0.1f;             // 100ms
static const int    TICK_US = 100000;

// ===== PID gains =====
static float Kp = 90.0f;     // <<< tune
static float Ki = 20.0f;     // <<< tune
static float Kd =  0.0f;

static const float I_CLAMP = 600.0f;
static const float FLOW_ALPHA = 0.70f;

// Feedforward to avoid waiting for integrator
static const float FF_GAIN = 210.0f;         // duty per (ml/s)
static const float FF_BIAS = 180.0f;         // base duty

// Spike reject (e.g., blowing into sensor)
static const float MAX_FLOW_VALID = 25.0f;   // ml/s

// ===== Dosing ramp =====
static const float RAMP_ML = 15.0f;
static const float MIN_FLOW_END = 0.30f;
static const int   PWM_CAP_MIN  = 220;

// ===== State =====
static bool driverAwake   = false;
static bool pidEnabled    = false;
static bool dosingActive  = false;
static bool dirForward    = true;

// printing/session gating
static bool sessionRunning = false;       // TRUE only after ON/DOSE, FALSE after OFF
static int64_t sessionStartPulses = 0;    // offset so V resets each ON

static float setpoint_flow = 2.0f;        // ml/s
static float flow_filt = 0.0f;

static float pid_i = 0.0f;
static float pid_prev_err = 0.0f;

static int lastDuty = 0;
static uint32_t kickUntilMs = 0;

// Pulses accumulation
static volatile uint32_t pulses_tick = 0;     // pulses during last 100ms
static volatile bool newTick = false;

static volatile uint32_t pulses_1s = 0;       // pulses during last 1s
static volatile bool new1s = false;

static int64_t absPulses = 0;                 // total pulses since boot (monotonic)

// Dose bookkeeping (delta volume stop)
static float doseTargetMl = 0.0f;
static float doseStartVolMl = 0.0f;

// Sync
static portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;

// --- BIẾN BỔ SUNG CHO BLYNK (Added) ---
int controlMode = 1;     // 1:Manual, 2:Vol, 3:Time
float targetVol = 0.0;
float targetTime = 0.0;
unsigned long sessionStartTimeMs = 0; // Để tính thời gian chạy

// ===== PCNT =====
static const pcnt_unit_t PCNT_UNIT = PCNT_UNIT_0;
static const pcnt_channel_t PCNT_CH = PCNT_CHANNEL_0;

static void pcntSetup() {
  pinMode(FLOW_PIN, INPUT);

  pcnt_config_t pc = {};
  pc.pulse_gpio_num = FLOW_PIN;
  pc.ctrl_gpio_num  = PCNT_PIN_NOT_USED;
  pc.unit           = PCNT_UNIT;
  pc.channel        = PCNT_CH;

  // Count FALLING edges by default (idle HIGH -> pulse LOW)
  pc.pos_mode = PCNT_COUNT_DIS;
  pc.neg_mode = PCNT_COUNT_INC;

  pc.lctrl_mode = PCNT_MODE_KEEP;
  pc.hctrl_mode = PCNT_MODE_KEEP;
  pc.counter_h_lim = 32767;
  pc.counter_l_lim = 0;

  pcnt_unit_config(&pc);

  pcnt_set_filter_value(PCNT_UNIT, 200); // ~2.5us
  pcnt_filter_enable(PCNT_UNIT);

  pcnt_counter_clear(PCNT_UNIT);
  pcnt_counter_resume(PCNT_UNIT);
}

// ===== PWM helpers =====
static const int PWM_CH_FWD = 0;
static const int PWM_CH_REV = 1;

static inline void pwmAttach(int pin, int ch) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttachChannel((uint8_t)pin, PWM_FREQ, PWM_RES, (uint8_t)ch);
#else
  ledcSetup(ch, PWM_FREQ, PWM_RES);
  ledcAttachPin(pin, ch);
#endif
}

static inline void pwmWriteCh(int ch, int duty) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWriteChannel((uint8_t)ch, (uint32_t)duty);
#else
  ledcWrite(ch, duty);
#endif
}

static inline void driverWake(bool wake) {
  driverAwake = wake;
  digitalWrite(SLEEP_PIN, wake ? HIGH : LOW);
  if (wake) delayMicroseconds(300);
}

static inline void motorApplyPWM(int duty) {
  duty = constrain(duty, 0, PWM_MAX);
  if (!driverAwake || duty == 0) {
    pwmWriteCh(PWM_CH_FWD, 0);
    pwmWriteCh(PWM_CH_REV, 0);
    return;
  }
  if (dirForward) {
    pwmWriteCh(PWM_CH_REV, 0);
    pwmWriteCh(PWM_CH_FWD, duty);
  } else {
    pwmWriteCh(PWM_CH_FWD, 0);
    pwmWriteCh(PWM_CH_REV, duty);
  }
}

static inline void pidReset() {
  pid_i = 0.0f;
  pid_prev_err = 0.0f;
  flow_filt = 0.0f;
  lastDuty = 0;
}

static inline float volFromPulses(int64_t p) {
  if (pulses_per_ml <= 0.0f) return 0.0f;
  return (float)p / pulses_per_ml;
}

static inline float sessionVolMl() {
  portENTER_CRITICAL(&mux);
  int64_t p = absPulses - sessionStartPulses;
  portEXIT_CRITICAL(&mux);
  if (p < 0) p = 0;
  return volFromPulses(p);
}

// --- HÀM GỬI GOOGLE SHEET (Added) ---
void logToGoogleSheet(float flow, float vol, float timeSec) {
  if (WiFi.status() == WL_CONNECTED) {
    HTTPClient http;
    String url = "https://script.google.com/macros/s/" + String(GScriptId) + "/exec?";
    url += "flow=" + String(flow, 1);
    url += "&vol=" + String(vol, 1);
    url += "&time=" + String(timeSec, 1);
    
    http.setTimeout(2500); 
    http.begin(url.c_str());
    http.setFollowRedirects(HTTPC_STRICT_FOLLOW_REDIRECTS);
    http.GET();
    http.end();
    Serial.println(" [Log Sheet Sent]");
  }
}

// --- SỬA HÀM STOP ĐỂ GHI LOG (Modified) ---
static inline void stopStandby() {
  // Lấy dữ liệu trước khi reset
  float finalVol = sessionVolMl();
  float finalTime = 0; 
  if (sessionStartTimeMs > 0) finalTime = (millis() - sessionStartTimeMs) / 1000.0;

  // Nếu đang chạy mà dừng -> Ghi log
  if (sessionRunning) {
     logToGoogleSheet(setpoint_flow, finalVol, finalTime);
     Blynk.virtualWrite(V0, 1); // Đồng bộ nút App về STOP
  }

  pidEnabled = false;
  dosingActive = false;
  sessionRunning = false;      // <<< stop printing too
  motorApplyPWM(0);
  driverWake(false);
}

// ===== Tick callback: 100ms =====
static void tick_cb(void*) {
  static uint8_t n = 0;
  static uint32_t sum1s = 0;

  pcnt_counter_pause(PCNT_UNIT);
  int16_t c = 0;
  pcnt_get_counter_value(PCNT_UNIT, &c);
  pcnt_counter_clear(PCNT_UNIT);
  pcnt_counter_resume(PCNT_UNIT);

  uint32_t p = (c < 0) ? 0 : (uint32_t)c;

  portENTER_CRITICAL(&mux);
  pulses_tick = p;
  absPulses += (int64_t)p;
  newTick = true;
  portEXIT_CRITICAL(&mux);

  sum1s += p;
  if (++n >= 10) { // 1s
    portENTER_CRITICAL(&mux);
    pulses_1s = sum1s;
    new1s = true;
    portEXIT_CRITICAL(&mux);
    n = 0;
    sum1s = 0;
  }
}

// ===== PID compute (FF + anti-windup) =====
static int pidCompute(float sp, float meas, int outCap) {
  float err = sp - meas;

  float ff = FF_BIAS + FF_GAIN * sp;
  float p = Kp * err;
  float d = (Kd > 0.0f) ? (Kd * (err - pid_prev_err) / DT) : 0.0f;

  float u_noI = ff + p + d;
  bool atHigh = (u_noI >= outCap);
  bool atLow  = (u_noI <= 0);

  if (!((atHigh && err > 0) || (atLow && err < 0))) {
    pid_i += Ki * err * DT;
    pid_i = constrain(pid_i, -I_CLAMP, I_CLAMP);
  }

  float u = u_noI + pid_i;
  pid_prev_err = err;

  if (u < 0) u = 0;
  if (u > outCap) u = (float)outCap;

  int duty = (int)lroundf(u);

  // floor for stiction (only if cap isn't lower near end)
  if (duty > 0 && outCap >= MIN_DUTY) duty = max(duty, MIN_DUTY);
  return duty;
}

// ===== Serial commands =====
static char rx[80];
static uint8_t rxLen = 0;

static void replyOK(const char* s){ Serial.print("OK "); Serial.println(s); }
static void replyERR(const char* s){ Serial.print("ERR "); Serial.println(s); }

static void startNewSessionIfON() {
  // V resets each ON by offsetting pulses
  portENTER_CRITICAL(&mux);
  sessionStartPulses = absPulses;
  portEXIT_CRITICAL(&mux);
  
  sessionStartTimeMs = millis(); // Added for Time tracking
  
  // Đồng bộ nút App (Nếu đang là FWD thì gửi 2, REV thì gửi 3)
  Blynk.virtualWrite(V0, dirForward ? 2 : 3);
}

static void cmdHandle(char* line) {
  while (*line==' '||*line=='\t') line++;
  size_t n = strlen(line);
  while (n && (line[n-1]=='\r'||line[n-1]=='\n'||line[n-1]==' '||line[n-1]=='\t')) line[--n]=0;
  if (!n) return;

  char* save=nullptr;
  char* cmd=strtok_r(line," \t",&save);
  for (char* p=cmd; *p; ++p) *p = (char)toupper((unsigned char)*p);

  if (!strcmp(cmd,"ON")) {
    startNewSessionIfON();     // <<< reset V for new session
    driverWake(true);
    pidEnabled = true;
    dosingActive = false;
    sessionRunning = true;     // <<< enable printing
    pidReset();
    kickUntilMs = millis() + KICK_MS;
    replyOK("PID ON (NEW SESSION)");
    
  } else if (!strcmp(cmd,"OFF")) {
    stopStandby();
    replyOK("STOP + STANDBY");
    
  } else if (!strcmp(cmd,"SWITCH")) {
    dirForward = !dirForward;
    replyOK(dirForward ? "DIR FORWARD" : "DIR REVERSE");
    Blynk.virtualWrite(V0, dirForward ? 2 : 3); // Sync App
    
  } else if (!strcmp(cmd,"FLOW")) {
    char* v = strtok_r(nullptr," \t",&save);
    if (!v) return replyERR("Usage: FLOW <ml/s>");
    float f = strtof(v,nullptr);
    if (!(f > 0.0f)) return replyERR("FLOW must be > 0");
    setpoint_flow = f;
    replyOK("SETPOINT UPDATED");
    Blynk.virtualWrite(V4, f); // Sync App
    
  } else if (!strcmp(cmd,"DOSE")) {
    char* v = strtok_r(nullptr," \t",&save);
    if (!v) return replyERR("Usage: DOSE <ml>");
    float ml = strtof(v,nullptr);
    if (!(ml > 0.0f)) return replyERR("DOSE must be > 0");

    // DOSE uses delta V within CURRENT session (which resets on ON)
    doseTargetMl = ml;
    doseStartVolMl = sessionVolMl();
    dosingActive = true;
    controlMode = 2; // Auto switch to Vol mode for display

    driverWake(true);
    pidEnabled = true;
    sessionRunning = true;     // <<< enable printing
    pidReset();
    kickUntilMs = millis() + KICK_MS;
    startNewSessionIfON();     // Sync App state
    replyOK("DOSE START");
    
  } else if (!strcmp(cmd,"STATUS")) {
    Serial.print("SP="); Serial.print(setpoint_flow,2); Serial.print(" ml/s | ");
    Serial.print("dir="); Serial.print(dirForward?"FWD":"REV"); Serial.print(" | ");
    Serial.print("awake="); Serial.print(driverAwake?1:0);
    Serial.print(" pid="); Serial.print(pidEnabled?1:0);
    Serial.print(" dose="); Serial.print(dosingActive?1:0);
    Serial.print(" running="); Serial.println(sessionRunning?1:0);
    Serial.print("V_session="); Serial.print(sessionVolMl(),2); Serial.println(" ml");
  } else {
    replyERR("Unknown cmd (ON/OFF/SWITCH/FLOW/DOSE/STATUS)");
  }
}

static void serialPoll() {
  while (Serial.available()) {
    char c=(char)Serial.read();
    if (c=='\n' || c=='\r') {
      if (rxLen) { rx[rxLen]=0; cmdHandle(rx); rxLen=0; }
    } else if (rxLen < sizeof(rx)-1) {
      rx[rxLen++] = c;
    }
  }
}

// ================= BLYNK CALLBACKS (ADDED) =================
// V0: Segmented Switch (1:STOP, 2:FWD, 3:REV)
BLYNK_WRITE(V0) { 
  int req = param.asInt();
  
  // --- TRƯỜNG HỢP 1: BẤM STOP ---
  if (req == 1) { 
    // Nếu đang chạy thì Dừng và Ghi log (Hàm stopStandby đã có sẵn log)
    if (sessionRunning) stopStandby();
  } 
  
  // --- TRƯỜNG HỢP 2: BẤM CHẠY (FWD hoặc REV) ---
  else {
    // [QUAN TRỌNG] Nếu máy ĐANG CHẠY mà bạn bấm đổi chiều:
    // Phải ghi lại dữ liệu của chiều cũ trước khi reset!
    if (sessionRunning) {
       // 1. Tính toán số liệu phiên cũ
       float oldVol = sessionVolMl();
       float oldTime = 0;
       if (sessionStartTimeMs > 0) oldTime = (millis() - sessionStartTimeMs) / 1000.0;
       
       // 2. Gửi lên Google Sheet ngay lập tức
       // (Lưu ý: Bơm có thể khựng lại 1 xíu để gửi dữ liệu)
       logToGoogleSheet(setpoint_flow, oldVol, oldTime);
    }
    
    // 3. Cập nhật chiều quay mới (2=FWD, 3=REV)
    dirForward = (req == 2); 
    
    // 4. Reset bộ đếm để bắt đầu tính cho phiên mới (từ 0)
    // (Thay thế cho startNewSessionIfON để đảm bảo đúng trình tự)
    portENTER_CRITICAL(&mux);
    sessionStartPulses = absPulses;
    portEXIT_CRITICAL(&mux);
    sessionStartTimeMs = millis();
    
    // 5. Kích hoạt động cơ chạy tiếp
    driverWake(true);
    pidEnabled = true;
    dosingActive = false; // Chuyển về chế độ Manual
    sessionRunning = true;
    pidReset();
    kickUntilMs = millis() + KICK_MS;
  }
}
BLYNK_WRITE(V1) { controlMode = param.asInt(); }
BLYNK_WRITE(V2) { // Auto Start Vol
  targetVol = param.asFloat();
  if(controlMode==2 && targetVol>0) {
     doseTargetMl = targetVol;
     doseStartVolMl = sessionVolMl(); // = 0 vì mới reset
     dosingActive = true;
     // Start
     dirForward = true;
     startNewSessionIfON();
     driverWake(true); pidEnabled = true; sessionRunning = true; pidReset(); kickUntilMs = millis() + KICK_MS;
  }
}
BLYNK_WRITE(V3) { // Auto Start Time
  targetTime = param.asFloat();
  if(controlMode==3 && targetTime>0) {
     // Start Manual logic but watch time in loop
     dosingActive = false;
     dirForward = true;
     startNewSessionIfON();
     driverWake(true); pidEnabled = true; sessionRunning = true; pidReset(); kickUntilMs = millis() + KICK_MS;
  }
}
BLYNK_WRITE(V4) { float sp = param.asFloat(); if(sp>0) setpoint_flow = sp; }
BLYNK_WRITE(V6) { 
  String c=param.asStr(); 
  if(c.startsWith("p=")) Kp=c.substring(2).toFloat();
  if(c.startsWith("i=")) Ki=c.substring(2).toFloat();
}

// ================= SETUP & LOOP =================

void setup() {
  Serial.begin(115200);

  pinMode(SLEEP_PIN, OUTPUT);
  digitalWrite(SLEEP_PIN, LOW); // standby at power-up

  pwmAttach(IN1_PIN, PWM_CH_FWD);
  pwmAttach(IN2_PIN, PWM_CH_REV);
  motorApplyPWM(0);

  pcntSetup();
  
  // -- BLYNK START --
  Blynk.begin(BLYNK_AUTH_TOKEN, ssid, pass);

  // 100ms tick
  esp_timer_handle_t t;
  esp_timer_create_args_t a = {};
  a.callback = &tick_cb;
  a.dispatch_method = ESP_TIMER_TASK;
  a.name = "tick100ms";
  esp_timer_create(&a, &t);
  esp_timer_start_periodic(t, TICK_US);

  Serial.println("SYSTEM READY (BLYNK + SERIAL)");
}

void loop() {
  Blynk.run();
  serialPoll(); // Kiểm tra lệnh từ máy tính

  // --- A. KICK START (Khởi động dòng lớn) ---
  if (pidEnabled && driverAwake && (int32_t)(millis() - kickUntilMs) < 0) {
    motorApplyPWM(KICK_DUTY);
  }

  // --- B. XỬ LÝ PID & KIỂM TRA DỪNG (Mỗi 100ms - Tốc độ cao) ---
  uint32_t pTick = 0;
  bool gotTick = false;
  portENTER_CRITICAL(&mux);
  if (newTick) { pTick = pulses_tick; newTick = false; gotTick = true; }
  portEXIT_CRITICAL(&mux);

  if (gotTick) {
    // 1. Tính toán lưu lượng
    float flowRaw = 0.0f;
    if (pulses_per_ml > 0.0f) flowRaw = ((float)pTick / pulses_per_ml) / DT;
    if (flowRaw < 0.0f || flowRaw > MAX_FLOW_VALID) flowRaw = flow_filt; 
    if (flow_filt == 0.0f) flow_filt = flowRaw;
    flow_filt = FLOW_ALPHA * flow_filt + (1.0f - FLOW_ALPHA) * flowRaw;

    // 2. Chạy PID
    if (pidEnabled && driverAwake && (int32_t)(millis() - kickUntilMs) >= 0) {
      // Logic Ramp cũ của bạn (giữ nguyên để máy chạy mượt)
      float sp_eff = setpoint_flow;
      int outCap = PWM_MAX;
      
      if (dosingActive) {
          float vNow = sessionVolMl();
          float done = vNow - doseStartVolMl;
          float rem  = doseTargetMl - done;
          if (rem < RAMP_ML) {
            float k = constrain(rem / RAMP_ML, 0.0f, 1.0f);
            sp_eff = max(MIN_FLOW_END, setpoint_flow * k);
            outCap = max(PWM_CAP_MIN, (int)lroundf(PWM_MAX * k));
          }
      }

      int duty = pidCompute(sp_eff, flow_filt, outCap);
      if (duty < lastDuty - 250) duty = lastDuty - 250; 
      if (duty < 0) duty = 0; 
      lastDuty = duty;
      motorApplyPWM(duty);
    }
    
    // 3. [QUAN TRỌNG] KIỂM TRA DỪNG KHẨN CẤP (Mỗi 0.1 giây)
    if (sessionRunning) {
        float fastVol = sessionVolMl();
        float fastTime = (millis() - sessionStartTimeMs) / 1000.0;
        bool stopNow = false;
        
        // Mode 2: Dừng theo Volume (Kiểm tra cả biến cũ doseTargetMl và biến mới targetVol)
        if (controlMode == 2) {
             if (doseTargetMl > 0 && fastVol >= doseTargetMl) stopNow = true; // Logic cũ
             if (targetVol > 0 && fastVol >= targetVol) stopNow = true;       // Logic Blynk
        }
        
        // Mode 3: Dừng theo Time
        if (controlMode == 3 && targetTime > 0 && fastTime >= targetTime) stopNow = true;
        
        if (stopNow) {
            stopStandby(); // Cắt bơm ngay lập tức!
            Serial.println("AUTO STOP (FAST CHECK)");
        }
    }
  }

  // --- C. GỬI DỮ LIỆU LÊN BLYNK (Mỗi 1 giây) ---
  uint32_t p1s = 0;
  bool got1s = false;
  portENTER_CRITICAL(&mux);
  if (new1s) { p1s = pulses_1s; new1s = false; got1s = true; }
  portEXIT_CRITICAL(&mux);

  if (got1s && sessionRunning) {
    float freq = (float)p1s;
    float flow = (pulses_per_ml > 0.0f) ? (freq / pulses_per_ml)  : 0.0f;
    float vol  = sessionVolMl();
    float timeSec = (millis() - sessionStartTimeMs) / 1000.0; 

    Serial.print("Toc do: "); Serial.print(flow , 2);  Serial.print(" ml/s | ");
    Serial.print("Vol: "); Serial.print(vol, 2);   Serial.println(" ml");
    
    // Gửi lên Blynk
    Blynk.virtualWrite(V7, flow); 
    Blynk.virtualWrite(V8, vol);  
    Blynk.virtualWrite(V5, timeSec); 
    
    // Tính % tiến độ hiển thị
    int prog = 0;
    if (controlMode == 2 && targetVol > 0) prog = (vol / targetVol) * 100;
    else if (controlMode == 3 && targetTime > 0) prog = (timeSec / targetTime) * 100;
    Blynk.virtualWrite(V9, prog);
  }
}