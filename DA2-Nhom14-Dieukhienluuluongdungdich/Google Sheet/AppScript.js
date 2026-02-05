function doGet(e) {
  var sheet = SpreadsheetApp.getActiveSpreadsheet().getActiveSheet();
  
  // 1. Nhận dữ liệu từ ESP32
  var vol = parseFloat(e.parameter.vol);
  var setFlow = e.parameter.flow; // Cột E: Tốc độ cài đặt (ESP32 gửi lên)
  var durationSec = parseFloat(e.parameter.time);
  
  // 2. Tính toán Thời gian
  var endTime = new Date(); 
  var startTime = new Date(endTime.getTime() - (durationSec * 1000));
  
  // 3. Tính Cột F: Tốc độ trung bình thực tế (Volume / Thời gian)
  var avgFlow = 0;
  if (durationSec > 0) {
    avgFlow = vol / durationSec;
  }
  
  // 4. Định dạng ngày giờ
  var strStart = Utilities.formatDate(startTime, "Asia/Ho_Chi_Minh", "dd/MM/yyyy HH:mm:ss");
  var strEnd = Utilities.formatDate(endTime, "Asia/Ho_Chi_Minh", "dd/MM/yyyy HH:mm:ss");
  
  // 5. Ghi vào Sheet (6 Cột: A->F)
  // toFixed(2) để làm tròn số thập phân cho gọn (ví dụ: 19.54)
  sheet.appendRow([strStart, strEnd, durationSec, vol, setFlow, avgFlow.toFixed(2)]);
  
  return ContentService.createTextOutput("Success");
}