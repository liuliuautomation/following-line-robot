#include <WiFi.h>
#include <WebServer.h>
#include <Preferences.h>
#include <math.h>

// =====================================================================
//  XE DÒ LINE PID + TRÁNH VẬT CẢN - ESP32 + TB6612FNG + BFD-1000 + HC-SR04P
//  Phiên bản V3.1
//  - Lọc nhiễu cảm biến line (đọc 3 lần lấy đa số + hysteresis) cho cảm biến đặt cao ~1.5cm
//  - Siêu âm không chặn vòng PID 15ms (timeout động theo khoảng cách)
//  - Phanh chủ động (short-brake) giữa các bước né
//  - Cua 90°: đi thêm 1 nhịp để xác nhận, phân biệt cua vuông / ngã ba / ngã tư
//  - Né vật cản: nhập lại line chéo 45°, đi tới cho trục bánh chạm vạch rồi mới xoay
//  - Đang cooldown mà gặp vật cản -> phanh chờ
//  - Mất line quá 2s -> tự dừng an toàn
//  - Nút BOOT bắt cạnh nhấn
//  - Chế độ TAY có watchdog: mất Wi-Fi/nhả tay là xe dừng
// =====================================================================

// ================= CẤU HÌNH WI-FI PHÁT TỪ ESP32 =================
const char* AP_SSID = "Xe_Do_Line_ESP32";
const char* AP_PASS = "12345678";

WebServer server(80);
Preferences prefs;

// ================= KHAI BÁO CHÂN PHẦN CỨNG =================
// LƯU Ý: GPIO 12 và GPIO 5 là chân strapping của ESP32.
// Nếu bo không khởi động / không nạp được code khi đang cắm dây,
// hãy chuyển BIN2 -> GPIO 23 và S3 -> GPIO 22.

// Motor A (Trái) - TB6612FNG
const int PWMA = 25;
const int AIN1 = 26;
const int AIN2 = 27;

// Motor B (Phải) - TB6612FNG
const int PWMB = 13;
const int BIN1 = 14;
const int BIN2 = 12;

// Cảm biến dò line 5 mắt BFD-1000 (Trái -> Phải: S1 -> S5)
const int S_PINS[5] = {34, 35, 5, 18, 19};

// Cảm biến siêu âm HC-SR04P
const int TRIG_PIN = 32;
const int ECHO_PIN = 33;

// Nút BOOT (Start/Stop cứng) và LED xanh trên bo ESP32
const int BOOT_BTN = 0;
const int LED_PIN  = 2;

// ================= THÔNG SỐ CẤU HÌNH (LƯU ĐƯỢC VÀO FLASH) =================
int   baseSpeed      = 135;   // Tốc độ chạy thẳng (PWM 0 - 255)
int   turnSpeed      = 155;   // Tốc độ xoay cua gắt, tìm line & rẽ né vật cản
float kp             = 55.0f; // Hệ số P
float ki             = 0.00f; // Hệ số I
float kd             = 25.0f; // Hệ số D
int   motorTrim      = 0;     // Bù lệch tốc độ 2 bánh (-50 đến +50)

bool  lineActiveHigh = true;  // true: vạch đen = HIGH, false: vạch đen = LOW
bool  flipSensors    = false; // Đảo thứ tự S1 <-> S5 nếu lắp ngược thanh IR
bool  invertLeft     = false; // Đảo chiều Motor A (Trái)
bool  invertRight    = false; // Đảo chiều Motor B (Phải)

// Chế độ vật cản: 2 = Tự động rẽ né, 1 = Chỉ dừng chờ, 0 = Tắt
int   obsMode        = 2;
int   avoidDir       = -1;    // -1 = Né sang TRÁI, +1 = Né sang PHẢI
int   stopDistance   = 22;    // Khoảng cách phát hiện vật cản (cm)
int   avoidTurnMs    = 420;   // Thời gian xoay ~90 độ (ms)
int   avoidSideMs    = 550;   // Thời gian đi ngang thoát thân vật cản (ms)
int   avoidFwdMs     = 800;   // Thời gian đi song song vượt qua vật cản (ms)
int   avoidCrossMs   = 150;   // Đi tiếp sau khi chạm vạch để trục bánh tới vạch (ms)

// ================= MÁY TRẠNG THÁI NÉ VẬT CẢN =================
enum AvoidState {
  AVOID_IDLE = 0,
  AVOID_BRAKE,
  AVOID_TURN_1,
  AVOID_PAUSE_1,
  AVOID_GO_OUT,
  AVOID_PAUSE_2,
  AVOID_TURN_2,
  AVOID_PAUSE_3,
  AVOID_GO_PASS,
  AVOID_PAUSE_4,
  AVOID_TURN_3,
  AVOID_PAUSE_5,
  AVOID_SEEK_LINE,   // Từ đây trở xuống: tạm tắt siêu âm để IR phản hồi nhanh
  AVOID_CROSS,
  AVOID_ALIGN
};

// ================= MÁY TRẠNG THÁI CUA VUÔNG 90° =================
enum JuncState {
  J_NONE = 0,
  J_PREFWD,   // Đi thêm 1 nhịp để kiểm tra phía trước còn vạch không
  J_SPIN      // Xoay tại chỗ cho tới khi mắt giữa bắt lại vạch
};

bool isRunning  = false;
bool manualMode = false;
char manualCmd  = 'S';
unsigned long lastManualCmdTime = 0;

int   sensorVal[5] = {0, 0, 0, 0, 0};
float currentError = 0.0f;
float prevError    = 0.0f;
float integral     = 0.0f;
int   lastTurnDir  = 0;   // -1: lần cuối vạch ở Trái, +1: ở Phải
int   lastLeftPwm  = 0;
int   lastRightPwm = 0;

int  distanceCm       = 999;
int  obsConfirmCnt    = 0;
bool obstacleDetected = false;

AvoidState    avoidState         = AVOID_IDLE;
unsigned long avoidStepStart     = 0;
unsigned long avoidCooldownUntil = 0;
unsigned long lineSeenSince      = 0;

JuncState     juncState = J_NONE;
int           juncDir   = 0;
unsigned long juncStart = 0;
unsigned long lostSince = 0;

const char* stopReason = "";   // Lý do tự dừng (hiển thị lên web)

unsigned long lastControlTime = 0;
unsigned long lastSonarTime   = 0;
unsigned long lastBtnTime     = 0;
unsigned long lastSerialTime  = 0;

const unsigned long CONTROL_INTERVAL_MS = 10;   // Vòng lặp PID 100Hz
const unsigned long SONAR_INTERVAL_MS   = 50;   // Đo siêu âm mỗi 50ms
const unsigned long BRAKE_MS            = 150;  // Phanh trước khi bắt đầu né
const unsigned long STEP_PAUSE_MS       = 80;   // Phanh ngắn giữa các nhịp né
const unsigned long SEEK_TIMEOUT_MS     = 3500; // Quá 3.5s không thấy lại line -> dừng
const unsigned long LINE_CONFIRM_MS     = 6;    // Thấy vạch liên tục >= 6ms mới tin
const unsigned long JUNC_PREFWD_MS      = 70;   // Đi thêm để xác nhận cua vuông
const unsigned long JUNC_SPIN_MAX_MS    = 1500; // Xoay tìm nhánh cua tối đa
const unsigned long LOST_TIMEOUT_MS     = 2000; // Mất line quá 2s -> tự dừng
const unsigned long MANUAL_TIMEOUT_MS   = 600;  // Chế độ tay: 0.6s không nhận lệnh -> dừng
const unsigned long AVOID_COOLDOWN_MS   = 1200; // Chờ sau 1 lần né mới cho né tiếp

const int8_t SENSOR_FILTER_MAX = 4;             // Bộ lọc cảm biến line: tăng lên 6 nếu còn chập chờn

// ================= GIAO DIỆN WEB ĐIỀU KHIỂN =================
const char HTML_PAGE[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="vi">
<head>
  <meta charset="UTF-8">
  <meta name="viewport" content="width=device-width, initial-scale=1.0, user-scalable=no">
  <title>Xe Dò Line PID & Tránh Vật Cản v3</title>
  <style>
    * { box-sizing: border-box; }
    body { font-family: Arial, sans-serif; background: #0f1419; color: #eef2f6; margin: 0; padding: 10px; text-align: center; }
    .card { background: #1a222d; border: 1px solid #2b3645; border-radius: 12px; padding: 12px; max-width: 450px; margin: 0 auto 10px; }
    h2 { margin: 0 0 8px; font-size: 16px; color: #38bdf8; }
    h3 { margin: 0 0 8px; font-size: 12.5px; color: #94a3b8; text-align: left; text-transform: uppercase; letter-spacing: 0.5px; }
    .sensor-bar { display: flex; justify-content: space-between; align-items: center; gap: 8px; }
    .dots { display: flex; gap: 8px; justify-content: center; flex: 1; }
    .dot-wrap { display: flex; flex-direction: column; align-items: center; font-size: 11px; color: #94a3b8; }
    .dot { width: 22px; height: 22px; border-radius: 50%; background: #2d3748; border: 2px solid #4a5568; margin-bottom: 3px; }
    .dot.on { background: #22c55e; border-color: #bbf7d0; box-shadow: 0 0 8px #22c55e; }
    .sonar { background: #0f172a; border: 1px solid #334155; padding: 7px 9px; border-radius: 8px; font-weight: bold; min-width: 74px; font-size: 13px; }
    .sonar.warn { background: #dc2626; border-color: #fca5a5; color: #fff; }
    .tele { display: flex; justify-content: space-between; gap: 6px; margin-top: 8px; font-size: 12px; color: #94a3b8; background: #0f172a; padding: 6px 8px; border-radius: 6px; }
    .tele strong { color: #38bdf8; }
    .status-text { font-size: 12.5px; color: #e2e8f0; margin-top: 6px; padding: 6px 8px; background: #0f172a; border-radius: 6px; }
    .status-text.alert { background: #7f1d1d; color: #fecaca; }
    .row { display: flex; gap: 6px; margin-top: 7px; }
    .btn { width: 100%; padding: 11px; border: none; border-radius: 9px; font-size: 14px; font-weight: bold; cursor: pointer; touch-action: manipulation; }
    .btn-start { background: #22c55e; color: #052e16; }
    .btn-stop { background: #ef4444; color: #fff; }
    .btn-blue { background: #0284c7; color: #fff; }
    .btn-purple { background: #7c3aed; color: #fff; }
    .btn-gray { background: #334155; color: #e2e8f0; }
    .btn-amber { background: #f59e0b; color: #1c1917; }
    .btn-sm { padding: 9px 5px; font-size: 12px; }
    .slider-group { text-align: left; margin: 7px 0; }
    .slider-label { display: flex; justify-content: space-between; font-size: 12.5px; color: #cbd5e1; margin-bottom: 2px; }
    input[type=range] { width: 100%; accent-color: #38bdf8; margin: 2px 0; }
    .dpad { display: grid; grid-template-columns: repeat(3, 1fr); gap: 7px; margin-top: 9px; }
    .dpad button { padding: 14px 0; font-size: 14px; border-radius: 9px; border: none; background: #2563eb; color: #fff; font-weight: bold; user-select: none; -webkit-user-select: none; touch-action: none; }
    .dpad button:active { background: #1d4ed8; transform: scale(0.97); }
    .dpad .stop-pad { background: #dc2626; }
    .hidden { display: none; }
    .toast { font-size: 12px; color: #4ade80; min-height: 15px; margin-top: 6px; }
  </style>
</head>
<body>
  <div class="card">
    <h2>XE DÒ LINE PID &amp; TRÁNH VẬT CẢN (V3)</h2>
    <div class="sensor-bar">
      <div class="dots">
        <div class="dot-wrap"><div id="s0" class="dot"></div>S1</div>
        <div class="dot-wrap"><div id="s1" class="dot"></div>S2</div>
        <div class="dot-wrap"><div id="s2" class="dot"></div>S3</div>
        <div class="dot-wrap"><div id="s3" class="dot"></div>S4</div>
        <div class="dot-wrap"><div id="s4" class="dot"></div>S5</div>
      </div>
      <div id="sonarBox" class="sonar">-- cm</div>
    </div>
    <div class="tele">
      <span>Err: <strong id="tErr">0.0</strong></span>
      <span>PWM Trái: <strong id="tL">0</strong></span>
      <span>PWM Phải: <strong id="tR">0</strong></span>
    </div>
    <div id="statusMsg" class="status-text">Trạng thái: Đang dừng</div>
  </div>

  <div class="card">
    <button id="runBtn" class="btn btn-start" onclick="api('/toggleRun')">BẮT ĐẦU CHẠY</button>
    <div class="row">
      <button id="modeBtn" class="btn btn-blue btn-sm" onclick="api('/toggleMode')">Chế độ: TỰ ĐỘNG</button>
      <button id="obsBtn" class="btn btn-purple btn-sm" onclick="api('/toggleObs')">Vật cản: RẼ NÉ</button>
      <button id="dirBtn" class="btn btn-gray btn-sm" onclick="api('/toggleDir')">Hướng: TRÁI</button>
    </div>
    <div class="row">
      <button class="btn btn-purple btn-sm" onclick="api('/testAvoid')">TEST THỬ CHUỖI RẼ NÉ NGAY</button>
    </div>

    <div id="manualBox" class="hidden">
      <div class="dpad" oncontextmenu="return false">
        <div></div>
        <button onpointerdown="moveStart('F')" onpointerup="moveStop()" onpointerleave="moveStop()" onpointercancel="moveStop()">▲ TIẾN</button>
        <div></div>
        <button onpointerdown="moveStart('L')" onpointerup="moveStop()" onpointerleave="moveStop()" onpointercancel="moveStop()">◀ TRÁI</button>
        <button class="stop-pad" onclick="moveStop()">■ DỪNG</button>
        <button onpointerdown="moveStart('R')" onpointerup="moveStop()" onpointerleave="moveStop()" onpointercancel="moveStop()">▶ PHẢI</button>
        <div></div>
        <button onpointerdown="moveStart('B')" onpointerup="moveStop()" onpointerleave="moveStop()" onpointercancel="moveStop()">▼ LÙI</button>
        <div></div>
      </div>
    </div>
  </div>

  <div class="card">
    <h3>1. Thông số bám vạch (PID &amp; Cua gắt)</h3>
    <div class="slider-group">
      <div class="slider-label"><span>Tốc độ chạy thẳng (PWM)</span><strong id="vSpeed">135</strong></div>
      <input id="speed" type="range" min="0" max="255" value="135" oninput="syncLabel()" onchange="sendParams()">
    </div>
    <div class="slider-group">
      <div class="slider-label"><span>Tốc độ xoay cua / né vật cản (PWM)</span><strong id="vTSpd">155</strong></div>
      <input id="tSpd" type="range" min="80" max="255" step="5" value="155" oninput="syncLabel()" onchange="sendParams()">
    </div>
    <div class="slider-group">
      <div class="slider-label"><span>Kp (Độ nhạy bẻ lái)</span><strong id="vKp">55</strong></div>
      <input id="kp" type="range" min="0" max="180" step="1" value="55" oninput="syncLabel()" onchange="sendParams()">
    </div>
    <div class="slider-group">
      <div class="slider-label"><span>Ki (Tích phân bám cua)</span><strong id="vKi">0.00</strong></div>
      <input id="ki" type="range" min="0" max="2.0" step="0.05" value="0.00" oninput="syncLabel()" onchange="sendParams()">
    </div>
    <div class="slider-group">
      <div class="slider-label"><span>Kd (Giảm lắc đầu xe)</span><strong id="vKd">25</strong></div>
      <input id="kd" type="range" min="0" max="150" step="1" value="25" oninput="syncLabel()" onchange="sendParams()">
    </div>
    <div class="slider-group">
      <div class="slider-label"><span>Cân bằng 2 bánh (Trim)</span><strong id="vTrim">0</strong></div>
      <input id="trim" type="range" min="-50" max="50" value="0" oninput="syncLabel()" onchange="sendParams()">
    </div>
  </div>

  <div class="card">
    <h3>2. Thông số rẽ tránh vật cản (Theo thời gian)</h3>
    <div class="slider-group">
      <div class="slider-label"><span>Khoảng cách phát hiện (cm)</span><strong id="vDist">22</strong></div>
      <input id="dist" type="range" min="8" max="45" value="22" oninput="syncLabel()" onchange="sendParams()">
    </div>
    <div class="slider-group">
      <div class="slider-label"><span>Thời gian xoay ~90° (ms)</span><strong id="vTTurn">420</strong></div>
      <input id="tTurn" type="range" min="150" max="1200" step="10" value="420" oninput="syncLabel()" onchange="sendParams()">
    </div>
    <div class="slider-group">
      <div class="slider-label"><span>Thời gian đi ngang thoát vật (ms)</span><strong id="vTSide">550</strong></div>
      <input id="tSide" type="range" min="200" max="1500" step="20" value="550" oninput="syncLabel()" onchange="sendParams()">
    </div>
    <div class="slider-group">
      <div class="slider-label"><span>Thời gian đi song song vượt vật (ms)</span><strong id="vTFwd">800</strong></div>
      <input id="tFwd" type="range" min="200" max="2000" step="20" value="800" oninput="syncLabel()" onchange="sendParams()">
    </div>
    <div class="slider-group">
      <div class="slider-label"><span>Đi tiếp vào vạch trước khi xoay (ms)</span><strong id="vTCross">150</strong></div>
      <input id="tCross" type="range" min="0" max="500" step="10" value="150" oninput="syncLabel()" onchange="sendParams()">
    </div>
  </div>

  <div class="card">
    <h3>3. Hiệu chuẩn cảm biến, motor &amp; lưu Flash</h3>
    <div class="row">
      <button id="lineBtn" class="btn btn-gray btn-sm" onclick="api('/toggleLine')">Line: HIGH</button>
      <button id="flipBtn" class="btn btn-gray btn-sm" onclick="api('/toggleFlipS')">S1→S5: CHUẨN</button>
    </div>
    <div class="row">
      <button id="invLBtn" class="btn btn-gray btn-sm" onclick="api('/toggleInvL')">Đảo Trái: TẮT</button>
      <button id="invRBtn" class="btn btn-gray btn-sm" onclick="api('/toggleInvR')">Đảo Phải: TẮT</button>
    </div>
    <div class="row">
      <button class="btn btn-amber btn-sm" onclick="saveConfig()">LƯU CẤU HÌNH</button>
      <button class="btn btn-gray btn-sm" onclick="resetConfig()">MẶC ĐỊNH</button>
    </div>
    <div id="toast" class="toast"></div>
  </div>

  <script>
    const $ = id => document.getElementById(id);

    function syncLabel() {
      $('vSpeed').innerText  = $('speed').value;
      $('vTSpd').innerText   = $('tSpd').value;
      $('vKp').innerText     = $('kp').value;
      $('vKi').innerText     = parseFloat($('ki').value).toFixed(2);
      $('vKd').innerText     = $('kd').value;
      $('vTrim').innerText   = $('trim').value;
      $('vDist').innerText   = $('dist').value;
      $('vTTurn').innerText  = $('tTurn').value;
      $('vTSide').innerText  = $('tSide').value;
      $('vTFwd').innerText   = $('tFwd').value;
      $('vTCross').innerText = $('tCross').value;
    }

    function buildQuery() {
      return `speed=${$('speed').value}&tSpd=${$('tSpd').value}&kp=${$('kp').value}&ki=${$('ki').value}` +
             `&kd=${$('kd').value}&trim=${$('trim').value}&dist=${$('dist').value}` +
             `&tTurn=${$('tTurn').value}&tSide=${$('tSide').value}&tFwd=${$('tFwd').value}` +
             `&tCross=${$('tCross').value}`;
    }

    function sendParams() {
      return fetch('/set?' + buildQuery());
    }

    function api(url) {
      fetch(url).then(() => pollStatus());
    }

    // Chế độ tay: gửi lặp lệnh mỗi 200ms khi giữ nút (ESP32 tự dừng nếu 0.6s không nhận lệnh)
    let moveTimer = null;
    let moving = false;
    function move(dir) {
      fetch('/move?dir=' + dir).catch(() => {});
    }
    function moveStart(dir) {
      clearInterval(moveTimer);
      moving = true;
      move(dir);
      moveTimer = setInterval(() => move(dir), 200);
    }
    function moveStop() {
      clearInterval(moveTimer);
      moveTimer = null;
      if (moving) { moving = false; move('S'); }
    }

    function saveConfig() {
      sendParams().then(() => fetch('/save')).then(() => {
        $('toast').innerText = 'Đã lưu cấu hình vào bộ nhớ ESP32!';
        setTimeout(() => $('toast').innerText = '', 2500);
      });
    }

    function resetConfig() {
      fetch('/reset').then(() => {
        loadConfig();
        pollStatus();
        $('toast').innerText = 'Đã khôi phục thông số mặc định!';
        setTimeout(() => $('toast').innerText = '', 2500);
      });
    }

    function loadConfig() {
      fetch('/config').then(r => r.json()).then(c => {
        $('speed').value  = c.speed;
        $('tSpd').value   = c.tSpd;
        $('kp').value     = c.kp;
        $('ki').value     = c.ki;
        $('kd').value     = c.kd;
        $('trim').value   = c.trim;
        $('dist').value   = c.dist;
        $('tTurn').value  = c.tTurn;
        $('tSide').value  = c.tSide;
        $('tFwd').value   = c.tFwd;
        $('tCross').value = c.tCross;
        syncLabel();
      }).catch(() => {});
    }

    function pollStatus() {
      fetch('/status').then(r => r.json()).then(d => {
        let onCount = 0;
        for (let i = 0; i < 5; i++) {
          $('s' + i).className = d.s[i] ? 'dot on' : 'dot';
          if (d.s[i]) onCount++;
        }
        const sb = $('sonarBox');
        sb.innerText = d.dist >= 400 ? (d.run ? 'Trống' : '>300 cm') : d.dist + ' cm';
        sb.className = (d.obsMode > 0 && (d.obsDet || d.avoidStep > 0)) ? 'sonar warn' : 'sonar';

        $('tErr').innerText = d.err.toFixed(1);
        $('tL').innerText   = d.pwmL;
        $('tR').innerText   = d.pwmR;

        const rb = $('runBtn');
        rb.innerText = d.run ? 'DỪNG KHẨN CẤP' : 'BẮT ĐẦU CHẠY';
        rb.className = d.run ? 'btn btn-stop' : 'btn btn-start';

        const mb = $('modeBtn');
        mb.innerText = d.manual ? 'Chế độ: TAY' : 'Chế độ: TỰ ĐỘNG';
        mb.className = d.manual ? 'btn btn-amber btn-sm' : 'btn btn-blue btn-sm';
        $('manualBox').className = d.manual ? '' : 'hidden';

        const ob = $('obsBtn');
        if (d.obsMode === 2) { ob.innerText = 'Vật cản: RẼ NÉ'; ob.className = 'btn btn-purple btn-sm'; }
        else if (d.obsMode === 1) { ob.innerText = 'Vật cản: DỪNG'; ob.className = 'btn btn-blue btn-sm'; }
        else { ob.innerText = 'Vật cản: TẮT'; ob.className = 'btn btn-gray btn-sm'; }

        $('dirBtn').innerText  = d.obsDir < 0 ? 'Hướng: TRÁI' : 'Hướng: PHẢI';
        $('lineBtn').innerText = d.lineHigh ? 'Line: HIGH' : 'Line: LOW';
        $('flipBtn').innerText = d.flipS ? 'S1→S5: ĐẢO' : 'S1→S5: CHUẨN';
        $('invLBtn').innerText = d.invL ? 'Đảo Trái: BẬT' : 'Đảo Trái: TẮT';
        $('invRBtn').innerText = d.invR ? 'Đảo Phải: BẬT' : 'Đảo Phải: TẮT';

        const sm = $('statusMsg');
        if (!d.run && !d.manual && onCount === 5) {
          sm.innerText = 'CẢNH BÁO: 5/5 mắt đang sáng — nếu đang ở nền trắng, bấm đổi nút [Line: HIGH/LOW]!';
          sm.className = 'status-text alert';
        } else {
          sm.innerText = d.msg;
          sm.className = d.alert ? 'status-text alert' : 'status-text';
        }
      }).catch(() => {});
    }

    loadConfig();
    setInterval(pollStatus, 250);
    pollStatus();
  </script>
</body>
</html>
)rawliteral";

// ================= LƯU, ĐỌC & KHÔI PHỤC CẤU HÌNH FLASH =================
void setDefaultValues() {
  baseSpeed      = 135;
  turnSpeed      = 155;
  kp             = 55.0f;
  ki             = 0.00f;
  kd             = 25.0f;
  motorTrim      = 0;
  lineActiveHigh = true;
  flipSensors    = false;
  invertLeft     = false;
  invertRight    = false;

  obsMode        = 2;
  avoidDir       = -1;
  stopDistance   = 22;
  avoidTurnMs    = 420;
  avoidSideMs    = 550;
  avoidFwdMs     = 800;
  avoidCrossMs   = 150;
}

// Kẹp lại mọi giá trị để tránh dữ liệu hỏng làm xe chạy sai
void sanitizeSettings() {
  baseSpeed    = constrain(baseSpeed, 0, 255);
  turnSpeed    = constrain(turnSpeed, 80, 255);
  kp           = constrain(kp, 0.0f, 180.0f);
  ki           = constrain(ki, 0.0f, 2.0f);
  kd           = constrain(kd, 0.0f, 150.0f);
  motorTrim    = constrain(motorTrim, -50, 50);
  obsMode      = constrain(obsMode, 0, 2);
  avoidDir     = (avoidDir >= 0) ? 1 : -1;
  stopDistance = constrain(stopDistance, 8, 45);
  avoidTurnMs  = constrain(avoidTurnMs, 150, 1200);
  avoidSideMs  = constrain(avoidSideMs, 200, 1500);
  avoidFwdMs   = constrain(avoidFwdMs, 200, 2000);
  avoidCrossMs = constrain(avoidCrossMs, 0, 500);
}

void loadSettings() {
  prefs.begin("linebot_v2", false);
  baseSpeed      = prefs.getInt("speed", 135);
  turnSpeed      = prefs.getInt("tSpd", 155);
  kp             = prefs.getFloat("kp", 55.0f);
  ki             = prefs.getFloat("ki", 0.00f);
  kd             = prefs.getFloat("kd", 25.0f);
  motorTrim      = prefs.getInt("trim", 0);
  lineActiveHigh = prefs.getBool("lineH", true);
  flipSensors    = prefs.getBool("flipS", false);
  invertLeft     = prefs.getBool("invL", false);
  invertRight    = prefs.getBool("invR", false);

  obsMode        = prefs.getInt("obsMode", 2);
  avoidDir       = prefs.getInt("obsDir", -1);
  stopDistance   = prefs.getInt("dist", 22);
  avoidTurnMs    = prefs.getInt("tTurn", 420);
  avoidSideMs    = prefs.getInt("tSide", 550);
  avoidFwdMs     = prefs.getInt("tFwd", 800);
  avoidCrossMs   = prefs.getInt("tCross", 150);

  sanitizeSettings();
}

void saveSettings() {
  prefs.putInt("speed", baseSpeed);
  prefs.putInt("tSpd", turnSpeed);
  prefs.putFloat("kp", kp);
  prefs.putFloat("ki", ki);
  prefs.putFloat("kd", kd);
  prefs.putInt("trim", motorTrim);
  prefs.putBool("lineH", lineActiveHigh);
  prefs.putBool("flipS", flipSensors);
  prefs.putBool("invL", invertLeft);
  prefs.putBool("invR", invertRight);

  prefs.putInt("obsMode", obsMode);
  prefs.putInt("obsDir", avoidDir);
  prefs.putInt("dist", stopDistance);
  prefs.putInt("tTurn", avoidTurnMs);
  prefs.putInt("tSide", avoidSideMs);
  prefs.putInt("tFwd", avoidFwdMs);
  prefs.putInt("tCross", avoidCrossMs);
}

// ================= ĐIỀU KHIỂN ĐỘNG CƠ TB6612FNG =================
void setMotor(int leftSpd, int rightSpd) {
  leftSpd  = constrain(leftSpd, -255, 255);
  rightSpd = constrain(rightSpd, -255, 255);

  lastLeftPwm  = leftSpd;
  lastRightPwm = rightSpd;

  int outL = invertLeft  ? -leftSpd  : leftSpd;
  int outR = invertRight ? -rightSpd : rightSpd;

  // Motor A (Trái)
  if (outL > 0) {
    digitalWrite(AIN1, HIGH); digitalWrite(AIN2, LOW);
    analogWrite(PWMA, outL);
  } else if (outL < 0) {
    digitalWrite(AIN1, LOW); digitalWrite(AIN2, HIGH);
    analogWrite(PWMA, -outL);
  } else {
    digitalWrite(AIN1, LOW); digitalWrite(AIN2, LOW);
    analogWrite(PWMA, 0);
  }

  // Motor B (Phải)
  if (outR > 0) {
    digitalWrite(BIN1, HIGH); digitalWrite(BIN2, LOW);
    analogWrite(PWMB, outR);
  } else if (outR < 0) {
    digitalWrite(BIN1, LOW); digitalWrite(BIN2, HIGH);
    analogWrite(PWMB, -outR);
  } else {
    digitalWrite(BIN1, LOW); digitalWrite(BIN2, LOW);
    analogWrite(PWMB, 0);
  }
}

// Thả trôi (coast) - dùng khi tắt xe
void stopMotors() {
  setMotor(0, 0);
}

// Phanh chủ động (short-brake): IN1 = IN2 = HIGH -> xe dừng nhanh
void brakeMotors() {
  digitalWrite(AIN1, HIGH); digitalWrite(AIN2, HIGH); analogWrite(PWMA, 255);
  digitalWrite(BIN1, HIGH); digitalWrite(BIN2, HIGH); analogWrite(PWMB, 255);
  lastLeftPwm  = 0;
  lastRightPwm = 0;
}

// dir = -1: xoay tại chỗ sang TRÁI | dir = +1: xoay tại chỗ sang PHẢI
void turnInPlace(int dir, int spd) {
  setMotor(dir * spd, -dir * spd);
}

void driveStraight(int spd) {
  setMotor(spd + motorTrim, spd - motorTrim);
}

void resetControlState() {
  currentError       = 0.0f;
  prevError          = 0.0f;
  integral           = 0.0f;
  lastTurnDir        = 0;
  obsConfirmCnt      = 0;
  obstacleDetected   = false;
  avoidState         = AVOID_IDLE;
  avoidCooldownUntil = 0;
  lineSeenSince      = 0;
  juncState          = J_NONE;
  lostSince          = 0;
}

// Dừng tự động kèm lý do (hiển thị lên web)
void autoStop(const char* reason) {
  stopMotors();
  isRunning  = false;
  stopReason = reason;
  resetControlState();
  digitalWrite(LED_PIN, LOW);
}

// ================= ĐỌC CẢM BIẾN DÒ LINE & SIÊU ÂM =================
// Có lọc nhiễu: đọc 3 lần lấy đa số + bộ đếm trễ (hysteresis)
// -> chống chập chờn khi cảm biến đặt cao (~1.5cm), sát mép tầm đo
void readLineSensors() {
  static int8_t cnt[5] = {0, 0, 0, 0, 0};
  int activeLevel = lineActiveHigh ? HIGH : LOW;
  int activeCount = 0;

  for (int i = 0; i < 5; i++) {
    int pinIdx = flipSensors ? (4 - i) : i;

    // Đọc 3 lần liên tiếp, lấy đa số (2/3)
    int hits = 0;
    for (int k = 0; k < 3; k++) {
      if (digitalRead(S_PINS[pinIdx]) == activeLevel) hits++;
    }
    bool raw = (hits >= 2);

    // Phải thấy liên tục vài lần mới đổi trạng thái
    if (raw) { if (cnt[i] < SENSOR_FILTER_MAX) cnt[i]++; }
    else     { if (cnt[i] > 0)                 cnt[i]--; }

    if (cnt[i] >= SENSOR_FILTER_MAX - 1) sensorVal[i] = 1;   // Đủ chắc -> thấy vạch
    else if (cnt[i] <= 1)                sensorVal[i] = 0;   // Đủ chắc -> không thấy vạch
    // Ở giữa -> giữ nguyên trạng thái cũ

    if (sensorVal[i] == 1) activeCount++;
  }

  // Ghi nhớ hướng lệch cuối cùng (để xoay đúng phía khi mất line)
  if (activeCount > 0 && activeCount < 5) {
    if (sensorVal[0] == 1 && sensorVal[4] == 0)      lastTurnDir = -1;
    else if (sensorVal[4] == 1 && sensorVal[0] == 0) lastTurnDir = +1;
    else if (sensorVal[1] == 1 && sensorVal[3] == 0) lastTurnDir = -1;
    else if (sensorVal[3] == 1 && sensorVal[1] == 0) lastTurnDir = +1;
  }
}

bool hasAnyLine() {
  for (int i = 0; i < 5; i++) {
    if (sensorVal[i] == 1) return true;
  }
  return false;
}

void readUltrasonic() {
  // Tạm bỏ qua siêu âm khi đang tìm/bắt lại line để IR phản hồi tức thì
  if (avoidState >= AVOID_SEEK_LINE) return;
  if (millis() - lastSonarTime < SONAR_INTERVAL_MS) return;
  lastSonarTime = millis();

  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);

  // Đang chạy: chỉ đo tới ~2 lần khoảng cách dừng (chặn tối đa ~3-6ms)
  // Đứng yên: đo xa tới ~3m để hiển thị lên web
  int maxCm = isRunning ? max(stopDistance * 2 + 10, 60) : 300;
  unsigned long timeoutUs = (unsigned long)maxCm * 58UL;

  long duration = pulseIn(ECHO_PIN, HIGH, timeoutUs);
  distanceCm = (duration == 0) ? 999 : (int)(duration / 58);

  // Bộ đếm lọc nhiễu kiểu tăng/giảm dần
  if (distanceCm > 2 && distanceCm <= stopDistance) {
    if (obsConfirmCnt < 4) obsConfirmCnt++;
  } else if (obsConfirmCnt > 0) {
    obsConfirmCnt--;
  }

  obstacleDetected = (obsMode > 0) && (obsConfirmCnt >= 2);
}

// ================= NÚT BOOT CỨNG (START / STOP) - BẮT CẠNH NHẤN =================
void handleBootButton() {
  static int lastState = HIGH;
  int s = digitalRead(BOOT_BTN);

  if (lastState == HIGH && s == LOW && (millis() - lastBtnTime > 300)) {
    lastBtnTime = millis();
    manualMode  = false;
    isRunning   = !isRunning;
    stopReason  = "";
    resetControlState();
    if (!isRunning) stopMotors();
    digitalWrite(LED_PIN, isRunning ? HIGH : LOW);
  }
  lastState = s;
}

// ================= MÁY TRẠNG THÁI RẼ VÒNG TRÁNH VẬT CẢN =================
void startAvoidSequence() {
  avoidState     = AVOID_BRAKE;
  avoidStepStart = millis();
  integral       = 0.0f;
  prevError      = 0.0f;
  juncState      = J_NONE;
  lostSince      = 0;
  lineSeenSince  = 0;
  brakeMotors();
}

void nextAvoidStep(AvoidState next, unsigned long now) {
  avoidState     = next;
  avoidStepStart = now;
}

void runObstacleAvoidance() {
  unsigned long now     = millis();
  unsigned long elapsed = now - avoidStepStart;
  int straightSpd       = constrain(baseSpeed, 95, 180);
  int seekSpd           = constrain(baseSpeed - 20, 85, 145);

  switch (avoidState) {
    case AVOID_BRAKE:
      brakeMotors();
      if (elapsed >= BRAKE_MS) nextAvoidStep(AVOID_TURN_1, now);
      break;

    case AVOID_TURN_1:
      // Bước 1: Xoay ~90° thoát khỏi đường line theo hướng né
      turnInPlace(avoidDir, turnSpeed);
      if (elapsed >= (unsigned long)avoidTurnMs) nextAvoidStep(AVOID_PAUSE_1, now);
      break;

    case AVOID_PAUSE_1:
      brakeMotors();
      if (elapsed >= STEP_PAUSE_MS) nextAvoidStep(AVOID_GO_OUT, now);
      break;

    case AVOID_GO_OUT:
      // Bước 2: Đi thẳng ra ngoài làn vạch để tránh thân vật cản
      driveStraight(straightSpd);
      if (elapsed >= (unsigned long)avoidSideMs) nextAvoidStep(AVOID_PAUSE_2, now);
      break;

    case AVOID_PAUSE_2:
      brakeMotors();
      if (elapsed >= STEP_PAUSE_MS) nextAvoidStep(AVOID_TURN_2, now);
      break;

    case AVOID_TURN_2:
      // Bước 3: Xoay ngược lại ~90° để song song với đường line
      turnInPlace(-avoidDir, turnSpeed);
      if (elapsed >= (unsigned long)avoidTurnMs) nextAvoidStep(AVOID_PAUSE_3, now);
      break;

    case AVOID_PAUSE_3:
      brakeMotors();
      if (elapsed >= STEP_PAUSE_MS) nextAvoidStep(AVOID_GO_PASS, now);
      break;

    case AVOID_GO_PASS:
      // Bước 4: Đi thẳng vượt qua chiều dài vật cản
      driveStraight(straightSpd);
      if (elapsed >= (unsigned long)avoidFwdMs) nextAvoidStep(AVOID_PAUSE_4, now);
      break;

    case AVOID_PAUSE_4:
      brakeMotors();
      if (elapsed >= STEP_PAUSE_MS) nextAvoidStep(AVOID_TURN_3, now);
      break;

    case AVOID_TURN_3:
      // Bước 5: Chỉ xoay ~45° để nhập lại line theo đường chéo
      turnInPlace(-avoidDir, turnSpeed);
      if (elapsed >= (unsigned long)(avoidTurnMs / 2)) nextAvoidStep(AVOID_PAUSE_5, now);
      break;

    case AVOID_PAUSE_5:
      brakeMotors();
      if (elapsed >= STEP_PAUSE_MS) {
        lineSeenSince = 0;
        nextAvoidStep(AVOID_SEEK_LINE, now);
      }
      break;

    case AVOID_SEEK_LINE:
      // Bước 6: Đi chậm về phía vạch, thấy vạch liên tục >= 6ms mới tin
      driveStraight(seekSpd);
      if (hasAnyLine()) {
        if (lineSeenSince == 0) lineSeenSince = now;
        if (now - lineSeenSince >= LINE_CONFIRM_MS) nextAvoidStep(AVOID_CROSS, now);
      } else {
        lineSeenSince = 0;
        if (elapsed >= SEEK_TIMEOUT_MS) autoStop("Đã tự dừng: né xong nhưng không tìm lại được vạch");
      }
      break;

    case AVOID_CROSS:
      // Bước 7a: Đi tiếp để TRỤC BÁNH tới gần vạch
      driveStraight(seekSpd);
      if (elapsed >= (unsigned long)avoidCrossMs) {
        brakeMotors();
        nextAvoidStep(AVOID_ALIGN, now);
      }
      break;

    case AVOID_ALIGN: {
      // Bước 7b: Xoay chậm theo hướng né cho tới khi mắt giữa S3 bắt vạch
      int alignSpd = max(90, turnSpeed - 40);
      turnInPlace(avoidDir, alignSpd);
      unsigned long minAlign = (unsigned long)avoidTurnMs / 5;
      unsigned long maxAlign = (unsigned long)avoidTurnMs * 2;

      if ((elapsed >= minAlign && sensorVal[2] == 1) || elapsed >= maxAlign) {
        brakeMotors();
        avoidState         = AVOID_IDLE;
        integral           = 0.0f;
        prevError          = 0.0f;
        currentError       = 0.0f;
        obsConfirmCnt      = 0;
        obstacleDetected   = false;
        lostSince          = 0;
        avoidCooldownUntil = now + AVOID_COOLDOWN_MS;
      }
      break;
    }

    default:
      avoidState = AVOID_IDLE;
      break;
  }
}

// ================= THUẬT TOÁN DÒ LINE PID + XỬ LÝ CUA 90° =================
void runLineFollowingPID() {
  // 1. Ưu tiên tuyệt đối chuỗi né vật cản nếu đang thực hiện
  if (avoidState != AVOID_IDLE) {
    runObstacleAvoidance();
    return;
  }

  // 2. Vật cản phía trước (không kích hoạt né khi đang xoay tìm vạch)
  bool spinning = (juncState == J_SPIN) || (lostSince != 0);
  if (obstacleDetected && !spinning) {
    if (obsMode == 2 && millis() >= avoidCooldownUntil) {
      startAvoidSequence();
      return;
    }
    // Chế độ DỪNG, hoặc vừa né xong mà gặp vật tiếp -> phanh chờ
    brakeMotors();
    integral = 0.0f;
    return;
  }

  if (millis() - lastControlTime < CONTROL_INTERVAL_MS) return;
  lastControlTime = millis();

  int activeCount = 0;
  for (int i = 0; i < 5; i++) {
    if (sensorVal[i] == 1) activeCount++;
  }

  // 3a. Đang xác nhận cua vuông: đi thêm 1 nhịp rồi kiểm tra phía trước
  if (juncState == J_PREFWD) {
    driveStraight((int)(baseSpeed * 0.6f));
    if (millis() - juncStart >= JUNC_PREFWD_MS) {
      if (sensorVal[1] || sensorVal[2] || sensorVal[3]) {
        juncState = J_NONE;                        // Còn vạch phía trước -> đi thẳng
      } else {
        juncState = J_SPIN;                        // Hết vạch phía trước -> cua vuông thật
        juncStart = millis();
      }
    }
    return;
  }

  // 3b. Đang xoay vào nhánh cua vuông cho tới khi S3 bắt vạch
  if (juncState == J_SPIN) {
    turnInPlace(juncDir, turnSpeed);
    currentError = juncDir * 3.0f;
    prevError    = currentError;
    unsigned long t = millis() - juncStart;
    if (t > 60 && sensorVal[2] == 1) {
      juncState = J_NONE;
      integral  = 0.0f;
    } else if (t > JUNC_SPIN_MAX_MS) {
      juncState = J_NONE;
    }
    return;
  }

  // 3c. Phát hiện mẫu cua vuông (3 mắt cùng phía chạm vạch)
  bool sharpLeft  = sensorVal[0] && sensorVal[1] && sensorVal[2] && !sensorVal[4];
  bool sharpRight = sensorVal[4] && sensorVal[3] && sensorVal[2] && !sensorVal[0];
  if (sharpLeft || sharpRight) {
    juncDir     = sharpLeft ? -1 : +1;
    lastTurnDir = juncDir;
    juncState   = J_PREFWD;
    juncStart   = millis();
    integral    = 0.0f;
    lostSince   = 0;
    driveStraight((int)(baseSpeed * 0.6f));
    return;
  }

  // 4. Mất line -> xoay về phía cuối cùng thấy vạch, quá 2s thì tự dừng
  if (activeCount == 0) {
    integral = 0.0f;
    if (lostSince == 0) lostSince = millis();
    if (millis() - lostSince > LOST_TIMEOUT_MS) {
      autoStop("Đã tự dừng: mất vạch quá 2 giây");
      return;
    }
    if (lastTurnDir != 0) {
      currentError = lastTurnDir * 3.5f;
      turnInPlace(lastTurnDir, turnSpeed);
    } else {
      currentError = 0.0f;
      driveStraight(constrain(baseSpeed - 30, 85, 130));
    }
    prevError = currentError;
    return;
  }
  lostSince = 0;

  // 5. Ngã tư (cả 5 mắt cùng thấy vạch) -> giữ thẳng vượt qua
  if (activeCount == 5) {
    integral     = 0.0f;
    currentError = 0.0f;
    prevError    = 0.0f;
    driveStraight(baseSpeed);
    return;
  }

  // 6. PID với trọng số mở rộng cho 2 mắt ngoài cùng
  const float weights[5] = {-3.0f, -1.2f, 0.0f, 1.2f, 3.0f};
  float sumWeight = 0.0f;
  for (int i = 0; i < 5; i++) {
    if (sensorVal[i] == 1) sumWeight += weights[i];
  }

  float error = sumWeight / activeCount;
  currentError = error;

  // Khâu I kèm Anti-windup
  if (fabs(error) < 0.05f) {
    integral = 0.0f;
  } else {
    integral = constrain(integral + error, -40.0f, 40.0f);
  }

  float derivative = error - prevError;
  prevError = error;

  float turn = (kp * error) + (ki * integral) + (kd * derivative);

  // Giảm tốc độ nền khi vào cua
  int cruise = baseSpeed;
  if (fabs(error) >= 2.0f)      cruise = (int)(baseSpeed * 0.55f);
  else if (fabs(error) >= 1.0f) cruise = (int)(baseSpeed * 0.80f);

  int leftSpeed  = cruise + motorTrim + (int)turn;
  int rightSpeed = cruise - motorTrim - (int)turn;

  setMotor(leftSpeed, rightSpeed);
}

// ================= ĐIỀU KHIỂN TAY (CÓ WATCHDOG) =================
void runManualControl() {
  if (manualCmd != 'S' && millis() - lastManualCmdTime > MANUAL_TIMEOUT_MS) {
    manualCmd = 'S';
  }

  switch (manualCmd) {
    case 'F': setMotor(baseSpeed + motorTrim, baseSpeed - motorTrim); break;
    case 'B': setMotor(-(baseSpeed + motorTrim), -(baseSpeed - motorTrim)); break;
    case 'L': setMotor(-turnSpeed, turnSpeed); break;
    case 'R': setMotor(turnSpeed, -turnSpeed); break;
    default:  stopMotors(); break;
  }
}

// ================= TRẠNG THÁI HIỂN THỊ WEB & LOG SERIAL =================
String getStatusMessage() {
  if (manualMode) return "Chế độ TAY: giữ Tiến/Lùi/Trái/Phải để test 2 bánh";
  if (!isRunning) {
    if (stopReason[0] != '\0') return String(stopReason);
    return "Trạng thái: Đang dừng (An toàn)";
  }
  if (avoidState != AVOID_IDLE) {
    switch (avoidState) {
      case AVOID_BRAKE:     return "Né vật cản [0/7]: Phanh ổn định...";
      case AVOID_TURN_1:    return "Né vật cản [1/7]: Xoay thoát khỏi vạch...";
      case AVOID_PAUSE_1:
      case AVOID_GO_OUT:    return "Né vật cản [2/7]: Đi ngang tránh vật...";
      case AVOID_PAUSE_2:
      case AVOID_TURN_2:    return "Né vật cản [3/7]: Xoay song song vạch...";
      case AVOID_PAUSE_3:
      case AVOID_GO_PASS:   return "Né vật cản [4/7]: Đi thẳng vượt vật...";
      case AVOID_PAUSE_4:
      case AVOID_TURN_3:    return "Né vật cản [5/7]: Xoay chéo hướng về vạch...";
      case AVOID_PAUSE_5:
      case AVOID_SEEK_LINE: return "Né vật cản [6/7]: Đang quét tìm lại vạch...";
      case AVOID_CROSS:     return "Né vật cản [6/7]: Đi vào vạch...";
      case AVOID_ALIGN:     return "Né vật cản [7/7]: Cân thẳng lại làn...";
      default: break;
    }
  }
  if (obstacleDetected) {
    if (obsMode == 1) return "CẢNH BÁO: Dừng chờ vì có vật cản phía trước!";
    return "CẢNH BÁO: Vừa né xong lại gặp vật cản - đang phanh chờ...";
  }
  if (juncState != J_NONE) return "Đang xử lý cua vuông 90°...";
  if (lostSince != 0)      return "Mất vạch - đang xoay tìm lại...";
  return "Trạng thái: Đang tự động dò line (PID + Cua 90°)";
}

bool isAlertStatus() {
  if (manualMode) return false;
  if (!isRunning) return stopReason[0] != '\0';
  return obstacleDetected && avoidState == AVOID_IDLE;
}

void printSerialDebug() {
  if (millis() - lastSerialTime < 300) return;
  lastSerialTime = millis();
  Serial.printf("IR[%d%d%d%d%d] Err:%.1f | Dist:%dcm(cnt:%d) | PWM L:%d R:%d | Avoid:%d Junc:%d\n",
                sensorVal[0], sensorVal[1], sensorVal[2], sensorVal[3], sensorVal[4],
                currentError, distanceCm, obsConfirmCnt, lastLeftPwm, lastRightPwm,
                (int)avoidState, (int)juncState);
}

// ================= CÁC ROUTE WEB SERVER =================
void handleRoot() {
  server.send(200, "text/html; charset=utf-8", HTML_PAGE);
}

void handleConfig() {
  String json = "{";
  json += "\"speed\":"  + String(baseSpeed) + ",";
  json += "\"tSpd\":"   + String(turnSpeed) + ",";
  json += "\"kp\":"     + String(kp, 1) + ",";
  json += "\"ki\":"     + String(ki, 2) + ",";
  json += "\"kd\":"     + String(kd, 1) + ",";
  json += "\"trim\":"   + String(motorTrim) + ",";
  json += "\"dist\":"   + String(stopDistance) + ",";
  json += "\"tTurn\":"  + String(avoidTurnMs) + ",";
  json += "\"tSide\":"  + String(avoidSideMs) + ",";
  json += "\"tFwd\":"   + String(avoidFwdMs) + ",";
  json += "\"tCross\":" + String(avoidCrossMs);
  json += "}";
  server.send(200, "application/json; charset=utf-8", json);
}

void handleStatus() {
  String json;
  json.reserve(512);
  json = "{";
  json += "\"s\":[" + String(sensorVal[0]) + "," + String(sensorVal[1]) + "," +
          String(sensorVal[2]) + "," + String(sensorVal[3]) + "," + String(sensorVal[4]) + "],";
  json += "\"dist\":"      + String(distanceCm) + ",";
  json += "\"err\":"       + String(currentError, 1) + ",";
  json += "\"pwmL\":"      + String(lastLeftPwm) + ",";
  json += "\"pwmR\":"      + String(lastRightPwm) + ",";
  json += "\"run\":"       + String(isRunning ? "true" : "false") + ",";
  json += "\"manual\":"    + String(manualMode ? "true" : "false") + ",";
  json += "\"obsMode\":"   + String(obsMode) + ",";
  json += "\"obsDir\":"    + String(avoidDir) + ",";
  json += "\"obsDet\":"    + String(obstacleDetected ? "true" : "false") + ",";
  json += "\"avoidStep\":" + String((int)avoidState) + ",";
  json += "\"lineHigh\":"  + String(lineActiveHigh ? "true" : "false") + ",";
  json += "\"flipS\":"     + String(flipSensors ? "true" : "false") + ",";
  json += "\"invL\":"      + String(invertLeft ? "true" : "false") + ",";
  json += "\"invR\":"      + String(invertRight ? "true" : "false") + ",";
  json += "\"alert\":"     + String(isAlertStatus() ? "true" : "false") + ",";
  json += "\"msg\":\""     + getStatusMessage() + "\"";
  json += "}";
  server.send(200, "application/json; charset=utf-8", json);
}

void handleToggleRun() {
  manualMode = false;
  isRunning  = !isRunning;
  stopReason = "";
  resetControlState();
  if (!isRunning) stopMotors();
  digitalWrite(LED_PIN, isRunning ? HIGH : LOW);
  server.send(200, "text/plain", "OK");
}

void handleToggleMode() {
  manualMode = !manualMode;
  isRunning  = false;
  manualCmd  = 'S';
  stopReason = "";
  resetControlState();
  stopMotors();
  digitalWrite(LED_PIN, LOW);
  server.send(200, "text/plain", "OK");
}

void handleToggleObs() {
  obsMode = (obsMode == 2) ? 1 : ((obsMode == 1) ? 0 : 2);
  obsConfirmCnt    = 0;
  obstacleDetected = false;
  server.send(200, "text/plain", "OK");
}

void handleToggleDir() {
  if (avoidState == AVOID_IDLE) avoidDir = -avoidDir;
  server.send(200, "text/plain", "OK");
}

void handleTestAvoid() {
  manualMode = false;
  isRunning  = true;
  obsMode    = 2;
  stopReason = "";
  resetControlState();
  digitalWrite(LED_PIN, HIGH);
  startAvoidSequence();
  server.send(200, "text/plain", "OK");
}

void handleToggleLine() {
  lineActiveHigh = !lineActiveHigh;
  server.send(200, "text/plain", "OK");
}

void handleToggleFlipS() {
  flipSensors = !flipSensors;
  server.send(200, "text/plain", "OK");
}

void handleToggleInvL() {
  invertLeft = !invertLeft;
  server.send(200, "text/plain", "OK");
}

void handleToggleInvR() {
  invertRight = !invertRight;
  server.send(200, "text/plain", "OK");
}

void handleMove() {
  if (manualMode && server.hasArg("dir")) {
    String d = server.arg("dir");
    char c = (d.length() > 0) ? d[0] : 'S';
    manualCmd = (c == 'F' || c == 'B' || c == 'L' || c == 'R') ? c : 'S';
    lastManualCmdTime = millis();
  }
  server.send(200, "text/plain", "OK");
}

void handleSet() {
  if (server.hasArg("speed"))  baseSpeed    = server.arg("speed").toInt();
  if (server.hasArg("tSpd"))   turnSpeed    = server.arg("tSpd").toInt();
  if (server.hasArg("kp"))     kp           = server.arg("kp").toFloat();
  if (server.hasArg("ki"))     ki           = server.arg("ki").toFloat();
  if (server.hasArg("kd"))     kd           = server.arg("kd").toFloat();
  if (server.hasArg("trim"))   motorTrim    = server.arg("trim").toInt();
  if (server.hasArg("dist"))   stopDistance = server.arg("dist").toInt();
  if (server.hasArg("tTurn"))  avoidTurnMs  = server.arg("tTurn").toInt();
  if (server.hasArg("tSide"))  avoidSideMs  = server.arg("tSide").toInt();
  if (server.hasArg("tFwd"))   avoidFwdMs   = server.arg("tFwd").toInt();
  if (server.hasArg("tCross")) avoidCrossMs = server.arg("tCross").toInt();
  sanitizeSettings();
  server.send(200, "text/plain", "OK");
}

void handleSave() {
  saveSettings();
  server.send(200, "text/plain", "SAVED");
}

void handleReset() {
  setDefaultValues();
  saveSettings();
  server.send(200, "text/plain", "RESET");
}

void handleNotFound() {
  server.send(404, "text/plain", "Not found");
}

// ================= SETUP & LOOP =================
void setup() {
  Serial.begin(115200);

  pinMode(PWMA, OUTPUT); pinMode(AIN1, OUTPUT); pinMode(AIN2, OUTPUT);
  pinMode(PWMB, OUTPUT); pinMode(BIN1, OUTPUT); pinMode(BIN2, OUTPUT);
  stopMotors();

  for (int i = 0; i < 5; i++) {
    pinMode(S_PINS[i], INPUT);
  }

  pinMode(TRIG_PIN, OUTPUT);
  digitalWrite(TRIG_PIN, LOW);
  pinMode(ECHO_PIN, INPUT);
  pinMode(BOOT_BTN, INPUT_PULLUP);
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, LOW);

  loadSettings();

  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASS);
  WiFi.setSleep(false);
  Serial.print("Wi-Fi AP san sang! IP: ");
  Serial.println(WiFi.softAPIP());

  server.on("/",            handleRoot);
  server.on("/config",      handleConfig);
  server.on("/status",      handleStatus);
  server.on("/toggleRun",   handleToggleRun);
  server.on("/toggleMode",  handleToggleMode);
  server.on("/toggleObs",   handleToggleObs);
  server.on("/toggleDir",   handleToggleDir);
  server.on("/testAvoid",   handleTestAvoid);
  server.on("/toggleLine",  handleToggleLine);
  server.on("/toggleFlipS", handleToggleFlipS);
  server.on("/toggleInvL",  handleToggleInvL);
  server.on("/toggleInvR",  handleToggleInvR);
  server.on("/move",        handleMove);
  server.on("/set",         handleSet);
  server.on("/save",        handleSave);
  server.on("/reset",       handleReset);
  server.onNotFound(handleNotFound);
  server.begin();
}

void loop() {
  server.handleClient();
  handleBootButton();
  readLineSensors();     // Đọc IR (có lọc nhiễu) mỗi vòng, trước khi điều khiển
  readUltrasonic();

  if (manualMode) {
    runManualControl();
  } else if (isRunning) {
    runLineFollowingPID();
  } else {
    stopMotors();
  }

  printSerialDebug();
}
