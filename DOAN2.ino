#include <WiFi.h>
#include <WebServer.h>
#include <WebSocketMCP.h>
#include <ArduinoJson.h>
#include <DHT.h>
#include <SPI.h>
#include <MFRC522.h>
#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <RadioLib.h>
#include <ESP32Servo.h>
#include <Preferences.h>
#include "mbedtls/md.h"

// FIX QUAN TRONG: Arduino IDE tu dong quet toan bo sketch va chen prototype
// cho MOI ham co than {} len NGAY DAU FILE (sau khoi #include), bat ke ban
// da tu viet prototype o dau khac trong file hay chua. Vi ham getSession()
// tra ve "Session*", ban prototype tu dong bi chen truoc ca luc struct
// Session duoc dinh nghia -> loi "'Session' does not name a type".
// => Forward-declare struct Session (kieu chua day du) ngay tai day de
// prototype tu dong (du chen o bat ky dau) van bien dich duoc.
struct Session;

// Mac dinh Arduino-ESP32 chi cap 8KB stack cho task loop(). Cac API quan ly
// nguoi dung (JSON + String lien tuc) cong voi LoRa/WebSocketMCP/LCD chay
// song song rat de tran stack -> ESP32 tu reset -> mat toan bo session dang
// dang nhap (ke ca admin), du hanh dong khong lien quan gi den session do.
// Tang len 16KB de an toan hon. PHAI dat truoc setup()/loop().
SET_LOOP_TASK_STACK_SIZE(16 * 1024);

// ====== WIFI & TOKEN ======
const char* ssid        = "Nha Tro 158_38 LTH";
const char* password    = "158lth@@";
const char* mcpEndpoint = "wss://api.xiaozhi.me/mcp/?token=eyJhbGciOiJFUzI1NiIsInR5cCI6IkpXVCJ9.eyJ1c2VySWQiOjc1MjA1MywiYWdlbnRJZCI6MTI5MDU5NywiZW5kcG9pbnRJZCI6ImFnZW50XzEyOTA1OTciLCJwdXJwb3NlIjoibWNwLWVuZHBvaW50IiwiaWF0IjoxNzgyNTc0OTU0LCJleHAiOjE4MTQxMzI1NTR9.tedas2CHPxdKaX26d_GPGXi9Ba6_DYSiD8x3na274u_6qV4ewAY5c_YOlPHVlhasdBL2a_hT50ssywxhIV3HGA";

// ====== CHÂN THIẾT BỊ ======
#define PIN_QUAT       40
#define PIN_DEN_NGU    39
#define PIN_DEN_AN     38
#define PIN_DEN_KHACH  37
#define PIN_LED_BAO    36
#define PIN_NUT_TAT     1
#define PIN_NUT_1       16
#define PIN_NUT_2       17
#define DHTPIN          35
#define DHTTYPE         DHT11
#define PIN_SERVO       14
#define PIN_IR_SENSOR   18

// ====== SERVO (ESP32Servo - bản đã fix, ổn định) ======
Servo myservo;
int           servoTargetAngle = 0;
bool          servoMoving      = false;
unsigned long servoTimer       = 0;
#define SERVO_MIN_US    500
#define SERVO_MAX_US    2400
#define SERVO_SETTLE_MS 3000

void servoBegin() {
  myservo.attach(PIN_SERVO, SERVO_MIN_US, SERVO_MAX_US);
  myservo.write(0);
  Serial.println("[SERVO] Initialized with ESP32Servo library");
}

void servoWriteDeg(int deg) {
  if (deg < 0) deg = 0;
  if (deg > 180) deg = 180;
  myservo.write(deg);
  Serial.printf("[SERVO] writeDeg(%d)\n", deg);
}

void servoDetach() {
  // KHÔNG dùng detach - giữ tín hiệu để cửa không bị rung/lệch
  Serial.println("[SERVO] Giu tin hieu (khong detach)");
}

void servoWriteNonBlock(int angle) {
  servoWriteDeg(angle);
  servoTargetAngle = angle;
  servoMoving      = true;
  servoTimer       = millis();
  Serial.printf("[SERVO] Non-block move to %d deg\n", angle);
}

void handleServoSettle() {
  if (!servoMoving) return;
  if (millis() - servoTimer >= SERVO_SETTLE_MS) {
    servoMoving = false;
    Serial.println("[SERVO] Het thoi gian settle - van giu vi tri");
  }
}

// Test servo nhanh lúc boot (rút ngắn để không làm chậm khởi động WiFi/Web)
void testServoQuick() {
  Serial.println("[SERVO] Quick test 0 -> 90 -> 0");
  myservo.write(90);
  delay(400);
  myservo.write(0);
  delay(400);
  Serial.println("[SERVO] Quick test done");
}

// ====== LCD I2C ======
#define LCD_SDA         42
#define LCD_SCL         41
LiquidCrystal_I2C lcd(0x27, 16, 2);
unsigned long  lastLcdUpdate   = 0;
bool           lcdRfidMsg      = false;
unsigned long  lcdRfidMsgUntil = 0;
int            lcdPage         = 0;

// ====== GAS MQ2 ======
#define GAS_AO_PIN      2
#define GAS_DO_PIN      48
#define GAS_NGUONG      2000
int  cachedGasADC = 0;
bool gasAlert     = false;
unsigned long lastGasRead = 0;

// ====== RFID (SPI chung với LoRa) ======
#define RFID_SDA_PIN    15
#define RFID_RST_PIN    7

// ====== LoRa SX1278 ======
#define LORA_SCK   12
#define LORA_MISO  13
#define LORA_MOSI  11
#define LORA_NSS   10
#define LORA_RST   8
#define LORA_DIO0  9
SX1278 radio = new Module(LORA_NSS, LORA_DIO0, LORA_RST, -1, SPI);

// ====== MOTOR ======
#define ENA 4
#define IN1 5
#define IN2 6
#define IN3 46
#define IN4 45
#define ENB 47
#define PWM_FREQ        1000
#define PWM_RESOLUTION  8

// ====== ĐẢO LOGIC RELAY (ACTIVE-LOW) ======
#define RELAY_ON_LEVEL  LOW
#define RELAY_OFF_LEVEL HIGH
inline void relayWrite(int pin, bool on) {
  digitalWrite(pin, on ? RELAY_ON_LEVEL : RELAY_OFF_LEVEL);
}
inline bool relayIsOn(int pin) {
  return digitalRead(pin) == RELAY_ON_LEVEL;
}

#define DEBUG_PRINT(x) do { Serial.println(x); } while(0)

// ====== FORWARD DECLARATIONS ======
void startLedBlink(int times);
void controlDevice(String device, String state);
void turnOffAllDevices();
void turnOnAllDevices();
void toggleLivingAndFan();
void toggleDiningAndBedroom();
void registerMcpTools();
void tryStartMCP();
void startMotor1(); void stopMotor1();
void startMotor2(); void stopMotor2();

// ====== OBJECTS ======
DHT dht(DHTPIN, DHTTYPE);
MFRC522 rfid(RFID_SDA_PIN, RFID_RST_PIN);
WebSocketMCP mcpClient;
WebServer server(80);

// ============================================================
// ====== AUTH SYSTEM (Đăng nhập Admin / User) ======
// ============================================================
#define DEFAULT_ADMIN_USER "admin"
#define DEFAULT_ADMIN_PASS "admin123"
#define DEFAULT_USER_USER  "user"
#define DEFAULT_USER_PASS  "user123"
#define SESSION_TIMEOUT_MS (30UL * 60UL * 1000UL)   // 30 phut
#define MAX_SESSIONS 6
#define MAX_USERS_JSON_SIZE 2048   // du cho ~15-20 nguoi dung, giam de tranh can bo nho

Preferences authPrefs;

struct Session {
  String token;
  String username;
  String role;     // "admin" hoac "user"
  unsigned long expiresAt;
  bool used = false;
};
Session sessions[MAX_SESSIONS];

String sha256Hex(const String &input) {
  byte hash[32];
  mbedtls_md_context_t ctx;
  mbedtls_md_type_t md_type = MBEDTLS_MD_SHA256;
  mbedtls_md_init(&ctx);
  mbedtls_md_setup(&ctx, mbedtls_md_info_from_type(md_type), 0);
  mbedtls_md_starts(&ctx);
  mbedtls_md_update(&ctx, (const unsigned char*)input.c_str(), input.length());
  mbedtls_md_finish(&ctx, hash);
  mbedtls_md_free(&ctx);
  String out = "";
  for (int i = 0; i < 32; i++) {
    char buf[3];
    sprintf(buf, "%02x", hash[i]);
    out += buf;
  }
  return out;
}

String genToken() {
  String t = "";
  const char* chars = "abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789";
  for (int i = 0; i < 32; i++) t += chars[random(0, 62)];
  return t;
}

// ------------------------------------------------------------
// KHO NHIỀU NGƯỜI DÙNG — lưu 1 mảng JSON trong NVS, key "users"
// Mỗi phần tử: {"u":"tenlogin","p":"sha256hash","r":"admin|user"}
// ------------------------------------------------------------
bool loadUsers(DynamicJsonDocument &doc) {
  String raw = authPrefs.getString("users", "[]");
  DeserializationError err = deserializeJson(doc, raw);
  return !err;
}

void saveUsers(DynamicJsonDocument &doc) {
  String out;
  serializeJson(doc, out);
  authPrefs.putString("users", out);
}

String toLowerStr(String s) { s.toLowerCase(); return s; }

// Tra ve index trong mang, -1 neu khong thay. Khong phan biet hoa/thuong
// (vd "admin" va "Admin" duoc coi la 1 tai khoan) de tranh nham lan.
int findUserIndex(DynamicJsonDocument &doc, const String &username) {
  JsonArray arr = doc.as<JsonArray>();
  String want = toLowerStr(username);
  for (size_t i = 0; i < arr.size(); i++) {
    if (toLowerStr(String((const char*)arr[i]["u"])) == want) return i;
  }
  return -1;
}

void authSetup() {
  randomSeed(esp_random());
  authPrefs.begin("authdb", false);
  if (!authPrefs.isKey("users")) {
    DynamicJsonDocument doc(MAX_USERS_JSON_SIZE);
    JsonArray arr = doc.to<JsonArray>();
    JsonObject a = arr.createNestedObject();
    a["u"] = DEFAULT_ADMIN_USER; a["p"] = sha256Hex(DEFAULT_ADMIN_PASS); a["r"] = "admin";
    JsonObject u = arr.createNestedObject();
    u["u"] = DEFAULT_USER_USER; u["p"] = sha256Hex(DEFAULT_USER_PASS); u["r"] = "user";
    saveUsers(doc);
  }
}

int findFreeSessionSlot() {
  unsigned long now = millis();
  for (int i = 0; i < MAX_SESSIONS; i++) {
    if (!sessions[i].used || sessions[i].expiresAt < now) return i;
  }
  return 0;
}

String createSession(const String &username, const String &role) {
  int slot = findFreeSessionSlot();
  sessions[slot].token = genToken();
  sessions[slot].username = username;
  sessions[slot].role = role;
  sessions[slot].expiresAt = millis() + SESSION_TIMEOUT_MS;
  sessions[slot].used = true;
  return sessions[slot].token;
}

// Tra ve con tro toi session hop le tu Cookie, hoac nullptr
Session* getSession(WebServer &srv) {
  if (!srv.hasHeader("Cookie")) return nullptr;
  String cookie = srv.header("Cookie");
  int idx = cookie.indexOf("session=");
  if (idx == -1) return nullptr;
  String token = cookie.substring(idx + 8);
  int semi = token.indexOf(';');
  if (semi != -1) token = token.substring(0, semi);
  unsigned long now = millis();
  for (int i = 0; i < MAX_SESSIONS; i++) {
    if (sessions[i].used && sessions[i].token == token) {
      if (sessions[i].expiresAt < now) return nullptr;
      sessions[i].expiresAt = now + SESSION_TIMEOUT_MS;
      return &sessions[i];
    }
  }
  return nullptr;
}

String getSessionRole(WebServer &srv) {
  Session* s = getSession(srv);
  return s ? s->role : "";
}

String getSessionUsername(WebServer &srv) {
  Session* s = getSession(srv);
  return s ? s->username : "";
}

void destroySession(WebServer &srv) {
  if (!srv.hasHeader("Cookie")) return;
  String cookie = srv.header("Cookie");
  int idx = cookie.indexOf("session=");
  if (idx == -1) return;
  String token = cookie.substring(idx + 8);
  int semi = token.indexOf(';');
  if (semi != -1) token = token.substring(0, semi);
  for (int i = 0; i < MAX_SESSIONS; i++) {
    if (sessions[i].used && sessions[i].token == token) sessions[i].used = false;
  }
}

// requireAuth(): cho phep ca admin & user. requireAdmin(): chi admin.
// FIX: truoc day cookie "Max-Age=1800" chi duoc gui 1 lan luc dang nhap, con
// server thi tu dong gia han session moi request (xem getSession()). Ket qua
// la sau dung 30 phut ke tu luc dang nhap, TRINH DUYET tu xoa cookie du dang
// thao tac lien tuc, gay cam giac "tu nhien bi vang ra" du server van con
// nhan session hop le. Sua bang cach gui lai Set-Cookie moi request hop le,
// dong bo thoi gian song giua server va trinh duyet.
bool requireAuth(WebServer &srv) {
  Session* s = getSession(srv);
  if (!s) {
    srv.sendHeader("Location", "/login");
    srv.send(302, "text/plain", "");
    return false;
  }
  srv.sendHeader("Set-Cookie", "session=" + s->token + "; Path=/; HttpOnly; Max-Age=1800");
  return true;
}

bool requireAdmin(WebServer &srv) {
  Session* s = getSession(srv);
  if (!s || s->role != "admin") {
    srv.send(403, "application/json", "{\"error\":\"Chi admin moi co quyen\"}");
    return false;
  }
  srv.sendHeader("Set-Cookie", "session=" + s->token + "; Path=/; HttpOnly; Max-Age=1800");
  return true;
}

const char LOGIN_PAGE[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="vi">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Đăng nhập - Smart Home</title>
<style>
  :root{--bg:#0f0c29;--card:rgba(255,255,255,0.07);--border:rgba(255,255,255,0.12);--accent:#00d4ff;--accent2:#a78bfa;--red:#e74c3c}
  *{box-sizing:border-box;margin:0;padding:0}
  body{font-family:'Segoe UI',sans-serif;background:linear-gradient(135deg,#0f0c29,#302b63,#24243e);min-height:100vh;color:#fff;display:flex;align-items:center;justify-content:center;padding:20px}
  .wrap{width:100%;max-width:380px}
  .logo{text-align:center;font-size:2.6em;margin-bottom:6px}
  h1{text-align:center;font-size:1.4em;background:linear-gradient(90deg,#00d4ff,#a78bfa);-webkit-background-clip:text;-webkit-text-fill-color:transparent;margin-bottom:4px}
  .subtitle{text-align:center;color:#888;font-size:0.8em;margin-bottom:26px}
  .card{background:var(--card);border:1px solid var(--border);border-radius:20px;padding:24px;backdrop-filter:blur(14px);box-shadow:0 8px 32px rgba(0,0,0,0.35)}
  .tabs{display:flex;background:rgba(255,255,255,0.06);border-radius:12px;padding:4px;margin-bottom:22px}
  .tab{flex:1;text-align:center;padding:9px 0;border-radius:9px;font-size:0.82em;font-weight:700;cursor:pointer;color:#999;transition:all 0.25s;user-select:none}
  .tab.active{background:linear-gradient(135deg,#00d4ff,#a78bfa);color:#0f0c29}
  label{display:block;font-size:0.75em;color:#aaa;margin-bottom:6px;margin-top:14px;letter-spacing:0.5px}
  label:first-of-type{margin-top:0}
  .input-wrap{position:relative}
  .input-wrap .icon{position:absolute;left:14px;top:50%;transform:translateY(-50%);font-size:1.05em;opacity:0.6}
  input{width:100%;padding:12px 14px 12px 40px;border-radius:12px;border:1px solid var(--border);background:rgba(255,255,255,0.05);color:#fff;font-size:0.95em;outline:none;transition:border-color 0.2s,background 0.2s}
  input:focus{border-color:var(--accent);background:rgba(255,255,255,0.09)}
  input::placeholder{color:#666}
  .role-hint{display:flex;align-items:center;gap:8px;margin-top:16px;padding:10px 12px;border-radius:10px;background:rgba(0,212,255,0.08);border:1px solid rgba(0,212,255,0.25);font-size:0.75em;color:#8fd9ff}
  .role-hint.admin{background:rgba(167,139,250,0.1);border-color:rgba(167,139,250,0.3);color:#c9b6ff}
  .btn-login{width:100%;margin-top:22px;padding:13px;border:none;border-radius:12px;font-size:0.95em;font-weight:700;cursor:pointer;color:#0f0c29;background:linear-gradient(135deg,#00d4ff,#a78bfa);transition:transform 0.1s,opacity 0.2s}
  .btn-login:active{transform:scale(0.97)}
  .btn-login:disabled{opacity:0.5;cursor:not-allowed}
  .error-box{display:none;background:#e74c3c22;border:1px solid #e74c3c;border-radius:10px;padding:10px 14px;margin-top:16px;font-size:0.8em;color:#ff9a8b;text-align:center}
  .footer{text-align:center;color:#444;font-size:0.7em;margin-top:20px}
  .spinner{display:none;width:16px;height:16px;border:2px solid rgba(15,12,41,0.3);border-top-color:#0f0c29;border-radius:50%;animation:spin 0.7s linear infinite;margin:0 auto}
  @keyframes spin{to{transform:rotate(360deg)}}
</style>
</head>
<body>
<div class="wrap">
  <div class="logo">🏠</div>
  <h1>Smart Home</h1>
  <p class="subtitle">ESP32-S3 Dashboard</p>

  <div class="card">
    <div class="tabs">
      <div class="tab active" id="tab-user" onclick="setMode('user')">👤 Người dùng</div>
      <div class="tab" id="tab-admin" onclick="setMode('admin')">🛡️ Quản trị</div>
    </div>

    <form id="loginForm" onsubmit="return doLogin(event)">
      <label>Tên đăng nhập</label>
      <div class="input-wrap">
        <span class="icon">👤</span>
        <input type="text" id="username" placeholder="Nhập tên đăng nhập" autocomplete="username" required>
      </div>

      <label>Mật khẩu</label>
      <div class="input-wrap">
        <span class="icon">🔒</span>
        <input type="password" id="password" placeholder="Nhập mật khẩu" autocomplete="current-password" required>
      </div>

      <div class="role-hint" id="roleHint">👤 Đăng nhập với quyền <b>Người dùng</b> — điều khiển thiết bị</div>

      <div class="error-box" id="errorBox">Sai tên đăng nhập hoặc mật khẩu!</div>

      <button type="submit" class="btn-login" id="btnLogin">
        <span id="btnText">Đăng nhập</span>
        <div class="spinner" id="spinner"></div>
      </button>
    </form>
  </div>
  <p class="footer">ESP32-S3 Smart Home v2.2 • Secure Login</p>
</div>

<script>
let mode = 'user';
function setMode(m) {
  mode = m;
  document.getElementById('tab-user').classList.toggle('active', m === 'user');
  document.getElementById('tab-admin').classList.toggle('active', m === 'admin');
  let hint = document.getElementById('roleHint');
  if (m === 'admin') {
    hint.className = 'role-hint admin';
    hint.innerHTML = '🛡️ Đăng nhập với quyền <b>Quản trị</b> — toàn quyền hệ thống';
  } else {
    hint.className = 'role-hint';
    hint.innerHTML = '👤 Đăng nhập với quyền <b>Người dùng</b> — điều khiển thiết bị';
  }
}

function doLogin(e) {
  e.preventDefault();
  let u = document.getElementById('username').value.trim();
  let p = document.getElementById('password').value;
  let errBox = document.getElementById('errorBox');
  let btn = document.getElementById('btnLogin');
  let btnText = document.getElementById('btnText');
  let spinner = document.getElementById('spinner');

  errBox.style.display = 'none';
  btn.disabled = true;
  btnText.style.display = 'none';
  spinner.style.display = 'block';

  fetch('/api/login', {
    method: 'POST',
    headers: { 'Content-Type': 'application/x-www-form-urlencoded' },
    body: 'username=' + encodeURIComponent(u) + '&password=' + encodeURIComponent(p) + '&role=' + mode
  })
  .then(r => r.json())
  .then(d => {
    if (d.ok) {
      window.location.href = '/';
    } else {
      errBox.textContent = d.message || 'Sai tên đăng nhập hoặc mật khẩu!';
      errBox.style.display = 'block';
      btn.disabled = false;
      btnText.style.display = 'inline';
      spinner.style.display = 'none';
    }
  })
  .catch(() => {
    errBox.textContent = 'Không kết nối được tới thiết bị!';
    errBox.style.display = 'block';
    btn.disabled = false;
    btnText.style.display = 'inline';
    spinner.style.display = 'none';
  });
  return false;
}
</script>
</body>
</html>
)rawliteral";

void handleLoginPage() {
  server.send_P(200, "text/html", LOGIN_PAGE);
}

// Chong do mat khau: qua 5 lan sai lien tiep thi khoa dang nhap 60 giay.
// Don gian hoa (khong theo tung IP) vi day la thiet bi trong nha, du dung.
int loginFailCount = 0;
unsigned long loginLockUntil = 0;
#define LOGIN_MAX_FAILS 5
#define LOGIN_LOCK_MS   60000UL

void handleLoginSubmit() {
  unsigned long now = millis();
  if (now < loginLockUntil) {
    unsigned long remain = (loginLockUntil - now) / 1000UL + 1;
    server.send(200, "application/json", "{\"ok\":false,\"message\":\"Qua nhieu lan sai, thu lai sau " + String(remain) + " giay\"}");
    return;
  }

  String u = server.arg("username");
  String p = server.arg("password");
  String wantRole = server.arg("role");   // chi la goi y tu tab bam, khong quyet dinh quyen

  DynamicJsonDocument doc(MAX_USERS_JSON_SIZE);
  loadUsers(doc);
  int idx = findUserIndex(doc, u);

  if (idx == -1 || String((const char*)doc[idx]["p"]) != sha256Hex(p)) {
    loginFailCount++;
    if (loginFailCount >= LOGIN_MAX_FAILS) {
      loginLockUntil = now + LOGIN_LOCK_MS;
      loginFailCount = 0;
      server.send(200, "application/json", "{\"ok\":false,\"message\":\"Qua nhieu lan sai, thu lai sau 60 giay\"}");
      return;
    }
    server.send(200, "application/json", "{\"ok\":false,\"message\":\"Sai ten dang nhap hoac mat khau\"}");
    return;
  }
  loginFailCount = 0;   // dang nhap dung -> reset dem sai

  String actualRole = String((const char*)doc[idx]["r"]);
  if (wantRole == "admin" && actualRole != "admin") {
    server.send(200, "application/json", "{\"ok\":false,\"message\":\"Tai khoan nay khong co quyen quan tri. Hay chon tab Nguoi dung.\"}");
    return;
  }

  String token = createSession(u, actualRole);
  String cookie = "session=" + token + "; Path=/; HttpOnly; Max-Age=1800";
  server.sendHeader("Set-Cookie", cookie);
  server.send(200, "application/json", "{\"ok\":true,\"role\":\"" + actualRole + "\"}");
}

void handleLogout() {
  destroySession(server);
  server.sendHeader("Set-Cookie", "session=; Path=/; Max-Age=0");
  server.sendHeader("Location", "/login");
  server.send(302, "text/plain", "");
}

void handleWhoAmI() {
  String role = getSessionRole(server);
  String username = getSessionUsername(server);
  server.send(200, "application/json", "{\"role\":\"" + role + "\",\"username\":\"" + username + "\"}");
}

// ============================================================
// ====== QUẢN LÝ NHIỀU NGƯỜI DÙNG (CHỈ ADMIN) ======
// ============================================================

// GET /api/admin/users -> danh sach {username, role}, khong tra ve mat khau
void handleAdminListUsers() {
  if (!requireAdmin(server)) return;
  DynamicJsonDocument doc(MAX_USERS_JSON_SIZE);
  loadUsers(doc);
  JsonArray arr = doc.as<JsonArray>();
  // Xay chuoi JSON thu cong, khong cap them 1 document lon nua (tiet kiem RAM)
  String resp = "[";
  for (size_t i = 0; i < arr.size(); i++) {
    if (i > 0) resp += ",";
    String uname = String((const char*)arr[i]["u"]);
    String role  = String((const char*)arr[i]["r"]);
    resp += "{\"username\":\"" + uname + "\",\"role\":\"" + role + "\"}";
  }
  resp += "]";
  server.send(200, "application/json", resp);
}

// POST /api/admin/users/add  body: username, password, role(admin|user)
void handleAdminAddUser() {
  if (!requireAdmin(server)) return;
  String u = server.arg("username");
  String p = server.arg("password");
  String r = server.arg("role");
  u.trim();
  if (u.length() < 2 || p.length() < 4 || (r != "admin" && r != "user")) {
    server.send(400, "application/json", "{\"ok\":false,\"message\":\"Du lieu khong hop le (ten>=2, mk>=4 ky tu, vai tro admin/user)\"}");
    return;
  }
  DynamicJsonDocument doc(MAX_USERS_JSON_SIZE);
  loadUsers(doc);
  if (findUserIndex(doc, u) != -1) {
    server.send(400, "application/json", "{\"ok\":false,\"message\":\"Ten dang nhap da ton tai\"}");
    return;
  }
  JsonArray arr = doc.as<JsonArray>();
  JsonObject o = arr.createNestedObject();
  o["u"] = u; o["p"] = sha256Hex(p); o["r"] = r;
  saveUsers(doc);
  server.send(200, "application/json", "{\"ok\":true}");
}

// Huy tat ca session (neu co) cua 1 username cu the - dung khi xoa/doi mat khau
// nguoi do de buoc ho dang nhap lai, khong dung tu duoi chinh nguoi dang thao tac.
void invalidateSessionsOf(const String &username) {
  for (int i = 0; i < MAX_SESSIONS; i++) {
    if (sessions[i].used && sessions[i].username == username) sessions[i].used = false;
  }
}

// POST /api/admin/users/delete  body: username
void handleAdminDeleteUser() {
  if (!requireAdmin(server)) return;
  String u = server.arg("username");
  String selfUser = getSessionUsername(server);
  if (u == selfUser) {
    server.send(400, "application/json", "{\"ok\":false,\"message\":\"Khong the tu xoa chinh minh\"}");
    return;
  }
  DynamicJsonDocument doc(MAX_USERS_JSON_SIZE);
  loadUsers(doc);
  int idx = findUserIndex(doc, u);
  if (idx == -1) {
    server.send(400, "application/json", "{\"ok\":false,\"message\":\"Khong tim thay nguoi dung\"}");
    return;
  }
  // Khong cho xoa admin cuoi cung
  JsonArray arr = doc.as<JsonArray>();
  int adminCount = 0;
  for (size_t i = 0; i < arr.size(); i++) if (String((const char*)arr[i]["r"]) == "admin") adminCount++;
  if (String((const char*)arr[idx]["r"]) == "admin" && adminCount <= 1) {
    server.send(400, "application/json", "{\"ok\":false,\"message\":\"Phai co it nhat 1 tai khoan admin\"}");
    return;
  }
  arr.remove(idx);
  saveUsers(doc);
  invalidateSessionsOf(u);   // ep nguoi vua bi xoa dang nhap lai (khong anh huong den admin dang thao tac)
  server.send(200, "application/json", "{\"ok\":true}");
}

// POST /api/admin/users/reset  body: username, newpassword
void handleAdminResetPassword() {
  if (!requireAdmin(server)) return;
  String u = server.arg("username");
  String newPass = server.arg("newpassword");
  if (newPass.length() < 4) {
    server.send(400, "application/json", "{\"ok\":false,\"message\":\"Mat khau qua ngan (>=4 ky tu)\"}");
    return;
  }
  DynamicJsonDocument doc(MAX_USERS_JSON_SIZE);
  loadUsers(doc);
  int idx = findUserIndex(doc, u);
  if (idx == -1) {
    server.send(400, "application/json", "{\"ok\":false,\"message\":\"Khong tim thay nguoi dung\"}");
    return;
  }
  doc[idx]["p"] = sha256Hex(newPass);
  saveUsers(doc);
  invalidateSessionsOf(u);   // buoc dang nhap lai bang mat khau moi
  server.send(200, "application/json", "{\"ok\":true}");
}

// ====== RFID UIDs ======
const String MASTER_CARD_UID       = "D163503D";
const String TURN_OFF_ALL_CARD     = "004E5A60";
const String TURN_OFF_FAN_CARD     = "CHANGE_ME_2";
const String TURN_OFF_BEDROOM_CARD = "CHANGE_ME_3";
const String TURN_OFF_DINING_CARD  = "CHANGE_ME_4";
const String TURN_OFF_LIVING_CARD  = "CHANGE_ME_5";

// ====== STATE VARS ======
bool motor1Running = false, motor2Running = false;
bool motor1AutoOff = false, motor2AutoOff = false;
unsigned long motor1OffAt = 0, motor2OffAt = 0;
enum DoorState { IDLE, OPENING, OPEN_WAITING, CLOSING, LED_BLINKING };
DoorState doorState = IDLE;
unsigned long doorTimer = 0;
int  blinkCount = 0;
bool ledState   = false;
bool mcpConnected    = false;
bool toolsRegistered = false;
unsigned long lastMcpCheck = 0, lastMcpLoop = 0;
unsigned long lastRfidCheck = 0;
const unsigned long RFID_CHECK_INTERVAL = 50;
bool rfidProcessing = false;
bool lastButtonState  = HIGH, lastButton1State = HIGH, lastButton2State = HIGH;
unsigned long lastDebounceTime = 0, lastDebounceTime1 = 0, lastDebounceTime2 = 0;
const unsigned long debounceDelay = 50;
bool button1Toggle = false, button2Toggle = false;
float cachedTemp = 0, cachedHum = 0;
unsigned long lastDhtRead = 0;
unsigned long lastIrBlink = 0;
int  irBlinkCount = 0;
bool irBlinkState = false, irBlinking = false, lastIrState = HIGH;
unsigned long irCooldown = 0;
bool irPersonPresent = false;

// ====== WiFi Management ======
bool wifiConnected = false;
unsigned long lastWifiAttempt = 0;
const unsigned long WIFI_RETRY_INTERVAL = 30000;

// ====== Cache JSON state để tránh build lại mỗi request ======
String cachedStateJSON = "";
unsigned long lastStateJSONBuild = 0;
const unsigned long STATE_JSON_TTL = 500;

// ====== LoRa Receive - IRAM ======
volatile bool loraReceived = false;
void IRAM_ATTR onReceive() { loraReceived = true; }

// ====== HELPER FUNCTIONS ======
String locChuoi(String raw) {
  String sach = "";
  for (int i = 0; i < raw.length(); i++) {
    char c = raw.charAt(i);
    if (isAlphaNumeric(c) || c == ':' || c == '_') sach += c;
  }
  return sach;
}
bool phanTichLenh(String lenh, String &ten, bool &bat) {
  lenh.toUpperCase();
  int idx = lenh.indexOf(':');
  if (idx == -1) return false;
  ten = lenh.substring(0, idx);
  String tt = lenh.substring(idx + 1);
  if (tt.startsWith("ON"))  { bat = true;  return true; }
  if (tt.startsWith("OFF")) { bat = false; return true; }
  return false;
}
void setLivingAndFan(bool on) {
  relayWrite(PIN_DEN_KHACH, on);
  relayWrite(PIN_QUAT,      on);
  button1Toggle = on;
}
void setDiningAndBedroom(bool on) {
  relayWrite(PIN_DEN_AN,  on);
  relayWrite(PIN_DEN_NGU, on);
  button2Toggle = on;
}
void dieuKhienThietBi(String ten, bool bat) {
  if      (ten == "NUT1") { setLivingAndFan(bat);     Serial.printf("   -> Den khach + Quat %s\n",    bat?"BAT":"TAT"); }
  else if (ten == "NUT2") { setDiningAndBedroom(bat); Serial.printf("   -> Den an + Den ngu %s\n",    bat?"BAT":"TAT"); }
  else if (ten == "NUT3") {
    if (bat) { startMotor1(); startMotor2(); }
    else     { stopMotor1();  stopMotor2();  }
    Serial.printf("   -> Motor1 + Motor2 %s\n", bat?"BAT":"TAT");
  }
}

// ====== LCD ======
void showLcdRfid(String msg, int ms = 2000) {
  lcdRfidMsg = true; lcdRfidMsgUntil = millis() + ms;
  lcd.clear();
  lcd.setCursor(0,0); lcd.print(">> QUET THE <<  ");
  lcd.setCursor(0,1);
  while (msg.length()<16) msg+=" ";
  lcd.print(msg.substring(0,16));
}
void updateLCD() {
  if (lcdRfidMsg && millis() < lcdRfidMsgUntil) return;
  lcdRfidMsg = false;
  if (gasAlert) {
    lcd.setCursor(0,0); lcd.print("!! CANH BAO GAS!");
    lcd.setCursor(0,1);
    String d = "ADC:"+String(cachedGasADC)+"        ";
    lcd.print(d.substring(0,16)); return;
  }
  lcdPage = (lcdPage+1) % 4;
  lcd.clear();
  if (lcdPage == 0) {
    lcd.setCursor(0,0);
    String d1 = "T:"+String(cachedTemp,1)+(char)223+"C H:"+String(cachedHum,1)+"%";
    while(d1.length()<16) d1+=" "; lcd.print(d1.substring(0,16));
    lcd.setCursor(0,1);
    lcd.print(cachedTemp>=35 ? "!! NHIET DO CAO!" : "Nhiet do OK     ");
  } else if (lcdPage == 1) {
    lcd.setCursor(0,0);
    String d1="Gas:"+String(cachedGasADC)+"        ";
    lcd.print(d1.substring(0,16));
    lcd.setCursor(0,1);
    lcd.print(cachedGasADC<500 ? "An toan         " : cachedGasADC<GAS_NGUONG ? "Canh bao!       " : "NGUY HIEM!!!    ");
  } else if (lcdPage == 2) {
    lcd.setCursor(0,0);
    String den="Den:";
    if(relayIsOn(PIN_DEN_KHACH)) den+="K";
    if(relayIsOn(PIN_DEN_AN))    den+="B";
    if(relayIsOn(PIN_DEN_NGU))   den+="N";
    if(den=="Den:") den+="--";
    while(den.length()<16) den+=" "; lcd.print(den.substring(0,16));
    lcd.setCursor(0,1);
    String d2="Q:"+String(relayIsOn(PIN_QUAT)?"ON":"OF")+" IR:"+String(irPersonPresent?"CO":"KO");
    while(d2.length()<16) d2+=" "; lcd.print(d2.substring(0,16));
  } else {
    lcd.setCursor(0,0); lcd.print("WiFi:");
    lcd.setCursor(0,1);
    if (wifiConnected) {
      String ip = WiFi.localIP().toString();
      while(ip.length()<16) ip+=" ";
      lcd.print(ip.substring(0,16));
    } else {
      lcd.print("OFFLINE         ");
    }
  }
}

// ====== MOTOR ======
void startMotor1(){ digitalWrite(IN1,HIGH); digitalWrite(IN2,LOW);  ledcWrite(ENA,200); motor1Running=true;  lastStateJSONBuild = 0; }
void stopMotor1() { digitalWrite(IN1,LOW);  digitalWrite(IN2,LOW);  ledcWrite(ENA,0);   motor1Running=false; lastStateJSONBuild = 0; }
void startMotor2(){ digitalWrite(IN3,HIGH); digitalWrite(IN4,LOW);  ledcWrite(ENB,200); motor2Running=true;  lastStateJSONBuild = 0; }
void stopMotor2() { digitalWrite(IN3,LOW);  digitalWrite(IN4,LOW);  ledcWrite(ENB,0);   motor2Running=false; lastStateJSONBuild = 0; }

// ====== DEVICE CONTROL ======
void controlDevice(String device, String state) {
  bool on = (state=="on"||state=="ON");
  if      (device=="quat")      relayWrite(PIN_QUAT,on);
  else if (device=="den_ngu")   relayWrite(PIN_DEN_NGU,on);
  else if (device=="den_an")    relayWrite(PIN_DEN_AN,on);
  else if (device=="den_khach") relayWrite(PIN_DEN_KHACH,on);
  lastStateJSONBuild = 0;
  startLedBlink(2);
}
void turnOffAllDevices() {
  relayWrite(PIN_QUAT,false); relayWrite(PIN_DEN_NGU,false);
  relayWrite(PIN_DEN_AN,false); relayWrite(PIN_DEN_KHACH,false);
  button1Toggle=false; button2Toggle=false;
  lastStateJSONBuild = 0;
  startLedBlink(3);
}
void turnOnAllDevices() {
  relayWrite(PIN_QUAT,true); relayWrite(PIN_DEN_NGU,true);
  relayWrite(PIN_DEN_AN,true); relayWrite(PIN_DEN_KHACH,true);
  lastStateJSONBuild = 0;
  startLedBlink(3);
}
void toggleLivingAndFan() {
  button1Toggle=!button1Toggle;
  relayWrite(PIN_DEN_KHACH,button1Toggle);
  relayWrite(PIN_QUAT,button1Toggle);
  lastStateJSONBuild = 0;
  startLedBlink(1);
}
void toggleDiningAndBedroom() {
  button2Toggle=!button2Toggle;
  relayWrite(PIN_DEN_AN,button2Toggle);
  relayWrite(PIN_DEN_NGU,button2Toggle);
  lastStateJSONBuild = 0;
  startLedBlink(1);
}

// ====== Build JSON (1 lần, cache lại) ======
String buildStateJSON() {
  String gasStatus = gasAlert ? "NGUY HIEM" : (cachedGasADC>500 ? "CANH BAO" : "AN TOAN");
  String gasColor  = gasAlert ? "red" : (cachedGasADC>500 ? "orange" : "green");
  char buf[512];
  snprintf(buf, sizeof(buf),
    "{\"temp\":%.1f,\"hum\":%.1f,\"gas\":%d,\"gasAlert\":%s,\"gasStatus\":\"%s\",\"gasColor\":\"%s\","
    "\"ir\":%s,\"quat\":%s,\"den_ngu\":%s,\"den_an\":%s,\"den_khach\":%s,"
    "\"motor1\":%s,\"motor2\":%s,\"door\":\"%s\"}",
    isnan(cachedTemp)?0.0f:cachedTemp,
    isnan(cachedHum)?0.0f:cachedHum,
    cachedGasADC,
    gasAlert?"true":"false",
    gasStatus.c_str(),
    gasColor.c_str(),
    irPersonPresent?"true":"false",
    relayIsOn(PIN_QUAT)?"true":"false",
    relayIsOn(PIN_DEN_NGU)?"true":"false",
    relayIsOn(PIN_DEN_AN)?"true":"false",
    relayIsOn(PIN_DEN_KHACH)?"true":"false",
    motor1Running?"true":"false",
    motor2Running?"true":"false",
    doorState==IDLE?"DONG":(doorState==OPEN_WAITING?"MO":"...")
  );
  return String(buf);
}

String getStateJSON() {
  unsigned long now = millis();
  if (now - lastStateJSONBuild > STATE_JSON_TTL || cachedStateJSON.isEmpty()) {
    cachedStateJSON = buildStateJSON();
    lastStateJSONBuild = now;
  }
  return cachedStateJSON;
}

// ====== WEB HTML (chỉ khai báo DUY NHẤT 1 LẦN) ======
const char HTML_PAGE[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="vi">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Smart Home</title>
<style>
  :root{--bg:#0f0c29;--card:rgba(255,255,255,0.07);--border:rgba(255,255,255,0.12);--accent:#00d4ff;--green:#2ecc71;--red:#e74c3c;--orange:#f39c12}
  *{box-sizing:border-box;margin:0;padding:0}
  body{font-family:'Segoe UI',sans-serif;background:linear-gradient(135deg,#0f0c29,#302b63,#24243e);min-height:100vh;color:#fff;padding:16px}
  h1{text-align:center;font-size:1.5em;background:linear-gradient(90deg,#00d4ff,#a78bfa);-webkit-background-clip:text;-webkit-text-fill-color:transparent;margin-bottom:4px}
  .subtitle{text-align:center;color:#888;font-size:0.8em;margin-bottom:20px}
  .topbar{display:flex;justify-content:space-between;align-items:center;margin-bottom:10px}
  .role-badge{font-size:0.72em;padding:4px 12px;border-radius:14px;font-weight:700;border:1px solid}
  .role-admin{background:#a78bfa22;border-color:#a78bfa;color:#c9b6ff}
  .role-user{background:#00d4ff22;border-color:#00d4ff;color:#8fd9ff}
  .logout-link{color:#e74c3c;font-size:0.78em;text-decoration:none;font-weight:600}
  .status-bar{display:flex;justify-content:center;gap:12px;margin-bottom:20px;flex-wrap:wrap}
  .status-pill{padding:4px 14px;border-radius:20px;font-size:0.75em;font-weight:600;border:1px solid}
  .pill-green{background:#2ecc7122;border-color:#2ecc71;color:#2ecc71}
  .pill-red{background:#e74c3c22;border-color:#e74c3c;color:#e74c3c}
  .pill-orange{background:#f39c1222;border-color:#f39c12;color:#f39c12}
  .pill-blue{background:#00d4ff22;border-color:#00d4ff;color:#00d4ff}
  .section{margin-bottom:20px}
  .section-title{color:var(--accent);font-size:0.85em;font-weight:700;letter-spacing:1px;text-transform:uppercase;margin-bottom:10px;padding-left:8px;border-left:3px solid var(--accent)}
  .sensor-grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(140px,1fr));gap:12px}
  .sensor-card{background:var(--card);border:1px solid var(--border);border-radius:16px;padding:16px;text-align:center;backdrop-filter:blur(10px)}
  .sensor-icon{font-size:1.8em;margin-bottom:6px}
  .sensor-val{font-size:1.8em;font-weight:700;color:var(--accent)}
  .sensor-label{font-size:0.72em;color:#888;margin-top:4px}
  .gas-bar-wrap{background:rgba(255,255,255,0.08);border-radius:8px;height:8px;margin-top:8px;overflow:hidden}
  .gas-bar{height:8px;border-radius:8px;transition:width 0.5s,background 0.5s}
  .device-grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(150px,1fr));gap:12px}
  .device-card{background:var(--card);border:1px solid var(--border);border-radius:16px;padding:16px;text-align:center;backdrop-filter:blur(10px);transition:border-color 0.3s}
  .device-card.active{border-color:var(--green);background:rgba(46,204,113,0.08)}
  .device-icon{font-size:1.8em;margin-bottom:6px}
  .device-name{font-size:0.85em;font-weight:600;margin-bottom:10px}
  .device-badge{font-size:0.72em;font-weight:700;padding:3px 10px;border-radius:12px;display:inline-block;margin-bottom:10px}
  .badge-on{background:#2ecc7122;color:#2ecc71}
  .badge-off{background:#e74c3c22;color:#e74c3c}
  .btn-row{display:flex;gap:6px}
  .btn{flex:1;padding:8px 4px;border:none;border-radius:10px;font-size:0.8em;font-weight:700;cursor:pointer;transition:transform 0.1s,opacity 0.2s;color:#fff}
  .btn:active{transform:scale(0.94)}
  .btn-on{background:linear-gradient(135deg,#2ecc71,#27ae60)}
  .btn-off{background:linear-gradient(135deg,#e74c3c,#c0392b)}
  .btn-blue{background:linear-gradient(135deg,#3498db,#2980b9)}
  .btn-gray{background:linear-gradient(135deg,#636e72,#2d3436)}
  .btn-orange{background:linear-gradient(135deg,#f39c12,#e67e22)}
  .wide-btn{width:100%;padding:12px;border:none;border-radius:12px;font-size:0.9em;font-weight:700;cursor:pointer;color:#fff;margin-bottom:8px;transition:transform 0.1s,opacity 0.2s}
  .wide-btn:active{transform:scale(0.98)}
  .wide-btn:disabled{opacity:0.5;cursor:not-allowed}
  .alert-box{border-radius:16px;padding:14px 18px;display:flex;align-items:center;gap:14px;margin-bottom:12px;border:1px solid;transition:all 0.4s}
  .alert-box .alert-icon{font-size:2em}
  .alert-box .alert-text{flex:1}
  .alert-box .alert-title{font-size:1em;font-weight:700}
  .alert-box .alert-sub{font-size:0.75em;color:#aaa;margin-top:2px}
  .alert-green{background:#2ecc7115;border-color:#2ecc7144}
  .alert-orange{background:#f39c1215;border-color:#f39c1244}
  .alert-red{background:#e74c3c20;border-color:#e74c3c55}
  .alert-blue{background:#00d4ff15;border-color:#00d4ff44}
  .footer{text-align:center;color:#444;font-size:0.7em;margin-top:24px;padding-top:12px;border-top:1px solid #ffffff11}
  .last-update{text-align:center;color:#555;font-size:0.7em;margin-bottom:16px}
  .conn-warning{display:none;text-align:center;background:#e74c3c22;border:1px solid #e74c3c;border-radius:10px;padding:8px;margin-bottom:14px;font-size:0.8em;color:#ff8a80}
  .admin-section{display:none}
  .user-row{display:flex;align-items:center;gap:8px;background:var(--card);border:1px solid var(--border);border-radius:12px;padding:10px 12px;margin-bottom:8px}
  .user-row .u-name{flex:1;font-size:0.85em;font-weight:600}
  .user-row .u-role{font-size:0.68em;padding:2px 9px;border-radius:10px;font-weight:700}
  .u-role.r-admin{background:#a78bfa22;color:#c9b6ff}
  .u-role.r-user{background:#00d4ff22;color:#8fd9ff}
  .u-btn{border:none;border-radius:8px;padding:6px 9px;font-size:0.7em;font-weight:700;cursor:pointer;color:#fff}
  .u-btn.reset{background:#f39c12}
  .u-btn.del{background:#e74c3c}
  @media(max-width:400px){.device-grid{grid-template-columns:1fr 1fr}.sensor-grid{grid-template-columns:1fr 1fr}}
</style>
</head>
<body>

<div class="topbar">
  <span class="role-badge" id="role-badge">--</span>
  <a href="/logout" class="logout-link">🚪 Đăng xuất</a>
</div>
<h1>🏠 Smart Home</h1>
<p class="subtitle">ESP32-S3 Dashboard</p>

<div class="conn-warning" id="conn-warning">⚠️ Mất kết nối tới thiết bị — đang thử lại...</div>

<div class="status-bar">
  <span class="status-pill pill-blue">WiFi ✓</span>
  <span id="pill-gas"  class="status-pill pill-green">Gas ✓</span>
  <span id="pill-ir"   class="status-pill pill-green">IR ✓</span>
  <span id="pill-temp" class="status-pill pill-blue">--°C</span>
</div>

<p class="last-update">Cập nhật: <span id="last-time">--</span></p>

<div class="section">
  <div class="section-title">📊 Cảm Biến</div>
  <div class="sensor-grid">
    <div class="sensor-card">
      <div class="sensor-icon">🌡️</div>
      <div class="sensor-val" id="val-temp">--</div>
      <div class="sensor-label">Nhiệt độ (°C)</div>
    </div>
    <div class="sensor-card">
      <div class="sensor-icon">💧</div>
      <div class="sensor-val" id="val-hum">--</div>
      <div class="sensor-label">Độ ẩm (%)</div>
    </div>
    <div class="sensor-card">
      <div class="sensor-icon">💨</div>
      <div class="sensor-val" id="val-gas">--</div>
      <div class="sensor-label">Khí Gas (ADC)</div>
      <div class="gas-bar-wrap"><div class="gas-bar" id="gas-bar" style="width:0%;background:#2ecc71"></div></div>
    </div>
    <div class="sensor-card">
      <div class="sensor-icon">🚪</div>
      <div class="sensor-val" id="val-door" style="font-size:1.1em">--</div>
      <div class="sensor-label">Trạng thái cửa</div>
    </div>
  </div>
</div>

<div class="section">
  <div class="section-title">⚠️ Cảnh Báo</div>
  <div class="alert-box alert-green" id="alert-gas">
    <div class="alert-icon" id="alert-gas-icon">✅</div>
    <div class="alert-text">
      <div class="alert-title" id="alert-gas-title">Khí Gas: AN TOÀN</div>
      <div class="alert-sub" id="alert-gas-sub">Không phát hiện khí gas nguy hiểm</div>
    </div>
  </div>
  <div class="alert-box alert-green" id="alert-ir">
    <div class="alert-icon" id="alert-ir-icon">✅</div>
    <div class="alert-text">
      <div class="alert-title" id="alert-ir-title">Hồng Ngoại: KHÔNG CÓ NGƯỜI</div>
      <div class="alert-sub">Cảm biến chuyển động</div>
    </div>
  </div>
</div>

<div class="section">
  <div class="section-title">💡 Đèn & Quạt</div>
  <div class="device-grid">
    <div class="device-card" id="card-den_khach">
      <div class="device-icon">🛋️</div>
      <div class="device-name">Đèn Khách</div>
      <div class="device-badge badge-off" id="badge-den_khach">TẮT</div>
      <div class="btn-row">
        <button class="btn btn-on"  onclick="ctrl('den_khach','on')">BẬT</button>
        <button class="btn btn-off" onclick="ctrl('den_khach','off')">TẮT</button>
      </div>
    </div>
    <div class="device-card" id="card-den_an">
      <div class="device-icon">🍽️</div>
      <div class="device-name">Đèn Bếp</div>
      <div class="device-badge badge-off" id="badge-den_an">TẮT</div>
      <div class="btn-row">
        <button class="btn btn-on"  onclick="ctrl('den_an','on')">BẬT</button>
        <button class="btn btn-off" onclick="ctrl('den_an','off')">TẮT</button>
      </div>
    </div>
    <div class="device-card" id="card-den_ngu">
      <div class="device-icon">🛏️</div>
      <div class="device-name">Đèn Ngủ</div>
      <div class="device-badge badge-off" id="badge-den_ngu">TẮT</div>
      <div class="btn-row">
        <button class="btn btn-on"  onclick="ctrl('den_ngu','on')">BẬT</button>
        <button class="btn btn-off" onclick="ctrl('den_ngu','off')">TẮT</button>
      </div>
    </div>
    <div class="device-card" id="card-quat">
      <div class="device-icon">🌀</div>
      <div class="device-name">Quạt</div>
      <div class="device-badge badge-off" id="badge-quat">TẮT</div>
      <div class="btn-row">
        <button class="btn btn-on"  onclick="ctrl('quat','on')">BẬT</button>
        <button class="btn btn-off" onclick="ctrl('quat','off')">TẮT</button>
      </div>
    </div>
  </div>
  <div style="margin-top:12px">
    <button class="wide-btn btn-on"   onclick="ctrlAll('on')">🟢 BẬT TẤT CẢ ĐÈN & QUẠT</button>
    <button class="wide-btn btn-gray" onclick="ctrlAll('off')">🔴 TẮT TẤT CẢ ĐÈN & QUẠT</button>
  </div>
</div>

<div class="section">
  <div class="section-title">💧 Tưới & Bơm Nước</div>
  <div class="device-grid">
    <div class="device-card" id="card-motor1">
      <div class="device-icon">🌿</div>
      <div class="device-name">Motor 1 - Tưới</div>
      <div class="device-badge badge-off" id="badge-motor1">DỪNG</div>
      <div class="btn-row">
        <button class="btn btn-on"  onclick="ctrlMotor('motor1','on')">BẬT</button>
        <button class="btn btn-off" onclick="ctrlMotor('motor1','off')">TẮT</button>
      </div>
    </div>
    <div class="device-card" id="card-motor2">
      <div class="device-icon">💦</div>
      <div class="device-name">Motor 2 - Bơm</div>
      <div class="device-badge badge-off" id="badge-motor2">DỪNG</div>
      <div class="btn-row">
        <button class="btn btn-on"  onclick="ctrlMotor('motor2','on')">BẬT</button>
        <button class="btn btn-off" onclick="ctrlMotor('motor2','off')">TẮT</button>
      </div>
    </div>
  </div>
  <div style="margin-top:12px">
    <button class="wide-btn btn-blue" onclick="ctrlMotor('both','on')">⚡ BẬT CẢ HAI MOTOR</button>
    <button class="wide-btn btn-gray" onclick="ctrlMotor('both','off')">⏹ TẮT CẢ HAI MOTOR</button>
  </div>
</div>

<div class="section admin-section" id="door-section">
  <div class="section-title">🚪 Điều Khiển Cửa <span style="font-size:0.7em;color:#a78bfa">(Chỉ Admin)</span></div>
  <button class="wide-btn btn-orange" onclick="ctrlDoor('open')">🔓 MỞ CỬA</button>
</div>

<div class="section admin-section" id="users-section">
  <div class="section-title">👥 Quản Lý Người Dùng <span style="font-size:0.7em;color:#a78bfa">(Chỉ Admin)</span></div>
  <div id="users-list" style="margin-bottom:12px"></div>
  <div style="background:var(--card);border:1px solid var(--border);border-radius:16px;padding:14px;backdrop-filter:blur(10px)">
    <div style="font-size:0.8em;font-weight:700;margin-bottom:10px;color:#00d4ff">➕ Thêm người dùng mới</div>
    <input id="nu-username" placeholder="Tên đăng nhập" style="width:100%;padding:9px 12px;margin-bottom:8px;border-radius:8px;border:1px solid var(--border);background:rgba(255,255,255,0.05);color:#fff">
    <input id="nu-password" type="password" placeholder="Mật khẩu (tối thiểu 4 ký tự)" style="width:100%;padding:9px 12px;margin-bottom:8px;border-radius:8px;border:1px solid var(--border);background:rgba(255,255,255,0.05);color:#fff">
    <select id="nu-role" style="width:100%;padding:9px 12px;margin-bottom:10px;border-radius:8px;border:1px solid var(--border);background:rgba(255,255,255,0.08);color:#fff">
      <option value="user">Người dùng</option>
      <option value="admin">Quản trị</option>
    </select>
    <div id="nu-msg" style="display:none;font-size:0.75em;padding:8px;border-radius:8px;margin-bottom:8px"></div>
    <button class="wide-btn btn-blue" style="margin-bottom:0" onclick="addUser()">Thêm người dùng</button>
  </div>
</div>

<div class="footer">ESP32-S3 Smart Home v2.2 • Fixed & Optimized</div>

<script>
let lastData = {};
let fetchBusy = false;
let pendingFetch = false;
let failCount = 0;
let currentRole = '';

function loadRole() {
  fetch('/api/whoami', { cache: 'no-store' })
    .then(r => r.json())
    .then(d => {
      currentRole = d.role;
      let badge = document.getElementById('role-badge');
      if (d.role === 'admin') {
        badge.textContent = '🛡️ Quản trị';
        badge.className = 'role-badge role-admin';
        document.getElementById('door-section').style.display = 'block';
        document.getElementById('users-section').style.display = 'block';
        loadUsersList();
      } else {
        badge.textContent = '👤 Người dùng';
        badge.className = 'role-badge role-user';
        document.getElementById('door-section').style.display = 'none';
        document.getElementById('users-section').style.display = 'none';
      }
    })
    .catch(() => {});
}

function loadUsersList() {
  fetch('/api/admin/users', { cache: 'no-store' })
    .then(r => r.json())
    .then(list => {
      let box = document.getElementById('users-list');
      box.innerHTML = '';
      list.forEach(u => {
        let row = document.createElement('div');
        row.className = 'user-row';
        row.innerHTML =
          '<span class="u-name">' + u.username + '</span>' +
          '<span class="u-role ' + (u.role === 'admin' ? 'r-admin' : 'r-user') + '">' + (u.role === 'admin' ? 'Quản trị' : 'Người dùng') + '</span>' +
          '<button class="u-btn reset">Đổi MK</button>' +
          '<button class="u-btn del">Xóa</button>';
        row.querySelector('.reset').onclick = () => resetUserPassword(u.username);
        row.querySelector('.del').onclick = () => deleteUser(u.username);
        box.appendChild(row);
      });
    })
    .catch(() => {});
}

function showNuMsg(text, ok) {
  let m = document.getElementById('nu-msg');
  m.style.display = 'block';
  m.textContent = text;
  m.style.background = ok ? '#2ecc7122' : '#e74c3c22';
  m.style.color = ok ? '#2ecc71' : '#ff9a8b';
}

function addUser() {
  let u = document.getElementById('nu-username').value.trim();
  let p = document.getElementById('nu-password').value;
  let r = document.getElementById('nu-role').value;
  fetch('/api/admin/users/add', {
    method: 'POST',
    headers: { 'Content-Type': 'application/x-www-form-urlencoded' },
    body: 'username=' + encodeURIComponent(u) + '&password=' + encodeURIComponent(p) + '&role=' + encodeURIComponent(r)
  })
  .then(r => r.json())
  .then(d => {
    if (d.ok) {
      showNuMsg('Đã thêm người dùng "' + u + '"', true);
      document.getElementById('nu-username').value = '';
      document.getElementById('nu-password').value = '';
      loadUsersList();
    } else {
      showNuMsg(d.message || 'Có lỗi xảy ra', false);
    }
  })
  .catch(() => showNuMsg('Không kết nối được tới thiết bị', false));
}

function resetUserPassword(username) {
  let newPass = prompt('Nhập mật khẩu mới cho "' + username + '" (tối thiểu 4 ký tự):');
  if (newPass === null) return;
  if (newPass.length < 4) { alert('Mật khẩu quá ngắn!'); return; }
  fetch('/api/admin/users/reset', {
    method: 'POST',
    headers: { 'Content-Type': 'application/x-www-form-urlencoded' },
    body: 'username=' + encodeURIComponent(username) + '&newpassword=' + encodeURIComponent(newPass)
  })
  .then(r => r.json())
  .then(d => { if (!d.ok) alert(d.message || 'Có lỗi xảy ra'); })
  .catch(() => alert('Không kết nối được tới thiết bị'));
}

function deleteUser(username) {
  if (!confirm('Xóa người dùng "' + username + '"?')) return;
  fetch('/api/admin/users/delete', {
    method: 'POST',
    headers: { 'Content-Type': 'application/x-www-form-urlencoded' },
    body: 'username=' + encodeURIComponent(username)
  })
  .then(r => r.json())
  .then(d => { if (d.ok) loadUsersList(); else alert(d.message || 'Có lỗi xảy ra'); })
  .catch(() => alert('Không kết nối được tới thiết bị'));
}

function fetchState() {
  if (fetchBusy) { pendingFetch = true; return; }
  fetchBusy = true;
  fetch('/api/state', { cache: 'no-store' })
    .then(r => {
      if (!r.ok) throw new Error('HTTP ' + r.status);
      return r.json();
    })
    .then(d => {
      fetchBusy = false;
      failCount = 0;
      setEl('conn-warning', null, true);
      if (pendingFetch) { pendingFetch = false; fetchState(); }
      applyState(d);
    })
    .catch(() => {
      fetchBusy = false;
      failCount++;
      if (failCount >= 2) {
        let w = document.getElementById('conn-warning');
        if (w) w.style.display = 'block';
      }
    });
}

function applyState(d) {
  setIfChanged('val-temp', d.temp + '°C');
  setIfChanged('val-hum',  d.hum  + '%');
  setIfChanged('val-gas',  d.gas);
  setIfChanged('val-door', d.door);
  setIfChanged('pill-temp', d.temp + '°C');

  if (lastData.gas !== d.gas) {
    let pct = Math.min(100, Math.round(d.gas / 40.95));
    let barColor = d.gas < 500 ? '#2ecc71' : d.gas < 2000 ? '#f39c12' : '#e74c3c';
    let bar = document.getElementById('gas-bar');
    if (bar) { bar.style.width = pct + '%'; bar.style.background = barColor; }
  }
  if (lastData.gasAlert !== d.gasAlert || lastData.gasStatus !== d.gasStatus) {
    let gasBox = document.getElementById('alert-gas');
    if (gasBox) gasBox.className = 'alert-box ' + (d.gasAlert ? 'alert-red' : d.gas > 500 ? 'alert-orange' : 'alert-green');
    setEl('alert-gas-icon', d.gasAlert ? '🚨' : d.gas > 500 ? '⚠️' : '✅');
    setEl('alert-gas-title', 'Khí Gas: ' + d.gasStatus);
    setEl('alert-gas-sub', 'ADC: ' + d.gas + ' / 4095');
    let gp = document.getElementById('pill-gas');
    if (gp) {
      gp.className = 'status-pill ' + (d.gasAlert ? 'pill-red' : d.gas > 500 ? 'pill-orange' : 'pill-green');
      gp.textContent = d.gasAlert ? 'Gas ⚠️' : d.gas > 500 ? 'Gas ~' : 'Gas ✓';
    }
  }

  if (lastData.ir !== d.ir) {
    let irBox = document.getElementById('alert-ir');
    if (irBox) irBox.className = 'alert-box ' + (d.ir ? 'alert-orange' : 'alert-green');
    setEl('alert-ir-icon', d.ir ? '🚶' : '✅');
    setEl('alert-ir-title', 'Hồng Ngoại: ' + (d.ir ? 'PHÁT HIỆN NGƯỜI' : 'KHÔNG CÓ NGƯỜI'));
    let ip = document.getElementById('pill-ir');
    if (ip) {
      ip.className = 'status-pill ' + (d.ir ? 'pill-orange' : 'pill-green');
      ip.textContent = d.ir ? 'IR 🚶' : 'IR ✓';
    }
  }

  if (lastData.temp !== d.temp) {
    let tp = document.getElementById('pill-temp');
    if (tp) tp.className = 'status-pill ' + (d.temp >= 35 ? 'pill-orange' : 'pill-blue');
  }

  updateDeviceIfChanged('den_khach', d.den_khach, 'BẬT','TẮT');
  updateDeviceIfChanged('den_an',    d.den_an,    'BẬT','TẮT');
  updateDeviceIfChanged('den_ngu',   d.den_ngu,   'BẬT','TẮT');
  updateDeviceIfChanged('quat',      d.quat,      'BẬT','TẮT');
  updateDeviceIfChanged('motor1',    d.motor1,    'CHẠY','DỪNG');
  updateDeviceIfChanged('motor2',    d.motor2,    'CHẠY','DỪNG');

  let now = new Date();
  setEl('last-time', now.toLocaleTimeString('vi-VN'));

  lastData = d;
}

function setEl(id, val, hide) {
  let e = document.getElementById(id);
  if (!e) return;
  if (hide !== undefined) { e.style.display = hide ? 'none' : 'block'; return; }
  e.textContent = val;
}

function setIfChanged(id, val) {
  let e = document.getElementById(id);
  if (e && e.textContent !== String(val)) e.textContent = val;
}

function updateDeviceIfChanged(name, on, labelOn, labelOff) {
  let key = 'dev_' + name;
  if (lastData[key] === on) return;
  updateDevice(name, on, labelOn, labelOff);
}

function updateDevice(name, on, labelOn, labelOff) {
  let badge = document.getElementById('badge-' + name);
  let card  = document.getElementById('card-' + name);
  if (badge) {
    badge.textContent = on ? labelOn : labelOff;
    badge.className = 'device-badge ' + (on ? 'badge-on' : 'badge-off');
  }
  if (card) {
    card.className = 'device-card ' + (on ? 'active' : '');
  }
}

function sendCmd(url) {
  return fetch(url, { cache: 'no-store' })
    .then(r => {
      if (r.status === 401 || r.status === 403 || r.redirected) { window.location.href = '/login'; throw new Error('auth'); }
      if (!r.ok) throw new Error('HTTP ' + r.status);
      return r;
    })
    .then(() => { setTimeout(fetchState, 300); })
    .catch(() => { setTimeout(fetchState, 600); });
}

function ctrl(device, state) {
  updateDevice(device, state === 'on', 'BẬT', 'TẮT');
  sendCmd('/' + device + '/' + state);
}

function ctrlAll(state) {
  ['den_khach','den_an','den_ngu','quat'].forEach(d => updateDevice(d, state==='on','BẬT','TẮT'));
  sendCmd('/tatca/' + state);
}

function ctrlMotor(m, state) {
  let on = state === 'on';
  if (m === 'both') {
    updateDevice('motor1', on, 'CHẠY','DỪNG');
    updateDevice('motor2', on, 'CHẠY','DỪNG');
  } else {
    updateDevice(m, on, 'CHẠY', 'DỪNG');
  }
  let url = m === 'both' ? '/both/' + state : '/' + m + '/' + state;
  sendCmd(url);
}

function ctrlDoor(action) {
  sendCmd('/door/' + action);
}

loadRole();
fetchState();
setInterval(fetchState, 2000);
</script>
</body>
</html>
)rawliteral";

// ====== WEB ROUTES ======
void handleRoot() {
  if (!requireAuth(server)) return;
  server.sendHeader("Cache-Control", "no-cache");
  server.send_P(200, "text/html", HTML_PAGE);
}

void handleAPI() {
  if (!requireAuth(server)) return;
  server.sendHeader("Cache-Control", "no-cache, no-store, must-revalidate");
  server.sendHeader("Access-Control-Allow-Origin", "*");
  server.send(200, "application/json", getStateJSON());
}

void webOK() {
  lastStateJSONBuild = 0;
  server.sendHeader("Cache-Control", "no-cache");
  server.sendHeader("Access-Control-Allow-Origin", "*");
  server.send(200, "text/plain", "OK");
}

void handleNotFound() {
  server.sendHeader("Access-Control-Allow-Origin", "*");
  server.send(404, "text/plain", "Not found");
}

void setupWebRoutes() {
  // BẮT BUỘC: WebServer mặc định KHÔNG lưu header Cookie, phải khai báo
  // rõ thì server.hasHeader("Cookie")/server.header("Cookie") mới hoạt động.
  static const char* headerKeys[] = {"Cookie"};
  server.collectHeaders(headerKeys, 1);

  server.on("/",              HTTP_GET, handleRoot);
  server.on("/api/state",     HTTP_GET, handleAPI);

  // ====== AUTH ROUTES ======
  server.on("/login",              HTTP_GET,  handleLoginPage);
  server.on("/api/login",          HTTP_POST, handleLoginSubmit);
  server.on("/logout",             HTTP_GET,  handleLogout);
  server.on("/api/whoami",         HTTP_GET,  handleWhoAmI);

  // ====== QUẢN LÝ NGƯỜI DÙNG (CHỈ ADMIN) ======
  server.on("/api/admin/users",        HTTP_GET,  handleAdminListUsers);
  server.on("/api/admin/users/add",    HTTP_POST, handleAdminAddUser);
  server.on("/api/admin/users/delete", HTTP_POST, handleAdminDeleteUser);
  server.on("/api/admin/users/reset",  HTTP_POST, handleAdminResetPassword);

  // ====== Đèn / Quạt — Admin & User đều điều khiển được ======
  server.on("/den_khach/on",  HTTP_GET, [](){ if(!requireAuth(server))return; Serial.println("[WEB] BAT den khach"); controlDevice("den_khach","on");  webOK(); });
  server.on("/den_khach/off", HTTP_GET, [](){ if(!requireAuth(server))return; Serial.println("[WEB] TAT den khach"); controlDevice("den_khach","off"); webOK(); });
  server.on("/den_an/on",     HTTP_GET, [](){ if(!requireAuth(server))return; Serial.println("[WEB] BAT den an");    controlDevice("den_an","on");     webOK(); });
  server.on("/den_an/off",    HTTP_GET, [](){ if(!requireAuth(server))return; Serial.println("[WEB] TAT den an");    controlDevice("den_an","off");    webOK(); });
  server.on("/den_ngu/on",    HTTP_GET, [](){ if(!requireAuth(server))return; Serial.println("[WEB] BAT den ngu");   controlDevice("den_ngu","on");    webOK(); });
  server.on("/den_ngu/off",   HTTP_GET, [](){ if(!requireAuth(server))return; Serial.println("[WEB] TAT den ngu");   controlDevice("den_ngu","off");   webOK(); });
  server.on("/quat/on",       HTTP_GET, [](){ if(!requireAuth(server))return; Serial.println("[WEB] BAT quat");      controlDevice("quat","on");       webOK(); });
  server.on("/quat/off",      HTTP_GET, [](){ if(!requireAuth(server))return; Serial.println("[WEB] TAT quat");      controlDevice("quat","off");      webOK(); });
  server.on("/tatca/on",      HTTP_GET, [](){ if(!requireAuth(server))return; Serial.println("[WEB] BAT TAT CA");    turnOnAllDevices();  webOK(); });
  server.on("/tatca/off",     HTTP_GET, [](){ if(!requireAuth(server))return; Serial.println("[WEB] TAT TAT CA");    turnOffAllDevices(); webOK(); });

  // ====== Motor tưới/bơm — Admin & User đều điều khiển được ======
  server.on("/motor1/on",     HTTP_GET, [](){ if(!requireAuth(server))return; Serial.println("[WEB] BAT motor1");    startMotor1(); motor1AutoOff=false; webOK(); });
  server.on("/motor1/off",    HTTP_GET, [](){ if(!requireAuth(server))return; Serial.println("[WEB] TAT motor1");    stopMotor1();  motor1AutoOff=false; webOK(); });
  server.on("/motor2/on",     HTTP_GET, [](){ if(!requireAuth(server))return; Serial.println("[WEB] BAT motor2");    startMotor2(); motor2AutoOff=false; webOK(); });
  server.on("/motor2/off",    HTTP_GET, [](){ if(!requireAuth(server))return; Serial.println("[WEB] TAT motor2");    stopMotor2();  motor2AutoOff=false; webOK(); });
  server.on("/both/on",       HTTP_GET, [](){ if(!requireAuth(server))return; Serial.println("[WEB] BAT ca hai");    startMotor1(); startMotor2(); webOK(); });
  server.on("/both/off",      HTTP_GET, [](){ if(!requireAuth(server))return; Serial.println("[WEB] TAT ca hai");    stopMotor1();  stopMotor2();  webOK(); });

  // ====== Cửa — CHỈ ADMIN (mở khóa vật lý là chức năng nhạy cảm) ======
  server.on("/door/open",     HTTP_GET, [](){ if(!requireAdmin(server))return; Serial.println("[WEB] Mo cua");        doorState=OPENING; doorTimer=millis(); webOK(); });

  server.on("/test",          HTTP_GET, [](){ if(!requireAdmin(server))return; Serial.println("[WEB] Test relay");    relayWrite(PIN_DEN_KHACH, true); delay(300); relayWrite(PIN_DEN_KHACH, false); webOK(); });
  server.onNotFound(handleNotFound);
  server.begin();
  DEBUG_PRINT("Web Server OK!");
}

// ====== MCP TOOLS ======
// FIX: server xiaozhi.me yêu cầu MỌI schema phải là JSON Schema hợp lệ
// kiểu {"type":"object", ...}. Schema rỗng "{}" sẽ bị hiểu thành
// "type: null" và bị từ chối với lỗi "400 Invalid schema ... got 'type: null'".
// => Dùng EMPTY_SCHEMA cho các tool không cần tham số.
static const char* EMPTY_SCHEMA = "{\"type\":\"object\",\"properties\":{}}";

void registerMcpTools() {
  if (toolsRegistered) return;

  String jsonDev="{\"type\":\"object\",\"properties\":{\"device\":{\"type\":\"string\",\"enum\":[\"quat\",\"den_ngu\",\"den_an\",\"den_khach\",\"tat_ca\",\"bat_ca\"]},\"state\":{\"type\":\"string\",\"enum\":[\"on\",\"off\"]}},\"required\":[\"device\",\"state\"]}";
  mcpClient.registerTool("control_home","Dieu khien thiet bi",jsonDev,[](const String& args){
    DynamicJsonDocument doc(256); deserializeJson(doc,args);
    String d=doc["device"].as<String>(); String s=doc["state"].as<String>();
    if(d=="tat_ca"){turnOffAllDevices();return WebSocketMCP::ToolResponse("{\"msg\":\"OK\"}");}
    if(d=="bat_ca"){turnOnAllDevices(); return WebSocketMCP::ToolResponse("{\"msg\":\"OK\"}");}
    controlDevice(d,s); return WebSocketMCP::ToolResponse("{\"status\":\"success\"}");
  });

  mcpClient.registerTool("turn_off_fan",          "Tat quat",     EMPTY_SCHEMA, [](const String& a){controlDevice("quat","off");      return WebSocketMCP::ToolResponse("{\"msg\":\"OK\"}");});
  mcpClient.registerTool("turn_on_fan",           "Bat quat",     EMPTY_SCHEMA, [](const String& a){controlDevice("quat","on");       return WebSocketMCP::ToolResponse("{\"msg\":\"OK\"}");});
  mcpClient.registerTool("turn_off_bedroom_light","Tat den ngu",  EMPTY_SCHEMA, [](const String& a){controlDevice("den_ngu","off");   return WebSocketMCP::ToolResponse("{\"msg\":\"OK\"}");});
  mcpClient.registerTool("turn_on_bedroom_light", "Bat den ngu",  EMPTY_SCHEMA, [](const String& a){controlDevice("den_ngu","on");    return WebSocketMCP::ToolResponse("{\"msg\":\"OK\"}");});
  mcpClient.registerTool("turn_off_dining_light", "Tat den an",   EMPTY_SCHEMA, [](const String& a){controlDevice("den_an","off");    return WebSocketMCP::ToolResponse("{\"msg\":\"OK\"}");});
  mcpClient.registerTool("turn_on_dining_light",  "Bat den an",   EMPTY_SCHEMA, [](const String& a){controlDevice("den_an","on");     return WebSocketMCP::ToolResponse("{\"msg\":\"OK\"}");});
  mcpClient.registerTool("turn_off_living_light", "Tat den khach",EMPTY_SCHEMA, [](const String& a){controlDevice("den_khach","off"); return WebSocketMCP::ToolResponse("{\"msg\":\"OK\"}");});
  mcpClient.registerTool("turn_on_living_light",  "Bat den khach",EMPTY_SCHEMA, [](const String& a){controlDevice("den_khach","on");  return WebSocketMCP::ToolResponse("{\"msg\":\"OK\"}");});
  mcpClient.registerTool("emergency_off",         "Tat khan cap", EMPTY_SCHEMA, [](const String& a){turnOffAllDevices();return WebSocketMCP::ToolResponse("{\"msg\":\"OK\"}");});
  mcpClient.registerTool("turn_on_all",           "Bat tat ca",   EMPTY_SCHEMA, [](const String& a){turnOnAllDevices(); return WebSocketMCP::ToolResponse("{\"msg\":\"OK\"}");});

  mcpClient.registerTool("check_status","Trang thai", EMPTY_SCHEMA, [](const String& a){
    return WebSocketMCP::ToolResponse(buildStateJSON());
  });

  mcpClient.registerTool("check_sensor","Cam bien",EMPTY_SCHEMA, [](const String& a){
    char buf[200];
    snprintf(buf, sizeof(buf),
      "{\"temp\":%.1f,\"hum\":%.1f,\"gas\":%d,\"gas_alert\":%s,\"ir\":%s}",
      cachedTemp, cachedHum, cachedGasADC,
      gasAlert?"true":"false", irPersonPresent?"true":"false");
    return WebSocketMCP::ToolResponse(String(buf));
  });

  String jsonDoor="{\"type\":\"object\",\"properties\":{\"action\":{\"type\":\"string\",\"enum\":[\"open\",\"close\"]}},\"required\":[\"action\"]}";
  mcpClient.registerTool("control_door","Mo/dong cua",jsonDoor,[](const String& a){
    DynamicJsonDocument doc(128); deserializeJson(doc,a);
    if(doc["action"].as<String>()=="open"){doorState=OPENING;doorTimer=millis();}
    return WebSocketMCP::ToolResponse("{\"msg\":\"OK\"}");
  });

  String jsonMotor="{\"type\":\"object\",\"properties\":{\"motor\":{\"type\":\"string\",\"enum\":[\"motor1\",\"motor2\",\"both\"]},\"state\":{\"type\":\"string\",\"enum\":[\"on\",\"off\"]}},\"required\":[\"motor\",\"state\"]}";
  mcpClient.registerTool("control_motor","Motor",jsonMotor,[](const String& args){
    DynamicJsonDocument doc(128); deserializeJson(doc,args);
    String m=doc["motor"].as<String>(); String s=doc["state"].as<String>();
    if(m=="motor1"||m=="both"){if(s=="on"){startMotor1();motor1AutoOff=false;}else{stopMotor1();motor1AutoOff=false;}}
    if(m=="motor2"||m=="both"){if(s=="on"){startMotor2();motor2AutoOff=false;}else{stopMotor2();motor2AutoOff=false;}}
    return WebSocketMCP::ToolResponse("{\"msg\":\"OK\"}");
  });

  String jsonTimer="{\"type\":\"object\",\"properties\":{\"motor\":{\"type\":\"string\",\"enum\":[\"motor1\",\"motor2\",\"both\"]},\"seconds\":{\"type\":\"integer\",\"minimum\":1,\"maximum\":3600}},\"required\":[\"motor\",\"seconds\"]}";
  mcpClient.registerTool("motor_timer","Bat bom X giay",jsonTimer,[](const String& a){
    DynamicJsonDocument doc(256); deserializeJson(doc,a);
    String m=doc["motor"].as<String>(); int sec=doc["seconds"].as<int>();
    if(sec<1||sec>3600) return WebSocketMCP::ToolResponse("{\"error\":\"1-3600 giay\"}");
    unsigned long off=millis()+(unsigned long)sec*1000UL;
    if(m=="motor1"||m=="both"){startMotor1();motor1AutoOff=true;motor1OffAt=off;}
    if(m=="motor2"||m=="both"){startMotor2();motor2AutoOff=true;motor2OffAt=off;}
    return WebSocketMCP::ToolResponse("{\"msg\":\"OK\",\"seconds\":"+String(sec)+"}");
  });

  mcpClient.registerTool("check_motor_status","Trang thai motor",EMPTY_SCHEMA, [](const String& a){
    unsigned long now=millis();
    String r1=(motor1AutoOff&&motor1Running&&motor1OffAt>now)?String((motor1OffAt-now)/1000):"0";
    String r2=(motor2AutoOff&&motor2Running&&motor2OffAt>now)?String((motor2OffAt-now)/1000):"0";
    return WebSocketMCP::ToolResponse("{\"motor1\":{\"running\":"+String(motor1Running?"true":"false")+",\"remaining_sec\":"+r1+"},\"motor2\":{\"running\":"+String(motor2Running?"true":"false")+",\"remaining_sec\":"+r2+"}}");
  });

  toolsRegistered=true;
  DEBUG_PRINT("MCP tools OK");
}

// ====== WiFi Management ======
void connectWiFi() {
  WiFi.disconnect(true);
  delay(100);
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  WiFi.begin(ssid, password);

  DEBUG_PRINT("Dang ket noi WiFi...");
  lcd.clear(); lcd.setCursor(0,0); lcd.print("WiFi ket noi... ");
  lcd.setCursor(0,1); lcd.print("                ");

  unsigned long wifiStart = millis();
  int dots = 0;
  while (WiFi.status() != WL_CONNECTED && millis() - wifiStart < 10000) {
    yield();
    delay(200);
    if (dots < 16) { lcd.setCursor(dots, 1); lcd.print("."); dots++; }
  }

  if (WiFi.status() == WL_CONNECTED) {
    wifiConnected = true;
    DEBUG_PRINT("WiFi OK: " + WiFi.localIP().toString());
    lcd.clear(); lcd.setCursor(0,0); lcd.print("WiFi OK!        ");
    lcd.setCursor(0,1); lcd.print(WiFi.localIP().toString().substring(0,16));
    delay(500);
    setupWebRoutes();
    tryStartMCP();
  } else {
    wifiConnected = false;
    DEBUG_PRINT("WiFi that bai - offline mode");
    lcd.clear(); lcd.setCursor(0,0); lcd.print("WiFi that bai   ");
    lcd.setCursor(0,1); lcd.print("Che do offline  ");
    delay(500);
  }
}

void tryStartMCP() {
  if (wifiConnected && !mcpConnected) {
    mcpClient.begin(mcpEndpoint, [](bool c) {
      mcpConnected = c;
      if (c) {
        DEBUG_PRINT("MCP connected");
        registerMcpTools();
      }
    });
  }
}

void checkWiFiConnection() {
  if (wifiConnected && WiFi.status() != WL_CONNECTED) {
    wifiConnected = false;
    mcpConnected  = false;
    toolsRegistered = false;
    DEBUG_PRINT("WiFi lost -> offline mode");
  }
  if (!wifiConnected && millis() - lastWifiAttempt > WIFI_RETRY_INTERVAL) {
    lastWifiAttempt = millis();
    DEBUG_PRINT("Retry WiFi...");
    connectWiFi();
  }
}

// ====== DOOR STATE MACHINE ======
void handleDoorStateMachine() {
  unsigned long now = millis();
  switch (doorState) {
    case OPENING:
      Serial.println("[DOOR] OPENING -> servoWriteNonBlock(180)");
      digitalWrite(PIN_LED_BAO, HIGH);
      servoWriteNonBlock(180);
      doorState = OPEN_WAITING;
      doorTimer = now;
      break;
    case OPEN_WAITING:
      if (now - doorTimer >= 5000) doorState = CLOSING;
      break;
    case CLOSING:
      servoWriteNonBlock(0);
      digitalWrite(PIN_LED_BAO, LOW);
      doorState = IDLE;
      lastStateJSONBuild = 0;
      break;
    case LED_BLINKING:
      if (now - doorTimer >= 150) {
        ledState = !ledState;
        digitalWrite(PIN_LED_BAO, ledState ? HIGH : LOW);
        doorTimer = now;
        if (!ledState) blinkCount++;
        if (blinkCount >= 5) { digitalWrite(PIN_LED_BAO, LOW); doorState = IDLE; }
      }
      break;
    case IDLE: break;
  }
}

// ====== MOTOR AUTO OFF ======
void handleMotorAutoOff() {
  unsigned long now = millis();
  if (motor1AutoOff && motor1Running && now >= motor1OffAt) { stopMotor1(); motor1AutoOff = false; }
  if (motor2AutoOff && motor2Running && now >= motor2OffAt) { stopMotor2(); motor2AutoOff = false; }
}

// ====== IR SENSOR ======
void handleIRSensor() {
  unsigned long now = millis();
  if (irBlinking) {
    if (now - lastIrBlink >= 150) {
      irBlinkState = !irBlinkState;
      digitalWrite(PIN_LED_BAO, irBlinkState ? HIGH : LOW);
      lastIrBlink = now;
      if (!irBlinkState) irBlinkCount++;
      if (irBlinkCount >= 6) { irBlinking = false; digitalWrite(PIN_LED_BAO, LOW); }
    }
    return;
  }
  if (doorState != IDLE) return;
  bool cur = digitalRead(PIN_IR_SENSOR);
  bool newPresent = (cur == LOW);
  if (newPresent != irPersonPresent) {
    irPersonPresent = newPresent;
    lastStateJSONBuild = 0;
  }
  if (cur == LOW && lastIrState == HIGH && (now - irCooldown > 500)) {
    irBlinking = true; irBlinkCount = 0; irBlinkState = false; lastIrBlink = now; irCooldown = now;
  }
  lastIrState = cur;
}

// ====== BUTTONS ======
bool allDevicesOn = false;
void handleButtonPress() {
  bool cur = digitalRead(PIN_NUT_TAT);
  if (cur != lastButtonState) { lastDebounceTime = millis(); lastButtonState = cur; }
  if ((millis() - lastDebounceTime) > debounceDelay && cur == LOW && lastButtonState == LOW) {
    allDevicesOn = !allDevicesOn;
    if (allDevicesOn) turnOnAllDevices(); else turnOffAllDevices();
    lastButtonState = HIGH;
  }
}
void handleButton1Press() {
  bool cur = digitalRead(PIN_NUT_1);
  if (cur != lastButton1State) { lastDebounceTime1 = millis(); lastButton1State = cur; }
  if ((millis() - lastDebounceTime1) > debounceDelay && cur == LOW && lastButton1State == LOW) {
    toggleLivingAndFan();
    lastButton1State = HIGH;
  }
}
void handleButton2Press() {
  bool cur = digitalRead(PIN_NUT_2);
  if (cur != lastButton2State) { lastDebounceTime2 = millis(); lastButton2State = cur; }
  if ((millis() - lastDebounceTime2) > debounceDelay && cur == LOW && lastButton2State == LOW) {
    toggleDiningAndBedroom();
    lastButton2State = HIGH;
  }
}

// ====== LED BÁO NON-BLOCKING ======
#define LED_BLINK_INTERVAL 60
int           ledBlinkTarget = 0;
int           ledBlinkDone   = 0;
bool          ledBlinkOn     = false;
unsigned long ledBlinkTimer  = 0;
bool          ledBlinking2   = false;
void startLedBlink(int times) {
  ledBlinkTarget = times; ledBlinkDone = 0; ledBlinkOn = false;
  ledBlinking2 = true; ledBlinkTimer = millis();
}
void handleLedBlink() {
  if (!ledBlinking2) return;
  unsigned long now = millis();
  if (now - ledBlinkTimer < LED_BLINK_INTERVAL) return;
  ledBlinkTimer = now;
  ledBlinkOn = !ledBlinkOn;
  digitalWrite(PIN_LED_BAO, ledBlinkOn ? HIGH : LOW);
  if (!ledBlinkOn) {
    ledBlinkDone++;
    if (ledBlinkDone >= ledBlinkTarget) { ledBlinking2 = false; digitalWrite(PIN_LED_BAO, LOW); }
  }
}

// ====== RFID ======
void handleRFID() {
  unsigned long now = millis();
  if (rfidProcessing || (now - lastRfidCheck < RFID_CHECK_INTERVAL)) return;
  lastRfidCheck = now;
  if (!rfid.PICC_IsNewCardPresent() || !rfid.PICC_ReadCardSerial()) return;
  rfidProcessing = true;
  String uid = "";
  for (byte i = 0; i < rfid.uid.size; i++)
    uid += (rfid.uid.uidByte[i] < 0x10 ? "0" : "") + String(rfid.uid.uidByte[i], HEX);
  uid.toUpperCase(); rfid.PICC_HaltA(); rfid.PCD_StopCrypto1();
  DEBUG_PRINT("THE: " + uid);

  if      (uid == MASTER_CARD_UID)       { Serial.println("[RFID] MASTER OK -> mo cua"); showLcdRfid("THANH CONG!", 2000); startLedBlink(2); doorState=OPENING; doorTimer=millis(); }
  else if (uid == TURN_OFF_ALL_CARD)     { turnOffAllDevices();            showLcdRfid("Tat tat ca!",    2000); }
  else if (uid == TURN_OFF_FAN_CARD)     { controlDevice("quat","off");    showLcdRfid("Tat quat!",      2000); }
  else if (uid == TURN_OFF_BEDROOM_CARD) { controlDevice("den_ngu","off"); showLcdRfid("Tat den ngu!",   2000); }
  else if (uid == TURN_OFF_DINING_CARD)  { controlDevice("den_an","off");  showLcdRfid("Tat den bep!",   2000); }
  else if (uid == TURN_OFF_LIVING_CARD)  { controlDevice("den_khach","off");showLcdRfid("Tat den khach",  2000); }
  else                                   { showLcdRfid("SAI THE! :(", 3000); startLedBlink(5); }

  rfidProcessing = false;
}

// ============================================================
// ====== SETUP ======
// ============================================================
void setup() {
  Serial.begin(115200);
  delay(300);

  authSetup();  // Khoi tao tai khoan mac dinh (admin/admin123, user/user123) trong NVS

  Wire.begin(LCD_SDA, LCD_SCL);
  lcd.init(); lcd.backlight();
  lcd.setCursor(0,0); lcd.print("Smart Home v2.2 ");
  lcd.setCursor(0,1); lcd.print(" Khoi dong...   ");
  delay(300); lcd.clear();

  pinMode(PIN_QUAT,OUTPUT);    pinMode(PIN_DEN_NGU,OUTPUT);
  pinMode(PIN_DEN_AN,OUTPUT);  pinMode(PIN_DEN_KHACH,OUTPUT);
  pinMode(PIN_LED_BAO,OUTPUT);
  pinMode(PIN_NUT_TAT,INPUT_PULLUP);
  pinMode(PIN_NUT_1,INPUT_PULLUP);
  pinMode(PIN_NUT_2,INPUT_PULLUP);
  pinMode(PIN_IR_SENSOR,INPUT);
  pinMode(GAS_DO_PIN,INPUT);

  relayWrite(PIN_QUAT,false);   relayWrite(PIN_DEN_NGU,false);
  relayWrite(PIN_DEN_AN,false); relayWrite(PIN_DEN_KHACH,false);
  digitalWrite(PIN_LED_BAO,LOW);

  pinMode(IN1,OUTPUT); pinMode(IN2,OUTPUT);
  pinMode(IN3,OUTPUT); pinMode(IN4,OUTPUT);
  bool okEna = ledcAttachChannel(ENA, PWM_FREQ, PWM_RESOLUTION, 0);
  bool okEnb = ledcAttachChannel(ENB, PWM_FREQ, PWM_RESOLUTION, 1);
  Serial.printf("[MOTOR] ledcAttachChannel ENA ch=0 -> %s | ENB ch=1 -> %s\n",
                okEna ? "OK" : "FAILED", okEnb ? "OK" : "FAILED");
  stopMotor1(); stopMotor2();

  // === SERVO INIT (bản ổn định ESP32Servo) ===
  servoBegin();
  testServoQuick();  // test ngắn, không chặn boot lâu

  SPI.begin(LORA_SCK, LORA_MISO, LORA_MOSI);

  // LoRa init
  pinMode(LORA_RST, OUTPUT);
  digitalWrite(LORA_RST, LOW); delay(10);
  digitalWrite(LORA_RST, HIGH); delay(10);
  int state = radio.begin(433.0, 125.0, 10, 5, 0x12, 10, 8);
  if (state == RADIOLIB_ERR_NONE) {
    DEBUG_PRINT("LoRa OK");
    radio.setDio0Action(onReceive, RISING);
    radio.startReceive();
  } else {
    DEBUG_PRINT("Loi LoRa: " + String(state));
  }

  rfid.PCD_Init();
  dht.begin();
  connectWiFi();

  lcd.setCursor(0,0); lcd.print("He thong OK!    ");
  lcd.setCursor(0,1); lcd.print("Quet the RFID...");
  delay(300); lcd.clear();

  DEBUG_PRINT("=== READY v2.2 ===");
}

// ============================================================
// ====== LOOP ======
// ============================================================
void loop() {
  unsigned long now = millis();

  // ====== LoRa ======
  if (loraReceived) {
    loraReceived = false;
    String raw = "";
    int state = radio.readData(raw);
    if (state == RADIOLIB_ERR_NONE) {
      Serial.printf("[LoRa] RSSI:%.1f SNR:%.1f\n", radio.getRSSI(), radio.getSNR());
      String lenh = locChuoi(raw);
      Serial.printf("[LoRa] '%s'\n", lenh.c_str());
      String ten; bool bat;
      if (phanTichLenh(lenh, ten, bat)) {
        dieuKhienThietBi(ten, bat);
        lastStateJSONBuild = 0;
        lcd.clear();
        lcd.setCursor(0,0); lcd.print(ten.substring(0,16));
        lcd.setCursor(0,1); lcd.print(bat ? "BAT" : "TAT");
        lcdRfidMsgUntil = now + 2000; lcdRfidMsg = true;
      }
    }
    radio.startReceive();
  }

  // ====== Nút bấm ======
  handleButtonPress();
  handleButton1Press();
  handleButton2Press();

  // ====== Web & MCP ======
  if (wifiConnected) {
    server.handleClient();
    if (now - lastMcpLoop >= 50) {
      mcpClient.loop();
      lastMcpLoop = now;
    }
    if (now - lastMcpCheck >= 15000) {
      lastMcpCheck = now;
      if (!mcpConnected) {
        toolsRegistered = false;
        tryStartMCP();
      }
    }
  }
  // Luôn kiểm tra WiFi (kể cả khi đang connected, để bắt mất kết nối kịp thời)
  checkWiFiConnection();

  // ====== Cảm biến ======
  if (now - lastDhtRead >= 8000) {
    lastDhtRead = now;
    float t = dht.readTemperature();
    float h = dht.readHumidity();
    if (!isnan(t)) { if (t != cachedTemp) { cachedTemp = t; lastStateJSONBuild = 0; } }
    if (!isnan(h)) { if (h != cachedHum)  { cachedHum  = h; lastStateJSONBuild = 0; } }
  }

  if (now - lastGasRead >= 1000) {
    lastGasRead = now;
    int newGas = analogRead(GAS_AO_PIN);
    bool doPinAlert = (digitalRead(GAS_DO_PIN) == LOW);
    bool newAlert = (newGas >= GAS_NGUONG || doPinAlert);
    if (newGas != cachedGasADC || newAlert != gasAlert) {
      cachedGasADC = newGas;
      gasAlert     = newAlert;
      lastStateJSONBuild = 0;
    }
  }

  if (now - lastLcdUpdate >= 3000) { lastLcdUpdate = now; updateLCD(); }

  // ====== Non-blocking tasks ======
  handleDoorStateMachine();
  handleServoSettle();
  handleMotorAutoOff();
  handleLedBlink();
  handleRFID();
  handleIRSensor();

  yield();
}
