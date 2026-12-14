/*
 * ROVER IIIT-B - ESP32 Smart Medicine Bay Controller (Standalone Test + Wi-Fi API)
 *
 * Peripherals & Pin Map (ESP32 DevKit v1):
 *   - OLED SSD1306 (I2C 0x3C): SDA = GPIO 21, SCL = GPIO 22, VCC = 3.3V
 *   - RFID RC522 (SPI, 3.3V ONLY!):
 *       SDA(SS) = GPIO 5, RST = GPIO 27, SCK = GPIO 18, MISO = GPIO 19, MOSI = GPIO 23
 *   - Lock Servo (5V external rail + common GND): Signal = GPIO 13
 *   - Confirm Push Button (to GND, INPUT_PULLUP): GPIO 4
 *   - Buzzer (+ to GPIO 14, - to GND): GPIO 14
 *
 * Required Arduino IDE Libraries:
 *   - Adafruit GFX Library
 *   - Adafruit SSD1306
 *   - MFRC522
 *   - ESP32Servo
 *
 * Built-in Wi-Fi Test Console:
 *   Open http://<esp32-ip>/ or http://rover-box.local/ in a browser.
 *   Serial Monitor (115200 baud) also supports commands: 1=Arm, 2=Lock, 3=Arrived, 4=Unlock, 0=Reset
 */

#include <WiFi.h>
#include <WebServer.h>
#include <ESPmDNS.h>
#include <Wire.h>
#include <SPI.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <MFRC522.h>
#include <ESP32Servo.h>

// -------------------- WIFI CONFIG --------------------
const char* WIFI_SSID = "Pandu";
const char* WIFI_PASS = "14114927";
const char* MDNS_NAME = "rover-box";

// -------------------- PIN MAP --------------------
static const uint8_t OLED_SDA_PIN  = 21;
static const uint8_t OLED_SCL_PIN  = 22;

static const uint8_t RFID_SS_PIN   = 5;
static const uint8_t RFID_RST_PIN  = 27;

static const uint8_t SERVO_PIN     = 13;
static const uint8_t BUTTON_PIN    = 4;
static const uint8_t BUZZER_PIN    = 14;

// -------------------- TUNING --------------------
static const int SCREEN_WIDTH  = 128;
static const int SCREEN_HEIGHT = 64;
static const uint8_t OLED_ADDR = 0x3C;
static const bool OLED_DRIVER_SH1106 = true; // 1.3" OLEDs (ST-013) use SH1106; set false for 0.96" SSD1306

static const int LOCK_ANGLE   = 10;
static const int UNLOCK_ANGLE = 100;
static const uint32_t SERVO_HOLD_MS = 700;

static const uint32_t PICKUP_AUTO_LOCK_MS = 20000;
static const uint32_t BUTTON_DEBOUNCE_MS  = 50;
static const uint32_t CARD_COOLDOWN_MS    = 1200;
static const uint32_t BANNER_DURATION_MS  = 2500;

// -------------------- OBJECTS --------------------
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, -1);
MFRC522 rfid(RFID_SS_PIN, RFID_RST_PIN);
Servo lockServo;
WebServer server(80);

// -------------------- STATE --------------------
enum BoxState {
  STATE_IDLE,
  STATE_PHARMACY_LOAD,
  STATE_EN_ROUTE,
  STATE_AWAITING_PICKUP,
  STATE_OPEN_PICKUP,
  STATE_PICKED_UP
};

BoxState boxState = STATE_IDLE;
bool oledReady = false;
bool rfidReady = false;
bool wifiConnected = false;

bool isLocked = true;
bool servoAttached = false;
uint32_t servoDetachAtMs = 0;

String orderEmpId = "";
String expectedUid = "";
String orderRoom = "";
String unlockedBy = "";
String lastUid = "";
uint32_t lastUidMs = 0;
bool lastDenied = false;

String bannerLine1 = "";
String bannerLine2 = "";
uint32_t bannerUntilMs = 0;

uint32_t openStartedMs = 0;
uint32_t lastCardPollMs = 0;
uint32_t lastOledRefreshMs = 0;

bool lastBtnReading = HIGH;
bool btnStableState = HIGH;
uint32_t btnLastEdgeMs = 0;

// -------------------- HELPERS --------------------
const char* stateName(BoxState s) {
  switch (s) {
    case STATE_IDLE:            return "IDLE";
    case STATE_PHARMACY_LOAD:   return "PHARMACY_LOAD";
    case STATE_EN_ROUTE:        return "EN_ROUTE";
    case STATE_AWAITING_PICKUP: return "AWAITING_PICKUP";
    case STATE_OPEN_PICKUP:     return "OPEN_PICKUP";
    case STATE_PICKED_UP:       return "PICKED_UP";
    default:                    return "UNKNOWN";
  }
}

void beepTone(uint16_t freq, uint16_t durMs) {
  tone(BUZZER_PIN, freq, durMs);
}

void beepScan() {
  beepTone(1800, 90);
}

void beepSuccess() {
  tone(BUZZER_PIN, 1600, 90);
  delay(110);
  tone(BUZZER_PIN, 2400, 140);
}

void beepDenied() {
  for (int i = 0; i < 3; i++) {
    tone(BUZZER_PIN, 450, 120);
    delay(160);
  }
}

void beepLock() {
  tone(BUZZER_PIN, 1200, 100);
}

void setBanner(const String& line1, const String& line2, uint32_t durationMs = BANNER_DURATION_MS) {
  bannerLine1 = line1;
  bannerLine2 = line2;
  bannerUntilMs = millis() + durationMs;
}

void moveServoLock(bool lock) {
  if (!servoAttached) {
    lockServo.setPeriodHertz(50);
    lockServo.attach(SERVO_PIN, 500, 2400);
    servoAttached = true;
  }
  lockServo.write(lock ? LOCK_ANGLE : UNLOCK_ANGLE);
  isLocked = lock;
  servoDetachAtMs = millis() + SERVO_HOLD_MS;
  Serial.printf("[SERVO] %s (%d deg)\n", lock ? "LOCKED" : "UNLOCKED", lock ? LOCK_ANGLE : UNLOCK_ANGLE);
}

void updateServoIdleDetach() {
  if (servoAttached && (int32_t)(millis() - servoDetachAtMs) >= 0) {
    lockServo.detach();
    servoAttached = false;
  }
}

void resetToIdle() {
  boxState = STATE_IDLE;
  orderEmpId = "";
  expectedUid = "";
  orderRoom = "";
  unlockedBy = "";
  lastDenied = false;
  moveServoLock(true);
  beepLock();
}

void armPharmacyLoad(const String& emp, const String& uid, const String& room) {
  orderEmpId = emp;
  expectedUid = uid;
  expectedUid.toUpperCase();
  orderRoom = room;
  unlockedBy = "";
  lastDenied = false;
  boxState = STATE_PHARMACY_LOAD;
  moveServoLock(false);
  beepSuccess();
}

void lockForTransit() {
  if (boxState == STATE_OPEN_PICKUP) {
    boxState = STATE_PICKED_UP;
  } else {
    boxState = STATE_EN_ROUTE;
  }
  moveServoLock(true);
  beepLock();
}

void enterArrived() {
  lastDenied = false;
  unlockedBy = "";
  boxState = STATE_AWAITING_PICKUP;
  moveServoLock(true);
  beepSuccess();
}

void unlockForPickup(const String& method) {
  unlockedBy = method;
  lastDenied = false;
  openStartedMs = millis();
  boxState = STATE_OPEN_PICKUP;
  moveServoLock(false);
  beepSuccess();
}

// -------------------- OLED RENDERING --------------------
void sh1106Init() {
  static const uint8_t cmds[] = {
    0xAE,       // Display OFF
    0xD5, 0x80, // Clock divide
    0xA8, 0x3F, // Multiplex 1/64
    0xD3, 0x00, // Display offset 0
    0x40,       // Start line 0
    0xAD, 0x8B, // Internal DC-DC ON (SH1106)
    0x32,       // Charge pump voltage
    0xA1,       // Segment remap
    0xC8,       // COM scan direction
    0xDA, 0x12, // COM pins
    0x81, 0xCF, // Contrast
    0xD9, 0x1F, // Pre-charge
    0xDB, 0x40, // VCOMH
    0xA4,       // Display from RAM
    0xA6,       // Normal (non-inverted)
    0xAF        // Display ON
  };
  Wire.beginTransmission(OLED_ADDR);
  Wire.write(0x00);
  Wire.write(cmds, sizeof(cmds));
  Wire.endTransmission();

  // Wipe full 132x64 SH1106 controller RAM so hidden border columns have zero snow
  for (uint8_t page = 0; page < 8; page++) {
    Wire.beginTransmission(OLED_ADDR);
    Wire.write(0x00);
    Wire.write(0xB0 | page);
    Wire.write(0x00);
    Wire.write(0x10);
    Wire.endTransmission();
    for (int c = 0; c < 132; c += 22) {
      Wire.beginTransmission(OLED_ADDR);
      Wire.write(0x40);
      for (int k = 0; k < 22; k++) Wire.write((uint8_t)0x00);
      Wire.endTransmission();
    }
  }
}

void oledFlush() {
  if (!oledReady) return;
  if (!OLED_DRIVER_SH1106) {
    display.display();
    return;
  }
  const uint8_t* buf = display.getBuffer();
  if (!buf) return;
  for (uint8_t page = 0; page < 8; page++) {
    Wire.beginTransmission(OLED_ADDR);
    Wire.write(0x00);
    Wire.write(0xB0 | page); // Page 0..7
    Wire.write(0x02);        // SH1106 2-px horizontal offset (cols 2..129)
    Wire.write(0x10);
    Wire.endTransmission();
    for (int x = 0; x < 128; x += 32) {
      Wire.beginTransmission(OLED_ADDR);
      Wire.write(0x40);
      Wire.write(&buf[page * 128 + x], 32);
      Wire.endTransmission();
    }
  }
}

void renderOled(bool force = false) {
  if (!oledReady) return;
  uint32_t now = millis();
  if (!force && (now - lastOledRefreshMs < 200)) return;
  lastOledRefreshMs = now;

  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);

  // Header bar
  display.setTextSize(1);
  display.setCursor(0, 0);
  display.print("ROVER BAY  ");
  display.print(isLocked ? "[LOCKED]" : "[OPEN]");
  display.drawLine(0, 10, 127, 10, SSD1306_WHITE);

  // Temporary alert banner (e.g., card tapped or access denied)
  if (bannerUntilMs != 0 && (int32_t)(bannerUntilMs - now) > 0) {
    display.setTextSize(1);
    display.setCursor(0, 20);
    display.println(bannerLine1);
    display.setTextSize(1);
    display.setCursor(0, 36);
    display.println(bannerLine2);
    oledFlush();
    return;
  }

  display.setCursor(0, 15);
  display.setTextSize(1);

  switch (boxState) {
    case STATE_IDLE:
      display.println("STATE: IDLE / READY");
      display.setCursor(0, 27);
      display.print("IP: ");
      display.println(wifiConnected ? WiFi.localIP().toString() : "NO WIFI");
      display.setCursor(0, 39);
      display.print("Last UID: ");
      display.println(lastUid.length() ? lastUid : "--");
      display.setCursor(0, 53);
      display.println("Tap card | Btn=Servo");
      break;

    case STATE_PHARMACY_LOAD:
      display.println("PHARMACY: LOAD MEDS");
      display.setCursor(0, 27);
      display.print("Room: ");
      display.println(orderRoom);
      display.setCursor(0, 39);
      display.print("Emp : ");
      display.println(orderEmpId);
      display.setCursor(0, 53);
      display.println("Press Btn to LOCK");
      break;

    case STATE_EN_ROUTE:
      display.println("DELIVERING MEDICINE");
      display.setCursor(0, 28);
      display.print("Room: ");
      display.println(orderRoom);
      display.setCursor(0, 40);
      display.print("For : ");
      display.println(orderEmpId);
      display.setCursor(0, 53);
      display.println("Bay securely locked");
      break;

    case STATE_AWAITING_PICKUP:
      display.print("ARRIVED: ");
      display.println(orderRoom);
      display.setCursor(0, 27);
      display.print("Nurse: ");
      display.println(orderEmpId);
      display.setCursor(0, 40);
      display.println(expectedUid.length() ? "Tap NFC Card OR" : "Enter 4-digit PIN");
      display.setCursor(0, 52);
      display.println(expectedUid.length() ? "Enter PIN on Web App" : "on Nurse Web App");
      break;

    case STATE_OPEN_PICKUP: {
      uint32_t elapsed = now - openStartedMs;
      int remS = (elapsed < PICKUP_AUTO_LOCK_MS) ? ((PICKUP_AUTO_LOCK_MS - elapsed + 999) / 1000) : 0;
      display.print("UNLOCKED (");
      display.print(unlockedBy);
      display.println(")");
      display.setCursor(0, 27);
      display.println("Collect medicines");
      display.setCursor(0, 40);
      display.print("Auto-lock in: ");
      display.print(remS);
      display.println("s");
      display.setCursor(0, 53);
      display.println("Press Btn = Done");
      break;
    }

    case STATE_PICKED_UP:
      display.println("PICKUP COMPLETE");
      display.setCursor(0, 28);
      display.println("Bay locked.");
      display.setCursor(0, 42);
      display.println("Returning to Base...");
      break;
  }

  oledFlush();
}

// -------------------- RFID HANDLING --------------------
String readCardUidHex() {
  String out = "";
  for (byte i = 0; i < rfid.uid.size; i++) {
    if (rfid.uid.uidByte[i] < 0x10) out += "0";
    out += String(rfid.uid.uidByte[i], HEX);
  }
  out.toUpperCase();
  return out;
}

void pollRfid() {
  if (!rfidReady) return;
  uint32_t now = millis();
  if (now - lastCardPollMs < 80) return;
  lastCardPollMs = now;

  if (!rfid.PICC_IsNewCardPresent() || !rfid.PICC_ReadCardSerial()) {
    return;
  }

  String uid = readCardUidHex();
  rfid.PICC_HaltA();
  rfid.PCD_StopCrypto1();

  if (uid == lastUid && (now - lastUidMs) < CARD_COOLDOWN_MS) {
    return;
  }

  lastUid = uid;
  lastUidMs = now;
  Serial.printf("[RFID] Card UID: %s (state=%s)\n", uid.c_str(), stateName(boxState));

  if (boxState == STATE_AWAITING_PICKUP) {
    if (expectedUid.length() > 0 && uid.equalsIgnoreCase(expectedUid)) {
      unlockForPickup("NFC");
      setBanner("ACCESS GRANTED", "UID: " + uid, 1800);
    } else if (expectedUid.length() == 0) {
      lastDenied = true;
      beepDenied();
      setBanner("PIN-ONLY ORDER", "Use Web PIN", 2500);
    } else {
      lastDenied = true;
      beepDenied();
      setBanner("ACCESS DENIED", "Wrong NFC: " + uid, 2500);
    }
  } else {
    // IDLE / other states: supports tap-to-register lookup
    beepScan();
    setBanner("NFC CARD SCANNED", "UID: " + uid, 2500);
  }
  renderOled(true);
}

// -------------------- PUSH BUTTON --------------------
void pollButton() {
  bool reading = digitalRead(BUTTON_PIN);
  uint32_t now = millis();
  if (reading != lastBtnReading) {
    btnLastEdgeMs = now;
    lastBtnReading = reading;
  }
  if ((now - btnLastEdgeMs) < BUTTON_DEBOUNCE_MS) return;

  if (reading != btnStableState) {
    btnStableState = reading;
    if (btnStableState == LOW) {
      Serial.printf("[BTN] Pressed in state=%s\n", stateName(boxState));
      if (boxState == STATE_IDLE) {
        moveServoLock(!isLocked);
        beepScan();
        setBanner("BUTTON TEST", isLocked ? "Servo LOCKED" : "Servo UNLOCKED", 1400);
      } else if (boxState == STATE_PHARMACY_LOAD) {
        lockForTransit();
        setBanner("PHARMACY DONE", "Locked -> En Route", 1500);
      } else if (boxState == STATE_OPEN_PICKUP) {
        lockForTransit();
        setBanner("PICKUP COMPLETE", "Box Locked", 1500);
      } else {
        beepScan();
        setBanner("BTN PRESSED", String("State: ") + stateName(boxState), 1200);
      }
      renderOled(true);
    }
  }
}

// -------------------- JSON HELPER --------------------
String extractJsonString(const String& json, const String& key) {
  String pat = "\"" + key + "\"";
  int idx = json.indexOf(pat);
  if (idx < 0) return "";
  int colon = json.indexOf(':', idx + pat.length());
  if (colon < 0) return "";
  int q1 = json.indexOf('"', colon + 1);
  if (q1 < 0) return "";
  int q2 = json.indexOf('"', q1 + 1);
  if (q2 < 0) return "";
  return json.substring(q1 + 1, q2);
}

String buildStatusJson() {
  uint32_t uidAgeMs = lastUid.length() ? (millis() - lastUidMs) : 0;
  String json = "{";
  json += "\"ok\":true,";
  json += "\"state\":\"" + String(stateName(boxState)) + "\",";
  json += "\"locked\":" + String(isLocked ? "true" : "false") + ",";
  json += "\"emp_id\":\"" + orderEmpId + "\",";
  json += "\"room\":\"" + orderRoom + "\",";
  json += "\"expected_uid\":\"" + expectedUid + "\",";
  json += "\"unlocked_by\":\"" + unlockedBy + "\",";
  json += "\"last_uid\":\"" + lastUid + "\",";
  json += "\"last_uid_age_ms\":" + String(uidAgeMs) + ",";
  json += "\"last_denied\":" + String(lastDenied ? "true" : "false") + ",";
  json += "\"pickup_done\":" + String(boxState == STATE_PICKED_UP ? "true" : "false") + ",";
  json += "\"oled_ready\":" + String(oledReady ? "true" : "false") + ",";
  json += "\"rfid_ready\":" + String(rfidReady ? "true" : "false");
  json += "}";
  return json;
}

// -------------------- HTTP TEST CONSOLE + API --------------------
const char TEST_HTML[] PROGMEM = R"rawliteral(<!DOCTYPE html>
<html>
<head>
  <meta charset="utf-8" />
  <meta name="viewport" content="width=device-width,initial-scale=1" />
  <title>ESP32 Rover Medicine Bay</title>
  <style>
    body { font-family: system-ui, sans-serif; background:#11161d; color:#e6edf3; margin:0; padding:16px; }
    .card { max-width:520px; margin:auto; background:#18202a; border:1px solid #2d3846; border-radius:10px; padding:16px; }
    h2 { margin:0 0 12px; font-size:1.05rem; color:#58a6ff; }
    .row { display:flex; gap:8px; flex-wrap:wrap; margin:10px 0; }
    input { flex:1; min-width:110px; padding:8px; border-radius:6px; border:1px solid #30363d; background:#0d1117; color:#fff; }
    button { padding:9px 12px; border:1px solid #30363d; border-radius:6px; background:#212832; color:#fff; font-weight:600; cursor:pointer; }
    button.go { background:#1f6feb; border-color:#388bfd; }
    button.warn { background:#9e6a03; border-color:#d29922; }
    button.bad { background:#da3633; border-color:#f85149; }
    pre { background:#0d1117; border:1px solid #30363d; border-radius:6px; padding:10px; font-size:0.82rem; overflow-x:auto; }
  </style>
</head>
<body>
  <div class="card">
    <h2>ESP32 Medicine Bay Test Console</h2>
    <div class="row">
      <input id="emp" value="N104" placeholder="Emp ID" />
      <input id="room" value="Room 101" placeholder="Room" />
      <input id="uid" value="" placeholder="Expected NFC UID (optional)" />
    </div>
    <div class="row">
      <button onclick="useLastUid()">Copy Last Scanned UID</button>
      <button class="go" onclick="arm()">1. Arm (Pharmacy Load)</button>
      <button class="warn" onclick="post('/lock')">2. Lock (En Route)</button>
      <button class="go" onclick="post('/arrived')">3. Arrived (Room)</button>
      <button onclick="post('/unlock')">4. Unlock (Web PIN)</button>
      <button class="bad" onclick="post('/reset')">Reset Idle</button>
    </div>
    <pre id="out">Loading...</pre>
  </div>
  <script>
    let lastUid = "";
    function useLastUid() { if (lastUid) document.getElementById("uid").value = lastUid; }
    async function post(path, body={}) {
      await fetch(path, { method:"POST", headers:{"Content-Type":"application/json"}, body:JSON.stringify(body) });
      poll();
    }
    function arm() {
      post("/arm", {
        emp_id: document.getElementById("emp").value.trim(),
        room: document.getElementById("room").value.trim(),
        uid: document.getElementById("uid").value.trim()
      });
    }
    async function poll() {
      try {
        const r = await fetch("/status");
        const d = await r.json();
        if (d.last_uid) lastUid = d.last_uid;
        document.getElementById("out").textContent = JSON.stringify(d, null, 2);
      } catch (e) {
        document.getElementById("out").textContent = "Disconnected: " + e;
      }
    }
    poll();
    setInterval(poll, 500);
  </script>
</body>
</html>)rawliteral";

void setupRoutes() {
  server.on("/", HTTP_GET, []() {
    server.send_P(200, "text/html", TEST_HTML);
  });

  server.on("/status", HTTP_GET, []() {
    server.send(200, "application/json", buildStatusJson());
  });

  server.on("/arm", HTTP_POST, []() {
    String body = server.arg("plain");
    String emp = extractJsonString(body, "emp_id");
    String uid = extractJsonString(body, "uid");
    String room = extractJsonString(body, "room");
    if (emp.isEmpty()) emp = "N104";
    if (room.isEmpty()) room = "Room 101";
    armPharmacyLoad(emp, uid, room);
    renderOled(true);
    server.send(200, "application/json", buildStatusJson());
  });

  server.on("/lock", HTTP_POST, []() {
    lockForTransit();
    renderOled(true);
    server.send(200, "application/json", buildStatusJson());
  });

  server.on("/arrived", HTTP_POST, []() {
    enterArrived();
    renderOled(true);
    server.send(200, "application/json", buildStatusJson());
  });

  server.on("/unlock", HTTP_POST, []() {
    unlockForPickup("PIN");
    setBanner("UNLOCKED (PIN)", "Collect medicine", 1800);
    renderOled(true);
    server.send(200, "application/json", buildStatusJson());
  });

  server.on("/reset", HTTP_POST, []() {
    resetToIdle();
    renderOled(true);
    server.send(200, "application/json", buildStatusJson());
  });
}

// -------------------- SERIAL TEST MENU --------------------
void pollSerialCommands() {
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\r' || c == '\n' || c == ' ') continue;
    if (c == '1') {
      armPharmacyLoad("N104", lastUid, "Room 101");
      Serial.println("[SERIAL] Armed PHARMACY_LOAD (expectedUid = lastUid)");
    } else if (c == '2') {
      lockForTransit();
      Serial.println("[SERIAL] Locked");
    } else if (c == '3') {
      enterArrived();
      Serial.println("[SERIAL] Entered AWAITING_PICKUP");
    } else if (c == '4') {
      unlockForPickup("PIN");
      Serial.println("[SERIAL] Unlocked via PIN");
    } else if (c == '0') {
      resetToIdle();
      Serial.println("[SERIAL] Reset to IDLE");
    } else if (c == 's') {
      Serial.println(buildStatusJson());
    }
    renderOled(true);
  }
}

// -------------------- SETUP & LOOP --------------------
void setup() {
  Serial.begin(115200);
  delay(200);
  Serial.println("\n=== ROVER ESP32 MEDICINE BAY STARTING ===");

  pinMode(BUTTON_PIN, INPUT_PULLUP);
  pinMode(BUZZER_PIN, OUTPUT);
  digitalWrite(BUZZER_PIN, LOW);

  // Servo initial lock position
  moveServoLock(true);

  // OLED init
  Wire.begin(OLED_SDA_PIN, OLED_SCL_PIN);
  oledReady = display.begin(SSD1306_SWITCHCAPVCC, OLED_ADDR);
  if (oledReady) {
    if (OLED_DRIVER_SH1106) {
      sh1106Init();
      Serial.println("[OLED] SH1106 mode initialized at 0x3C");
    } else {
      Serial.println("[OLED] SSD1306 ready at 0x3C");
    }
    display.clearDisplay();
    display.setTextSize(1);
    display.setTextColor(SSD1306_WHITE);
    display.setCursor(0, 18);
    display.println("ROVER MEDICINE BAY");
    display.setCursor(0, 34);
    display.println("Connecting WiFi...");
    oledFlush();
  } else {
    Serial.println("[OLED] SSD1306 NOT FOUND (check SDA=21, SCL=22, 3.3V)");
  }

  // RC522 init
  SPI.begin();
  rfid.PCD_Init();
  byte ver = rfid.PCD_ReadRegister(MFRC522::VersionReg);
  rfidReady = (ver != 0x00 && ver != 0xFF);
  Serial.printf("[RFID] MFRC522 VersionReg=0x%02X -> %s\n", ver, rfidReady ? "READY" : "NOT FOUND (check 3.3V & SPI)");

  setupRoutes();

  // Non-blocking Wi-Fi connect (max 8s so standalone bench tests still work without Wi-Fi)
  if (String(WIFI_SSID) != "YOUR_WIFI_SSID") {
    WiFi.mode(WIFI_STA);
    WiFi.begin(WIFI_SSID, WIFI_PASS);
    Serial.printf("[WIFI] Connecting to %s", WIFI_SSID);
    uint32_t t0 = millis();
    while (WiFi.status() != WL_CONNECTED && (millis() - t0) < 8000) {
      delay(250);
      Serial.print(".");
    }
    Serial.println();
    wifiConnected = (WiFi.status() == WL_CONNECTED);
    if (wifiConnected) {
      Serial.print("[WIFI] Connected! IP = ");
      Serial.println(WiFi.localIP());
      if (MDNS.begin(MDNS_NAME)) {
        Serial.printf("[MDNS] http://%s.local/\n", MDNS_NAME);
      }
      server.begin();
    } else {
      Serial.println("[WIFI] Timed out - continuing in offline standalone mode (will retry)");
    }
  } else {
    Serial.println("[WIFI] Set WIFI_SSID / WIFI_PASS at top of sketch for Wi-Fi control");
  }

  beepScan();
  renderOled(true);
  Serial.println("[READY] Tap NFC card, press Button (GPIO 4), or send Serial 1/2/3/4/0/s");
}

uint32_t lastWifiRetryMs = 0;

void loop() {
  if (String(WIFI_SSID) != "YOUR_WIFI_SSID") {
    if (WiFi.status() == WL_CONNECTED) {
      if (!wifiConnected) {
        wifiConnected = true;
        Serial.print("[WIFI] Reconnected! IP = ");
        Serial.println(WiFi.localIP());
        MDNS.begin(MDNS_NAME);
        server.begin();
        renderOled(true);
      }
      server.handleClient();
    } else {
      wifiConnected = false;
      if (millis() - lastWifiRetryMs >= 10000) {
        lastWifiRetryMs = millis();
        WiFi.reconnect();
      }
    }
  }

  pollSerialCommands();
  pollButton();
  pollRfid();
  updateServoIdleDetach();

  // Auto-lock countdown after nurse unlocks bay
  if (boxState == STATE_OPEN_PICKUP && (millis() - openStartedMs) >= PICKUP_AUTO_LOCK_MS) {
    Serial.println("[PICKUP] 20s timeout -> locking bay");
    lockForTransit();
    setBanner("AUTO-LOCKED", "Pickup complete", 1500);
    renderOled(true);
  }

  renderOled(false);
  delay(10);
}
