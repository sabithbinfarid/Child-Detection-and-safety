/*
 * ============================================================
 *  CHILD DETECTION SYSTEM — ESP32 + SIM900A + HLK-LD2510C
 *  + BLYNK CLOUD DASHBOARD                          (v4)
 * ============================================================
 *
 *  STAGED ALERT TIMELINE (all timers reset if condition breaks):
 *
 *   <  20 s  →  Not considered a detection (timer running)
 *   ≥  20 s  →  CHILD CONFIRMED  — buzzer beeps 1 s
 *               → Temperature monitoring BEGINS from this point
 *   ≥  30 s  →  Telegram message sent
 *   ≥  40 s  →  SMS sent to phone
 *   ≥  50 s  →  Phone call made
 *
 *  Each staged milestone fires ONCE per detection session.
 *  If the condition drops at any point the timer fully resets
 *  and all milestone flags clear — the sequence starts over.
 *
 *  DETECTION CONDITION (ALL must be true simultaneously):
 *   • Sonar distance < 6 cm
 *   • HLK-LD2510C OUT pin HIGH  (living body present)
 *   • ALL three IR sensors HIGH (no object blocking)
 *   • Seatbelt pin HIGH         (buckled)
 *
 *  TEMPERATURE DANGER (starts ONLY after buzzer fires at 20 s):
 *   • Checked every scan cycle while childConfirmed == true
 *   • If temp > 40 °C:
 *       – Fan turns ON immediately
 *       – Danger alert (Telegram + SMS + Call) sent immediately
 *       – Alert repeats every ALERT_COOLDOWN ms while temp stays high
 *         AND child is still detected
 *   • When temp drops back to safe:
 *       – Fan turns OFF
 *       – One "temperature safe" notification sent
 *   • When child leaves vehicle:
 *       – Fan forced OFF, all temp state fully reset
 *
 *  BLYNK VIRTUAL PIN MAPPING:
 *   V0  — Sonar distance (cm)         [Value Display / Gauge]
 *   V1  — Temperature (°C)            [Value Display / Gauge]
 *   V2  — Child detected (0/1)        [LED widget]
 *   V3  — Seatbelt buckled (0/1)      [LED widget]
 *   V4  — mmWave human detected (0/1) [LED widget]
 *   V5  — IR sensors clear (0/1)      [LED widget]
 *   V6  — Fan status (0/1)            [LED widget]
 *   V7  — Alert level (0/1/2)         [Value Display]
 *            0 = No child  |  1 = Child safe  |  2 = TEMP DANGER
 *   V8  — Notification log            [Terminal widget]
 *
 * ============================================================
 */

// ─── Blynk Config (MUST be before includes) ───────────────
#define BLYNK_TEMPLATE_ID   "TMPL6FvC8obXV"
#define BLYNK_TEMPLATE_NAME "child detection"
#define BLYNK_AUTH_TOKEN    "yBU0Unn-2vNdq6tXYuhXiLMcdlS5XmtH"
#define BLYNK_PRINT Serial

#include <WiFi.h>
#include <HTTPClient.h>
#include <DHT.h>
#include <HardwareSerial.h>
#include <BlynkSimpleEsp32.h>

// ─── WiFi ─────────────────────────────────────────────────
const char* ssid     = "x";
const char* password = "11111111";

// ─── Telegram ─────────────────────────────────────────────
const String BOT_TOKEN = "8630981589:AAHlJc0CYDtlgP4wNQ1aYN1IG6klvTGQS9s";
const String CHAT_ID   = "5582619977";

// ─── GSM SIM900A (UART1) ──────────────────────────────────
HardwareSerial gsmSerial(1);
#define GSM_RX_PIN   16
#define GSM_TX_PIN   17
#define GSM_BAUD     9600
const char PHONE_NUMBER[] = "+8801310348357";

// ─── HLK-LD2510C mmWave Radar (UART2) ─────────────────────
HardwareSerial radarSerial(2);
#define RADAR_RX_PIN   22
#define RADAR_TX_PIN   21
#define RADAR_OUT_PIN  18
#define RADAR_BAUD     115200

// ─── IR Sensors ───────────────────────────────────────────
#define IR1_PIN  15
#define IR2_PIN  23
#define IR3_PIN  33

// ─── DHT11 Temperature Sensor ─────────────────────────────
#define DHT_PIN   32
#define DHT_TYPE  DHT11
DHT dht(DHT_PIN, DHT_TYPE);

// ─── HC-SR04 Ultrasonic Sonar ─────────────────────────────
#define TRIG_PIN  4
#define ECHO_PIN  19

// ─── Fan & Buzzer ─────────────────────────────────────────
#define FAN_PIN     27
#define BUZZER_PIN  26

// ─── TTP223 Seatbelt Touch Sensor ─────────────────────────
#define SEATBELT_PIN  25

// ─── Thresholds & Timings ─────────────────────────────────
const float          CHILD_DISTANCE_CM   = 6.0;
const float          DANGER_TEMP_C       = 40.0;
const unsigned long  SCAN_INTERVAL       = 2000;   // sensor poll interval (ms)
const unsigned long  ALERT_COOLDOWN      = 60000;  // temp re-alert cooldown (ms)
const unsigned long  BLYNK_INTERVAL      = 3000;   // Blynk push interval (ms)

// ── Staged alert milestones (ms from detectStartMs) ───────
const unsigned long  MS_CONFIRM          = 20000;  // buzzer + temp monitoring begins
const unsigned long  MS_TELEGRAM         = 30000;  // Telegram message
const unsigned long  MS_SMS              = 40000;  // SMS to phone
const unsigned long  MS_CALL             = 50000;  // phone call

// ─── Blynk Virtual Pins ───────────────────────────────────
#define VPIN_SONAR      V0
#define VPIN_TEMP       V1
#define VPIN_CHILD      V2
#define VPIN_SEATBELT   V3
#define VPIN_MMWAVE     V4
#define VPIN_IR         V5
#define VPIN_FAN        V6
#define VPIN_ALERT_LVL  V7
#define VPIN_LOG        V8

// ─── Blynk Terminal widget ────────────────────────────────
WidgetTerminal terminal(VPIN_LOG);

// ─── Detection state ──────────────────────────────────────
bool          rawDetecting    = false;  // raw condition currently true?
unsigned long detectStartMs   = 0;     // millis() when raw condition first went true

// ── Per-session milestone flags (reset when timer resets) ─
bool          mBuzzDone       = false;  // buzzer fired at 20 s?
bool          mTelegramDone   = false;  // Telegram sent at 30 s?
bool          mSmsDone        = false;  // SMS sent at 40 s?
bool          mCallDone       = false;  // call made at 50 s?

// ── Child-confirmed flag ───────────────────────────────────
// Set true at 20 s. Also acts as the GATE for temperature
// monitoring — temp is only checked when this is true.
bool          childConfirmed  = false;

// ── Temperature alert state ───────────────────────────────
// tempDanger      : true while temp is currently above threshold
// tempAlertSent   : true after first danger alert in this episode
// lastTempAlertMs : timestamp of the last danger alert (for cooldown)
// tempSafeMsgSent : prevents duplicate "back to safe" messages
bool          tempDanger      = false;
bool          tempAlertSent   = false;
unsigned long lastTempAlertMs = 0;
bool          tempSafeMsgSent = false;

// ── Loop timing ───────────────────────────────────────────
unsigned long lastScanMs  = 0;
unsigned long lastBlynkMs = 0;

// ─── Forward Declarations ─────────────────────────────────
float  readSonarCM();
bool   mmWaveDetectsHuman();
bool   allIRClear();
bool   isSeatbeltBuckled();
void   buzzOnce();
void   sendSMS(String message);
void   makeCall(int ringSeconds = 20);
void   sendTelegram(String message);
String urlEncode(String str);
void   initGSM();
void   sendCmd(const char* cmd, int waitMs = 1000);
String readGSMUntil(unsigned long timeoutMs);
bool   waitForGSMToken(const char* token, unsigned long timeoutMs);
void   runDetectionCycle();
void   resetDetectionTimer();
void   handleTemperature(float tempC, unsigned long nowMs);
void   pushToBlynk(float dist, float tempC, bool human,
                   bool irClear, bool beltOn, bool child, int alertLvl);

// ═════════════════════════════════════════════════════════
//  SETUP
// ═════════════════════════════════════════════════════════
void setup() {
  Serial.begin(115200);
  Serial.println("\n=== Child Detection System Booting (v4) ===");

  pinMode(RADAR_OUT_PIN, INPUT);
  pinMode(IR1_PIN,       INPUT);
  pinMode(IR2_PIN,       INPUT);
  pinMode(IR3_PIN,       INPUT);
  pinMode(SEATBELT_PIN,  INPUT);
  pinMode(TRIG_PIN,      OUTPUT);
  pinMode(ECHO_PIN,      INPUT);
  pinMode(FAN_PIN,       OUTPUT);
  pinMode(BUZZER_PIN,    OUTPUT);

  digitalWrite(FAN_PIN,    LOW);
  digitalWrite(BUZZER_PIN, LOW);
  digitalWrite(TRIG_PIN,   LOW);

  dht.begin();

  gsmSerial.begin(GSM_BAUD, SERIAL_8N1, GSM_RX_PIN, GSM_TX_PIN);
  delay(3000);
  initGSM();

  radarSerial.begin(RADAR_BAUD, SERIAL_8N1, RADAR_RX_PIN, RADAR_TX_PIN);

  Serial.println("[Blynk] Connecting...");
  Blynk.begin(BLYNK_AUTH_TOKEN, ssid, password);
  Serial.println("[Blynk] Connected.");

  terminal.println("=== System v4 booted ===");
  terminal.println("20s: buzzer 1s + temp monitor ON | 30s: TG | 40s: SMS | 50s: Call");
  terminal.println("Temp danger: fan ON + alerts repeat until child leaves.");
  terminal.flush();

  Serial.println("=== System Ready ===\n");
}

// ═════════════════════════════════════════════════════════
//  MAIN LOOP
// ═════════════════════════════════════════════════════════
void loop() {
  Blynk.run();

  unsigned long now = millis();
  if (now - lastScanMs >= SCAN_INTERVAL) {
    lastScanMs = now;
    runDetectionCycle();
  }
}

// ═════════════════════════════════════════════════════════
//  HELPER — reset detection timer & milestone flags only
// ═════════════════════════════════════════════════════════
void resetDetectionTimer() {
  rawDetecting  = false;
  detectStartMs = 0;
  mBuzzDone     = false;
  mTelegramDone = false;
  mSmsDone      = false;
  mCallDone     = false;
}

// ═════════════════════════════════════════════════════════
//  TEMPERATURE HANDLER
//
//  Called every scan cycle ONLY when childConfirmed == true
//  (i.e. only after the 20 s buzzer has already fired once).
//
//  Rules:
//   • temp > DANGER_TEMP_C  → fan ON, send alert immediately,
//                              then repeat every ALERT_COOLDOWN ms
//   • temp drops to safe     → fan OFF, send one "safe" message,
//                              reset so a future spike fires again
// ═════════════════════════════════════════════════════════
void handleTemperature(float tempC, unsigned long nowMs) {

  if (isnan(tempC)) {
    Serial.println("  [Temp] DHT read failed — skipping temp check.");
    return;
  }

  Serial.printf("  [Temp] %.1f C  (threshold: %.1f C)\n", tempC, DANGER_TEMP_C);

  if (tempC > DANGER_TEMP_C) {
    // ── Temp is DANGEROUS ────────────────────────────────

    if (!tempDanger) {
      // First cycle entering danger state
      tempDanger      = true;
      tempSafeMsgSent = false;  // allow "safe" message on next recovery
      Serial.println("  [Temp] *** DANGER THRESHOLD CROSSED ***");
      terminal.println("[TEMP DANGER] Threshold crossed! Fan ON.");
      terminal.flush();
    }

    // Fan ON every cycle while danger persists
    digitalWrite(FAN_PIN, HIGH);

    // Alert: fire immediately first time, then respect cooldown
    bool firstAlert  = !tempAlertSent;
    bool cooldownDue = tempAlertSent && (nowMs - lastTempAlertMs > ALERT_COOLDOWN);

    if (firstAlert || cooldownDue) {
      tempAlertSent   = true;
      lastTempAlertMs = nowMs;

      String msg = "DANGER: Child in vehicle! Temperature: "
                   + String(tempC, 1) + " C — Act immediately!";
      sendTelegram(msg);
      sendSMS(msg);
      makeCall(30);

      Serial.printf("  [Temp ALERT] Sent. Temp=%.1f C (first=%s cooldown=%s)\n",
                    tempC,
                    firstAlert  ? "YES" : "NO",
                    cooldownDue ? "YES" : "NO");
      terminal.println("[TEMP ALERT] " + String(tempC, 1) + " C → TG+SMS+Call sent.");
      terminal.flush();
    }

  } else {
    // ── Temp is SAFE ─────────────────────────────────────

    if (tempDanger) {
      // Transition: danger → safe
      tempDanger    = false;
      tempAlertSent = false;  // allow fresh alerts if temp spikes again

      digitalWrite(FAN_PIN, LOW);  // fan OFF immediately

      // Send one "back to safe" notification per recovery
      if (!tempSafeMsgSent) {
        tempSafeMsgSent = true;
        String msg = "INFO: Vehicle temperature back to safe: "
                     + String(tempC, 1) + " C. Child still detected.";
        sendTelegram(msg);
        sendSMS(msg);
        Serial.println("  [Temp] Back to safe. Fan OFF. Safe-msg sent.");
        terminal.println("[TEMP SAFE] " + String(tempC, 1) + " C — Fan OFF.");
        terminal.flush();
      }

    } else {
      // Continues safe — just keep fan OFF
      digitalWrite(FAN_PIN, LOW);
    }
  }
}

// ═════════════════════════════════════════════════════════
//  DETECTION CYCLE  (runs every SCAN_INTERVAL ms)
// ═════════════════════════════════════════════════════════
void runDetectionCycle() {

  // ── 1. Read all sensors ───────────────────────────────
  float dist    = readSonarCM();
  bool  human   = mmWaveDetectsHuman();
  bool  irClear = allIRClear();
  bool  beltOn  = isSeatbeltBuckled();
  float tempC   = dht.readTemperature();
  unsigned long nowMs = millis();

  Serial.println("--- Sensor Readings ---");
  Serial.printf("  Sonar        : %.1f cm\n", dist);
  Serial.printf("  mmWave OUT   : %s\n",       human   ? "HUMAN"   : "none");
  Serial.printf("  All IR clear : %s\n",       irClear ? "YES"     : "NO");
  Serial.printf("  Seatbelt     : %s\n",       beltOn  ? "BUCKLED" : "OPEN");
  if (!isnan(tempC)) Serial.printf("  Temperature  : %.1f C\n", tempC);

  // ── 2. Evaluate raw detection condition ───────────────
  bool rawNow = (dist < CHILD_DISTANCE_CM) && human && irClear && beltOn;

  // ── 3. Manage sustained-detection timer ───────────────
  if (rawNow) {
    if (!rawDetecting) {
      rawDetecting  = true;
      detectStartMs = nowMs;
      Serial.println("  [Timer] Condition met — countdown started.");
      terminal.println("[TIMER] Condition met. 20s>buzz+temp | 30s>TG | 40s>SMS | 50s>Call");
      terminal.flush();
    }
  } else {
    // Condition dropped — full reset
    if (rawDetecting) {
      unsigned long elapsed = nowMs - detectStartMs;
      Serial.printf("  [Timer] Condition lost after %.1f s — FULL RESET.\n",
                    elapsed / 1000.0f);
      terminal.println("[TIMER] Condition lost — timer & milestones reset.");
      terminal.flush();
    }
    resetDetectionTimer();

    if (childConfirmed) {
      childConfirmed = false;

      // Hard-reset all temperature state
      tempDanger      = false;
      tempAlertSent   = false;
      tempSafeMsgSent = false;

      // Force fan OFF the moment child leaves
      digitalWrite(FAN_PIN, LOW);

      Serial.println("  >>> Child left vehicle. Fan OFF. Full reset. <<<\n");
      terminal.println("[INFO] Child left vehicle. Fan OFF. Full reset.");
      terminal.flush();
    }

    pushToBlynk(dist, tempC, human, irClear, beltOn, false, 0);
    return;
  }

  // ── 4. Calculate elapsed time since first detection ───
  unsigned long elapsed = nowMs - detectStartMs;
  Serial.printf("  [Timer] Elapsed: %lu s\n", elapsed / 1000UL);

  // Before 20 s: waiting period — NO temperature check yet
  if (elapsed < MS_CONFIRM) {
    unsigned long secsLeft = (MS_CONFIRM - elapsed) / 1000UL;
    Serial.printf("  [Timer] Waiting for confirmation... %lu s remaining.\n", secsLeft);
    pushToBlynk(dist, tempC, human, irClear, beltOn, false, 0);
    return;
  }

  // ════════════════════════════════════════════════════
  //  ≥ 20 s — CHILD CONFIRMED
  //  Temperature monitoring is now active every cycle.
  // ════════════════════════════════════════════════════
  childConfirmed = true;
  Serial.println("  >>> CHILD CONFIRMED — temp monitoring active <<<");

  // ── Milestone A: 20 s → Buzzer 1 s (fires only once) ──
  if (!mBuzzDone) {
    mBuzzDone = true;
    buzzOnce();                          // blocks 1 s, then buzzer goes LOW
    Serial.println("  [20s] Buzzer fired (1s). Temp monitoring now active.");
    terminal.println("[20s] Child CONFIRMED — buzzer 1s. Temp monitoring ON.");
    terminal.flush();
  }

  // ── Milestone B: 30 s → Telegram ─────────────────────
  if (elapsed >= MS_TELEGRAM && !mTelegramDone) {
    mTelegramDone = true;
    sendTelegram("Alert: Child detected inside the vehicle for 30+ seconds (seatbelt buckled)!");
    Serial.println("  [30s] Telegram sent.");
    terminal.println("[30s] Telegram alert sent.");
    terminal.flush();
  }

  // ── Milestone C: 40 s → SMS ───────────────────────────
  if (elapsed >= MS_SMS && !mSmsDone) {
    mSmsDone = true;
    sendSMS("Alert: Child detected inside the vehicle for 40+ seconds (seatbelt buckled)!");
    Serial.println("  [40s] SMS sent.");
    terminal.println("[40s] SMS sent to phone.");
    terminal.flush();
  }

  // ── Milestone D: 50 s → Phone call ───────────────────
  if (elapsed >= MS_CALL && !mCallDone) {
    mCallDone = true;
    makeCall();
    Serial.println("  [50s] Phone call made.");
    terminal.println("[50s] Phone call initiated.");
    terminal.flush();
  }

  // ── 5. Continuous temperature check ───────────────────
  // Only reaches here after mBuzzDone == true (20 s passed).
  // handleTemperature() owns the fan pin and all temp alerts.
  handleTemperature(tempC, nowMs);

  int alertLvl = tempDanger ? 1 : 0;
  pushToBlynk(dist, tempC, human, irClear, beltOn, true, alertLvl);
}

// ═════════════════════════════════════════════════════════
//  PUSH ALL SENSOR DATA TO BLYNK
// ═════════════════════════════════════════════════════════
void pushToBlynk(float dist, float tempC, bool human,
                 bool irClear, bool beltOn, bool child, int alertLvl) {

  if (millis() - lastBlynkMs < BLYNK_INTERVAL) return;
  lastBlynkMs = millis();

  Blynk.virtualWrite(VPIN_SONAR,     dist);
  Blynk.virtualWrite(VPIN_TEMP,      isnan(tempC) ? 0 : tempC);
  Blynk.virtualWrite(VPIN_CHILD,     child   ? 1 : 0);
  Blynk.virtualWrite(VPIN_SEATBELT,  beltOn  ? 1 : 0);
  Blynk.virtualWrite(VPIN_MMWAVE,    human   ? 1 : 0);
  Blynk.virtualWrite(VPIN_IR,        irClear ? 1 : 0);
  Blynk.virtualWrite(VPIN_FAN,       (digitalRead(FAN_PIN) == HIGH) ? 1 : 0);
  Blynk.virtualWrite(VPIN_ALERT_LVL, alertLvl);
}

// ═════════════════════════════════════════════════════════
//  SENSOR FUNCTIONS
// ═════════════════════════════════════════════════════════
float readSonarCM() {
  digitalWrite(TRIG_PIN, LOW);  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH); delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);
  long duration = pulseIn(ECHO_PIN, HIGH, 50000);
  return duration * 0.0343f / 2.0f;
}

bool mmWaveDetectsHuman() { return (digitalRead(RADAR_OUT_PIN) == HIGH); }

bool allIRClear() {
  return (digitalRead(IR1_PIN) == HIGH)
      && (digitalRead(IR2_PIN) == HIGH)
      && (digitalRead(IR3_PIN) == HIGH);
}

bool isSeatbeltBuckled() { return (digitalRead(SEATBELT_PIN) == HIGH); }

// ═════════════════════════════════════════════════════════
//  BUZZER — single 1-second beep (child confirmation only)
// ═════════════════════════════════════════════════════════
void buzzOnce() {
  digitalWrite(BUZZER_PIN, HIGH);
  delay(1000);
  digitalWrite(BUZZER_PIN, LOW);
}

// ═════════════════════════════════════════════════════════
//  GSM / SMS / CALL
// ═════════════════════════════════════════════════════════
void sendCmd(const char* cmd, int waitMs) {
  gsmSerial.println(cmd);
  delay(waitMs);
  while (gsmSerial.available()) Serial.write(gsmSerial.read());
}

String readGSMUntil(unsigned long timeoutMs) {
  String out = "";
  unsigned long start = millis();
  while (millis() - start < timeoutMs) {
    while (gsmSerial.available()) {
      char c = gsmSerial.read();
      out += c;
      Serial.write(c);
    }
  }
  return out;
}

bool waitForGSMToken(const char* token, unsigned long timeoutMs) {
  String out = "";
  unsigned long start = millis();
  while (millis() - start < timeoutMs) {
    while (gsmSerial.available()) {
      char c = gsmSerial.read();
      out += c;
      Serial.write(c);
      if (out.indexOf(token)   != -1) return true;
      if (out.indexOf("ERROR") != -1) return false;
    }
  }
  return false;
}

void initGSM() {
  Serial.println("[GSM] Initialising SIM900A...");
  sendCmd("AT",        1500);
  sendCmd("ATE0",      1000);
  sendCmd("AT+CPIN?",  1000);
  sendCmd("AT+CSQ",    1000);
  sendCmd("AT+CREG?",  1000);
  sendCmd("AT+CMGF=1", 1000);
  Serial.println("[GSM] Init done.\n");
}

void sendSMS(String message) {
  Serial.println("[GSM] Sending SMS...");
  while (gsmSerial.available()) gsmSerial.read();
  gsmSerial.println("AT+CMGF=1");
  if (!waitForGSMToken("OK", 3000)) { Serial.println("[GSM] SMS FAILED"); return; }
  gsmSerial.print("AT+CMGS=\"");
  gsmSerial.print(PHONE_NUMBER);
  gsmSerial.println("\"");
  if (!waitForGSMToken(">", 5000))  { Serial.println("[GSM] SMS FAILED"); return; }
  gsmSerial.print(message);
  gsmSerial.write(26);
  if (waitForGSMToken("+CMGS:", 15000)) Serial.println("[GSM] SMS sent.");
  else { Serial.println("[GSM] SMS FAILED."); readGSMUntil(1000); }
}

void makeCall(int ringSeconds) {
  Serial.printf("[GSM] Calling %s for %ds...\n", PHONE_NUMBER, ringSeconds);
  while (gsmSerial.available()) gsmSerial.read();
  gsmSerial.print("ATD");
  gsmSerial.print(PHONE_NUMBER);
  gsmSerial.println(";");
  if (!waitForGSMToken("OK", 5000)) { Serial.println("[GSM] Call FAILED."); return; }
  Serial.println("[GSM] Ringing...");
  unsigned long callStart = millis();
  bool hungUpEarly = false;
  while (millis() - callStart < (unsigned long)ringSeconds * 1000UL) {
    if (gsmSerial.available()) {
      String resp = readGSMUntil(200);
      if (resp.indexOf("NO CARRIER") != -1 || resp.indexOf("BUSY") != -1) {
        Serial.println("[GSM] Call ended by remote.");
        hungUpEarly = true;
        break;
      }
    }
    delay(200);
  }
  if (!hungUpEarly) {
    gsmSerial.println("ATH");
    waitForGSMToken("OK", 3000);
    Serial.println("[GSM] Call ended.");
  }
}

// ═════════════════════════════════════════════════════════
//  TELEGRAM
// ═════════════════════════════════════════════════════════
String urlEncode(String str) {
  String out = "";
  for (int i = 0; i < (int)str.length(); i++) {
    char c = str[i];
    if (isAlphaNumeric(c) || c == '-' || c == '_' || c == '.' || c == '~') {
      out += c;
    } else if (c == ' ') {
      out += '+';
    } else {
      char buf[4];
      sprintf(buf, "%%%02X", (unsigned char)c);
      out += buf;
    }
  }
  return out;
}

void sendTelegram(String message) {
  if (WiFi.status() != WL_CONNECTED) { Serial.println("[Telegram] No WiFi."); return; }
  HTTPClient http;
  String url = "https://api.telegram.org/bot" + BOT_TOKEN
             + "/sendMessage?chat_id=" + CHAT_ID
             + "&text=" + urlEncode(message);
  http.begin(url);
  int code = http.GET();
  if (code == 200) Serial.println("[Telegram] Sent.");
  else             Serial.printf("[Telegram] Failed. Code: %d\n", code);
  http.end();
}
