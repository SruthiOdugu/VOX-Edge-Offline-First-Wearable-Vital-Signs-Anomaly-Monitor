/*
 * VOX Edge - wearable health monitor (ESP32-S3-DevKitC-1, Mokxi)
 * Author: Sruthi Odugu
 *
 * Libraries (Mokxi library manager):
 *   - Adafruit SSD1306
 *   - Adafruit GFX Library
 *   - SparkFun MAX3010x Pulse and Proximity Sensor Library
 *
 * Pins: LED=2, BUTTON=4 (pull-up), BUZZER=5, I2C SDA=21 / SCL=39
 * I2C: MAX30102 (0x57) + SSD1306 128x64 (0x3C)
 *
 * Design notes:
 *  - loop() never blocks: every task runs on its own millis() timer.
 *  - Sensor is polled every 10 ms and drained with a small per-pass cap.
 *  - HR comes from beat-to-beat intervals + EMA smoothing (fast jump on big changes).
 *  - SpO2 comes from the red/IR AC/DC ratio + EMA smoothing.
 *  - Anomalies are stored in an NVS ring buffer (max 50 entries), cleared on sync.
 */

#include <Arduino.h>
#include <Wire.h>
#include <Preferences.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include "MAX30105.h"
#include "heartRate.h"

#ifndef ESP_ARDUINO_VERSION_MAJOR
#define ESP_ARDUINO_VERSION_MAJOR 2
#endif

// ============================ Configuration ============================
// --- Pins ---
constexpr uint8_t PIN_LED    = 2;
constexpr uint8_t PIN_BUTTON = 4;
constexpr uint8_t PIN_BUZZER = 5;
constexpr uint8_t PIN_SDA    = 21;
constexpr uint8_t PIN_SCL    = 39;

// --- Display ---
constexpr uint8_t OLED_ADDR = 0x3C;
constexpr uint8_t OLED_W    = 128;
constexpr uint8_t OLED_H    = 64;

// --- Timing (ms) ---
constexpr uint32_t SENSOR_POLL_MS = 10;
constexpr uint32_t EVAL_MS        = 250;
constexpr uint32_t OLED_MS        = 375;
constexpr uint32_t TELEMETRY_MS   = 1000;
constexpr uint32_t DEBOUNCE_MS    = 40;
constexpr uint32_t ALERT_MS       = 4000;   // critical alert window
constexpr uint32_t BLINK_MS       = 150;    // LED blink half-period
constexpr uint32_t CRIT_COOLDOWN  = 10000;  // min gap between critical triggers
constexpr uint32_t WARN_COOLDOWN  = 10000;  // min gap between warning logs
constexpr uint32_t HR_REF_MS      = 3000;   // HR delta comparison window
constexpr uint32_t HR_STALE_MS    = 4000;   // no beat for this long -> HR invalid

// --- Sensor / signal ---
constexpr uint32_t FINGER_IR_THRESHOLD = 5000;
constexpr uint8_t  MAX_SAMPLES_PER_POLL = 16;
constexpr uint32_t MIN_BEAT_MS = 270;       // ~222 bpm upper bound
constexpr uint32_t MAX_BEAT_MS = 2500;      // ~24 bpm lower bound
constexpr uint8_t  MIN_STREAK  = 3;         // consecutive beats needed to trust HR
constexpr uint16_t SPO2_WARMUP_SAMPLES = 100;
constexpr float    DC_ALPHA   = 0.005f;
constexpr float    AC_ALPHA   = 0.025f;
constexpr float    HR_ALPHA   = 0.60f;
constexpr float    HR_ALPHA_FAST = 0.85f;   // used when HR jumps > 15 bpm
constexpr float    SPO2_ALPHA = 0.50f;

// --- Thresholds ---
constexpr int HR_CRIT_HIGH   = 130;
constexpr int HR_CRIT_LOW    = 45;
constexpr int HR_NORM_HIGH   = 105;
constexpr int HR_NORM_LOW    = 55;
constexpr int SPO2_CRIT      = 90;   // < 90 critical
constexpr int SPO2_NORM_MIN  = 94;   // < 94 warning
constexpr int HR_DELTA_WARN  = 20;

// --- Buzzer / storage ---
constexpr uint16_t BUZZ_FREQ = 2200;
#if ESP_ARDUINO_VERSION_MAJOR < 3
constexpr uint8_t BUZZ_CH = 0;
#endif
constexpr uint8_t MAX_LOG = 50;

// ============================ Types ============================
enum LinkMode : uint8_t { LINK_OFFLINE, LINK_BLE, LINK_WIFI };
enum VitalState : uint8_t { ST_NO_FINGER, ST_ACQUIRING, ST_NORMAL, ST_WARNING, ST_CRITICAL };
enum Reason : uint8_t {
  RS_NONE, RS_HR_HIGH, RS_HR_LOW, RS_SPO2_LOW,
  RS_HR_ELEVATED, RS_HR_BELOW_REST, RS_SPO2_MILD, RS_HR_DELTA
};

struct LogEntry {            // 12 bytes, stored as a blob in NVS
  uint32_t uptimeS;
  uint8_t  hr;               // 0 = unknown
  uint8_t  spo2;             // 0 = unknown
  uint8_t  severity;         // 1 = warning, 2 = critical
  uint8_t  reason;
  uint8_t  confidence;
  uint8_t  reserved[3];
};

// ============================ Globals ============================
static MAX30105 sensor;
static Adafruit_SSD1306 oled(OLED_W, OLED_H, &Wire, -1);
static Preferences prefs;

static bool sensorOk = false;
static bool oledOk   = false;

// Link / state
static LinkMode   linkMode = LINK_OFFLINE;
static VitalState vState   = ST_NO_FINGER;
static Reason     curReason = RS_NONE;

// Signal processing
static bool     fingerPresent = false;
static uint32_t lastIr = 0, lastRed = 0;
static uint32_t sampleCount = 0;
static uint32_t ivl[3];
static uint8_t  ivlCount = 0, ivlPos = 0;
static float    dcIr = 0, dcRed = 0, acIr2 = 0, acRed2 = 0;
static uint16_t warmSamples = 0;
static uint32_t lastBeatMs = 0;
static float    hrSmooth = 0, spo2Smooth = 0;
static bool     hrValid = false, spo2Valid = false;
static uint8_t  beatStreak = 0;
static int      hrRef = 0, hrDelta = 0;
static bool     hrRefValid = false;
static uint32_t hrRefMs = 0;

// Alert
static bool     alertActive = false;
static uint32_t alertStartMs = 0, lastBlinkMs = 0;
static bool     ledState = false;
static bool     haveCrit = false, haveWarn = false;
static uint32_t lastCritMs = 0, lastWarnMs = 0;

// Log (ring buffer mirrored in RAM counters)
static uint8_t logCount = 0, logHead = 0;

// Scheduler timestamps
static uint32_t tSensor = 0, tEval = 0, tOled = 0, tTelem = 0;
static uint16_t liveTick = 0;
static uint32_t oledLastMs = 0;   // duration of the last OLED redraw

// ============================ Helpers ============================
static const char *reasonText(uint8_t r) {
  switch (r) {
    case RS_HR_HIGH:       return "HR_HIGH";
    case RS_HR_LOW:        return "HR_LOW";
    case RS_SPO2_LOW:      return "SPO2_LOW";
    case RS_HR_ELEVATED:   return "HR_ELEVATED";
    case RS_HR_BELOW_REST: return "HR_BELOW_REST";
    case RS_SPO2_MILD:     return "SPO2_MILD";
    case RS_HR_DELTA:      return "HR_DELTA";
    default:               return "NONE";
  }
}

static const char *stateText(VitalState s) {
  switch (s) {
    case ST_NO_FINGER: return "NO_FINGER";
    case ST_ACQUIRING: return "ACQUIRING";
    case ST_NORMAL:    return "NORMAL";
    case ST_WARNING:   return "WARNING";
    default:           return "CRITICAL";
  }
}

static const char *linkText(LinkMode m) {
  return (m == LINK_BLE) ? "BLE" : (m == LINK_WIFI) ? "WIFI" : "OFFLINE";
}

static uint8_t confidencePct() {
  if (!fingerPresent) return 0;
  uint16_t c = (uint16_t)beatStreak * 20U;
  return (uint8_t)(c > 100U ? 100U : c);
}

static void buzzerSet(bool on) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWriteTone(PIN_BUZZER, on ? BUZZ_FREQ : 0);
#else
  ledcWriteTone(BUZZ_CH, on ? BUZZ_FREQ : 0);
#endif
}

// ============================ NVS log ============================
static void logLoad() {
  logCount = prefs.getUChar("cnt", 0);
  logHead  = prefs.getUChar("head", 0);
  if (logCount > MAX_LOG || logHead >= MAX_LOG) {  // corrupted -> reset
    logCount = 0;
    logHead = 0;
  }
}

static void logEvent(uint8_t severity, Reason reason) {
  LogEntry e = {};
  e.uptimeS    = millis() / 1000UL;
  e.hr         = hrValid   ? (uint8_t)constrain((int)lroundf(hrSmooth), 0, 255)   : 0;
  e.spo2       = spo2Valid ? (uint8_t)constrain((int)lroundf(spo2Smooth), 0, 100) : 0;
  e.severity   = severity;
  e.reason     = (uint8_t)reason;
  e.confidence = confidencePct();

  char key[8];
  snprintf(key, sizeof(key), "e%u", (unsigned)logHead);
  prefs.putBytes(key, &e, sizeof(e));

  logHead = (uint8_t)((logHead + 1) % MAX_LOG);
  if (logCount < MAX_LOG) logCount++;
  prefs.putUChar("head", logHead);
  prefs.putUChar("cnt", logCount);
}

static bool logRead(uint8_t i, LogEntry &e) {   // i = 0 is the oldest entry
  uint8_t idx = (uint8_t)((logHead + MAX_LOG - logCount + i) % MAX_LOG);
  char key[8];
  snprintf(key, sizeof(key), "e%u", (unsigned)idx);
  return prefs.getBytes(key, &e, sizeof(e)) == sizeof(e);
}

static void logPrint(const char *tag) {
  Serial.printf("%s count=%u\n", tag, (unsigned)logCount);
  for (uint8_t i = 0; i < logCount; i++) {
    LogEntry e;
    if (!logRead(i, e)) continue;
    Serial.printf("  [%02u] t=%lus %s reason=%s hr=%u spo2=%u conf=%u%%\n",
                  (unsigned)i, (unsigned long)e.uptimeS,
                  e.severity == 2 ? "CRIT" : "WARN", reasonText(e.reason),
                  (unsigned)e.hr, (unsigned)e.spo2, (unsigned)e.confidence);
  }
}

static void syncLogs() {
  if (linkMode == LINK_OFFLINE) {
    Serial.println(F("SYNC_FAIL offline (BLE_ON / WIFI_ON / press button)"));
    return;
  }
  if (logCount == 0) {
    Serial.println(F("SYNC_OK nothing to send"));
    return;
  }
  uint8_t n = logCount;
  logPrint("SYNC_TX");
  prefs.clear();                // wipe all entries + counters
  logCount = 0;
  logHead = 0;
  Serial.printf("SYNC_OK %u entries sent, flash log cleared\n", (unsigned)n);
}

// ============================ Signal processing ============================
static void resetSignal() {
  dcIr = dcRed = acIr2 = acRed2 = 0;
  warmSamples = 0;
  lastBeatMs = 0;
  hrSmooth = spo2Smooth = 0;
  hrValid = spo2Valid = false;
  beatStreak = 0;
  ivlCount = 0;
  ivlPos = 0;
  hrRef = hrDelta = 0;
  hrRefValid = false;
}

static void onBeat(uint32_t now) {
  if (lastBeatMs != 0) {
    uint32_t d = now - lastBeatMs;
    if (d < MIN_BEAT_MS) return;                 // double detection, ignore
    if (d <= MAX_BEAT_MS) {
      // median of last 3 intervals rejects single early/late beat detections
      ivl[ivlPos] = d;
      ivlPos = (uint8_t)((ivlPos + 1) % 3);
      if (ivlCount < 3) ivlCount++;
      uint32_t m = d;
      if (ivlCount == 3) {
        uint32_t a = ivl[0], b = ivl[1], c = ivl[2];
        uint32_t lo = (a < b) ? a : b, hi = (a < b) ? b : a;
        m = (c < lo) ? lo : (c > hi ? hi : c);
      }
      float inst = 60000.0f / (float)m;
      if (!hrValid) {
        hrSmooth = inst;
        hrValid = true;
      } else {
        float a = (fabsf(inst - hrSmooth) > 15.0f) ? HR_ALPHA_FAST : HR_ALPHA;
        hrSmooth += a * (inst - hrSmooth);
      }
      if (beatStreak < 250) beatStreak++;
    } else {
      beatStreak = 0;                            // gap too long, restart trust
    }
  }
  lastBeatMs = now;
}

static void processSample(uint32_t red, uint32_t ir, uint32_t now) {
  lastIr = ir;
  lastRed = red;
  sampleCount++;

  if (ir <= FINGER_IR_THRESHOLD) {               // finger absent
    if (fingerPresent) resetSignal();
    fingerPresent = false;
    return;
  }
  if (!fingerPresent) {                          // finger just placed
    fingerPresent = true;
    resetSignal();
    dcIr = (float)ir;
    dcRed = (float)red;
  }

  dcIr  += DC_ALPHA * ((float)ir  - dcIr);
  dcRed += DC_ALPHA * ((float)red - dcRed);
  float di = (float)ir  - dcIr;
  float dr = (float)red - dcRed;
  acIr2  += AC_ALPHA * (di * di - acIr2);
  acRed2 += AC_ALPHA * (dr * dr - acRed2);
  if (warmSamples < 65535) warmSamples++;

  if (checkForBeat((int32_t)ir)) onBeat(now);
}

static void pollSensor(uint32_t now) {
  if (!sensorOk) return;
  sensor.check();                                // read FIFO pointers + new samples
  uint8_t n = 0;
  while (sensor.available() && n < MAX_SAMPLES_PER_POLL) {
    uint32_t red = sensor.getFIFORed();
    uint32_t ir  = sensor.getFIFOIR();
    sensor.nextSample();
    processSample(red, ir, now);
    n++;
  }
}

static void updateVitals(uint32_t now) {
  // HR goes stale if beats stop arriving
  if (fingerPresent && hrValid && (now - lastBeatMs) > HR_STALE_MS) {
    hrValid = false;
    beatStreak = 0;
    lastBeatMs = 0;
  }

  // SpO2 from the red/IR AC-DC ratio of R
  if (fingerPresent && warmSamples >= SPO2_WARMUP_SAMPLES && dcIr > 1.0f && dcRed > 1.0f) {
    float acIr  = sqrtf(acIr2);
    float acRed = sqrtf(acRed2);
    if (acIr > 0.01f) {
      float r = (acRed / dcRed) / (acIr / dcIr);
      float inst = constrain(110.0f - 25.0f * r, 70.0f, 100.0f);
      if (!spo2Valid) {
        spo2Smooth = inst;
        spo2Valid = true;
      } else {
        spo2Smooth += SPO2_ALPHA * (inst - spo2Smooth);
      }
    }
  } else if (!fingerPresent) {
    spo2Valid = false;
  }

  // HR delta: compare against the HR seen HR_REF_MS ago
  if (hrValid && beatStreak >= MIN_STREAK) {
    if (now - hrRefMs >= HR_REF_MS) {
      int hr = (int)lroundf(hrSmooth);
      hrDelta = hrRefValid ? abs(hr - hrRef) : 0;
      hrRef = hr;
      hrRefValid = true;
      hrRefMs = now;
    }
  } else if (!hrValid) {
    hrRefValid = false;
    hrDelta = 0;
  }
}

static VitalState classify() {
  curReason = RS_NONE;
  if (!fingerPresent) return ST_NO_FINGER;

  bool hrOk = hrValid && beatStreak >= MIN_STREAK;
  if (!hrOk && !spo2Valid) return ST_ACQUIRING;

  int hr   = (int)lroundf(hrSmooth);
  int spo2 = (int)lroundf(spo2Smooth);

  // Critical
  if (hrOk && hr >= HR_CRIT_HIGH) { curReason = RS_HR_HIGH;  return ST_CRITICAL; }
  if (hrOk && hr <= HR_CRIT_LOW)  { curReason = RS_HR_LOW;   return ST_CRITICAL; }
  if (spo2Valid && spo2 < SPO2_CRIT) { curReason = RS_SPO2_LOW; return ST_CRITICAL; }

  // Warning
  if (hrOk && hr > HR_NORM_HIGH)  { curReason = RS_HR_ELEVATED;   return ST_WARNING; }
  if (hrOk && hr < HR_NORM_LOW)   { curReason = RS_HR_BELOW_REST; return ST_WARNING; }
  if (spo2Valid && spo2 < SPO2_NORM_MIN) { curReason = RS_SPO2_MILD; return ST_WARNING; }
  if (hrOk && hrDelta >= HR_DELTA_WARN)  { curReason = RS_HR_DELTA;  return ST_WARNING; }

  return ST_NORMAL;
}

// ============================ Alerts ============================
static void startAlert(uint32_t now) {
  alertActive = true;
  alertStartMs = now;
  lastBlinkMs = now;
  ledState = true;
  digitalWrite(PIN_LED, HIGH);
  buzzerSet(true);
}

static void stopAlert() {
  alertActive = false;
  ledState = false;
  digitalWrite(PIN_LED, LOW);
  buzzerSet(false);
}

static void updateAlertOutputs(uint32_t now) {
  if (!alertActive) return;
  if ((now - alertStartMs) >= ALERT_MS) {
    stopAlert();
    return;
  }
  if ((now - lastBlinkMs) >= BLINK_MS) {
    lastBlinkMs = now;
    ledState = !ledState;
    digitalWrite(PIN_LED, ledState ? HIGH : LOW);
  }
}

static void handleEvents(uint32_t now) {
  if (vState == ST_CRITICAL) {
    if (!haveCrit || (now - lastCritMs) >= CRIT_COOLDOWN) {
      haveCrit = true;
      lastCritMs = now;
      startAlert(now);
      logEvent(2, curReason);
      Serial.printf("CRITICAL_ALERT reason=%s hr=%d spo2=%d conf=%u%%\n", reasonText(curReason),
                    hrValid ? (int)lroundf(hrSmooth) : 0,
                    spo2Valid ? (int)lroundf(spo2Smooth) : 0, (unsigned)confidencePct());
      if (linkMode != LINK_OFFLINE) syncLogs();   // auto-sync when connected
    }
  } else if (vState == ST_WARNING) {
    if (!haveWarn || (now - lastWarnMs) >= WARN_COOLDOWN) {
      haveWarn = true;
      lastWarnMs = now;
      logEvent(1, curReason);                     // no buzzer for warnings
      Serial.printf("WARN_EVENT reason=%s hr=%d spo2=%d conf=%u%%\n", reasonText(curReason),
                    hrValid ? (int)lroundf(hrSmooth) : 0,
                    spo2Valid ? (int)lroundf(spo2Smooth) : 0, (unsigned)confidencePct());
    }
  }
}

// ============================ Input ============================
static void pollButton(uint32_t now) {
  static bool lastRaw = HIGH, stable = HIGH;
  static uint32_t changedMs = 0;

  bool raw = digitalRead(PIN_BUTTON);
  if (raw != lastRaw) {
    lastRaw = raw;
    changedMs = now;
  }
  if ((now - changedMs) >= DEBOUNCE_MS && raw != stable) {
    stable = raw;
    if (stable == LOW) {                          // pressed
      if (linkMode == LINK_OFFLINE) {
        linkMode = LINK_BLE;
        Serial.println(F("BLE_CONNECTED (simulated by button)"));
      }
      syncLogs();
    }
  }
}

static void handleCommand(const char *cmd) {
  if (!strcmp(cmd, "BLE_ON")) {
    linkMode = LINK_BLE;
    Serial.println(F("LINK=BLE"));
  } else if (!strcmp(cmd, "BLE_OFF")) {
    if (linkMode == LINK_BLE) linkMode = LINK_OFFLINE;
    Serial.printf("LINK=%s\n", linkText(linkMode));
  } else if (!strcmp(cmd, "WIFI_ON")) {
    linkMode = LINK_WIFI;
    Serial.println(F("LINK=WIFI"));
  } else if (!strcmp(cmd, "WIFI_OFF")) {
    if (linkMode == LINK_WIFI) linkMode = LINK_OFFLINE;
    Serial.printf("LINK=%s\n", linkText(linkMode));
  } else if (!strcmp(cmd, "DUMP_LOG")) {
    logPrint("LOG_DUMP");
  } else {
    Serial.println(F("Commands: BLE_ON BLE_OFF WIFI_ON WIFI_OFF DUMP_LOG"));
  }
}

static void pollSerial() {
  static char buf[24];
  static uint8_t len = 0;
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\n' || c == '\r') {
      if (len > 0) {
        buf[len] = '\0';
        handleCommand(buf);
        len = 0;
      }
    } else if (len < sizeof(buf) - 1) {
      buf[len++] = (char)toupper((unsigned char)c);
    }
  }
}

// ============================ Display / telemetry ============================
static void drawOled(uint32_t now) {
  if (!oledOk) return;
  char line[28];
  liveTick++;
  static const char spin[4] = {'|', '/', '-', '\\'};

  oled.clearDisplay();
  oled.setTextSize(1);
  oled.setTextColor(SSD1306_WHITE);

  // Row 0: link mode + live tick
  snprintf(line, sizeof(line), "VOX [%s] %c%u", linkText(linkMode), spin[liveTick & 3], (unsigned)(liveTick % 1000));
  oled.setCursor(0, 0);
  oled.print(line);

  // Row 1: HR + SpO2
  char hrS[8], spS[8];
  if (hrValid && fingerPresent)   snprintf(hrS, sizeof(hrS), "%d", (int)lroundf(hrSmooth));
  else                            snprintf(hrS, sizeof(hrS), "--");
  if (spo2Valid && fingerPresent) snprintf(spS, sizeof(spS), "%d%%", (int)lroundf(spo2Smooth));
  else                            snprintf(spS, sizeof(spS), "--");
  snprintf(line, sizeof(line), "HR:%s SpO2:%s", hrS, spS);
  oled.setCursor(0, 10);
  oled.print(line);

  // Row 2: state
  snprintf(line, sizeof(line), "State:%s", stateText(vState));
  oled.setCursor(0, 20);
  oled.print(line);

  // Row 3: trigger reason
  snprintf(line, sizeof(line), "Why:%s", reasonText(curReason));
  oled.setCursor(0, 30);
  oled.print(line);

  // Row 4: confidence + flash log count
  snprintf(line, sizeof(line), "Conf:%u%% Log:%u/%u", (unsigned)confidencePct(), (unsigned)logCount, (unsigned)MAX_LOG);
  oled.setCursor(0, 40);
  oled.print(line);

  // Row 5: alert / cooldown
  if (alertActive) {
    snprintf(line, sizeof(line), "ALERT %us left", (unsigned)((ALERT_MS - (now - alertStartMs) + 999) / 1000));
  } else if (haveCrit && (now - lastCritMs) < CRIT_COOLDOWN) {
    snprintf(line, sizeof(line), "Cooldown %us", (unsigned)((CRIT_COOLDOWN - (now - lastCritMs) + 999) / 1000));
  } else {
    snprintf(line, sizeof(line), "Monitoring");
  }
  oled.setCursor(0, 50);
  oled.print(line);

  // Row 6: uptime
  uint32_t s = now / 1000UL;
  snprintf(line, sizeof(line), "Up %02lu:%02lu:%02lu", (unsigned long)(s / 3600), (unsigned long)((s / 60) % 60), (unsigned long)(s % 60));
  oled.setCursor(0, 57);
  oled.print(line);

  oled.display();
}

static void printTelemetry() {
  static uint32_t lastSamples = 0;
  uint32_t sps = sampleCount - lastSamples;      // measured samples/sec from the sensor
  lastSamples = sampleCount;
  Serial.printf("T ir=%lu red=%lu sps=%lu warm=%u dcRed=%.0f acIr=%.2f acRed=%.2f "
                "hr=%d spo2=%d state=%s conf=%u%% log=%u oled=%lums\n",
                (unsigned long)lastIr, (unsigned long)lastRed, (unsigned long)sps,
                (unsigned)warmSamples, (double)dcRed, (double)sqrtf(acIr2), (double)sqrtf(acRed2),
                hrValid ? (int)lroundf(hrSmooth) : 0,
                spo2Valid ? (int)lroundf(spo2Smooth) : 0,
                stateText(vState), (unsigned)confidencePct(), (unsigned)logCount,
                (unsigned long)oledLastMs);
}

// ============================ Setup / loop ============================
void setup() {
  Serial.begin(115200);
  pinMode(PIN_LED, OUTPUT);
  digitalWrite(PIN_LED, LOW);
  pinMode(PIN_BUTTON, INPUT_PULLUP);

#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttach(PIN_BUZZER, BUZZ_FREQ, 8);
#else
  ledcSetup(BUZZ_CH, BUZZ_FREQ, 8);
  ledcAttachPin(PIN_BUZZER, BUZZ_CH);
#endif
  buzzerSet(false);

  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.setClock(400000);

  oledOk = oled.begin(SSD1306_SWITCHCAPVCC, OLED_ADDR);
  if (oledOk) {
    oled.clearDisplay();
    oled.setTextSize(1);
    oled.setTextColor(SSD1306_WHITE);
    oled.setCursor(0, 0);
    oled.print(F("VOX Edge booting..."));
    oled.display();
  } else {
    Serial.println(F("WARN: SSD1306 not found"));
  }

  sensorOk = sensor.begin(Wire, I2C_SPEED_FAST);
  if (sensorOk) {
    // LED 0x1F, avg 1, red+IR, 100 sps, 411us, 4096 nA range
    sensor.setup(0x1F, 1, 2, 100, 411, 4096);
  } else {
    Serial.println(F("ERROR: MAX30102 not found"));
  }

  prefs.begin("voxlog", false);
  logLoad();

  Serial.println(F("VOX Edge ready. Commands: BLE_ON BLE_OFF WIFI_ON WIFI_OFF DUMP_LOG"));
  Serial.printf("Flash log entries: %u/%u\n", (unsigned)logCount, (unsigned)MAX_LOG);
}

void loop() {
  uint32_t now = millis();

  pollSerial();
  pollButton(now);

  if (now - tSensor >= SENSOR_POLL_MS) {
    tSensor = now;
    pollSensor(now);
  }

  if (now - tEval >= EVAL_MS) {
    tEval = now;
    updateVitals(now);
    vState = classify();
    handleEvents(now);
  }

  updateAlertOutputs(now);

  if (now - tOled >= OLED_MS) {
    tOled = now;
    drawOled(now);
    oledLastMs = millis() - now;
  }

  if (now - tTelem >= TELEMETRY_MS) {
    tTelem = now;
    printTelemetry();
  }
}
