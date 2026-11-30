// Ultrasonic check (stage 7.4, gate 4) with the LCD + buzzer web panel, for the AI-Thinker ESP32-CAM.
// HC-SR04 on the remote mini-board: TRIG from GPIO2 (CW13 -> XA3), raw 5 V ECHO on XB1 -> CW16 ->
// R:J10, divided by R5-R9 to about 3.0 V, then R:F16 -> CW17 -> GPIO15. The same page as
// lcd_buzzer_web (your own LCD text, short beeps) shows the live distance, so one page confirms that
// wiring 7.4 broke neither the LCD (7.3) nor the buzzer (7.5).
//
// Gate 4 first (page 7.9): the divider check with CW17 unplugged at R:E4 and R9's lead in R-:21.
// This sketch keeps triggering every 100 ms in that state, so the junction R:G16 can be measured
// (nominal 3.0 V for a 5 V ECHO; a normal meter shows an average and can miss short pulses). GPIO15
// then floats, so "no echo" is expected. Reconnect CW17 only with the power off.
//
// Arduino IDE 2: choose board "AI Thinker ESP32-CAM" once for this new sketch folder.
//   partitions.csv keeps the OTA layout and ArduinoOTA stays in. secrets.h = ota_baseline's file.
// Wi-Fi upload: Sketch > Export Compiled Binary, then in PowerShell in the project folder:
//   .\tools\ota-upload.ps1 ultrasonic_check
//
// Web page: http://<OTA_HOST>.local/ (no password: use on your own network only).
//   POST /text    l1, l2 (at most 16 characters each), beep=1 for a short beep
//   POST /screen  action=clear | ip | distance
//   POST /buzz    pattern=beep | double | alert | custom (ms 20-500, count 1-5) | stop
//   GET  /status  JSON (the page polls it for the live distance)      GET /log   recent log lines
//
// Distance = sensor-to-reflector gap, not the torso distance (no mounting offset applied). Timeouts,
// out-of-range widths and an echo line already HIGH count as invalid cycles, never as a distance;
// with no valid reading in the last second the distance is "unavailable".
// Buzzer: active type, DC drive (GPIO12 HIGH = sound), every beep ended by esp_timer; rated current
// still unconfirmed (driver review covers <= 30 mA). LCD: 16 characters per row, printable ASCII.

#include <Arduino.h>
#include <WiFi.h>
#include <ArduinoOTA.h>
#include <WebServer.h>
#include <Wire.h>
#include <esp_ota_ops.h>
#include <esp_system.h>
#include <esp_timer.h>
#include <stdarg.h>
#include <atomic>
#include <string_view>

// Wi-Fi/OTA settings: secrets.h next to this file (git-ignored), same content as ota_baseline's.
#if __has_include("secrets.h")
#include "secrets.h"
#else
#error "secrets.h missing: copy firmware/ota_baseline/secrets.h into this sketch folder."
#endif

#if !defined(WIFI_SSID) || !defined(WIFI_PASS) || !defined(OTA_HOST) || !defined(OTA_PASS)
#error "secrets.h must define WIFI_SSID, WIFI_PASS, OTA_HOST and OTA_PASS (see secrets.example.h)."
#endif
static_assert(!std::string_view(WIFI_SSID).empty() && std::string_view(WIFI_SSID) != "YOUR_SSID",
              "Fill in WIFI_SSID in secrets.h");
static_assert(!std::string_view(OTA_PASS).empty() && std::string_view(OTA_PASS) != "change-me",
              "Choose your own OTA_PASS in secrets.h");

// ---- Pins (GPIO table in CLAUDE.md and docs/project-context.md) ----
constexpr int PIN_BUZZER = 12;  // R:A6, CW18 -> R10 -> Q3 base. Flash-voltage strap: LOW at reset
                                // (R11 holds it); driven LOW here except during a beep
constexpr int PIN_FLASH  = 4;   // onboard flash LED: keep LOW
constexpr int PIN_SDA    = 13;  // R:A5, CW08 to the Q1 3.3 V side
constexpr int PIN_SCL    = 14;  // R:A3, CW09 to the Q2 3.3 V side
constexpr int PIN_TRIG   = 2;   // R:A2, CW13 -> XA3 -> HC:TRIG. Strapping pin (download mode, only
                                // with GPIO0 LOW): Wi-Fi uploads do not use it. Idle LOW.
constexpr int PIN_ECHO   = 15;  // R:A4, CW17 -> R:F16, the divided ECHO (about 3.0 V HIGH). Input
                                // only, no internal pull: the lower leg R7-R9 sets the idle level.
// The microSD driver is never started (GPIO2, 4 and 12-15 are its lines).

// ---- Settings (proposed starting values, not calibrated) ----
constexpr uint32_t I2C_HZ             = 100000;  // gate 5 starting clock (first test passed at it)
constexpr uint16_t I2C_TIMEOUT_MS     = 20;      // per I2C transaction
constexpr uint32_t LCD_BOOT_WAIT_MS   = 500;     // first LCD command after reset: the HD44780 needs
                                                 // > 40 ms after power-up; GPIO14 may toggle at boot
constexpr uint32_t LCD_RETRY_MS       = 5000;    // re-initialise a non-answering LCD this often
constexpr uint32_t LCD_DIST_MS        = 500;     // LCD refresh in distance mode
constexpr uint8_t  LCD_COLS           = 16;
constexpr uint32_t US_INTERVAL_MS     = 100;     // one measurement per 100 ms (HC-SR04: >= 60 ms)
constexpr uint32_t US_TRIG_US         = 12;      // trigger pulse (HC-SR04 needs >= 10 us)
constexpr uint32_t US_TIMEOUT_US      = 30000;   // pulseIn timeout, covers the 4 m echo (~23 ms)
constexpr float    US_PER_CM          = 58.3f;   // echo us per cm of gap, speed of sound at ~20 C
constexpr uint32_t US_MIN_ECHO_US     = (uint32_t)(2 * US_PER_CM);    // 2 cm: HC-SR04 minimum
constexpr uint32_t US_MAX_ECHO_US     = (uint32_t)(400 * US_PER_CM);  // 400 cm: HC-SR04 maximum
constexpr uint8_t  US_WINDOW          = 50;      // cycles kept for the valid/timeout counts
constexpr uint8_t  US_MEDIAN_N        = 5;       // last valid readings used for the median
constexpr uint32_t US_STALE_MS        = 1000;    // no valid reading for this long = unavailable
constexpr uint32_t MIN_PULSE_MS       = 20;      // beep length limits
constexpr uint32_t MAX_PULSE_MS       = 500;
constexpr uint8_t  MAX_COUNT          = 5;
constexpr uint32_t MIN_GAP_MS         = 150;     // gap >= beep and >= this: on at most half the time
constexpr uint32_t COOLDOWN_MS        = 500;     // pause after a pattern before the next is accepted
constexpr uint32_t BACKSTOP_MARGIN_MS = 100;     // loop-side limit = beep length + this
constexpr uint32_t BEEP_MS            = 150;     // preset "Beep": 1 x 150 ms
constexpr uint32_t DOUBLE_MS          = 100;     // preset "Double beep": 2 x 100 ms
constexpr uint32_t ALERT_MS           = 250;     // preset "Alert": 3 x 250 ms
constexpr uint32_t WIFI_RETRY_MS      = 30000;   // reconnect interval while Wi-Fi is down

// ---- PCF8574 port bits on the LCD1602 backpack (mapping confirmed by the 7.3 test) ----
// P0 = RS, P1 = RW (always LOW), P2 = E, P3 = backlight, P4..P7 = D4..D7.
constexpr uint8_t PCF_RS = 0x01;
constexpr uint8_t PCF_E  = 0x04;
constexpr uint8_t PCF_BL = 0x08;

// Writes a text literal to one LCD row; refuses to compile if the literal is over 16 characters.
#define LCD_ROW(row, literal)                                                            \
  do {                                                                                   \
    static_assert(sizeof(literal) - 1 <= LCD_COLS, "LCD text over 16 chars: " literal); \
    lcdPrintRow((row), (literal));                                                       \
  } while (0)

// Stores and shows two text literals; refuses to compile if either is over 16 characters.
#define SET_ROWS(a, b)                                                         \
  do {                                                                         \
    static_assert(sizeof(a) - 1 <= LCD_COLS, "LCD text over 16 chars: " a);    \
    static_assert(sizeof(b) - 1 <= LCD_COLS, "LCD text over 16 chars: " b);    \
    setRows((a), (b));                                                         \
  } while (0)

constexpr char INFO_TITLE[] = "Open in browser:";
static_assert(sizeof(INFO_TITLE) - 1 <= LCD_COLS, "LCD text over 16 chars");

enum ScreenMode : uint8_t { SCREEN_INFO, SCREEN_TEXT, SCREEN_DISTANCE };
enum Outcome : uint8_t { OUT_NONE, OUT_VALID, OUT_TIMEOUT, OUT_RANGE, OUT_BUSY };

struct Job {
  bool active = false;     // a beep pattern is running
  uint32_t onMs = 0;
  uint32_t gapMs = 0;
  uint8_t pulsesLeft = 0;  // beeps not yet started
  char label[40] = "";
};

struct WindowCounts {
  uint8_t valid = 0;
  uint8_t timeout = 0;
  uint8_t range = 0;
  uint8_t busy = 0;
};

WebServer server(80);

// LCD state
bool i2cStarted = false;
bool sdaIdleHigh = false;
bool sclIdleHigh = false;
uint8_t lcdAddr = 0;                       // PCF8574 address found by the scan; 0 = none
bool lcdOk = false;                        // initialised and answering
uint8_t backlightBit = PCF_BL;             // part of every port write
char shown[2][LCD_COLS + 1] = {"", ""};    // what the LCD should show (also the page preview)
ScreenMode screenMode = SCREEN_INFO;       // info = IP address / Wi-Fi state
uint32_t lastLcdTryMs = 0;
uint32_t lastLcdDistMs = 0;
bool restorePending = false;               // redraw `shown` after a temporary OTA message
uint32_t restoreAtMs = 0;
uint32_t i2cOk = 0;
uint32_t i2cFailed = 0;
uint8_t i2cLastError = 0;                  // Wire codes: 2 NACK, 5 timeout, 4 other bus error

// Ultrasonic state
Outcome outcomes[US_WINDOW];               // last US_WINDOW cycles (ring)
uint8_t outcomeNext = 0;
uint8_t outcomeCount = 0;
float validCm[US_MEDIAN_N];                // last valid readings (ring) and when they were taken
uint32_t validAtMs[US_MEDIAN_N];
uint8_t validNext = 0;
uint8_t validCount = 0;
uint32_t usCycles = 0;
uint32_t lastPingMs = 0;
uint32_t lastEchoUs = 0;
Outcome lastOutcome = OUT_NONE;
bool echoIdleHigh = false;                 // GPIO15 level just before the last trigger

// Buzzer state
Job job;
std::atomic<bool> outputOn{false};  // set by the loop at a beep start, cleared by the off-timer
bool pulseRunning = false;          // loop's view: a beep was started and not yet seen ending
uint32_t onSinceMs = 0;
uint32_t gapStartMs = 0;
uint32_t cooldownUntilMs = 0;
esp_timer_handle_t offTimer = nullptr;
bool offTimerOk = false;
uint32_t beepsTotal = 0;

bool netStarted = false;
bool otaActive = false;
int otaStep = -1;
String lastResult = "Ready.";

constexpr size_t LOG_LINES = 40;
constexpr size_t LOG_LEN = 100;
char logRing[LOG_LINES][LOG_LEN];
size_t logNext = 0;
size_t logCount = 0;

// ---------------------------------------------------------------------------------------------
// Log: kept for /log, also printed to Serial (readable only when stacked on the adapter).

void logMsg(const char *fmt, ...) {
  char msg[LOG_LEN - 12];
  va_list args;
  va_start(args, fmt);
  vsnprintf(msg, sizeof msg, fmt, args);
  va_end(args);
  snprintf(logRing[logNext], LOG_LEN, "%8.3f %s", millis() / 1000.0, msg);
  Serial.println(logRing[logNext]);
  logNext = (logNext + 1) % LOG_LINES;
  if (logCount < LOG_LINES) logCount++;
}

String logText() {
  String text;
  text.reserve(logCount * 64);
  const size_t first = (logNext + LOG_LINES - logCount) % LOG_LINES;
  for (size_t i = 0; i < logCount; i++) {
    text += logRing[(first + i) % LOG_LINES];
    text += '\n';
  }
  return text;
}

const char *resetReasonText() {
  switch (esp_reset_reason()) {
    case ESP_RST_POWERON:   return "POWERON";
    case ESP_RST_SW:        return "SOFTWARE";  // e.g. the reboot after a Wi-Fi upload
    case ESP_RST_PANIC:     return "PANIC";
    case ESP_RST_INT_WDT:   return "INT_WDT";
    case ESP_RST_TASK_WDT:  return "TASK_WDT";
    case ESP_RST_WDT:       return "OTHER_WDT";  // seen once after a quick power cycle
    case ESP_RST_BROWNOUT:  return "BROWNOUT";
    case ESP_RST_DEEPSLEEP: return "DEEPSLEEP";
    case ESP_RST_EXT:       return "EXT_PIN";
    default:                return "OTHER";
  }
}

const char *i2cErrorText(uint8_t code) {
  switch (code) {
    case 0:  return "none";
    case 2:  return "NACK";
    case 5:  return "timeout";
    default: return "bus error";
  }
}

// ---------------------------------------------------------------------------------------------
// HD44780 in 4-bit mode through the PCF8574 (same driver as lcd_i2c_check). Transactions are counted.

bool pcfWrite(const uint8_t *bytes, size_t count) {
  Wire.beginTransmission(lcdAddr);
  Wire.write(bytes, count);
  const uint8_t rc = Wire.endTransmission();
  if (rc != 0) {
    i2cFailed++;
    i2cLastError = rc;
    return false;
  }
  i2cOk++;
  return true;
}

// One 4-bit transfer: data set up with E LOW, then E HIGH, then E LOW (the falling edge latches).
bool lcdNibble(uint8_t nibble) {
  const uint8_t b = (uint8_t)(nibble << 4) | backlightBit;
  const uint8_t seq[3] = {b, (uint8_t)(b | PCF_E), b};
  return pcfWrite(seq, 3);
}

// One byte as two nibbles in a single I2C transaction.
bool lcdSend(uint8_t value, uint8_t rs) {
  const uint8_t hi = (value & 0xF0) | rs | backlightBit;
  const uint8_t lo = (uint8_t)(value << 4) | rs | backlightBit;
  const uint8_t seq[6] = {hi, (uint8_t)(hi | PCF_E), hi, lo, (uint8_t)(lo | PCF_E), lo};
  return pcfWrite(seq, 6);
}

bool lcdCommand(uint8_t cmd) {
  if (!lcdSend(cmd, 0)) return false;
  if (cmd <= 0x03) delay(2);  // clear display / return home take up to about 1.6 ms
  return true;
}

// Writes one full 16-cell row: shorter text is padded with spaces, longer text is cut and logged.
// A failed write marks the LCD as not answering; serviceLcd() then re-initialises it.
bool lcdPrintRow(uint8_t row, const char *text) {
  if (!lcdOk) return false;
  size_t len = strlen(text);
  if (len > LCD_COLS) {
    logMsg("LCD row %u cut from %u to 16 characters", (unsigned)row, (unsigned)len);
    len = LCD_COLS;
  }
  bool ok = lcdCommand(0x80 | (row ? 0x40 : 0x00));  // DDRAM address: row 0 at 0x00, row 1 at 0x40
  for (uint8_t col = 0; ok && col < LCD_COLS; col++) {
    ok = lcdSend(col < len ? (uint8_t)text[col] : ' ', PCF_RS);
  }
  if (!ok) {
    lcdOk = false;
    lastLcdTryMs = millis();
    logMsg("LCD write failed (I2C %s); retrying every %lu s", i2cErrorText(i2cLastError),
           (unsigned long)(LCD_RETRY_MS / 1000));
  }
  return ok;
}

// printf-style row; anything over 16 characters is cut and logged by lcdPrintRow().
bool lcdRowf(uint8_t row, const char *fmt, ...) {
  char text[40];
  va_list args;
  va_start(args, fmt);
  vsnprintf(text, sizeof text, fmt, args);
  va_end(args);
  return lcdPrintRow(row, text);
}

// HD44780 "initialization by instruction" (4-bit): works from any state.
bool lcdInit() {
  backlightBit = PCF_BL;
  const uint8_t idle = backlightBit;  // all LCD lines LOW, backlight on
  if (!pcfWrite(&idle, 1)) return false;
  delay(5);
  if (!lcdNibble(0x3)) return false;  // function set, 8-bit
  delay(5);                           // > 4.1 ms
  if (!lcdNibble(0x3)) return false;
  delay(1);                           // > 100 us
  if (!lcdNibble(0x3)) return false;
  delay(1);
  if (!lcdNibble(0x2)) return false;  // switch to 4-bit
  delay(1);
  return lcdCommand(0x28)   // 4-bit, 2 lines, 5x8 dots
      && lcdCommand(0x08)   // display off
      && lcdCommand(0x01)   // clear
      && lcdCommand(0x06)   // entry mode: cursor moves right, no display shift
      && lcdCommand(0x0C);  // display on, cursor off, blink off
}

// Idle-level check, bus recovery and driver start on the explicit pins (as in lcd_i2c_check).
void startI2c() {
  pinMode(PIN_SDA, INPUT);
  pinMode(PIN_SCL, INPUT);
  delay(2);
  sdaIdleHigh = digitalRead(PIN_SDA) == HIGH;
  sclIdleHigh = digitalRead(PIN_SCL) == HIGH;
  if (sclIdleHigh) {
    // Clock out a slave stuck mid-byte, then send a STOP.
    digitalWrite(PIN_SCL, HIGH);  // latch "released" before the open-drain driver is enabled
    pinMode(PIN_SCL, OUTPUT_OPEN_DRAIN);
    for (uint8_t i = 0; i < 9 && digitalRead(PIN_SDA) == LOW; i++) {
      digitalWrite(PIN_SCL, LOW);
      delayMicroseconds(10);
      digitalWrite(PIN_SCL, HIGH);
      delayMicroseconds(10);
    }
    digitalWrite(PIN_SDA, HIGH);
    pinMode(PIN_SDA, OUTPUT_OPEN_DRAIN);
    digitalWrite(PIN_SCL, LOW);
    delayMicroseconds(10);
    digitalWrite(PIN_SDA, LOW);
    delayMicroseconds(10);
    digitalWrite(PIN_SCL, HIGH);
    delayMicroseconds(10);
    digitalWrite(PIN_SDA, HIGH);  // SDA rising while SCL is HIGH = STOP
    delayMicroseconds(10);
    pinMode(PIN_SDA, INPUT);
    pinMode(PIN_SCL, INPUT);
  }
  i2cStarted = Wire.begin(PIN_SDA, PIN_SCL, I2C_HZ);
  if (i2cStarted) Wire.setTimeOut(I2C_TIMEOUT_MS);
  logMsg("I2C: SDA %s, SCL %s at idle; driver %s", sdaIdleHigh ? "HIGH" : "LOW",
         sclIdleHigh ? "HIGH" : "LOW", i2cStarted ? "started at 100 kHz" : "FAILED");
}

// Returns the first PCF8574/PCF8574A address that answers (0x27 first), or 0.
uint8_t findPcf8574() {
  static const uint8_t ADDRS[] = {0x27, 0x20, 0x21, 0x22, 0x23, 0x24, 0x25, 0x26,
                                  0x3F, 0x38, 0x39, 0x3A, 0x3B, 0x3C, 0x3D, 0x3E};
  for (uint8_t a : ADDRS) {
    Wire.beginTransmission(a);
    if (Wire.endTransmission() == 0) return a;
  }
  return 0;
}

// ---------------------------------------------------------------------------------------------
// Ultrasonic (HC-SR04).

// One measurement every US_INTERVAL_MS: trigger pulse on GPIO2, echo width on GPIO15 with a pulseIn
// timeout. A timeout, an out-of-range width or an echo line already HIGH is an invalid cycle.
void serviceUltrasonic() {
  const uint32_t now = millis();
  if (otaActive || now - lastPingMs < US_INTERVAL_MS) return;
  lastPingMs = now;
  usCycles++;
  lastEchoUs = 0;
  echoIdleHigh = digitalRead(PIN_ECHO) == HIGH;
  // Trigger every cycle, even when GPIO15 already reads HIGH, so the sensor keeps pulsing. That is
  // what the gate 4 check at R:G16 needs while CW17 is unplugged (GPIO15 then floats or is pulled up
  // on the board); a busy HC-SR04 simply ignores the extra trigger.
  digitalWrite(PIN_TRIG, HIGH);
  delayMicroseconds(US_TRIG_US);
  digitalWrite(PIN_TRIG, LOW);
  Outcome outcome;
  if (echoIdleHigh) {
    outcome = OUT_BUSY;  // the previous echo is still running, or the line is held HIGH
  } else {
    lastEchoUs = pulseIn(PIN_ECHO, HIGH, US_TIMEOUT_US);
    if (lastEchoUs == 0) {
      outcome = OUT_TIMEOUT;
    } else if (lastEchoUs < US_MIN_ECHO_US || lastEchoUs > US_MAX_ECHO_US) {
      outcome = OUT_RANGE;
    } else {
      outcome = OUT_VALID;
      validCm[validNext] = lastEchoUs / US_PER_CM;
      validAtMs[validNext] = now;
      validNext = (validNext + 1) % US_MEDIAN_N;
      if (validCount < US_MEDIAN_N) validCount++;
    }
  }
  lastOutcome = outcome;
  outcomes[outcomeNext] = outcome;
  outcomeNext = (outcomeNext + 1) % US_WINDOW;
  if (outcomeCount < US_WINDOW) outcomeCount++;
}

WindowCounts windowCounts() {
  WindowCounts c;
  for (uint8_t i = 0; i < outcomeCount; i++) {
    switch (outcomes[i]) {
      case OUT_VALID:   c.valid++; break;
      case OUT_TIMEOUT: c.timeout++; break;
      case OUT_RANGE:   c.range++; break;
      case OUT_BUSY:    c.busy++; break;
      default:          break;
    }
  }
  return c;
}

// Median of the valid readings from the last US_STALE_MS; false when there is none (unavailable).
bool freshMedian(float &cm) {
  float v[US_MEDIAN_N];
  uint8_t n = 0;
  const uint32_t now = millis();
  for (uint8_t i = 0; i < validCount; i++) {
    if (now - validAtMs[i] <= US_STALE_MS) v[n++] = validCm[i];
  }
  if (n == 0) return false;
  for (uint8_t i = 1; i < n; i++) {  // insertion sort, at most 5 values
    const float x = v[i];
    int j = i - 1;
    while (j >= 0 && v[j] > x) {
      v[j + 1] = v[j];
      j--;
    }
    v[j + 1] = x;
  }
  cm = (n % 2) ? v[n / 2] : (v[n / 2 - 1] + v[n / 2]) / 2;
  return true;
}

const char *outcomeText(Outcome o) {
  switch (o) {
    case OUT_VALID:   return "valid";
    case OUT_TIMEOUT: return "timeout";
    case OUT_RANGE:   return "out_of_range";
    case OUT_BUSY:    return "echo_busy";
    default:          return "none";
  }
}

// Summary of the automatic ultrasonic check (gate 4 also needs the R:G16 level check by meter).
const char *usVerdict() {
  const WindowCounts c = windowCounts();
  if (outcomeCount < 10) return "Measuring...";
  if (c.valid == 0 && c.busy * 2 > outcomeCount)
    return "GPIO15 reads HIGH before most triggers. Expected while CW17 is unplugged (GPIO15 then "
           "floats or is pulled up on the board). With CW17 plugged in, the divider output is HIGH "
           "at idle: with the power off, check the lower leg R7-R9 and R9's lead in R-:21, and that "
           "cable B carries ECHO, not 5 V. (Some HC-SR04 boards also hold ECHO HIGH for up to about "
           "200 ms when nothing is in range.)";
  if (c.valid == 0)
    return "No echo on GPIO15. Expected while CW17 is unplugged for the first gate 4 check. "
           "Otherwise, with the power off, check CW17, CW16/XB1, the divider R5-R9, the sensor "
           "supply (CW14/CW15, cable A) and the trigger path CW13/XA3; the HC-SR04 may also not "
           "respond to a 3.3 V trigger.";
  if (c.valid * 5 < outcomeCount * 4)
    return "Echoes arrive, but many cycles fail. Aim the sensor at a flat surface 2 cm to 4 m away "
           "and check the cable joints.";
  return "Echoes arrive: the HC-SR04 answers the 3.3 V trigger and GPIO15 reads the divided echo. "
         "If not done yet, gate 4 still needs the level check at R:G16 with CW17 unplugged.";
}

// ---------------------------------------------------------------------------------------------
// Screen content.

void drawShown() {
  if (lcdPrintRow(0, shown[0])) lcdPrintRow(1, shown[1]);
}

// Stores two rows (each cut to 16 characters, which is logged) and shows them.
void setRows(const char *row1, const char *row2) {
  if (strlen(row1) > LCD_COLS || strlen(row2) > LCD_COLS) logMsg("LCD text cut to 16 characters");
  snprintf(shown[0], sizeof shown[0], "%s", row1);
  snprintf(shown[1], sizeof shown[1], "%s", row2);
  restorePending = false;
  drawShown();
}

void drawInfoScreen() {
  if (WiFi.status() == WL_CONNECTED) {
    setRows(INFO_TITLE, WiFi.localIP().toString().c_str());
  } else {
    SET_ROWS("Wi-Fi: no link", "reconnecting...");
  }
}

void drawDistanceScreen() {
  char row1[24];
  char row2[24];
  float cm = 0;
  if (freshMedian(cm)) {
    snprintf(row1, sizeof row1, "Dist: %.1f cm", cm);  // at most "Dist: 400.0 cm"
  } else {
    snprintf(row1, sizeof row1, "Dist: no reading");
  }
  const WindowCounts c = windowCounts();
  snprintf(row2, sizeof row2, "valid %u of %u", (unsigned)c.valid, (unsigned)outcomeCount);
  if (strcmp(row1, shown[0]) == 0 && strcmp(row2, shown[1]) == 0) return;  // unchanged
  setRows(row1, row2);
}

// Re-initialises a non-answering LCD, restores the screen after an OTA error and refreshes the
// distance screen.
void serviceLcd() {
  const uint32_t now = millis();
  if (restorePending && (int32_t)(now - restoreAtMs) >= 0) {
    restorePending = false;
    drawShown();
  }
  if (screenMode == SCREEN_DISTANCE && !otaActive && now - lastLcdDistMs >= LCD_DIST_MS) {
    lastLcdDistMs = now;
    drawDistanceScreen();
  }
  if (lcdOk || otaActive || !i2cStarted || now - lastLcdTryMs < LCD_RETRY_MS) return;
  lastLcdTryMs = now;
  if (lcdAddr == 0) lcdAddr = findPcf8574();
  if (lcdAddr != 0 && lcdInit()) {
    lcdOk = true;
    logMsg("LCD ready at 0x%02X", lcdAddr);
    drawShown();
  }
}

// ---------------------------------------------------------------------------------------------
// Buzzer (active type: DC). GPIO12 is LOW except during a beep; every beep is ended by offTimer.

void offTimerCallback(void *) {
  digitalWrite(PIN_BUZZER, LOW);
  outputOn = false;  // last: the loop only moves on once the output is already LOW
}

// Ends any pattern at once: timer stopped, GPIO12 LOW.
void stopBuzzer(const char *why) {
  if (offTimerOk) esp_timer_stop(offTimer);  // an error only means it was not running
  digitalWrite(PIN_BUZZER, LOW);
  outputOn = false;
  pulseRunning = false;
  if (job.active) {
    job = Job();
    cooldownUntilMs = millis() + COOLDOWN_MS;
  }
  if (why) logMsg("%s", why);
}

// Next beep of the running pattern. Output on first, then the off-timer, so the timer can never
// fire before the output is on.
void startPulse() {
  digitalWrite(PIN_BUZZER, HIGH);
  outputOn = true;
  pulseRunning = true;
  onSinceMs = millis();
  if (esp_timer_start_once(offTimer, (uint64_t)job.onMs * 1000ULL) != ESP_OK) {
    stopBuzzer("Off-timer did not start, buzzer forced off");
    lastResult = "Buzzer failed: the off-timer did not start (see /log).";
    return;
  }
  job.pulsesLeft--;
  beepsTotal++;
}

// Called from loop(): gaps between beeps, the end of a pattern, and the loop-side backstop.
void serviceBuzzer() {
  if (!job.active) return;
  const uint32_t now = millis();
  if (outputOn) {
    if (now - onSinceMs > job.onMs + BACKSTOP_MARGIN_MS) {  // the off-timer should have ended it
      stopBuzzer("Backstop: a beep ran past its limit, buzzer forced off");
      lastResult = "Buzzer stopped by the loop backstop (see /log).";
    }
    return;
  }
  if (pulseRunning) {  // the off-timer has just ended a beep
    pulseRunning = false;
    gapStartMs = now;
  }
  if (job.pulsesLeft == 0) {
    logMsg("Buzz done: %s", job.label);
    stopBuzzer(nullptr);
    return;
  }
  if (now - gapStartMs >= job.gapMs) startPulse();
}

// Starts a beep pattern if the buzzer is free; returns the message for the page.
String startBuzz(uint32_t onMs, uint8_t count, const char *label) {
  if (!offTimerOk) return "Buzzer disabled: the off-timer is not available.";
  if (job.active) return "Busy: a beep pattern is still running.";
  if ((int32_t)(millis() - cooldownUntilMs) < 0) return "Wait a moment between beeps.";
  job.active = true;
  job.onMs = onMs;
  job.gapMs = onMs > MIN_GAP_MS ? onMs : MIN_GAP_MS;
  job.pulsesLeft = count;
  snprintf(job.label, sizeof job.label, "%s", label);
  startPulse();
  if (!job.active) return lastResult;  // startPulse() failed and stopped the buzzer
  return String("Buzzing: ") + job.label;
}

// ---------------------------------------------------------------------------------------------
// Web pages.

// Keeps printable ASCII; every other character (one UTF-8 sequence) becomes a single '?'.
// Returns false if the result would be longer than 16 characters.
bool sanitizeRow(const String &in, char out[LCD_COLS + 1]) {
  size_t n = 0;
  for (unsigned int i = 0; i < in.length(); i++) {
    const uint8_t c = (uint8_t)in[i];
    if (c >= 0x80 && c < 0xC0) continue;  // UTF-8 continuation byte: its character is already counted
    if (n >= LCD_COLS) return false;
    out[n++] = (c >= 0x20 && c <= 0x7E) ? (char)c : '?';
  }
  out[n] = '\0';
  return true;
}

String htmlEscape(const char *s) {
  String out;
  for (; *s; s++) {
    switch (*s) {
      case '&':  out += "&amp;"; break;
      case '<':  out += "&lt;"; break;
      case '>':  out += "&gt;"; break;
      case '"':  out += "&quot;"; break;
      case '\'': out += "&#39;"; break;
      default:   out += *s; break;
    }
  }
  return out;
}

String jsonEscape(const char *s) {  // input is printable ASCII (LCD text and our own messages)
  String out;
  for (; *s; s++) {
    if (*s == '"' || *s == '\\') out += '\\';
    out += *s;
  }
  return out;
}

const char *jsonBool(bool value) { return value ? "true" : "false"; }

String jsonAddr(uint8_t addr) {
  char text[8];
  snprintf(text, sizeof text, "\"0x%02X\"", addr);
  return String(text);
}

String pageHtml() {
  const unsigned long s = millis() / 1000;
  const WindowCounts c = windowCounts();
  float cm = 0;
  const bool fresh = freshMedian(cm);
  char line[260];
  String h;
  h.reserve(9000);
  h += "<!doctype html><html lang=en><head><meta charset=utf-8>"
       "<meta name=viewport content='width=device-width,initial-scale=1'>"
       "<title>Ultrasonic + LCD + buzzer</title><style>"
       "body{font-family:system-ui,sans-serif;max-width:40rem;margin:1rem auto;padding:0 1rem;"
       "line-height:1.45}h1{font-size:1.3rem}h2{font-size:1.05rem;margin:1.3rem 0 .4rem}"
       ".lcd{display:inline-block;background:#1f4fd1;color:#eef3ff;padding:.5rem .7rem;"
       "border-radius:6px;white-space:pre;font:1.25rem/1.35 ui-monospace,Consolas,monospace}"
       ".lcd.off{background:#666;color:#ddd}.big{font-size:2rem;font-weight:600}"
       "input[type=text]{font:1rem ui-monospace,Consolas,monospace;width:17ch;padding:.3rem}"
       "button{font-size:1rem;padding:.45rem .8rem;margin:.2rem .3rem .2rem 0}form{margin:.3rem 0}"
       ".row{margin:.3rem 0}.note{color:#555;font-size:.9rem}.warn{color:#b00020;font-weight:600}"
       "</style></head><body><h1>Posture monitor: ultrasonic + LCD + buzzer</h1>";

  // Ultrasonic (live: the script at the end polls /status)
  h += "<h2>Ultrasonic (HC-SR04, stage 7.4)</h2><div class=big id=dist>";
  if (fresh) {
    snprintf(line, sizeof line, "%.1f cm", cm);
    h += line;
  } else {
    h += "no reading";
  }
  snprintf(line, sizeof line,
           "</div><p class=note id=raw>Last cycle: %s</p><p class=note id=win>Last %u cycles: %u valid, "
           "%u timeout, %u out of range, %u echo busy</p>",
           outcomeText(lastOutcome), (unsigned)outcomeCount, (unsigned)c.valid, (unsigned)c.timeout,
           (unsigned)c.range, (unsigned)c.busy);
  h += line;
  h += "<p id=uv>";
  h += usVerdict();
  h += "</p><form method=post action=/screen><button name=action value=distance>Show distance on "
       "LCD</button></form>"
       "<p class=note>Distance from the sensor to whatever reflects, not the torso gap (no mounting "
       "offset); median of the valid readings from the last second; speed of sound for about "
       "20 &deg;C; uncalibrated. One trigger every 100 ms on GPIO2, echo read on GPIO15 through the "
       "divider. While CW17 is unplugged for the first gate 4 check, the triggers continue so R:G16 "
       "can be measured; the page then shows no echo or echo busy.</p>";

  // LCD
  h += "<h2>LCD</h2>";
  h += lcdOk ? "<div class=lcd id=lcd>" : "<div class='lcd off' id=lcd>";
  for (int r = 0; r < 2; r++) {
    h += htmlEscape(shown[r]);
    for (size_t i = strlen(shown[r]); i < LCD_COLS; i++) h += ' ';
    if (r == 0) h += '\n';
  }
  h += "</div>";
  if (!lcdOk) {
    h += "<p class=warn>The LCD is not answering. The sketch retries every 5 s; see /log.</p>";
  }
  h += "<form method=post action=/text>";
  for (int r = 0; r < 2; r++) {
    snprintf(line, sizeof line,
             "<div class=row><input type=text name=l%d maxlength=16 autocomplete=off spellcheck=false "
             "placeholder='Line %d' value=\"",
             r + 1, r + 1);
    h += line;
    if (screenMode == SCREEN_TEXT) h += htmlEscape(shown[r]);
    h += "\"></div>";
  }
  h += "<label><input type=checkbox name=beep value=1> Beep when shown</label><br>"
       "<button>Show on LCD</button></form>"
       "<form method=post action=/screen><button name=action value=clear>Clear screen</button>"
       "<button name=action value=ip>Show IP address</button></form>"
       "<p class=note>Up to 16 characters per line. Letters, digits and ASCII punctuation; anything "
       "else shows as ?.</p>";

  // Buzzer
  h += "<h2>Buzzer</h2><form method=post action=/buzz>"
       "<button name=pattern value=beep>Beep</button>"
       "<button name=pattern value=double>Double beep</button>"
       "<button name=pattern value=alert>Alert (3 beeps)</button>"
       "<button name=pattern value=stop>Stop</button></form>"
       "<form method=post action=/buzz><input type=hidden name=pattern value=custom>"
       "<input type=number name=ms min=20 max=500 step=10 value=200 style='width:5.5rem'> ms &times; "
       "<input type=number name=count min=1 max=5 value=1 style='width:3.5rem'> "
       "<button>Buzz</button></form>"
       "<p class=note>Every beep is short and timer-limited: 20 to 500 ms, at most 5 in a row, on at "
       "most half the time. The buzzer's rated current is still unconfirmed.</p>";

  // Status
  h += "<h2>Status</h2><p class=note>Last action: ";
  h += htmlEscape(lastResult.c_str());
  h += "</p>";
  snprintf(line, sizeof line,
           "<p class=note>Wi-Fi %d dBm &middot; up %lu:%02lu:%02lu &middot; I&sup2;C %lu OK, %lu "
           "failed &middot; beeps %lu &middot; last reset: %s</p>",
           (int)WiFi.RSSI(), s / 3600, (s / 60) % 60, s % 60, (unsigned long)i2cOk,
           (unsigned long)i2cFailed, (unsigned long)beepsTotal, resetReasonText());
  h += line;
  if (esp_reset_reason() == ESP_RST_BROWNOUT) {
    h += "<p class=warn>The last reset was a brownout: stop and check the supply (open risk 4).</p>";
  }
  h += "<p class=note><a href=/status>/status</a> &middot; <a href=/log>/log</a></p>";

  // Live update of the distance, counts, verdict and LCD preview (single quotes only in the script)
  h += "<script>"
       "function q(i){return document.getElementById(i);}"
       "function poll(){fetch('/status',{cache:'no-store'}).then(function(r){return r.json();})"
       ".then(function(s){var u=s.ultrasonic;"
       "q('dist').textContent=u.fresh?u.median_cm.toFixed(1)+' cm':'no reading';"
       "q('raw').textContent='Last cycle: '+u.last_outcome.replace(/_/g,' ')"
       "+(u.last_us?', '+u.last_us+' us echo':'');"
       "q('win').textContent='Last '+u.window_count+' cycles: '+u.window_valid+' valid, '"
       "+u.window_timeout+' timeout, '+u.window_range+' out of range, '+u.window_busy+' echo busy';"
       "q('uv').textContent=u.verdict;"
       "q('lcd').textContent=s.lcd.row1.padEnd(16)+'\\n'+s.lcd.row2.padEnd(16);})"
       ".catch(function(){}).finally(function(){setTimeout(poll,700);});}"
       "poll();</script></body></html>";
  return h;
}

String statusJson() {
  const esp_partition_t *running = esp_ota_get_running_partition();
  const WindowCounts c = windowCounts();
  float cm = 0;
  const bool fresh = freshMedian(cm);
  String j;
  j.reserve(1500);
  j += "{\"sketch\":\"ultrasonic_check\",\"uptime_s\":";
  j += String(millis() / 1000);
  j += ",\"reset_reason\":\"";
  j += resetReasonText();
  j += "\",\"running_partition\":\"";
  j += running ? running->label : "?";
  j += "\",\"free_heap\":";
  j += String(ESP.getFreeHeap());
  j += ",\"wifi\":{\"connected\":";
  j += jsonBool(WiFi.status() == WL_CONNECTED);
  j += ",\"ip\":\"";
  j += WiFi.localIP().toString();
  j += "\",\"rssi_dbm\":";
  j += String((int)WiFi.RSSI());
  j += "},\"ultrasonic\":{\"trig_gpio\":2,\"echo_gpio\":15,\"interval_ms\":";
  j += String(US_INTERVAL_MS);
  j += ",\"cycles\":";
  j += String(usCycles);
  j += ",\"fresh\":";
  j += jsonBool(fresh);
  j += ",\"median_cm\":";
  j += fresh ? String(cm, 1) : String("null");
  j += ",\"last_outcome\":\"";
  j += outcomeText(lastOutcome);
  j += "\",\"last_us\":";
  j += String(lastEchoUs);
  j += ",\"echo_idle_high\":";
  j += jsonBool(echoIdleHigh);
  j += ",\"window_count\":";
  j += String(outcomeCount);
  j += ",\"window_valid\":";
  j += String(c.valid);
  j += ",\"window_timeout\":";
  j += String(c.timeout);
  j += ",\"window_range\":";
  j += String(c.range);
  j += ",\"window_busy\":";
  j += String(c.busy);
  j += ",\"verdict\":\"";
  j += jsonEscape(usVerdict());
  j += "\"},\"lcd\":{\"addr\":";
  j += lcdAddr ? jsonAddr(lcdAddr) : String("null");
  j += ",\"ok\":";
  j += jsonBool(lcdOk);
  j += ",\"screen\":\"";
  j += screenMode == SCREEN_TEXT ? "text" : (screenMode == SCREEN_DISTANCE ? "distance" : "info");
  j += "\",\"row1\":\"";
  j += jsonEscape(shown[0]);
  j += "\",\"row2\":\"";
  j += jsonEscape(shown[1]);
  j += "\",\"i2c_ok\":";
  j += String(i2cOk);
  j += ",\"i2c_failed\":";
  j += String(i2cFailed);
  j += ",\"i2c_last_error\":\"";
  j += i2cErrorText(i2cLastError);
  j += "\"},\"buzzer\":{\"state\":\"";
  j += !job.active ? "idle" : (outputOn ? "on" : "between_beeps");
  j += "\",\"pulses_left\":";
  j += String(job.pulsesLeft);
  j += ",\"beeps_total\":";
  j += String(beepsTotal);
  j += ",\"off_timer_ok\":";
  j += jsonBool(offTimerOk);
  j += "},\"last_result\":\"";
  j += jsonEscape(lastResult.c_str());
  j += "\"}";
  return j;
}

// Remembers the result for the page, logs it and sends the browser back to the page.
void finish(const String &msg) {
  lastResult = msg;
  logMsg("%s", msg.c_str());
  server.sendHeader("Location", "/", true);
  server.send(303, "text/plain", msg + "\n");
}

void handleRoot() {
  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "text/html; charset=utf-8", pageHtml());
}

void handleStatus() {
  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "application/json", statusJson());
}

void handleLog() { server.send(200, "text/plain; charset=utf-8", logText()); }

void handleText() {
  char rows[2][LCD_COLS + 1];
  if (!sanitizeRow(server.arg("l1"), rows[0]) || !sanitizeRow(server.arg("l2"), rows[1])) {
    finish("Not shown: each line holds at most 16 characters.");
    return;
  }
  screenMode = SCREEN_TEXT;
  setRows(rows[0], rows[1]);
  String msg = lcdOk ? "Text shown on the LCD." : "Text stored, but the LCD is not answering (see /log).";
  if (server.arg("beep") == "1") {
    const String buzz = startBuzz(BEEP_MS, 1, "beep with new text");
    if (!job.active) {
      msg += " No beep: ";
      msg += buzz;
    }
  }
  finish(msg);
}

void handleScreen() {
  const String action = server.arg("action");
  if (action == "clear") {
    screenMode = SCREEN_TEXT;
    SET_ROWS("", "");
    finish("Screen cleared.");
  } else if (action == "ip") {
    screenMode = SCREEN_INFO;
    drawInfoScreen();
    finish("Showing the IP address.");
  } else if (action == "distance") {
    screenMode = SCREEN_DISTANCE;
    lastLcdDistMs = millis();
    drawDistanceScreen();
    finish("Showing the distance on the LCD.");
  } else {
    finish("Unknown screen action.");
  }
}

void handleBuzz() {
  const String pattern = server.arg("pattern");
  if (pattern == "stop") {
    stopBuzzer(nullptr);
    finish("Buzzer stopped.");
  } else if (pattern == "beep") {
    finish(startBuzz(BEEP_MS, 1, "beep, 1 x 150 ms"));
  } else if (pattern == "double") {
    finish(startBuzz(DOUBLE_MS, 2, "double beep, 2 x 100 ms"));
  } else if (pattern == "alert") {
    finish(startBuzz(ALERT_MS, 3, "alert, 3 x 250 ms"));
  } else if (pattern == "custom") {
    const long ms = server.arg("ms").toInt();
    const long count = server.arg("count").toInt();
    if (ms < (long)MIN_PULSE_MS || ms > (long)MAX_PULSE_MS) {
      finish("Not buzzed: the length must be 20 to 500 ms.");
    } else if (count < 1 || count > MAX_COUNT) {
      finish("Not buzzed: the count must be 1 to 5.");
    } else {
      char label[40];
      snprintf(label, sizeof label, "custom, %ld x %ld ms", count, ms);
      finish(startBuzz((uint32_t)ms, (uint8_t)count, label));
    }
  } else {
    finish("Not buzzed: unknown pattern.");
  }
}

// ---------------------------------------------------------------------------------------------
// Network: OTA and web pages start on the first Wi-Fi connection.

void startNetwork() {
  ArduinoOTA.setHostname(OTA_HOST);
  ArduinoOTA.setPassword(OTA_PASS);
  ArduinoOTA.onStart([]() {
    stopBuzzer("OTA start: buzzer stopped");
    digitalWrite(PIN_TRIG, LOW);
    otaActive = true;
    otaStep = -1;
    restorePending = false;
    LCD_ROW(0, "OTA upload");
    LCD_ROW(1, "keep power on");
  });
  ArduinoOTA.onProgress([](unsigned int done, unsigned int total) {
    if (total == 0) return;
    const unsigned pct = (unsigned)((uint64_t)done * 100 / total);
    if ((int)(pct / 10) == otaStep) return;  // redraw every 10 % so the LCD does not slow the upload
    otaStep = pct / 10;
    lcdRowf(0, "OTA upload %3u%%", pct);
  });
  ArduinoOTA.onEnd([]() {
    logMsg("OTA done, rebooting");
    LCD_ROW(0, "OTA upload done");
    LCD_ROW(1, "rebooting...");
  });
  ArduinoOTA.onError([](ota_error_t err) {  // also called for a wrong password, before onStart
    logMsg("OTA error %u", (unsigned)err);
    otaActive = false;
    lcdRowf(0, "OTA error %u", (unsigned)err);
    LCD_ROW(1, "old fw running");
    restorePending = true;  // serviceLcd() puts the previous text back
    restoreAtMs = millis() + 4000;
  });
  ArduinoOTA.begin();  // also answers as <OTA_HOST>.local

  server.on("/", HTTP_GET, handleRoot);
  server.on("/status", HTTP_GET, handleStatus);
  server.on("/log", HTTP_GET, handleLog);
  server.on("/text", HTTP_POST, handleText);
  server.on("/screen", HTTP_POST, handleScreen);
  server.on("/buzz", HTTP_POST, handleBuzz);
  server.onNotFound([]() { server.send(404, "text/plain", "Try / /status /log\n"); });
  server.begin();
  netStarted = true;
  logMsg("Wi-Fi uploads and http://%s.local/ ready (%s)", OTA_HOST, WiFi.localIP().toString().c_str());
}

void watchWifi() {
  static bool wasConnected = false;
  static uint32_t lastAttemptMs = 0;
  const bool connected = WiFi.status() == WL_CONNECTED;
  if (connected != wasConnected) {
    wasConnected = connected;
    lastAttemptMs = millis();
    if (connected) {
      logMsg("Wi-Fi connected: IP %s, %d dBm", WiFi.localIP().toString().c_str(), (int)WiFi.RSSI());
      if (!netStarted) startNetwork();
    } else {
      logMsg("Wi-Fi link lost");
    }
    if (screenMode == SCREEN_INFO) drawInfoScreen();  // your text or the distance stays
  } else if (!connected && millis() - lastAttemptMs >= WIFI_RETRY_MS) {
    lastAttemptMs = millis();
    logMsg("Wi-Fi still down, reconnecting");
    WiFi.reconnect();
  }
}

// ---------------------------------------------------------------------------------------------

void setup() {
  pinMode(PIN_BUZZER, OUTPUT);
  digitalWrite(PIN_BUZZER, LOW);
  pinMode(PIN_FLASH, OUTPUT);
  digitalWrite(PIN_FLASH, LOW);
  pinMode(PIN_TRIG, OUTPUT);
  digitalWrite(PIN_TRIG, LOW);
  pinMode(PIN_ECHO, INPUT);  // never an output: it faces the sensor's divided ECHO

  Serial.begin(115200);  // only readable when stacked on the adapter
  logMsg("ultrasonic_check start, reset reason %s", resetReasonText());

  esp_timer_create_args_t timerArgs = {};
  timerArgs.callback = offTimerCallback;  // dispatched from the esp_timer task (the default)
  timerArgs.name = "buzzer_off";
  offTimerOk = esp_timer_create(&timerArgs, &offTimer) == ESP_OK;
  if (!offTimerOk) logMsg("esp_timer_create failed: the buzzer is disabled");

  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASS);  // connects in the background

  while (millis() < LCD_BOOT_WAIT_MS) delay(10);  // the LCD is only touched after boot
  startI2c();
  if (i2cStarted) {
    lcdAddr = findPcf8574();
    if (lcdAddr == 0) {
      logMsg("No LCD backpack answered (0x20-0x27, 0x38-0x3F); retrying every 5 s");
    } else if (lcdInit()) {
      lcdOk = true;
      logMsg("LCD ready at 0x%02X", lcdAddr);
    } else {
      logMsg("LCD init failed at 0x%02X; retrying every 5 s", lcdAddr);
    }
    lastLcdTryMs = millis();
  }
  SET_ROWS("Posture monitor", "Wi-Fi...");
  logMsg("HC-SR04: trigger GPIO2 every %lu ms, echo GPIO15 (idle %s)", (unsigned long)US_INTERVAL_MS,
         digitalRead(PIN_ECHO) == HIGH ? "HIGH" : "LOW");
}

void loop() {
  watchWifi();
  if (netStarted) {
    ArduinoOTA.handle();  // must keep running in every future sketch
    server.handleClient();
  }
  serviceBuzzer();
  serviceUltrasonic();
  serviceLcd();
  delay(1);
}
