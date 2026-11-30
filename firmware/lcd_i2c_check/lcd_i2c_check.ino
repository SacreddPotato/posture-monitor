// LCD + I2C level-shifter check for the AI-Thinker ESP32-CAM (posture monitor).
// Stage 7.3 (LCD1602 backpack behind the Q1/Q2 2N7000 shifters). This sketch is the
// "first I2C at 100 kHz" step of gate 5 on page 7.9 of the ESP32-CAM wiring guide.
//
// Before the first run (gate 5): do the meter checks with CW08 unplugged at R:E5 and CW09 at R:E3.
// Reconnect CW08/CW09 only with the power off. Only then let this sketch make the first I2C traffic.
//
// Arduino IDE 2: choose board "AI Thinker ESP32-CAM" once for this new sketch folder.
//   partitions.csv here forces the Minimal SPIFFS layout (two OTA slots). ArduinoOTA stays in,
//   so the next upload also works over Wi-Fi. secrets.h is the same file as in ota_baseline.
// Wi-Fi upload: Sketch > Export Compiled Binary, then in PowerShell in the project folder:
//   .\tools\ota-upload.ps1 -Sketch lcd_i2c_check
//
// Automatic checks (results at http://<OTA_HOST>.local/ ; no USB serial in the breadboard state):
//   1. Idle levels of SDA (GPIO13) and SCL (GPIO14) with the I2C driver stopped: both must read HIGH.
//   2. Bus recovery: if SDA is held LOW, up to 9 SCL pulses, then a STOP.
//   3. Address scan 0x08-0x77. The backpack's PCF8574 answers at 0x20-0x27 (PCF8574A: 0x38-0x3F).
//   4. Port read-back: 4 patterns written with E LOW (the LCD ignores them) and read back, so 0 and 1
//      bits travel from the 5 V side to the ESP32 through Q1, not only ACK bits.
//   5. HD44780 initialisation (4-bit), then a cycle of test pages. Every transaction is counted and
//      the port is read back once a second while the pages run.
// Only a person can check that the screen is readable. Backlight on but blank: turn the contrast
// trimmer on the backpack (the all-blocks page helps). A row of solid blocks on line 1 only means
// the display never received its init commands: read the web page.
//
// Web pages (no password: use on your own network only):
//   /         plain-text verdict and details        /status   the same as JSON
//   /log      recent log lines
//   /retest?khz=50          rerun checks 1-5 at 10..100 kHz (diagnostic; 100 kHz is the starting value)
//   /lcd?l1=Hello&l2=World  show your own text for 30 s (max 16 characters per row); /lcd alone resumes

#include <Arduino.h>
#include <WiFi.h>
#include <ArduinoOTA.h>
#include <WebServer.h>
#include <Wire.h>
#include <esp_ota_ops.h>
#include <esp_system.h>
#include <stdarg.h>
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
constexpr int PIN_BUZZER = 12;  // flash-voltage strap: LOW from boot, never pulled up (driver = 7.5)
constexpr int PIN_FLASH  = 4;   // onboard flash LED: keep LOW
constexpr int PIN_SDA    = 13;  // R:A5, CW08 to the Q1 3.3 V side
constexpr int PIN_SCL    = 14;  // R:A3, CW09 to the Q2 3.3 V side
// GPIO2 (TRIG) and GPIO15 (divided ECHO) belong to stage 7.4: this sketch leaves them in their reset
// state. The microSD driver is never started (GPIO2, 4 and 12-15 are its lines).

// ---- Test settings (not calibrated values) ----
constexpr uint32_t I2C_START_HZ     = 100000;  // gate 5 starting clock; other clocks only via /retest
constexpr uint16_t I2C_TIMEOUT_MS   = 20;      // per I2C transaction
constexpr uint32_t LCD_BOOT_WAIT_MS = 500;     // first LCD command after reset: the HD44780 needs
                                               // > 40 ms after power-up; GPIO14 may toggle at boot
constexpr uint32_t PAGE_MS          = 3000;    // time per test page
constexpr uint32_t TEXT_HOLD_MS     = 30000;   // how long /lcd text stays on screen
constexpr uint32_t LIVE_READ_MS     = 1000;    // port read-back interval while the pages run
constexpr uint32_t WIFI_RETRY_MS    = 30000;   // reconnect interval while Wi-Fi is down
constexpr uint8_t  LCD_COLS         = 16;

// ---- PCF8574 port bits on the common LCD1602 backpack ----
// P0 = RS, P1 = RW, P2 = E, P3 = backlight, P4..P7 = D4..D7. Not yet confirmed for the delivered
// backpack: if every bus check passes but nothing readable appears after setting the contrast, the
// backpack may use another mapping.
constexpr uint8_t PCF_RS = 0x01;
constexpr uint8_t PCF_E  = 0x04;       // P1 (RW) always stays LOW: the LCD never drives the port
constexpr uint8_t PCF_BL = 0x08;
constexpr uint8_t PCF_COMPARE = 0xF7;  // read-back compares every bit except P3: on most backpacks
                                       // P3 drives a transistor base and can read LOW while set HIGH

// Writes a text literal to one LCD row; refuses to compile if the literal is over 16 characters.
#define LCD_ROW(row, literal)                                                            \
  do {                                                                                   \
    static_assert(sizeof(literal) - 1 <= LCD_COLS, "LCD text over 16 chars: " literal); \
    lcdPrintRow((row), (literal));                                                       \
  } while (0)

// Result of the automatic checks 1-5 (one run at boot, again on /retest).
struct BusReport {
  bool ran = false;
  uint32_t clockHz = 0;
  uint32_t ranAtMs = 0;
  bool sdaIdleHigh = false;      // levels with the driver stopped: only the pull-ups act
  bool sclIdleHigh = false;
  uint8_t recoveryPulses = 0;    // SCL pulses sent before SDA was released
  bool sdaReleased = false;      // SDA HIGH after recovery and STOP
  bool driverStarted = false;
  uint8_t found[16] = {};        // addresses that answered (ACK)
  uint8_t foundCount = 0;
  uint8_t scanBusErrors = 0;     // probes that ended in a timeout or bus error (a NACK is normal)
  uint8_t lcdAddr = 0;           // first PCF8574/PCF8574A address found; 0 = none
  uint8_t readbackRun = 0;
  uint8_t readbackOk = 0;
  bool mismatchTxFailed = false;  // first read-back problem, for diagnosis
  uint8_t mismatchWrote = 0;
  uint8_t mismatchRead = 0;
  bool lcdInitOk = false;
};

// Transaction counters since the last run of the checks.
struct I2cCounters {
  uint32_t ok = 0;
  uint32_t failed = 0;
  uint8_t lastError = 0;         // Wire codes: 2 NACK, 5 timeout, 4 other bus error; 9 = short read
  uint32_t liveReads = 0;        // periodic port read-backs while the pages run
  uint32_t liveMismatches = 0;
};

enum Page : uint8_t {
  PAGE_BOOT,  // shown once after reset: reset reason
  PAGE_TITLE,
  PAGE_CHARS,
  PAGE_BLOCKS,
  PAGE_GLYPHS,
  PAGE_BACKLIGHT,
  PAGE_NETWORK,
  PAGE_RESULT,
  PAGE_COUNT
};

WebServer server(80);
BusReport busReport;
I2cCounters i2cCount;
bool lcdReady = false;          // HD44780 initialised
bool lcdWriteFailing = false;   // only used to log changes
uint8_t backlightBit = PCF_BL;  // PCF_BL or 0, part of every port write
uint8_t portShadow = 0;         // last byte written to the PCF8574
Page curPage = PAGE_BOOT;
uint32_t pageStartMs = 0;
uint32_t lastLiveMs = 0;
uint32_t lastReadMs = 0;
bool holdActive = false;        // /lcd text or an OTA message stays on screen until holdUntilMs
uint32_t holdUntilMs = 0;
bool netStarted = false;
bool otaActive = false;
int otaStep = -1;

constexpr size_t LOG_LINES = 40;
constexpr size_t LOG_LEN = 100;
char logRing[LOG_LINES][LOG_LEN];
size_t logNext = 0;
size_t logCount = 0;

// CGRAM glyphs 0-7. Text uses codes 8-15 (the HD44780 mirrors 0-7 there), so no '\0' inside strings.
const uint8_t GLYPHS[8][8] = {
  {0x04, 0x0E, 0x0E, 0x0E, 0x1F, 0x00, 0x04, 0x00},  // 0x08 bell
  {0x00, 0x01, 0x03, 0x16, 0x1C, 0x08, 0x00, 0x00},  // 0x09 tick
  {0x00, 0x1B, 0x0E, 0x04, 0x0E, 0x1B, 0x00, 0x00},  // 0x0A cross
  {0x0E, 0x0E, 0x04, 0x1F, 0x04, 0x04, 0x0A, 0x11},  // 0x0B person
  {0x10, 0x10, 0x10, 0x10, 0x10, 0x10, 0x10, 0x10},  // 0x0C bar, 1 of 5 columns
  {0x18, 0x18, 0x18, 0x18, 0x18, 0x18, 0x18, 0x18},  // 0x0D bar, 2 of 5
  {0x1C, 0x1C, 0x1C, 0x1C, 0x1C, 0x1C, 0x1C, 0x1C},  // 0x0E bar, 3 of 5
  {0x1E, 0x1E, 0x1E, 0x1E, 0x1E, 0x1E, 0x1E, 0x1E},  // 0x0F bar, 4 of 5 (5 of 5 = ROM block 0xFF)
};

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
    case ESP_RST_WDT:       return "OTHER_WDT";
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
    case 9:  return "short read";
    default: return "bus error";
  }
}

// ---------------------------------------------------------------------------------------------
// PCF8574 port access. Every transaction is counted.

void noteFailure(uint8_t code) {
  i2cCount.failed++;
  i2cCount.lastError = code;
}

bool pcfWrite(const uint8_t *bytes, size_t count) {
  Wire.beginTransmission(busReport.lcdAddr);
  Wire.write(bytes, count);
  const uint8_t rc = Wire.endTransmission();
  if (rc != 0) {
    noteFailure(rc);
    return false;
  }
  i2cCount.ok++;
  portShadow = bytes[count - 1];
  return true;
}

bool pcfRead(uint8_t &value) {
  if (Wire.requestFrom(busReport.lcdAddr, (size_t)1) != 1 || Wire.available() < 1) {
    noteFailure(9);
    return false;
  }
  value = (uint8_t)Wire.read();
  i2cCount.ok++;
  return true;
}

// ---------------------------------------------------------------------------------------------
// HD44780 in 4-bit mode through the PCF8574.

// One 4-bit transfer: data set up with E LOW, then E HIGH, then E LOW (the falling edge latches).
bool lcdNibble(uint8_t nibble) {
  const uint8_t b = (uint8_t)(nibble << 4) | backlightBit;
  const uint8_t seq[3] = {b, (uint8_t)(b | PCF_E), b};
  return pcfWrite(seq, 3);
}

// One byte as two nibbles in a single I2C transaction (6 port writes, each ACKed by the PCF8574).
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

void noteLcdResult(bool ok) {
  if (!ok && !lcdWriteFailing) logMsg("LCD write failed (I2C %s)", i2cErrorText(i2cCount.lastError));
  if (ok && lcdWriteFailing) logMsg("LCD writes OK again");
  lcdWriteFailing = !ok;
}

// Writes one full 16-cell row: shorter text is padded with spaces, longer text is cut and logged.
bool lcdPrintRow(uint8_t row, const char *text) {
  if (!lcdReady) return false;
  size_t len = strlen(text);
  if (len > LCD_COLS) {
    logMsg("LCD row %u cut from %u to 16 characters", (unsigned)row, (unsigned)len);
    len = LCD_COLS;
  }
  bool ok = lcdCommand(0x80 | (row ? 0x40 : 0x00));  // DDRAM address: row 0 at 0x00, row 1 at 0x40
  for (uint8_t col = 0; ok && col < LCD_COLS; col++) {
    ok = lcdSend(col < len ? (uint8_t)text[col] : ' ', PCF_RS);
  }
  noteLcdResult(ok);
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

bool setBacklight(bool on) {
  if (busReport.lcdAddr == 0) return false;
  backlightBit = on ? PCF_BL : 0;
  const uint8_t idle = backlightBit;  // RS, RW, E and data LOW: the LCD ignores this write
  return pcfWrite(&idle, 1);
}

bool lcdLoadGlyphs() {
  if (!lcdCommand(0x40)) return false;  // CGRAM address 0; it auto-increments through 64 bytes
  for (uint8_t g = 0; g < 8; g++) {
    for (uint8_t r = 0; r < 8; r++) {
      if (!lcdSend(GLYPHS[g][r], PCF_RS)) return false;
    }
  }
  return true;  // the next lcdPrintRow() sets a DDRAM address again
}

// HD44780 "initialization by instruction" (4-bit): works from any state, including a half-finished
// transfer left by boot-time pulses on GPIO14.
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
      && lcdCommand(0x0C)   // display on, cursor off, blink off
      && lcdLoadGlyphs();
}

// ---------------------------------------------------------------------------------------------
// Checks 1-5 (see the header). Runs at boot and again on /retest.

void runBusTest(uint32_t hz) {
  lcdReady = false;
  Wire.end();  // harmless when the driver is not running
  busReport = BusReport();
  i2cCount = I2cCounters();
  busReport.ran = true;
  busReport.clockHz = hz;
  busReport.ranAtMs = millis();

  // 1. Idle levels: driver stopped and no internal pull-ups, so only the external pull-ups act
  //    (R1 on SDA, R3 on SCL, plus any onboard microSD pull-ups).
  pinMode(PIN_SDA, INPUT);
  pinMode(PIN_SCL, INPUT);
  delay(2);
  busReport.sdaIdleHigh = digitalRead(PIN_SDA) == HIGH;
  busReport.sclIdleHigh = digitalRead(PIN_SCL) == HIGH;
  logMsg("Idle, driver stopped: SDA %s, SCL %s", busReport.sdaIdleHigh ? "HIGH" : "LOW",
         busReport.sclIdleHigh ? "HIGH" : "LOW");

  // 2. Bus recovery: with SCL free, clock out a slave stuck mid-byte, then send a STOP.
  busReport.sdaReleased = busReport.sdaIdleHigh;
  if (busReport.sclIdleHigh) {
    digitalWrite(PIN_SCL, HIGH);  // latch "released" before the open-drain driver is enabled
    pinMode(PIN_SCL, OUTPUT_OPEN_DRAIN);
    while (busReport.recoveryPulses < 9 && digitalRead(PIN_SDA) == LOW) {
      digitalWrite(PIN_SCL, LOW);
      delayMicroseconds(10);
      digitalWrite(PIN_SCL, HIGH);
      delayMicroseconds(10);
      busReport.recoveryPulses++;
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
    delay(1);
    busReport.sdaReleased = digitalRead(PIN_SDA) == HIGH;
    if (!busReport.sdaIdleHigh) {
      logMsg("Bus recovery: %u SCL pulses + STOP, SDA now %s", (unsigned)busReport.recoveryPulses,
             busReport.sdaReleased ? "HIGH" : "still LOW");
    }
  }

  // 3. Start the driver (explicit pins, explicit clock) and scan the bus.
  busReport.driverStarted = Wire.begin(PIN_SDA, PIN_SCL, hz);
  if (!busReport.driverStarted) {
    logMsg("Wire.begin(13, 14) failed");
    return;
  }
  Wire.setTimeOut(I2C_TIMEOUT_MS);
  for (uint8_t addr = 0x08; addr <= 0x77; addr++) {
    Wire.beginTransmission(addr);
    const uint8_t rc = Wire.endTransmission();
    if (rc == 0) {
      if (busReport.foundCount < sizeof busReport.found) busReport.found[busReport.foundCount++] = addr;
    } else if (rc != 2 && ++busReport.scanBusErrors >= 3) {  // 2 = NACK: nobody there (normal)
      logMsg("Scan stopped after 3 bus errors (last: %s)", i2cErrorText(rc));
      break;
    }
  }
  char list[16 * 5 + 1] = "";
  for (uint8_t i = 0; i < busReport.foundCount; i++) {
    const size_t used = strlen(list);
    snprintf(list + used, sizeof list - used, "0x%02X ", busReport.found[i]);
  }
  logMsg("Scan at %lu kHz: %s", (unsigned long)(hz / 1000),
         busReport.foundCount ? list : "no device answered");

  for (uint8_t i = 0; i < busReport.foundCount && busReport.lcdAddr == 0; i++) {
    const uint8_t a = busReport.found[i];
    if ((a >= 0x20 && a <= 0x27) || (a >= 0x38 && a <= 0x3F)) busReport.lcdAddr = a;
  }
  if (busReport.lcdAddr == 0) {
    logMsg("No answer at a PCF8574 address (0x20-0x27 or 0x38-0x3F)");
    return;
  }

  // 4. Port read-back. E and RW stay LOW, so the LCD ignores these writes. Across the four
  //    patterns RS and D4..D7 are each read back once as 0 and once as 1.
  static const uint8_t PATTERNS[] = {0x08, 0xF9, 0x59, 0xA8};
  bool firstProblem = true;
  for (uint8_t pattern : PATTERNS) {
    uint8_t got = 0;
    busReport.readbackRun++;
    const bool txOk = pcfWrite(&pattern, 1) && pcfRead(got);
    if (txOk && ((got ^ pattern) & PCF_COMPARE) == 0) {
      busReport.readbackOk++;
    } else if (firstProblem) {
      firstProblem = false;
      busReport.mismatchTxFailed = !txOk;
      busReport.mismatchWrote = pattern;
      busReport.mismatchRead = got;
    }
  }
  logMsg("Port read-back: %u of %u patterns OK", (unsigned)busReport.readbackOk,
         (unsigned)busReport.readbackRun);
  if (!firstProblem) {
    if (busReport.mismatchTxFailed) {
      logMsg("Read-back transaction failed (I2C %s)", i2cErrorText(i2cCount.lastError));
    } else {
      logMsg("First mismatch: wrote 0x%02X, read 0x%02X (P3 not compared)", busReport.mismatchWrote,
             busReport.mismatchRead);
    }
  }

  // 5. LCD initialisation.
  busReport.lcdInitOk = lcdInit();
  lcdReady = busReport.lcdInitOk;
  if (lcdReady) {
    logMsg("LCD initialised at 0x%02X", busReport.lcdAddr);
  } else {
    logMsg("LCD init failed (I2C %s)", i2cErrorText(i2cCount.lastError));
  }
}

// Overall result of the automatic checks. Readability on the screen still needs a person.
const char *verdict() {
  const BusReport &r = busReport;
  if (!r.ran) return "NOT RUN";
  if (!r.sclIdleHigh)
    return "FAIL: SCL (GPIO14) reads LOW with the bus idle. Power off, then check that CW09 is "
           "plugged in, Q2 and its leads (7.8), R3/R4, CW11, CW12 and the LCD supply CM01/CM02.";
  if (!r.sdaReleased)
    return "FAIL: SDA (GPIO13) stays LOW with the bus idle, even after bus recovery. Power off, "
           "then check that CW08 is plugged in, Q1 and its leads (7.8), R1/R2, CW10, CW12 and the "
           "LCD supply CM01/CM02.";
  if (!r.driverStarted) return "FAIL: the I2C driver did not start (see /log).";
  if (r.foundCount == 0)
    return "FAIL: no I2C device answered. Power off, then check that CM03 runs from LCD:SDA and "
           "CM04 from LCD:SCL (not swapped), CM01/CM02 power the LCD, and CW10/CW11 hold the Q1/Q2 "
           "gates at 3V3. Then try /retest?khz=50 and note the result.";
  if (r.lcdAddr == 0)
    return "FAIL: a device answered, but none at a PCF8574 address (0x20-0x27, 0x38-0x3F).";
  if (r.readbackOk < r.readbackRun)
    return "FAIL: the PCF8574 answers, but port data read back from the 5 V side is wrong, so the "
           "SDA path through Q1 is suspect. Try /retest?khz=50 and note the result. Never bypass "
           "the shifter.";
  if (!r.lcdInitOk) return "FAIL: the LCD init commands were not acknowledged (see /log).";
  if (i2cCount.failed > 0 || i2cCount.liveMismatches > 0)
    return "WARN: the LCD runs, but some I2C transactions failed or read back wrong since the "
           "checks ran. Look for a loose jumper (power off first) and see the counters.";
  return "PASS (automatic checks): the PCF8574 answered, read-back matched, the LCD initialised and "
         "no transaction has failed so far. Now confirm on the screen that every test page is "
         "readable.";
}

// ---------------------------------------------------------------------------------------------
// Test pages on the LCD.

void drawNetwork() {
  if (WiFi.status() == WL_CONNECTED) {
    lcdRowf(0, "WiFi ok %ddBm", (int)WiFi.RSSI());
    lcdPrintRow(1, WiFi.localIP().toString().c_str());
  } else {
    LCD_ROW(0, "WiFi: no link");
    LCD_ROW(1, "retrying...");
  }
}

void drawResult() {
  lcdRowf(0, "Auto check: %.4s", verdict());  // PASS / WARN / FAIL
  lcdRowf(1, "I2C errors %lu", (unsigned long)(i2cCount.failed + i2cCount.liveMismatches));
}

void showPage(Page p) {
  curPage = p;
  pageStartMs = lastLiveMs = millis();
  if (!lcdReady) return;
  if (!backlightBit) setBacklight(true);
  switch (p) {
    case PAGE_BOOT:
      LCD_ROW(0, "LCD test (7.3)");
      lcdRowf(1, "Reset: %s", resetReasonText());
      break;
    case PAGE_TITLE:
      LCD_ROW(0, "LCD test (7.3)");
      lcdRowf(1, "I2C 0x%02X %lukHz", busReport.lcdAddr, (unsigned long)(busReport.clockHz / 1000));
      break;
    case PAGE_CHARS:  // a different character in every cell: look for wrong or missing ones
      LCD_ROW(0, "0123456789ABCDEF");
      LCD_ROW(1, "abcdefghijklmnop");
      break;
    case PAGE_BLOCKS: {  // every dot on: set the contrast trimmer on this page
      char full[LCD_COLS + 1];
      memset(full, 0xFF, LCD_COLS);
      full[LCD_COLS] = '\0';
      lcdPrintRow(0, full);
      lcdPrintRow(1, full);
      break;
    }
    case PAGE_GLYPHS:  // custom characters from CGRAM: bell, tick, cross, person; bar steps 1-5
      LCD_ROW(0, "CGRAM \x08 \x09 \x0A \x0B");
      LCD_ROW(1, "Bars \x0C\x0D\x0E\x0F\xFF");
      break;
    case PAGE_BACKLIGHT:  // updateLcd() switches the backlight off between 1 s and 2 s
      LCD_ROW(0, "Backlight test");
      LCD_ROW(1, "off 1 s, then on");
      break;
    case PAGE_NETWORK:
      drawNetwork();
      break;
    case PAGE_RESULT:
      drawResult();
      break;
    default:
      break;
  }
}

// While the pages run, the port must still hold the last byte written (P3 not compared).
void liveReadback() {
  uint8_t got = 0;
  if (!pcfRead(got)) return;  // already counted as a failed transaction
  i2cCount.liveReads++;
  if (((got ^ portShadow) & PCF_COMPARE) != 0) {
    i2cCount.liveMismatches++;
    if (i2cCount.liveMismatches <= 5) {
      logMsg("Live read-back: port 0x%02X, expected 0x%02X", got, portShadow);
    }
  }
}

void updateLcd() {
  if (!lcdReady || otaActive) return;
  const uint32_t now = millis();
  if (now - lastReadMs >= LIVE_READ_MS) {
    lastReadMs = now;
    liveReadback();
  }
  if (holdActive) {
    if ((int32_t)(now - holdUntilMs) < 0) return;
    holdActive = false;
    showPage(PAGE_TITLE);
    return;
  }
  const uint32_t inPage = now - pageStartMs;
  if (inPage >= PAGE_MS) {
    Page next = static_cast<Page>((curPage + 1) % PAGE_COUNT);
    if (next == PAGE_BOOT) next = PAGE_TITLE;
    showPage(next);
  } else if (curPage == PAGE_BACKLIGHT) {
    const bool wantOn = inPage < 1000 || inPage >= 2000;
    if (wantOn != (backlightBit != 0)) setBacklight(wantOn);
  } else if ((curPage == PAGE_NETWORK || curPage == PAGE_RESULT) && now - lastLiveMs >= 1000) {
    lastLiveMs = now;
    if (curPage == PAGE_NETWORK) {
      drawNetwork();
    } else {
      drawResult();
    }
  }
}

// OTA progress on the LCD, redrawn every 5 % so the display does not slow the upload.
void showOtaProgress(unsigned int done, unsigned int total) {
  if (!lcdReady || total == 0) return;
  const unsigned pct = (unsigned)((uint64_t)done * 100 / total);
  if ((int)(pct / 5) == otaStep) return;
  otaStep = pct / 5;
  lcdRowf(0, "OTA upload %3u%%", pct);
  char bar[LCD_COLS + 1];
  const int columns = pct * LCD_COLS * 5 / 100;  // 0..80 lit dot columns
  for (int i = 0; i < LCD_COLS; i++) {
    const int rest = columns - i * 5;
    bar[i] = rest >= 5 ? '\xFF' : rest > 0 ? (char)(0x0B + rest) : ' ';  // 0x0C..0x0F = 1..4 columns
  }
  bar[LCD_COLS] = '\0';
  lcdPrintRow(1, bar);
}

// ---------------------------------------------------------------------------------------------
// Web pages (Wi-Fi debug path; there is no USB serial in the breadboard state).

const char *jsonBool(bool value) { return value ? "true" : "false"; }

String jsonAddr(uint8_t addr) {
  char text[8];
  snprintf(text, sizeof text, "\"0x%02X\"", addr);
  return String(text);
}

String statusJson() {
  const BusReport &r = busReport;
  const esp_partition_t *running = esp_ota_get_running_partition();
  String j;
  j.reserve(1400);
  j += "{\"sketch\":\"lcd_i2c_check\",\"uptime_s\":";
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
  j += "},\"checks\":{\"clock_hz\":";
  j += String(r.clockHz);
  j += ",\"ran_at_s\":";
  j += String(r.ranAtMs / 1000);
  j += ",\"idle_sda_high\":";
  j += jsonBool(r.sdaIdleHigh);
  j += ",\"idle_scl_high\":";
  j += jsonBool(r.sclIdleHigh);
  j += ",\"recovery_pulses\":";
  j += String(r.recoveryPulses);
  j += ",\"sda_released\":";
  j += jsonBool(r.sdaReleased);
  j += ",\"driver_started\":";
  j += jsonBool(r.driverStarted);
  j += ",\"devices\":[";
  for (uint8_t i = 0; i < r.foundCount; i++) {
    if (i) j += ',';
    j += jsonAddr(r.found[i]);
  }
  j += "],\"scan_bus_errors\":";
  j += String(r.scanBusErrors);
  j += ",\"pcf8574_addr\":";
  j += r.lcdAddr ? jsonAddr(r.lcdAddr) : String("null");
  j += ",\"readback_ok\":";
  j += String(r.readbackOk);
  j += ",\"readback_run\":";
  j += String(r.readbackRun);
  j += ",\"lcd_init_ok\":";
  j += jsonBool(r.lcdInitOk);
  j += "},\"counters\":{\"ok\":";
  j += String(i2cCount.ok);
  j += ",\"failed\":";
  j += String(i2cCount.failed);
  j += ",\"last_error\":\"";
  j += i2cErrorText(i2cCount.lastError);
  j += "\",\"live_reads\":";
  j += String(i2cCount.liveReads);
  j += ",\"live_mismatches\":";
  j += String(i2cCount.liveMismatches);
  j += "},\"lcd_ready\":";
  j += jsonBool(lcdReady);
  j += ",\"page\":";
  j += String((int)curPage);
  j += ",\"text_hold\":";
  j += jsonBool(holdActive);
  j += ",\"verdict\":\"";
  j += verdict();
  j += "\"}";
  return j;
}

String statusText() {
  const BusReport &r = busReport;
  const esp_partition_t *running = esp_ota_get_running_partition();
  char line[192];
  String t;
  t.reserve(2048);
  t += "lcd_i2c_check: LCD + 2N7000 I2C shifter test (stage 7.3; gate 5, first I2C at 100 kHz)\n";
  t += "Automatic checks only. You still have to confirm that every test page is readable.\n\n";
  t += "Verdict: ";
  t += verdict();
  t += "\n\n";
  snprintf(line, sizeof line, "I2C clock       : %lu kHz on SDA GPIO13 / SCL GPIO14 (checks ran at %lu s)\n",
           (unsigned long)(r.clockHz / 1000), (unsigned long)(r.ranAtMs / 1000));
  t += line;
  snprintf(line, sizeof line, "Idle SDA / SCL  : %s / %s (driver stopped, pull-ups only)\n",
           r.sdaIdleHigh ? "HIGH" : "LOW", r.sclIdleHigh ? "HIGH" : "LOW");
  t += line;
  if (r.sdaIdleHigh) {
    snprintf(line, sizeof line, "Bus recovery    : not needed\n");
  } else if (r.sclIdleHigh) {
    snprintf(line, sizeof line, "Bus recovery    : SDA was LOW; %u SCL pulses + STOP, SDA now %s\n",
             (unsigned)r.recoveryPulses, r.sdaReleased ? "HIGH" : "still LOW");
  } else {
    snprintf(line, sizeof line, "Bus recovery    : not possible, SCL is LOW too\n");
  }
  t += line;
  t += "Devices found   : ";
  if (r.foundCount == 0) t += "none";
  for (uint8_t i = 0; i < r.foundCount; i++) {
    snprintf(line, sizeof line, "0x%02X ", r.found[i]);
    t += line;
  }
  t += '\n';
  if (r.lcdAddr) {
    snprintf(line, sizeof line, "PCF8574 address : 0x%02X\n", r.lcdAddr);
  } else {
    snprintf(line, sizeof line, "PCF8574 address : none\n");
  }
  t += line;
  snprintf(line, sizeof line, "Port read-back  : %u of %u patterns OK", (unsigned)r.readbackOk,
           (unsigned)r.readbackRun);
  t += line;
  if (r.readbackOk < r.readbackRun) {
    if (r.mismatchTxFailed) {
      snprintf(line, sizeof line, " (first problem: a transaction failed)");
    } else {
      snprintf(line, sizeof line, " (first mismatch: wrote 0x%02X, read 0x%02X; P3 not compared)",
               r.mismatchWrote, r.mismatchRead);
    }
    t += line;
  }
  t += '\n';
  t += "LCD init        : ";
  t += r.lcdInitOk ? "OK" : (r.lcdAddr ? "FAILED" : "not run");
  t += '\n';
  snprintf(line, sizeof line, "Transactions    : %lu OK, %lu failed (last error: %s)\n",
           (unsigned long)i2cCount.ok, (unsigned long)i2cCount.failed, i2cErrorText(i2cCount.lastError));
  t += line;
  snprintf(line, sizeof line, "Live read-back  : %lu reads, %lu mismatches\n",
           (unsigned long)i2cCount.liveReads, (unsigned long)i2cCount.liveMismatches);
  t += line;
  snprintf(line, sizeof line, "Reset reason    : %s%s\n", resetReasonText(),
           esp_reset_reason() == ESP_RST_BROWNOUT ? "  <- stop and check the supply (open risk 4)" : "");
  t += line;
  snprintf(line, sizeof line, "Running from    : %s\n", running ? running->label : "?");
  t += line;
  if (WiFi.status() == WL_CONNECTED) {
    snprintf(line, sizeof line, "Wi-Fi           : connected, %s, %d dBm\n",
             WiFi.localIP().toString().c_str(), (int)WiFi.RSSI());
  } else {
    snprintf(line, sizeof line, "Wi-Fi           : not connected\n");
  }
  t += line;
  const unsigned long s = millis() / 1000;
  snprintf(line, sizeof line, "Uptime          : %lu:%02lu:%02lu\n", s / 3600, (s / 60) % 60, s % 60);
  t += line;
  t += "\nPages: /status (JSON)  /log  /retest?khz=50  /lcd?l1=Hello&l2=World  (/lcd alone resumes)\n";
  return t;
}

void handleRoot() { server.send(200, "text/plain; charset=utf-8", statusText()); }

void handleStatus() { server.send(200, "application/json", statusJson()); }

void handleLog() { server.send(200, "text/plain; charset=utf-8", logText()); }

void handleRetest() {
  const long khz = server.hasArg("khz") ? server.arg("khz").toInt() : 100;
  if (khz < 10 || khz > 100) {
    server.send(400, "text/plain", "khz must be 10..100 (100 kHz is the gate 5 starting value)\n");
    return;
  }
  logMsg("Retest requested at %ld kHz", khz);
  holdActive = false;
  runBusTest((uint32_t)khz * 1000);
  showPage(PAGE_TITLE);
  server.send(200, "text/plain; charset=utf-8", statusText());
}

void handleLcdText() {
  if (!server.hasArg("l1") && !server.hasArg("l2")) {
    holdActive = false;
    showPage(PAGE_TITLE);
    server.send(200, "text/plain", "Test pages resumed\n");
    return;
  }
  String rows[2] = {server.arg("l1"), server.arg("l2")};
  for (int r = 0; r < 2; r++) {
    if (rows[r].length() > LCD_COLS) {
      String msg = "l";
      msg += String(r + 1);
      msg += " is ";
      msg += String(rows[r].length());
      msg += " characters long; an LCD row holds 16\n";
      server.send(400, "text/plain", msg);
      return;
    }
    for (unsigned int i = 0; i < rows[r].length(); i++) {
      const char c = rows[r][i];
      if (c < 0x20 || c > 0x7E) rows[r].setCharAt(i, '?');  // the LCD's ROM has no UTF-8
    }
  }
  if (!lcdReady) {
    server.send(503, "text/plain", "LCD not initialised: see /\n");
    return;
  }
  if (!backlightBit) setBacklight(true);
  const bool ok = lcdPrintRow(0, rows[0].c_str()) && lcdPrintRow(1, rows[1].c_str());
  holdActive = true;
  holdUntilMs = millis() + TEXT_HOLD_MS;
  logMsg("Custom LCD text shown for %lu s", (unsigned long)(TEXT_HOLD_MS / 1000));
  String reply = ok ? "Shown for " : "I2C write failed (see /); hold set for ";
  reply += String(TEXT_HOLD_MS / 1000);
  reply += " s\n";
  server.send(ok ? 200 : 500, "text/plain", reply);
}

// ---------------------------------------------------------------------------------------------
// Network: OTA and web pages start on the first Wi-Fi connection; the LCD test never waits for it.

void startNetwork() {
  ArduinoOTA.setHostname(OTA_HOST);
  ArduinoOTA.setPassword(OTA_PASS);
  ArduinoOTA.onStart([]() {
    digitalWrite(PIN_BUZZER, LOW);  // keep outputs quiet during the update
    otaActive = true;
    otaStep = -1;
    logMsg("OTA start");
    if (lcdReady && !backlightBit) setBacklight(true);
    LCD_ROW(0, "OTA upload");
    LCD_ROW(1, "starting...");
  });
  ArduinoOTA.onProgress([](unsigned int done, unsigned int total) { showOtaProgress(done, total); });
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
    holdActive = true;
    holdUntilMs = millis() + 5000;
  });
  ArduinoOTA.begin();  // also answers as <OTA_HOST>.local

  server.on("/", HTTP_GET, handleRoot);
  server.on("/status", HTTP_GET, handleStatus);
  server.on("/log", HTTP_GET, handleLog);
  server.on("/retest", HTTP_GET, handleRetest);
  server.on("/lcd", HTTP_GET, handleLcdText);
  server.onNotFound([]() { server.send(404, "text/plain", "Try / /status /log /retest /lcd\n"); });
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

  Serial.begin(115200);  // only readable when stacked on the adapter
  logMsg("lcd_i2c_check start, reset reason %s", resetReasonText());

  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASS);  // connects in the background

  while (millis() < LCD_BOOT_WAIT_MS) delay(10);  // the LCD is only touched after boot
  runBusTest(I2C_START_HZ);
  showPage(PAGE_BOOT);
}

void loop() {
  watchWifi();
  if (netStarted) {
    ArduinoOTA.handle();  // must keep running in every future sketch
    server.handleClient();
  }
  updateLcd();
  delay(2);
}
