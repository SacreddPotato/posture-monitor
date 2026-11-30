// Buzzer driver check for the AI-Thinker ESP32-CAM (posture monitor).
// Stage 7.5 (BZ1 on the Q3 2N2222 low-side driver, driven from GPIO12) and gate 6 on page 7.9 of
// the ESP32-CAM wiring guide.
//
// Gate 6 before any power: confirm the buzzer's 5 V rating, active/passive type and current (the
// driver review covers <= 30 mA only; unknown or higher needs a new check), Q3's real C/B/E leads
// (7.8) and the D1 band at R:I32 (+5 V; reversed, D1 shorts 5 V through Q3 when it switches on).
// Right after power-up, before pressing anything, the free hole R:D6 (GPIO12) must read about 0 V.
//
// Arduino IDE 2: choose board "AI Thinker ESP32-CAM" once for this new sketch folder.
//   partitions.csv keeps the OTA layout and ArduinoOTA stays in. secrets.h = ota_baseline's file.
// Wi-Fi upload: Sketch > Export Compiled Binary, then in PowerShell in the project folder:
//   .\tools\ota-upload.ps1 -Sketch buzzer_check
//
// Nothing sounds at boot: the buzzer only runs when you press a button on http://<OTA_HOST>.local/
// (no USB serial in the breadboard state). Every pulse is ended by a hardware timer (esp_timer), so
// a stalled loop cannot leave GPIO12 HIGH; the loop also has its own, independent limit.
//   Active buzzer (own oscillator): DC pulses.
//   Passive buzzer (bare magnetic coil): square wave on LEDC channel 4; never held on DC.
//   Type unknown: one 50 ms DC pulse tells them apart (active: a short tone; passive: only a click).
// DC pulses longer than 100 ms, and the 2 s DC hold, need the type confirmed ACTIVE on the page.
//
// Web pages (no password: use on your own network only):
//   /         buttons and status       /status   status as JSON       /log   recent log lines
//   POST /beep  mode=id|active|passive|stop, ms (10-300), count (1-5), hz (500-5000),
//               hold=1 (one 2 s burst for a meter in series), confirmed=1 (type confirmed ACTIVE)

#include <Arduino.h>
#include <WiFi.h>
#include <ArduinoOTA.h>
#include <WebServer.h>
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
                                // (R11 holds it); driven LOW here except during a pulse
constexpr int PIN_FLASH  = 4;   // onboard flash LED: keep LOW
// GPIO13/14 (LCD, stage 7.3) and GPIO2/15 (ultrasonic, stage 7.4) stay in their reset state.
// The microSD driver is never started (GPIO2, 4 and 12-15 are its lines).

// Passive drive. Channel 4 is in LEDC group 0 (channels 0-7). Core 4.0.0 picks the first free timer
// of that group itself, so "not the camera XCLK timer" (timer 0 / channel 0, set up by the camera
// driver, outside the core's bookkeeping) can only be confirmed in the combined camera + buzzer test.
constexpr uint8_t TONE_CHANNEL = 4;
constexpr uint8_t TONE_RESOLUTION = 10;  // bits; ledcWriteTone() also uses 10 bits at 50 % duty

// ---- Test limits (proposed test values, not calibrated alert settings) ----
constexpr uint32_t ID_PULSE_MS           = 50;    // identification: one DC pulse, short for either type
constexpr uint32_t MIN_PULSE_MS          = 10;
constexpr uint32_t MAX_PULSE_MS          = 300;
constexpr uint32_t MAX_DC_UNCONFIRMED_MS = 100;   // DC pulse limit until the type is confirmed ACTIVE
constexpr uint8_t  MAX_COUNT             = 5;
constexpr uint32_t MIN_GAP_MS            = 150;   // gap >= pulse and >= this: duty never above 50 %
constexpr uint32_t HOLD_MS               = 2000;  // one burst for a meter in series
constexpr uint32_t COOLDOWN_MS           = 1000;  // pause after a test before the next is accepted
constexpr uint32_t BACKSTOP_MARGIN_MS    = 100;   // loop-side limit = pulse length + this
constexpr uint32_t MIN_HZ                = 500;
constexpr uint32_t MAX_HZ                = 5000;
constexpr uint32_t WIFI_RETRY_MS         = 30000; // reconnect interval while Wi-Fi is down

enum class Drive : uint8_t { None, Dc, Tone };

struct Job {
  Drive drive = Drive::None;  // None = no test running
  uint32_t hz = 0;
  uint32_t onMs = 0;
  uint32_t gapMs = 0;
  uint8_t pulsesLeft = 0;     // pulses not yet started
  char label[56] = "";
};

WebServer server(80);
Job job;
std::atomic<bool> outputOn{false};   // set by the loop at a pulse start, cleared by the off-timer
volatile bool toneAttached = false;  // GPIO12 routed to LEDC (passive drive) instead of plain GPIO
bool pulseRunning = false;           // loop's view: a pulse was started and not yet seen ending
uint32_t onSinceMs = 0;
uint32_t gapStartMs = 0;
uint32_t cooldownUntilMs = 0;
esp_timer_handle_t offTimer = nullptr;
bool offTimerOk = false;
bool netStarted = false;
uint32_t testsRun = 0;
uint32_t pulsesRun = 0;
uint32_t onMsTotal = 0;  // sum of commanded pulse lengths
String lastResult = "No test yet. Nothing sounds until you press a button.";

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
    case ESP_RST_WDT:       return "OTHER_WDT";
    case ESP_RST_BROWNOUT:  return "BROWNOUT";
    case ESP_RST_DEEPSLEEP: return "DEEPSLEEP";
    case ESP_RST_EXT:       return "EXT_PIN";
    default:                return "OTHER";
  }
}

// ---------------------------------------------------------------------------------------------
// Buzzer output. GPIO12 is LOW except while a pulse runs; every pulse is ended by offTimer.

// GPIO12 LOW in whichever mode is active. Also runs in the esp_timer task.
void outputLow() {
  if (toneAttached) {
    ledcWrite(PIN_BUZZER, 0);
  } else {
    digitalWrite(PIN_BUZZER, LOW);
  }
}

void offTimerCallback(void *) {
  outputLow();
  outputOn = false;  // last: the loop only moves on once the output is already LOW
}

// Ends any test at once: timer stopped, GPIO12 LOW, back to a plain GPIO output.
void stopAll(const char *why) {
  if (offTimerOk) esp_timer_stop(offTimer);  // an error only means it was not running
  outputLow();
  outputOn = false;
  pulseRunning = false;
  if (toneAttached) {
    toneAttached = false;
    ledcDetach(PIN_BUZZER);
    pinMode(PIN_BUZZER, OUTPUT);
    digitalWrite(PIN_BUZZER, LOW);
  }
  if (job.drive != Drive::None) {
    job = Job();
    cooldownUntilMs = millis() + COOLDOWN_MS;
  }
  if (why) logMsg("%s", why);
}

// Next pulse of the running test. Output on first, then the off-timer, so the timer can never fire
// before the output is on.
void startPulse() {
  if (job.drive == Drive::Tone) {
    if (ledcWriteTone(PIN_BUZZER, job.hz) == 0) {
      stopAll("LEDC tone setup failed, output LOW");
      lastResult = "Failed: LEDC tone setup (see /log).";
      return;
    }
  } else {
    digitalWrite(PIN_BUZZER, HIGH);
  }
  outputOn = true;
  pulseRunning = true;
  onSinceMs = millis();
  if (esp_timer_start_once(offTimer, (uint64_t)job.onMs * 1000ULL) != ESP_OK) {
    stopAll("Off-timer did not start, output forced LOW");
    lastResult = "Failed: the off-timer did not start (see /log).";
    return;
  }
  job.pulsesLeft--;
  pulsesRun++;
  onMsTotal += job.onMs;
}

// Called from loop(): gaps between pulses, the end of a test, and the loop-side backstop.
void serviceBuzzer() {
  if (job.drive == Drive::None) return;
  const uint32_t now = millis();
  if (outputOn) {
    if (now - onSinceMs > job.onMs + BACKSTOP_MARGIN_MS) {  // the off-timer should have ended it
      stopAll("Backstop: a pulse ran past its limit, output forced LOW");
      lastResult = "Stopped by the loop backstop (see /log).";
    }
    return;
  }
  if (pulseRunning) {  // the off-timer has just ended a pulse
    pulseRunning = false;
    gapStartMs = now;
  }
  if (job.pulsesLeft == 0) {
    char done[80];
    snprintf(done, sizeof done, "Done: %s", job.label);
    testsRun++;
    lastResult = done;
    stopAll(done);
    return;
  }
  if (now - gapStartMs >= job.gapMs) startPulse();
}

// Accepts a test if nothing else runs and starts its first pulse; returns the message for the page.
String startJob(Drive drive, uint32_t hz, uint32_t onMs, uint8_t count, const char *label) {
  if (!offTimerOk) return "Refused: the off-timer is not available, so no output is allowed.";
  if (job.drive != Drive::None) return "Busy: a test is still running.";
  if ((int32_t)(millis() - cooldownUntilMs) < 0) return "Refused: wait 1 s between tests.";
  if (drive == Drive::Tone && !toneAttached) {
    if (!ledcAttachChannel(PIN_BUZZER, hz, TONE_RESOLUTION, TONE_CHANNEL)) {
      return "Failed: could not attach GPIO12 to LEDC channel 4.";
    }
    toneAttached = true;  // attached at 0 % duty, so GPIO12 stays LOW until the first pulse
  }
  job.drive = drive;
  job.hz = hz;
  job.onMs = onMs;
  job.gapMs = onMs > MIN_GAP_MS ? onMs : MIN_GAP_MS;
  job.pulsesLeft = count;
  snprintf(job.label, sizeof job.label, "%s", label);
  logMsg("Start: %s", job.label);
  startPulse();
  if (job.drive == Drive::None) return lastResult;  // startPulse() failed and stopped everything
  return String("Running: ") + job.label;
}

// ---------------------------------------------------------------------------------------------
// Web pages (Wi-Fi debug path; there is no USB serial in the breadboard state).

const char *jsonBool(bool value) { return value ? "true" : "false"; }

String buzzerStateText() {
  if (job.drive == Drive::None) return "LOW, idle";
  String s = outputOn ? "pulse on" : "LOW, between pulses";
  s += " (";
  s += job.label;
  s += ")";
  return s;
}

String pageHtml() {
  const esp_partition_t *running = esp_ota_get_running_partition();
  const unsigned long s = millis() / 1000;
  char line[160];
  String h;
  h.reserve(6500);
  h += "<!doctype html><html lang=en><head><meta charset=utf-8>"
       "<meta name=viewport content='width=device-width,initial-scale=1'>";
  if (job.drive != Drive::None) h += "<meta http-equiv=refresh content=1>";  // until the test ends
  h += "<title>Buzzer check</title><style>"
       "body{font-family:system-ui,sans-serif;max-width:46rem;margin:1rem auto;padding:0 1rem;"
       "line-height:1.45}h1{font-size:1.3rem}h2{font-size:1.05rem;margin:1.4rem 0 .3rem}"
       "button{font-size:1rem;padding:.45rem .8rem;margin:.2rem .3rem .2rem 0}form{margin:.3rem 0}"
       ".box{border:1px solid #888;border-radius:6px;padding:.6rem .8rem}"
       ".warn{color:#b00020;font-weight:600}small{color:#555}"
       "</style></head><body><h1>Buzzer check: stage 7.5, gate 6</h1><div class=box>";
  h += "<b>Last result:</b> ";
  h += lastResult;
  h += "<br><b>GPIO12:</b> ";
  h += buzzerStateText();
  h += "<br><b>Reset reason:</b> ";
  h += resetReasonText();
  if (esp_reset_reason() == ESP_RST_BROWNOUT) {
    h += " <span class=warn>brownout: stop and check the supply (open risk 4)</span>";
  }
  snprintf(line, sizeof line,
           "<br><b>Tests done:</b> %lu, pulses %lu, about %lu ms on in total<br>",
           (unsigned long)testsRun, (unsigned long)pulsesRun, (unsigned long)onMsTotal);
  h += line;
  if (WiFi.status() == WL_CONNECTED) {
    snprintf(line, sizeof line, "<b>Wi-Fi:</b> %d dBm &middot; uptime %lu:%02lu:%02lu &middot; running from %s",
             (int)WiFi.RSSI(), s / 3600, (s / 60) % 60, s % 60, running ? running->label : "?");
    h += line;
  }
  if (!offTimerOk) h += "<br><span class=warn>Off-timer unavailable: all tests are disabled.</span>";
  h += "</div>";
  h += "<p><b>Gate 6 before power:</b> confirm the buzzer's 5 V rating, active/passive type and "
       "current (the driver review covers &le; 30 mA; unknown or higher needs a new check), Q3's "
       "real C/B/E leads (7.8) and the D1 band at R:I32 (+5 V). Right after power-up, before any "
       "button, R:D6 should read about 0 V.</p>";
  h += "<h2>1. Type unknown: identify it</h2>"
       "<form method=post action=/beep><input type=hidden name=mode value=id>"
       "<button>One 50 ms DC pulse</button></form>"
       "<small>Active (own oscillator): a short beep with a clear pitch. Passive (bare coil): only a "
       "click. The datasheet is the better source; this pulse only confirms it.</small>";
  h += "<h2>2. Active buzzer: DC pulses</h2>"
       "<form method=post action=/beep><input type=hidden name=mode value=active>"
       "<input type=hidden name=count value=3>"
       "<button name=ms value=100>3 &times; 100 ms</button></form>"
       "<form method=post action=/beep><input type=hidden name=mode value=active>"
       "<input type=hidden name=count value=1>"
       "<label><input type=checkbox name=confirmed value=1 required> Type confirmed ACTIVE "
       "(datasheet or meter)</label><br>"
       "<button name=ms value=300>1 &times; 300 ms</button>"
       "<button name=hold value=1>Hold 2 s (meter in series)</button></form>";
  h += "<h2>3. Passive buzzer: square wave, 3 &times; 100 ms</h2>"
       "<form method=post action=/beep><input type=hidden name=mode value=passive>"
       "<input type=hidden name=ms value=100><input type=hidden name=count value=3>";
  static const uint16_t FREQS[] = {1500, 2000, 2300, 2700, 3000, 3500, 4000};
  for (uint16_t f : FREQS) {
    snprintf(line, sizeof line, "<button name=hz value=%u>%u Hz</button>", (unsigned)f, (unsigned)f);
    h += line;
  }
  h += "</form><small>Note the loudest one: a starting value for the alert tone, still to be "
       "calibrated.</small>"
       "<form method=post action=/beep><input type=hidden name=mode value=passive>"
       "<input type=hidden name=hold value=1>"
       "<input type=number name=hz min=500 max=5000 step=10 value=2700 style='width:6rem'> Hz "
       "<button>Hold 2 s (meter in series)</button></form>";
  h += "<h2>Stop</h2><form method=post action=/beep><input type=hidden name=mode value=stop>"
       "<button>Stop now</button></form>";
  h += "<p><small>Meter in series: power off, take out CW20 (R:F32 to R+:27) and put the meter, in "
       "DC current mode, in its place; it shows the average current of the buzzer branch. Above "
       "30 mA: stop, the driver needs a new check first.</small></p>"
       "<p><a href=/status>/status</a> &middot; <a href=/log>/log</a></p></body></html>";
  return h;
}

String statusJson() {
  const esp_partition_t *running = esp_ota_get_running_partition();
  String j;
  j.reserve(900);
  j += "{\"sketch\":\"buzzer_check\",\"uptime_s\":";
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
  j += "},\"buzzer\":{\"gpio\":12,\"state\":\"";
  j += job.drive == Drive::None ? "idle" : (outputOn ? "pulse_on" : "between_pulses");
  j += "\",\"drive\":\"";
  j += job.drive == Drive::Tone ? "tone" : (job.drive == Drive::Dc ? "dc" : "none");
  j += "\",\"hz\":";
  j += String(job.hz);
  j += ",\"pulse_ms\":";
  j += String(job.onMs);
  j += ",\"pulses_left\":";
  j += String(job.pulsesLeft);
  j += ",\"tests_run\":";
  j += String(testsRun);
  j += ",\"pulses_run\":";
  j += String(pulsesRun);
  j += ",\"on_ms_total\":";
  j += String(onMsTotal);
  j += ",\"off_timer_ok\":";
  j += jsonBool(offTimerOk);
  j += ",\"ledc_channel\":";
  j += String(TONE_CHANNEL);
  j += "},\"last_result\":\"";
  j += lastResult;
  j += "\"}";
  return j;
}

void handleRoot() { server.send(200, "text/html; charset=utf-8", pageHtml()); }

void handleStatus() { server.send(200, "application/json", statusJson()); }

void handleLog() { server.send(200, "text/plain; charset=utf-8", logText()); }

void handleBeep() {
  const String mode = server.arg("mode");
  String msg;
  if (mode == "stop") {
    stopAll("Stop pressed");
    msg = "Stopped: GPIO12 is LOW.";
  } else if (mode == "id") {
    msg = startJob(Drive::Dc, 0, ID_PULSE_MS, 1, "identify, one 50 ms DC pulse");
  } else if (mode == "active" || mode == "passive") {
    const bool tone = mode == "passive";
    const bool hold = server.arg("hold") == "1";
    const bool confirmed = server.arg("confirmed") == "1";
    const long ms = hold ? (long)HOLD_MS : server.arg("ms").toInt();
    const long count = hold ? 1 : (server.hasArg("count") ? server.arg("count").toInt() : 1);
    const long hz = tone ? server.arg("hz").toInt() : 0;
    if (tone && (hz < (long)MIN_HZ || hz > (long)MAX_HZ)) {
      msg = "Refused: hz must be 500 to 5000.";
    } else if (!hold && (ms < (long)MIN_PULSE_MS || ms > (long)MAX_PULSE_MS)) {
      msg = "Refused: ms must be 10 to 300.";
    } else if (count < 1 || count > MAX_COUNT) {
      msg = "Refused: count must be 1 to 5.";
    } else if (!tone && !confirmed && (hold || ms > (long)MAX_DC_UNCONFIRMED_MS)) {
      msg = "Refused: DC pulses over 100 ms and the 2 s DC hold need the type confirmed ACTIVE.";
    } else {
      char label[56];
      if (tone) {
        snprintf(label, sizeof label, "passive, %ld x %ld ms at %ld Hz", count, ms, hz);
      } else {
        snprintf(label, sizeof label, "active, %ld x %ld ms DC", count, ms);
      }
      msg = startJob(tone ? Drive::Tone : Drive::Dc, (uint32_t)hz, (uint32_t)ms, (uint8_t)count, label);
    }
  } else {
    msg = "Refused: unknown mode.";
  }
  lastResult = msg;
  server.sendHeader("Location", "/", true);
  server.send(303, "text/plain", msg + "\n");
}

// ---------------------------------------------------------------------------------------------
// Network: OTA and web pages start on the first Wi-Fi connection.

void startNetwork() {
  ArduinoOTA.setHostname(OTA_HOST);
  ArduinoOTA.setPassword(OTA_PASS);
  ArduinoOTA.onStart([]() { stopAll("OTA start: buzzer stopped"); });
  ArduinoOTA.onEnd([]() { logMsg("OTA done, rebooting"); });
  ArduinoOTA.onError([](ota_error_t err) { logMsg("OTA error %u", (unsigned)err); });
  ArduinoOTA.begin();  // also answers as <OTA_HOST>.local

  server.on("/", HTTP_GET, handleRoot);
  server.on("/status", HTTP_GET, handleStatus);
  server.on("/log", HTTP_GET, handleLog);
  server.on("/beep", HTTP_POST, handleBeep);
  server.on("/beep", HTTP_GET, []() { server.send(405, "text/plain", "Use the buttons on / (POST)\n"); });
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
  logMsg("buzzer_check start, reset reason %s", resetReasonText());

  esp_timer_create_args_t timerArgs = {};
  timerArgs.callback = offTimerCallback;  // dispatched from the esp_timer task (the default)
  timerArgs.name = "buzzer_off";
  offTimerOk = esp_timer_create(&timerArgs, &offTimer) == ESP_OK;
  if (!offTimerOk) logMsg("esp_timer_create failed: all buzzer tests disabled");

  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASS);  // connects in the background
}

void loop() {
  watchWifi();
  if (netStarted) {
    ArduinoOTA.handle();  // must keep running in every future sketch
    server.handleClient();
  }
  serviceBuzzer();
  delay(1);
}
