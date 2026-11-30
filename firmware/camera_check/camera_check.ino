// Camera check with the ultrasonic + LCD + buzzer web panel, for the AI-Thinker ESP32-CAM.
// Adds the OV2640 to ultrasonic_check: a live MJPEG stream in a box at the top of the same page, its
// measured resolution, frame rate and JPEG data rate, and an LCD mode that shows them. The rest of
// the page is unchanged (your own LCD text, short beeps, live HC-SR04 distance), so one page shows
// that the camera works and that it disturbs neither the LCD (7.3), the ultrasonic (7.4) nor the
// buzzer (7.5).
//
// Arduino IDE 2: choose board "AI Thinker ESP32-CAM" once for this new sketch folder (that board
//   entry enables PSRAM). partitions.csv keeps the OTA layout and ArduinoOTA stays in.
//   secrets.h = ota_baseline's file plus AP_PASS (and optionally AP_SSID): see secrets.example.h.
// Wi-Fi upload: Sketch > Export Compiled Binary, then in PowerShell in the project folder:
//   .\tools\ota-upload.ps1 camera_check
//   That goes through the router. From a computer on the board's own network: -Address 192.168.4.1
//
// Wi-Fi (workaround added 2026-11-30, firmware only): the board runs its own Wi-Fi network (access
// point, WPA2, name AP_SSID, by default OTA_HOST) and serves the same page on it at
// http://192.168.4.1/, so a phone or laptop that joins it needs no router, on any network. The
// router link (WIFI_SSID) stays for Wi-Fi uploads and for computers on the router, but each attempt
// to join it lasts at most ROUTER_TRY_MS: while the station searches for the router it scans every
// channel, and the board's own network stutters meanwhile. After a failed attempt it tries again
// every ROUTER_RETRY_MS, and only while no device is on the board's network. While the router is
// linked, the board's network must use the router's channel (one radio). The page can drop the
// router link and move the board's network to channel 1, 6 or 11 (A/B test of the router's channel
// and placement); a reboot always brings the router link back.
//
// Camera (CLAUDE.md): CAMERA_MODEL_AI_THINKER pins, every boot at VGA 640x480 JPEG q12, frame
// buffers in PSRAM, CAMERA_GRAB_LATEST, XCLK on LEDC timer 0 / channel 0. Its SCCB bus runs on I2C
// port 1 (sdkconfig), separate from the LCD's Wire on port 0. While streaming, the page can switch
// to 320x240, 400x296 or 480x320 (never above the VGA the buffers were sized for) and JPEG quality
// 10-25. Resolution, JPEG quality, XCLK and STREAM_STALE_MS are proposed starting values; frame
// rate, data rate and lag are measured here, never guaranteed. Streaming is the heaviest Wi-Fi load
// the board has carried so far: watch "last reset" on the page for BROWNOUT (open risk 4).
// Wi-Fi modem sleep is off (WIFI_MODEM_SLEEP): with core 4.0.0's default (on), the first stream fell
// to 1-2 fps. Off keeps the radio awake, which raises the average current.
// Diagnostics (2026-11-30): per frame the stream reports its capture time (the wait in
// esp_camera_fb_get), send time (Wi-Fi delivering the JPEG to the viewer) and the frame's age when
// its send began, so the page shows whether the camera or the link is the slow part and roughly how
// far the picture trails reality (lag = age + send). /status also reports internal RAM (the Wi-Fi
// driver's buffers live there), the phones' signal as the board hears them, and the board network's
// channel width. The page can also lower the transmit power (A/B test: if the stream gets faster
// at lower power, the supply or its path is the suspect).
//
// Stream (reworked 2026-11-30, not yet run on the board): lwIP in core 4.0.0 lets each TCP
// connection have only 5,744 bytes unacknowledged (CONFIG_LWIP_TCP_SND_BUF_DEFAULT, fixed in the
// precompiled libraries; lwIP leaves SO_SNDBUF unimplemented). A ~20 KB VGA frame therefore needs
// about 4 Wi-Fi round trips, so the frame rate falls in step with the round-trip time, and with only
// 4 segments in flight a lost segment usually waits for lwIP's retransmission timer instead of a
// fast retransmit. The stream avoids adding delays of its own:
//   - a raw multipart response (no chunked encoding): 3 socket writes per frame instead of 9;
//   - TCP_NODELAY, so a frame's last, partly filled segment does not wait for the viewer's delayed
//     ACK (up to 200 ms on Windows);
//   - the closing boundary right after each JPEG, so a browser can show the frame at once instead of
//     when the next frame starts;
//   - "fresh frames only": with 2 buffers and CAMERA_GRAB_LATEST, the frame waiting after a long
//     send was captured just after the previous one was taken (about one send time old); a frame
//     older than STREAM_STALE_MS is dropped and the next one taken (at most once per frame).
// Each part carries X-Frame (sequence number) and X-Timestamp (capture start, seconds since boot)
// so a laptop client can spot stale or missing frames. The page opens no stream until Start stream
// is pressed (a running stream takes the link, and the other controls crawl). Page buttons send
// their form in the background (no page reload, so a running stream is not torn down and reopened
// over a slow link), and the page polls /status less often while the stream runs.
//
// Camera power test (added 2026-11-30, not yet run on the board): did the link turn bad because the
// camera runs? Uploads to the earlier sketches without the camera all went through; with
// camera_check running, 2 of 3 failed. The desktop's USB port was ruled out (no change on the
// regulated charger). The page switches the camera On (normal; with no viewer the driver keeps
// capturing), Clock only (sensor powered down via PWDN, 20 MHz XCLK still running) or Off (XCLK
// stopped too), without re-initialising the driver; compare the page's Link test, or pings from a
// computer on the router, between the states. User-reported result: the Link test is fine in all
// three states, but starting the stream still gives under 1 fps and raises ping and Link test times.
//
// Bulk-transfer test (added 2026-11-30, not yet run on the board): the Link test only sends short
// packets, the stream sends full-size ones. If long frames from the board are what fails, short
// exchanges look fine while bulk data crawls. The Speed test downloads filler from port 81 (same
// server and write path as the stream, no camera) for camera On vs Off. The packet size switch sets
// both Wi-Fi interfaces' MTU (TCP segments of MTU - 40) for new connections; the width switch sets
// the board network to 20 or 40 MHz and restarts it.
//
// Boot screen: the LCD starts first, before the camera and Wi-Fi (the big current draws), and shows
// why the board restarted plus each boot step. After a failed boot it shows the step the previous
// boot ended in (kept in RTC memory, which survives resets but not a power-off). Then the info
// screen alternates how to join the board's own network with the router link's state (the boot
// never waits for the router). After 3 brownout resets in a row it stops before the camera
// and Wi-Fi and says so, instead of resetting forever. A blank LCD therefore now means the ESP32 is
// not running at all, or the LCD bus itself is broken.
//
// Web pages (no login: anyone on the board's network or on your router's network can use them):
//   http://192.168.4.1/   the panel on the board's own network; through the router it is
//                         http://<OTA_HOST>.local/ (or its router IP). Start stream loads the
//                         stream box from port 81 of the same address.
//   http://192.168.4.1:81/stream   MJPEG stream (esp_http_server on core 0, one viewer at a time)
//   POST /text    l1, l2 (at most 16 characters each), beep=1 for a short beep
//   POST /screen  action=clear | ip | distance | camera
//   POST /buzz    pattern=beep | double | alert | custom (ms 20-500, count 1-5) | stop
//   POST /us      mode=measure | trigger | off  (A/B test: does the HC-SR04 slow the stream?)
//   POST /link    mode=ap with ch=1 | 6 | 11 (drop the router link) | mode=router (rejoin it)
//   POST /txpower q=78 | 60 | 44 | 34 | 20  (0.25 dBm steps: 19.5 / 15 / 11 / 8.5 / 5 dBm, both links)
//   POST /camera  size=qvga | cif | hvga | vga, or q=10 | 12 | 15 | 20 | 25 (JPEG quality), or
//                 fresh=1 | 0 (fresh frames only); applies to the next frame, no stream restart.
//                 power=on | clock | off (camera power test; size and q need power on)
//   GET  /status  JSON (the page polls it)      GET /log   recent log lines
//   GET  /ping    "ok" (the page's link test)
//   GET  :81/speed?kb=16-1024   filler download (the page's speed test; one viewer at a time)
//   POST /mtu     v=1500 | 1000 | 576   (packet size for new connections, both networks)
//   POST /apwidth mhz=20 | 40   (board network channel width; the board network restarts)
//
// HC-SR04 (stage 7.4): TRIG GPIO2, divided ECHO GPIO15, pulseIn timeout; timeouts and out-of-range
// widths are invalid cycles, never a distance, and with no valid reading in the last second the
// distance is "unavailable". It is the sensor-to-reflector gap, not the torso distance.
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
#include <esp_attr.h>
#include <esp_camera.h>
#include <esp_heap_caps.h>
#include <esp_http_server.h>
#include <esp_wifi.h>
#include <esp_netif.h>
#include <esp_netif_net_stack.h>
#include <lwip/netif.h>
#include <driver/gpio.h>
#include <lwip/sockets.h>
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

// The board's own Wi-Fi network. WPA2 needs a password of 8 to 63 characters: made up, not your
// router's password and not OTA_PASS (or anyone who joins could also upload firmware).
#ifndef AP_SSID
#define AP_SSID OTA_HOST
#endif
#ifndef AP_PASS
#error "Add AP_PASS (8-63 characters) to secrets.h: see secrets.example.h."
#endif
static_assert(std::string_view(AP_SSID).size() >= 1 && std::string_view(AP_SSID).size() <= 32,
              "AP_SSID must be 1 to 32 characters");
static_assert(std::string_view(AP_PASS).size() >= 8 && std::string_view(AP_PASS).size() <= 63,
              "AP_PASS in secrets.h must be 8 to 63 characters (WPA2)");
static_assert(std::string_view(AP_PASS) != "change-me-too", "Choose your own AP_PASS in secrets.h");
static_assert(std::string_view(AP_PASS) != std::string_view(WIFI_PASS),
              "AP_PASS must not be your router's password");
static_assert(std::string_view(AP_PASS) != std::string_view(OTA_PASS), "AP_PASS must differ from OTA_PASS");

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
constexpr int PIN_CAM_PWDN = 32;  // the OV2640's power-down line on the module (HIGH = sensor off).
                                  // esp32-camera sets it up and holds it LOW; only the camera power
                                  // test below drives it HIGH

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
constexpr uint8_t  AP_CHANNEL         = 1;       // board's own network at boot (router's once linked)
constexpr uint8_t  AP_MAX_CLIENTS     = 3;       // devices on the board's own network at a time
constexpr uint32_t ROUTER_TRY_MS      = 20000;   // one router join attempt; then the station stops
constexpr uint32_t ROUTER_RETRY_MS    = 120000;  // next attempt, only while no device is on the AP
constexpr uint32_t LINK_DELAY_MS      = 500;     // the page's link switch runs after its reply
constexpr uint32_t LCD_PAGE_MS        = 3000;    // Wi-Fi info screen: board network / router pages
constexpr int      CAM_XCLK_HZ        = 20000000;  // camera XCLK (esp32-camera default)
constexpr int      CAM_JPEG_QUALITY   = 12;      // 0-63; lower = better quality, larger frames (boot)
constexpr uint16_t STREAM_PORT        = 81;      // MJPEG stream server; the page stays on 80
constexpr uint32_t STREAM_STALE_MS    = 150;     // fresh frames only: drop a waiting frame older than
                                                 // this (must exceed one sensor frame period)
constexpr uint32_t SPEED_DEFAULT_KB   = 256;     // speed test size when the page gives none
constexpr uint32_t SPEED_MIN_KB       = 16;
constexpr uint32_t SPEED_MAX_KB       = 1024;
constexpr uint16_t MTU_NORMAL         = 1500;    // Wi-Fi interfaces' MTU at boot (lwIP default)
constexpr uint32_t LCD_CAM_MS         = 1000;    // LCD refresh in camera mode
constexpr bool     WIFI_MODEM_SLEEP   = false;   // off: the stream needs the radio awake (more current)
constexpr uint32_t BOOT_MSG_MS        = 2500;    // how long an abnormal reset stays on the LCD
constexpr uint8_t  BROWNOUT_STOP_AFTER = 3;      // brownout resets in a row before the boot stops
constexpr uint32_t BOOT_MAGIC         = 0x50434D31;  // marks a valid boot trace in RTC memory

// Stream frame sizes the page offers, smallest first. In JPEG mode the frame buffers are sized for
// the frame size at init (VGA with PSRAM), so only entries up to that one are allowed.
struct FrameSizeOption {
  const char *key;  // the page's value for POST /camera size=
  framesize_t size;
  uint16_t width;
  uint16_t height;
};
const FrameSizeOption FRAME_SIZES[] = {
    {"qvga", FRAMESIZE_QVGA, 320, 240},
    {"cif", FRAMESIZE_CIF, 400, 296},
    {"hvga", FRAMESIZE_HVGA, 480, 320},
    {"vga", FRAMESIZE_VGA, 640, 480},
};
constexpr uint8_t FRAME_SIZE_COUNT = sizeof FRAME_SIZES / sizeof FRAME_SIZES[0];
const uint8_t JPEG_QUALITIES[] = {10, 12, 15, 20, 25};  // the page's choices (higher = smaller frames)
const uint16_t MTU_CHOICES[] = {1500, 1000, 576};       // packet size test (page); TCP segment = MTU - 40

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

enum ScreenMode : uint8_t { SCREEN_INFO, SCREEN_TEXT, SCREEN_DISTANCE, SCREEN_CAMERA };
enum Outcome : uint8_t { OUT_NONE, OUT_VALID, OUT_TIMEOUT, OUT_RANGE, OUT_BUSY };
enum UsMode : uint8_t { US_MEASURE, US_TRIGGER_ONLY, US_OFF };  // A/B test of the stream
enum RouterState : uint8_t { ROUTER_JOINING, ROUTER_UP, ROUTER_GAVE_UP, ROUTER_OFF_BY_USER };
enum LinkAction : uint8_t { LINK_NONE, LINK_AP_ONLY, LINK_REJOIN, LINK_AP_RESTART };  // page switches
enum StreamVia : uint8_t { VIA_NONE, VIA_AP, VIA_ROUTER };           // network carrying the stream
enum CamPower : uint8_t { CAM_ON, CAM_CLOCK_ONLY, CAM_OFF };         // camera power test (page)
enum BootStep : uint8_t {
  STEP_NONE, STEP_LCD, STEP_CAMERA, STEP_WIFI_START, STEP_WIFI_JOIN, STEP_RUNNING, STEP_STREAMING,
  STEP_OTA
};

// Survives resets (brownout, watchdog, software) but not a power-off; checked with BOOT_MAGIC.
struct BootTrace {
  uint32_t magic;
  uint8_t step;       // the boot step or run state the board was in
  uint8_t brownouts;  // brownout resets in a row
  uint8_t check;
};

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
ScreenMode screenMode = SCREEN_INFO;       // info = how to reach the board (Wi-Fi pages)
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
uint8_t usMode = US_MEASURE;               // set from the page; every boot starts measuring

// Camera state. The stream handler runs in the esp_http_server task, so what it shares is atomic.
bool cameraOk = false;
esp_err_t cameraErr = ESP_OK;
uint16_t cameraPid = 0;                    // OV2640 = 0x26
bool cameraPsram = false;
httpd_handle_t streamServer = nullptr;
std::atomic<bool> camStreaming{false};
std::atomic<uint32_t> camWidth{0};
std::atomic<uint32_t> camHeight{0};
std::atomic<uint32_t> camFpsX10{0};        // frames sent per second x 10, over the last second
std::atomic<uint32_t> camKbps{0};          // JPEG data sent, kbit/s, over the last second
std::atomic<uint32_t> camLastBytes{0};
std::atomic<uint32_t> camFramesTotal{0};
std::atomic<uint32_t> camFbFailures{0};
std::atomic<uint32_t> camCaptureUs{0};     // per frame, last window: wait in esp_camera_fb_get()
std::atomic<uint32_t> camSendUs{0};        // per frame, last window: sending the JPEG to the viewer
std::atomic<uint32_t> camSendMaxUs{0};     // longest single send in the last window
std::atomic<uint32_t> camAgeUs{0};         // per frame, last window: frame age when its send began
std::atomic<uint32_t> camLagUs{0};         // per frame, last window: age + send. Estimate of how far the
                                           // picture trails reality (leaves out the last round trip
                                           // and the browser's decoding)
std::atomic<uint32_t> camStaleDropped{0};  // frames dropped by "fresh frames only" since boot
std::atomic<bool> camFreshOnly{true};      // set from the page; every boot starts with it on
std::atomic<uint8_t> camVia{VIA_NONE};     // which network the current viewer uses
uint8_t camQuality = CAM_JPEG_QUALITY;     // JPEG quality now (the page can change it)
uint8_t camSizeIndex = 0;                  // FRAME_SIZES entry now (startCamera, then the page)
uint8_t camMaxSizeIndex = 0;               // largest FRAME_SIZES entry the frame buffers allow
std::atomic<uint8_t> camPower{CAM_ON};     // camera power test; every boot starts on
bool camXclkOn = true;                     // XCLK running (loop's view; only the power test stops it)
camera_config_t camConfig = {};            // the init config, kept to restart XCLK after the test
uint32_t lastLcdCamMs = 0;

// Boot trace
RTC_NOINIT_ATTR BootTrace bootTrace;
uint8_t prevStep = STEP_NONE;        // where the previous boot ended (STEP_NONE after a power-off)
uint8_t brownoutStreak = 0;

// Wi-Fi: the board's own network (access point, always on) and the optional router link
bool apOk = false;
std::atomic<uint32_t> apIpRaw{0};    // the board's network address as lwIP stores it (stream "via")
uint8_t apStations = 0;              // devices on the board's network, polled once a second
RouterState routerState = ROUTER_JOINING;
uint32_t routerSinceMs = 0;          // when the current router state began
uint32_t routerRetryAtMs = 0;        // next automatic attempt after a failed one
const char *routerFail = "";         // why the last attempt failed: not found / rejected / no answer
LinkAction pendingLink = LINK_NONE;  // set by POST /link, run by serviceLink() after the reply
uint8_t pendingChannel = AP_CHANNEL;
uint32_t pendingAtMs = 0;
uint32_t lastLcdInfoMs = 0;
int8_t txPowerChosen = 0;            // transmit power set on the page, in 0.25 dBm; 0 = driver default
uint16_t netMtu = MTU_NORMAL;        // packet size test: both Wi-Fi interfaces' MTU (page)
uint8_t apWidthMhz = 0;              // board network channel width set on the page; 0 = driver default
std::atomic<uint32_t> speedBytes{0}; // last speed test, board's view: bytes written ...
std::atomic<uint32_t> speedMs{0};    // ... and time to the last write
std::atomic<uint8_t> speedPower{CAM_ON};  // camera power state during it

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
std::atomic<bool> otaActive{false};  // also read by the stream task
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

const char *stepText(uint8_t step) {
  switch (step) {
    case STEP_LCD:        return "LCD start";
    case STEP_CAMERA:     return "camera init";
    case STEP_WIFI_START: return "Wi-Fi start";
    case STEP_WIFI_JOIN:  return "Wi-Fi join";
    case STEP_RUNNING:    return "running";
    case STEP_STREAMING:  return "streaming";
    case STEP_OTA:        return "OTA upload";
    default:              return "unknown";
  }
}

void setBootStep(uint8_t step) {
  bootTrace.magic = BOOT_MAGIC;
  bootTrace.step = step;
  bootTrace.brownouts = brownoutStreak;
  bootTrace.check = (uint8_t)(step ^ brownoutStreak ^ 0xA5);
}

// Reads what the previous boot left in RTC memory: the step it ended in and the brownout streak.
void readBootTrace() {
  const esp_reset_reason_t rr = esp_reset_reason();
  const bool valid = rr != ESP_RST_POWERON && bootTrace.magic == BOOT_MAGIC &&
                     bootTrace.check == (uint8_t)(bootTrace.step ^ bootTrace.brownouts ^ 0xA5);
  prevStep = valid ? bootTrace.step : (uint8_t)STEP_NONE;
  if (rr != ESP_RST_BROWNOUT) {
    brownoutStreak = 0;
  } else if (!valid) {
    brownoutStreak = 1;
  } else {
    brownoutStreak = bootTrace.brownouts < 255 ? bootTrace.brownouts + 1 : 255;
  }
  setBootStep(STEP_LCD);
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
  if (otaActive || usMode == US_OFF || now - lastPingMs < US_INTERVAL_MS) return;
  lastPingMs = now;
  if (usMode == US_TRIGGER_ONLY) {  // A/B test: the sensor fires, but the echo is not timed
    digitalWrite(PIN_TRIG, HIGH);
    delayMicroseconds(US_TRIG_US);
    digitalWrite(PIN_TRIG, LOW);
    return;
  }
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

const char *usModeText() {
  return usMode == US_OFF ? "off" : usMode == US_TRIGGER_ONLY ? "trigger_only" : "measure";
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
  if (usMode == US_OFF) return "Ultrasonic off (A/B test): no triggers, no measurements.";
  if (usMode == US_TRIGGER_ONLY)
    return "Trigger only (A/B test): the sensor fires every 100 ms; the echo is not timed.";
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
// Camera (OV2640) and its MJPEG stream.

// esp32-camera's own XCLK control (xclk.c in the precompiled library, global but not in its public
// header; signatures checked against the library's debug info). camera_disable_out_clock() stops
// LEDC channel 0 in the mode the library configured; camera_enable_out_clock() sets it up again
// from the init config. Used only by the camera power test, so GPIO0 stays the camera's XCLK.
extern "C" {
esp_err_t camera_enable_out_clock(const camera_config_t *config);
void camera_disable_out_clock(void);
}

// Index of a frame size in FRAME_SIZES (the table holds every size this sketch uses).
uint8_t frameSizeIndex(framesize_t size) {
  for (uint8_t i = 0; i < FRAME_SIZE_COUNT; i++) {
    if (FRAME_SIZES[i].size == size) return i;
  }
  return 0;
}

// esp32-camera init with the AI-Thinker pin map (CLAUDE.md). Returns esp_camera_init()'s result.
esp_err_t startCamera() {
  camera_config_t c = {};
  c.pin_pwdn = 32;
  c.pin_reset = -1;
  c.pin_xclk = 0;
  c.pin_sccb_sda = 26;
  c.pin_sccb_scl = 27;
  c.pin_d7 = 35;
  c.pin_d6 = 34;
  c.pin_d5 = 39;
  c.pin_d4 = 36;
  c.pin_d3 = 21;
  c.pin_d2 = 19;
  c.pin_d1 = 18;
  c.pin_d0 = 5;
  c.pin_vsync = 25;
  c.pin_href = 23;
  c.pin_pclk = 22;
  c.xclk_freq_hz = CAM_XCLK_HZ;
  c.ledc_timer = LEDC_TIMER_0;      // camera XCLK on LEDC timer 0 / channel 0 (CLAUDE.md)
  c.ledc_channel = LEDC_CHANNEL_0;
  c.pixel_format = PIXFORMAT_JPEG;
  c.jpeg_quality = CAM_JPEG_QUALITY;
  c.grab_mode = CAMERA_GRAB_LATEST;
  c.sccb_i2c_port = 1;              // SCCB runs on I2C port 1 (sdkconfig); the LCD's Wire is port 0
  cameraPsram = psramFound();
  if (cameraPsram) {
    c.frame_size = FRAMESIZE_VGA;   // 640x480
    c.fb_count = 2;
    c.fb_location = CAMERA_FB_IN_PSRAM;
  } else {                          // fallback only: the AI Thinker board entry enables PSRAM
    c.frame_size = FRAMESIZE_QVGA;  // 320x240
    c.fb_count = 1;
    c.fb_location = CAMERA_FB_IN_DRAM;
  }
  camSizeIndex = frameSizeIndex(c.frame_size);
  camMaxSizeIndex = camSizeIndex;   // the JPEG buffers are sized for this one
  camWidth = FRAME_SIZES[camSizeIndex].width;
  camHeight = FRAME_SIZES[camSizeIndex].height;
  camQuality = CAM_JPEG_QUALITY;
  const esp_err_t err = esp_camera_init(&c);
  if (err == ESP_OK) {
    sensor_t *s = esp_camera_sensor_get();
    if (s != nullptr) cameraPid = s->id.PID;
    camConfig = c;
  }
  return err;
}

const char *camPowerText(uint8_t p) {
  return p == CAM_OFF ? "off" : p == CAM_CLOCK_ONLY ? "clock_only" : "on";
}

// Camera power test (2026-11-30): does the running camera disturb Wi-Fi? On = normal (with no
// viewer the driver keeps capturing into its 2 buffers); clock only = sensor powered down (PWDN
// HIGH) while XCLK keeps running; off = sensor powered down and XCLK stopped. The driver stays
// initialised and no buffer is freed, so On needs no re-init. The OV2640 keeps its registers in
// power-down. Returns nullptr, or why it failed.
const char *setCamPower(uint8_t target) {
  if (target == CAM_ON) {
    if (!camXclkOn) {
      if (camera_enable_out_clock(&camConfig) != ESP_OK) return "XCLK did not restart";
      camXclkOn = true;
    }
    gpio_set_level((gpio_num_t)PIN_CAM_PWDN, 0);
    delay(10);  // esp32-camera also waits 10 ms after releasing PWDN at init
    camPower = CAM_ON;
    return nullptr;
  }
  camPower = target;  // first, so the stream stops asking for frames
  gpio_set_level((gpio_num_t)PIN_CAM_PWDN, 1);
  if (target == CAM_OFF && camXclkOn) {
    camera_disable_out_clock();
    camXclkOn = false;
  } else if (target == CAM_CLOCK_ONLY && !camXclkOn) {
    if (camera_enable_out_clock(&camConfig) != ESP_OK) return "XCLK did not restart";
    camXclkOn = true;
  }
  return nullptr;
}

#define STREAM_BOUNDARY "posturecamframe"
// The whole HTTP response head, written once by hand (no chunked encoding). The multipart body then
// runs until the connection closes; the head ends by opening the first part.
const char STREAM_HEAD[] =
    "HTTP/1.1 200 OK\r\n"
    "Content-Type: multipart/x-mixed-replace;boundary=" STREAM_BOUNDARY "\r\n"
    "Cache-Control: no-store\r\n"
    "Access-Control-Allow-Origin: *\r\n"
    "Connection: close\r\n"
    "\r\n"
    "--" STREAM_BOUNDARY "\r\n";
// Sent right after each JPEG: closes that part, so a browser can show the frame at once instead of
// waiting for the next one, and opens the next part.
const char STREAM_NEXT[] = "\r\n--" STREAM_BOUNDARY "\r\n";

// Writes all of buf to the viewer. False once the viewer has left, or the link made no progress for
// the server's send timeout (send_wait_timeout, 5 s).
bool streamSend(httpd_req_t *req, const char *buf, size_t len) {
  while (len > 0) {
    const int n = httpd_send(req, buf, len);
    if (n <= 0) return false;  // HTTPD_SOCK_ERR_*
    buf += n;
    len -= (size_t)n;
  }
  return true;
}

// How long ago the camera started this frame. esp32-camera stamps the frame's first DMA buffer with
// esp_timer_get_time() (its cam_hal links esp_timer_get_time, not gettimeofday).
uint32_t frameAgeUs(const camera_fb_t *fb) {
  if (fb->timestamp.tv_sec == 0 && fb->timestamp.tv_usec == 0) return 0;  // no stamp: never "stale"
  const int64_t started = (int64_t)fb->timestamp.tv_sec * 1000000 + fb->timestamp.tv_usec;
  const int64_t age = esp_timer_get_time() - started;
  if (age <= 0) return 0;
  return age > (int64_t)UINT32_MAX ? UINT32_MAX : (uint32_t)age;
}

// Which network carries a stream: the board's own (the request arrived at its address) or the
// router's (any other local address). esp_http_server's socket is IPv6 with IPv4-mapped addresses.
uint8_t streamVia(httpd_req_t *req) {
  struct sockaddr_storage local = {};
  socklen_t len = sizeof local;
  if (getsockname(httpd_req_to_sockfd(req), (struct sockaddr *)&local, &len) != 0) return VIA_NONE;
  uint32_t ip4 = 0;
  if (local.ss_family == AF_INET) {
    ip4 = ((struct sockaddr_in *)&local)->sin_addr.s_addr;
  } else if (local.ss_family == AF_INET6) {
    ip4 = ((struct sockaddr_in6 *)&local)->sin6_addr.un.u32_addr[3];  // ::ffff:a.b.c.d
  }
  if (ip4 == 0) return VIA_NONE;
  return ip4 == apIpRaw.load() ? VIA_AP : VIA_ROUTER;
}

// One viewer at a time (esp_http_server task, core 0). Sends JPEG frames until the viewer leaves,
// pauses the stream or an OTA upload starts, and measures frame rate, data rate, capture and send
// time, and frame age as it goes. No logMsg() here: the log belongs to loop(), which reports stream
// start and stop.
esp_err_t streamHandler(httpd_req_t *req) {
  if (!cameraOk) {
    httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "camera not initialised");
    return ESP_FAIL;
  }
  if (camPower != CAM_ON) {
    httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "camera switched off for a test");
    return ESP_FAIL;
  }
  // No Nagle: a frame's last, partly filled segment goes out at once instead of waiting until the
  // viewer has acknowledged everything before it (with delayed ACKs, up to 200 ms on Windows).
  const int noDelay = 1;
  setsockopt(httpd_req_to_sockfd(req), IPPROTO_TCP, TCP_NODELAY, &noDelay, sizeof noDelay);
  if (!streamSend(req, STREAM_HEAD, sizeof STREAM_HEAD - 1)) return ESP_FAIL;
  camVia = streamVia(req);  // before camStreaming, so the loop's log line sees it
  camStreaming = true;
  char part[128];           // the longest part header is about 105 characters
  uint32_t seq = 0;         // X-Frame: frames sent on this connection
  uint32_t windowStart = millis();
  uint32_t windowFrames = 0;
  uint32_t windowBytes = 0;
  uint32_t windowCaptureUs = 0;  // capture vs send per frame: is the camera or the link the slow part?
  uint32_t windowSendUs = 0;
  uint32_t windowSendMaxUs = 0;
  uint32_t windowAgeUs = 0;
  while (!otaActive && camPower == CAM_ON) {
    const uint32_t t0 = micros();
    camera_fb_t *fb = esp_camera_fb_get();
    if (fb != nullptr && camFreshOnly && frameAgeUs(fb) > STREAM_STALE_MS * 1000) {
      // This frame waited while the previous one was being sent (with 2 buffers it was captured
      // just after that one was taken): drop it and wait for the next. At most once per frame, so
      // a slow sensor cannot keep the stream waiting.
      esp_camera_fb_return(fb);
      camStaleDropped++;
      fb = esp_camera_fb_get();
    }
    const uint32_t t1 = micros();
    if (fb == nullptr) {
      if (camPower == CAM_ON) camFbFailures++;  // not a failure if the test switched it off
      break;
    }
    const uint32_t ageUs = frameAgeUs(fb);
    const size_t len = fb->len;
    camWidth = fb->width;
    camHeight = fb->height;
    const int n = snprintf(part, sizeof part,
                           "Content-Type: image/jpeg\r\nContent-Length: %u\r\nX-Frame: %lu\r\n"
                           "X-Timestamp: %lu.%06lu\r\n\r\n",
                           (unsigned)len, (unsigned long)seq, (unsigned long)fb->timestamp.tv_sec,
                           (unsigned long)fb->timestamp.tv_usec);
    const bool sent = n > 0 && (size_t)n < sizeof part && streamSend(req, part, (size_t)n) &&
                      streamSend(req, (const char *)fb->buf, len) &&
                      streamSend(req, STREAM_NEXT, sizeof STREAM_NEXT - 1);
    esp_camera_fb_return(fb);
    const uint32_t sendUs = micros() - t1;  // returns once lwIP holds the data (the viewer's ACKs)
    if (!sent) break;  // the viewer closed the page or paused the stream, or the link stalled 5 s
    seq++;
    camLastBytes = len;
    camFramesTotal++;
    windowFrames++;
    windowBytes += len;
    windowCaptureUs += t1 - t0;
    windowSendUs += sendUs;
    windowAgeUs += ageUs;
    if (sendUs > windowSendMaxUs) windowSendMaxUs = sendUs;
    const uint32_t now = millis();
    if (now - windowStart >= 1000) {
      camFpsX10 = windowFrames * 10000UL / (now - windowStart);
      camKbps = (uint32_t)((uint64_t)windowBytes * 8 / (now - windowStart));  // bits per ms = kbit/s
      camCaptureUs = windowCaptureUs / windowFrames;
      camSendUs = windowSendUs / windowFrames;
      camSendMaxUs = windowSendMaxUs;
      camAgeUs = windowAgeUs / windowFrames;
      camLagUs = (uint32_t)(((uint64_t)windowAgeUs + windowSendUs) / windowFrames);
      windowStart = now;
      windowFrames = 0;
      windowBytes = 0;
      windowCaptureUs = 0;
      windowSendUs = 0;
      windowSendMaxUs = 0;
      windowAgeUs = 0;
    }
  }
  camStreaming = false;
  camVia = VIA_NONE;
  camFpsX10 = 0;
  camKbps = 0;
  camCaptureUs = 0;
  camSendUs = 0;
  camSendMaxUs = 0;
  camAgeUs = 0;
  camLagUs = 0;
  return ESP_FAIL;  // the multipart body ends only when the connection closes: let the server close it
}

// Speed test (page, 2026-11-30): sends kb kilobytes of filler from internal RAM through the same
// server, socket options and write path as the stream, without the camera. Short exchanges (the
// Link test) were fine while the stream crawled, so this checks whether bulk data from the board is
// slow on its own, with the camera on or off and at each packet size. The board's time runs to the
// last write (lwIP still holds the last ~5.7 KB); the page measures the full delivery.
esp_err_t speedHandler(httpd_req_t *req) {
  static char filler[1436];  // one full-size segment, in internal RAM
  if (filler[0] == 0) memset(filler, 'x', sizeof filler);
  uint32_t kb = SPEED_DEFAULT_KB;
  char query[64];
  char val[12];
  if (httpd_req_get_url_query_str(req, query, sizeof query) == ESP_OK &&
      httpd_query_key_value(query, "kb", val, sizeof val) == ESP_OK) {
    kb = strtoul(val, nullptr, 10);
  }
  if (kb < SPEED_MIN_KB) kb = SPEED_MIN_KB;
  if (kb > SPEED_MAX_KB) kb = SPEED_MAX_KB;
  const uint32_t total = kb * 1024;
  const int noDelay = 1;
  setsockopt(httpd_req_to_sockfd(req), IPPROTO_TCP, TCP_NODELAY, &noDelay, sizeof noDelay);
  char head[192];
  const int n = snprintf(head, sizeof head,
                         "HTTP/1.1 200 OK\r\nContent-Type: application/octet-stream\r\n"
                         "Content-Length: %lu\r\nCache-Control: no-store\r\n"
                         "Access-Control-Allow-Origin: *\r\nConnection: close\r\n\r\n",
                         (unsigned long)total);
  if (n <= 0 || (size_t)n >= sizeof head || !streamSend(req, head, (size_t)n)) return ESP_FAIL;
  const uint32_t t0 = millis();
  uint32_t sent = 0;
  while (sent < total && !otaActive) {
    const size_t chunk = total - sent < sizeof filler ? total - sent : sizeof filler;
    if (!streamSend(req, filler, chunk)) break;
    sent += chunk;
  }
  speedMs = millis() - t0;
  speedBytes = sent;
  speedPower = camPower.load();
  return ESP_FAIL;  // body length is fixed, but close anyway: one test per connection
}

void startStreamServer() {
  httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
  cfg.server_port = STREAM_PORT;
  cfg.max_open_sockets = 3;     // leave lwIP's 16 sockets for the page, OTA and mDNS
  cfg.lru_purge_enable = true;  // a new viewer replaces a stale connection
  cfg.core_id = 0;              // keep the stream off core 1, where loop() times the HC-SR04 echo
  if (httpd_start(&streamServer, &cfg) != ESP_OK) {
    streamServer = nullptr;
    logMsg("Stream server did not start");
    return;
  }
  httpd_uri_t uri = {};
  uri.uri = "/stream";
  uri.method = HTTP_GET;
  uri.handler = streamHandler;
  uri.user_ctx = nullptr;
  httpd_register_uri_handler(streamServer, &uri);
  uri.uri = "/speed";
  uri.handler = speedHandler;
  httpd_register_uri_handler(streamServer, &uri);
  logMsg("Camera stream on port %u (/stream, /speed), on both networks", (unsigned)STREAM_PORT);
}

// Called from loop(): logs stream start and stop (the stream task itself never writes the log).
void watchStream() {
  static bool wasStreaming = false;
  const bool streaming = camStreaming;
  if (streaming == wasStreaming) return;
  wasStreaming = streaming;
  setBootStep(streaming ? STEP_STREAMING : STEP_RUNNING);
  if (streaming) {
    const uint8_t via = camVia;
    logMsg("Camera stream started, via %s",
           via == VIA_AP ? "the board network" : via == VIA_ROUTER ? "the router" : "?");
  } else {
    logMsg("Camera stream stopped (%lu frames sent since boot)", (unsigned long)camFramesTotal.load());
  }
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

// Seconds until the next automatic router attempt (0 once it is due).
unsigned long routerRetryLeftS() {
  const int32_t left = (int32_t)(routerRetryAtMs - millis());
  return left > 0 ? (unsigned long)left / 1000 : 0;
}

const char *routerStateText() {
  switch (routerState) {
    case ROUTER_UP:      return "linked";
    case ROUTER_JOINING: return "joining";
    case ROUTER_GAVE_UP: return "gave_up";
    default:             return "off";
  }
}

// One line on the router link, for the page and /status.
String routerNote() {
  char note[128];
  switch (routerState) {
    case ROUTER_UP:
      snprintf(note, sizeof note, "linked, %s, %d dBm", WiFi.localIP().toString().c_str(),
               (int)WiFi.RSSI());
      break;
    case ROUTER_JOINING:
      snprintf(note, sizeof note, "joining for %lu s (stops after %lu s)",
               (unsigned long)((millis() - routerSinceMs) / 1000), (unsigned long)(ROUTER_TRY_MS / 1000));
      break;
    case ROUTER_GAVE_UP:
      snprintf(note, sizeof note, "not linked (%s), next try in %lu s%s", routerFail,
               routerRetryLeftS(), apStations ? " once no device is on the board network" : "");
      break;
    default:
      snprintf(note, sizeof note, "off, set from the page (Rejoin router or a reboot brings it back)");
      break;
  }
  return String(note);
}

// Wi-Fi info screen: two pages that alternate every LCD_PAGE_MS. First how to reach the board on
// its own network, then the router link (its IP address, or what the link is doing).
void drawInfoScreen() {
  char row1[24];
  char row2[24];
  const uint32_t now = millis();
  if ((now / LCD_PAGE_MS) % 2 == 0) {
    if (!apOk) {
      snprintf(row1, sizeof row1, "Own Wi-Fi failed");
      snprintf(row2, sizeof row2, "see /log");
    } else {
      if (std::string_view(AP_SSID).size() + 5 <= LCD_COLS) {
        snprintf(row1, sizeof row1, "Join %s", AP_SSID);  // "Join posture-cam"
      } else {
        snprintf(row1, sizeof row1, "%.16s", AP_SSID);
      }
      snprintf(row2, sizeof row2, "open %s", WiFi.softAPIP().toString().c_str());  // "open 192.168.4.1"
    }
  } else if (routerState == ROUTER_UP) {
    snprintf(row1, sizeof row1, "Router link up");
    snprintf(row2, sizeof row2, "%s", WiFi.localIP().toString().c_str());
  } else if (routerState == ROUTER_JOINING) {
    snprintf(row1, sizeof row1, "Router: joining");
    snprintf(row2, sizeof row2, "for %lu s", (unsigned long)((now - routerSinceMs) / 1000));
  } else if (routerState == ROUTER_GAVE_UP) {
    snprintf(row1, sizeof row1, "Router %s", routerFail);  // at most "Router not found"
    snprintf(row2, sizeof row2, "retry in %lu s", routerRetryLeftS());
  } else {
    snprintf(row1, sizeof row1, "Router: off");
    snprintf(row2, sizeof row2, "own Wi-Fi only");
  }
  if (strcmp(row1, shown[0]) == 0 && strcmp(row2, shown[1]) == 0) return;  // unchanged
  setRows(row1, row2);
}

// Boot screen: why the board restarted and, after a failed boot, which step it ended in.
void showBootScreen() {
  if (brownoutStreak > 1) {
    lcdRowf(0, "Brownout x%u", (unsigned)brownoutStreak);
  } else {
    lcdRowf(0, "Reset: %s", resetReasonText());  // at most "Reset: OTHER_WDT"
  }
  if (prevStep != STEP_NONE) {
    lcdRowf(1, "in: %s", stepText(prevStep));  // at most "in: camera init"
  } else {
    LCD_ROW(1, "starting...");
  }
  const esp_reset_reason_t rr = esp_reset_reason();
  if (rr != ESP_RST_POWERON && rr != ESP_RST_SW) delay(BOOT_MSG_MS);  // long enough to read
}

// After BROWNOUT_STOP_AFTER brownout resets in a row: stop before the camera and Wi-Fi start and say
// so, instead of resetting forever. Unplug, fix the supply path, plug in again (a power-off clears it).
void brownoutStop() {
  logMsg("%u brownout resets in a row: camera and Wi-Fi not started", (unsigned)brownoutStreak);
  lcdRowf(0, "Brownout x%u", (unsigned)brownoutStreak);
  LCD_ROW(1, "fix power+replug");
  digitalWrite(PIN_BUZZER, LOW);
  digitalWrite(PIN_TRIG, LOW);
  for (;;) delay(1000);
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

void drawCameraScreen() {
  char row1[24];
  char row2[24];
  if (!cameraOk) {
    snprintf(row1, sizeof row1, "Camera failed");
    snprintf(row2, sizeof row2, "error 0x%x", (unsigned)cameraErr);
  } else {
    snprintf(row1, sizeof row1, "Cam %lux%lu q%u", (unsigned long)camWidth.load(),
             (unsigned long)camHeight.load(), (unsigned)camQuality);  // at most "Cam 640x480 q25"
    const unsigned long fps = camFpsX10.load();
    const unsigned long kbps = camKbps.load();
    if (camPower == CAM_OFF) {
      snprintf(row2, sizeof row2, "off for test");
    } else if (camPower == CAM_CLOCK_ONLY) {
      snprintf(row2, sizeof row2, "clock only test");
    } else if (!camStreaming) {
      snprintf(row2, sizeof row2, "no viewer");
    } else if (fps == 0) {
      snprintf(row2, sizeof row2, "stream starting");
    } else if (kbps < 1000) {
      snprintf(row2, sizeof row2, "%lu.%lufps %lukbps", fps / 10, fps % 10, kbps);
    } else {
      snprintf(row2, sizeof row2, "%lu.%lufps %lu.%02luMbps", fps / 10, fps % 10, kbps / 1000,
               (kbps % 1000) / 10);  // at most "25.0fps 9.99Mbps"
    }
  }
  if (strcmp(row1, shown[0]) == 0 && strcmp(row2, shown[1]) == 0) return;  // unchanged
  setRows(row1, row2);
}

// Re-initialises a non-answering LCD, restores the screen after an OTA error and refreshes the
// distance and camera screens.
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
  if (screenMode == SCREEN_CAMERA && !otaActive && now - lastLcdCamMs >= LCD_CAM_MS) {
    lastLcdCamMs = now;
    drawCameraScreen();
  }
  if (screenMode == SCREEN_INFO && !otaActive && now - lastLcdInfoMs >= 1000) {
    lastLcdInfoMs = now;
    drawInfoScreen();  // the pages alternate; unchanged text is not rewritten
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
  h.reserve(14000);
  h += "<!doctype html><html lang=en><head><meta charset=utf-8>"
       "<meta name=viewport content='width=device-width,initial-scale=1'>"
       "<title>Camera + ultrasonic + LCD + buzzer</title><style>"
       "body{font-family:system-ui,sans-serif;max-width:40rem;margin:1rem auto;padding:0 1rem;"
       "line-height:1.45}h1{font-size:1.3rem}h2{font-size:1.05rem;margin:1.3rem 0 .4rem}"
       ".lcd{display:inline-block;background:#1f4fd1;color:#eef3ff;padding:.5rem .7rem;"
       "border-radius:6px;white-space:pre;font:1.25rem/1.35 ui-monospace,Consolas,monospace}"
       ".lcd.off{background:#666;color:#ddd}.big{font-size:2rem;font-weight:600}"
       "input[type=text]{font:1rem ui-monospace,Consolas,monospace;width:17ch;padding:.3rem}"
       "button{font-size:1rem;padding:.45rem .8rem;margin:.2rem .3rem .2rem 0}form{margin:.3rem 0}"
       ".row{margin:.3rem 0}.note{color:#555;font-size:.9rem}.warn{color:#b00020;font-weight:600}"
       ".cam img{display:block;width:100%;max-width:640px;aspect-ratio:4/3;background:#222;"
       "border-radius:6px;object-fit:contain}"
       "</style></head><body><h1>Posture monitor: camera + ultrasonic + LCD + buzzer</h1>";

  // Camera: the stream box loads from port 81; the script at the end starts it and shows the stats
  h += "<h2>Camera (OV2640)</h2>";
  if (cameraOk) {
    h += "<div class=cam><img id=cam alt=''></div>"
         "<p class=note id=camstats>Stream off. Press Start stream to view the camera.</p>"
         "<button type=button id=camtoggle onclick='camToggle()'>Start stream</button>"
         "<form method=post action=/screen style='display:inline'><button name=action "
         "value=camera>Show camera stats on LCD</button></form>"
         "<form method=post action=/camera>Frame size: ";
    for (uint8_t i = 0; i <= camMaxSizeIndex; i++) {
      snprintf(line, sizeof line, "<button name=size value=%s>%ux%u</button>", FRAME_SIZES[i].key,
               (unsigned)FRAME_SIZES[i].width, (unsigned)FRAME_SIZES[i].height);
      h += line;
    }
    h += " now <b id=camsize>?</b></form><form method=post action=/camera>JPEG quality: ";
    for (uint8_t q : JPEG_QUALITIES) {
      snprintf(line, sizeof line, "<button name=q value=%u>%u</button>", (unsigned)q, (unsigned)q);
      h += line;
    }
    h += " now <b id=camq>?</b></form>"
         "<form method=post action=/camera>Fresh frames only: <button name=fresh value=1>On</button>"
         "<button name=fresh value=0>Off</button> now <b id=camfresh>?</b></form>"
         "<form method=post action=/camera>Camera power (Wi-Fi test): <button name=power value=on>"
         "On</button><button name=power value=clock>Clock only</button><button name=power "
         "value=off>Off</button> now <b id=campower>?</b></form>"
         "<p class=note>The stream stays off until you press Start stream, so the rest of the "
         "page stays quick. Wi-Fi test, to see whether the running camera disturbs the link: with "
         "the stream stopped (and the ultrasonic Off, whose echo timing can hold the page server "
         "for up to 30 ms), run the Link test in the Wi-Fi section, or 50 pings from a computer on "
         "the router, with the camera On, then Off, then Clock only, then On again. Even with no "
         "viewer, On keeps the camera capturing. Clock only powers the sensor down but keeps its "
         "20 MHz clock running; Off stops the clock too. Every boot starts with the camera on. If "
         "the picture does not come back after On, unplug and replug the board.</p>"
         "<p class=note>Per frame, capture is the wait for the camera's next frame and send is the "
         "time Wi-Fi takes to deliver it: a long send points at the link, a long capture at the "
         "camera. Lag is the frame's age when its send began plus the send: roughly how far the "
         "picture trails reality, leaving out the browser. Frame rate, data rate and lag are "
         "measured here, for the frames actually sent. One viewer at a time.</p>"
         "<p class=note>The board lets each connection have only about 5.7 KB on the way at once "
         "(fixed in core 4.0.0), so a frame needs its size divided by 5.7 KB in Wi-Fi round trips. "
         "On a slow link, a smaller frame or a higher quality number (a smaller, rougher JPEG) "
         "therefore raises the frame rate. Fresh frames only drops a frame that waited more than ";
    h += String(STREAM_STALE_MS);
    h += " ms while the previous one was sent, so the picture lags less, at some cost in frame "
         "rate. The settings apply to the next frame without restarting the stream. Frame size, "
         "quality and the drop limit are proposed starting values; every boot starts at 640x480, "
         "q12, fresh frames on.</p>";
  } else {
    snprintf(line, sizeof line,
             "<p class=warn>Camera not initialised (error 0x%x). With the power off, check that "
             "the camera ribbon is seated in the module's connector.</p>",
             (unsigned)cameraErr);
    h += line;
  }

  // Wi-Fi: which network this page came over, both links (live, from /status) and the link switch
  h += "<h2>Wi-Fi</h2><p>This page came over ";
  if (server.client().localIP() == WiFi.softAPIP()) {
    h += "the board's own network <b>";
    h += htmlEscape(AP_SSID);
    h += "</b> (";
    h += WiFi.softAPIP().toString();
    h += ").</p>";
  } else {
    h += "the router (";
    h += WiFi.localIP().toString();
    h += ").</p>";
  }
  h += "<p class=note id=net>Board network and router link: loading...</p>"
       "<p><button type=button onclick='linkTest()'>Link test</button> <span class=note id=lt>20 "
       "small requests to the board, one after another (the stream pauses meanwhile): how many "
       "come back, and how long they take. Each one opens a new connection, so it takes about 2 "
       "round trips.</span></p>"
       "<p><button type=button onclick='speedTest()'>Speed test</button> <span class=note id=st>"
       "Downloads 256 KB of filler from the board through the stream's own server, without the "
       "camera (the stream pauses meanwhile): how fast bulk data leaves the board. Stops after "
       "20 s and reports what arrived.</span></p>"
       "<form method=post action=/mtu>Packet size: <button name=v value=1500>1500</button>"
       "<button name=v value=1000>1000</button><button name=v value=576>576</button> bytes, now "
       "<b id=mtu>?</b></form>"
       "<form method=post action=/apwidth>Board network width: <button name=mhz value=20>20 MHz"
       "</button><button name=mhz value=40>40 MHz</button> (the board network restarts)</form>"
       "<p class=note>The Link test uses only short packets; the stream sends full-size ones. If "
       "long packets from the board are what fails, the Speed test is slow while the Link test is "
       "fine, and a smaller packet size makes it faster. Run the Speed test with the camera On, "
       "then Off: slow in both means the board's radio side, not the camera. Packet size applies "
       "to both networks from the next stream or test; the width applies to the board network. "
       "Both reset at every boot.</p>"
       "<form method=post action=/link onsubmit=\"return confirm('Stop the router link? Computers "
       "that reach the board through the router then lose it, and Wi-Fi uploads, until Rejoin "
       "router is pressed from a device on the board network, or the board is rebooted.')\">"
       "<input type=hidden name=mode value=ap>Board network only, channel: "
       "<button name=ch value=1>1</button><button name=ch value=6>6</button>"
       "<button name=ch value=11>11</button></form>"
       "<form method=post action=/link><button name=mode value=router>Rejoin router</button></form>"
       "<form method=post action=/txpower>Transmit power, dBm: <button name=q value=78>19.5</button>"
       "<button name=q value=60>15</button><button name=q value=44>11</button>"
       "<button name=q value=34>8.5</button><button name=q value=20>5</button> now <b id=txp>?</b>"
       "</form><p class=note>Transmit power applies to both links, and every boot starts at the "
       "driver's default. A/B test: lower power draws less current in each transmit burst, so if "
       "the stream gets faster at lower power, the supply or its path is the suspect. Keep the "
       "phone close at low power.</p>"
       "<p class=note>Board network only: the router link stops and the board's network restarts on "
       "that channel; its devices drop for a moment and must rejoin. Rejoin router: tries for up to ";
  h += String(ROUTER_TRY_MS / 1000);
  h += " s; if found, the board's network moves to the router's channel (one radio) and its devices "
       "drop for a moment.</p><p class=note>If this page does not open on a phone that joined the "
       "board's network, turn off the phone's mobile data for the test: a phone may send traffic "
       "away from a Wi-Fi network that has no internet.</p>";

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
       "<form method=post action=/us>Ultrasonic: <button name=mode value=measure>Measure</button>"
       "<button name=mode value=trigger>Trigger only</button><button name=mode value=off>Off</button>"
       "</form><p class=note>A/B test for the camera: watch the fps while you switch. Off stops the "
       "sensor; Trigger only fires it without timing the echo; Measure does both. Now: <b id=usmode>";
  h += usModeText();
  h += "</b>.</p>"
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
       "<button name=action value=ip>Show Wi-Fi info</button></form>"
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
  h += "<h2>Status</h2><p class=note>Last action: <span id=last>";
  h += htmlEscape(lastResult.c_str());
  h += "</span></p>";
  snprintf(line, sizeof line,
           "<p class=note>Up %lu:%02lu:%02lu &middot; I&sup2;C %lu OK, %lu "
           "failed &middot; beeps %lu &middot; last reset: %s%s%s</p>",
           s / 3600, (s / 60) % 60, s % 60, (unsigned long)i2cOk,
           (unsigned long)i2cFailed, (unsigned long)beepsTotal, resetReasonText(),
           prevStep != STEP_NONE ? " in " : "", prevStep != STEP_NONE ? stepText(prevStep) : "");
  h += line;
  if (esp_reset_reason() == ESP_RST_BROWNOUT) {
    h += "<p class=warn>The last reset was a brownout: stop and check the supply (open risk 4).</p>";
  }
  h += "<p class=note><a href=/status>/status</a> &middot; <a href=/log>/log</a></p>";

  // Live update of the stats, distance, counts, verdict and LCD preview; the stream (off until
  // Start stream is pressed) and its reconnect; the link test; forms sent in the background
  // (single quotes only in the script)
  h += "<script>"
       "function q(i){return document.getElementById(i);}"
       "var camOn=false,camSince=0,camSeen=0,streaming=false,busy=false,again=false,timer=0,"
       "testing=false,power='on';"
       "function camUrl(){return 'http://'+location.hostname+':81/stream?t='+Date.now();}"
       "function camStart(){camSince=Date.now();q('cam').src=camUrl();}"
       // On = wanted; the request itself is made only while the camera power is on (the poll
       // opens it once the camera is back on)
       "function camSet(on){camOn=on;if(!on)q('cam').removeAttribute('src');else if(power=='on')"
       "camStart();q('camtoggle').textContent=on?'Stop stream':'Start stream';}"
       "function camToggle(){camSet(!camOn);}"
       "function rate(k){return k>=1000?(k/1000).toFixed(2)+' Mbit/s':k+' kbit/s';}"
       "function camText(c){if(c.power!='on')return 'Camera '+(c.power=='off'?'off':'clock only "
       "(sensor off)')+' for the Wi-Fi test: no stream.';"
       "if(!c.streaming)return camOn?'Connecting to the stream...':"
       "'Stream off. Press Start stream to view the camera.';"
       "if(!c.fps_x10)return 'Stream starting...';"
       "return c.width+' x '+c.height+' JPEG q'+c.quality+', '+(c.fps_x10/10).toFixed(1)+' fps, '"
       "+rate(c.kbps)+', '+Math.round(c.last_jpeg_bytes/1024)+' KB per frame'"
       "+(c.via=='ap'?', via the board network':c.via=='router'?', via the router':'')"
       "+'. Per frame: capture '+c.capture_ms+' ms, send '+c.send_ms+' ms (longest '"
       "+c.send_max_ms+' ms). Lag about '+c.lag_ms+' ms (frame age '+c.age_ms+' ms when sent). '"
       "+c.stale_dropped+' stale frames dropped since boot.';}"
       "function netText(w){var a=w.ap;return 'Board network '+a.ssid+' ('+a.ip+', channel '"
       "+w.channel+(a.bandwidth_mhz?', '+a.bandwidth_mhz+' MHz wide':'')+'): '"
       "+(a.ok?a.stations+' of '+a.max+' devices'+(a.station_rssi.length?', heard by the board at '"
       "+a.station_rssi.join(' / ')+' dBm':''):'not running')+'. Router: '+w.router_note+'.';}"
       "if(q('cam')){q('cam').onerror=function(){if(camOn&&power=='on')q('camstats').textContent="
       "'No stream from port 81. Stop and start it again, or see /log.';};}"
       // Link test: 20 small requests one after another (stream and polling paused), each limited
       // to 3 s; reports how many came back, median and worst time, and the camera power state
       "function linkTest(){if(testing)return;testing=true;var resume=camOn&&!!q('cam'),"
       "label='camera '+power.replace('_',' '),times=[],fails=0,n=0;if(resume)camSet(false);"
       "q('lt').textContent='Link test running ('+label+')...';"
       "function one(){var ac=window.AbortController?new AbortController():null,t0=performance.now(),"
       "to=setTimeout(function(){if(ac)ac.abort();},3000);"
       "fetch('/ping?t='+Date.now(),{cache:'no-store',signal:ac?ac.signal:undefined})"
       ".then(function(r){return r.text();}).then(function(){times.push(performance.now()-t0);},"
       "function(){fails++;}).finally(function(){clearTimeout(to);if(++n<20)setTimeout(one,100);"
       "else done();});}"
       "function done(){times.sort(function(a,b){return a-b;});var k=times.length;"
       "q('lt').textContent='Link test, '+label+': '+k+' of 20 answered'+(k?', median '"
       "+Math.round(times[k>>1])+' ms, worst '+Math.round(times[k-1])+' ms':'')+(fails?', '+fails"
       "+' failed or over 3 s':'')+'.';testing=false;if(resume)camSet(true);poll();}"
       "setTimeout(one,1500);}"  // gives a stopped stream time to end
       // Speed test: one 256 KB download from port 81 (stream and polling paused), counted as it
       // arrives so a slow link still gives a figure when the 20 s limit stops it
       "function speedTest(){if(testing)return;testing=true;var resume=camOn&&!!q('cam'),"
       "label='camera '+power.replace('_',' ')+', packets '+q('mtu').textContent,got=0,t0=0,"
       "ok=false,ac=window.AbortController?new AbortController():null;if(resume)camSet(false);"
       "q('st').textContent='Speed test running ('+label+')...';"
       "function report(){var s=(performance.now()-t0)/1000;q('st').textContent='Speed test, '"
       "+label+': '+Math.round(got/1024)+' KB in '+s.toFixed(1)+' s = '+(s>0?Math.round(got/1024/s)"
       ":0)+' KB/s'+(ok?'.':' (stopped early: 20 s limit or an error).');testing=false;"
       "if(resume)camSet(true);poll();}"
       "setTimeout(function(){t0=performance.now();var to=setTimeout(function(){if(ac)ac.abort();},"
       "20000);fetch('http://'+location.hostname+':81/speed?kb=256&t='+Date.now(),{cache:'no-store',"
       "signal:ac?ac.signal:undefined}).then(function(r){if(!r.body)return r.arrayBuffer()"
       ".then(function(b){got=b.byteLength;ok=true;});var rd=r.body.getReader();"
       "function pump(){return rd.read().then(function(x){if(x.done){ok=true;return;}"
       "got+=x.value.length;return pump();});}return pump();}).catch(function(){})"
       ".finally(function(){clearTimeout(to);report();});},1500);}"
       "function show(s){var u=s.ultrasonic,c=s.camera;"
       "q('dist').textContent=u.fresh?u.median_cm.toFixed(1)+' cm':'no reading';"
       "q('raw').textContent='Last cycle: '+u.last_outcome.replace(/_/g,' ')"
       "+(u.last_us?', '+u.last_us+' us echo':'');"
       "q('win').textContent='Last '+u.window_count+' cycles: '+u.window_valid+' valid, '"
       "+u.window_timeout+' timeout, '+u.window_range+' out of range, '+u.window_busy+' echo busy';"
       "q('uv').textContent=u.verdict;"
       "if(q('camstats')){q('camstats').textContent=camText(c);q('camsize').textContent=c.frame_size;"
       "q('camq').textContent=c.quality;q('camfresh').textContent=c.fresh_only?'on':'off';"
       "power=c.power;q('campower').textContent=c.power.replace('_',' ');"
       // Started, camera on, but no stream for 6 s (the board ended it after a 5 s stall, or the
       // request was lost): open it again
       "streaming=c.streaming;if(c.streaming)camSeen=Date.now();"
       "else if(camOn&&c.power=='on'&&Date.now()-Math.max(camSince,camSeen)>6000)camStart();}"
       "q('net').textContent=netText(s.wifi);q('txp').textContent=s.wifi.tx_power_dbm;"
       "q('mtu').textContent=s.wifi.mtu;"
       "q('usmode').textContent=u.mode.replace(/_/g,' ');q('last').textContent=s.last_result;"
       "q('lcd').textContent=s.lcd.row1.padEnd(16)+'\\n'+s.lcd.row2.padEnd(16);}"
       // One poll chain at a time; every 2 s while the stream runs, so the stats (a new connection
       // and about 3 KB each time) stay out of its way
       "function poll(){clearTimeout(timer);if(testing){timer=setTimeout(poll,1000);return;}"
       "if(busy){again=true;return;}busy=true;"
       "fetch('/status',{cache:'no-store'}).then(function(r){return r.json();}).then(show)"
       ".catch(function(){}).finally(function(){busy=false;if(again){again=false;poll();}"
       "else timer=setTimeout(poll,streaming&&camOn?2000:700);});}"
       // Forms go in the background (no page reload, so the stream keeps its connection); the
       // reply's redirect is not followed, and the next poll shows the result
       "document.querySelectorAll('form').forEach(function(f){f.addEventListener('submit',"
       "function(e){if(e.defaultPrevented||!window.fetch||!window.URLSearchParams)return;"
       "e.preventDefault();var d=new URLSearchParams(new FormData(f));"
       "if(e.submitter&&e.submitter.name)d.append(e.submitter.name,e.submitter.value);"
       "q('last').textContent='Sending...';"
       "fetch(f.getAttribute('action'),{method:'POST',body:d,redirect:'manual'})"
       ".catch(function(){}).finally(function(){setTimeout(poll,200);});});});"
       "poll();</script></body></html>";
  return h;
}

// Signal of each device on the board's network as the board hears it (dBm), as a JSON array. The
// router link's RSSI says nothing about this link.
String stationRssiJson() {
  String out = "[";
  wifi_sta_list_t list = {};
  if (apOk && esp_wifi_ap_get_sta_list(&list) == ESP_OK) {
    for (int i = 0; i < list.num; i++) {
      if (i > 0) out += ',';
      out += String((int)list.sta[i].rssi);
    }
  }
  out += ']';
  return out;
}

// The board network's channel width in MHz, or null if the driver does not say.
String apBandwidthJson() {
  wifi_bandwidth_t bw = WIFI_BW20;
  if (!apOk || esp_wifi_get_bandwidth(WIFI_IF_AP, &bw) != ESP_OK) return String("null");
  return String(bw == WIFI_BW40 ? 40 : 20);
}

String statusJson() {
  const esp_partition_t *running = esp_ota_get_running_partition();
  const WindowCounts c = windowCounts();
  float cm = 0;
  const bool fresh = freshMedian(cm);
  String j;
  char hex[16];
  j.reserve(3200);
  j += "{\"sketch\":\"camera_check\",\"uptime_s\":";
  j += String(millis() / 1000);
  j += ",\"reset_reason\":\"";
  j += resetReasonText();
  j += "\",\"previous_step\":\"";
  j += prevStep != STEP_NONE ? stepText(prevStep) : "none";
  j += "\",\"brownout_streak\":";
  j += String((unsigned)brownoutStreak);
  j += ",\"running_partition\":\"";
  j += running ? running->label : "?";
  j += "\",\"free_heap\":";
  j += String(ESP.getFreeHeap());
  // Internal RAM holds the Wi-Fi driver's and lwIP's buffers (not allowed in PSRAM in this core):
  // if it shrinks or splits up over minutes, the driver drops packets.
  j += ",\"heap\":{\"internal_free\":";
  j += String((unsigned long)heap_caps_get_free_size(MALLOC_CAP_INTERNAL));
  j += ",\"internal_largest\":";
  j += String((unsigned long)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL));
  j += ",\"internal_min\":";
  j += String((unsigned long)heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL));
  j += ",\"psram_free\":";
  j += String((unsigned long)heap_caps_get_free_size(MALLOC_CAP_SPIRAM));
  j += "}";
  const bool linked = routerState == ROUTER_UP;
  j += ",\"wifi\":{\"connected\":";  // connected, ip and rssi_dbm: the router link
  j += jsonBool(linked);
  j += ",\"ip\":\"";
  j += linked ? WiFi.localIP().toString() : String("");
  j += "\",\"rssi_dbm\":";
  j += linked ? String((int)WiFi.RSSI()) : String("null");
  j += ",\"router_state\":\"";
  j += routerStateText();
  j += "\",\"router_note\":\"";
  j += jsonEscape(routerNote().c_str());
  j += "\",\"channel\":";
  j += String((int)WiFi.channel());  // one radio: the board's network and the router link share it
  j += ",\"power_save\":";
  j += String((int)WiFi.getSleep());  // 0 = none (modem sleep off), 1 = min modem
  j += ",\"mtu\":";  // packet size test: both interfaces' MTU (TCP segments of mtu - 40)
  j += String((unsigned)netMtu);
  j += ",\"tx_power_dbm\":";
  j += String((int)WiFi.getTxPower() / 4.0f, 2);  // the driver's value (0.25 dBm steps)
  j += ",\"ap\":{\"ok\":";
  j += jsonBool(apOk);
  j += ",\"ssid\":\"";
  j += jsonEscape(AP_SSID);
  j += "\",\"ip\":\"";
  j += WiFi.softAPIP().toString();
  j += "\",\"stations\":";
  j += String((unsigned)apStations);
  j += ",\"station_rssi\":";
  j += stationRssiJson();
  j += ",\"bandwidth_mhz\":";
  j += apBandwidthJson();
  j += ",\"max\":";
  j += String((unsigned)AP_MAX_CLIENTS);
  j += "}},\"camera\":{\"ok\":";
  j += jsonBool(cameraOk);
  snprintf(hex, sizeof hex, "\"0x%x\"", (unsigned)cameraErr);
  j += ",\"error\":";
  j += hex;
  snprintf(hex, sizeof hex, "\"0x%02x\"", (unsigned)cameraPid);
  j += ",\"sensor_pid\":";
  j += hex;
  j += ",\"psram\":";
  j += jsonBool(cameraPsram);
  j += ",\"quality\":";
  j += String((unsigned)camQuality);
  j += ",\"frame_size\":\"";  // the setting; width and height below come from the last frame sent
  j += String((unsigned)FRAME_SIZES[camSizeIndex].width);
  j += "x";
  j += String((unsigned)FRAME_SIZES[camSizeIndex].height);
  j += "\",\"fresh_only\":";
  j += jsonBool(camFreshOnly);
  j += ",\"stale_ms\":";
  j += String(STREAM_STALE_MS);
  j += ",\"power\":\"";  // camera power test: on, clock_only (sensor off, XCLK on) or off
  j += camPowerText(camPower);
  j += "\"";
  j += ",\"xclk_mhz\":";
  j += String(CAM_XCLK_HZ / 1000000);
  j += ",\"streaming\":";
  j += jsonBool(camStreaming);
  j += ",\"width\":";
  j += String(camWidth.load());
  j += ",\"height\":";
  j += String(camHeight.load());
  j += ",\"fps_x10\":";
  j += String(camFpsX10.load());
  j += ",\"kbps\":";
  j += String(camKbps.load());
  j += ",\"last_jpeg_bytes\":";
  j += String(camLastBytes.load());
  j += ",\"frames_total\":";
  j += String(camFramesTotal.load());
  j += ",\"fb_failures\":";
  j += String(camFbFailures.load());
  j += ",\"capture_ms\":";
  j += String(camCaptureUs.load() / 1000.0f, 1);
  j += ",\"send_ms\":";
  j += String(camSendUs.load() / 1000.0f, 1);
  j += ",\"send_max_ms\":";
  j += String(camSendMaxUs.load() / 1000.0f, 1);
  j += ",\"age_ms\":";
  j += String(camAgeUs.load() / 1000.0f, 1);
  j += ",\"lag_ms\":";
  j += String(camLagUs.load() / 1000.0f, 1);
  j += ",\"stale_dropped\":";
  j += String(camStaleDropped.load());
  j += ",\"via\":\"";
  j += camVia == VIA_AP ? "ap" : camVia == VIA_ROUTER ? "router" : "";
  j += "\"},\"ultrasonic\":{\"mode\":\"";
  j += usModeText();
  j += "\",\"trig_gpio\":2,\"echo_gpio\":15,\"interval_ms\":";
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
  j += screenMode == SCREEN_TEXT ? "text"
       : screenMode == SCREEN_DISTANCE ? "distance"
       : screenMode == SCREEN_CAMERA ? "camera"
       : "info";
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
  const uint32_t sBytes = speedBytes.load();  // last speed test, board's view (to the last write)
  const uint32_t sMs = speedMs.load();
  j += "},\"speed\":{\"bytes\":";
  j += String(sBytes);
  j += ",\"ms\":";
  j += String(sMs);
  j += ",\"kbytes_per_s\":";
  j += sMs ? String(sBytes / 1.024f / sMs, 1) : String("null");
  j += ",\"camera\":\"";
  j += camPowerText(speedPower);
  j += "\"},\"last_result\":\"";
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

// The page's link test: the smallest possible reply, so its time is mostly the Wi-Fi round trips.
void handlePing() {
  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "text/plain", "ok\n");
}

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
  } else if (action == "camera") {
    screenMode = SCREEN_CAMERA;
    lastLcdCamMs = millis();
    drawCameraScreen();
    finish("Showing the camera stats on the LCD.");
  } else {
    finish("Unknown screen action.");
  }
}

void handleUsMode() {
  const String mode = server.arg("mode");
  if (mode == "measure") {
    usMode = US_MEASURE;
  } else if (mode == "trigger") {
    usMode = US_TRIGGER_ONLY;
  } else if (mode == "off") {
    usMode = US_OFF;
  } else {
    finish("Unknown ultrasonic mode.");
    return;
  }
  digitalWrite(PIN_TRIG, LOW);
  String msg = "Ultrasonic: ";
  msg += usMode == US_MEASURE      ? "measuring."
         : usMode == US_TRIGGER_ONLY ? "trigger only (the echo is not timed)."
                                     : "off (no triggers).";
  finish(msg);
}

// Packet size test (2026-11-30): lwIP gives each new TCP connection a segment size of its
// interface's MTU - 40. If it is the long frames from the board that fail, smaller segments get
// through far better, at more header overhead. Applies to connections opened afterwards (the
// stream and the speed test open a new one each time); an interface restart can reset the MTU, so
// applyLinkSettings() puts it back. Both links: the board network and the router link.
bool setNetMtu(uint16_t mtu) {
  bool any = false;
  esp_netif_t *ifs[] = {WiFi.AP.netif(), WiFi.STA.netif()};
  for (esp_netif_t *nif : ifs) {
    if (nif == nullptr) continue;
    struct netif *n = static_cast<struct netif *>(esp_netif_get_netif_impl(nif));
    if (n == nullptr) continue;
    n->mtu = mtu;
    any = true;
  }
  return any;
}

// The board network's channel width (20 or 40 MHz); false if the driver refused it.
bool setApWidth(uint8_t mhz) {
  return esp_wifi_set_bandwidth(WIFI_IF_AP, mhz == 40 ? WIFI_BW40 : WIFI_BW20) == ESP_OK;
}

void handleMtu() {
  const long v = server.arg("v").toInt();
  for (uint16_t allowed : MTU_CHOICES) {
    if (v != allowed) continue;
    if (!setNetMtu(allowed)) {
      finish("Packet size not changed: the Wi-Fi interfaces are not up.");
      return;
    }
    netMtu = allowed;
    char msg[128];
    snprintf(msg, sizeof msg,
             "Packet size %u bytes (TCP segments of %u): applies from the next stream or speed test.",
             (unsigned)allowed, (unsigned)(allowed - 40));
    finish(msg);
    return;
  }
  finish("Not changed: unknown packet size.");
}

// Runs after the reply (serviceLink): the board network restarts with the new width so its devices
// rejoin with it.
void handleApWidth() {
  const long mhz = server.arg("mhz").toInt();
  if (mhz != 20 && mhz != 40) {
    finish("Not changed: the width must be 20 or 40 MHz.");
    return;
  }
  apWidthMhz = (uint8_t)mhz;
  pendingLink = LINK_AP_RESTART;
  pendingAtMs = millis() + LINK_DELAY_MS;
  char msg[128];
  snprintf(msg, sizeof msg,
           "Board network width %ld MHz: the board network restarts; its devices drop for a moment "
           "and rejoin.",
           mhz);
  finish(msg);
}

// Transmit power for both links (A/B test: lower power draws less current in each transmit
// burst, so a faster stream at lower power points at the supply). Takes effect at once.
void handleTxPower() {
  const long q = server.arg("q").toInt();  // in 0.25 dBm, as wifi_power_t
  if (q != WIFI_POWER_19_5dBm && q != WIFI_POWER_15dBm && q != WIFI_POWER_11dBm &&
      q != WIFI_POWER_8_5dBm && q != WIFI_POWER_5dBm) {
    finish("Not changed: unknown transmit power.");
    return;
  }
  if (!WiFi.setTxPower((wifi_power_t)q)) {
    finish("Transmit power not changed: the Wi-Fi driver refused it.");
    return;
  }
  txPowerChosen = (int8_t)q;
  char msg[80];
  snprintf(msg, sizeof msg, "Transmit power set to %.2f dBm (reads back %.2f dBm).", q / 4.0,
           (int)WiFi.getTxPower() / 4.0);
  finish(msg);
}

// Stream settings from the page: frame size (never above the size the buffers were allocated for),
// JPEG quality, or fresh frames only. They apply to the next frame; the stream keeps running.
// Every boot starts at VGA, CAM_JPEG_QUALITY and fresh frames on.
void handleCamera() {
  sensor_t *s = cameraOk ? esp_camera_sensor_get() : nullptr;
  if (s == nullptr) {
    finish("Not changed: the camera is not initialised.");
    return;
  }
  char msg[112];
  if (server.hasArg("power")) {
    const String v = server.arg("power");
    const uint8_t target = v == "on" ? CAM_ON : v == "clock" ? CAM_CLOCK_ONLY : v == "off" ? CAM_OFF : 255;
    if (target == 255) {
      finish("Not changed: power must be on, clock or off.");
      return;
    }
    const char *err = setCamPower(target);
    if (err != nullptr) {
      snprintf(msg, sizeof msg, "Camera power not changed fully: %s (unplug and replug to recover).",
               err);
      finish(msg);
    } else if (target == CAM_ON) {
      finish("Camera on (capturing). Start the stream to view it.");
    } else if (target == CAM_CLOCK_ONLY) {
      finish("Camera clock only: sensor powered down, 20 MHz XCLK still running. No stream.");
    } else {
      finish("Camera off: sensor powered down and XCLK stopped. No stream.");
    }
    return;
  }
  if (camPower != CAM_ON) {  // the sensor does not answer while powered down
    finish("Not changed: switch the camera power On first.");
    return;
  }
  if (server.hasArg("size")) {
    const String key = server.arg("size");
    for (uint8_t i = 0; i <= camMaxSizeIndex; i++) {
      if (key != FRAME_SIZES[i].key) continue;
      if (s->set_framesize(s, FRAME_SIZES[i].size) != 0) {
        finish("Frame size not changed: the camera driver refused it.");
        return;
      }
      camSizeIndex = i;
      camWidth = FRAME_SIZES[i].width;  // the stream task updates these from the next frame too
      camHeight = FRAME_SIZES[i].height;
      snprintf(msg, sizeof msg, "Frame size set to %ux%u.", (unsigned)FRAME_SIZES[i].width,
               (unsigned)FRAME_SIZES[i].height);
      finish(msg);
      return;
    }
    finish("Not changed: unknown frame size (or larger than the frame buffers allow).");
  } else if (server.hasArg("q")) {
    const long quality = server.arg("q").toInt();
    for (uint8_t allowed : JPEG_QUALITIES) {
      if (quality != allowed) continue;
      if (s->set_quality(s, (int)quality) != 0) {
        finish("JPEG quality not changed: the camera driver refused it.");
        return;
      }
      camQuality = allowed;
      snprintf(msg, sizeof msg,
               "JPEG quality set to %u (a higher number gives smaller, rougher frames).",
               (unsigned)allowed);
      finish(msg);
      return;
    }
    finish("Not changed: unknown JPEG quality.");
  } else if (server.hasArg("fresh")) {
    const String v = server.arg("fresh");
    if (v != "1" && v != "0") {
      finish("Not changed: fresh must be 1 or 0.");
      return;
    }
    camFreshOnly = v == "1";
    if (camFreshOnly) {
      snprintf(msg, sizeof msg,
               "Fresh frames only: on (a frame that waited more than %lu ms is dropped).",
               (unsigned long)STREAM_STALE_MS);
      finish(msg);
    } else {
      finish("Fresh frames only: off (every waiting frame is sent).");
    }
  } else {
    finish("Not changed: give size, q or fresh.");
  }
}

// Board network only (router link off, own network moved to channel 1, 6 or 11), or rejoin the
// router. serviceLink() runs it LINK_DELAY_MS later, so this reply reaches the browser first.
void handleLink() {
  const String mode = server.arg("mode");
  if (mode == "ap") {
    const long ch = server.arg("ch").toInt();
    if (ch != 1 && ch != 6 && ch != 11) {
      finish("Not changed: the channel must be 1, 6 or 11.");
      return;
    }
    pendingChannel = (uint8_t)ch;
    pendingLink = LINK_AP_ONLY;
    pendingAtMs = millis() + LINK_DELAY_MS;
    String msg = "Board network only, channel ";
    msg += ch;
    msg += ": router link off; devices on the board network drop for a moment and must rejoin it.";
    finish(msg);
  } else if (mode == "router") {
    if (routerState == ROUTER_UP || routerState == ROUTER_JOINING) {
      finish("The router link is already up or joining.");
      return;
    }
    pendingLink = LINK_REJOIN;
    pendingAtMs = millis() + LINK_DELAY_MS;
    finish("Rejoining the router. If it is found, the board network moves to the router's channel "
           "and its devices drop for a moment.");
  } else {
    finish("Unknown link mode.");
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
    setBootStep(STEP_OTA);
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
    setBootStep(STEP_RUNNING);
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
  server.on("/us", HTTP_POST, handleUsMode);
  server.on("/link", HTTP_POST, handleLink);
  server.on("/txpower", HTTP_POST, handleTxPower);
  server.on("/camera", HTTP_POST, handleCamera);
  server.on("/ping", HTTP_GET, handlePing);
  server.on("/mtu", HTTP_POST, handleMtu);
  server.on("/apwidth", HTTP_POST, handleApWidth);
  server.onNotFound([]() { server.send(404, "text/plain", "Try / /status /log\n"); });
  server.begin();
  netStarted = true;
  startStreamServer();
  setBootStep(STEP_RUNNING);
  logMsg("Page, stream and Wi-Fi uploads ready on both networks");
}

// Puts back the settings chosen on the page after the Wi-Fi driver reconfigures (the board's network
// restarting, the router link coming up): transmit power, packet size and the board network's
// channel width. Every boot starts at the defaults.
void applyLinkSettings() {
  if (txPowerChosen != 0) WiFi.setTxPower((wifi_power_t)txPowerChosen);
  if (netMtu != MTU_NORMAL) setNetMtu(netMtu);
  if (apWidthMhz != 0) setApWidth(apWidthMhz);
}

// Starts (or moves) the board's own network. If it is still on the router's old channel afterwards,
// it is restarted from scratch so the chosen channel applies.
void startAccessPoint(uint8_t channel) {
  apOk = WiFi.softAP(AP_SSID, AP_PASS, channel, 0, AP_MAX_CLIENTS);
  if (apOk && WiFi.channel() != channel) {
    WiFi.softAPdisconnect(false);
    apOk = WiFi.softAP(AP_SSID, AP_PASS, channel, 0, AP_MAX_CLIENTS);
  }
  const IPAddress ip = WiFi.softAPIP();
  apIpRaw = (uint32_t)ip[0] | ((uint32_t)ip[1] << 8) | ((uint32_t)ip[2] << 16) | ((uint32_t)ip[3] << 24);
  applyLinkSettings();
  if (apOk) {
    logMsg("Board network %s up: http://%s/ (channel %d)", AP_SSID, ip.toString().c_str(),
           (int)WiFi.channel());
  } else {
    logMsg("Board network did not start");
  }
}

// One router attempt, in the background; watchWifi() ends it after ROUTER_TRY_MS.
void startRouterAttempt(const char *why) {
  WiFi.setAutoReconnect(true);       // the driver retries by itself until watchWifi() gives up
  WiFi.begin(WIFI_SSID, WIFI_PASS);  // the board's own network stays up
  routerState = ROUTER_JOINING;
  routerSinceMs = millis();
  logMsg("Router: joining (%s), for up to %lu s", why, (unsigned long)(ROUTER_TRY_MS / 1000));
}

// Stops the station's search: auto-reconnect off first, so a queued "not found" cannot restart it.
// The station interface stays on, so the driver keeps reporting its state; the AP stays up.
void stopRouter(RouterState next) {
  WiFi.setAutoReconnect(false);
  WiFi.disconnect(false, false, 1000);  // waits up to 1 s for an existing link to close
  routerState = next;
  routerSinceMs = millis();
  routerRetryAtMs = routerSinceMs + ROUTER_RETRY_MS;
}

// Once a second: devices on the board's network, and the router link, whose attempts are limited
// because the board's own network stutters while the station searches.
void watchWifi() {
  static uint32_t lastMs = 0;
  const uint32_t now = millis();
  if (now - lastMs < 1000) return;
  lastMs = now;
  const uint8_t stations = WiFi.softAPgetStationNum();
  if (stations != apStations) {
    apStations = stations;
    logMsg("Board network: %u device(s)", (unsigned)stations);
  }
  const bool up = WiFi.status() == WL_CONNECTED;
  if (routerState == ROUTER_OFF_BY_USER) {
    if (up) stopRouter(ROUTER_OFF_BY_USER);  // a retry that was already queued got through
  } else if (up && routerState != ROUTER_UP) {
    routerState = ROUTER_UP;
    routerSinceMs = now;
    WiFi.setAutoReconnect(true);
    applyLinkSettings();
    logMsg("Router linked: %s, %d dBm, channel %d", WiFi.localIP().toString().c_str(),
           (int)WiFi.RSSI(), (int)WiFi.channel());
  } else if (!up && routerState == ROUTER_UP) {
    routerState = ROUTER_JOINING;  // the driver reconnects by itself; limited like any attempt
    routerSinceMs = now;
    logMsg("Router link lost; retrying for up to %lu s", (unsigned long)(ROUTER_TRY_MS / 1000));
  } else if (routerState == ROUTER_JOINING && now - routerSinceMs >= ROUTER_TRY_MS) {
    const wl_status_t st = WiFi.status();
    routerFail = st == WL_NO_SSID_AVAIL    ? "not found"
                 : st == WL_CONNECT_FAILED ? "rejected"
                                           : "no answer";
    stopRouter(ROUTER_GAVE_UP);
    logMsg("Router %s: stopped trying, next try in %lu s", routerFail,
           (unsigned long)(ROUTER_RETRY_MS / 1000));
  } else if (routerState == ROUTER_GAVE_UP && (int32_t)(now - routerRetryAtMs) >= 0) {
    if (apStations == 0) {
      startRouterAttempt("retry");
    } else {
      routerRetryAtMs = now + ROUTER_RETRY_MS;  // a device is using the board's network
    }
  }
}

// Runs the page's link switch once its reply has gone out (never during an OTA upload).
void serviceLink() {
  if (pendingLink == LINK_NONE || otaActive || (int32_t)(millis() - pendingAtMs) < 0) return;
  const LinkAction action = pendingLink;
  pendingLink = LINK_NONE;
  if (action == LINK_AP_ONLY) {
    stopRouter(ROUTER_OFF_BY_USER);
    logMsg("Router link off (page): board network only");
    startAccessPoint(pendingChannel);
  } else if (action == LINK_AP_RESTART) {  // the page's channel width switch
    const uint8_t ch = (uint8_t)WiFi.channel();  // the router's channel while linked
    WiFi.softAPdisconnect(false);
    if (!setApWidth(apWidthMhz)) logMsg("Board network width %u MHz refused by the driver", apWidthMhz);
    startAccessPoint(ch);  // applyLinkSettings() inside sets the width again once it runs
    logMsg("Board network restarted at %u MHz width", apWidthMhz);
  } else {
    startRouterAttempt("page");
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
  readBootTrace();
  logMsg("camera_check start, reset reason %s, previous boot ended in: %s", resetReasonText(),
         prevStep != STEP_NONE ? stepText(prevStep) : "-");

  esp_timer_create_args_t timerArgs = {};
  timerArgs.callback = offTimerCallback;  // dispatched from the esp_timer task (the default)
  timerArgs.name = "buzzer_off";
  offTimerOk = esp_timer_create(&timerArgs, &offTimer) == ESP_OK;
  if (!offTimerOk) logMsg("esp_timer_create failed: the buzzer is disabled");

  // LCD first, so every later step, and a reset during it, shows on the screen.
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
  showBootScreen();
  if (brownoutStreak >= BROWNOUT_STOP_AFTER) brownoutStop();  // never returns

  setBootStep(STEP_CAMERA);
  LCD_ROW(1, "> camera init");
  cameraErr = startCamera();  // before Wi-Fi, so the frame buffers are allocated first
  cameraOk = cameraErr == ESP_OK;
  if (cameraOk) {
    logMsg("Camera ready: sensor PID 0x%02x, %lux%lu JPEG q%d, frame buffers in %s",
           (unsigned)cameraPid, (unsigned long)camWidth.load(), (unsigned long)camHeight.load(),
           CAM_JPEG_QUALITY, cameraPsram ? "PSRAM" : "DRAM");
  } else {
    logMsg("Camera init failed: error 0x%x", (unsigned)cameraErr);
    LCD_ROW(0, "Camera FAILED");
    lcdRowf(1, "error 0x%x", (unsigned)cameraErr);
    delay(BOOT_MSG_MS);
  }

  setBootStep(STEP_WIFI_START);
  LCD_ROW(1, "> Wi-Fi start");
  WiFi.mode(WIFI_AP_STA);           // the board's own network plus the optional router link
  WiFi.setSleep(WIFI_MODEM_SLEEP);  // core 4.0.0 defaults to modem sleep, which throttled the stream
  startAccessPoint(AP_CHANNEL);
  startRouterAttempt("boot");       // in the background, for at most ROUTER_TRY_MS
  startNetwork();                   // page, stream and OTA answer on both networks
  screenMode = SCREEN_INFO;
  drawInfoScreen();
  logMsg("HC-SR04: trigger GPIO2 every %lu ms, echo GPIO15 (idle %s)", (unsigned long)US_INTERVAL_MS,
         digitalRead(PIN_ECHO) == HIGH ? "HIGH" : "LOW");
}

void loop() {
  watchWifi();
  serviceLink();
  if (netStarted) {
    ArduinoOTA.handle();  // must keep running in every future sketch
    server.handleClient();
  }
  serviceBuzzer();
  serviceUltrasonic();
  serviceLcd();
  watchStream();
  delay(1);
}
