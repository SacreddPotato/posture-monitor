// Cable link for the AI-Thinker ESP32-CAM (posture monitor), added 2026-11-30.
//
// The camera stream, HC-SR04 readings, board status, log, LCD text and buzzer commands travel over a
// serial cable instead of Wi-Fi. The ESP32-CAM's UART0 (U0T = GPIO1, U0R = GPIO3) talks to the
// ESP32-CAM-MB adapter's USB-serial chip (FTDI-type on this project's adapter: COM6 on the laptop),
// and the adapter's Micro-USB cable carries it to the laptop (that cable stays the board's only 5 V
// supply). On the laptop, laptop/cable_server.py reads
// the link and serves the control page at http://127.0.0.1:8000/ (see laptop/README.md).
//
// Wi-Fi stays for uploads only: ArduinoOTA (Sketch > Export Compiled Binary, then
// .\tools\ota-upload.ps1 cable_link) plus a read-only http://<OTA_HOST>.local/status and /log for
// when the cable link is down. Station mode on the router only: no access point, no stream and no
// controls over Wi-Fi. Modem sleep stays at the core's default (on), since nothing streams over it.
//
// Wiring: stacked on the adapter, the CAM's U0T and U0R pins sit in the adapter's own sockets, so the
// link needs no extra wiring. In the breadboard it runs through CL01 (L:F2 -> MB:U0T) and CL02
// (L:F3 -> MB:U0R), wired 2026-11-30 (CLAUDE.md, Cable link). Without them this sketch still runs the
// LCD, sensor, buzzer, Wi-Fi uploads and /status; the laptop just sees no link.
//
// Arduino IDE 2: choose board "AI Thinker ESP32-CAM" once for this sketch folder. partitions.csv
// keeps the two-slot OTA layout; secrets.h = a copy of ota_baseline's (WIFI_SSID, WIFI_PASS,
// OTA_HOST, OTA_PASS). There is no Serial Monitor text: UART0 carries the binary link (only a one-line
// banner at boot is plain text). The first upload can go over Wi-Fi from any running OTA sketch
// (.\tools\ota-upload.ps1 cable_link), or over USB with the CAM stacked.
//
// Link protocol (version 1; the laptop side is laptop/cable_link.py). Every frame, both ways:
//   A5 5A | type u8 | flags u8 (0) | seq u16 | len u32 | hcrc u16 | payload (len bytes) | crc u32
// Little-endian. hcrc = low 16 bits of CRC-32 over bytes 2-9 (type to len); crc = CRC-32 over bytes
// 2-9 followed by the payload. CRC-32 is zlib's (Python zlib.crc32). Bytes outside frames are
// skipped: the receiver hunts for A5 5A and checks hcrc before it trusts len.
//   board -> laptop: 0x01 HELLO (JSON, when the link comes up), 0x02 STATUS (JSON, every second while
//     linked), 0x03 VIDEO (16-byte header + JPEG, only while the laptop asks for it), 0x04 LOG (JSON
//     line), 0x05 REPLY (JSON answer to a command), 0x06 PONG (echo of a PING), 0x07 SENSOR (JSON,
//     every HC-SR04 measurement while linked)
//   laptop -> board: 0x81 CMD (URL-encoded text, e.g. id=7&cmd=lcd&l1=Sit%20up&l2=), 0x82 PING (up to
//     64 bytes, echoed; the laptop sends one every second as a keep-alive)
//   VIDEO header: frame number u32, capture start ms u32 (board uptime), send start ms u32, width u16,
//     height u16.
// Commands (cmd=...): hello, status, lcd (l1, l2, beep=1), screen (mode=info|distance|camera|clear),
//   buzz (pattern=beep|double|alert|stop, or custom with ms=20-500 and count=1-5),
//   us (mode=measure|trigger|off), camera (size=qvga|cif|hvga|vga or q=10|12|15|20|25),
//   stream (on=1|0, fps=0-30; 0 = as fast as the link allows), baud (rate=...), baud_ok, reboot.
// Link speed: every boot starts at 115200 baud. The laptop asks for a faster rate (cmd=baud); the
// board answers at the old rate, switches, and keeps the new rate only if the laptop confirms it
// (cmd=baud_ok) within LINK_BAUD_CONFIRM_MS, otherwise it switches back. With no frame from the laptop
// for LINK_SILENT_MS the link counts as down: the stream stops and the rate returns to 115200, where a
// restarted server finds it again. Which rates work depends on the USB-serial chip and the wiring: the
// server tries them, fastest first, and keeps the first that passes its test.
//
// Camera (CLAUDE.md): CAMERA_MODEL_AI_THINKER pins, VGA 640x480 JPEG q12 at every boot, 2 frame
// buffers in PSRAM, CAMERA_GRAB_LATEST, XCLK 20 MHz on LEDC timer 0 / channel 0, SCCB on I2C port 1.
// The camera driver runs from boot; frames go out only while the laptop wants video. For every Wi-Fi
// upload it is de-initialised and the sensor held in power-down, so neither the camera's current nor
// its 20 MHz clock runs during the transfer (an upload failed at 6 % with camera_check's camera
// running and went through at once with it off, 2026-11-30). A stop when idle (CAM_IDLE_OFF_MS) is
// built in but off until a stop/start cycle has been seen to work; each start after a stop is a full
// esp_camera_init(), because PWDN + XCLK alone left the sensor delivering no frames. A camera task takes
// the frames and the TX task sends them, so a silent camera never holds up the link. The link and
// camera tasks run on core 0 with the camera driver, Wi-Fi and the UART interrupt, away from loop()'s
// HC-SR04 echo timing on core 1. Frame size, quality, XCLK, the baud
// rates and every interval below are proposed starting values; frame rate, data rate and link errors
// are measured and reported, never guaranteed.
//
// HC-SR04 (stage 7.4): TRIG GPIO2, divided ECHO GPIO15, pulseIn timeout; timeouts and out-of-range
// widths are invalid cycles, never a distance, and with no valid reading in the last second the
// distance is "unavailable". It is the sensor-to-reflector gap, not the torso distance.
// Buzzer: active type, DC drive (GPIO12 HIGH = sound), every beep ended by esp_timer; rated current
// still unconfirmed (driver review covers <= 30 mA). LCD: 16 characters per row, printable ASCII.
// Boot screen, boot trace and brownout stop as in camera_check.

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
#include <esp_log.h>
#include <driver/gpio.h>
#include <driver/uart.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/queue.h>
#include <freertos/semphr.h>
#include <freertos/ringbuf.h>
#include <ctype.h>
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
constexpr int PIN_CAM_PWDN = 32;  // the OV2640's power-down line on the module (HIGH = sensor off)
constexpr int PIN_LINK_TX  = 1;   // U0T, header pin in L:J2: board -> laptop (into the USB-serial chip's RXD)
constexpr int PIN_LINK_RX  = 3;   // U0R, header pin in L:J3: laptop -> board (from the USB-serial chip's TXD)
constexpr uart_port_t LINK_UART = UART_NUM_0;

// ---- Settings (proposed starting values, not calibrated) ----
constexpr uint32_t I2C_HZ             = 100000;  // gate 5 starting clock (first test passed at it)
constexpr uint16_t I2C_TIMEOUT_MS     = 20;      // per I2C transaction
constexpr uint32_t LCD_BOOT_WAIT_MS   = 500;     // first LCD command after reset: the HD44780 needs
                                                 // > 40 ms after power-up; GPIO14 may toggle at boot
constexpr uint32_t LCD_RETRY_MS       = 5000;    // re-initialise a non-answering LCD this often
constexpr uint32_t LCD_DIST_MS        = 500;     // LCD refresh in distance mode
constexpr uint32_t LCD_CAM_MS         = 1000;    // LCD refresh in camera mode
constexpr uint32_t LCD_PAGE_MS        = 3000;    // info screen: cable page / Wi-Fi page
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
constexpr int      CAM_XCLK_HZ        = 20000000;  // camera XCLK (esp32-camera default)
constexpr int      CAM_JPEG_QUALITY   = 12;      // 0-63; lower = better quality, larger frames (boot)
constexpr uint8_t  CAM_INIT_TRIES     = 3;       // camera driver start attempts (boot and later starts)
constexpr uint32_t CAM_RETRY_MS       = 300;     // sensor powered down between attempts
constexpr uint32_t CAM_IDLE_OFF_MS    = 0;       // stop the driver this long after video stops; 0 = never.
                                                 // Off until a stop/start cycle has been seen to work on
                                                 // the board (the driver is still stopped for uploads)
constexpr uint32_t VIDEO_FPS_MAX      = 30;      // highest frame-rate cap the laptop may set
constexpr uint32_t WIFI_TRY_MS        = 20000;   // one router join attempt; then the station stops
constexpr uint32_t WIFI_RETRY_MS      = 120000;  // next attempt after a failed one
constexpr uint32_t BOOT_MSG_MS        = 2500;    // how long an abnormal reset stays on the LCD
constexpr uint8_t  BROWNOUT_STOP_AFTER = 3;      // brownout resets in a row before the boot stops
constexpr uint32_t BOOT_MAGIC         = 0x434C4B31;  // marks a valid boot trace in RTC memory
// Cable link
constexpr uint32_t LINK_BOOT_BAUD       = 115200;  // every boot; the laptop then asks for more
const uint32_t     LINK_BAUDS[]         = {115200, 230400, 460800, 921600, 1500000, 2000000};
constexpr int      LINK_RX_BUF          = 4096;    // laptop -> board: short commands only
constexpr int      LINK_TX_BUF          = 32768;   // board -> laptop: holds a whole VGA frame, so its
                                                   // camera buffer goes back at once and the next
                                                   // frame is captured while this one is on the wire
constexpr size_t   TX_RING_BYTES        = 16384;   // status, sensor, log, reply and pong frames waiting
constexpr uint32_t RX_MAX_PAYLOAD       = 512;     // longest frame the board accepts from the laptop
constexpr size_t   PONG_MAX             = 64;      // longest PING payload that is echoed
constexpr uint8_t  CMD_QUEUE_LEN        = 8;       // commands waiting for loop()
constexpr uint32_t LINK_BAUD_CONFIRM_MS = 3000;    // a new rate must be confirmed within this
constexpr uint32_t LINK_SILENT_MS       = 5000;    // no frame from the laptop this long = link down
constexpr uint32_t LINK_STATUS_MS       = 1000;    // STATUS frame interval while linked
constexpr uint32_t REBOOT_DELAY_MS      = 300;     // cmd=reboot: time for the reply to go out

// Stream frame sizes, smallest first. In JPEG mode the frame buffers are sized for the frame size at
// init (VGA with PSRAM), so only entries up to that one are allowed.
struct FrameSizeOption {
  const char *key;  // cmd=camera&size=<key>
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
const uint8_t JPEG_QUALITIES[] = {10, 12, 15, 20, 25};  // higher number = smaller, rougher frames

// ---- Link protocol (see the top of this file and laptop/cable_link.py) ----
constexpr uint8_t SYNC0 = 0xA5;
constexpr uint8_t SYNC1 = 0x5A;
constexpr uint8_t PROTO_VERSION = 1;
constexpr size_t  HDR_LEN = 12;
enum : uint8_t {
  T_HELLO = 0x01,
  T_STATUS = 0x02,
  T_VIDEO = 0x03,
  T_LOG = 0x04,
  T_REPLY = 0x05,
  T_PONG = 0x06,
  T_SENSOR = 0x07,
  T_CMD = 0x81,
  T_PING = 0x82,
  T_SET_BAUD = 0xF0,  // internal queue item, never sent: the TX task switches the rate there
};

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
enum UsMode : uint8_t { US_MEASURE, US_TRIGGER_ONLY, US_OFF };
enum CamPower : uint8_t { CAM_ON, CAM_OFF };
enum WifiState : uint8_t { WIFI_JOINING, WIFI_UP, WIFI_WAITING };
enum BootStep : uint8_t { STEP_NONE, STEP_LCD, STEP_CAMERA, STEP_WIFI_START, STEP_RUNNING, STEP_STREAMING, STEP_OTA };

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

struct CmdItem {  // one command from the laptop, waiting for loop()
  uint16_t len;
  char text[RX_MAX_PAYLOAD + 1];
};

WebServer server(80);  // read-only fallback over Wi-Fi: /status and /log

// LCD state
bool i2cStarted = false;
bool sdaIdleHigh = false;
bool sclIdleHigh = false;
uint8_t lcdAddr = 0;                       // PCF8574 address found by the scan; 0 = none
bool lcdOk = false;                        // initialised and answering
uint8_t backlightBit = PCF_BL;             // part of every port write
char shown[2][LCD_COLS + 1] = {"", ""};    // what the LCD should show (also reported in STATUS)
ScreenMode screenMode = SCREEN_INFO;       // info = cable link and Wi-Fi state
uint32_t lastLcdTryMs = 0;
uint32_t lastLcdDistMs = 0;
uint32_t lastLcdCamMs = 0;
uint32_t lastLcdInfoMs = 0;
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
uint8_t usMode = US_MEASURE;               // set by the laptop; every boot starts measuring

// Camera state. The camera task grabs frames and the TX task sends them, so what they share with
// loop() is atomic. Only loop() starts and stops the driver.
bool cameraOk = false;
esp_err_t cameraErr = ESP_OK;
uint16_t cameraPid = 0;                    // OV2640 = 0x26
bool cameraPsram = false;
camera_config_t camConfig = {};            // the boot init config (VGA buffers), reused at every start
bool camDriverUp = false;                  // esp_camera_init() done and not de-initialised (loop only)
uint32_t camStarts = 0;                    // driver starts since boot (boot check included)
uint8_t camQuality = CAM_JPEG_QUALITY;     // JPEG quality now (the laptop can change it)
uint8_t camSizeIndex = 0;                  // FRAME_SIZES entry now
uint8_t camMaxSizeIndex = 0;               // largest FRAME_SIZES entry the frame buffers allow
uint32_t camIdleSinceMs = 0;               // video last wanted (loop's idle power-down timer)
std::atomic<uint8_t> camPower{CAM_OFF};    // CAM_ON = frames may be taken (driver up, not stopping)
std::atomic<bool> videoOn{false};          // the laptop wants video
std::atomic<uint32_t> videoFpsCap{0};      // 0 = as fast as the link allows
std::atomic<bool> camBusy{false};          // camera task inside esp_camera_fb_get() or handing a frame over
std::atomic<bool> txHoldsFb{false};        // TX task taking or sending a frame: no driver stop now
QueueHandle_t fbQueue = nullptr;           // one camera_fb_t* from the camera task to the TX task
std::atomic<uint32_t> camFramesSent{0};
std::atomic<uint32_t> camFbFailures{0};
std::atomic<uint32_t> camLastBytes{0};
std::atomic<uint32_t> camWidth{0};
std::atomic<uint32_t> camHeight{0};
std::atomic<uint32_t> camFpsX10{0};        // frames sent per second x 10, last window (>= 1 s)
std::atomic<uint32_t> camKbps{0};          // JPEG data sent, kbit/s, last window
std::atomic<uint32_t> camCaptureUs{0};     // per frame, last window: wait in esp_camera_fb_get()
std::atomic<uint32_t> camSendUs{0};        // per frame, last window: time to hand the frame to the UART

// Cable link state
QueueHandle_t uartEvents = nullptr;
RingbufHandle_t txRing = nullptr;          // items: [type][payload], sent by the TX task
QueueHandle_t cmdQueue = nullptr;          // CmdItem, run by loop()
SemaphoreHandle_t logMutex = nullptr;
std::atomic<bool> linkUartOk{false};
std::atomic<uint32_t> linkBaud{LINK_BOOT_BAUD};
std::atomic<uint32_t> baudDeadline{0};     // nonzero while a new rate waits for cmd=baud_ok
std::atomic<bool> revertToBoot{false};     // the laptop went silent: back to LINK_BOOT_BAUD
std::atomic<uint32_t> lastPcFrameMs{0};    // last valid frame from the laptop (0 = never)
std::atomic<bool> pcLinked{false};
std::atomic<uint32_t> rxFramesOk{0};
std::atomic<uint32_t> rxCrcErrors{0};
std::atomic<uint32_t> rxHeaderErrors{0};
std::atomic<uint32_t> rxNoiseBytes{0};     // bytes outside any frame
std::atomic<uint32_t> rxOverflows{0};      // UART FIFO or buffer overflows (bytes lost)
std::atomic<uint32_t> rxFrameErrors{0};    // UART framing errors (wrong rate or noise)
std::atomic<uint32_t> rxCmdDropped{0};     // commands dropped because loop() was behind
std::atomic<uint32_t> txFrames{0};
std::atomic<uint32_t> txBytes{0};
std::atomic<uint32_t> txDropped{0};        // messages dropped because the TX queue was full
uint32_t linkUps = 0;                      // loop only
std::atomic<uint32_t> baudFallbacks{0};    // new rates the laptop did not confirm
bool statusDue = false;                    // send a STATUS frame at the next loop pass
uint32_t lastStatusMs = 0;
uint32_t rebootAtMs = 0;                   // cmd=reboot: when to restart (0 = no)

// Boot trace
RTC_NOINIT_ATTR BootTrace bootTrace;
uint8_t prevStep = STEP_NONE;        // where the previous boot ended (STEP_NONE after a power-off)
uint8_t brownoutStreak = 0;

// Wi-Fi (uploads and the read-only /status only)
WifiState wifiState = WIFI_JOINING;
uint32_t wifiSinceMs = 0;            // when the current Wi-Fi state began
uint32_t wifiRetryAtMs = 0;          // next attempt after a failed one
const char *wifiFail = "";           // why the last attempt failed: not found / rejected / no answer
bool netStarted = false;             // OTA and /status started (on the first connection)
std::atomic<bool> otaActive{false};  // a Wi-Fi upload is running (also read by the link tasks)
int otaStep = -1;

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

// Log backlog: kept for /log and for the laptop (sent when the link comes up), numbered so the
// laptop can skip lines it already has.
constexpr size_t LOG_LINES = 40;
constexpr size_t LOG_LEN = 120;
struct LogLine {
  uint32_t n;
  uint32_t ms;
  char text[LOG_LEN];
};
LogLine logRing[LOG_LINES];
uint32_t logSeq = 0;  // lines logged since boot
size_t logNext = 0;
size_t logCount = 0;

// ---------------------------------------------------------------------------------------------
// Small helpers.

const char *jsonBool(bool value) { return value ? "true" : "false"; }

// Copies `in` into `out` as the inside of a JSON string: quotes and backslashes escaped, control and
// non-ASCII characters replaced. Returns the length written (out is always terminated).
size_t jsonEscapeTo(char *out, size_t outLen, const char *in) {
  size_t j = 0;
  for (; *in && j + 2 < outLen; in++) {
    const uint8_t c = (uint8_t)*in;
    if (c == '"' || c == '\\') {
      out[j++] = '\\';
      out[j++] = (char)c;
    } else if (c == '\n' || c == '\r') {
      continue;
    } else {
      out[j++] = (c >= 0x20 && c <= 0x7E) ? (char)c : (c == '\t' ? ' ' : '?');
    }
  }
  out[j] = '\0';
  return j;
}

String jsonEscape(const char *s) {
  char buf[200];
  jsonEscapeTo(buf, sizeof buf, s);
  return String(buf);
}

// CRC-32 as in zlib (Python zlib.crc32): crc32Update(crc32Update(0, a), b) == crc32(a + b).
uint32_t crcTable[256];

void crcInit() {
  for (uint32_t i = 0; i < 256; i++) {
    uint32_t c = i;
    for (int k = 0; k < 8; k++) c = (c & 1) ? 0xEDB88320u ^ (c >> 1) : c >> 1;
    crcTable[i] = c;
  }
}

uint32_t crc32Update(uint32_t crc, const uint8_t *p, size_t n) {
  crc = ~crc;
  while (n--) crc = crcTable[(crc ^ *p++) & 0xFF] ^ (crc >> 8);
  return ~crc;
}

// Puts one message on the TX task's queue. Never waits: when the queue is full the message is
// dropped and counted (the laptop sees the gap in the frame numbers).
bool linkQueue(uint8_t type, const void *data, size_t len) {
  if (txRing == nullptr) return false;
  void *item = nullptr;
  if (xRingbufferSendAcquire(txRing, &item, len + 1, 0) != pdTRUE || item == nullptr) {
    txDropped++;
    return false;
  }
  uint8_t *p = static_cast<uint8_t *>(item);
  p[0] = type;
  if (len) memcpy(p + 1, data, len);
  xRingbufferSendComplete(txRing, item);
  return true;
}

// ---------------------------------------------------------------------------------------------
// Log: kept for /log and the laptop. Also receives the ESP-IDF components' log lines (the camera
// driver's errors, for example), which would otherwise be printed as raw text into the link.

void queueLogLine(const LogLine &l) {
  char buf[LOG_LEN * 2 + 48];
  int n = snprintf(buf, sizeof buf, "{\"n\":%lu,\"t\":%lu.%03lu,\"msg\":\"", (unsigned long)l.n,
                   (unsigned long)(l.ms / 1000), (unsigned long)(l.ms % 1000));
  if (n <= 0 || (size_t)n >= sizeof buf) return;
  n += (int)jsonEscapeTo(buf + n, sizeof buf - n - 3, l.text);
  buf[n++] = '"';
  buf[n++] = '}';
  linkQueue(T_LOG, buf, (size_t)n);
}

// Stores one line (printable ASCII, no line breaks) and sends it while the laptop is linked.
// The caller holds logMutex.
void logStoreLocked(const char *text) {
  LogLine &l = logRing[logNext];
  l.n = ++logSeq;
  l.ms = millis();
  size_t j = 0;
  for (const char *p = text; *p && j < LOG_LEN - 1; p++) {
    const uint8_t c = (uint8_t)*p;
    if (c == '\n' || c == '\r') continue;
    l.text[j++] = (c >= 0x20 && c <= 0x7E) ? (char)c : (c == '\t' ? ' ' : '?');
  }
  l.text[j] = '\0';
  logNext = (logNext + 1) % LOG_LINES;
  if (logCount < LOG_LINES) logCount++;
  if (pcLinked) queueLogLine(l);
}

void logMsg(const char *fmt, ...) {
  char msg[LOG_LEN];
  va_list args;
  va_start(args, fmt);
  vsnprintf(msg, sizeof msg, fmt, args);
  va_end(args);
  if (logMutex == nullptr || xSemaphoreTake(logMutex, pdMS_TO_TICKS(50)) != pdTRUE) return;
  logStoreLocked(msg);
  xSemaphoreGive(logMutex);
}

// esp_log hook (set in setup()). Only error lines are compiled into this core's libraries.
int logVprintf(const char *fmt, va_list args) {
  static char buf[LOG_LEN];  // protected by logMutex
  if (logMutex == nullptr || xSemaphoreTake(logMutex, pdMS_TO_TICKS(5)) != pdTRUE) return 0;
  const int n = vsnprintf(buf, sizeof buf, fmt, args);
  logStoreLocked(buf);
  xSemaphoreGive(logMutex);
  return n;
}

// The backlog, oldest first, onto the TX queue (when the link comes up, or on cmd=hello).
void sendBacklog() {
  if (logMutex == nullptr || xSemaphoreTake(logMutex, pdMS_TO_TICKS(100)) != pdTRUE) return;
  const size_t first = (logNext + LOG_LINES - logCount) % LOG_LINES;
  for (size_t i = 0; i < logCount; i++) queueLogLine(logRing[(first + i) % LOG_LINES]);
  xSemaphoreGive(logMutex);
}

String logText() {
  String text;
  if (logMutex == nullptr || xSemaphoreTake(logMutex, pdMS_TO_TICKS(100)) != pdTRUE) return text;
  text.reserve(logCount * 64);
  const size_t first = (logNext + LOG_LINES - logCount) % LOG_LINES;
  char stamp[16];
  for (size_t i = 0; i < logCount; i++) {
    const LogLine &l = logRing[(first + i) % LOG_LINES];
    snprintf(stamp, sizeof stamp, "%8.3f ", l.ms / 1000.0);
    text += stamp;
    text += l.text;
    text += '\n';
  }
  xSemaphoreGive(logMutex);
  return text;
}

const char *resetReasonText() {
  switch (esp_reset_reason()) {
    case ESP_RST_POWERON:   return "POWERON";
    case ESP_RST_SW:        return "SOFTWARE";  // e.g. the reboot after a Wi-Fi upload or cmd=reboot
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

// One SENSOR frame per measurement while the laptop is linked: the raw outcome plus the median the
// LCD shows. "cm" is null for an invalid cycle and "median_cm" is null when nothing valid is fresh.
void queueSensorFrame(uint32_t now) {
  if (!pcLinked) return;
  float med = 0;
  const bool fresh = freshMedian(med);
  const WindowCounts c = windowCounts();
  char cmText[16] = "null";
  char medText[16] = "null";
  if (lastOutcome == OUT_VALID) snprintf(cmText, sizeof cmText, "%.1f", lastEchoUs / US_PER_CM);
  if (fresh) snprintf(medText, sizeof medText, "%.1f", med);
  char buf[200];
  const int n = snprintf(buf, sizeof buf,
                         "{\"n\":%lu,\"t_ms\":%lu,\"outcome\":\"%s\",\"echo_us\":%lu,\"cm\":%s,"
                         "\"median_cm\":%s,\"fresh\":%s,\"window_valid\":%u,\"window_count\":%u}",
                         (unsigned long)usCycles, (unsigned long)now, outcomeText(lastOutcome),
                         (unsigned long)lastEchoUs, cmText, medText, jsonBool(fresh), (unsigned)c.valid,
                         (unsigned)outcomeCount);
  if (n > 0 && (size_t)n < sizeof buf) linkQueue(T_SENSOR, buf, (size_t)n);
}

// One measurement every US_INTERVAL_MS: trigger pulse on GPIO2, echo width on GPIO15 with a pulseIn
// timeout. A timeout, an out-of-range width or an echo line already HIGH is an invalid cycle.
void serviceUltrasonic() {
  const uint32_t now = millis();
  if (otaActive || usMode == US_OFF || now - lastPingMs < US_INTERVAL_MS) return;
  lastPingMs = now;
  if (usMode == US_TRIGGER_ONLY) {  // test mode: the sensor fires, but the echo is not timed
    digitalWrite(PIN_TRIG, HIGH);
    delayMicroseconds(US_TRIG_US);
    digitalWrite(PIN_TRIG, LOW);
    return;
  }
  usCycles++;
  lastEchoUs = 0;
  echoIdleHigh = digitalRead(PIN_ECHO) == HIGH;
  digitalWrite(PIN_TRIG, HIGH);  // every cycle, even when GPIO15 already reads HIGH (as before)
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
  queueSensorFrame(now);
}

// ---------------------------------------------------------------------------------------------
// Camera (OV2640).

// Index of a frame size in FRAME_SIZES (the table holds every size this sketch uses).
uint8_t frameSizeIndex(framesize_t size) {
  for (uint8_t i = 0; i < FRAME_SIZE_COUNT; i++) {
    if (FRAME_SIZES[i].size == size) return i;
  }
  return 0;
}

// esp_camera_init() with retries. Right after power-up the OV2640 sometimes refuses the first SCCB
// writes: on the first boot after an upload, init failed with 0x20002 (frame size not set) and a plain
// reboot then worked (2026-11-30). Between attempts the sensor is powered down for CAM_RETRY_MS, and
// the driver's own init powers it up again. Returns the last attempt's result.
esp_err_t cameraInitRetry(const camera_config_t &cfg) {
  esp_err_t err = ESP_FAIL;
  for (uint8_t attempt = 1; attempt <= CAM_INIT_TRIES; attempt++) {
    camera_config_t c = cfg;  // esp_camera_init() takes a non-const pointer
    err = esp_camera_init(&c);
    if (err == ESP_OK) {
      if (attempt > 1) logMsg("Camera started on attempt %u", (unsigned)attempt);
      return ESP_OK;
    }
    logMsg("Camera init attempt %u of %u failed: error 0x%x", (unsigned)attempt, (unsigned)CAM_INIT_TRIES,
           (unsigned)err);
    pinMode(PIN_CAM_PWDN, OUTPUT);  // the driver cleans up after a failed init; give the sensor a rest
    digitalWrite(PIN_CAM_PWDN, HIGH);
    delay(CAM_RETRY_MS);
  }
  return err;
}

// esp32-camera init with the AI-Thinker pin map (CLAUDE.md). Returns esp_camera_init()'s result.
esp_err_t startCamera() {
  camera_config_t c = {};
  c.pin_pwdn = PIN_CAM_PWDN;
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
  camConfig = c;  // kept even if this start fails, so a later video request can try again
  const esp_err_t err = cameraInitRetry(c);
  if (err == ESP_OK) {
    sensor_t *s = esp_camera_sensor_get();
    if (s != nullptr) cameraPid = s->id.PID;
    camDriverUp = true;
    camStarts++;
    camPower = CAM_ON;
  }
  return err;
}

// Camera power. The driver runs from boot; frames go out only while the laptop wants video. For every
// Wi-Fi upload it is de-initialised (esp_camera_deinit) and the sensor held in power-down (PWDN HIGH);
// with CAM_IDLE_OFF_MS > 0 also that long after video stops. Every start after a stop is a full
// esp_camera_init(). Stopping only XCLK and raising PWDN with the driver still initialised
// (camera_check's power test) left this module's OV2640 delivering no frames afterwards (2026-11-30:
// 0 frames sent, 5 frame timeouts), so the sensor apparently loses its register settings in
// power-down; a full init writes them again. Called from loop() only.

// Starts the driver (or reuses one still up) with the chosen frame size and quality. True if running.
// After a failed boot-time start (cameraOk false) this is the retry: every video request tries again.
bool camStart() {
  if (!camDriverUp) {
    if (camConfig.xclk_freq_hz == 0) return false;  // startCamera() never ran (cannot happen after setup)
    camera_config_t c = camConfig;  // VGA buffers, so every size up to VGA can be chosen later
    c.jpeg_quality = camQuality;
    const esp_err_t err = cameraInitRetry(c);
    if (err != ESP_OK) {
      cameraErr = err;
      cameraOk = false;
      return false;
    }
    if (!cameraOk) logMsg("Camera recovered after a failed start");
    cameraOk = true;
    cameraErr = ESP_OK;
    camDriverUp = true;
    camStarts++;
    sensor_t *s = esp_camera_sensor_get();
    if (s != nullptr) {
      cameraPid = s->id.PID;
      if (camSizeIndex != camMaxSizeIndex) s->set_framesize(s, FRAME_SIZES[camSizeIndex].size);
    }
  }
  camPower = CAM_ON;
  return true;
}

// Stops the driver once no task can touch a frame buffer: the camera task is not in
// esp_camera_fb_get() or handing a frame over, no frame waits in fbQueue, and the TX task holds none.
// camPower goes to CAM_OFF first, so nothing new starts (each task sets its flag before it checks
// camPower). Waits up to waitMs; false if a task is still busy (call again later).
bool camStop(uint32_t waitMs) {
  camPower = CAM_OFF;
  if (!camDriverUp) return true;
  const uint32_t t0 = millis();
  for (;;) {
    const bool busy = camBusy || txHoldsFb || (fbQueue != nullptr && uxQueueMessagesWaiting(fbQueue) > 0);
    if (!busy) break;
    if (millis() - t0 >= waitMs) return false;
    delay(5);
  }
  esp_camera_deinit();
  camDriverUp = false;
  pinMode(PIN_CAM_PWDN, OUTPUT);  // sensor powered down until the next start
  digitalWrite(PIN_CAM_PWDN, HIGH);
  return true;
}

// Called from loop(): start the camera when video is wanted (after a failed upload it is off), and
// stop it CAM_IDLE_OFF_MS after video ends if that is set.
void serviceCamera() {
  if (otaActive) return;
  const uint32_t now = millis();
  if (videoOn) {
    camIdleSinceMs = now;
    if (camPower != CAM_ON && !camStart()) {
      videoOn = false;
      logMsg("Video off: the camera did not start");
    }
  } else if (CAM_IDLE_OFF_MS > 0 && camDriverUp && now - camIdleSinceMs >= CAM_IDLE_OFF_MS) {
    if (camStop(0)) logMsg("Camera off (no video wanted)");  // retried every pass until no task is busy
  }
}

// When the camera started this frame, in ms of uptime (esp32-camera stamps it with
// esp_timer_get_time(), the same clock as millis()).
uint32_t frameStartMs(const camera_fb_t *fb) {
  return (uint32_t)((int64_t)fb->timestamp.tv_sec * 1000 + fb->timestamp.tv_usec / 1000);
}

std::atomic<uint32_t> camCaptureUsLast{0};  // camera task: wait in esp_camera_fb_get() for the last frame

// Camera task (core 0): takes frames while video is wanted and hands each to the TX task through
// fbQueue (the TX task returns it after sending). esp_camera_fb_get() can wait up to 4 s when the
// sensor delivers nothing; that wait happens here, so the link keeps answering meanwhile.
void camTask(void *) {
  uint32_t lastTakeMs = 0;
  uint8_t failsInRow = 0;
  for (;;) {
    if (!videoOn || camPower != CAM_ON || otaActive) {
      failsInRow = 0;
      vTaskDelay(pdMS_TO_TICKS(10));
      continue;
    }
    const uint32_t cap = videoFpsCap;
    if (cap > 0 && millis() - lastTakeMs < 1000 / cap) {
      vTaskDelay(pdMS_TO_TICKS(5));
      continue;
    }
    camBusy = true;  // before checking again, so loop() never stops the driver under us
    if (videoOn && camPower == CAM_ON && !otaActive) {
      const uint32_t t0 = micros();
      camera_fb_t *fb = esp_camera_fb_get();
      camCaptureUsLast = micros() - t0;
      if (fb == nullptr) {
        camFbFailures++;
        if (++failsInRow >= 3) {
          videoOn = false;
          logMsg("Camera delivered no frame 3 times in a row: video off");
        }
      } else {
        failsInRow = 0;
        lastTakeMs = millis();
        if (xQueueSend(fbQueue, &fb, pdMS_TO_TICKS(2000)) != pdTRUE) esp_camera_fb_return(fb);
      }
    }
    camBusy = false;
  }
}

// ---------------------------------------------------------------------------------------------
// Cable link: TX task (owns UART0's transmit side and the link rate) and RX task (frame parser).
// Both run on core 0. No logMsg() from the RX task: it only counts.

uint16_t txSeq = 0;         // TX task only
uint32_t baudPrev = LINK_BOOT_BAUD;  // TX task only: the rate to go back to

// One frame: header, payload in up to two parts (a and b; b may be empty), CRC. Blocks while the
// UART's TX buffer is full, which paces the camera to the link.
void sendFrame(uint8_t type, const uint8_t *a, size_t alen, const uint8_t *b, size_t blen) {
  const uint32_t len = (uint32_t)(alen + blen);
  uint8_t h[HDR_LEN];
  h[0] = SYNC0;
  h[1] = SYNC1;
  h[2] = type;
  h[3] = 0;
  h[4] = (uint8_t)(txSeq & 0xFF);
  h[5] = (uint8_t)(txSeq >> 8);
  txSeq++;
  h[6] = (uint8_t)(len & 0xFF);
  h[7] = (uint8_t)((len >> 8) & 0xFF);
  h[8] = (uint8_t)((len >> 16) & 0xFF);
  h[9] = (uint8_t)((len >> 24) & 0xFF);
  uint32_t crc = crc32Update(0, h + 2, 8);
  h[10] = (uint8_t)(crc & 0xFF);
  h[11] = (uint8_t)((crc >> 8) & 0xFF);
  if (alen) crc = crc32Update(crc, a, alen);
  if (blen) crc = crc32Update(crc, b, blen);
  const uint8_t t[4] = {(uint8_t)(crc & 0xFF), (uint8_t)((crc >> 8) & 0xFF), (uint8_t)((crc >> 16) & 0xFF),
                        (uint8_t)(crc >> 24)};
  uart_write_bytes(LINK_UART, h, HDR_LEN);
  if (alen) uart_write_bytes(LINK_UART, a, alen);
  if (blen) uart_write_bytes(LINK_UART, b, blen);
  uart_write_bytes(LINK_UART, t, 4);
  txFrames++;
  txBytes += HDR_LEN + len + 4;
}

// Changes the UART rate once everything already queued has left at the old rate.
void setLinkBaud(uint32_t baud) {
  uart_wait_tx_done(LINK_UART, pdMS_TO_TICKS(3000));
  uart_set_baudrate(LINK_UART, baud);
  linkBaud = baud;
}

// Falls back after an unconfirmed rate change, or to the boot rate once the laptop went silent.
void serviceBaudTx() {
  uint32_t d = baudDeadline.load();
  if (d != 0 && (int32_t)(millis() - d) >= 0 && baudDeadline.compare_exchange_strong(d, 0)) {
    const uint32_t from = linkBaud;
    setLinkBaud(baudPrev);
    baudFallbacks++;
    logMsg("Laptop did not confirm %lu baud within %lu s: back to %lu", (unsigned long)from,
           (unsigned long)(LINK_BAUD_CONFIRM_MS / 1000), (unsigned long)baudPrev);
  }
  if (revertToBoot.exchange(false)) {
    baudDeadline = 0;
    if (linkBaud != LINK_BOOT_BAUD) setLinkBaud(LINK_BOOT_BAUD);
  }
}

void handleTxItem(const uint8_t *item, size_t size) {
  if (size < 1) return;
  if (item[0] == T_SET_BAUD) {
    if (size < 5) return;
    uint32_t rate;
    memcpy(&rate, item + 1, 4);
    baudPrev = linkBaud;
    setLinkBaud(rate);
    baudDeadline = (millis() + LINK_BAUD_CONFIRM_MS) | 1;  // never 0
    return;
  }
  sendFrame(item[0], item + 1, size - 1, nullptr, 0);
}

// Sends the frame the camera task handed over, if any, and gives its buffer back. Never waits for the
// camera. False if no frame was waiting.
bool sendQueuedFrame() {
  static uint32_t windowStart = 0;
  static uint32_t windowFrames = 0;
  static uint32_t windowBytes = 0;
  static uint32_t windowCaptureUs = 0;
  static uint32_t windowSendUs = 0;
  camera_fb_t *fb = nullptr;
  txHoldsFb = true;  // before taking from the queue, so loop() never stops the driver under us
  if (fbQueue == nullptr || xQueueReceive(fbQueue, &fb, 0) != pdTRUE || fb == nullptr) {
    txHoldsFb = false;
    if (!videoOn && (windowFrames || camFpsX10)) {  // video ended: clear the rate shown
      windowFrames = 0;
      windowBytes = 0;
      windowCaptureUs = 0;
      windowSendUs = 0;
      camFpsX10 = 0;
      camKbps = 0;
    }
    return false;
  }
  const uint32_t t1 = micros();
  const uint32_t sendMs = millis();
  uint8_t meta[16];
  const uint32_t frameNo = camFramesSent.load() + 1;
  const uint32_t capMs = frameStartMs(fb);
  const uint16_t w = (uint16_t)fb->width;
  const uint16_t hgt = (uint16_t)fb->height;
  memcpy(meta + 0, &frameNo, 4);
  memcpy(meta + 4, &capMs, 4);
  memcpy(meta + 8, &sendMs, 4);
  memcpy(meta + 12, &w, 2);
  memcpy(meta + 14, &hgt, 2);
  const size_t len = fb->len;
  sendFrame(T_VIDEO, meta, sizeof meta, fb->buf, len);
  esp_camera_fb_return(fb);
  txHoldsFb = false;
  const uint32_t sendUs = micros() - t1;
  camFramesSent = frameNo;
  camLastBytes = len;
  camWidth = w;
  camHeight = hgt;
  const uint32_t now = millis();
  if (windowFrames == 0) windowStart = now;
  windowFrames++;
  windowBytes += len;
  windowCaptureUs += camCaptureUsLast.load();
  windowSendUs += sendUs;
  if (now - windowStart >= 1000) {
    camFpsX10 = windowFrames * 10000UL / (now - windowStart);
    camKbps = (uint32_t)((uint64_t)windowBytes * 8 / (now - windowStart));  // bits per ms = kbit/s
    camCaptureUs = windowCaptureUs / windowFrames;
    camSendUs = windowSendUs / windowFrames;
    windowFrames = 0;
    windowBytes = 0;
    windowCaptureUs = 0;
    windowSendUs = 0;
  }
  return true;
}

// RX parser: hunts for A5 5A, checks the header CRC before trusting the length, then the frame CRC.
enum RxState : uint8_t { RX_SYNC0, RX_SYNC1, RX_HEADER, RX_PAYLOAD, RX_CRC };
RxState rxState = RX_SYNC0;
uint8_t rxHdr[HDR_LEN];
uint8_t rxHdrN = 0;
uint8_t rxPayload[RX_MAX_PAYLOAD];
uint32_t rxLen = 0;
uint32_t rxN = 0;
uint8_t rxCrc[4];
uint8_t rxCrcN = 0;

void rxFrame(uint8_t type, const uint8_t *payload, uint32_t len) {
  rxFramesOk++;
  lastPcFrameMs = millis() | 1;  // never 0
  if (type == T_PING) {
    linkQueue(T_PONG, payload, len < PONG_MAX ? len : PONG_MAX);
  } else if (type == T_CMD) {
    static CmdItem item;  // RX task only
    item.len = (uint16_t)len;
    memcpy(item.text, payload, len);
    item.text[len] = '\0';
    if (cmdQueue == nullptr || xQueueSend(cmdQueue, &item, 0) != pdTRUE) rxCmdDropped++;
  }
}

void rxByte(uint8_t b) {
  switch (rxState) {
    case RX_SYNC0:
      if (b == SYNC0) {
        rxState = RX_SYNC1;
      } else {
        rxNoiseBytes++;
      }
      break;
    case RX_SYNC1:
      if (b == SYNC1) {
        rxHdr[0] = SYNC0;
        rxHdr[1] = SYNC1;
        rxHdrN = 2;
        rxState = RX_HEADER;
      } else if (b != SYNC0) {
        rxNoiseBytes += 2;
        rxState = RX_SYNC0;
      }
      break;
    case RX_HEADER: {
      rxHdr[rxHdrN++] = b;
      if (rxHdrN < HDR_LEN) break;
      const uint32_t hc = crc32Update(0, rxHdr + 2, 8);
      const uint16_t got = (uint16_t)(rxHdr[10] | (rxHdr[11] << 8));
      rxLen = (uint32_t)rxHdr[6] | ((uint32_t)rxHdr[7] << 8) | ((uint32_t)rxHdr[8] << 16) |
              ((uint32_t)rxHdr[9] << 24);
      if (got != (uint16_t)(hc & 0xFFFF) || rxLen > RX_MAX_PAYLOAD) {
        rxHeaderErrors++;
        rxState = RX_SYNC0;
        break;
      }
      rxN = 0;
      rxCrcN = 0;
      rxState = rxLen ? RX_PAYLOAD : RX_CRC;
      break;
    }
    case RX_PAYLOAD:
      rxPayload[rxN++] = b;
      if (rxN == rxLen) rxState = RX_CRC;
      break;
    case RX_CRC:
      rxCrc[rxCrcN++] = b;
      if (rxCrcN < 4) break;
      {
        uint32_t crc = crc32Update(0, rxHdr + 2, 8);
        crc = crc32Update(crc, rxPayload, rxLen);
        const uint32_t got = (uint32_t)rxCrc[0] | ((uint32_t)rxCrc[1] << 8) | ((uint32_t)rxCrc[2] << 16) |
                             ((uint32_t)rxCrc[3] << 24);
        if (got == crc) {
          rxFrame(rxHdr[2], rxPayload, rxLen);
        } else {
          rxCrcErrors++;
        }
      }
      rxState = RX_SYNC0;
      break;
  }
}

void rxTask(void *) {
  static uint8_t buf[256];
  uart_event_t ev;
  for (;;) {
    if (xQueueReceive(uartEvents, &ev, pdMS_TO_TICKS(100)) != pdTRUE) continue;
    switch (ev.type) {
      case UART_DATA: {
        size_t avail = 0;
        uart_get_buffered_data_len(LINK_UART, &avail);
        while (avail > 0) {
          const int n = uart_read_bytes(LINK_UART, buf, avail < sizeof buf ? avail : sizeof buf, 0);
          if (n <= 0) break;
          for (int i = 0; i < n; i++) rxByte(buf[i]);
          avail -= (size_t)n;
        }
        break;
      }
      case UART_FIFO_OVF:
      case UART_BUFFER_FULL:
        rxOverflows++;
        uart_flush_input(LINK_UART);
        xQueueReset(uartEvents);
        rxState = RX_SYNC0;
        break;
      case UART_FRAME_ERR:
        rxFrameErrors++;
        break;
      default:
        break;
    }
  }
}

// Installs the UART driver from core 0 (so its interrupt runs there), starts the RX task, then
// sends: queued messages first, then one video frame, again and again.
void txTask(void *) {
  bool ok = uart_driver_install(LINK_UART, LINK_RX_BUF, LINK_TX_BUF, 16, &uartEvents, 0) == ESP_OK;
  if (ok) {
    uart_config_t cfg = {};
    cfg.baud_rate = (int)LINK_BOOT_BAUD;
    cfg.data_bits = UART_DATA_8_BITS;
    cfg.parity = UART_PARITY_DISABLE;
    cfg.stop_bits = UART_STOP_BITS_1;
    cfg.flow_ctrl = UART_HW_FLOWCTRL_DISABLE;
    cfg.source_clk = UART_SCLK_DEFAULT;
    ok = uart_param_config(LINK_UART, &cfg) == ESP_OK &&
         uart_set_pin(LINK_UART, PIN_LINK_TX, PIN_LINK_RX, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE) == ESP_OK;
    gpio_pullup_en((gpio_num_t)PIN_LINK_RX);  // U0R idles HIGH even with nothing driving it
  }
  linkUartOk = ok;
  if (ok) {
    // Plain text for anyone who opens a serial terminal on this port (the server shows it as
    // console text); everything after it is binary frames.
    static const char banner[] =
        "\r\ncable_link: binary link on this port (115200 baud at boot); use laptop/cable_server.py\r\n";
    uart_write_bytes(LINK_UART, banner, sizeof banner - 1);
    xTaskCreatePinnedToCore(rxTask, "link_rx", 4096, nullptr, 6, nullptr, 0);
  }
  for (;;) {
    if (!ok) {  // no link: keep the queue drained so producers never fill it
      size_t size = 0;
      void *item = xRingbufferReceive(txRing, &size, pdMS_TO_TICKS(1000));
      if (item) vRingbufferReturnItem(txRing, item);
      continue;
    }
    serviceBaudTx();
    for (int budget = 32; budget > 0; budget--) {
      size_t size = 0;
      uint8_t *item = static_cast<uint8_t *>(xRingbufferReceive(txRing, &size, 0));
      if (item == nullptr) break;
      handleTxItem(item, size);
      vRingbufferReturnItem(txRing, item);
    }
    if (sendQueuedFrame()) continue;
    size_t size = 0;
    uint8_t *item = static_cast<uint8_t *>(xRingbufferReceive(txRing, &size, pdMS_TO_TICKS(10)));
    if (item != nullptr) {
      handleTxItem(item, size);
      vRingbufferReturnItem(txRing, item);
    }
  }
}

// ---------------------------------------------------------------------------------------------
// Messages to the laptop built in loop().

void sendHello() {
  const esp_partition_t *running = esp_ota_get_running_partition();
  char bauds[96];
  size_t k = 0;
  for (uint32_t b : LINK_BAUDS) {
    const int n = snprintf(bauds + k, sizeof bauds - k, "%s%lu", k ? "," : "", (unsigned long)b);
    if (n <= 0 || (size_t)n >= sizeof bauds - k) break;
    k += (size_t)n;
  }
  char buf[640];
  const int n = snprintf(
      buf, sizeof buf,
      "{\"proto\":%u,\"sketch\":\"cable_link\",\"build\":\"%s %s\",\"uptime_s\":%lu,"
      "\"reset_reason\":\"%s\",\"previous_step\":\"%s\",\"brownout_streak\":%u,\"partition\":\"%s\","
      "\"baud\":%lu,\"boot_baud\":%lu,\"bauds\":[%s],\"rx_max_payload\":%lu,\"ota_host\":\"%s\","
      "\"log_seq\":%lu,\"camera_ok\":%s,\"frame_sizes\":[\"qvga\",\"cif\",\"hvga\",\"vga\"],"
      "\"max_frame_size\":\"%s\",\"jpeg_qualities\":[10,12,15,20,25],\"fps_max\":%lu}",
      (unsigned)PROTO_VERSION, __DATE__, __TIME__, (unsigned long)(millis() / 1000), resetReasonText(),
      prevStep != STEP_NONE ? stepText(prevStep) : "none", (unsigned)brownoutStreak,
      running ? running->label : "?", (unsigned long)linkBaud.load(), (unsigned long)LINK_BOOT_BAUD,
      bauds, (unsigned long)RX_MAX_PAYLOAD, OTA_HOST, (unsigned long)logSeq, jsonBool(cameraOk),
      FRAME_SIZES[camMaxSizeIndex].key, (unsigned long)VIDEO_FPS_MAX);
  if (n > 0 && (size_t)n < sizeof buf) linkQueue(T_HELLO, buf, (size_t)n);
}

void reply(long id, bool ok, const char *msg) {
  char text[200];
  jsonEscapeTo(text, sizeof text, msg);
  char buf[260];
  const int n = snprintf(buf, sizeof buf, "{\"id\":%ld,\"ok\":%s,\"msg\":\"%s\"}", id, jsonBool(ok), text);
  if (n > 0 && (size_t)n < sizeof buf) linkQueue(T_REPLY, buf, (size_t)n);
}

const char *wifiStateText() {
  return wifiState == WIFI_UP ? "up" : wifiState == WIFI_JOINING ? "joining" : "waiting";
}

String statusJson() {
  const esp_partition_t *running = esp_ota_get_running_partition();
  const WindowCounts c = windowCounts();
  float cm = 0;
  const bool fresh = freshMedian(cm);
  const uint32_t now = millis();
  const uint32_t lastRx = lastPcFrameMs.load();
  String j;
  char hex[16];
  j.reserve(2600);
  j += "{\"sketch\":\"cable_link\",\"uptime_ms\":";
  j += String(now);
  j += ",\"reset_reason\":\"";
  j += resetReasonText();
  j += "\",\"previous_step\":\"";
  j += prevStep != STEP_NONE ? stepText(prevStep) : "none";
  j += "\",\"brownout_streak\":";
  j += String((unsigned)brownoutStreak);
  j += ",\"running_partition\":\"";
  j += running ? running->label : "?";
  j += "\",\"ota_active\":";
  j += jsonBool(otaActive);
  j += ",\"heap\":{\"internal_free\":";
  j += String((unsigned long)heap_caps_get_free_size(MALLOC_CAP_INTERNAL));
  j += ",\"internal_min\":";
  j += String((unsigned long)heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL));
  j += ",\"psram_free\":";
  j += String((unsigned long)heap_caps_get_free_size(MALLOC_CAP_SPIRAM));
  j += "},\"link\":{\"uart_ok\":";
  j += jsonBool(linkUartOk);
  j += ",\"baud\":";
  j += String((unsigned long)linkBaud.load());
  j += ",\"baud_pending\":";
  j += jsonBool(baudDeadline.load() != 0);
  j += ",\"linked\":";
  j += jsonBool(pcLinked);
  j += ",\"last_rx_ms_ago\":";
  j += lastRx ? String((long)max((int32_t)(now - lastRx), (int32_t)0)) : String("null");
  j += ",\"rx_frames\":";
  j += String((unsigned long)rxFramesOk.load());
  j += ",\"rx_crc_errors\":";
  j += String((unsigned long)rxCrcErrors.load());
  j += ",\"rx_header_errors\":";
  j += String((unsigned long)rxHeaderErrors.load());
  j += ",\"rx_noise_bytes\":";
  j += String((unsigned long)rxNoiseBytes.load());
  j += ",\"rx_overflows\":";
  j += String((unsigned long)rxOverflows.load());
  j += ",\"rx_framing_errors\":";
  j += String((unsigned long)rxFrameErrors.load());
  j += ",\"cmd_dropped\":";
  j += String((unsigned long)rxCmdDropped.load());
  j += ",\"tx_frames\":";
  j += String((unsigned long)txFrames.load());
  j += ",\"tx_bytes\":";
  j += String((unsigned long)txBytes.load());
  j += ",\"tx_dropped\":";
  j += String((unsigned long)txDropped.load());
  j += ",\"tx_queue_free\":";
  j += String((unsigned long)(txRing ? xRingbufferGetCurFreeSize(txRing) : 0));
  j += ",\"link_ups\":";
  j += String((unsigned long)linkUps);
  j += ",\"baud_fallbacks\":";
  j += String((unsigned long)baudFallbacks.load());
  const bool wifiUp = wifiState == WIFI_UP;
  j += "},\"wifi\":{\"state\":\"";
  j += wifiStateText();
  j += "\",\"fail\":\"";
  j += wifiState == WIFI_WAITING ? wifiFail : "";
  j += "\",\"ip\":\"";
  j += wifiUp ? WiFi.localIP().toString() : String("");
  j += "\",\"rssi_dbm\":";
  j += wifiUp ? String((int)WiFi.RSSI()) : String("null");
  j += ",\"ota_ready\":";
  j += jsonBool(netStarted && wifiUp);
  j += ",\"ota_host\":\"";
  j += OTA_HOST;
  j += "\",\"power_save\":";
  j += String((int)WiFi.getSleep());
  j += "},\"camera\":{\"ok\":";
  j += jsonBool(cameraOk);
  snprintf(hex, sizeof hex, "\"0x%x\"", (unsigned)cameraErr);
  j += ",\"error\":";
  j += hex;
  snprintf(hex, sizeof hex, "\"0x%02x\"", (unsigned)cameraPid);
  j += ",\"sensor_pid\":";
  j += hex;
  j += ",\"psram\":";
  j += jsonBool(cameraPsram);
  j += ",\"power\":\"";
  j += camPower == CAM_ON ? "on" : "off";
  j += "\",\"video\":";
  j += jsonBool(videoOn);
  j += ",\"fps_cap\":";
  j += String((unsigned long)videoFpsCap.load());
  j += ",\"frame_size\":\"";
  j += FRAME_SIZES[camSizeIndex].key;
  j += "\",\"quality\":";
  j += String((unsigned)camQuality);
  j += ",\"width\":";
  j += String((unsigned long)camWidth.load());
  j += ",\"height\":";
  j += String((unsigned long)camHeight.load());
  j += ",\"fps_x10\":";
  j += String((unsigned long)camFpsX10.load());
  j += ",\"kbps\":";
  j += String((unsigned long)camKbps.load());
  j += ",\"last_jpeg_bytes\":";
  j += String((unsigned long)camLastBytes.load());
  j += ",\"frames_sent\":";
  j += String((unsigned long)camFramesSent.load());
  j += ",\"fb_failures\":";
  j += String((unsigned long)camFbFailures.load());
  j += ",\"driver_starts\":";
  j += String((unsigned long)camStarts);
  j += ",\"driver_up\":";
  j += jsonBool(camDriverUp);
  j += ",\"capture_ms\":";
  j += String(camCaptureUs.load() / 1000.0f, 1);
  j += ",\"send_ms\":";
  j += String(camSendUs.load() / 1000.0f, 1);
  j += ",\"xclk_mhz\":";
  j += String(CAM_XCLK_HZ / 1000000);
  j += "},\"ultrasonic\":{\"mode\":\"";
  j += usModeText();
  j += "\",\"interval_ms\":";
  j += String(US_INTERVAL_MS);
  j += ",\"cycles\":";
  j += String((unsigned long)usCycles);
  j += ",\"fresh\":";
  j += jsonBool(fresh);
  j += ",\"median_cm\":";
  j += fresh ? String(cm, 1) : String("null");
  j += ",\"last_outcome\":\"";
  j += outcomeText(lastOutcome);
  j += "\",\"last_us\":";
  j += String((unsigned long)lastEchoUs);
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
  j += "},\"lcd\":{\"addr\":";
  if (lcdAddr) {
    snprintf(hex, sizeof hex, "\"0x%02X\"", lcdAddr);
    j += hex;
  } else {
    j += "null";
  }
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
  j += String((unsigned long)i2cOk);
  j += ",\"i2c_failed\":";
  j += String((unsigned long)i2cFailed);
  j += ",\"i2c_last_error\":\"";
  j += i2cErrorText(i2cLastError);
  j += "\"},\"buzzer\":{\"state\":\"";
  j += !job.active ? "idle" : (outputOn ? "on" : "between_beeps");
  j += "\",\"pulses_left\":";
  j += String((unsigned)job.pulsesLeft);
  j += ",\"beeps_total\":";
  j += String((unsigned long)beepsTotal);
  j += ",\"off_timer_ok\":";
  j += jsonBool(offTimerOk);
  j += "}}";
  return j;
}

void queueStatus() {
  const String s = statusJson();
  linkQueue(T_STATUS, s.c_str(), s.length());
  lastStatusMs = millis();
  statusDue = false;
}

// Called from loop(): one STATUS frame per LINK_STATUS_MS while the laptop is linked.
void serviceStatus() {
  if (!pcLinked) return;
  if (statusDue || millis() - lastStatusMs >= LINK_STATUS_MS) queueStatus();
}

// Called from loop(): link up/down from the laptop's frames (it pings every second).
void watchLink() {
  const uint32_t last = lastPcFrameMs.load();  // read before millis()
  const uint32_t now = millis();
  // Signed age: the RX task stamps millis() | 1, which is 1 ms ahead half the time. An unsigned
  // now - last then wrapped to ~4e9 within that millisecond and dropped a live link (seen 2026-11-30:
  // every "no frame for 5 s" was followed by "link up" 4 ms later, at any baud rate).
  const int32_t age = (int32_t)(now - last);
  const bool heard = last != 0 && age < (int32_t)LINK_SILENT_MS;
  if (heard && !pcLinked) {
    sendHello();
    sendBacklog();
    pcLinked = true;  // after the backlog, so no line is sent twice
    linkUps++;
    statusDue = true;
    logMsg("Laptop link up at %lu baud", (unsigned long)linkBaud.load());
  } else if (!heard && pcLinked && !otaActive) {
    pcLinked = false;
    const bool hadVideo = videoOn.exchange(false);
    revertToBoot = true;
    logMsg("No frame from the laptop for %lu s: link down%s; back to %lu baud",
           (unsigned long)(LINK_SILENT_MS / 1000), hadVideo ? ", video off" : "",
           (unsigned long)LINK_BOOT_BAUD);
  }
  static bool wasStreaming = false;
  const bool streaming = videoOn && camPower == CAM_ON;
  if (streaming != wasStreaming) {
    wasStreaming = streaming;
    setBootStep(streaming ? STEP_STREAMING : STEP_RUNNING);
    if (streaming) {
      logMsg("Video started (%ux%u, q%u)", (unsigned)FRAME_SIZES[camSizeIndex].width,
             (unsigned)FRAME_SIZES[camSizeIndex].height, (unsigned)camQuality);
    } else {
      logMsg("Video stopped (%lu frames sent since boot)", (unsigned long)camFramesSent.load());
    }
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

unsigned long wifiRetryLeftS() {
  const int32_t left = (int32_t)(wifiRetryAtMs - millis());
  return left > 0 ? (unsigned long)left / 1000 : 0;
}

// Info screen: two pages that alternate every LCD_PAGE_MS. First the cable link (rate, and video or
// distance), then Wi-Fi uploads (the IP address, or what Wi-Fi is doing).
void drawInfoScreen() {
  char row1[24];
  char row2[24];
  const uint32_t now = millis();
  if ((now / LCD_PAGE_MS) % 2 == 0) {
    if (pcLinked) {
      snprintf(row1, sizeof row1, "PC link %lu", (unsigned long)linkBaud.load());  // "PC link 2000000"
    } else {
      snprintf(row1, sizeof row1, "PC: no link");
    }
    float cm = 0;
    const unsigned long fps = camFpsX10.load();
    if (videoOn && fps > 0) {
      snprintf(row2, sizeof row2, "video %lu.%lu fps", fps / 10, fps % 10);  // "video 25.0 fps"
    } else if (freshMedian(cm)) {
      snprintf(row2, sizeof row2, "dist %.1f cm", cm);  // at most "dist 400.0 cm"
    } else {
      snprintf(row2, sizeof row2, "dist: no reading");
    }
  } else if (wifiState == WIFI_UP) {
    snprintf(row1, sizeof row1, "Wi-Fi OTA ready");
    snprintf(row2, sizeof row2, "%s", WiFi.localIP().toString().c_str());
  } else if (wifiState == WIFI_JOINING) {
    snprintf(row1, sizeof row1, "Wi-Fi: joining");
    snprintf(row2, sizeof row2, "for %lu s", (unsigned long)((now - wifiSinceMs) / 1000));
  } else {
    snprintf(row1, sizeof row1, "Wi-Fi %s", wifiFail);  // at most "Wi-Fi not found"
    snprintf(row2, sizeof row2, "retry in %lu s", wifiRetryLeftS());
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
    snprintf(row1, sizeof row1, "Cam %ux%u q%u", (unsigned)FRAME_SIZES[camSizeIndex].width,
             (unsigned)FRAME_SIZES[camSizeIndex].height, (unsigned)camQuality);  // "Cam 640x480 q25"
    const unsigned long fps = camFpsX10.load();
    const unsigned long kbps = camKbps.load();
    if (!videoOn) {
      snprintf(row2, sizeof row2, "%s", camPower == CAM_ON ? "no video (on)" : "no video (off)");
    } else if (fps == 0) {
      snprintf(row2, sizeof row2, "video starting");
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
// info, distance and camera screens.
void serviceLcd() {
  const uint32_t now = millis();
  if (restorePending && (int32_t)(now - restoreAtMs) >= 0) {
    restorePending = false;
    drawShown();
  }
  if (!otaActive) {
    if (screenMode == SCREEN_DISTANCE && now - lastLcdDistMs >= LCD_DIST_MS) {
      lastLcdDistMs = now;
      drawDistanceScreen();
    } else if (screenMode == SCREEN_CAMERA && now - lastLcdCamMs >= LCD_CAM_MS) {
      lastLcdCamMs = now;
      drawCameraScreen();
    } else if (screenMode == SCREEN_INFO && now - lastLcdInfoMs >= 1000) {
      lastLcdInfoMs = now;
      drawInfoScreen();  // the pages alternate; unchanged text is not rewritten
    }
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

// Starts a beep pattern if the buzzer is free. Writes the result into msg; true if it started.
bool startBuzz(uint32_t onMs, uint8_t count, const char *label, char *msg, size_t msgLen) {
  if (!offTimerOk) {
    snprintf(msg, msgLen, "Buzzer disabled: the off-timer is not available.");
    return false;
  }
  if (otaActive) {
    snprintf(msg, msgLen, "Not now: a Wi-Fi upload is running.");
    return false;
  }
  if (job.active) {
    snprintf(msg, msgLen, "Busy: a beep pattern is still running.");
    return false;
  }
  if ((int32_t)(millis() - cooldownUntilMs) < 0) {
    snprintf(msg, msgLen, "Wait a moment between beeps.");
    return false;
  }
  job.active = true;
  job.onMs = onMs;
  job.gapMs = onMs > MIN_GAP_MS ? onMs : MIN_GAP_MS;
  job.pulsesLeft = count;
  snprintf(job.label, sizeof job.label, "%s", label);
  startPulse();
  if (!job.active) {  // startPulse() failed and stopped the buzzer
    snprintf(msg, msgLen, "Buzzer failed: the off-timer did not start.");
    return false;
  }
  snprintf(msg, msgLen, "Buzzing: %s", label);
  return true;
}

// ---------------------------------------------------------------------------------------------
// Commands from the laptop (URL-encoded, run in loop() so the LCD, buzzer and sensor stay in one
// task). Every command with an id gets one REPLY.

int hexValue(char c) {
  if (c >= '0' && c <= '9') return c - '0';
  if (c >= 'a' && c <= 'f') return c - 'a' + 10;
  if (c >= 'A' && c <= 'F') return c - 'A' + 10;
  return -1;
}

// Value of `key` in "a=1&b=x%20y", decoded into out. False if the key is missing or too long.
bool argGet(const char *q, const char *key, char *out, size_t outLen) {
  const size_t klen = strlen(key);
  const char *p = q;
  while (*p) {
    const char *amp = strchr(p, '&');
    const char *end = amp ? amp : p + strlen(p);
    if ((size_t)(end - p) > klen && strncmp(p, key, klen) == 0 && p[klen] == '=') {
      size_t j = 0;
      for (const char *v = p + klen + 1; v < end; v++) {
        char c = *v;
        if (c == '+') {
          c = ' ';
        } else if (c == '%' && end - v >= 3 && hexValue(v[1]) >= 0 && hexValue(v[2]) >= 0) {
          c = (char)(hexValue(v[1]) * 16 + hexValue(v[2]));
          v += 2;
        }
        if (j + 1 >= outLen) return false;
        out[j++] = c;
      }
      out[j] = '\0';
      return true;
    }
    if (amp == nullptr) break;
    p = amp + 1;
  }
  return false;
}

bool argIs(const char *q, const char *key, const char *value) {
  char v[24];
  return argGet(q, key, v, sizeof v) && strcmp(v, value) == 0;
}

// Keeps printable ASCII; every other character (one UTF-8 sequence) becomes a single '?'.
// Returns false if the result would be longer than 16 characters.
bool sanitizeRow(const char *in, char out[LCD_COLS + 1]) {
  size_t n = 0;
  for (; *in; in++) {
    const uint8_t c = (uint8_t)*in;
    if (c >= 0x80 && c < 0xC0) continue;  // UTF-8 continuation byte: its character is already counted
    if (n >= LCD_COLS) return false;
    out[n++] = (c >= 0x20 && c <= 0x7E) ? (char)c : '?';
  }
  out[n] = '\0';
  return true;
}

bool runLcd(const char *q, char *msg, size_t msgLen) {
  char raw[2][80];
  char rows[2][LCD_COLS + 1];
  if (!argGet(q, "l1", raw[0], sizeof raw[0])) raw[0][0] = '\0';
  if (!argGet(q, "l2", raw[1], sizeof raw[1])) raw[1][0] = '\0';
  if (!sanitizeRow(raw[0], rows[0]) || !sanitizeRow(raw[1], rows[1])) {
    snprintf(msg, msgLen, "Not shown: each line holds at most 16 characters.");
    return false;
  }
  screenMode = SCREEN_TEXT;
  setRows(rows[0], rows[1]);
  snprintf(msg, msgLen, "%s", lcdOk ? "Text shown on the LCD." : "Text stored, but the LCD is not answering.");
  if (argIs(q, "beep", "1")) {
    char buzz[80];
    if (!startBuzz(BEEP_MS, 1, "beep with new text", buzz, sizeof buzz)) {
      const size_t used = strlen(msg);
      snprintf(msg + used, msgLen - used, " No beep: %s", buzz);
    }
  }
  return true;
}

bool runScreen(const char *q, char *msg, size_t msgLen) {
  char mode[16];
  if (!argGet(q, "mode", mode, sizeof mode)) mode[0] = '\0';
  if (strcmp(mode, "clear") == 0) {
    screenMode = SCREEN_TEXT;
    SET_ROWS("", "");
    snprintf(msg, msgLen, "Screen cleared.");
  } else if (strcmp(mode, "info") == 0) {
    screenMode = SCREEN_INFO;
    drawInfoScreen();
    snprintf(msg, msgLen, "Showing the link and Wi-Fi info.");
  } else if (strcmp(mode, "distance") == 0) {
    screenMode = SCREEN_DISTANCE;
    lastLcdDistMs = millis();
    drawDistanceScreen();
    snprintf(msg, msgLen, "Showing the distance on the LCD.");
  } else if (strcmp(mode, "camera") == 0) {
    screenMode = SCREEN_CAMERA;
    lastLcdCamMs = millis();
    drawCameraScreen();
    snprintf(msg, msgLen, "Showing the camera stats on the LCD.");
  } else {
    snprintf(msg, msgLen, "Unknown screen mode.");
    return false;
  }
  return true;
}

bool runBuzz(const char *q, char *msg, size_t msgLen) {
  char pattern[16];
  if (!argGet(q, "pattern", pattern, sizeof pattern)) pattern[0] = '\0';
  if (strcmp(pattern, "stop") == 0) {
    stopBuzzer(nullptr);
    snprintf(msg, msgLen, "Buzzer stopped.");
    return true;
  }
  if (strcmp(pattern, "beep") == 0) return startBuzz(BEEP_MS, 1, "beep, 1 x 150 ms", msg, msgLen);
  if (strcmp(pattern, "double") == 0) return startBuzz(DOUBLE_MS, 2, "double beep, 2 x 100 ms", msg, msgLen);
  if (strcmp(pattern, "alert") == 0) return startBuzz(ALERT_MS, 3, "alert, 3 x 250 ms", msg, msgLen);
  if (strcmp(pattern, "custom") == 0) {
    char v[12];
    const long ms = argGet(q, "ms", v, sizeof v) ? atol(v) : 0;
    const long count = argGet(q, "count", v, sizeof v) ? atol(v) : 0;
    if (ms < (long)MIN_PULSE_MS || ms > (long)MAX_PULSE_MS) {
      snprintf(msg, msgLen, "Not buzzed: the length must be 20 to 500 ms.");
      return false;
    }
    if (count < 1 || count > MAX_COUNT) {
      snprintf(msg, msgLen, "Not buzzed: the count must be 1 to 5.");
      return false;
    }
    char label[40];
    snprintf(label, sizeof label, "custom, %ld x %ld ms", count, ms);
    return startBuzz((uint32_t)ms, (uint8_t)count, label, msg, msgLen);
  }
  snprintf(msg, msgLen, "Not buzzed: unknown pattern.");
  return false;
}

bool runUs(const char *q, char *msg, size_t msgLen) {
  char mode[16];
  if (!argGet(q, "mode", mode, sizeof mode)) mode[0] = '\0';
  if (strcmp(mode, "measure") == 0) {
    usMode = US_MEASURE;
  } else if (strcmp(mode, "trigger") == 0) {
    usMode = US_TRIGGER_ONLY;
  } else if (strcmp(mode, "off") == 0) {
    usMode = US_OFF;
  } else {
    snprintf(msg, msgLen, "Unknown ultrasonic mode.");
    return false;
  }
  digitalWrite(PIN_TRIG, LOW);
  snprintf(msg, msgLen, "Ultrasonic: %s",
           usMode == US_MEASURE        ? "measuring."
           : usMode == US_TRIGGER_ONLY ? "trigger only (the echo is not timed)."
                                       : "off (no triggers).");
  return true;
}

// Frame size or JPEG quality. With the driver running it applies to the next frame; with the camera
// off it is stored and applied at the next start (camStart()).
bool runCamera(const char *q, char *msg, size_t msgLen) {
  if (otaActive) {
    snprintf(msg, msgLen, "Not now: a Wi-Fi upload is running.");
    return false;
  }
  sensor_t *s = camDriverUp ? esp_camera_sensor_get() : nullptr;  // nullptr: camera off, just store it
  const char *when = s != nullptr ? "" : " (applies when video starts)";
  char v[12];
  if (argGet(q, "size", v, sizeof v)) {
    for (uint8_t i = 0; i <= camMaxSizeIndex; i++) {
      if (strcmp(v, FRAME_SIZES[i].key) != 0) continue;
      if (s != nullptr && s->set_framesize(s, FRAME_SIZES[i].size) != 0) {
        snprintf(msg, msgLen, "Frame size not changed: the camera driver refused it.");
        return false;
      }
      camSizeIndex = i;
      snprintf(msg, msgLen, "Frame size set to %ux%u%s.", (unsigned)FRAME_SIZES[i].width,
               (unsigned)FRAME_SIZES[i].height, when);
      return true;
    }
    snprintf(msg, msgLen, "Not changed: unknown frame size (or larger than the frame buffers allow).");
    return false;
  }
  if (argGet(q, "q", v, sizeof v)) {
    const long quality = atol(v);
    for (uint8_t allowed : JPEG_QUALITIES) {
      if (quality != allowed) continue;
      if (s != nullptr && s->set_quality(s, (int)quality) != 0) {
        snprintf(msg, msgLen, "JPEG quality not changed: the camera driver refused it.");
        return false;
      }
      camQuality = allowed;
      snprintf(msg, msgLen, "JPEG quality set to %u (a higher number gives smaller, rougher frames).",
               (unsigned)allowed);
      return true;
    }
    snprintf(msg, msgLen, "Not changed: unknown JPEG quality.");
    return false;
  }
  snprintf(msg, msgLen, "Not changed: give size or q.");
  return false;
}

bool runStream(const char *q, char *msg, size_t msgLen) {
  char v[12];
  if (argGet(q, "fps", v, sizeof v)) {
    const long fps = atol(v);
    if (fps < 0 || fps > (long)VIDEO_FPS_MAX) {
      snprintf(msg, msgLen, "Not changed: fps must be 0 to %lu.", (unsigned long)VIDEO_FPS_MAX);
      return false;
    }
    videoFpsCap = (uint32_t)fps;
  }
  if (!argGet(q, "on", v, sizeof v)) {
    snprintf(msg, msgLen, "Frame-rate cap %lu (0 = none).", (unsigned long)videoFpsCap.load());
    return true;
  }
  if (strcmp(v, "1") == 0) {
    if (otaActive) {
      snprintf(msg, msgLen, "Not now: a Wi-Fi upload is running.");
      return false;
    }
    if (!camStart()) {
      snprintf(msg, msgLen, "No video: the camera did not start (error 0x%x).", (unsigned)cameraErr);
      return false;
    }
    camIdleSinceMs = millis();
    videoOn = true;
    snprintf(msg, msgLen, "Video on (cap %lu fps, 0 = none).", (unsigned long)videoFpsCap.load());
    return true;
  }
  if (strcmp(v, "0") == 0) {
    videoOn = false;
    camIdleSinceMs = millis();
    snprintf(msg, msgLen, "Video off.");
    return true;
  }
  snprintf(msg, msgLen, "Not changed: on must be 1 or 0.");
  return false;
}

// cmd=baud: the reply goes out at the old rate, then the TX task switches (queue order).
bool runBaud(const char *q, long id, char *msg, size_t msgLen, bool &replied) {
  char v[12];
  const unsigned long rate = argGet(q, "rate", v, sizeof v) ? strtoul(v, nullptr, 10) : 0;
  bool known = false;
  for (uint32_t b : LINK_BAUDS) known = known || b == rate;
  if (!known) {
    snprintf(msg, msgLen, "Not changed: unsupported rate.");
    return false;
  }
  if (otaActive || baudDeadline.load() != 0) {
    snprintf(msg, msgLen, "Not now: a Wi-Fi upload or another rate change is running.");
    return false;
  }
  if (rate == linkBaud) {
    snprintf(msg, msgLen, "Already at %lu baud.", rate);
    return true;
  }
  snprintf(msg, msgLen, "Switching to %lu baud: confirm with cmd=baud_ok within %lu s.", rate,
           (unsigned long)(LINK_BAUD_CONFIRM_MS / 1000));
  reply(id, true, msg);
  replied = true;
  const uint32_t r = (uint32_t)rate;
  if (!linkQueue(T_SET_BAUD, &r, sizeof r)) logMsg("Rate change to %lu dropped: TX queue full", rate);
  return true;
}

bool runBaudOk(char *msg, size_t msgLen) {
  uint32_t d = baudDeadline.load();
  if (d != 0 && baudDeadline.compare_exchange_strong(d, 0)) {
    snprintf(msg, msgLen, "Keeping %lu baud.", (unsigned long)linkBaud.load());
    logMsg("Link rate %lu baud confirmed", (unsigned long)linkBaud.load());
    return true;
  }
  snprintf(msg, msgLen, "At %lu baud (nothing to confirm).", (unsigned long)linkBaud.load());
  return true;  // idempotent, so the laptop may send it more than once
}

void runCommand(const char *q) {
  char cmd[16];
  char idText[12];
  if (!argGet(q, "cmd", cmd, sizeof cmd)) cmd[0] = '\0';
  const long id = argGet(q, "id", idText, sizeof idText) ? atol(idText) : 0;
  char msg[180];
  bool ok = false;
  bool replied = false;
  if (strcmp(cmd, "hello") == 0) {
    sendHello();
    sendBacklog();
    statusDue = true;
    snprintf(msg, sizeof msg, "Hello and log sent.");
    ok = true;
  } else if (strcmp(cmd, "status") == 0) {
    statusDue = true;
    snprintf(msg, sizeof msg, "Status follows.");
    ok = true;
  } else if (strcmp(cmd, "lcd") == 0) {
    ok = runLcd(q, msg, sizeof msg);
  } else if (strcmp(cmd, "screen") == 0) {
    ok = runScreen(q, msg, sizeof msg);
  } else if (strcmp(cmd, "buzz") == 0) {
    ok = runBuzz(q, msg, sizeof msg);
  } else if (strcmp(cmd, "us") == 0) {
    ok = runUs(q, msg, sizeof msg);
  } else if (strcmp(cmd, "camera") == 0) {
    ok = runCamera(q, msg, sizeof msg);
  } else if (strcmp(cmd, "stream") == 0) {
    ok = runStream(q, msg, sizeof msg);
  } else if (strcmp(cmd, "baud") == 0) {
    ok = runBaud(q, id, msg, sizeof msg, replied);
  } else if (strcmp(cmd, "baud_ok") == 0) {
    ok = runBaudOk(msg, sizeof msg);
  } else if (strcmp(cmd, "reboot") == 0) {
    rebootAtMs = (millis() + REBOOT_DELAY_MS) | 1;
    snprintf(msg, sizeof msg, "Rebooting.");
    ok = true;
  } else {
    snprintf(msg, sizeof msg, "Unknown command.");
  }
  if (!replied) reply(id, ok, msg);
  // Logged, except the frequent or self-reporting ones (LCD text shows in every STATUS).
  const bool quiet = strcmp(cmd, "status") == 0 || strcmp(cmd, "hello") == 0 || strcmp(cmd, "baud") == 0 ||
                     strcmp(cmd, "baud_ok") == 0 || strcmp(cmd, "lcd") == 0;
  if (!quiet) logMsg("Laptop: %s -> %s", cmd[0] ? cmd : "?", msg);
  if (strcmp(cmd, "status") != 0 && strcmp(cmd, "hello") != 0) statusDue = true;  // effect seen at once
}

// Called from loop(): runs the commands the RX task queued.
void serviceCommands() {
  static CmdItem item;
  while (cmdQueue != nullptr && xQueueReceive(cmdQueue, &item, 0) == pdTRUE) {
    item.text[item.len <= RX_MAX_PAYLOAD ? item.len : RX_MAX_PAYLOAD] = '\0';
    runCommand(item.text);
  }
}

// ---------------------------------------------------------------------------------------------
// Wi-Fi: uploads (ArduinoOTA) and the read-only /status, started on the first connection.

void startNetwork() {
  ArduinoOTA.setHostname(OTA_HOST);
  ArduinoOTA.setPassword(OTA_PASS);
  ArduinoOTA.onStart([]() {
    otaActive = true;
    videoOn = false;
    stopBuzzer("Wi-Fi upload start: buzzer stopped");
    setBootStep(STEP_OTA);
    digitalWrite(PIN_TRIG, LOW);
    const bool camOff = !cameraOk || camStop(3000);  // driver off: no camera current or clock during the upload
    otaStep = -1;
    restorePending = false;
    LCD_ROW(0, "Wi-Fi upload");
    LCD_ROW(1, "keep power on");
    logMsg("Wi-Fi upload started: video, sensor and buzzer stopped%s",
           camOff ? ", camera powered down" : "; camera still on (busy)");
    if (pcLinked) queueStatus();  // the laptop shows the upload instead of a lost link
  });
  ArduinoOTA.onProgress([](unsigned int done, unsigned int total) {
    if (total == 0) return;
    const unsigned pct = (unsigned)((uint64_t)done * 100 / total);
    if ((int)(pct / 10) == otaStep) return;  // every 10 %, so the LCD does not slow the upload
    otaStep = pct / 10;
    lcdRowf(0, "Uploading %3u%%", pct);  // at most "Uploading 100%"
  });
  ArduinoOTA.onEnd([]() {
    logMsg("Wi-Fi upload done, rebooting");
    LCD_ROW(0, "Upload done");
    LCD_ROW(1, "rebooting...");
  });
  ArduinoOTA.onError([](ota_error_t err) {  // also called for a wrong password, before onStart
    logMsg("Wi-Fi upload error %u; the old firmware keeps running", (unsigned)err);
    otaActive = false;
    setBootStep(STEP_RUNNING);
    lcdRowf(0, "Upload error %u", (unsigned)err);
    LCD_ROW(1, "old fw running");
    restorePending = true;  // serviceLcd() puts the previous text back
    restoreAtMs = millis() + 4000;
    statusDue = true;
  });
  ArduinoOTA.begin();  // also answers as <OTA_HOST>.local

  server.on("/", HTTP_GET, []() {
    server.sendHeader("Cache-Control", "no-store");
    server.send(200, "text/plain; charset=utf-8",
                "cable_link: the camera, sensor, LCD and buzzer run over the serial cable "
                "(laptop/cable_server.py). Wi-Fi only takes uploads.\nRead-only: /status (JSON), /log\n");
  });
  server.on("/status", HTTP_GET, []() {
    server.sendHeader("Cache-Control", "no-store");
    server.send(200, "application/json", statusJson());
  });
  server.on("/log", HTTP_GET, []() {
    server.sendHeader("Cache-Control", "no-store");
    server.send(200, "text/plain; charset=utf-8", logText());
  });
  server.onNotFound([]() { server.send(404, "text/plain", "Try / /status /log\n"); });
  server.begin();
  netStarted = true;
  logMsg("Wi-Fi uploads ready: .\\tools\\ota-upload.ps1 cable_link; read-only http://%s.local/status",
         OTA_HOST);
}

// One router attempt, in the background; watchWifi() ends it after WIFI_TRY_MS.
void startWifiAttempt(const char *why) {
  WiFi.setAutoReconnect(true);  // the driver retries by itself until watchWifi() gives up
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  wifiState = WIFI_JOINING;
  wifiSinceMs = millis();
  logMsg("Wi-Fi: joining the router (%s), for up to %lu s", why, (unsigned long)(WIFI_TRY_MS / 1000));
}

// Stops the station's search (auto-reconnect off first, so a queued "not found" cannot restart it).
void stopWifiAttempt() {
  WiFi.setAutoReconnect(false);
  WiFi.disconnect(false, false, 1000);  // waits up to 1 s for an existing link to close
  wifiState = WIFI_WAITING;
  wifiSinceMs = millis();
  wifiRetryAtMs = wifiSinceMs + WIFI_RETRY_MS;
}

// Twice a second: the router link. Attempts are limited so a missing router does not keep the radio
// scanning; the cable link never waits for Wi-Fi.
void watchWifi() {
  static uint32_t lastMs = 0;
  const uint32_t now = millis();
  if (now - lastMs < 500 || otaActive) return;
  lastMs = now;
  const bool up = WiFi.status() == WL_CONNECTED;
  if (up && wifiState != WIFI_UP) {
    wifiState = WIFI_UP;
    wifiSinceMs = now;
    WiFi.setAutoReconnect(true);
    logMsg("Wi-Fi up: %s, %d dBm", WiFi.localIP().toString().c_str(), (int)WiFi.RSSI());
    if (!netStarted) startNetwork();
  } else if (!up && wifiState == WIFI_UP) {
    wifiState = WIFI_JOINING;  // the driver reconnects by itself; limited like any attempt
    wifiSinceMs = now;
    logMsg("Wi-Fi lost; retrying for up to %lu s", (unsigned long)(WIFI_TRY_MS / 1000));
  } else if (wifiState == WIFI_JOINING && now - wifiSinceMs >= WIFI_TRY_MS) {
    const wl_status_t st = WiFi.status();
    wifiFail = st == WL_NO_SSID_AVAIL    ? "not found"
               : st == WL_CONNECT_FAILED ? "rejected"
                                         : "no answer";
    stopWifiAttempt();
    logMsg("Wi-Fi %s: stopped trying, next try in %lu s", wifiFail, (unsigned long)(WIFI_RETRY_MS / 1000));
  } else if (wifiState == WIFI_WAITING && (int32_t)(now - wifiRetryAtMs) >= 0) {
    startWifiAttempt("retry");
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

  // UART0 is the cable link: nothing else may print into it. The core's and ROM's printf go nowhere,
  // and ESP-IDF log lines go to the link's log instead of raw text.
  uartSetDebug(nullptr);
  crcInit();
  logMutex = xSemaphoreCreateMutex();
  txRing = xRingbufferCreate(TX_RING_BYTES, RINGBUF_TYPE_NOSPLIT);
  cmdQueue = xQueueCreate(CMD_QUEUE_LEN, sizeof(CmdItem));
  fbQueue = xQueueCreate(1, sizeof(camera_fb_t *));
  esp_log_set_vprintf(logVprintf);
  readBootTrace();
  logMsg("cable_link start, reset reason %s, previous boot ended in: %s", resetReasonText(),
         prevStep != STEP_NONE ? stepText(prevStep) : "-");
  // The TX task installs the UART driver on core 0, so the UART interrupt stays off core 1.
  if (txRing == nullptr || cmdQueue == nullptr || logMutex == nullptr ||
      xTaskCreatePinnedToCore(txTask, "link_tx", 6144, nullptr, 5, nullptr, 0) != pdPASS) {
    logMsg("Cable link not started: out of memory");
  }
  // Frames are taken in their own task, so a slow or silent camera never holds up the link.
  if (fbQueue == nullptr || xTaskCreatePinnedToCore(camTask, "cam_grab", 4096, nullptr, 4, nullptr, 0) != pdPASS) {
    logMsg("Camera task not started: out of memory (no video)");
  }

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
    logMsg("Camera ready: sensor PID 0x%02x, %ux%u JPEG q%d, frame buffers in %s; frames go out only "
           "while the laptop wants video",
           (unsigned)cameraPid, (unsigned)FRAME_SIZES[camSizeIndex].width,
           (unsigned)FRAME_SIZES[camSizeIndex].height, CAM_JPEG_QUALITY, cameraPsram ? "PSRAM" : "DRAM");
    camIdleSinceMs = millis();  // the driver keeps running (CAM_IDLE_OFF_MS = 0: no idle stop)
  } else {
    camPower = CAM_OFF;
    logMsg("Camera init failed: error 0x%x", (unsigned)cameraErr);
    LCD_ROW(0, "Camera FAILED");
    lcdRowf(1, "error 0x%x", (unsigned)cameraErr);
    delay(BOOT_MSG_MS);
  }

  setBootStep(STEP_WIFI_START);
  LCD_ROW(1, "> Wi-Fi start");
  WiFi.mode(WIFI_STA);          // router only, for uploads and /status
  startWifiAttempt("boot");     // in the background, for at most WIFI_TRY_MS
  screenMode = SCREEN_INFO;
  drawInfoScreen();
  setBootStep(STEP_RUNNING);
  logMsg("HC-SR04: trigger GPIO2 every %lu ms, echo GPIO15 (idle %s)", (unsigned long)US_INTERVAL_MS,
         digitalRead(PIN_ECHO) == HIGH ? "HIGH" : "LOW");
}

void loop() {
  watchWifi();
  if (netStarted) {
    ArduinoOTA.handle();  // must keep running in every future sketch
    server.handleClient();
  }
  watchLink();
  serviceCommands();
  serviceBuzzer();
  serviceUltrasonic();
  serviceCamera();
  serviceLcd();
  serviceStatus();
  if (rebootAtMs != 0 && (int32_t)(millis() - rebootAtMs) >= 0) {
    stopBuzzer(nullptr);
    LCD_ROW(0, "Rebooting...");
    LCD_ROW(1, "");
    uart_wait_tx_done(LINK_UART, pdMS_TO_TICKS(500));
    ESP.restart();
  }
  delay(1);
}
