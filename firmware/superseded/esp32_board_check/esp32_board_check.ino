// /*
//   ESP32-WROVER-E + OV2640 — board-alone functional check
//   Posture Monitor project: board/camera test BEFORE any peripherals (precedes 7.9 integration).

//   Conditions for this test:
//     - Nothing connected to the header pins (no LCD, HC-SR04, buzzer, jumpers).
//     - Powered from the laptop USB only, through the Micro-USB DATA cable.
//     - OV2640 ribbon fully seated in the board's camera connector, latch closed.

//   Serial Monitor: 115200 baud. Type 'c' + Enter to grab another camera frame.

//   The camera pin map below is the Freenove WROVER reference (same as
//   CAMERA_MODEL_WROVER_KIT in Espressif's examples). It still has to be
//   confirmed against the delivered board — a camera init failure may mean
//   the map differs.
// */

// #include <WiFi.h>
// #include "esp_camera.h"

// // ---- Camera pins (reference mapping — verify) ----
// #define PWDN_GPIO_NUM   -1
// #define RESET_GPIO_NUM  -1
// #define XCLK_GPIO_NUM   21
// #define SIOD_GPIO_NUM   26   // SCCB data
// #define SIOC_GPIO_NUM   27   // SCCB clock
// #define Y9_GPIO_NUM     35
// #define Y8_GPIO_NUM     34
// #define Y7_GPIO_NUM     39
// #define Y6_GPIO_NUM     36
// #define Y5_GPIO_NUM     19
// #define Y4_GPIO_NUM     18
// #define Y3_GPIO_NUM      5
// #define Y2_GPIO_NUM      4
// #define VSYNC_GPIO_NUM  25
// #define HREF_GPIO_NUM   23
// #define PCLK_GPIO_NUM   22

// // Onboard LED on Freenove-style boards. GPIO2 is a boot-strapping pin and is
// // the future buzzer-driver pin — fine to blink here only because nothing is
// // connected yet.
// #define LED_PIN 2

// bool okPsram = false;
// int  wifiResult = -1;   // -1 fail, 0 radio ok but nothing seen, 1 pass
// bool okCamInit = false;
// bool okFrames  = false;

// // ------------------------------------------------------------
// void printChipInfo() {
//   Serial.println(F("\n=== 1. Chip / memory ==="));
//   Serial.printf("Chip model     : %s (rev %d)\n", ESP.getChipModel(), ESP.getChipRevision());
//   Serial.printf("CPU cores/freq : %d cores @ %lu MHz\n", ESP.getChipCores(), (unsigned long)ESP.getCpuFreqMHz());
//   Serial.printf("Flash size     : %lu bytes\n", (unsigned long)ESP.getFlashChipSize());
//   Serial.printf("Free heap      : %lu bytes\n", (unsigned long)ESP.getFreeHeap());

//   okPsram = psramFound();
//   if (okPsram) {
//     Serial.printf("PSRAM          : FOUND, %lu bytes total, %lu free\n",
//                   (unsigned long)ESP.getPsramSize(), (unsigned long)ESP.getFreePsram());
//   } else {
//     Serial.println(F("PSRAM          : NOT FOUND  (check Tools > PSRAM = Enabled / board = ESP32 Wrover Module)"));
//   }
// }

// // ------------------------------------------------------------
// void testWifi() {
//   Serial.println(F("\n=== 2. Wi-Fi radio (scan only, no connection) ==="));
//   WiFi.mode(WIFI_STA);
//   WiFi.disconnect();
//   delay(100);
//   Serial.printf("MAC address    : %s\n", WiFi.macAddress().c_str());
//   Serial.println(F("Scanning..."));

//   int n = WiFi.scanNetworks();
//   if (n < 0) {
//     Serial.println(F("Scan FAILED"));
//     wifiResult = -1;
//   } else if (n == 0) {
//     Serial.println(F("Scan ran but saw 0 networks (turn on a phone hotspot nearby and reset to retry)"));
//     wifiResult = 0;
//   } else {
//     Serial.printf("Networks seen  : %d\n", n);
//     for (int i = 0; i < n && i < 10; i++) {
//       Serial.printf("  %2d  %-32s  %4d dBm  ch%d\n",
//                     i + 1, WiFi.SSID(i).c_str(), WiFi.RSSI(i), WiFi.channel(i));
//     }
//     wifiResult = 1;
//   }
//   WiFi.scanDelete();
//   WiFi.mode(WIFI_OFF);
// }

// // ------------------------------------------------------------
// bool grabFrame(bool verbose) {
//   uint32_t t0 = millis();
//   camera_fb_t *fb = esp_camera_fb_get();
//   uint32_t dt = millis() - t0;
//   if (!fb) {
//     Serial.println(F("  Frame grab FAILED (null buffer)"));
//     return false;
//   }
//   bool jpegOk = (fb->len > 2 && fb->buf[0] == 0xFF && fb->buf[1] == 0xD8);
//   if (verbose) {
//     Serial.printf("  Frame %ux%u, %u bytes, JPEG header %s, grab %lu ms\n",
//                   fb->width, fb->height, (unsigned)fb->len,
//                   jpegOk ? "OK" : "BAD", (unsigned long)dt);
//   }
//   esp_camera_fb_return(fb);
//   return jpegOk;
// }

// void testCamera() {
//   Serial.println(F("\n=== 3. Camera (OV2640) ==="));

//   camera_config_t config = {};
//   config.ledc_channel = LEDC_CHANNEL_0;
//   config.ledc_timer   = LEDC_TIMER_0;
//   config.pin_d0 = Y2_GPIO_NUM;
//   config.pin_d1 = Y3_GPIO_NUM;
//   config.pin_d2 = Y4_GPIO_NUM;
//   config.pin_d3 = Y5_GPIO_NUM;
//   config.pin_d4 = Y6_GPIO_NUM;
//   config.pin_d5 = Y7_GPIO_NUM;
//   config.pin_d6 = Y8_GPIO_NUM;
//   config.pin_d7 = Y9_GPIO_NUM;
//   config.pin_xclk  = XCLK_GPIO_NUM;
//   config.pin_pclk  = PCLK_GPIO_NUM;
//   config.pin_vsync = VSYNC_GPIO_NUM;
//   config.pin_href  = HREF_GPIO_NUM;
//   config.pin_sccb_sda = SIOD_GPIO_NUM;
//   config.pin_sccb_scl = SIOC_GPIO_NUM;
//   config.pin_pwdn  = PWDN_GPIO_NUM;
//   config.pin_reset = RESET_GPIO_NUM;
//   config.xclk_freq_hz = 20000000;
//   config.pixel_format = PIXFORMAT_JPEG;
//   config.frame_size   = FRAMESIZE_VGA;      // 640x480 project starting point
//   config.jpeg_quality = 12;                 // proposed starting value (lower = better quality, bigger)
//   config.fb_count     = 2;
//   config.fb_location  = CAMERA_FB_IN_PSRAM;
//   config.grab_mode    = CAMERA_GRAB_LATEST;

//   if (!okPsram) {
//     Serial.println(F("No PSRAM: falling back to QVGA, 1 buffer in DRAM"));
//     config.frame_size  = FRAMESIZE_QVGA;
//     config.fb_count    = 1;
//     config.fb_location = CAMERA_FB_IN_DRAM;
//   }

//   esp_err_t err = esp_camera_init(&config);
//   if (err != ESP_OK) {
//     Serial.printf("Camera init FAILED, error 0x%x\n", err);
//     Serial.println(F("  -> unplug USB, reseat the camera ribbon (contacts orientation, latch), retry."));
//     Serial.println(F("  -> if it persists, the delivered board's camera pin map may differ."));
//     okCamInit = false;
//     return;
//   }
//   okCamInit = true;

//   sensor_t *s = esp_camera_sensor_get();
//   if (s) {
//     Serial.printf("Sensor PID     : 0x%02X %s\n", s->id.PID,
//                   s->id.PID == 0x26 ? "(OV2640)" : "(not OV2640 — check part)");
//   }

//   grabFrame(false);   // discard first frame (auto-exposure settling)

//   int good = 0;
//   for (int i = 0; i < 5; i++) {
//     if (grabFrame(true)) good++;
//     delay(100);
//   }
//   okFrames = (good == 5);
//   Serial.printf("Good frames    : %d / 5\n", good);
// }

// // ------------------------------------------------------------
// void printSummary() {
//   Serial.println(F("\n=== SUMMARY ==="));
//   Serial.println(F("Chip responds   : PASS (you are reading this)"));
//   Serial.printf ("PSRAM           : %s\n", okPsram ? "PASS" : "FAIL");
//   Serial.printf ("Wi-Fi radio     : %s\n", wifiResult == 1 ? "PASS" : (wifiResult == 0 ? "UNSURE (0 networks)" : "FAIL"));
//   Serial.printf ("Camera init     : %s\n", okCamInit ? "PASS" : "FAIL");
//   Serial.printf ("Camera frames   : %s\n", okFrames ? "PASS" : "FAIL");
//   Serial.println(F("\nOnboard LED (GPIO2) should now blink once per second."));
//   Serial.println(F("Type 'c' + Enter to grab another frame. Unplug USB if anything gets hot."));
// }

// // ------------------------------------------------------------
// void setup() {
//   pinMode(LED_PIN, OUTPUT);
//   digitalWrite(LED_PIN, LOW);

//   Serial.begin(115200);
//   delay(1500);   // time to open the Serial Monitor
//   Serial.println(F("\n\nESP32-WROVER-E board-alone check — Posture Monitor"));

//   printChipInfo();
//   testWifi();
//   testCamera();
//   printSummary();
// }

// void loop() {
//   static uint32_t lastBlink = 0, lastBeat = 0;
//   static bool led = false;

//   if (millis() - lastBlink >= 500) {
//     lastBlink = millis();
//     led = !led;
//     digitalWrite(LED_PIN, led);
//   }

//   if (millis() - lastBeat >= 10000) {
//     lastBeat = millis();
//     Serial.printf("[alive] uptime %lu s, free heap %lu B\n",
//                   (unsigned long)(millis() / 1000), (unsigned long)ESP.getFreeHeap());
//   }

//   if (Serial.available()) {
//     char c = Serial.read();
//     if ((c == 'c' || c == 'C') && okCamInit) {
//       grabFrame(true);
//     }
//   }
// }

// Minimal ESP32-WROVER-E check: chip, PSRAM, LED. Board alone, nothing on the header pins.
#define LED_PIN 2   // onboard LED (also the future buzzer pin, fine while nothing is connected)

void setup() {
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, LOW);
  Serial.begin(115200);
  delay(1500);

  Serial.println("\n--- ESP32 quick check ---");
  Serial.printf("Chip   : %s rev %d, %d cores @ %lu MHz\n",
                ESP.getChipModel(), ESP.getChipRevision(),
                ESP.getChipCores(), (unsigned long)ESP.getCpuFreqMHz());
  Serial.printf("Flash  : %lu bytes\n", (unsigned long)ESP.getFlashChipSize());
  if (psramFound())
    Serial.printf("PSRAM  : FOUND, %lu bytes\n", (unsigned long)ESP.getPsramSize());
  else
    Serial.println("PSRAM  : NOT FOUND");
}

void loop() {
  digitalWrite(LED_PIN, HIGH); delay(500);
  digitalWrite(LED_PIN, LOW);  delay(500);
  Serial.printf("alive, uptime %lu s\n", millis() / 1000);
}
