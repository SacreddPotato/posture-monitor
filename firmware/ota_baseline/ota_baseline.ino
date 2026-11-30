// OTA baseline for the AI-Thinker ESP32-CAM (posture monitor): Wi-Fi + ArduinoOTA only.
//
// Arduino IDE 2: board "AI Thinker ESP32-CAM",
//   Tools > Partition Scheme > "Minimal SPIFFS (1.9MB APP with OTA/128KB SPIFFS)".
//   partitions.csv in this folder forces that layout even if the menu is left on "Huge APP" (no OTA).
// First upload: USB, CAM stacked on the MB adapter (programming cycle).
// Later uploads: Wi-Fi, Tools > Port > Network ports > "<OTA_HOST> at <IP>"; the IDE asks for OTA_PASS.
// Every later firmware must keep the ArduinoOTA code, or the next upload has to go back over USB.
// Setup and troubleshooting: ARDUINO-IDE-SETUP.md in the project root.

#include <Arduino.h>
#include <WiFi.h>
#include <ArduinoOTA.h>
#include <esp_ota_ops.h>
#include <string_view>

// Wi-Fi/OTA settings: secrets.h next to this file (git-ignored), made from secrets.example.h.
#if __has_include("secrets.h")
#include "secrets.h"
#else
#error "secrets.h missing: copy secrets.example.h to secrets.h in this sketch folder and fill it in."
#endif

#if !defined(WIFI_SSID) || !defined(WIFI_PASS) || !defined(OTA_HOST) || !defined(OTA_PASS)
#error "secrets.h must define WIFI_SSID, WIFI_PASS, OTA_HOST and OTA_PASS (see secrets.example.h)."
#endif
static_assert(!std::string_view(WIFI_SSID).empty() && std::string_view(WIFI_SSID) != "YOUR_SSID",
              "Fill in WIFI_SSID in secrets.h");
static_assert(!std::string_view(OTA_PASS).empty() && std::string_view(OTA_PASS) != "change-me",
              "Choose your own OTA_PASS in secrets.h");

constexpr int PIN_BUZZER = 12;  // flash-voltage strap: LOW from boot, never pulled up
constexpr int PIN_FLASH  = 4;   // onboard flash LED: keep LOW

void setup() {
  pinMode(PIN_BUZZER, OUTPUT);
  digitalWrite(PIN_BUZZER, LOW);
  pinMode(PIN_FLASH, OUTPUT);
  digitalWrite(PIN_FLASH, LOW);

  Serial.begin(115200);  // only readable when stacked on the adapter

  // Wi-Fi uploads need a second app slot; after each Wi-Fi upload the running slot alternates app0/app1.
  const esp_partition_t *running = esp_ota_get_running_partition();
  const esp_partition_t *next = esp_ota_get_next_update_partition(nullptr);
  Serial.printf("\nRunning from partition %s\n", running ? running->label : "?");
  if (next) {
    Serial.printf("OTA slot %s ready (%lu bytes)\n", next->label, (unsigned long)next->size);
  } else {
    Serial.println("NO OTA SLOT: Wi-Fi uploads will fail. Re-upload over USB with Minimal SPIFFS.");
  }

  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  unsigned long t0 = millis();
  while (WiFi.status() != WL_CONNECTED) {
    if (millis() - t0 > 20000) {  // no Wi-Fi after 20 s: reboot and retry
      Serial.println("\nWi-Fi timeout, restarting");
      ESP.restart();
    }
    delay(250);
    Serial.print('.');
  }
  Serial.printf("\nConnected, IP: %s\n", WiFi.localIP().toString().c_str());

  ArduinoOTA.setHostname(OTA_HOST);
  ArduinoOTA.setPassword(OTA_PASS);
  ArduinoOTA.onStart([]() {
    digitalWrite(PIN_BUZZER, LOW);  // keep outputs quiet during the update
    Serial.println("OTA start");
  });
  ArduinoOTA.onProgress([](unsigned int done, unsigned int total) {
    Serial.printf("OTA %u%%\r", done * 100 / total);
  });
  ArduinoOTA.onEnd([]() { Serial.println("\nOTA done, rebooting"); });
  ArduinoOTA.onError([](ota_error_t err) { Serial.printf("OTA error %u\n", err); });
  ArduinoOTA.begin();
  Serial.printf("Wi-Fi uploads ready: Tools > Port > %s at %s\n", OTA_HOST,
                WiFi.localIP().toString().c_str());
}

void loop() {
  ArduinoOTA.handle();  // must keep running in every future sketch
  delay(1);
}
