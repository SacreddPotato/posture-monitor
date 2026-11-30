// OTA baseline for the AI-Thinker ESP32-CAM (posture monitor)
// PlatformIO environments: ota_baseline_usb (first upload, CAM stacked on the MB adapter)
//                          ota_baseline_ota (later uploads over Wi-Fi)
// Every later firmware must keep the ArduinoOTA code, or the next upload has to go back over USB.

#include <Arduino.h>
#include <WiFi.h>
#include <ArduinoOTA.h>

// WIFI_SSID, WIFI_PASS, OTA_HOST, OTA_PASS come from secrets.ini via build_flags in platformio.ini.
#if !defined(WIFI_SSID) || !defined(WIFI_PASS) || !defined(OTA_HOST) || !defined(OTA_PASS)
#error "Wi-Fi/OTA settings missing: copy secrets.example.ini to secrets.ini in the project root and fill it in."
#endif

constexpr int PIN_BUZZER = 12;  // project rule: LOW from boot
constexpr int PIN_FLASH  = 4;   // onboard flash LED: keep LOW

void setup() {
  pinMode(PIN_BUZZER, OUTPUT);
  digitalWrite(PIN_BUZZER, LOW);
  pinMode(PIN_FLASH, OUTPUT);
  digitalWrite(PIN_FLASH, LOW);

  Serial.begin(115200);  // only readable when stacked on the adapter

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
}

void loop() {
  ArduinoOTA.handle();  // must keep running in every future sketch
  delay(1);
}
