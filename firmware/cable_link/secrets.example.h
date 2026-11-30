// Template for secrets.h. Copy this file to secrets.h in the same sketch folder and fill it in, or
// copy firmware/ota_baseline/secrets.h (same four settings). secrets.h is git-ignored: never put real
// passwords in this template or in the .ino.
// cable_link uses Wi-Fi only for uploads (ArduinoOTA) and a read-only /status page; the camera,
// sensor, LCD and buzzer data go over the serial cable.
#pragma once

// Network the ESP32-CAM joins: 2.4 GHz with a normal password (router, phone or laptop hotspot).
// The ESP32 has no 5 GHz radio. Login-page (captive portal) and eduroam-style networks will not work.
#define WIFI_SSID "YOUR_SSID"
#define WIFI_PASS "YOUR_PASSWORD"

// Board name on the network, reachable as <OTA_HOST>.local where mDNS works.
#define OTA_HOST "posture-cam"

// Made-up password for Wi-Fi uploads (letters and digits). Never reuse a real account password.
// After changing it, do one USB upload: the running firmware still expects the old one.
#define OTA_PASS "change-me"
