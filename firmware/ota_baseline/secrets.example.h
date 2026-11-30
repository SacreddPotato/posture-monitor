// Template for secrets.h. Copy this file to secrets.h in the same sketch folder and fill it in.
// secrets.h is git-ignored: never put real passwords in this template or in the .ino.
#pragma once

// Network the ESP32-CAM joins: 2.4 GHz with a normal password (router, phone or laptop hotspot).
// The ESP32 has no 5 GHz radio. Login-page (captive portal) and eduroam-style networks will not work.
#define WIFI_SSID "YOUR_SSID"
#define WIFI_PASS "YOUR_PASSWORD"

// Board name on the network: listed as "<OTA_HOST> at <IP>" under Tools > Port > Network ports,
// and reachable as <OTA_HOST>.local where mDNS works.
#define OTA_HOST "posture-cam"

// Made-up password for Wi-Fi uploads (letters and digits). Arduino IDE asks for it on each network upload.
// Never reuse a real account password. After changing it, do one USB upload: the running firmware
// still expects the old one.
#define OTA_PASS "change-me"
