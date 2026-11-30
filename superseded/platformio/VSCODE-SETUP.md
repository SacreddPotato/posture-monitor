# VS Code + PlatformIO - posture monitor firmware

Open this folder in the VS Code profile **IoT Project** with the **PlatformIO IDE** extension.
PlatformIO reads `platformio.ini` in this folder: board, partition table, upload method and serial settings are all there.

## First time

1. Copy `secrets.example.ini` to `secrets.ini` (if it isn't there yet) and fill in Wi-Fi name/password and an OTA password (made up, not a real account password). `secrets.ini` is git-ignored.
2. The first build downloads the pinned pioarduino ESP32 platform and toolchain (large, one time).

## Environments (status-bar picker, or PlatformIO sidebar > Project Tasks)

| Environment | Use |
|---|---|
| `ota_baseline_usb` | First upload and recovery. CAM stacked on the MB adapter, USB plugged in |
| `ota_baseline_ota` | Later uploads over Wi-Fi to `ota_upload_addr` (default `posture-cam.local`) |
| `board_check` | Board-alone test, USB only. Has no OTA: Wi-Fi uploads stop until `ota_baseline_usb` is uploaded again |

Build = check mark, Upload = arrow, Serial Monitor = plug icon (115200, DTR/RTS released; stacked on the adapter only).
A correct build shows the app partition as 1,966,080 bytes (Minimal SPIFFS with OTA).

## Rules

- Each firmware lives in `firmware/<name>/` and gets its own `[env:...]` with `build_src_filter = +<name/>`.
- Every firmware meant for Wi-Fi uploads keeps `ArduinoOTA.begin()` in `setup()` and `ArduinoOTA.handle()` in `loop()`.
- After changing `ota_pass`, do one upload with `ota_baseline_usb`; the running firmware still expects the old password.
- Wi-Fi uploads: laptop and board on the same network; allow espota/Python through Windows Firewall the first time; if `.local` does not resolve, set `ota_upload_addr` to the board's IP.
- `.pio/` (build output), `secrets.ini` and PlatformIO's generated `.vscode/c_cpp_properties.json` / `launch.json` are git-ignored.
