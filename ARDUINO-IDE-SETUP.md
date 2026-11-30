# Arduino IDE 2: posture monitor firmware (ESP32-CAM)

This replaces the VS Code + PlatformIO workflow, which was retired on 2026-11-29. A snapshot of it is in `superseded/platformio/`.

**Status (2026-11-29):** `ota_baseline` compiles on this PC with the IDE's own arduino-cli and esp32 core 4.0.0 (1,037,596 bytes of the 1,966,080-byte app slot). `esp32cam_board_check` was converted but not compiled. The USB upload of `ota_baseline` works: the board joins Wi-Fi and starts ArduinoOTA. Wi-Fi uploads with `tools/ota-upload.ps1` have completed with the CAM stacked on the adapter and, for `buzzer_check` (1,085,536 bytes), with the CAM in the breadboard.

## 1. IDE settings (once)

Use Arduino IDE 2.3.x with **esp32 by Espressif Systems 4.0.0** (already installed: Tools > Board > Boards Manager). Keep that version for the project. After any core update, recompile and retest before relying on it. No extra libraries are needed: Wi-Fi, ArduinoOTA, mDNS and the camera driver ship with the core.

| Tools menu | Setting |
|---|---|
| Board | esp32 > **AI Thinker ESP32-CAM** |
| Partition Scheme | **Minimal SPIFFS (1.9MB APP with OTA/128KB SPIFFS)**. The board's default, Huge APP, has no OTA slot |
| Upload Speed | 115200 (default). 512000 or 921600 are quicker if they upload reliably through the MB adapter |
| CPU Frequency, Flash Frequency, Flash Mode, Core Debug Level | Defaults: 240 MHz, 80 MHz, QIO, None |
| Erase All Flash Before Sketch Upload | Disabled |
| Port | USB: the adapter's COM port, **COM6** on this PC: "USB Serial Port (COM6)" in Device Manager > Ports. The adapter's USB-serial chip is FTDI-type (USB VID 0403, PID 6001), not the CH340 the store listing named. The CH340 entries COM3–COM5 in Device Manager's history are other devices. Wi-Fi: on this PC the *Network ports* entry never appears, so use `tools/ota-upload.ps1` (section 7) |

This board entry turns on PSRAM itself. A correct build ends with `Maximum is 1966080 bytes`. The first build of a sketch recompiles the whole ESP32 core, and so does the first build after any settings change. That takes about 5 minutes on this PC.

**Settings are saved per sketch.** Arduino IDE 2 stores the board, the port and every Tools option separately for each sketch folder, keyed by the folder's path. Switching sketches restores that sketch's own settings, so nothing is lost. But a sketch opened for the first time, or after its folder was moved or renamed, starts with defaults: no board selected and Partition Scheme "Huge APP". Choose Board and Port once in each sketch. The Partition Scheme cannot go wrong, because every project sketch carries `partitions.csv`, which overrides the menu. There is no IDE option to share settings between sketches, and IDE 2.3 ignores `sketch.yaml`. To flip between sketches quickly, keep each one open in its own window.

## 2. Sketches and secrets

| Open in the IDE | Purpose | Uploads |
|---|---|---|
| `firmware/ota_baseline/ota_baseline.ino` | Wi-Fi + ArduinoOTA only: the base that every later firmware keeps | USB first, then Wi-Fi |
| `firmware/esp32cam_board_check/esp32cam_board_check.ino` | Board-alone test: chip, PSRAM, Wi-Fi scan, camera | USB only (no OTA) |
| `firmware/cable_link/cable_link.ino` | Camera, HC-SR04, LCD and buzzer over the USB cable to `laptop/cable_server.py` (section 9). Wi-Fi only for uploads and a read-only `/status` | USB, or Wi-Fi from any running OTA sketch; then Wi-Fi |

- Arduino requires the folder name to match the `.ino` name. New firmware goes in `firmware/<name>/<name>.ino`: copy an existing sketch folder, rename the folder and its `.ino` to match, then open it and choose Board and Port once.
- Every project sketch carries `partitions.csv`, which forces the two-slot OTA layout whatever the menu says.
- A sketch meant for Wi-Fi uploads also needs, copied from `ota_baseline`:
  - `secrets.h`;
  - the ArduinoOTA code: `ArduinoOTA.begin()` in `setup()` and `ArduinoOTA.handle()` in `loop()`.
- `firmware/ota_baseline/secrets.h` is git-ignored. It already holds your Wi-Fi name and password, `OTA_HOST` (`posture-cam`) and `OTA_PASS`, moved from the old `secrets.ini`. The template is `secrets.example.h`. The build stops with an error if `secrets.h` is missing or still holds template values.
- `camera_check` also runs the board's own Wi-Fi network: phones (or any Wi-Fi device) join it and open `http://192.168.4.1/`, with no router. Its `secrets.h` therefore also needs `#define AP_PASS "..."`: 8 to 63 characters, made up, not your router's password and not `OTA_PASS` (see its `secrets.example.h`). The network name is `OTA_HOST` unless you add `#define AP_SSID "..."`. This laptop has no Wi-Fi adapter, so it keeps reaching the board through the router.
- The ESP32 joins only **2.4 GHz** networks with a normal password (router, phone or laptop hotspot). Campus networks that need a login page, or eduroam-style logins, will not work. The laptop must be on the same network.

## 3. First upload over USB (CAM stacked on the adapter)

**Safety:**
- Disconnect power before any wiring change, cable reconnection or programming cycle.
- Never stack the CAM while CW04/CW05 occupy the adapter's sockets.
- Pins go in and out straight, both ends evenly.
- One 5 V source only, through the adapter's Micro-USB.
- Stop and diagnose on heat, repeated resets, brownouts or USB protection trips.

Test order: if `esp32cam_board_check` has not passed yet, upload it first with the same steps and read its summary. Then continue with `ota_baseline`.

1. If the CAM is in the breadboard: unplug USB, pull CW04/CW05 out of the adapter, lift the CAM straight out and stack it on the adapter.
2. Plug in USB (data cable). File > Open > `firmware/ota_baseline/ota_baseline.ino`. Check the section 1 settings. Port = the COM port.
3. Click Upload. If it stays on `Connecting...`, hold the adapter's IO0 button, tap RST, and release IO0 when writing starts. Tap RST once the upload ends.
4. Open Tools > Serial Monitor at 115200 baud, then tap RST to see the boot. Expected:

   ```
   Running from partition app0
   OTA slot app1 ready (1966080 bytes)
   ....
   Connected, IP: 192.168.x.y
   Wi-Fi uploads ready: Tools > Port > posture-cam at 192.168.x.y
   ```

   Write the IP down. If `Wi-Fi timeout, restarting` repeats every 20 s, the network name or password is wrong, the network is 5 GHz-only, or there is no signal. Fix `secrets.h` and upload over USB again.

## 4. First Wi-Fi upload (still stacked)

Do the first Wi-Fi upload with the CAM still on the adapter. USB stays at hand for recovery and for the check in step 5.

1. In Windows, set the network the laptop uses to **Private**: Settings > Network & internet > Ethernet (or Wi-Fi) > that network > Network profile type. (Done on this PC: Ethernet is now Private.)
2. Open Tools > Port > *Network ports* and pick **posture-cam at 192.168.x.y**. It may take a few seconds to appear after the board connects. **On this PC the entry has not appeared** (tested 2026-11-29, see the first *Network ports* row in section 8). Use section 7 for steps 2–3 instead.
3. Click Upload. When the IDE asks for the board's password, enter `OTA_PASS` from `secrets.h`.
4. The first time, Windows Firewall asks about **espota.exe**. Allow it on Private networks (this needs admin rights). During the upload the board connects back to the laptop, so a blocked espota.exe makes the upload fail. The question pops up mid-upload, so that first run fails even if you click Allow (`No response from device`): run the upload again.
5. After 100 %, the board reboots into the new firmware. To confirm, set Port back to the COM port, open the Serial Monitor and tap RST. It should now show `Running from partition app1`. Each Wi-Fi upload alternates between app0 and app1. A USB upload returns to app0.

## 5. Wi-Fi uploads with the CAM in the breadboard

Move the CAM back into the breadboard only when the wiring guide's staged first-power checks (7.9, gates 1–8) allow it. Unplug USB, put the CAM back in the same holes, reinsert CW04/CW05, then power up through the adapter's Micro-USB. Uploads then work like section 4, steps 2–3. There is no Serial Monitor in this state.

Wi-Fi current peaks during an upload can brown out the board through the adapter and jumpers. A failed upload leaves the previous firmware running: retry, or use the USB programming cycle. Stop and diagnose repeated resets. Never raise the voltage or bypass protection.

## 6. When USB is still needed

- The first upload of any firmware with OTA.
- Recovery from a firmware that lacks ArduinoOTA or crashes before `ArduinoOTA.begin()`.
- `esp32cam_board_check`, which has no OTA. Wi-Fi uploads then stop until `ota_baseline` goes back over USB.
- Any partition layout change: Wi-Fi uploads cannot rewrite the partition table.
- Anything that needs the Serial Monitor.
- Changing `OTA_PASS`. The running board still checks the old password, so do that one upload over USB, or type the old password for that one Wi-Fi upload.

## 7. Upload by name or IP address (no IDE network port needed)

Use this when the Serial Monitor shows the board connected but no network port appears in the IDE. It talks to the board directly, so it does not depend on the IDE finding the board.

1. Click Sketch > Export Compiled Binary. This writes a `build/` folder inside the sketch folder (git-ignored).
2. In PowerShell, in the project folder, run the script with the name of the sketch you just exported (its folder under `firmware\`), for example:

   ```powershell
   .\tools\ota-upload.ps1 buzzer_check
   ```

   The name is required. Without it the script sends nothing and lists the sketches that have an exported binary. Check that the first output line (`Image : ...`) names the sketch you meant.

   Without `-Address` the script uses `posture-cam.local`, which Windows resolves on this PC. If the name stops resolving, give the IP from the Serial Monitor: `.\tools\ota-upload.ps1 buzzer_check -Address 192.168.x.y`.

   Add `-WhatIf` to check the setup without sending anything. The script reads `OTA_PASS` from `secrets.h` and uses espota.exe from the installed core. It shows when the binary was exported, so an old build is not sent by mistake.

## 8. Troubleshooting

The espota lines below appear in the IDE's Output panel, or in PowerShell when using the script.

| Symptom | Likely cause | What to do |
|---|---|---|
| IDE says there is no valid sketch, or offers to move a file | A folder without a matching `.ino` was opened | Open the `.ino` file itself |
| Another sketch opens with no board selected, or with Partition Scheme back on Huge APP | The IDE saves settings per sketch folder, and this sketch has none yet | Choose Board and Port once for it. `partitions.csv` keeps the layout correct whatever the menu says |
| Build error about `secrets.h`, `WIFI_SSID` or `OTA_PASS` | `secrets.h` missing or still the template | Copy `secrets.example.h` to `secrets.h` and fill it in |
| `camera_check` build error about `AP_PASS` or `AP_SSID` | Its access-point password is missing, the template value, not 8 to 63 characters, or the same as the router password or `OTA_PASS` | Add or fix `#define AP_PASS "..."` in `firmware/camera_check/secrets.h` |
| USB upload stuck at `Connecting...` | Board not in download mode | Hold IO0, tap RST, release IO0. Try another cable or USB port. Use Upload Speed 115200 |
| No entry under *Network ports*, although the Serial Monitor shows the board connected and `ping posture-cam.local` answers | The board does not answer the IDE's discovery query. Tested on this PC on 2026-11-29: the board answered 0 of 30 mDNS queries sent the way the IDE sends them (multicast, from a random port). It answered every direct query, and Windows' own lookup of `posture-cam.local` worked | Upload with section 7. Network and firewall settings will not change this |
| No entry under *Network ports*, and the board does not answer ping | Not the same network. Public profile. The network blocks multicast or device-to-device traffic (common on campus Wi-Fi). A VPN | Use the same network with a Private profile. Try a phone or laptop hotspot. Pause Tailscale. Or use section 7 |
| `Sending invitation to ...` with a row of dots, then `No response from the ESP` | Board unreachable: wrong IP, other network, or the OTA firmware is not running | Check the IP (Serial Monitor or router list). Upload `ota_baseline` over USB again |
| `Host ... Not Found` | The `.local` name does not resolve | Use the IP address |
| `Authentication Failed` | Wrong password, or `OTA_PASS` changed after the running firmware was built | Use the password of the running firmware (section 6) |
| Authentication `OK`, then `No response from device` | Windows Firewall blocks espota.exe, so the board cannot connect back. Always happens on the very first run, because the firewall question appears mid-upload | Allow espota.exe on Private networks, then run the upload again |
| Serial Monitor (stacked) shows `NO OTA SLOT` or `OTA error 1` | No second app slot, or the image is too large | Upload `ota_baseline` over USB. Its `partitions.csv` restores the layout |
| Board resets during a Wi-Fi upload | Brownout from Wi-Fi current peaks (open risk 4) | The old firmware keeps running. Retry, or else use the USB cycle. Stop on repeated resets |
| `cable_server.py` says "Cannot open COMx", or the IDE cannot open the port | Only one program can hold a COM port: the Serial Monitor and the cable server exclude each other | Close the one you are not using |
| Serial Monitor shows one plain line, then garbage, with `cable_link` | Expected: after its boot banner the port carries binary frames | Use `laptop/cable_server.py` instead of the Serial Monitor |

## 9. Cable link (data over the USB cable)

Added 2026-11-30, not yet run on the board. With `cable_link` the camera stream, the HC-SR04 readings, the LCD text and the buzzer go over the adapter's USB cable to `laptop/cable_server.py`, which shows them at http://127.0.0.1:8000/ (setup and use: `laptop/README.md`). Wi-Fi stays for uploads.

1. Upload `cable_link` like any sketch: USB with the CAM stacked, or over Wi-Fi from a running OTA sketch (`.\tools\ota-upload.ps1 cable_link` after Export Compiled Binary). Its `secrets.h` is a copy of `ota_baseline`'s.
2. Plug the adapter's USB cable into the PC (not the charger): it carries the data and stays the board's only 5 V source.
3. Close the Serial Monitor, then run `py laptop/cable_server.py`.
4. Test it stacked first: the CAM's U0T/U0R pins sit in the adapter's own sockets, so no wiring is needed.
5. In the breadboard the link runs through CL01 (`L:F2` → `MB:U0T`) and CL02 (`L:F3` → `MB:U0R`), wired on 2026-11-30 (CLAUDE.md, *Cable link*). They come out of the adapter at every USB programming cycle, like CW04/CW05.

Later uploads of `cable_link` go over Wi-Fi as before (section 7). During an upload the board powers the camera down, and the cable link drops until the board reboots.
