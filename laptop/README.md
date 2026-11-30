# Laptop side: cable link server

`cable_server.py` talks to the ESP32-CAM over the **USB cable** of the ESP32-CAM-MB adapter and serves a control page on this PC. The board must run `firmware/cable_link/cable_link.ino`. Wi-Fi stays on the board for uploads only.

```
ESP32-CAM UART0 (U0T GPIO1, U0R GPIO3) -> MB adapter USB-serial chip -> Micro-USB cable -> PC COM port (COM6) -> cable_server.py -> http://127.0.0.1:8000/
```

**Status (2026-11-30):** runs with the real board in the breadboard (adapter on COM6). Measured: the link settles at 1,500,000 baud (2,000,000 damaged about a third of the frames on this adapter, so `cable_config.toml` no longer tries it); 640×480 video at 12–13 fps (about 1.2 Mbit/s) with about 0.1 % damaged frames over a 60 s run; LCD, buzzer and sensor controls work from the page. Longer runs are not yet tested.

## Setup (once)

1. Python 3.12 or newer (this PC has 3.13).
2. Install pyserial:

   ```powershell
   py -m pip install -r laptop/requirements.txt
   ```

## Run

1. Plug the adapter's Micro-USB cable into **this PC** (not the charger): the cable carries the data and stays the board's only 5 V supply.
2. Close the Arduino IDE's Serial Monitor if it is open on that COM port (only one program can hold a COM port).
3. Start the server from the project folder, then open http://127.0.0.1:8000/ in a browser:

   ```powershell
   py laptop/cable_server.py
   ```

The page shows the camera stream, the HC-SR04 distance, LCD and buzzer controls, the board's status, the link's health and the log. The server finds the adapter by its USB ID: this project's adapter is FTDI-type (VID 0403, PID 6001) and shows up as COM6; CH340, CP210x and PL2303 adapters are recognised too. To pick a port yourself, set `port` in `cable_config.toml` or pass `--port COM6`.

What happens on connect: the board always boots at 115,200 baud. The server waits for it, then tries 1,500,000, 921,600 and 460,800 baud (fastest first) and keeps the first rate that passes its test: pings plus a full status frame, all undamaged. If a rate fails, both sides fall back by themselves. If more than 10 % of frames arrive damaged for 5 s, the server steps one rate down. The board sends video only while someone watches, and powers the camera down a few seconds later.

## Test order with the board

1. **Stacked on the adapter** (no wiring change): upload `cable_link` (USB, or Wi-Fi from a running OTA sketch with `.\tools\ota-upload.ps1 cable_link`), keep the CAM stacked, run the server. The CAM's U0T/U0R pins sit in the adapter's own sockets, so the link works without jumpers. The LCD, sensor and buzzer are absent in this state, so the page reports the LCD as not answering and the sensor as timing out: expected.
2. **In the breadboard**: the link runs through the jumpers CL01 (`L:F2` → `MB:U0T`) and CL02 (`L:F3` → `MB:U0R`), wired on 2026-11-30 (see CLAUDE.md, *Cable link*). Plug the USB cable into this PC, close the Serial Monitor, run the server.

## Files

| File | What it is |
|---|---|
| `cable_server.py` | HTTP server and API (stdlib `http.server`), listens on 127.0.0.1 only |
| `cable_link.py` | Link protocol, COM port, rate negotiation, keep-alive, frame decoding, commands |
| `panel.html` | The control page |
| `cable_config.toml` | COM port, rates, page port, frame-rate cap |
| `board_emulator.py` | Speaks the board's protocol over TCP, for tests without hardware |
| `test_cable_link.py` | Codec unit tests: `py -m unittest laptop/test_cable_link.py` |

Privacy: everything runs on this PC; nothing is recorded. The server keeps only the newest camera frame in memory.

## Testing without the board

```powershell
py laptop/board_emulator.py --max-baud 921600
```

```powershell
py laptop/cable_server.py --port socket://127.0.0.1:7777
```

`--max-baud` makes faster rates fail the way a real link would. `--corrupt 0.01` damages 1 % of frames. The emulator's numbers are not measurements of the board.

## API (for scripts on this PC, and later the pose pipeline)

| Request | Purpose |
|---|---|
| `GET /stream.mjpg` | MJPEG stream (the board sends video only while at least one viewer is connected) |
| `GET /frame.jpg` | Newest frame |
| `GET /api/state` | Link state, board STATUS, latest SENSOR reading, video info (JSON) |
| `GET /api/log?after=N` | Log lines after number N |
| `POST /api/cmd` | JSON, e.g. `{"cmd":"lcd","l1":"Sit up","l2":""}`, `{"cmd":"buzz","pattern":"beep"}`, `{"cmd":"us","mode":"measure"}`, `{"cmd":"camera","size":"qvga"}`, `{"cmd":"screen","mode":"distance"}`, `{"cmd":"reboot"}` |
| `POST /api/link` | JSON `{"action":"renegotiate"}`, `{"action":"reconnect"}` or `{"action":"baud","rate":921600}` |

POSTs must be `Content-Type: application/json`. Requests must be addressed to `127.0.0.1` or `localhost`. Together these stop other web pages from sending commands to the board.

A Python program on this PC should use the API, or import `cable_link.LinkManager`, rather than open the COM port itself: only one program can hold the port.

## Troubleshooting

| Symptom | Likely cause | What to do |
|---|---|---|
| "No USB-serial adapter found" | USB cable not in this PC, charge-only cable, or no driver | Use the DATA cable into the PC. Device Manager > Ports should list "USB Serial Port (COM6)" |
| "pyserial is not installed" | Setup step 2 not done | `py -m pip install -r laptop/requirements.txt` |
| "Cannot open COMx" | The Serial Monitor or another program holds the port | Close it, or wait: the server retries every second |
| Stays "Waiting for the board" | Board not running `cable_link`. In the breadboard: CL01/CL02 missing or swapped, or the adapter's USB-serial chip unpowered (CL03 case) | Check the sketch: the read-only `http://posture-cam.local/status` answers over Wi-Fi. Check the jumpers with the power off |
| Every faster rate fails | The USB-serial chip, wiring or cable cannot keep up | The link stays at 115,200 baud (slow video). Try another USB socket. With the power off, check the jumper seating |
| Many damaged or lost frames | Loose jumper or adapter socket, or a rate at its limit | The server steps down by itself. Otherwise pick a lower rate with *Set rate* |
| Link lost during a Wi-Fi upload | Expected: the board reboots after the upload | The server reconnects by itself at 115,200 baud |
