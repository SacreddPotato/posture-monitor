# Laptop side: cable link server and posture monitor

Two programs run on this PC:

1. `cable_server.py` talks to the ESP32-CAM over the **USB cable** of the ESP32-CAM-MB adapter and serves a control page. The board must run `firmware/cable_link/cable_link.ino`. Wi-Fi stays on the board for uploads only.
2. `posture_monitor.py` is the inference system: pose landmarks on the board's video, neck and trunk inclination, the HC-SR04 gap, and feedback on the board's LCD and buzzer. It uses the cable server's HTTP API (see [Posture monitor](#posture-monitor-pose-inference)).

## Cable link server

```
ESP32-CAM UART0 (U0T GPIO1, U0R GPIO3) -> MB adapter USB-serial chip -> Micro-USB cable -> PC COM port (COM6) -> cable_server.py -> http://127.0.0.1:8000/
```

**Status (2026-11-30):** runs with the real board in the breadboard (adapter on COM6). Measured: the link settles at 1,500,000 baud (2,000,000 damaged about a third of the frames on this adapter, so `cable_config.toml` no longer tries it); 640×480 video at 12–13 fps (about 1.2 Mbit/s) with about 0.1 % damaged frames over a 60 s run; LCD, buzzer and sensor controls work from the page. Longer runs are not yet tested.

### Setup (once)

1. Python 3.12 or newer (this PC has 3.13).
2. Install pyserial:

   ```powershell
   py -m pip install -r laptop/requirements.txt
   ```

### Run

1. Plug the adapter's Micro-USB cable into **this PC** (not the charger): the cable carries the data and stays the board's only 5 V supply.
2. Close the Arduino IDE's Serial Monitor if it is open on that COM port (only one program can hold a COM port).
3. Start the server from the project folder, then open http://127.0.0.1:8000/ in a browser:

   ```powershell
   py laptop/cable_server.py
   ```

The page shows the camera stream, the HC-SR04 distance, LCD and buzzer controls, the board's status, the link's health and the log. The server finds the adapter by its USB ID: this project's adapter is FTDI-type (VID 0403, PID 6001) and shows up as COM6; CH340, CP210x and PL2303 adapters are recognised too. To pick a port yourself, set `port` in `cable_config.toml` or pass `--port COM6`.

What happens on connect: the board always boots at 115,200 baud. The server waits for it, then tries 1,500,000, 921,600 and 460,800 baud (fastest first) and keeps the first rate that passes its test: pings plus a full status frame, all undamaged. If a rate fails, both sides fall back by themselves. If more than 10 % of frames arrive damaged for 5 s, the server steps one rate down. The board sends video only while someone watches, and powers the camera down a few seconds later.

### Test order with the board

1. **Stacked on the adapter** (no wiring change): upload `cable_link` (USB, or Wi-Fi from a running OTA sketch with `.\tools\ota-upload.ps1 cable_link`), keep the CAM stacked, run the server. The CAM's U0T/U0R pins sit in the adapter's own sockets, so the link works without jumpers. The LCD, sensor and buzzer are absent in this state, so the page reports the LCD as not answering and the sensor as timing out: expected.
2. **In the breadboard**: the link runs through the jumpers CL01 (`L:F2` → `MB:U0T`) and CL02 (`L:F3` → `MB:U0R`), wired on 2026-11-30 (see CLAUDE.md, *Cable link*). Plug the USB cable into this PC, close the Serial Monitor, run the server.

### Files

| File | What it is |
|---|---|
| `cable_server.py` | HTTP server and API (stdlib `http.server`), listens on 127.0.0.1 only |
| `cable_link.py` | Link protocol, COM port, rate negotiation, keep-alive, frame decoding, commands |
| `panel.html` | The control page |
| `cable_config.toml` | COM port, rates, page port, frame-rate cap |
| `board_emulator.py` | Speaks the board's protocol over TCP, for tests without hardware |
| `test_cable_link.py` | Codec unit tests: `py -m unittest laptop/test_cable_link.py` |

Privacy: everything runs on this PC; nothing is recorded. The server keeps only the newest camera frame in memory.

### Testing without the board

```powershell
py laptop/board_emulator.py --max-baud 921600
```

```powershell
py laptop/cable_server.py --port socket://127.0.0.1:7777
```

`--max-baud` makes faster rates fail the way a real link would. `--corrupt 0.01` damages 1 % of frames. The emulator's numbers are not measurements of the board.

### API (for scripts on this PC, and the posture monitor)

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

### Troubleshooting

| Symptom | Likely cause | What to do |
|---|---|---|
| "No USB-serial adapter found" | USB cable not in this PC, charge-only cable, or no driver | Use the DATA cable into the PC. Device Manager > Ports should list "USB Serial Port (COM6)" |
| "pyserial is not installed" | Setup step 2 not done | `py -m pip install -r laptop/requirements.txt` |
| "Cannot open COMx" | The Serial Monitor or another program holds the port | Close it, or wait: the server retries every second |
| Stays "Waiting for the board" | Board not running `cable_link`. In the breadboard: CL01/CL02 missing or swapped, or the adapter's USB-serial chip unpowered (CL03 case) | Check the sketch: the read-only `http://posture-cam.local/status` answers over Wi-Fi. Check the jumpers with the power off |
| Every faster rate fails | The USB-serial chip, wiring or cable cannot keep up | The link stays at 115,200 baud (slow video). Try another USB socket. With the power off, check the jumper seating |
| Many damaged or lost frames | Loose jumper or adapter socket, or a rate at its limit | The server steps down by itself. Otherwise pick a lower rate with *Set rate* |
| Link lost during a Wi-Fi upload | Expected: the board reboots after the upload | The server reconnects by itself at 115,200 baud |

## Posture monitor (pose inference)

`posture_monitor.py` runs MediaPipe Pose Landmarker on the board's video, estimates neck and trunk inclination from the side, combines it with the HC-SR04 gap, and sends the result back to the board's LCD and buzzer. It is a client of `cable_server.py`, which keeps the COM port. The board keeps running `cable_link` unchanged: no new sketch, no wiring change.

```
cable_server.py (COM6) --/stream.mjpg + /api/state--> posture_monitor.py --/api/cmd (lcd, buzz)--> cable_server.py --> board
                                                            +--> http://127.0.0.1:8001/  (annotated video, angles, gap, calibration)
```

**Status (2026-12-01):** built and run end to end. Checked: 62 unit tests of the rules (`test_posture_logic.py`). With `board_emulator.py`, the distance alert, buzzer command, 30 s repeat, LCD text, LCD hand-back, calibration failure path and the page all worked. Live with the board, 640×480 video arrived at about 10 fps, the full model took about 15 ms per frame, and the LCD showed exactly the text sent. The neck-only mode (hip hidden) and the longer calibration for slow video were added later the same day: unit-tested, with the overlay checked on synthetic landmarks. **Not yet tested:** a seated person in front of the camera (none was in view during the live runs), so pose detection, the angles, the calibration and every threshold are unverified. The buzzer was switched off during the live run.

### Setup (once)

MediaPipe 1.2.3's Windows wheel runs on this PC's Python 3.13, so no other Python version and no Docker container are needed. It goes into a project virtual environment: it pulls in `opencv-contrib-python`, which would clash with the `opencv-python` already installed globally.

```powershell
py -m venv laptop\.venv
```

```powershell
laptop\.venv\Scripts\python.exe -m pip install -r laptop\requirements-posture.txt
```

```powershell
py laptop\get_pose_model.py
```

The last command downloads `models/pose_landmarker_full.task` (9.4 MB, version 1 of Google's MediaPipe model, size and MD5 checked). The other choices are `lite` (faster, less accurate) and `heavy` (slower, more accurate); set `[model] path` in `posture_config.toml` to use one of them.

### Run

1. Start the cable server as above (`py laptop\cable_server.py`) and leave it running.
2. In a second terminal:

   ```powershell
   laptop\.venv\Scripts\python.exe laptop\posture_monitor.py
   ```

3. Open http://127.0.0.1:8001/ for the annotated video, the angles, the gap, the LCD text and the controls.

`--no-buzzer` starts with buzzer alerts off and `--no-lcd` leaves the LCD alone; both can be switched on the page. Ctrl+C stops the program and leaves "Posture monitor / stopped" on the LCD. While its LCD output is on, the posture monitor owns the LCD and rewrites it within about 2 s if the cable page changes it. Switching LCD output off hands the LCD back to the board's info screen.

### Placement

* **Camera** beside the person, roughly level, with the visible side's ear, shoulder and hip in the frame. The side is chosen automatically and the angles are signed by the facing direction, so either side works. If the hip is hidden (desk, armrest, frame edge), only the neck is judged. A tilted camera shifts both angles; calibration absorbs a fixed tilt.
* **HC-SR04** at the desk or monitor front, pointing at the torso. Its reading is the gap to whatever reflects the sound. Set `offset_cm` when the too-close limit (`too_close_cm`, 25 cm) should count from another point, for example the desk edge.

### How it decides

| Step | What happens | Setting (proposed starting value) |
|---|---|---|
| Landmarks | MediaPipe Pose Landmarker (Tasks API, VIDEO mode), one person, on this PC | `full` model, confidences 0.5 |
| Side | The side whose ear, shoulder and hip are most visible; it changes only on a clear lead | `side_switch_margin` 0.1 |
| Usable frame | Those three landmarks visible; a side view (shoulders not far apart in the image); torso big enough; facing direction known (nose ahead of the ear) | `min_visibility` 0.5, `max_shoulder_spread` 0.5, `min_torso_frac` 0.12 |
| Hip hidden | Ear and shoulder clear but the hip hidden or outside the frame: only the neck is judged and the trunk is reported unknown ("neck only"). The torso length for the checks above is then estimated as 2.5 × the ear-shoulder length. Once seen, the hip counts as visible down to 0.4, so the mode does not flicker | `neck_only_fallback` true, `torso_per_neck` 2.5, `hip_hysteresis` 0.1 |
| Angles | Landmarks scaled to pixels by width and height. Neck = shoulder→ear line against the image vertical, trunk = hip→shoulder line; positive = forward | – |
| Smoothing | Exponential and time-based, so it does not depend on the frame rate | `tau_s` 0.6 s |
| Limits | Uncalibrated: neck 25°, trunk 15°. Calibrated: the person's neutral angle + 12° / + 10°. Hysteresis 3° | `[posture]` |
| Persistence | Over a limit for 5 s → bad posture (alert); back under for 2 s → good | `bad_after_s`, `good_after_s` |
| Distance | The board's median of the valid readings from the last second; gap = reading − offset. Under 25 cm for 3 s → too close (alert); over 28 cm for 2 s → clear. (The limit started at 40 cm; the user set 25 on 2026-12-01.) | `[distance]` |
| Unknown | No video, no person or an unusable frame for over 1 s, or no fresh sensor data → no judgement, no alert, and the timers start again | `unknown_grace_s` 1 s, `frame_stale_s` 1.5 s, `sensor_stale_s` 1 s |
| Buzzer | Posture: `double` (2 × 100 ms). Too close: 3 × 60 ms. At the start of an alert, then every 30 s while it lasts; never two patterns within 3 s. The board's timer ends every beep | `[alerts]` |

The angles are 2D posture proxies measured in the camera image. They are not measurements of the spine, the vertebrae or neck alignment, and not a medical assessment. Every number above is a proposed starting value that needs calibration with the real camera position, chair, desk and person.

### Calibration

Sit side-on to the camera, upright in your own comfortable posture. Press **Calibrate** on the page and hold still for 5 s. It needs 15 usable frames: with slow video it keeps collecting for up to 10 s, then gives up. The medians of the usable frames become the neutral angles, saved in `laptop/posture_calibration.json` (git-ignored, two numbers), and the limits become neutral + margin. With the hip hidden, only the neck is calibrated and the trunk keeps its default 15° limit. Calibrate again after moving the camera, or for another person. The page warns when the neutral angles are already past the uncalibrated limits (slouched during calibration, or a tilted camera). **Clear calibration** returns to the default limits.

### LCD messages (16 × 2)

| Situation | Line 1 | Line 2 |
|---|---|---|
| Good posture | `Posture good` | `N12 T4 52cm` |
| Good, hip hidden (neck only) | `Neck good` | `N12 T-- 52cm` |
| Person just appeared | `Checking posture` | `N12 T4 52cm` |
| Head forward | `Head forward!` | `Neck 32 > 25` |
| Trunk forward | `Leaning forward!` | `Trunk 21 > 15` |
| Both | `Sit up straight!` | `N32 T22 52cm` |
| Too close | `Too close!` | `Gap 20 < 25cm` |
| Bad posture and too close | The two pages above take turns every 3 s | |
| No person / not a side view / landmarks unclear / too far | `No person seen` / `Not a side view` / `Pose unclear` / `Too far from cam` | `Dist 52 cm` |
| No video | `No video` | `Dist 52 cm` or `Dist: no reading` |
| Sensor off / no echo / no data | (posture line) | `Dist: sensor off` / `Dist: no reading` / `Dist: no data` |
| Calibrating | `Calibrating 5s` | `Sit upright` |
| Program stopped with Ctrl+C | `Posture monitor` | `stopped` |

N = neck and T = trunk inclination in degrees (`--` = unknown), then the HC-SR04 gap in cm. `test_posture_logic.py` checks that every row fits 16 characters. The firmware keeps laptop text until something replaces it, so if `posture_monitor.py` is killed (not stopped with Ctrl+C) or the cable is unplugged, the last text stays on the LCD.

### Files

| File | What it is |
|---|---|
| `posture_monitor.py` | The program: frames in, MediaPipe, overlay, page on 127.0.0.1:8001, LCD and buzzer out |
| `posture_logic.py` | The rules in pure Python: angles, quality checks, smoothing, hysteresis, persistence, calibration, alert timing, LCD text |
| `cable_client.py` | Standard-library client of `cable_server.py`: MJPEG reader, state poller, commands |
| `posture_panel.html` | The page |
| `posture_config.toml` | Every threshold, delay and pattern (all proposed starting values); unknown keys are refused |
| `get_pose_model.py` | Downloads and checks the model into `models/` |
| `requirements-posture.txt` | `mediapipe==1.2.3`, for `laptop\.venv` |
| `test_posture_logic.py` | Unit tests: `py -m unittest laptop/test_posture_logic.py` (no MediaPipe needed) |

Privacy: frames stay in memory and nothing is recorded. The only file written is the calibration.

### Testing without the board

Run `board_emulator.py` and `cable_server.py --port socket://127.0.0.1:7777` as above, then `posture_monitor.py`. The emulator sends a test pattern (no person, so posture stays unknown) and a gap of about 56–68 cm. To exercise the distance alert, pass a copy of `posture_config.toml` with a higher `too_close_cm` using `--config`.

### Troubleshooting

| Symptom | Likely cause | What to do |
|---|---|---|
| "mediapipe is missing" | Started with the global Python | Use `laptop\.venv\Scripts\python.exe` (setup above) |
| "Model file missing" | Model not downloaded | `py laptop\get_pose_model.py` |
| Page: "Cable server not running" | `cable_server.py` not started, or on another port | Start it first, or pass `--server` |
| "No person detected" | Person out of the frame, scene too dark, camera aimed elsewhere | Check the annotated video; light the scene |
| "Not a side view" | The camera sees the person from the front or at an angle | Move the camera to the person's side |
| "Pose unclear" | Ear or shoulder hidden (hair, arm, chair back) or out of the frame (a hidden hip alone gives neck-only mode) | Move the camera or the chair |
| Calibration fails with few frames | Slow video: the cable link stepped down to a lower rate, or large frames | Check the link rate on the cable page; smaller frames (480×320, or JPEG quality 15–20) raise the frame rate |
| Always "too close" | Something on the desk in front of the HC-SR04 | Aim the sensor at the torso; set `offset_cm` |
| Too many or too few posture alerts | The default limits do not fit this person or camera | Calibrate, then adjust the margins in `posture_config.toml` |
