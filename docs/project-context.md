Posture Monitor — Confirmed Project Context (ESP32-CAM baseline)

Reference file for the Claude Project. Everything below is the agreed design baseline. Proposed software settings are NOT built or tested. No integration test results exist yet. The locked breadboard endpoints live in Posture-Monitor-BACKUP-ESP32-CAM-Wiring-Guide-7.1-7.9.pdf (from here on called "the ESP32-CAM guide").

DECISION LOG

2026-11-24 — The delivered ESP32-WROVER-E board failed its first bench check. esptool reported "Failed to communicate with the flash chip" and flash-id returned Manufacturer ff / Device ffff / size Unknown. That result held with --no-stub, at 115200 baud, on two different computers, with the board alone and no connections, and with the flash-voltage strap correctly reading 3.3 V. Conclusion: the module's internal flash does not respond. That board is out of the build.
2026-11-26 — APPROVED HARDWARE CHANGE: replacing the WROVER board would take too long, so the AI-Thinker ESP32-CAM (OV2640) + ESP32-CAM-MB USB adapter becomes the primary controller. The ESP32-CAM guide becomes the locked wiring reference.
  - The guide's page banners still read "BACKUP … conditional hardware change, NOT approved". That status is superseded by this entry. The endpoints, part references and gates in the guide are unchanged and locked.
  - The old WROVER guide (Posture-Monitor-Wiring-Guide-7.1-7.9.pdf, W01–W20 / M01–M14) is SUPERSEDED, history only. Never mix its W/M endpoints with the CW/CM endpoints of the ESP32-CAM guide.
2026-11-29 — BUZZER TYPE IDENTIFIED BY TEST (user-reported; not checked against a datasheet): with the buzzer_check firmware, one 50 ms DC pulse on GPIO12 (through Q3) gave a short beep with a clear pitch. A passive transducer would only click, so the installed buzzer is an ACTIVE type (built-in oscillator). Both the DC test buttons and the square-wave test buttons made it sound.
  - Drive waveform: DC on/off (GPIO12 HIGH = sound), short and bounded. The buzzer needs no PWM/LEDC timer.
  - Still open: the buzzer's rated current (the driver review covers ≤ 30 mA) and the type of the spare unit.
2026-11-30 — APPROVED COMMS AND WIRING CHANGE (user decision; jumpers wired by the user, user-reported): camera frames, ultrasonic readings, status and the LCD/buzzer commands go over the ESP32-CAM-MB adapter's USB cable instead of Wi-Fi. Wi-Fi stays for OTA uploads and a read-only status page. The ESP32-CAM's UART0 reaches the adapter's USB-serial chip through two added jumpers: CL01 L:F2 (U0T strip, GPIO1) → MB:U0T and CL02 L:F3 (U0R strip, GPIO3) → MB:U0R. MB:<pin> = the adapter socket that receives that CAM pin when stacked. Firmware: firmware/cable_link; laptop: laptop/cable_server.py.
  - Supersedes in this file: "Compressed video reaches the laptop over local Wi-Fi" and the Wi-Fi items under COMMUNICATION AND SOFTWARE; "In the breadboard state there is NO USB serial"; the GPIO table row "Not used | U0T, U0R, VCC" for U0T and U0R (VCC stays unused); PROGRAMMING CYCLE steps 2 and 5, which now also pull CL01/CL02 out of the adapter and push them back. In the ESP32-CAM guide, the strips shown as "U0T · EMPTY" and "U0R · EMPTY" (7.1) now carry CL01/CL02; no other endpoint changes.
  - Checked so far: with camera_check running in the breadboard, the Arduino Serial Monitor showed its output (user-reported), so the board-to-PC direction works and the adapter's USB-serial chip is powered in the breadboard state. That chip enumerates on the laptop as FTDI-type ("USB Serial Port (COM6)", USB VID 0403, PID 6001), not as the CH340 named under SELECTED HARDWARE (taken from the store listing); the link works the same with either. The PC-to-board direction, the usable link rate and the frame rate are not yet tested. Not reported: which jumper type was used, and whether CL03 (L:G8 → MB:3V3, needed only if the USB-serial chip has no power without the CAM stacked) was fitted. The jumper totals in the guide summary below (20 MM, 14 MF) do not include CL01/CL02.
2026-12-01 — LAPTOP POSTURE INFERENCE BUILT (software only; no firmware, wiring or hardware change; the running cable_link firmware is used as it is): laptop/posture_monitor.py takes the camera frames and HC-SR04 readings from laptop/cable_server.py's local HTTP API (the cable server keeps the COM port) and runs MediaPipe Pose Landmarker (Tasks API) on the laptop. It estimates neck and trunk inclination (2D proxies) from the visible-side ear, shoulder and hip, with per-person calibration, confidence checks, smoothing, persistence and hysteresis. It sends LCD text and short buzzer patterns back through the cable server. Too close = gap below 40 cm at first; the user set 25 cm the same day. MediaPipe 1.2.3 runs on the PC's existing Python 3.13 in a project virtual environment, so no other Python version and no Docker container were needed.
  - Every threshold, delay and smoothing constant is a proposed starting value requiring calibration (laptop/posture_config.toml).
  - Checked so far: unit tests of the rules; end to end with the board emulator; live with the board on 2026-12-01 (video about 10 fps at 640×480, pose model about 15 ms per frame, LCD text on the board matched what was sent). No person was in view, so pose detection on a seated person, the angles, calibration and the thresholds are not yet tested. The buzzer was off during the live run.
  - Added later the same day (user request): when the hip is hidden (desk, armrest, frame edge) but the ear and shoulder are clear, the neck is judged alone and the trunk is reported unknown. Calibration keeps collecting for up to 10 s when slow video gives too few frames.

PROJECT SUMMARY A camera beside a seated person sends video wirelessly to a laptop. The laptop runs a skeletal pose-landmark model, estimates neck and trunk inclination, combines these measurements with an ultrasonic measurement of the gap in front of the person, and sends feedback to the hardware. A character LCD displays measurements and correction advice, while a buzzer provides a simple audible alert.

This is a budget-conscious university IoT demonstration, not a medical device or a finished commercial product.

CONFIRMED SCOPE AND CONSTRAINTS

Location: Egypt.
Original hardware budget target: approximately EGP 1,500, excluding the existing laptop.
Purchasing storefronts: Makers Electronics, Egypt (original parts); Ampere Electronics, Egypt (selected source for the ESP32-CAM + adapter kit, listing "ESP32-CAM OV2640 Camera + Adapter Board").
One microcontroller only.
All AI/pose processing runs on the laptop, not the microcontroller.
No MPU-6050 or other body-worn sensor.
No lidar or time-of-flight distance sensor.
No USB webcam.
No speech synthesis, speaker amplifier, or recorded voice output; a buzzer is sufficient.
A monochrome 16×2 character LCD is sufficient; no color display.
Exposed hardware is intentional.
No custom shroud or enclosure.
Breadboard construction is acceptable for the demonstration.
No student soldering is assumed; necessary headers/backpack connections should be supplied soldered.
Do not add parts or a second controller without explaining a genuine technical necessity and asking first.
Do not discuss stock availability or out-of-stock parts in the submission documents.
Do not invent current prices, a verified total, delivery status, institution details, team names, deadlines, completed tests, or measured performance.

SELECTED HARDWARE Main controller:

One AI-Thinker ESP32-CAM with OV2640 camera, plus its ESP32-CAM-MB adapter (Micro-USB, CH340 USB-serial, IO0 and RST buttons).
16 header pins. The OV2640 is on the module's own camera connector. No breadboard camera signals.
USB and programming exist ONLY on the MB adapter. In the build the ESP32-CAM sits in the breadboard and the adapter only feeds 5 V/GND. To upload, the ESP32-CAM is lifted out and stacked on the adapter (see PROGRAMMING CYCLE).
Arduino board setting: "AI Thinker ESP32-CAM". Camera pin map = CAMERA_MODEL_AI_THINKER.
The onboard microSD slot is NOT used.
Delivered printed labels and orientation must match the ESP32-CAM guide (7.1 step 5 / page 7.7). Any mismatch: stop.
Not in the build: the failed ESP32-WROVER-E board (see decision log).

Peripherals (unchanged):

One LCD1602 / 16×2 monochrome character LCD with I²C backpack (PCF8574 at address 0x27, found by scan on 2026-11-29).
One HC-SR04 ultrasonic sensor with holder.
One nominal 5V, two-pin, 12mm magnetic buzzer: ACTIVE type (built-in oscillator), identified by test on 2026-11-29 (see decision log).
The buzzer's rated current remains to be confirmed.

PHYSICAL ARRANGEMENT

The camera must view the seated person from the side, with the ear, shoulder and hip visible.
The main electronics sit beside the person on a rigid nonconductive base.
Two 830-point breadboards are secured to that same base.
Remove only the adjacent INNER detachable power-rail pair from each breadboard. Retain the OUTER power rails.
The ESP32-CAM bridges the gap between the two breadboards, component side UP (camera facing up). Left header in L:J1–J8, right header in R:A1–A8. The 3V3 pin goes in L:J8 and the 5V pin in R:A8.
Align numbered row 1 and set the gap to the delivered module's real pin-row spacing; do not invent a gap dimension or force the pins.
Keep L:J9–J16 and R:A9–A16 empty for a possible PCB overhang.
No wire, tag or part may pass over the module or the lens. Aim the camera by orienting the whole base within the camera's own flex cable (no extension cable).
The ESP32-CAM-MB adapter sits beside the boards with USB in and nothing stacked during normal operation.
The LCD and buzzer remain with the main assembly. Angle the LCD so the seated person can read it.
Only the HC-SR04 and its small remote breadboard sit near the desk/monitor front, with the transducers facing the person's torso.
Two approximately 100cm servo extension cables link the remote sensor assembly to the main assembly. Both now land on the RIGHT board.
The sensor's position resolves the conflict between the camera's side view and the ultrasonic sensor's front-facing measurement.
Secure the boards, sensor holder and cable joints, and provide strain relief.
The complete base should be transportable as one assembly, with the remote sensor packed alongside it. Disconnect power before moving it.

REMOTE CABLE DETAILS

Each servo extension has three conductors and fused three-position male/female housings.
These housings do NOT plug directly onto the HC-SR04's four-pin header.
Use individual jumper connections and the remote mini breadboard.
Cable A carries 5V (XA1), ground (XA2) and Trigger (XA3). The main end is FEMALE.
One conductor of cable B carries raw Echo (XB1). The main end is FEMALE.
Insulate the two unused cable-B conductors (B2, B3) individually.
Identify corresponding cable conductors by continuity; do not assume wire colors or a universal connector order. 1/2/3 are your own continuity labels.
The two cables provide the required four signal/power conductors over the approximately 1m separation; they are not automatically a 2m cable run.

COMPLETE AGREED PROCUREMENT INVENTORY Show purchased quantities and distinguish installed parts from spares.

| Item | Quantity | Purpose / use |
|---|---|---|
| AI-Thinker ESP32-CAM with OV2640 + ESP32-CAM-MB adapter (kit) | 1 | Camera transport and peripheral control; adapter = USB power/programming |
| LCD1602 with I²C backpack | 1 | Measurements and short correction messages |
| HC-SR04 ultrasonic sensor | 1 | Front gap measurement |
| HC-SR04 holder | 1 | Sensor positioning |
| 2N7000 MOSFET | 3 | Two used for I²C level shifting; one spare |
| 2N2222 NPN transistor | 2 | One buzzer driver; one spare |
| Nominal 5V 12mm two-pin magnetic buzzer | 2 | One installed (active type, identified by test); one spare (type not checked) |
| 1N4007 diode | 2 | One buzzer flyback diode; one spare |
| 10kΩ, ¼W resistor | 10 | All used: pull-ups (R1–R4), Echo divider (R5–R9) and buzzer pull-down (R11) |
| 330Ω, ¼W resistor | 10 | One buzzer base resistor (R10); nine spares |
| 470µF, 10V electrolytic capacitor | 1 | Main 5V decoupling (C1) |
| 10µF, 50V electrolytic capacitor | 1 | Remote sensor decoupling (C3) |
| 100nF ceramic capacitor | 2 | Main and remote supply decoupling (C2, C4) |
| 830-point breadboard | 2 | Main assembly |
| 170-point mini breadboard | 1 | Remote sensor connections |
| Approximately 100cm three-conductor male/female servo extension | 2 | Remote sensor harness |
| Male–male jumper wire | 20 | Main wiring; planned use is all 20 (CW01–CW20) |
| Male–female jumper wire | 20 | Planned use is 14 (CM01–CM14); six spare |
| Female–female jumper wire | 20 | Contingency extras; not required by the main circuit |
| Micro-USB DATA cable, previously listed as K-150 | 1 | Programming and power, into the MB adapter |
| Regulated 5V USB charger, previously listed as SUPER | 1 | Standalone power, into the MB adapter |
| Cable-tie pack | 1 | Securing and strain relief |
| Screwdriver | 1 | Assembly support |

No new parts beyond the ESP32-CAM + MB kit. Spares unchanged.

Additional support:

A rigid nonconductive base and the breadboards' existing adhesive pads.
Existing suitable mounting/support materials; do not invent a new custom enclosure.
Borrow a university-lab multimeter and obtain technician assistance/current limiting for first-power checks rather than adding a bench supply to the shopping list.
Ask the supplier to fit the LCD backpack/header and HC-SR04 header as necessary, and to identify the supplied transistor terminals. The ESP32-CAM pin headers come fitted as sold.

Do not give an unsupported current BOM total. If prices are needed, verify them and identify their source/date; otherwise show quantities and functions without prices. Keep procurement availability out of the documents.

SYSTEM OPERATION Describe this complete signal flow:

The ESP32-CAM acquires camera frames.
Compressed video reaches the laptop over local Wi-Fi.
The ESP32-CAM measures ultrasonic distance and sends valid readings to the laptop.
The laptop detects pose landmarks and calculates neck/trunk inclination.
The laptop combines pose and distance information using calibrated rules.
The laptop returns measurements, a posture/advice code and an alert request.
The ESP32-CAM updates the LCD and activates a short, bounded buzzer alert.
Missing, stale or low-confidence data produces an unavailable/unknown state rather than a confident posture judgment.

The laptop is the edge-processing device. The ESP32-CAM performs no AI inference.

COMMUNICATION AND SOFTWARE These implementation details are proposed, not already built or tested:

Local Wi-Fi using a router or laptop hotspot.
HTTP MJPEG/JPEG video streaming is a reasonable initial approach.
Lightweight HTTP/JSON telemetry and result exchange is a reasonable initial approach.
No cloud service or MQTT broker is necessary for the basic demonstration.
ESP32 firmware may use Arduino/C++ (board: AI Thinker ESP32-CAM).
Laptop software may use Python, OpenCV and MediaPipe Pose Landmarker (Tasks API) or a comparable pose-landmark model.
Develop the laptop pose pipeline alongside early camera testing, using the actual stream as soon as possible.
Begin with VGA 640×480 JPEG and evaluate usable frame rate, image quality and latency.
Do not guarantee a frame rate, bandwidth, latency or recognition accuracy before measurement.
Describe JPEG's bandwidth benefit and its possible compression/latency trade-offs.
Any numeric thresholds, smoothing windows, update rates or alert delays must be explicitly labelled proposed starting values requiring calibration.
In the breadboard state there is NO USB serial. Debug over Wi-Fi (e.g. a status page or log endpoint) or with the module stacked on the adapter.

POSE AND DISTANCE INTERPRETATION

Use visible-side ear, shoulder and hip landmarks.
Neck inclination can be approximated from the ear-to-shoulder line relative to vertical.
Trunk inclination can be approximated from the shoulder-to-hip line relative to vertical.
These are 2D posture proxies, not measurements of individual vertebrae, anatomical neck alignment or true spinal curvature.
Account for camera tilt, perspective, body rotation, occlusion, clothing and individual anatomy.
Use per-person neutral-posture calibration, confidence checks, temporal smoothing, persistence and hysteresis to reduce false alerts.
When calculating angles from normalized image landmarks, account for image width and height rather than treating normalized coordinates as equal-scale physical axes.
The HC-SR04 measures the distance to whatever reflects sound in its field of view. It does not inherently identify the torso.
Its reading represents the sensor-to-reflector gap. Mounting position/offset must be accounted for before describing it as desk-to-torso distance.
Distance is supporting context, not a universal posture diagnosis.
Give example LCD messages that fit 16 characters per line, or explain alternating display pages. Do not imply all measurements and long advice fit simultaneously.

ELECTRICAL DESIGN (ESP32-CAM) Peripheral GPIO allocation:

The ESP32-CAM leaves only six usable GPIOs: 2, 4, 12, 13, 14, 15.

| Signal | GPIO | Pin hole | Jumper | Inserts at | Caveat |
|---|---|---|---|---|---|
| LCD SDA | 13 | R:A5 | CW08 | R:E5 | microSD line; SD driver never started |
| LCD SCL | 14 | R:A3 | CW09 | R:E3 | microSD line; may toggle at boot, so initialise the LCD after boot |
| Ultrasonic Trigger | 2 | R:A2 | CW13 | R:E2 | strapping pin (download mode); uploads only happen stacked on the adapter with the breadboard disconnected |
| Ultrasonic divided Echo | 15 | R:A4 | CW17 | R:E4 | strapping pin; the 30 kΩ lower leg holds it LOW at reset, which only silences the boot log |
| Buzzer driver | 12 | R:A6 | CW18 | R:E6 | flash-voltage strap: MUST be LOW at reset. R10 + R11 + Q3 base hold it low; never add a pull-up |
| Not used | 4 | R:A1 | – | – | bright onboard flash LED; keep LOW |
| Not used | 0, 16 | L:J6, L:J7 | – | – | camera XCLK, PSRAM |
| Not used | U0T, U0R, VCC | L:J2–J4 | – | – | serial; VCC is a 3.3 V output, not an input |
| Not used | GND/R (pin 9) | L:J1 | – | – | on boards sold with the MB adapter this may be the RESET line; strip stays empty |

ESP32-CAM header (verify printed labels): left L:J1–J8 = GND/R, U0T, U0R, VCC, GND, IO0, IO16, 3V3; right R:A1–A8 = IO4, IO2, IO14, IO15, IO13, IO12, GND, 5V.

Camera reference allocation (AI-Thinker): D0–D7 = GPIO5, 18, 19, 21, 36, 39, 34, 35; XCLK GPIO0; PCLK GPIO22; VSYNC GPIO25; HREF GPIO23; SCCB SDA GPIO26 / SCL GPIO27; PWDN GPIO32; RESET none.

Firmware rules:
Explicitly configure I²C on 13/14 and start at 100 kHz.
Initialise GPIO12 LOW and GPIO4 LOW.
Never start the SD_MMC / microSD driver: GPIO2, 4 and 12–15 are its lines.
Leave GPIO0, GPIO16, GPIO1/3 and the camera's internal pins alone.
A passive-buzzer PWM/tone timer must not retune the camera XCLK LEDC timer/channel (timer 0 / channel 0 in the reference examples). The installed buzzer is active and driven with DC, so it needs no PWM timer.

Power:

One regulated 5 V source at a time, through the MB adapter's Micro-USB only (laptop DATA cable or the regulated charger). Never USB plus another supply.
Feed path: CW04 MB:5V → R+:1 and CW05 MB:GND → R−:1. CW02 R+:7 → R:E8 feeds the CAM's 5V pin. CW03 R:D7 → R−:5 is the CAM ground.
3.3 V rail L+ comes from the CAM's 3V3 pin via CW01 L:F8 → L+:7.
L+ = 3.3 V and R+ = 5 V, with positive rails bridged 25→26 (CW06, CW07).
R− holes 1–25 = common ground. R− holes 26–50 floating: do not use. The whole L− rail is NOT used.
MB:5V = the adapter socket that receives the CAM's 5V pin; MB:GND = the socket next to it. Never use the "GND" socket at the far end beside U0T (it may be RESET).
ESP32-CAM Wi-Fi current peaks can brown out through the adapter and jumpers. Keep CW02–CW05 short and C1 next to the feed. Do not bypass protection or raise the voltage to fix resets.
C1 470 µF can increase USB startup inrush.

PROGRAMMING CYCLE (every firmware upload):
1. Unplug USB from the adapter.
2. Pull CW04 and CW05 out of the adapter sockets.
3. Lift the ESP32-CAM straight up out of L:J1–J8 / R:A1–A8, both ends evenly.
4. Stack it on the adapter, plug USB in, upload (hold the adapter's IO0 button if the upload does not start). Serial monitor works only in this stacked state.
5. Unplug USB, lift the CAM off, re-insert it in the same holes (3V3 → L:J8, 5V → R:A8), push CW04 → MB:5V and CW05 → MB:GND back in, then power up.
Never stack the CAM while CW04/CW05 occupy the adapter sockets.

Echo protection:

Never connect raw 5V Echo directly to the ESP32-CAM.
Raw Echo exists only on XB1 → CW16 → the R:J10 row-10 F–J strip.
Upper 20 kΩ leg: R5 R:H10–R:H13, R6 R:I13–R:H16. Lower 30 kΩ leg: R7 R:I16–R:H19, R8 R:I19–R:H22, R9 R:I22–R−:21.
Protected junction R:F16/G16 → CW17 → R:E4 (GPIO15). Nominal 5 V Echo becomes 3.0 V (calculated 2.735–3.275 V for Echo 4.75–5.25 V and 5 % resistors).
Verify actual output levels, divider continuity and sensor response to a 3.3V Trigger.
2026-11-29 (ultrasonic_check firmware): the HC-SR04 responds to the 3.3 V trigger and GPIO15 reads the divided echo (50 of 50 valid readings at a steady ~200 cm). The divider output level at R:G16 has not been measured yet (no meter).

LCD interface (shifter block holes unchanged from the old guide):

Two 2N7000 MOSFET channels (Q1 L:D26–D28, Q2 L:D33–D35) provide bidirectional I²C level shifting.
Four 10kΩ resistors (R1–R4) provide pull-ups on the 3.3V and 5V sides. Row 31 is the local 5 V node fed by CW12.
IMPORTANT unresolved issue: generic 2N7000 operation at 3.3V is not guaranteed by the referenced specifications.
Treat successful bidirectional LOW transfer and actual I²C communication as validation gates (gate 5).
Start testing at 100kHz.
First I²C test, 2026-11-29 (lcd_i2c_check firmware, 100 kHz): SDA/SCL idle HIGH, the PCF8574 answered at 0x27, port read-back 4 of 4, LCD initialised, and 5,788 transactions in 5 minutes with none failed. The screen was blank until the backpack's contrast trimmer was set; the text is now readable (user-reported). Still open for gate 5: the meter check of LOW levels (below 0.4 V, both directions, both channels) and reliability over longer runs.
Do not bypass failed shifters or silently claim this uncertainty is resolved.
If a different translator proves necessary, flag it as a conditional change requiring approval rather than pretending it is already in the inventory.

Buzzer (driver holes unchanged; drive now from GPIO12):

One 2N2222 (Q3: C R:F29, B R:F30, E R:F31) provides a low-side switch.
R10 330Ω R:G26–R:G30 from the GPIO12 drive (CW18 → R:H26) to the base.
R11 10kΩ R:H30–R−:23 from base to ground. It also holds GPIO12 LOW at reset.
Emitter to ground (CW19); collector to buzzer negative (CM13 → R:J29); buzzer positive to 5V (CM14 → R:J32, CW20 → R+:27).
D1 1N4007 across the buzzer: unbanded anode R:I29 (collector row); banded cathode R:I32 (+5V).
Initialize GPIO12 LOW.
Drive waveform: DC on/off (GPIO12 HIGH = sound), short and bounded, because the installed buzzer is active (2026-11-29 test). Its rated current still has to be confirmed.
Existing conditional driver review is scoped to a small sounder rated at most 30mA; do not assume that rating has been confirmed.

POLARITY AND SAFETY

Resistors and ceramic capacitors are nonpolar.
Electrolytic capacitor body stripe marks NEGATIVE: C1 + R+:3 / stripe R−:3; C3 + mini:C1 / stripe mini:C4.
Diode band marks CATHODE; here it goes toward +5V (R:I32).
Confirm buzzer polarity.
Identify actual MOSFET S/G/D and NPN C/B/E from the supplied parts; do not assume package lead order from a generic flat-face drawing.
ESP32-CAM pins go in and out straight, both ends evenly, at every programming cycle. A bent pin landing in the next strip shorts two pins.
Disconnect power before wiring changes, cable reconnection or programming cycles.
Stop and diagnose unexpected heat, repeated resets, brownouts or protection trips.

Design status: Preliminary design. The ESP32-CAM guide has had a generator connectivity check (16 wire nets, 105 occupied holes, 20 MM + 14 MF jumpers; no reused hole, no supply short, raw Echo on no GPIO) and a calculation desk review only. Physical bring-up has started (2026-11-29: board on Wi-Fi in the breadboard; buzzer stage built and sounding, see decision log; LCD stage built and showing text through the shifters, see LCD interface; ultrasonic stage built and measuring, see Echo protection). There is no integration test and no SPICE simulation. Do not claim it is fully functional, hardware-validated, medically validated or guaranteed damage-proof.

OPEN VALIDATION CHECKS

ESP32-CAM specific:
Delivered board is the AI-Thinker layout; printed labels and component-side-up orientation as on 7.7.
New board passes a flash check first: esptool flash-id --no-stub returns a real Manufacturer/Device ID and 4MB flash.
Whether pin 9 is GND or RESET on the delivered pair (strip stays empty either way).
Adapter MB:5V / MB:GND sockets are live with USB in and nothing stacked (≈5 V).
Real pin-row spacing (sets the gap) and which end of the PCB overhangs its pins.
Idle levels on GPIO2/12/13/14/15 with any onboard microSD pull-ups; GPIO12 ≈ 0 V right after power-up (measure free hole R:D6).
Supply headroom / brownout margin through the adapter and two jumpers.

Carried over:
Real breadboard rail splits and continuity.
Q1/Q2/Q3 actual lead order.
Buzzer rated current (review covers ≤ 30 mA). Type: active, identified by test on 2026-11-29; the spare unit is untested.
2N7000 level shifting at 3.3 V (main functional risk; threshold up to 3.0 V). The first I²C test passed on 2026-11-29 (see LCD interface); LOW levels and longer runs are still to check.
LCD backpack / HC-SR04 printed names.
Servo-cable conductor continuity.

DOCUMENT CONTENT Include:

Title and concise abstract.
Problem statement and motivation.
Objectives and measurable demonstration goals.
Scope and exclusions.
Overall concept and physical placement.
Hardware inventory with quantities and component functions.
System architecture and complete signal flow.
Preliminary pin, power and interface design.
Software responsibilities and processing sequence.
Calibration and feedback strategy.
Development stages and integration plan.
Test plan with proposed acceptance criteria clearly distinguished from results.
Risks and practical mitigations.
Expected deliverables.
Remaining engineering checks and references.

BUILD AND TEST STAGES Preserve this numbering when describing the hardware assembly: 7.1 Mount the ESP32-CAM across the two breadboards. 7.2 Establish power rails, adapter feed and decoupling. 7.3 Add LCD and I²C level shifters. 7.4 Add remote ultrasonic harness and Echo divider. 7.5 Add buzzer driver. 7.6 Review the completed assembly. 7.7 Check endpoint references. 7.8 Check component polarity and actual terminal identification. 7.9 Perform staged first-power and integration checks (gates 1–8).

Test the board/camera alone (stacked on the adapter: enumerate, upload, stream) before connecting peripherals. Develop and test laptop pose processing in parallel with camera work. Add and verify peripherals individually before combined testing.

If detailed assembly diagrams are included:

Use numbered breadboard rows and columns.
Give GPIO numbers, physical header positions and wire endpoints separately.
Include polarities beside relevant connections.
Make power rails and rail breaks prominent.
Keep stage-specific wiring uncluttered.
Quote CW/CM endpoints exactly from the ESP32-CAM guide; do not invent or re-derive endpoints.
A concept image is not a wiring reference.

CONCEPT IMAGE REQUIREMENTS Show:

One seated person at a desk facing a laptop.
Side-positioned camera/main exposed breadboard assembly.
Two main breadboards secured to one base with the small ESP32-CAM bridging them, camera facing up/out from the module, aimed by orienting the base.
OV2640 attached through its actual module connection.
The ESP32-CAM-MB adapter beside the boards with its USB cable.
LCD facing the user and buzzer beside the main hardware.
Remote HC-SR04 on its holder/mini breadboard near the desk front.
Ultrasonic transducers clearly pointing toward the torso.
A cable harness from the remote sensor to the main assembly.
A wireless link to the laptop.
Laptop screen suggesting pose-landmark processing.
Simple numbered labels and a readable legend.
No enclosure, body-worn MPU, second controller, USB webcam or speech speaker.

Label it: "Proposed exposed-hardware prototype — illustrative layout, not a wiring diagram."

RISKS TO ADDRESS For each, give a realistic mitigation:

Low light, motion blur and JPEG artifacts.
Occluded landmarks and camera misalignment.
Wi-Fi delay, loss and stale data.
Ultrasonic reflections from arms, clothing or desk objects.
Loose breadboard connections and transport damage; pin wear and bent pins from repeated programming cycles.
Supply droop, USB inrush, Wi-Fi current peaks and brownout resets.
Strapping-pin conflicts (GPIO2, 12, 15) and microSD-line side effects (GPIO13, 14).
No USB serial in the breadboard state (debugging only over Wi-Fi or stacked).
Unconfirmed board labels/orientation, transistor lead order and buzzer rating.
Uncertain 2N7000 operation at 3.3V.
False posture alerts and inappropriate universal thresholds.
Limited inference about actual spine curvature.
Camera privacy: prefer local processing, no recording by default, and informed participation.

STYLE AND EVIDENCE

Write clear, concise university-level engineering English.
Use tables for the BOM, interfaces, risks and test plan.
Keep the proposal approachable while making the preliminary design technically credible.
Separate confirmed decisions, proposed settings and unresolved validation checks.
Do not fabricate measurements, prices or citations.
Prefer manufacturer documentation for technical claims.
Use placeholders only for missing administrative details.
Check that the image, BOM and technical text describe the same hardware.
If generating PDFs, render and inspect every page for clipping, unreadable labels, excessive density and inconsistent layout.

REFERENCE STARTING POINTS Verify these as needed; do not imply they prove the actual received board variant:

AI-Thinker ESP32-CAM datasheet (pin description): cdn.shopify.com/s/files/1/1509/1638/files/ESP32-Cam_datasheet.pdf
JLCPCB ESP32-CAM guide (free GPIOs, GPIO4 LED, GPIO16 PSRAM, GPIO0 XCLK, 5 V supply, brownout): https://jlcpcb.com/blog/esp32-cam-guide
esp32.com forum, ESP32-CAM-MB reset via the GND pin: esp32.com/viewtopic.php?p=69349
Espressif camera driver: https://github.com/espressif/esp32-camera
ESP32 datasheet (strapping pins): https://www.espressif.com/sites/default/files/documentation/esp32_datasheet_en.pdf
MediaPipe Pose Landmarker: https://developers.google.com/edge/mediapipe/solutions/vision/pose_landmarker
HC-SR04 reference: https://cdn.sparkfun.com/datasheets/Sensors/Proximity/HCSR04.pdf
Bidirectional I²C level shifting: https://assets.nexperia.com/documents/application-note/AN10441.pdf
2N7000 reference: https://www.onsemi.com/download/data-sheet/pdf/2n7000-d.pdf
PCF8574 reference: https://www.ti.com/lit/ds/symlink/pcf8574.pdf

ESP32-CAM WIRING GUIDE SUMMARY (details and exact holes are in the PDF)

Page "Read first": what changed against the old guide, why these pins, programming cycle, unverified items.
Page 7.1: ESP32-CAM component side up at L:J1–J8 / R:A1–A8; inner rail pairs removed; L:J9–J16 and R:A9–A16 kept empty; L:F5 is a GND meter probe only.
Page 7.2: CW01 L:F8→L+:7 · CW02 R+:7→R:E8 · CW03 R:D7→R−:5 · CW04 MB:5V→R+:1 · CW05 MB:GND→R−:1 · CW06 L+:25→L+:26 · CW07 R+:25→R+:26 · C1 470µF R+:3/R−:3 · C2 100nF R+:4/R−:4.
Page 7.3: CW08 R:E5→L:E26 · CW09 R:E3→L:E33 (both routed below row 21, never over the module) · CW10 L:A27→L+:23 · CW11 L:A34→L+:29 · CW12 L:A31→R+:21 · CM01 LCD:GND→R−:22 · CM02 LCD:VCC→R+:28 · CM03 LCD:SDA→L:E28 · CM04 LCD:SCL→L:E35 · Q1/Q2, R1–R4 as in the shifter block.
Page 7.4: CW13 R:E2→XA3 · CW14 R+:9→XA1 · CW15 R−:8→XA2 · CW16 R:J10→XB1 (raw Echo) · CW17 R:E4→R:F16 · R5–R9 divider on the right board F–J rows 10–22 · remote end CM05 HC:VCC→mini:B1, CM06 HC:GND→mini:B4, CM07 HC:TRIG→mini:B7, CM08 HC:ECHO→mini:B10, CM09 A1male→mini:A1, CM10 A2male→mini:A4, CM11 A3male→mini:A7, CM12 B1male→mini:A10, C3, C4.
Page 7.5: CW18 R:E6→R:H26 · CW19 R:G31→R−:24 · CW20 R:F32→R+:27 · CM13 BZ1:−→R:J29 · CM14 BZ1:+→R:J32 · R10, R11, Q3, D1 (band R:I32 = +5V).
Page 7.6: completed overview. Page 7.7: master endpoint list. Page 7.8: polarity and terminal identification. Page 7.9: first-power gates 1–8.
Jumper totals: 20 male–male (CW01–CW20), 14 male–female (CM01–CM14).
Guide status: generator connectivity check + calculation desk review only; no hardware tested; no no-damage guarantee. The "NOT approved" banner is superseded by the 2026-11-26 decision.
