Posture Monitor — Confirmed Project Context

Reference file for the Claude Project. Everything below is the agreed design baseline. Proposed software settings are NOT built or tested. No physical test results exist yet. The locked breadboard endpoints live in Posture-Monitor-Wiring-Guide-7.1-7.9.pdf.

PROJECT SUMMARY A camera beside a seated person sends video wirelessly to a laptop. The laptop runs a skeletal pose-landmark model, estimates neck and trunk inclination, combines these measurements with an ultrasonic measurement of the gap in front of the person, and sends feedback to the hardware. A character LCD displays measurements and correction advice, while a buzzer provides a simple audible alert.

This is a budget-conscious university IoT demonstration, not a medical device or a finished commercial product.

CONFIRMED SCOPE AND CONSTRAINTS

Location: Egypt.
Original hardware budget target: approximately EGP 1,500, excluding the existing laptop.
Selected purchasing storefront: Makers Electronics, Egypt.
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

One selected 40-pin ESP32-WROVER-E development board supplied with an OV2640 camera and onboard CH340 Micro-USB programming interface.
This is NOT the small AI-Thinker ESP32-CAM and NOT an ESP32-S3.
The reference header arrangement is the Freenove-compatible WROVER board revision 1.6, subject to checking the exact delivered board.
No separate ESP32-CAM-MB or USB-to-UART adapter is required for the selected board.
The OV2640 connects through the board’s camera connector/flex arrangement, rather than loose breadboard camera signals.

Peripherals:

One LCD1602 / 16×2 monochrome character LCD with I²C backpack.
One HC-SR04 ultrasonic sensor with holder.
One nominal 5V, two-pin, 12mm magnetic buzzer.
The buzzer’s active/passive type and rated current remain to be confirmed.

PHYSICAL ARRANGEMENT

The camera must view the seated person from the side, with the ear, shoulder and hip visible.
The main electronics sit beside the person on a rigid nonconductive base.
Two 830-point breadboards are secured to that same base.
Remove only the adjacent INNER detachable power-rail pair from each breadboard. Retain the OUTER power rails.
The ESP32 bridges the gap between the two breadboards.
Align numbered row 1 and adjust the separation to the actual ESP32 header spacing; do not invent a gap dimension or force the pins.
Existing assembly references place the ESP32’s left header in L:J1–J20 and right header in R:A1–A20.
Earlier guessed C1/H1 mounting positions are superseded.
The LCD and buzzer remain with the main assembly. Angle the LCD so the seated person can read it.
Only the HC-SR04 and its small remote breadboard sit near the desk/monitor front, with the transducers facing the person’s torso.
Two approximately 100cm servo extension cables link the remote sensor assembly to the main assembly.
The sensor’s position resolves the conflict between the camera’s side view and the ultrasonic sensor’s front-facing measurement.
Do not depict the camera on an invented long extension cable. Raise or orient the complete main assembly as needed within the supplied camera connection’s reach.
Secure the boards, sensor holder and cable joints, and provide strain relief.
The complete base should be transportable as one assembly, with the remote sensor packed alongside it. Disconnect power before moving it.

REMOTE CABLE DETAILS

Each servo extension has three conductors and fused three-position male/female housings.
These housings do NOT plug directly onto the HC-SR04’s four-pin header.
Use individual jumper connections and the remote mini breadboard.
Cable A carries 5V, ground and Trigger.
One conductor of cable B carries Echo.
Insulate the two unused cable-B conductors individually.
Identify corresponding cable conductors by continuity; do not assume wire colors or a universal connector order.
The two cables provide the required four signal/power conductors over the approximately 1m separation; they are not automatically a 2m cable run.

COMPLETE AGREED PROCUREMENT INVENTORY Show purchased quantities and distinguish installed parts from spares.

| Item | Quantity obtained | Purpose / use |
|---|---|---|
| ESP32-WROVER-E board with OV2640 and onboard CH340 | 1 | Camera transport and peripheral control |
| LCD1602 with I²C backpack | 1 | Measurements and short correction messages |
| HC-SR04 ultrasonic sensor | 1 | Front gap measurement |
| HC-SR04 holder | 1 | Sensor positioning |
| 2N7000 MOSFET | 3 | Two used for I²C level shifting; one spare |
| 2N2222 NPN transistor | 2 | One buzzer driver; one spare |
| Nominal 5V 12mm two-pin magnetic buzzer | 2 | One installed; one spare |
| 1N4007 diode | 2 | One buzzer flyback diode; one spare |
| 10kΩ, ¼W resistor | 10 | All used: pull-ups, Echo divider and buzzer pull-down |
| 330Ω, ¼W resistor | 10 | One buzzer base resistor; nine spares |
| 470µF, 10V electrolytic capacitor | 1 | Main 5V decoupling |
| 10µF, 50V electrolytic capacitor | 1 | Remote sensor decoupling |
| 100nF ceramic capacitor | 2 | Main and remote supply decoupling |
| 830-point breadboard | 2 | Main assembly |
| 170-point mini breadboard | 1 | Remote sensor connections |
| Approximately 100cm three-conductor male/female servo extension | 2 | Remote sensor harness |
| Male–male jumper wire | 20 | Main wiring; planned use is all 20 |
| Male–female jumper wire | 20 | Planned use is 14; six spare |
| Female–female jumper wire | 20 | Contingency extras; not required by the main circuit |
| Micro-USB DATA cable, previously listed as K-150 | 1 | Programming and power |
| Regulated 5V USB charger, previously listed as SUPER | 1 | Standalone power |
| Cable-tie pack | 1 | Securing and strain relief |
| Screwdriver | 1 | Assembly support |

Additional support:

A rigid nonconductive base and the breadboards’ existing adhesive pads.
Existing suitable mounting/support materials; do not invent a new custom enclosure.
Borrow a university-lab multimeter and obtain technician assistance/current limiting for first-power checks rather than adding a bench supply to the shopping list.
Ask the supplier to fit the ESP32 headers, LCD backpack/header and HC-SR04 header as necessary, and identify the supplied transistor terminals.

Do not give an unsupported current BOM total. If prices are needed, verify them and identify their source/date; otherwise show quantities and functions without prices. Keep procurement availability out of the documents.

SYSTEM OPERATION Describe this complete signal flow:

The ESP32 acquires camera frames.
Compressed video reaches the laptop over local Wi-Fi.
The ESP32 measures ultrasonic distance and sends valid readings to the laptop.
The laptop detects pose landmarks and calculates neck/trunk inclination.
The laptop combines pose and distance information using calibrated rules.
The laptop returns measurements, a posture/advice code and an alert request.
The ESP32 updates the LCD and activates a short, bounded buzzer alert.
Missing, stale or low-confidence data produces an unavailable/unknown state rather than a confident posture judgment.

The laptop is the edge-processing device. The ESP32 performs no AI inference.

COMMUNICATION AND SOFTWARE These implementation details are proposed, not already built or tested:

Local Wi-Fi using a router or laptop hotspot.
HTTP MJPEG/JPEG video streaming is a reasonable initial approach.
Lightweight HTTP/JSON telemetry and result exchange is a reasonable initial approach.
No cloud service or MQTT broker is necessary for the basic demonstration.
ESP32 firmware may use Arduino/C++.
Laptop software may use Python, OpenCV and MediaPipe Pose or a comparable pose-landmark model.
Develop the laptop pose pipeline alongside early camera testing, using the actual stream as soon as possible.
Begin with VGA 640×480 JPEG and evaluate usable frame rate, image quality and latency.
Do not guarantee a frame rate, bandwidth, latency or recognition accuracy before measurement.
Describe JPEG’s bandwidth benefit and its possible compression/latency trade-offs.
Any numeric thresholds, smoothing windows, update rates or alert delays must be explicitly labelled proposed starting values requiring calibration.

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

PRELIMINARY ELECTRICAL DESIGN Planned peripheral GPIO allocation:

LCD SDA: GPIO13.
LCD SCL: GPIO14.
Ultrasonic Trigger: GPIO32.
Ultrasonic divided Echo input: GPIO33.
Buzzer driver: GPIO2.

Camera reference allocation:

Eight data signals: GPIO4, 5, 18, 19, 36, 39, 34, 35.
XCLK: GPIO21.
PCLK: GPIO22.
VSYNC: GPIO25.
HREF: GPIO23.
SCCB control: GPIO26 and GPIO27.
This is 14 camera signals plus five peripheral signals.
Verify the actual board/camera mapping before implementation.
Do not confuse the 40 header positions with 40 freely usable GPIOs.
Preserve flash/PSRAM and programming connections.
GPIO2 is boot-strapping/onboard-LED sensitive.
Explicitly configure I²C pins 13/14; default GPIO21/22 conflict with this camera mapping.
Passive-buzzer PWM must not change the camera XCLK timer/channel.

Power:

Use one regulated 5V source through Micro-USB at a time.
Verify the board’s 5V header is supplied from USB.
Do not power USB and inject a second supply into the rails simultaneously.
Keep 3.3V and 5V rails distinct with common ground.
In the existing layout, left positive rail is 3.3V and right positive rail is 5V.
Only the upper halves of the negative rails are used as common ground; lower negative halves remain unused.
Positive rail breaks are bridged. Actual breadboard rail continuity must be checked.

Echo protection:

Never connect raw 5V Echo directly to the ESP32.
Use two 10kΩ resistors in series as the upper 20kΩ leg.
Use three 10kΩ resistors in series as the lower 30kΩ leg.
Nominal 5V Echo becomes 3.0V at the junction.
Verify actual output levels, divider continuity and sensor response to a 3.3V Trigger.

LCD interface:

Two 2N7000 MOSFET channels provide bidirectional I²C level shifting.
Four 10kΩ resistors provide pull-ups on the 3.3V and 5V sides.
IMPORTANT unresolved issue: generic 2N7000 operation at 3.3V is not guaranteed by the referenced specifications.
Treat successful bidirectional LOW transfer and actual I²C communication as validation gates.
Start testing at 100kHz.
Do not bypass failed shifters or silently claim this uncertainty is resolved.
If a different translator proves necessary, flag it as a conditional change requiring approval rather than pretending it is already in the inventory.

Buzzer:

One 2N2222 provides a low-side switch.
330Ω resistor from GPIO2 to base.
10kΩ resistor from base to ground.
Emitter to ground; collector to buzzer negative; buzzer positive to 5V.
1N4007 across the buzzer: unbanded anode toward collector/buzzer negative; banded cathode toward +5V.
Initialize GPIO2 LOW.
Confirm active/passive type and rated current before choosing the drive waveform.
Existing conditional driver review is scoped to a small sounder rated at most 30mA; do not assume that rating has been confirmed.

POLARITY AND SAFETY

Resistors and ceramic capacitors are nonpolar.
Electrolytic capacitor body stripe marks NEGATIVE.
Diode band marks CATHODE; here it goes toward +5V.
Confirm buzzer polarity.
Identify actual MOSFET S/G/D and NPN C/B/E from the supplied parts; do not assume package lead order from a generic flat-face drawing.
C1 470µF and C3 10µF connect across 5V and ground; their negative terminals go to ground.
Main and remote 100nF capacitors also connect across their local 5V and ground.
A 470µF capacitor can increase USB startup inrush.
Disconnect power before wiring changes.
Stop and diagnose unexpected heat, repeated resets or protection trips.

Design status: This is a preliminary design with a conditional desk review. No physical test results have been supplied. Do not claim it is fully functional, hardware-validated, medically validated or guaranteed damage-proof.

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

BUILD AND TEST STAGES Preserve this numbering when describing the hardware assembly: 7.1 Mount the ESP32 across the two breadboards. 7.2 Establish power rails and decoupling. 7.3 Add LCD and I²C level shifters. 7.4 Add remote ultrasonic harness and Echo divider. 7.5 Add buzzer driver. 7.6 Review the completed assembly. 7.7 Check endpoint references. 7.8 Check component polarity and actual terminal identification. 7.9 Perform staged first-power and integration checks.

Test the board/camera alone before connecting peripherals. Develop and test laptop pose processing in parallel with camera work. Add and verify peripherals individually before combined testing.

If detailed assembly diagrams are included:

Use numbered breadboard rows and columns.
Give GPIO numbers, physical header positions and wire endpoints separately.
Include polarities beside relevant connections.
Make power rails and rail breaks prominent.
Keep stage-specific wiring uncluttered.
Do not invent exact breadboard endpoints if the existing wiring guide has not been supplied.
A concept image is not a wiring reference.

CONCEPT IMAGE REQUIREMENTS Show:

One seated person at a desk facing a laptop.
Side-positioned camera/main exposed breadboard assembly.
Two main breadboards secured to one base with ESP32 bridging them.
OV2640 attached through its actual board connection.
LCD facing the user and buzzer beside the main hardware.
Remote HC-SR04 on its holder/mini breadboard near the desk front.
Ultrasonic transducers clearly pointing toward the torso.
A cable harness from the remote sensor to the main assembly.
A wireless link to the laptop.
Laptop screen suggesting pose-landmark processing.
Simple numbered labels and a readable legend.
No enclosure, body-worn MPU, second controller, USB webcam or speech speaker.

Label it: “Proposed exposed-hardware prototype — illustrative layout, not a wiring diagram.”

RISKS TO ADDRESS For each, give a realistic mitigation:

Low light, motion blur and JPEG artifacts.
Occluded landmarks and camera misalignment.
Wi-Fi delay, loss and stale data.
Ultrasonic reflections from arms, clothing or desk objects.
Loose breadboard connections and transport damage.
Supply droop, USB inrush and resets.
Unconfirmed board revision, transistor lead order and buzzer rating.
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

Selected board: https://makerselectronics.com/product/esp32-wrover-e-board-ov2640-camera/
Freenove WROVER reference: https://github.com/Freenove/Freenove_ESP32_WROVER_Board
Espressif camera driver: https://github.com/espressif/esp32-camera
ESP32 datasheet: https://www.espressif.com/sites/default/files/documentation/esp32_datasheet_en.pdf
MediaPipe Pose Landmarker: https://developers.google.com/edge/mediapipe/solutions/vision/pose_landmarker
HC-SR04 reference: https://cdn.sparkfun.com/datasheets/Sensors/Proximity/HCSR04.pdf
Bidirectional I²C level shifting: https://assets.nexperia.com/documents/application-note/AN10441.pdf
2N7000 reference: https://www.onsemi.com/download/data-sheet/pdf/2n7000-d.pdf
PCF8574 reference: https://www.ti.com/lit/ds/symlink/pcf8574.pdf

WIRING GUIDE SUMMARY (details and exact holes are in the PDF)

Page 7.1: ESP32 mounted L:J1–J20 / R:A1–A20; inner rail pairs removed.
Page 7.2: W01–W06 rail feeds and 25→26 positive-rail bridges; C1 470µF at R+:3/R−:3, C2 100nF at R+:4/R−:4. L+ = 3.3V, R+ = 5V; negative rails holes 26–50 floating, do not use.
Page 7.3: LCD + Q1/Q2 2N7000 shifters, R1–R4, W07–W11, M01–M04. SDA GPIO13, SCL GPIO14.
Page 7.4: Remote harness (cables A/B, XA1–XA3, XB1), Echo divider R5–R9 (20kΩ upper / 30kΩ lower, protected junction L:C9/D9/E9), W12–W17, remote mini-board M05–M12, C3/C4.
Page 7.5: Buzzer driver Q3 2N2222, R10 330Ω, R11 10kΩ, D1 1N4007 (band at R:I32 = +5V), BZ1, W18–W20, M13–M14.
Page 7.6: Completed overview. Page 7.7: master endpoint list. Page 7.8: polarity and terminal identification. Page 7.9: first-power gates 1–8.
Jumper totals: 20 male–male (W01–W20), 14 male–female (M01–M14).
Guide status: conditional connectivity/calculation desk review only; parts not yet arrived; no hardware tested; no no-damage guarantee.
