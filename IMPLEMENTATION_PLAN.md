# Tech Rumble 2 — Step-by-Step Firmware Plan (`BAWADAAK/`)

We are building and hardware-verifying the robot firmware **step-by-step from zero** inside `/home/goodkid/Desktop/Tech Rumble/BAWADAAK/` (`BAWADAAK.ino` + `hardware.ino`).

---

## Completed Steps

### Step 1 — PS4 DualShock 4 Pure Digital Car Movement (Done & Verified)
- Connect Sony PS4 DualShock 4 via `PS4Controller` (`aed3`, Host MAC `f4:c8:8a:4a:b6:08`) with instant motor-stop fail-safe on disconnect.
- Pure digital `HIGH`/`LOW` motor control on the 8 direction pins (`FL: 27/26`, `FR: 14/12`, `RL: 4/2`, `RR: 16/17` — no PWM).
- 8-direction Arcade 2-Stick driving (`LStickY` forward/reverse, `RStickX` spot turns & smooth arc turns, `L3` active short-brake, `Share` Safe Pause toggle with Green/Blue DualShock 4 lightbar).
- Serial `'m'` 4-wheel sequential forward test (`FL → FR → RL → RR`).

### Step 2 — 3× HC-SR04 Ultrasonic Sensors (Done & Verified)
- Non-blocking `IRAM_ATTR` `CHANGE` echo interrupts + 3-phase sequential `25 ms` triggering + 3-sample median filter in `hardware.ino`.
- Live bench-verified sensor pinout: **Front = `21/22`**, **Left = `32/33`**, **Right = `23/36`**.
- Serial `'u'` 5 Hz live ultrasonic distance monitor (`Front / Left / Right cm`).

### Step 3 — 3× Digital IR Line Sensors (Done)
- Non-blocking `200 Hz` `digitalRead` (`HIGH`/`LOW`) on **Left = `39`**, **Center = `34`**, **Right = `35`**.
- Serial `'r'` 5 Hz live Digital IR monitor (`0/1` + `BLK/WHT` + 3-bit mask) and `'p'` polarity toggle.

### Step 4 — High-Speed Ultrasonic + MPU-6050 Autonomous Mode (Done — Ready for Bench Test)
- Raw `<Wire.h>` `MPU-6050` (`0x68`/`0x69`) on `SDA = 18`, `SCL = 19` (`100 Hz` yaw integration + stationary boot calibration).
- [ultrasonic_auto.ino](file:///home/goodkid/Desktop/Tech%20Rumble/BAWADAAK/ultrasonic_auto.ino): Full-speed reactive navigation with fast corridor Arc-Nudge centering, `85 ms` short-brake at front wall, `Left vs Right` comparison, and closed-loop MPU-6050 `90°` & `180°` dead-end turns.
- **`Triangle`** button set as main **Manual ↔ Autonomous** toggle (Rule 4 PS4 stick lockout enforced in Autonomous mode).

### Step 5 — Pure Digital 3-IR Autonomous Line Follower (Done — Ready for Bench Test)
- [line_follower.ino](file:///home/goodkid/Desktop/Tech%20Rumble/BAWADAAK/line_follower.ino): Digital 3-IR state machine (`39, 34, 35`) handling `800 ms` start-bar pass-through, `110`/`011` arc curves, `100`/`001` sharp `90°`/`45°` corners, `450 ms` straight `5 cm` gap bridge, `2.2 s` Ring-Out stop fail-safe, and debounced `111` End-Bar brake & stop.
- **`Square`** button set as **IR Line Follower (Yellow LED) ↔ Manual (Green LED)** toggle alongside **`Triangle`** (**Ultrasonic Auto Purple LED**).

---

## Next Step (Prepared & On Hold Pending IR Approval)

### Step 6 — PCA9685 (`0x40` on `18/19`) 6-Servo Robotic Arm & Gripper (`#define ENABLE_ROBOT_ARM 0`)
- Converted from `Arduino_robot_arm_bluetooth.ino` to ESP32 inside [robot_arm.ino](file:///home/goodkid/Desktop/Tech%20Rumble/BAWADAAK/robot_arm.ino) and [hardware.ino](file:///home/goodkid/Desktop/Tech%20Rumble/BAWADAAK/hardware.ino):
  - Raw `<Wire.h>` PCA9685 driver at `0x40`, **`60 Hz`** (`prescale = 101`), exact 6 channels **`{ 0, 4, 8, 9, 10, 11 }`**, `150..600` tick mapping (`375` = `90°` middle).
  - Removed AVR `<SoftwareSerial.h>` (`BTSerial(10, 11)`), `<Adafruit_PWMServoDriver.h>`, and all blocking `delay(10)` / `delay(1000)` calls.
  - Added 100% non-blocking `10 ms` smooth servo stepping, 10-pose Save/Play/Loop (`S`, `P`, `St`, `R`, `LoopON`, `LoopOFF`), Serial `<1..6>,<0..180>` test commands, PS4 manual 6-servo jogging, Rule 2 per-servo tick limits, and Rule 3 Sudden Death Grip-Lock (`Touchpad` toggle + `L1 + Circle` 300 ms guarded release).
- Currently **ON HOLD (`#define ENABLE_ROBOT_ARM 0` in `BAWADAAK.ino`)** so IR Line Follower (`Square`) is tested and approved first, then flipped to `1` last.
