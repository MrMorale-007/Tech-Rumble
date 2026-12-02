# Tech Rumble 2 — Phase 1 Implementation Plan (Completed — v2.0 Full PCB)

> **Status:** 100% Implemented & Verified across all 6 flat `.ino` tabs inside `TechRumbleRobot/` (zero `.h`/`.cpp` files; locked 100% to [Full PinOut Scheme.png](file:///home/goodkid/Desktop/Tech%20Rumble/Full%20PinOut%20Scheme.png)).

---

## Step 1 — Flat Sketch Core & Isolated Hardware Layer (`TechRumbleRobot.ino`, `hardware.ino`)
- Boot into `MODE_IDLE_SAFE` (prevents Rule 5 false starts); `ps5-esp32` (`rodneybakiskan`, `<ps5Controller.h>`) DualSense Bluetooth connection & disconnect fail-safe (stops motors while preserving full PCA9685 servo holding torque).
- Rule 4 compliant mode switcher (`Create/Share` abort, `Options + D-Pad` hold-to-confirm mode switches, `L3`/`R3` mirrored `LANE_A`/`LANE_B` & `STAGE_GROUP`/`STAGE_KNOCKOUT` toggles; PS5 drive inputs locked out in autonomous modes).
- **2× TB6612FNG (`U4` Front FL/FR, `U5` Rear RL/RR):** 4 independent Core `2.0.17` LEDC PWM channels (`20 kHz` 8-bit silent MOSFET PWM: `25/27/26`, `13/14/12`, `15/4/2`, `5/16/17`), per-wheel invert flags, active short-brake, and 4-wheel sequential `'m'` bench test.
- **Shared Custom I2C Bus (`SDA=IO18, SCL=IO19`, `400 kHz`, `5 ms` timeout, zero extra libraries):**
  - **`PCA9685` (`0x40`, `J1`):** Raw `<Wire.h>` 12-bit 50 Hz driver for 4× MG996R servos (`Ch 0..3`) with `<= 50 cm` height limits, 5 named poses, smooth 20 ms interpolation, and software Sudden Death Grip-Lock.
  - **`MPU-6050` (`0x68`, `J2`):** Raw `<Wire.h>` `100 Hz` IMU driver (`44 Hz` DLPF, non-blocking `1.2 s` stationary gyro-Z bias calibration at boot, yaw/pitch/roll/accel telemetry, automatic timed fallback if disconnected).
- **Sensors:** 3 independent HC-SR04 ultrasonic `IRAM_ATTR` channels (`UC1: 32/33`, `UC2: 23/36`, `UC3: 21/22` with `1k/2k` dividers) + 3× ADC1 TCRT5000 IR sensors (`IR1: 39`, `IR2: 34`, `IR3: 35`). `HAS_GRIP_SWITCH=0` & `HAS_STATUS_LED=0` protect `GPIO 4` & `GPIO 2` (`U5 Motor2A`); DualSense lightbar / Serial provides live status feedback.

## Step 2 — Manual PS5 Drive & 4-DOF Robotic Arm Control (`manual.ino`)
- Arcade drive (`LStickY` throttle + `RStickX` steering) with deadzone, expo blending, 3 speed gears (`L2` Precision for Loading Zone/Ramps ribs, Normal, `R2` Boost for serrated ramp), and `L3` active TB6612FNG short-brake.
- Non-blocking incremental 4-DOF arm jogging via `PCA9685` (`D-Pad` Base/Shoulder ignored while `Options` held; vertical-dominant `RStickY` Elbow), face-button presets (`Cross`, `Square`, `Triangle` auto-arms Grip-Lock when jaws closed, `Circle`), `R1` smooth gripper close, `Touchpad` Grip-Lock toggle, and guarded `L1 + Circle (300 ms)` Deposit release.

## Step 3 — Autonomous 3-IR Line Follower (`line_follower.ino`)
- Non-blocking `50 Hz` weighted 3-IR PID controller with anti-windup, D-kick suppression, curve slowdown, and Sudden Death speed/slew caps.
- Arena feature handling: `900 ms` start-bar clearance, **MPU-6050 yaw heading-held** `380 ms` straight bridge across the `5 cm` line gap (`LF_GAP_YAW_KP`), `lastLineDir` pivot recovery for `90°`/`45°` corners, `1800 ms` Ring-Out lost-line brake fail-safe, and debounced `24 cm` End-Bar stop (Group stop vs Knockout `550 ms` CMZ pull-in).

## Step 4 — Autonomous Ultrasonic + MPU-6050 Maze Solver with NVS Learn & Replay (`maze.ino`)
- Non-blocking 5-state machine (`ADVANCE`, `PULLIN`, `SETTLE`, `DECIDE`, `TURN`) combining 3 independent HC-SR04 ultrasonics (wall-centering P-control in `35 cm` corridors) with **MPU-6050 straight heading hold** across open junctions and **closed-loop MPU-6050 yaw-gyro `90°` & `180°` turns** (`±2.5°` stop tolerance with smooth final-`28°` decel + automatic timed fallback if IMU offline).
- Mirrored `LANE_A` (Left-Hand) / `LANE_B` (Right-Hand) exploration with iterative dead-end path simplification persisted to ESP32 `Preferences` NVS (`tr2_maze`: `"path_a"` / `"path_b"`) for automatic Replay runs with live wall-mismatch fallback and front-US anti-stuck watchdog.

## Step 5 — Autonomous Sumo Combat Mode (`sumo.ino`) & Full 6-Tab Audit
- Non-blocking `5000 ms` start countdown + automatic arm stow/tuck (`POSE_COMBAT_TUCK` if locked, `POSE_HOME_STOW` if empty).
- Highest-priority 3-IR dohyo ring-edge avoidance (`60 ms` brake → `320 ms` reverse → **closed-loop MPU-6050 `155°` pivot** with timed fallback) + 3-ultrasonic Search / Align / Full Ram state machine.
- Full 6-tab invariant audit, 23-pin PCB match check, `-Wall -Wextra -Werror` compile check, and automated runtime unit tests (PCA9685, MPU-6050, TB6612FNG, Line Follower, Maze, Sumo).
