# Tech Rumble 2 — Phase 1 Implementation Plan (Completed — Encoder-Free v1.1)

> **Status:** 100% Implemented & Verified across all 6 flat `.ino` tabs inside `TechRumbleRobot/` (zero `.h`/`.cpp` files; zero wheel encoders).

---

## Step 1 — Flat Sketch Core & Isolated Hardware Layer (`TechRumbleRobot.ino`, `hardware.ino`)
- Boot into `MODE_IDLE_SAFE` (prevents Rule 5 false starts); `PS4Controller` (`aed3`) DualShock 4 Bluetooth connection & disconnect fail-safe (immediately stops motors while holding servo/gripper torque).
- Rule 4 compliant mode switcher (`Share` emergency abort, `Options + D-Pad` hold-to-confirm mode switches, `L3`/`R3` mirrored `LANE_A`/`LANE_B` & `STAGE_GROUP`/`STAGE_KNOCKOUT` toggles; PS4 drive inputs locked out in autonomous modes).
- All GPIO, Core `2.0.17` LEDC timers (HS Timer 0: 1 kHz 8-bit motors; HS Timers 1–2: 50 Hz 16-bit servos), `<= 50 cm` hard arm height limits, 5 named poses, Grip-Lock microswitch protection, **3 independent HC-SR04 ultrasonic TRIG/ECHO `IRAM_ATTR` channels (`UC1: 32/33`, `UC2: 23/36`, `UC3: 21/22` per `PinOuts 2.jpg`)**, ADC1 TCRT5000 IR array (`IR1: 39`, `IR2: 34`, `IR3: 35` per `PinOuts.jpg`), Status LED (`2`), and non-blocking Serial bench-test menu isolated inside `hardware.ino`.

## Step 2 — Manual PS4 Drive & 4-DOF Robotic Arm Control (`manual.ino`)
- Arcade drive (`LStickY` throttle + `RStickX` steering) with deadzone, expo blending, 3 speed gears (`L2` Precision for Loading Zone/Ramps ribs, Normal, `R2` Boost for serrated ramp), and `L3` active short-brake.
- Non-blocking incremental 4-DOF arm jogging (`D-Pad` Base/Shoulder ignored while `Options` held; vertical-dominant `RStickY` Elbow), face-button presets (`Cross`, `Square`, `Triangle`, `Circle`), `R1` gripper close with microswitch contact-clamp (protects Half-Metal MG996R gears), and guarded `L1 + Circle` Deposit release when Sudden Death Grip-Lock is armed.

## Step 3 — Autonomous 3-IR Line Follower (`line_follower.ino`)
- Non-blocking `50 Hz` weighted 3-IR PID controller (`LF_KP`, `LF_KI`, `LF_KD`) with anti-windup, D-kick suppression, curve slowdown, and Sudden Death load-safe speed/slew caps.
- Encoder-free arena feature handling: `LF_START_IGNORE_MS` (`900 ms`) start-bar clearance, timed `LF_GAP_BRIDGE_MAX_MS` (`380 ms`) straight bridge across the `5 cm` line gap, `lastLineDir` pivot recovery for `90°`/`45°` corners, `1800 ms` Ring-Out lost-line brake fail-safe, and debounced `24 cm` End-Bar stop (Group 2-way stop vs Knockout `550 ms` CMZ pull-in).

## Step 4 — Autonomous Ultrasonic Maze Solver with NVS Learn & Replay (`maze.ino`)
- Non-blocking 5-state machine (`ADVANCE`, `PULLIN`, `SETTLE`, `DECIDE`, `TURN`) using the 3 independent HC-SR04 ultrasonics (zero crosstalk!) for dual-wall / single-wall P-centering inside `35 cm` corridors, front-wall deceleration (`26 cm → 14 cm`), timed junction pull-in (`340 ms`), and bench-calibrated timed `90°` (`460 ms`) / `180°` (`900 ms`) turns.
- Mirrored `LANE_A` (Left-Hand) / `LANE_B` (Right-Hand) wall-following exploration with iterative dead-end path simplification (`LBR→B`, `LBS→R`, `RBL→B`, `SBL→R`, `SBS→B`, `LBL→S` + mirrored Right-Hand triplets) persisted to ESP32 `Preferences` NVS (`tr2_maze`: `"path_a"` / `"path_b"`) for automatic Replay runs with live wall-mismatch fallback and front-ultrasonic anti-stuck watchdog.

## Step 5 — Autonomous Sumo Combat Mode (`sumo.ino`) & Full 6-Tab Audit
- Non-blocking `5000 ms` start countdown + automatic arm stow/tuck (`POSE_COMBAT_TUCK` if carrying load, `POSE_HOME_STOW` if empty).
- Highest-priority 3-IR dohyo ring-edge avoidance (preempts Search/Align/Attack with `60 ms` brake → `320 ms` reverse → `380 ms` pivot away from edge) + 3-ultrasonic Search / Align / Full Ram state machine.
- Full 6-tab invariant audit, `-Wall -Wextra -Werror` compile check, and automated Maze + Sumo runtime unit tests.
