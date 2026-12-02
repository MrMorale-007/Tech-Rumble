# Tech Rumble 2 — Project Status Tracker

**Last Updated:** 2026-12-02  
**Current Phase:** Phase 1 — 100% FIRMWARE COMPLETE (v2.1 Full PCB + PS5 DualSense: 2× TB6612FNG, PCA9685, MPU-6050, 3× HC-SR04, 3× TCRT5000)  
**Git Branch:** `main` (tracking `origin/main` → `https://github.com/MrMorale-007/Tech-Rumble`)

---

## Completed Milestones

### Phase 0: Repo Setup, Audit & Workspace Scaffolding
- [x] **Git & Remote Sync:** Connected `origin` to `https://github.com/MrMorale-007/Tech-Rumble` (`main`), ignored heavy CAD `docs/` via `.gitignore`.
- [x] **Rulebook, Arena, CAD & BOM Audits:** Audited all 9 pages of `RULE BOOK .pdf`, 5 pages of `Tech Rumble Arena Guide.pdf`, CAD renders, and `Car Components.docx` → [RULES_CHECKLIST.md](file:///home/goodkid/Desktop/Tech%20Rumble/RULES_CHECKLIST.md), [CONTEXT.md](file:///home/goodkid/Desktop/Tech%20Rumble/CONTEXT.md), [.agents/rules/sync.md](file:///home/goodkid/Desktop/Tech%20Rumble/.agents/rules/sync.md).
- [x] **Arduino IDE ESP32 Setup & Board Manager URL (2026-12-01):** Added official Espressif Boards Manager URL (`https://espressif.github.io/arduino-esp32/package_esp32_index.json`) and Core `2.0.17` + `PS4Controller` (`aed3`) setup instructions to [README.md](file:///home/goodkid/Desktop/Tech%20Rumble/README.md) and [CONTEXT.md](file:///home/goodkid/Desktop/Tech%20Rumble/CONTEXT.md).

### Phase 1 (v2.0 Full PCB Sync — Locked to `Full PinOut Scheme.png`)
- [x] **Full PCB Hardware Upgrade (2026-12-01):** Rebuilt [hardware.ino](file:///home/goodkid/Desktop/Tech%20Rumble/TechRumbleRobot/hardware.ino) and synced all 6 `.ino` tabs + docs to [Full PinOut Scheme.png](file:///home/goodkid/Desktop/Tech%20Rumble/Full%20PinOut%20Scheme.png):
  - **2× TB6612FNG (`U4` Front, `U5` Rear):** 4 independent silent `20 kHz` Core `2.0.17` LEDC PWM channels (`U4 M1 FL`: `25/27/26`, `U4 M2 FR`: `13/14/12`, `U5 M3 RL`: `15/4/2`, `U5 M4 RR`: `5/16/17`), per-wheel invert flags, active short-brake, 4-wheel sequential `'m'` bench test.
  - **Shared Custom I2C Bus (`SDA=IO18, SCL=IO19`, `400 kHz`, `5 ms` timeout — zero extra libraries!):**
    - **`PCA9685` (`0x40`, `J1`):** Raw `<Wire.h>` 12-bit 50 Hz servo driver (`Ch 0..3` = Base, Shoulder, Elbow, Gripper) with smooth 20 ms interpolation, `<= 50 cm` height clamps, and software Sudden Death Grip-Lock.
    - **`MPU-6050` (`0x68`, `J2`):** Raw `<Wire.h>` `100 Hz` IMU driver (`44 Hz` DLPF, non-blocking stationary gyro-Z bias calibration at boot, yaw/pitch/roll/accel telemetry, automatic timed fallback if disconnected).
  - **3× HC-SR04 Ultrasonics:** `U9 UC1` Front (`32/33`), `U10 UC2` Left (`23/36`), `U11 UC3` Right (`21/22`), `1k/(1k+1k)` dividers, 3-phase sequential `IRAM_ATTR` ISRs.
  - **3× TCRT5000 IR Sensors:** `U6 IR1` Left (`39`), `U7 IR2` Center (`34`), `U8 IR3` Right (`35`), Bluetooth-safe ADC1.
  - **Protected `GPIO 2` & `GPIO 4`:** Set `HAS_STATUS_LED = 0` and `HAS_GRIP_SWITCH = 0` so `U5 Motor2A` pins are never touched by LED/switch logic; DualShock 4 RGB Lightbar shows live mode/lane status.
- [x] **Closed-Loop MPU-6050 Autonomous Upgrades:**
  - [line_follower.ino](file:///home/goodkid/Desktop/Tech%20Rumble/TechRumbleRobot/line_follower.ino): MPU-6050 yaw heading hold across the `5 cm` line gap (`LF_STATE_GAP_BRIDGE`).
  - [maze.ino](file:///home/goodkid/Desktop/Tech%20Rumble/TechRumbleRobot/maze.ino): Closed-loop MPU-6050 gyro `90°`/`180°` turns (`±2.5°` tolerance + smooth `28°` decel + automatic timed fallback) + gyro heading hold through open junctions.
  - [sumo.ino](file:///home/goodkid/Desktop/Tech%20Rumble/TechRumbleRobot/sumo.ino): Closed-loop MPU-6050 `155°` dohyo ring-edge escape pivot (with timed fallback).
  - [manual.ino](file:///home/goodkid/Desktop/Tech%20Rumble/TechRumbleRobot/manual.ino): Smooth PCA9685 4-DOF arm control + auto-armed Grip-Lock on `Triangle` (`POSE_CARRY_SAFE`) when jaws closed + `Touchpad` toggle + guarded `L1 + Circle` release.
- [x] **PS5 DualSense MAC & Library Verified (2026-12-02):** Confirmed `rodneybakiskan/ps5-esp32` installed in `~/Arduino/libraries/ps5Controller` (`ps5Controller.h` + `ps5_l2cap_connect()`), and set `PS5_MAC_ADDRESS = "90:b6:85:ed:eb:5c"` in [TechRumbleRobot.ino](file:///home/goodkid/Desktop/Tech%20Rumble/TechRumbleRobot/TechRumbleRobot.ino).
- [x] **PS5 DualSense Migration (2026-12-02):** Switched wireless controller stack from `PS4Controller` (`aed3`) to **`ps5-esp32` (`rodneybakiskan`, `<ps5Controller.h>`)** across [TechRumbleRobot.ino](file:///home/goodkid/Desktop/Tech%20Rumble/TechRumbleRobot/TechRumbleRobot.ino), [manual.ino](file:///home/goodkid/Desktop/Tech%20Rumble/TechRumbleRobot/manual.ino), [hardware.ino](file:///home/goodkid/Desktop/Tech%20Rumble/TechRumbleRobot/hardware.ino), autonomous tab comments, [.agents/rules/sync.md](file:///home/goodkid/Desktop/Tech%20Rumble/.agents/rules/sync.md), and all docs. Verified ESP32 Core `2.0.17` is installed locally and tested exact `rodneybakiskan/ps5-esp32` API + Arduino IDE prototype hoisting (`-Werror`) + full runtime unit tests.
- [x] **Arduino IDE Auto-Prototyper Fix (2026-12-01):** Replaced local-struct/enum function parameters in [hardware.ino](file:///home/goodkid/Desktop/Tech%20Rumble/TechRumbleRobot/hardware.ino) (`applyTb6612ChannelRaw`, `handleUsEchoIsr`, `processUsChannel`) and [maze.ino](file:///home/goodkid/Desktop/Tech%20Rumble/TechRumbleRobot/maze.ino) (`startMazeSettle`) with primitive `uint8_t` indices so Arduino IDE's `ctags` prototype hoisting compiles cleanly with zero `'MotorHwPinMap' does not name a type` errors.
- [x] **Verification Results (v2.1 Full PCB + PS5):** Confirmed 6 flat `.ino` tabs only (0 `.h`/`.cpp`), all 23 PCB GPIOs unique & matched to `Full PinOut Scheme.png`, 0 `PS4` remnants, 0 `delay()`/`pulseIn()`/`ledcAttach()`, 0 GPIO/I2C/LEDC/ISR calls outside `hardware.ino`, 0 `ps5.` calls in autonomous tabs; strict `g++ -std=gnu++17 -Wall -Wextra -Werror` 6-tab hoisted-prototype compile + automated TB6612FNG, PCA9685, MPU-6050, Line Follower, Maze (gyro + fallback + 12/12 path simplifier), and Sumo runtime unit tests **ALL PASSED**.

---

## Next Phase — PCB Review Checks & Hardware Bench Bring-Up
- [ ] **PCB Sanity Checks (before fabrication / soldering):**
  - Confirm `L1` ("Schottky Diode") uses a real Schottky diode footprint (`1N5819`/`SS34`, stripe toward `+5VIN`), not an inductor.
  - Tie `P1 Pin 2` and `P2 Pin 2` directly to the main `GND` copper pour (not only through `U4/U5` Pin 3).
  - Verify `P4 PowerIN3.3V` is fed by a ≥ 300 mA 3.3 V regulator (since ESP32 `3V3` pin is NC) and `PCA9685` green `V+` terminal is fed directly by your high-current 5 V Buck Converter.
  - Bench-verify ESP32 boots & flashes cleanly with `U4` connected (`IO12` MTDI strapping pin on `U4 BIN2` must stay LOW at boot — never add an external pull-up).
- [x] Install **`ps5-esp32`** (`https://github.com/rodneybakiskan/ps5-esp32`) in Arduino IDE (`~/Arduino/libraries/ps5Controller` verified!).
- [x] Set `PS5_MAC_ADDRESS = "90:b6:85:ed:eb:5c"` in [TechRumbleRobot.ino](file:///home/goodkid/Desktop/Tech%20Rumble/TechRumbleRobot/TechRumbleRobot.ino).
- [ ] Flash `TechRumbleRobot/` in Arduino IDE (**DOIT ESP32 DEVKIT V1**, **ESP32 Core `2.0.17`**, `ps5Controller`).
- [ ] Bench-calibrate via Serial Monitor (`115200` baud, send `?` in `MODE_IDLE_SAFE`):
  - Send `i` → verify both **`0x40` (PCA9685)** and **`0x68` (MPU-6050)** respond on `IO18/IO19`.
  - Send `s` + rotate robot `90°` clockwise (Right) by hand → verify `Yaw` reads `+90°` (flip `IMU_YAW_SIGN` in `hardware.ino` if `-90°`).
  - Send `m` → verify `FL`, `FR`, `RL`, `RR` each spin forward in order (flip `MOTOR_FL/FR/RL/RR_INVERT` if any wheel reverses).
  - Verify PCA9685 servo channels `0..3` (`a <j> <deg>`, `1`–`5`), `SERVO_LIMIT_MIN/MAX`, `ARM_HEIGHT_SUM_MAX` (`<= 50 cm` tape-measure check), `GRIPPER_OPEN_DEG`, `GRIPPER_CLOSED_DEG`.
  - Verify `IR1/IR2/IR3` Left/Center/Right ordering, `IR_BLACK_IS_HIGH`, `s_irThresh[3]` (`t <val>`), and `UC1/UC2/UC3` Front/Left/Right ultrasonic readings (`s`).
- [ ] Complete Rule 9.2 physical inspection items: main inline battery fuse, LiPo protective casing, exterior `PB-1601` 12 V kill switch check, vibration-proof wiring.
