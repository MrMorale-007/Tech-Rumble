# Tech Rumble 2 — Project Status Tracker

**Last Updated:** 2026-12-01  
**Current Phase:** Phase 1 — 100% FIRMWARE COMPLETE (v1.1 Encoder-Free, 38-Pin ESP32, 3 Independent Ultrasonic TRIGs)  
**Git Branch:** `main` (tracking `origin/main` → `https://github.com/MrMorale-007/Tech-Rumble`)

---

## Completed Milestones

### Phase 0: Repo Setup, Audit & Workspace Scaffolding
- [x] **Git & Remote Sync:** Connected `origin` to `https://github.com/MrMorale-007/Tech-Rumble` (`main`), ignored heavy CAD `docs/` via `.gitignore`.
- [x] **Rulebook, Arena, CAD & BOM Audits:** Audited all 9 pages of `RULE BOOK .pdf`, 5 pages of `Tech Rumble Arena Guide.pdf`, CAD renders, and `Car Components.docx` → [RULES_CHECKLIST.md](file:///home/goodkid/Desktop/Tech%20Rumble/RULES_CHECKLIST.md), [CONTEXT.md](file:///home/goodkid/Desktop/Tech%20Rumble/CONTEXT.md), [.agents/rules/sync.md](file:///home/goodkid/Desktop/Tech%20Rumble/.agents/rules/sync.md).

### Phase 1 (Steps 1–5) + v1.1 Encoder-Free Architecture Rearrangement
- [x] **Encoder Removal & Hardware Upgrade (2026-11-29):**
  - Removed all wheel encoder pins, ISRs, tick fields, and dependencies across all 6 `.ino` tabs and all docs.
  - Reassigned freed `GPIO 18` & `GPIO 19` to dedicated `PIN_US_LEFT_TRIG` & `PIN_US_RIGHT_TRIG` — all **3× HC-SR04 ultrasonics (`5/35`, `18/32`, `19/33`)** now fire sequentially (`25 ms` round-robin) with **zero acoustic crosstalk**, and `GPIO 15` is now completely free!
  - Confirmed **38-pin ESP32 DevKit V1** pinout (`GPIO 0`, `GPIO 6–11`, `GPIO 12`, `GPIO 15` untouched) and **Front/Rear 2× L298N** wiring (`L298N #1` = Front FL/FR, `L298N #2` = Rear RL/RR).
- [x] **[TechRumbleRobot.ino](file:///home/goodkid/Desktop/Tech%20Rumble/TechRumbleRobot/TechRumbleRobot.ino):** Main state machine, `PS4Controller` (`aed3`) DualShock 4, 50 Hz non-blocking scheduler, Rule 4 mode lockouts, PS4 disconnect fail-safe.
- [x] **[hardware.ino](file:///home/goodkid/Desktop/Tech%20Rumble/TechRumbleRobot/hardware.ino):** Isolated HAL for 38-pin ESP32 DevKit V1, Core `2.0.17` LEDC timers (motors `1 kHz` 8-bit, servos `50 Hz` 16-bit), `<= 50 cm` arm height limits, Grip-Lock contact-clamp, 3-channel sequential HC-SR04 ISRs, ADC1 IR array, grip switch debounce, Status LED, Serial bench-test helper.
- [x] **[manual.ino](file:///home/goodkid/Desktop/Tech%20Rumble/TechRumbleRobot/manual.ino):** Arcade drive (`LStickY`/`RStickX`, 3 speed gears, `L3` brake), 4-DOF arm jogging, face-button presets, microswitch contact-clamp & guarded `L1 + Circle` Sudden Death release.
- [x] **[line_follower.ino](file:///home/goodkid/Desktop/Tech%20Rumble/TechRumbleRobot/line_follower.ino):** Encoder-free 3-IR weighted PID, timed `5 cm` gap bridge (`380 ms`), `90°`/`45°` corner recovery, timed start-bar ignore (`900 ms`) & Knockout CMZ pull-in (`550 ms`), Ring-Out timeout (`1800 ms`).
- [x] **[maze.ino](file:///home/goodkid/Desktop/Tech%20Rumble/TechRumbleRobot/maze.ino):** Encoder-free 3-ultrasonic wall-centering P-control, timed calibrated `90°` (`460 ms`) / `180°` (`900 ms`) turns, mirrored Lane A/B wall-following, dead-end path simplification, ESP32 NVS Learn/Replay, and front-ultrasonic anti-stuck watchdog.
- [x] **[sumo.ino](file:///home/goodkid/Desktop/Tech%20Rumble/TechRumbleRobot/sumo.ino):** 5-second non-blocking countdown, arm stow/tuck, highest-priority 3-IR dohyo ring-edge escape, 3-ultrasonic Search/Align/Full Ram.
- [x] **Schematic Pinout Sync (`PinOuts.jpg` & `PinOuts 2.jpg`, 2026-12-01):** Updated [hardware.ino](file:///home/goodkid/Desktop/Tech%20Rumble/TechRumbleRobot/hardware.ino), [CONTEXT.md](file:///home/goodkid/Desktop/Tech%20Rumble/CONTEXT.md), and [IMPLEMENTATION_PLAN.md](file:///home/goodkid/Desktop/Tech%20Rumble/IMPLEMENTATION_PLAN.md) to match uploaded sensor schematics: `IR1/IR2/IR3 = IO39/IO34/IO35` (`3V3`, ADC1) and `UC1/UC2/UC3 = 32/33, 23/36, 21/22` (`+5V`, `1k/(1k+1k)` dividers). Relocated displaced pins (`MOTOR_R_IN2 → 5`, `SERVO_ELBOW → 18`, `SERVO_GRIPPER → 19`) for zero conflicts pending remaining motor/servo/MPU-6050/grip-switch schematic pages.
- [x] **Arduino IDE ESP32 Setup & Board Manager URL (2026-12-01):** Added official Espressif Boards Manager URL (`https://espressif.github.io/arduino-esp32/package_esp32_index.json`) and full Core `2.0.17` + `PS4Controller` (`aed3`) setup instructions to [README.md](file:///home/goodkid/Desktop/Tech%20Rumble/README.md) and [CONTEXT.md](file:///home/goodkid/Desktop/Tech%20Rumble/CONTEXT.md).
- [x] **Verification Results (v1.1 Encoder-Free):** Confirmed 6 flat `.ino` tabs only (0 `.h`/`.cpp`), 0 encoder remnants, 0 `delay()`/`pulseIn()`/`ledcAttach()`, 0 raw GPIO/LEDC/ISR calls outside `hardware.ino`, 0 `PS4.` calls in autonomous tabs; 6-tab `g++ -std=gnu++17 -Wall -Wextra -Werror` compile + Line Follower timed gap bridge, Maze 12/12 path-simplifier & timed turn, and Sumo countdown/ram/edge-preemption runtime tests **ALL PASSED**.

---

## Next Phase — Hardware Bench Bring-Up & Field Calibration
- [ ] Replace `PS4_MAC_ADDRESS` placeholder in `TechRumbleRobot.ino` with your paired DualShock 4 MAC.
- [ ] Flash `TechRumbleRobot/` in Arduino IDE (**ESP32 DevKit V1**, **ESP32 Core `2.0.17`**, `PS4Controller` `aed3`).
- [ ] Bench-calibrate via Serial Monitor (`115200` baud, send `?` in `MODE_IDLE_SAFE`):
  - `MOTOR_L_INVERT` / `MOTOR_R_INVERT` (`m` test).
  - `SERVO_LIMIT_MIN/MAX`, `ARM_HEIGHT_SUM_MAX`, `GRIPPER_OPEN_DEG`, `GRIPPER_CLOSED_DEG`, and `ARM_POSES` (`1`–`5`, `a <j> <deg>`, tape-measure verify `<= 50 cm` height & load clear of chassis).
  - `IR_BLACK_IS_HIGH` and `s_irThresh[3]` (`s`, `t <val>` on matte board).
  - Ultrasonic `1k/2k` ECHO check (`s` stream: verify clean independent F, L, R readings).
  - Timed turn/bridge calibration on charged 3S battery: `MAZE_TURN_90_MS`, `MAZE_TURN_180_MS`, `MAZE_JUNCTION_PULLIN_MS`, `LF_GAP_BRIDGE_MAX_MS`.
- [ ] Complete Rule 9.2 physical inspection items: main inline battery fuse, LiPo protective casing, exterior `PB-1601` 12V kill switch check, vibration-proof wiring.
