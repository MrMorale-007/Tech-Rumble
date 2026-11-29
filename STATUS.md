# Tech Rumble 2 — Project Status Tracker

**Last Updated:** 2026-11-29  
**Current Phase:** Phase 1 — 100% FIRMWARE COMPLETE (All 6 `.ino` Tabs Implemented & Verified)  
**Git Branch:** `main` (tracking `origin/main` → `https://github.com/MrMorale-007/Tech-Rumble`)

---

## Completed Milestones

### Phase 0: Repo Setup, Audit & Workspace Scaffolding
- [x] **Git Initialization & Remote Sync:** Initialized local git repository, connected `origin` to `https://github.com/MrMorale-007/Tech-Rumble`, fetched all history, and checked out `main` cleanly without modifying local `docs/`.
- [x] **Remote Repo Audit:** Verified `origin/main` has 2 commits (`ca359c7`, `c9bd2a4`) containing only `README.md`.
- [x] **Rulebook & Arena Guide Audit:** Extracted and visually verified all 9 pages of `docs/RULE BOOK .pdf`, all 5 pages of `docs/Tech Rumble Arena Guide.pdf`, both CAD renders in `docs/Car Images/`, and the SolidWorks inventory in `docs/Car Design/`.
- [x] **BOM Cross-Audit ([Car Components.docx](file:///home/goodkid/Desktop/Tech%20Rumble/docs/Car%20Components.docx)):** Confirmed 100% component match with `CONTEXT.md` and `hardware.ino` (30/38-pin DevKit V1, 4× JGA25-370, 2× L298N, 3× Full Metal + 1× Half Metal MG996R, 3× HC-SR04 + 1k/2k dividers, 3× TCRT5000, 2× 20-slot encoders, grip switch, 5V buck, `PB-1601`, 3S LiPo/3×18650, `470–1000 µF` decoupling caps). Flagged 2 Rule 9.2 inspection items missing from the BOM: main battery lead fuse and LiPo protective casing.
- [x] **Rules Checklist:** Created [RULES_CHECKLIST.md](file:///home/goodkid/Desktop/Tech%20Rumble/RULES_CHECKLIST.md) with all limits, Sudden Death rules, timeouts, Battle Royale rules, and arena dimensions.
- [x] **Context & Pinout Lock:** Created [CONTEXT.md](file:///home/goodkid/Desktop/Tech%20Rumble/CONTEXT.md) with locked BOM, 30-pin safe ESP32 DevKit V1 pinout, and Core `2.0.17` LEDC timer allocation.
- [x] **Always-On Workspace Sync Rule:** Created [.agents/rules/sync.md](file:///home/goodkid/Desktop/Tech%20Rumble/.agents/rules/sync.md) (`trigger: always_on`), including automatic post-step `STATUS.md` sync, git commit, and push to `origin`.
- [x] **Phase 1 Plan:** Created [IMPLEMENTATION_PLAN.md](file:///home/goodkid/Desktop/Tech%20Rumble/IMPLEMENTATION_PLAN.md).

### Phase 1 — Step 1: Core State Machine, Hardware Layer & Bench-Test Helper
- [x] **Created [TechRumbleRobot.ino](file:///home/goodkid/Desktop/Tech%20Rumble/TechRumbleRobot/TechRumbleRobot.ino):**
  - Strictly flat `.ino` structure (zero `.h`/`.cpp` files; zero GPIO/PWM/ISR code outside `hardware.ino`).
  - `PS4_MAC_ADDRESS` placeholder (`"01:02:03:04:05:06"`) with `PS4Controller` (`aed3`) DualShock 4 integration.
  - Default boot into `MODE_IDLE_SAFE` (prevents Rule 5 false starts).
  - Non-blocking `millis()` scheduler (`20 ms` / `50 Hz` control tick + continuous hardware servicing).
  - Rule 4 compliant mode switcher (`Share` 300 ms hold = emergency stop to `MODE_IDLE_SAFE`; `Options + D-Pad` 500 ms hold = mode select; `L3`/`R3` in `IDLE_SAFE` = mirrored `LANE_A`/`LANE_B` and `STAGE_GROUP`/`STAGE_KNOCKOUT` toggles; PS4 drive inputs completely locked out in autonomous `MODE_LINE_FOLLOWER` and `MODE_MAZE`).
  - PS4 disconnect fail-safe watchdog: immediately stops drive motors and freezes arm/gripper with full holding torque on disconnect in manual/combat modes (never drops the 20 g Sudden Death load).
- [x] **Created [hardware.ino](file:///home/goodkid/Desktop/Tech%20Rumble/TechRumbleRobot/hardware.ino):**
  - Exact 30-pin safe ESP32 DevKit V1 pinout matching `CONTEXT.md` (no `GPIO 12`, no `GPIO 1/3`, ADC1-only IR sensors).
  - ESP32 Core `2.0.17` LEDC allocation: HS Timer 0 (Ch `0–1`, `1 kHz`, 8-bit) for 4× JGA25-370 motors via 2× L298N with slew-rate limiting & active short-brake; HS Timers 1–2 (Ch `2–5`, `50 Hz`, 16-bit) for 4× MG996R servos with smooth `20 ms` interpolation, hard 50 cm height limits, 5 named poses, and Sudden Death Grip-Lock release guard.
  - Non-blocking `IRAM_ATTR` `CHANGE` ISRs for 3× HC-SR04 ultrasonics (alternating Front vs simultaneous 180°-opposed Left/Right trigger, 3-sample median filter, zero `pulseIn()`).
  - Non-blocking ADC1 12-bit TCRT5000 IR array sampler (`GPIO 36, 39, 34`) with live-tunable black/white thresholds.
  - Non-blocking `IRAM_ATTR` `RISING` ISRs for 2× 20-slot wheel encoders (`GPIO 18, 19`, `1.5 ms` glitch filter, signed directional + monotonic counts, `68 mm` CAD tire OD conversion `~10.68 mm/tick`).
  - Debounced (`40 ms`) grip microswitch on `GPIO 4` (`INPUT_PULLUP`, Active LOW) and non-blocking Status LED patterns on `GPIO 2`.
  - Non-blocking Serial bench-test helper (`?`, `s`, `m`, `x`, `1..5`, `g`, `o`, `u`, `r`, `a <j> <deg>`, `t <val>`) guarded to `MODE_IDLE_SAFE`.
- [x] **Verification Results:**
  - Confirmed strictly `.ino` files only inside `TechRumbleRobot/` (zero `.h`/`.cpp`).
  - Confirmed zero `delay()`, zero `pulseIn()`, zero Core `3.x` `ledcAttach()`, and zero GPIO/PWM/ISR code in `TechRumbleRobot.ino`.
  - Ran full concatenated `g++ -std=gnu++17 -Wall -Wextra -fsyntax-only` check against ESP32 Core `2.0.17` & `PS4Controller` (`aed3`) API stubs → **PASSED with 0 errors and 0 warnings**. *(Arduino IDE hardware compile/flash check pending on user's board.)*

### Phase 1 — Step 2: Manual PS4 Drive & 4-DOF Robotic Arm Control (`manual.ino`)
- [x] **Created [manual.ino](file:///home/goodkid/Desktop/Tech%20Rumble/TechRumbleRobot/manual.ino):**
  - **Arcade Drive:** `LStickY` throttle + `RStickX` steering with deadzone filtering (`16`), smooth linear+quadratic expo curve (`0.35`), proportional peak normalization, and 3 speed gears (`L2` Precision 43% + gentle slew for Loading Zone & Ramps ribs, Default Normal 73%, `R2` Boost 100% for serrated ramp, `L3` active short-brake).
  - **4-DOF Arm Incremental Control (non-blocking `millis()`):** D-Pad Left/Right → Base Waist, D-Pad Up/Down → Shoulder (ignored while `Options` is held for mode switching!), `RStickY` → Elbow (with `36` deadzone + `1.25×` vertical-dominance guard so horizontal steering never drifts the elbow), target lead cap (`6°`) preventing stop windup, and 50% precision jog scaling when `L2` is held.
  - **Gripper Control with Microswitch Feedback & Sudden Death Lock:** `R1` incrementally closes gripper and auto-stops + clamps with gentle `4°` preload upon `sensors.gripSwitchPressed` contact (protecting the Half-Metal MG996R gears!) with PS4 rumble confirmation; `L1` opens freely when unlocked, or requires `L1 + Circle` (`300 ms` hold) when Sudden Death Grip-Lock is active; `Touchpad` (`300 ms` hold) toggles Grip-Lock explicitly.
  - **Face-Button Arm Presets (rising-edge triggered):** `Cross` (`POSE_HOME_STOW`), `Square` (`POSE_PICKUP_READY`), `Triangle` (`POSE_CARRY_SAFE`, auto-arming Sudden Death Grip-Lock when load is detected), `Circle` alone (`POSE_DEPOSIT`, keeping Grip-Lock intact until `L1 + Circle` release).
  - **Defense-in-Depth Disconnect Safety:** Immediately stops motors and freezes servos with full holding torque if `!PS4.isConnected()`.
- [x] **Updated [hardware.ino](file:///home/goodkid/Desktop/Tech%20Rumble/TechRumbleRobot/hardware.ino) & [TechRumbleRobot.ino](file:///home/goodkid/Desktop/Tech%20Rumble/TechRumbleRobot/TechRumbleRobot.ino):**
  - Added direction-agnostic `jogGripperClose()` and `clampGripperAtContact()` HAL helpers; updated `applyArmPose()`, `armSuddenDeathLock()`, and `setGripLock()` to preserve the contact-clamped gripper angle so Half-Metal gears never stall.
  - Wired `initManualMode()` in `enterMode()` and `runManual()` in `loop()`.
- [x] **Verification Results:**
  - Confirmed zero `.h`/`.cpp` files, zero `delay()`/`pulseIn()`/`ledcAttach()`, and zero raw GPIO/LEDC/ISR calls outside `hardware.ino`.
  - Ran concatenated 3-tab `g++ -std=gnu++17 -Wall -Wextra -fsyntax-only` check (`TechRumbleRobot.ino` + `hardware.ino` + `manual.ino`) → **PASSED with 0 errors and 0 warnings**.

### Phase 1 — Step 3: Autonomous 3-IR Line Follower (`line_follower.ino`)
- [x] **Created [line_follower.ino](file:///home/goodkid/Desktop/Tech%20Rumble/TechRumbleRobot/line_follower.ino):**
  - **Weighted 3-IR Non-Blocking PID:** Maps `sensors.irMask` (`Left`, `Center`, `Right` → `-2.0 .. +2.0`) through a `50 Hz` (`20 ms`) PID controller (`LF_KP`, `LF_KI`, `LF_KD` tunable constants at top of file) with integral anti-windup, zero-crossing reset, reacquisition D-kick suppression, and dynamic curve slowdown (`LF_BASE_PWM = 135`, `LF_MAX_PWM = 175`, gentle `LF_SLEW_STEP = 16` for Sudden Death 20 g load stability).
  - **Arena Feature Handlers (Arena Guide p. 3):**
    - **`5 cm` Line Gap (`000` from straight tracking):** Bridges straight using encoder distance (`LF_GAP_BRIDGE_MAX_MM = 85 mm`) before entering pivot recovery.
    - **Sharp `90°` Corner & `2 × 45°` Zig-Zag (`000` off curve / overshoot):** Controlled in-place pivot using `lastLineDir` (seeded by mirrored `LANE_A` / `LANE_B` hint) until line is reacquired.
    - **`24 × 2.5 cm` End Bars (`111`):** Start-bar ignore window (`150 mm`) + `45 ms` debounce; in `STAGE_KNOCKOUT` pulls `120 mm` into the Changing Mode Zone and brakes to `MODE_IDLE_SAFE`; in `STAGE_GROUP` brakes cleanly at the far/home End Bar for two-way Loading Zone pickup & return.
  - **Rulebook Compliance & Fail-Safes:** Zero `PS4.` calls in `line_follower.ino` (Rule 4 autonomous drive lockout), preserves Sudden Death Grip-Lock if load is held, `1800 ms` lost-line Ring-Out brake fail-safe, `180 s` max run cap, and immediate motor stop on `Share` abort or external mode exit.
- [x] **Wired into [TechRumbleRobot.ino](file:///home/goodkid/Desktop/Tech%20Rumble/TechRumbleRobot/TechRumbleRobot.ino):** Added `initLineFollowerMode()` in `enterMode()` and `runLineFollower()` in `loop()`.
- [x] **Verification Results:**
  - Confirmed zero `.h`/`.cpp` files, zero `delay()`/`pulseIn()`/`ledcAttach()`, zero GPIO/LEDC/ISR calls outside `hardware.ino`, and zero `PS4.` calls in `line_follower.ino`.
  - Ran 4-tab alphabetical concatenation `g++ -std=gnu++17 -Wall -Wextra -fsyntax-only` (`TechRumbleRobot.ino` + `hardware.ino` + `line_follower.ino` + `manual.ino`) → **PASSED with 0 errors and 0 warnings**.

### Phase 1 — Step 4: Autonomous Maze Solver with Learn & Replay (`maze.ino`)
- [x] **Created [maze.ino](file:///home/goodkid/Desktop/Tech%20Rumble/TechRumbleRobot/maze.ino):**
  - **Wall & Cell Navigation (Non-Blocking `millis()`):** 5-state machine (`ADVANCE`, `PULLIN`, `SETTLE`, `DECIDE`, `TURN`) combining `350 mm` corridor cell travel, ultrasonic dual-wall / single-wall P-centering (`MAZE_WALL_KP = 5.5` for `35 cm` corridors with `~5 cm` clearance/side), front-wall deceleration (`26 cm → 14 cm` scoop-safe stop), `80 mm` junction pull-in, `140 ms` ultrasonic brake settle, and calibrated encoder turns (`MAZE_TURN_90_TICKS = 15`, `MAZE_TURN_180_TICKS = 30`).
  - **Mirrored Exploration & Shortest-Path Optimization:** Uses Left-Hand Rule (`L→S→R→B`) on `LANE_A` and Right-Hand Rule (`R→S→L→B`) on mirrored `LANE_B`. Logs decisions (`L`, `R`, `S`, `B`) and iteratively collapses dead-end backtracks (`LBR→B`, `LBS→R`, `RBL→B`, `SBL→R`, `SBS→B`, `LBL→S`, plus mirrored `RBS→L`, `SBR→L`, `RBR→S`).
  - **ESP32 `Preferences` (NVS) Learn & Replay:** Saves simplified optimal path per lane (`tr2_maze`: `"path_a"` / `"path_b"`) upon goal/exit detection; subsequent runs automatically execute **REPLAY** (with live wall-mismatch safety fallback to Learn rule so the robot never rams a wall).
  - **Goal / Loading Zone Detection & Rulebook Guards:** Detects sustained open space on all 3 ultrasonics (`>= 42 cm` for `240 ms` after `500 mm` travel) → brakes, saves NVS path if learning, and transitions to `MODE_IDLE_SAFE`. Zero `PS4.` calls (Rule 4 autonomous lockout), preserves Sudden Death Grip-Lock, `2200 ms` turn timeout, `2500 ms` anti-stuck failsafe, `240 s` max run cap, and immediate motor stop on mode exit.
- [x] **Wired into [TechRumbleRobot.ino](file:///home/goodkid/Desktop/Tech%20Rumble/TechRumbleRobot/TechRumbleRobot.ino) & [hardware.ino](file:///home/goodkid/Desktop/Tech%20Rumble/TechRumbleRobot/hardware.ino):** Added `#include <Preferences.h>`, wired `initMazeMode()` / `runMaze()`, and added Serial bench commands `p` (print saved NVS maze paths) and `z` (clear saved NVS maze paths).
- [x] **Verification Results:**
  - Confirmed strictly `.ino` tabs only (5 tabs total, zero `.h`/`.cpp`), zero `delay()`/`pulseIn()`/`ledcAttach()`, zero GPIO/LEDC/ISR calls outside `hardware.ino`, and zero `PS4.` references in `line_follower.ino` or `maze.ino`.
  - Ran 5-tab alphabetical concatenation `g++ -std=gnu++17 -Wall -Wextra` compile + 12-case runtime unit test of `recordMazeDecision()` / `simplifyMazePath()` → **0 errors, 0 warnings, 12/12 path-simplification tests PASSED**.

### Phase 1 — Step 5 (Final): Autonomous Sumo Combat Mode (`sumo.ino`) & Full 6-Tab Audit
- [x] **Created [sumo.ino](file:///home/goodkid/Desktop/Tech%20Rumble/TechRumbleRobot/sumo.ino):**
  - **Mandatory Start Countdown & Arm Stow:** Non-blocking `5000 ms` (`SUMO_START_DELAY_MS`) countdown before first motion (prevents Rule 5 false starts); automatically stows arm into `POSE_COMBAT_TUCK` (with Grip-Lock preserved if carrying 20 g Sudden Death load, suspended clear of chassis per Rule 3.1) or `POSE_HOME_STOW` when empty (≤ 25×25×50 cm per Rule 2).
  - **Highest-Priority Dohyo Ring-Edge Avoidance:** Continuously monitors all 3× TCRT5000 IR sensors (`SUMO_EDGE_IS_WHITE = true` default for white dohyo border, flippable to `false` for dark border/drop-off). Preempts Search, Track, and Full Ram with immediate active brake (`60 ms`) → timed reverse (`320 ms`, `-215 PWM`) → pivot away from detected border side (`380 ms`, `190 PWM`) → resume search.
  - **3-Ultrasonic Search, Align & Full Ram State Machine:** Alternating sweep spin + short forward creep (beats Rule 8.3 15-second immobility rule) scanning `Front`/`Left`/`Right` HC-SR04 sensors (`75 cm` detect, `65 cm` attack lock) → rapid `205 PWM` align pivot toward side target → `255 PWM` maximum safe straight ram with side-slip nudging and `220 ms` ping-jitter hold.
  - **Mode Exit Safety:** Immediately stops motors on external mode change, `Share` emergency abort, or PS4 disconnect fail-safe. *(Note: Tech Rumble 2 Rule 4 specifies wireless Manual control for Knockout Fighting — confirm with Head Referee before running autonomous Sumo in Knockout Battle Royale, or use `MODE_MANUAL` with `R2` Boost.)*
- [x] **Finalized [TechRumbleRobot.ino](file:///home/goodkid/Desktop/Tech%20Rumble/TechRumbleRobot/TechRumbleRobot.ino):** Wired `initCombatSumoMode()` and `runCombatSumo()`, removed temporary placeholder stub, updated startup banner to `v1.0`.
- [x] **Full 6-Tab Firmware Verification & Rulebook Cross-Check:**
  - Confirmed all 6 `.ino` tabs exist (`TechRumbleRobot.ino`, `hardware.ino`, `line_follower.ino`, `manual.ino`, `maze.ino`, `sumo.ino`) with **0 `.h`/`.cpp` files**.
  - Confirmed **0 `delay()`**, **0 `pulseIn()`**, **0 Core `3.x` `ledcAttach()`**, **0 GPIO/LEDC/ISR calls outside `hardware.ino`**, and **0 `PS4.` calls in autonomous tabs** (`line_follower.ino`, `maze.ino`, `sumo.ino`).
  - `arduino-cli` not installed locally; ran full 6-tab Arduino alphabetical concatenation through `g++ -std=gnu++17 -Wall -Wextra -Werror` + automated runtime state-machine tests → **0 errors, 0 warnings, 12/12 Maze path-simplifier tests PASSED, Sumo countdown/search/align/ram/edge-preemption tests PASSED**.

---

## Next Phase — Hardware Bench Bring-Up & Field Calibration
- [ ] Flash `TechRumbleRobot/` in Arduino IDE targeting **ESP32 DevKit V1** on **ESP32 Arduino Core `2.0.17`** with `PS4Controller` (`aed3`) library installed.
- [ ] Run Serial Bench-Test Helper (`115200` baud, send `?`) in `MODE_IDLE_SAFE` to record physical calibration values below and perform Rule 2 & Rule 9.2 technical inspection checks (25×25×50 cm, ≤ 5 kg, ≤ 13.0 V, `PB-1601` kill switch, main battery fuse, LiPo protective casing).
- [ ] **Step 6:** Final Arduino IDE Core `2.0.17` compile check & full bench/field validation.

---

## Hardware Wiring Notes Confirmed (2026-11-29)
- [x] **ESP32 Variant:** 38-pin ESP32 DevKit V1 (all 22 GPIOs in `hardware.ino` remain 100% unchanged; flash pins `GPIO 6–11`, `GPIO 12`, and `GPIO 0` untouched).
- [x] **2× L298N Topology:** Front/Rear split (`L298N #1` = Front FL/FR, `L298N #2` = Rear RL/RR). Left ESP32 signals (`25, 26, 27`) fan out to Ch A (`ENA, IN1, IN2`) of both drivers; Right ESP32 signals (`13, 14, 23`) fan out to Ch B (`ENB, IN3, IN4`) of both drivers — zero firmware changes needed.

## Bench Calibration Values To Record (Using Step 1 Serial Bench Helper)
- [ ] `PS4_MAC_ADDRESS` in `TechRumbleRobot.ino` — replace placeholder `"01:02:03:04:05:06"` with paired DualShock 4 MAC.
- [ ] `MOTOR_L_INVERT` / `MOTOR_R_INVERT` — verify forward/reverse with Serial command `m`.
- [ ] `SERVO_LIMIT_MIN/MAX`, `ARM_HEIGHT_SUM_MAX`, `GRIPPER_OPEN_DEG`, `GRIPPER_CLOSED_DEG`, and `ARM_POSES` — tune with `a <j> <deg>` and tape-measure verify `<= 50 cm` height & 20 g load held clear of chassis deck.
- [ ] `IR_BLACK_IS_HIGH` and `s_irThresh[3]` — tune with `s` and `t <val>` on matte white board + 25 mm black line.
- [ ] Ultrasonic `1k/2k` voltage divider ECHO check (`s` stream: confirm clean cm readings on F, L, R).
- [ ] Wheel encoder tick polarity & counts per 90° pivot turn (`r` + manual spin).
