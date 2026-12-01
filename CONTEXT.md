# Tech Rumble 2 — Project Context & Hardware Specification

## 1. Repository & Stack (Locked In)
- **GitHub Repository:** `https://github.com/MrMorale-007/Tech-Rumble` (default branch: `main`)
- **MCU Board:** **38-pin ESP32 DevKit V1** (pinout avoids flash pins `GPIO 6–11`, `GPIO 0`, `GPIO 12`, and `GPIO 15`, so it is also 30-pin compatible)
- **Arduino Core:** **ESP32 Arduino Core `2.0.17` (`2.x`)**
  - **Boards Manager URL:** `https://espressif.github.io/arduino-esp32/package_esp32_index.json`
  - **CRITICAL API RULE:** Use Core `2.x` LEDC functions (`ledcSetup()`, `ledcAttachPin()`, `ledcWrite()`). Do **NOT** use Core `3.x` `ledcAttach()`.
- **Wireless Controller:** Sony PS4 DualShock 4 via **`PS4Controller` (`aed3`)** library — **NOT PS5**.
- **Firmware Structure:** Strictly flat Arduino sketch inside `TechRumbleRobot/` using **`.ino` tabs only**:
  - `TechRumbleRobot/TechRumbleRobot.ino` — Main state machine, mode dispatcher, PS4 watchdog, global constants & shared structs
  - `TechRumbleRobot/hardware.ino` — **ALL** GPIO, LEDC PWM, servo interpolation, 3-channel independent ultrasonic ISRs, IR sampling, grip switch, status LED, Serial bench-test helper
  - `TechRumbleRobot/manual.ino` — PS4 DualShock 4 arcade drive (Ramps / Loading Zone) & 4-DOF arm/gripper control with microswitch contact-clamp & Grip-Lock
  - `TechRumbleRobot/line_follower.ino` — Fully autonomous 3-IR PID line follower (90° corner, timed 5 cm gap bridge, 45° zig-zag, end bars)
  - `TechRumbleRobot/maze.ino` — Autonomous ultrasonic wall-centering maze solver (mirrored Lane A / Lane B, timed calibrated turns, dead-end simplification & ESP32 NVS Learn/Replay)
  - `TechRumbleRobot/sumo.ino` — Autonomous Mini/Mega Sumo combat mode (5 s non-blocking countdown, arm stow/tuck, highest-priority dohyo ring-edge escape, 3-ultrasonic Search/Align/Ram)
  - **Zero `.h` or `.cpp` files allowed.**
- **Execution Architecture:** 100% **non-blocking (`millis()` / `micros()` / ISR)** loops. No `delay()` in active loops, no blocking `pulseIn()`. **No wheel encoders fitted.**

---

## 2. Locked Hardware BOM & Physical Notes (from CAD Audit)
CAD reference files live in [docs/Car Design/](file:///home/goodkid/Desktop/Tech%20Rumble/docs/Car%20Design) and renders in [docs/Car Images/](file:///home/goodkid/Desktop/Tech%20Rumble/docs/Car%20Images).

| Subsystem | Components | Physical / Electrical Notes |
| :--- | :--- | :--- |
| **MCU** | 1× 38-Pin ESP32 DevKit V1 | Classic Bluetooth active for PS4 → **ADC2 unavailable**; use **ADC1 only** for analog reads. |
| **Drive Motors** | 4× JGA25-370 Geared DC Motors | 4WD skid-steer; 65 mm tires (actual OD `68 mm` per CAD). |
| **Motor Drivers** | 2× L298N Dual H-Bridge | Front/Rear split: **L298N #1 = Front (Ch A = FL, Ch B = FR)**, **L298N #2 = Rear (Ch A = RL, Ch B = RR)**. ESP32 Left signals (`25, 26, 27`) fan out to both drivers' Ch A (`ENA, IN1, IN2`); Right signals (`13, 14, 5`) fan out to both drivers' Ch B (`ENB, IN3, IN4`) → 6 GPIOs total *(pending motor schematic verification)*. |
| **Robotic Arm** | 4× MG996R Servos (3× Full Metal: Base, Shoulder, Elbow + 1× Half Metal: Gripper) | Parallelogram linkage keeps parallel-jaw geared gripper level. **Powered ONLY from external 5V Buck Converter** (never ESP32 5V/VIN); shared GND required. |
| **Ultrasonics** | 3× HC-SR04 (`UC1`=Front, `UC2`=Left, `UC3`=Right) | Per [PinOuts 2.jpg](file:///home/goodkid/Desktop/Tech%20Rumble/PinOuts%202.jpg): **3 independent TRIG/ECHO channels** (`UC1: 32/33`, `UC2: 23/36`, `UC3: 21/22`), firing sequentially every `25 ms` (zero crosstalk!). **Built-in `1 kΩ / (1 kΩ + 1 kΩ = 2 kΩ)` voltage dividers on all 3 ECHO pins** (`5 V → 3.33 V`). |
| **Line Sensors** | 3× TCRT5000 IR Modules (`IR1`=Left, `IR2`=Center, `IR3`=Right) | Per [PinOuts.jpg](file:///home/goodkid/Desktop/Tech%20Rumble/PinOuts.jpg): mounted on front underside behind scoop; powered from ESP32 `3V3`, wired to ADC1 (`IR1=39`, `IR2=34`, `IR3=35`, Pin 2 NC). |
| **Load Detection** | 1× Grip Microswitch | Inside gripper jaws; wired `Active LOW` to GND with ESP32 internal `INPUT_PULLUP`. |
| **Power & Safety** | 3S LiPo (`11.1 V` nominal, `12.6 V` charged ≤ `13.0 V` limit) or 3× 18650 + Main Fuse (Rule 9.2) + `PB-1601` Kill Switch + High-Current 5V Buck Converter + 1–2× `470 µF–1000 µF` 5V rail decoupling capacitors + Common GND bus | `PB-1601` cuts ALL 12V circuit power (mandatory for inspection). No boost converters allowed. Fit main battery fuse & protective LiPo casing per Rule 9.2; secure all connectors for Battle Royale impacts. |
| **Chassis Scoop** | Curved front plow (`kasa7a_2.SLDPRT`) | Confirm passive pushing compliance at tech inspection (Rule 8.4 / 9.1). |

---

## 3. Standardized ESP32 DevKit V1 Pinout (38-Pin Board, Encoder-Free)

> **Reserved / Untouched Pins:**
> - `GPIO 1 (TX0)` & `GPIO 3 (RX0)`: Reserved for USB Serial upload & debug telemetry.
> - `GPIO 0 (BOOT)` & `GPIO 12 (MTDI)`: **DO NOT USE** (boot-mode / flash-voltage strapping pins).
> - `GPIO 6–11` (`CLK, D0, D1, D2, D3, CMD`): Internal SPI flash — **DO NOT USE** (causes immediate crash/bootloop).
> - `GPIO 15`: **FREE / SPARE** (no longer needed after removing encoders!).

| Peripheral | Signal Name | GPIO | Direction / Type | Notes & Safety Check |
| :--- | :--- | :---: | :--- | :--- |
| **Left Motors** *(Front-L & Rear-L: Ch A on both L298Ns)* | `PIN_MOTOR_L_EN` | **25** | Output (LEDC Ch 0) | Clean GPIO, no boot glitch. Drives Front + Rear `ENA` *(pending schematic)*. |
| | `PIN_MOTOR_L_IN1` | **26** | Output | Clean GPIO. Drives Front + Rear `IN1` *(pending schematic)*. |
| | `PIN_MOTOR_L_IN2` | **27** | Output | Clean GPIO. Drives Front + Rear `IN2` *(pending schematic)*. |
| **Right Motors** *(Front-R & Rear-R: Ch B on both L298Ns)* | `PIN_MOTOR_R_EN` | **13** | Output (LEDC Ch 1) | Clean GPIO, no boot glitch. Drives Front + Rear `ENB` *(pending schematic)*. |
| | `PIN_MOTOR_R_IN1` | **14** | Output | Brief boot pulse harmless while `EN = LOW`. Drives Front + Rear `IN3` *(pending schematic)*. |
| | `PIN_MOTOR_R_IN2` | **5** | Output | Relocated from `23` (now `UC2 TRIG`); harmless while `EN = LOW` *(pending schematic)*. |
| **Robotic Arm Servos** | `PIN_SERVO_BASE` | **16** | Output (LEDC Ch 2) | RX2, zero boot glitch *(pending schematic)*. |
| | `PIN_SERVO_SHOULDER` | **17** | Output (LEDC Ch 3) | TX2, zero boot glitch *(pending schematic)*. |
| | `PIN_SERVO_ELBOW` | **18** | Output (LEDC Ch 4) | Relocated from `21` (now `UC3 TRIG`); zero boot glitch *(note: `IO18/19` cropped on `PinOuts 2.jpg` — confirm!)*. |
| | `PIN_SERVO_GRIPPER` | **19** | Output (LEDC Ch 5) | Relocated from `22` (now `UC3 ECHO`); zero boot glitch *(confirm `IO18/19`!)*. |
| **TCRT5000 IR Array** *(Locked to [PinOuts.jpg](file:///home/goodkid/Desktop/Tech%20Rumble/PinOuts.jpg))* | `PIN_IR_LEFT` *(U6 / IR1)* | **39** | Input (ADC1_CH3 / VN) | Input-only, Bluetooth-safe ADC1; `3V3` powered, Pin 2 NC. |
| | `PIN_IR_CENTER` *(U7 / IR2)* | **34** | Input (ADC1_CH6) | Input-only, Bluetooth-safe ADC1; `3V3` powered, Pin 2 NC. |
| | `PIN_IR_RIGHT` *(U8 / IR3)* | **35** | Input (ADC1_CH7) | Input-only, Bluetooth-safe ADC1; `3V3` powered, Pin 2 NC. |
| **HC-SR04 Ultrasonics** *(Locked to [PinOuts 2.jpg](file:///home/goodkid/Desktop/Tech%20Rumble/PinOuts%202.jpg))* | `PIN_US_FRONT_TRIG` *(U9 / UC1)* | **32** | Output | Dedicated Front trigger (sequential phase 0). |
| | `PIN_US_FRONT_ECHO` *(U9 / UC1)* | **33** | Input (ISR `CHANGE`) | `1k / (1k+1k)` divider (`R1/R2/R3` → `3.33 V`). |
| | `PIN_US_LEFT_TRIG` *(U10 / UC2)* | **23** | Output | Dedicated Left trigger (sequential phase 1 — zero crosstalk!). |
| | `PIN_US_LEFT_ECHO` *(U10 / UC2)* | **36** | Input (ISR `CHANGE`) | Input-only (VP); `1k / (1k+1k)` divider (`R6/R5/R4` → `3.33 V`). |
| | `PIN_US_RIGHT_TRIG` *(U11 / UC3)* | **21** | Output | Dedicated Right trigger (sequential phase 2 — zero crosstalk!). |
| | `PIN_US_RIGHT_ECHO` *(U11 / UC3)* | **22** | Input (ISR `CHANGE`) | `1k / (1k+1k)` divider (`R9/R8/R7` → `3.33 V`). |
| **Grip Switch** | `PIN_GRIP_SWITCH` | **4** | Input (`INPUT_PULLUP`) | Clean GPIO; Active LOW when 20 g load is held *(pending schematic)*. |
| **Status LED** | `PIN_STATUS_LED` | **2** | Output | Built-in blue DevKit V1 LED (mode / PS4 / Grip-Lock status). |

---

## 4. LEDC Timer Allocation (ESP32 Arduino Core `2.0.17`)

We drive both DC motors and all 4 servos directly via ESP32 Core `2.0.17` hardware LEDC (`ledcSetup` / `ledcAttachPin` / `ledcWrite`) inside `hardware.ino` — **no `ESP32Servo` library needed**, eliminating timer clashes!

| LEDC Speed / Timer | Channels | Frequency | Resolution | Duty Range | Assignment |
| :--- | :---: | :---: | :---: | :---: | :--- |
| **HS Timer 0** | Ch `0` | `1,000 Hz` | `8-bit` | `0 – 255` | `PIN_MOTOR_L_EN` (GPIO 25) — Left Drive Motors (FL + RL) |
| **HS Timer 0** | Ch `1` | `1,000 Hz` | `8-bit` | `0 – 255` | `PIN_MOTOR_R_EN` (GPIO 13) — Right Drive Motors (FR + RR) |
| **HS Timer 1** | Ch `2` | `50 Hz` | `16-bit` | `1638 – 8192` (`500–2500 µs`) | `PIN_SERVO_BASE` (GPIO 16) — Arm Base |
| **HS Timer 1** | Ch `3` | `50 Hz` | `16-bit` | `1638 – 8192` (`500–2500 µs`) | `PIN_SERVO_SHOULDER` (GPIO 17) — Arm Shoulder |
| **HS Timer 2** | Ch `4` | `50 Hz` | `16-bit` | `1638 – 8192` (`500–2500 µs`) | `PIN_SERVO_ELBOW` (GPIO 18) — Arm Elbow |
| **HS Timer 2** | Ch `5` | `50 Hz` | `16-bit` | `1638 – 8192` (`500–2500 µs`) | `PIN_SERVO_GRIPPER` (GPIO 19) — Gripper |
| **HS Timer 3** | Ch `6–7` | — | — | — | Spare / Reserved |

*Servo duty formula (50 Hz, 16-bit, 20,000 µs period):*  
`duty = (uint32_t)pulseUs * 65535UL / 20000UL` (`≈ 3.277 counts/µs` → `~0.3 µs` precision for smooth, jerk-free Sudden Death carry).
