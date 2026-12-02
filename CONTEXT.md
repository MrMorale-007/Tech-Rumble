# Tech Rumble 2 — Project Context & Hardware Specification

> **Single Source of Truth Schematic:** [Full PinOut Scheme.png](file:///home/goodkid/Desktop/Tech%20Rumble/Full%20PinOut%20Scheme.png)

## 1. Repository & Stack (Locked In — v2.0 Full PCB)
- **GitHub Repository:** `https://github.com/MrMorale-007/Tech-Rumble` (default branch: `main`)
- **MCU Board:** **38-pin ESP32 DevKit V1** (`ESP32-WROOM-32-D-U-DEVKIT`)
- **Arduino Core:** **ESP32 Arduino Core `2.0.17` (`2.x`)**
  - **Boards Manager URL:** `https://espressif.github.io/arduino-esp32/package_esp32_index.json`
  - **CRITICAL API RULE:** Use Core `2.x` LEDC functions (`ledcSetup()`, `ledcAttachPin()`, `ledcWrite()`). Do **NOT** use Core `3.x` `ledcAttach()`.
- **Wireless Controller:** Sony PS5 DualSense via **`ps5-esp32` (`rodneybakiskan`, `<ps5Controller.h>`)** (`https://github.com/rodneybakiskan/ps5-esp32`).
- **Required Libraries:** `ps5-esp32` (`rodneybakiskan`) + built-in `<Wire.h>` and `<Preferences.h>`. **Zero external PCA9685 or MPU-6050 libraries needed** (both run over raw `<Wire.h>` I2C inside `hardware.ino`).
- **Firmware Structure:** Strictly flat Arduino sketch inside `TechRumbleRobot/` using **`.ino` tabs only**:
  - `TechRumbleRobot/TechRumbleRobot.ino` — Main state machine, mode dispatcher, PS5 watchdog, global constants & shared structs
  - `TechRumbleRobot/hardware.ino` — **ALL** GPIO, Core `2.0.17` LEDC PWM (2× TB6612FNG, 4 independent channels at `20 kHz`), shared custom I2C (`SDA=18, SCL=19`) for `PCA9685` (`0x40`) servos & `MPU-6050` (`0x68`) IMU, 3-channel independent ultrasonic ISRs, ADC1 IR sampling, and Serial bench-test helper
  - `TechRumbleRobot/manual.ino` — PS5 DualSense arcade drive (Ramps / Loading Zone) & 4-DOF arm/gripper control via `PCA9685` with software Sudden Death Grip-Lock
  - `TechRumbleRobot/line_follower.ino` — Fully autonomous 3-IR PID line follower with MPU-6050 heading hold across the `5 cm` gap, `90°`/`45°` corner recovery, and end bars
  - `TechRumbleRobot/maze.ino` — Autonomous 3-ultrasonic wall-centering maze solver with closed-loop MPU-6050 gyro `90°`/`180°` turns (automatic timed fallback), mirrored Lane A/B, dead-end simplification, and ESP32 NVS Learn/Replay
  - `TechRumbleRobot/sumo.ino` — Autonomous Mini/Mega Sumo combat mode (`5 s` countdown, arm tuck, dohyo ring-edge escape with MPU-6050 `155°` pivot, 3-ultrasonic Search/Align/Ram)
  - **Zero `.h` or `.cpp` files allowed.**
- **Execution Architecture:** 100% **non-blocking (`millis()` / `micros()` / ISR)** loops. No `delay()` in active loops, no blocking `pulseIn()`. **No wheel encoders fitted.**

---

## 2. Locked Hardware BOM & PCB Architecture (`Full PinOut Scheme.png`)

| Subsystem | Components | Physical / Electrical Notes |
| :--- | :--- | :--- |
| **MCU** | 1× 38-Pin ESP32 DevKit V1 (`U1`, `U2`/`U3`) | Classic Bluetooth active for PS5 DualSense → **ADC2 unavailable**; all IR sensors use **ADC1 only**. Powered via `+5V → L1 (Schottky Diode) → C3 (1000 µF) → +5VIN`. ESP32 `3V3` pin left NC (`P4 PowerIN3.3V` supplies external `3V3` logic rail). |
| **Drive Motors** | 4× JGA25-370 Geared DC Motors (`M1–M4`) | 4WD skid-steer; 65 mm tires (actual OD `68 mm` per CAD). |
| **Motor Drivers** | 2× **TB6612FNG** Dual MOSFET H-Bridge (`U4` Front, `U5` Rear) | **4 completely independent channels** (`1.2 A` cont / `3.2 A` peak per ch, `20 kHz` silent LEDC PWM, `STBY = 3V3`, `VCC = 3V3`, `C1`/`C2 = 1000 µF` bulk caps on `VM`). `U4` = Front (`M1=FL`, `M2=FR`); `U5` = Rear (`M3=RL`, `M4=RR`). |
| **Servo Driver** | 1× **PCA9685** 16-Ch 12-bit I2C PWM (`J1`, `0x40`) | Shares custom I2C (`SDA=18`, `SCL=19`, `3V3` logic, `OE` NC = enabled). **Feed green `V+`/`GND` screw terminal directly from high-current external 5 V Buck Converter** (never through `J1` Pin 1!). Channels `0..3` = Base, Shoulder, Elbow, Gripper. |
| **Robotic Arm** | 4× MG996R Servos (3× Full Metal + 1× Half Metal Gripper) | Parallelogram linkage keeps parallel-jaw geared gripper level. Hard-clamped in `hardware.ino` to stay `≤ 50 cm` height (Rule 2). |
| **IMU Sensor** | 1× **MPU-6050** 6-Axis Gyro + Accel (`J2`, `0x68`) | Shares custom I2C (`SDA=18`, `SCL=19`, `3V3` powered, `AD0/XDA/XCL/INT` NC). `44 Hz` DLPF, `100 Hz` poll, non-blocking stationary gyro-Z bias calibration at boot; closed-loop Maze `90°`/`180°` turns, Line Follower `5 cm` gap heading hold, Sumo `155°` escape pivot, Ramps pitch/roll telemetry. |
| **Ultrasonics** | 3× HC-SR04 (`U9 UC1`=Front, `U10 UC2`=Left, `U11 UC3`=Right) | `+5V` powered; **3 independent TRIG/ECHO channels** (`32/33`, `23/36`, `21/22`), firing sequentially every `25 ms` (zero crosstalk!). On-PCB **`1 kΩ / (1 kΩ + 1 kΩ = 2 kΩ)` voltage dividers** (`R1–R9`) on all 3 ECHO pins (`5 V → 3.33 V`). |
| **Line Sensors** | 3× TCRT5000 IR Modules (`U6 IR1`=Left, `U7 IR2`=Center, `U8 IR3`=Right) | `3V3` powered, Pin 2 (`DO`) NC, Pin 1 (`AO`) wired to Bluetooth-safe ADC1 (`39`, `34`, `35`). |
| **Power & Safety** | 3S LiPo (`11.1–12.6 V ≤ 13.0 V` limit) + Main Fuse (Rule 9.2) + `PB-1601` Kill Switch + 5 V Buck (`P3`) + 3.3 V Reg (`P4`) + `3× 1000 µF` Caps (`C1–C3`) + Schottky (`L1`) | `PB-1601` cuts ALL 12 V power. No boost converters allowed. Fit Rule 9.2 main fuse & protective LiPo casing; tie `P1/P2` GND directly to common `GND` pour. |
| **Chassis Scoop** | Curved front plow (`kasa7a_2.SLDPRT`) | Confirm passive pushing compliance at tech inspection (Rule 8.4 / 9.1). |

---

## 3. Complete 38-Pin ESP32 DevKit V1 Pinout (Locked to `Full PinOut Scheme.png`)

> **Reserved / Untouched Pins:**
> - `GPIO 1 (TX0)` & `GPIO 3 (RX0)`: USB Serial upload & debug console (`115200` baud).
> - `GPIO 0 (BOOT)`: Untouched (only remaining unused non-flash pin).
> - `GPIO 6–11` (`CLK, D0, D1, D2, D3, CMD`): Internal SPI flash — **UNTOUCHED**.
> - **Important PCB Notes:**
>   - `GPIO 2` is **`U5 Motor2A AIN2`** (`HAS_STATUS_LED = 0` — firmware NEVER toggles `GPIO 2` as an LED! Status is shown via PS5 DualSense lightbar / Serial).
>   - `GPIO 4` is **`U5 Motor2A AIN1`** (`HAS_GRIP_SWITCH = 0` — software Sudden Death Grip-Lock protects gripper release with `L1 + Circle`!).
>   - `GPIO 12` (`MTDI`) is **`U4 Motor1B BIN2`** — TB6612FNG inputs have weak internal pull-downs keeping `IO12` LOW at boot; never add an external pull-up on `IO12` and bench-verify boot/flashing with `U4` seated.

| Peripheral | Schematic Ref | Signal Name | GPIO | Direction / Type | Notes & Safety Check |
| :--- | :---: | :--- | :---: | :--- | :--- |
| **Front-Left Motor (`U4 M1`)** | `U4 Pin 16` | `PIN_M_FL_PWM` | **25** | Output (LEDC Ch 0) | `20 kHz` 8-bit silent TB6612FNG `PWMA`. |
| | `U4 Pin 14` | `PIN_M_FL_IN1` | **27** | Output | `U4 AIN1` |
| | `U4 Pin 15` | `PIN_M_FL_IN2` | **26** | Output | `U4 AIN2` |
| **Front-Right Motor (`U4 M2`)** | `U4 Pin 10` | `PIN_M_FR_PWM` | **13** | Output (LEDC Ch 1) | `20 kHz` 8-bit silent TB6612FNG `PWMB`. |
| | `U4 Pin 12` | `PIN_M_FR_IN1` | **14** | Output | `U4 BIN1` |
| | `U4 Pin 11` | `PIN_M_FR_IN2` | **12** | Output | `U4 BIN2` *(MTDI strapping pin — no external pull-up!)*. |
| **Rear-Left Motor (`U5 M3`)** | `U5 Pin 16` | `PIN_M_RL_PWM` | **15** | Output (LEDC Ch 2) | `20 kHz` 8-bit silent TB6612FNG `PWMA`. |
| | `U5 Pin 14` | `PIN_M_RL_IN1` | **4** | Output | `U5 AIN1` *(no Grip Switch on GPIO 4!)*. |
| | `U5 Pin 15` | `PIN_M_RL_IN2` | **2** | Output | `U5 AIN2` *(no Status LED on GPIO 2!)*. |
| **Rear-Right Motor (`U5 M4`)** | `U5 Pin 10` | `PIN_M_RR_PWM` | **5** | Output (LEDC Ch 3) | `20 kHz` 8-bit silent TB6612FNG `PWMB`. |
| | `U5 Pin 12` | `PIN_M_RR_IN1` | **16** | Output | `U5 BIN1` |
| | `U5 Pin 11` | `PIN_M_RR_IN2` | **17** | Output | `U5 BIN2` |
| **Shared I2C Bus (`J1 + J2`)** | `J1.3 / J2.5` | `PIN_I2C_SDA` | **18** | I2C Data (`400 kHz`) | Shared `PCA9685` (`0x40`) + `MPU-6050` (`0x68`). |
| | `J1.4 / J2.6` | `PIN_I2C_SCL` | **19** | I2C Clock (`400 kHz`) | Shared `PCA9685` (`0x40`) + `MPU-6050` (`0x68`). |
| **TCRT5000 IR Array** | `U6 / IR1` | `PIN_IR_LEFT` | **39** | Input (ADC1_CH3 / VN) | Input-only, Bluetooth-safe ADC1; `3V3`, Pin 2 NC. |
| | `U7 / IR2` | `PIN_IR_CENTER` | **34** | Input (ADC1_CH6) | Input-only, Bluetooth-safe ADC1; `3V3`, Pin 2 NC. |
| | `U8 / IR3` | `PIN_IR_RIGHT` | **35** | Input (ADC1_CH7) | Input-only, Bluetooth-safe ADC1; `3V3`, Pin 2 NC. |
| **HC-SR04 Ultrasonics** | `U9 / UC1` | `PIN_US_FRONT_TRIG` | **32** | Output | Dedicated Front trigger (sequential phase 0). |
| | `U9 / UC1` | `PIN_US_FRONT_ECHO` | **33** | Input (ISR `CHANGE`) | `1k / (1k+1k)` divider (`R1/R2/R3` → `3.33 V`). |
| | `U10 / UC2` | `PIN_US_LEFT_TRIG` | **23** | Output | Dedicated Left trigger (sequential phase 1). |
| | `U10 / UC2` | `PIN_US_LEFT_ECHO` | **36** | Input (ISR `CHANGE`) | Input-only (VP); `1k / (1k+1k)` divider (`R6/R5/R4`). |
| | `U11 / UC3` | `PIN_US_RIGHT_TRIG` | **21** | Output | Dedicated Right trigger (sequential phase 2). |
| | `U11 / UC3` | `PIN_US_RIGHT_ECHO` | **22** | Input (ISR `CHANGE`) | `1k / (1k+1k)` divider (`R9/R8/R7` → `3.33 V`). |

---

## 4. PWM Allocation (ESP32 Core `2.0.17` LEDC + PCA9685 I2C)

| Controller / Timer | Channel | Frequency | Resolution | Assignment |
| :--- | :---: | :---: | :---: | :--- |
| **ESP32 LEDC HS Timer 0** | Ch `0` | `20,000 Hz` | `8-bit` (`0–255`) | `PIN_M_FL_PWM` (GPIO 25) — `U4 M1` Front-Left |
| **ESP32 LEDC HS Timer 0** | Ch `1` | `20,000 Hz` | `8-bit` (`0–255`) | `PIN_M_FR_PWM` (GPIO 13) — `U4 M2` Front-Right |
| **ESP32 LEDC HS Timer 1** | Ch `2` | `20,000 Hz` | `8-bit` (`0–255`) | `PIN_M_RL_PWM` (GPIO 15) — `U5 M3` Rear-Left |
| **ESP32 LEDC HS Timer 1** | Ch `3` | `20,000 Hz` | `8-bit` (`0–255`) | `PIN_M_RR_PWM` (GPIO 5) — `U5 M4` Rear-Right |
| **PCA9685 (`0x40`, I2C `18/19`)** | Ch `0` | `50 Hz` | `12-bit` (`~102–512`) | `PCA_CH_SERVO_BASE` — Arm Base (MG996R Full Metal) |
| **PCA9685 (`0x40`, I2C `18/19`)** | Ch `1` | `50 Hz` | `12-bit` (`~102–512`) | `PCA_CH_SERVO_SHOULDER` — Arm Shoulder (MG996R Full Metal) |
| **PCA9685 (`0x40`, I2C `18/19`)** | Ch `2` | `50 Hz` | `12-bit` (`~102–512`) | `PCA_CH_SERVO_ELBOW` — Arm Elbow (MG996R Full Metal) |
| **PCA9685 (`0x40`, I2C `18/19`)** | Ch `3` | `50 Hz` | `12-bit` (`~102–512`) | `PCA_CH_SERVO_GRIPPER` — Gripper (MG996R Half Metal) |
