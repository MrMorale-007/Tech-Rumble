# Tech Rumble 2 — Active Hardware & Firmware Context (`BAWADAAK/`)

> **Reference Schematic:** [Full PinOut Scheme.png](file:///home/goodkid/Desktop/Tech%20Rumble/Full%20PinOut%20Scheme.png) *(Note: live bench wiring overrides listed below take precedence!)*

## 1. Active Stack & Sketch Structure
- **Active Sketch Folder:** `/home/goodkid/Desktop/Tech Rumble/BAWADAAK/`
  - [BAWADAAK.ino](file:///home/goodkid/Desktop/Tech%20Rumble/BAWADAAK/BAWADAAK.ino) — Non-blocking `50 Hz` main loop, **`Triangle` Ultrasonic Auto (Purple LED)** & **`Square` IR Line Follower (Yellow LED)** mode switchers (Rule 4 stick lockout in Auto), PS4 DualShock 4 watchdog, and pure digital Arcade 2-Stick manual drive.
  - [hardware.ino](file:///home/goodkid/Desktop/Tech%20Rumble/BAWADAAK/hardware.ino) — **Single source of truth** for all GPIO, pure digital H-bridge motors, 3-channel `IRAM_ATTR` ultrasonic ISRs, 3-channel digital IR reads, raw `<Wire.h>` 3-Axis MPU-6050 IMU (`SDA=18, SCL=19 @ 100 kHz`), and Serial bench tools (`?`, `g`, `c`, `i`, `u`, `r`, `p`, `s`, `m`, `x`).
  - [ultrasonic_auto.ino](file:///home/goodkid/Desktop/Tech%20Rumble/BAWADAAK/ultrasonic_auto.ino) — High-speed reactive 3-ultrasonic + closed-loop 3-Axis MPU-6050 (`90°`/`180°`) autonomous navigation.
  - [line_follower.ino](file:///home/goodkid/Desktop/Tech%20Rumble/BAWADAAK/line_follower.ino) — Pure digital 3-IR autonomous line follower (`5 cm` gap bridge, `90°`/`45°` corner recovery, End-Bar brake & stop).
  - [robot_arm.ino](file:///home/goodkid/Desktop/Tech%20Rumble/BAWADAAK/robot_arm.ino) — **ON HOLD (`#define ENABLE_ROBOT_ARM 0`)**: Converted 6-servo PCA9685 robotic arm (channels `{0, 4, 8, 9, 10, 11}` @ `60 Hz`, `150..600` ticks, non-blocking pose save/play/loop + PS4 jogging + Sudden Death Grip-Lock).
  - **Zero `.h` or `.cpp` files.**
- **MCU Board:** 38-Pin ESP32 DevKit V1 (`DOIT ESP32 DEVKIT V1`)
- **Arduino Core:** **ESP32 Arduino Core `2.0.17` (`2.x`)**
  - Boards Manager URL: `https://espressif.github.io/arduino-esp32/package_esp32_index.json`
- **Wireless Controller:** Sony PS4 DualShock 4 (`00:1F:E2:92:37:68`) via **`PS4Controller` (`aed3`, `<PS4Controller.h>`)**
  - Host/Master MAC passed to `PS4.begin()`: **`f4:c8:8a:4a:b6:08`** (matches laptop adapter `maadcity` already stored inside the controller — turn laptop Bluetooth OFF, then press **PS** once!)
- **Execution Model:** 100% non-blocking (`millis()` / `micros()` / `IRAM_ATTR` ISR). Zero `delay()`, zero `pulseIn()`.

---

## 2. Live Verified ESP32 Pinout (`BAWADAAK/hardware.ino`)

### A. Drive Motors — Pure Digital `HIGH`/`LOW` (NO PWM!)
`PWMA`/`PWMB` (`ENA`/`ENB`) are tied high on hardware, so **no PWM / LEDC pins (`25, 13, 15, 5`) are used**. Each wheel uses 2 digital direction pins (`HIGH/LOW` = Forward, `LOW/HIGH` = Reverse, `LOW/LOW` = Stop/Coast, `HIGH/HIGH` = Short-Brake):

| Wheel | Signal | GPIO | Notes |
| :--- | :--- | :---: | :--- |
| **Front-Left (`FL`)** | `PIN_M_FL_IN1` / `PIN_M_FL_IN2` | **27 / 26** | Flip `MOTOR_FL_INVERT` if reversed |
| **Front-Right (`FR`)** | `PIN_M_FR_IN1` / `PIN_M_FR_IN2` | **14 / 12** | `GPIO 12` is MTDI boot pin — never add external pull-up |
| **Rear-Left (`RL`)** | `PIN_M_RL_IN1` / `PIN_M_RL_IN2` | **4 / 2** | **Never** use `GPIO 2` as a status LED! |
| **Rear-Right (`RR`)** | `PIN_M_RR_IN1` / `PIN_M_RR_IN2` | **16 / 17** | Flip `MOTOR_RR_INVERT` if reversed |

### B. 3× HC-SR04 Ultrasonic Sensors (Remapped & Bench-Verified)
Sequential 3-phase triggering every `25 ms` (zero acoustic crosstalk) + `IRAM_ATTR` `CHANGE` echo interrupts + 3-sample median filter (`1k / 2k` voltage dividers on ECHO -> `3.33 V`):

| Sensor Position | `TRIG` GPIO | `ECHO` GPIO | Notes |
| :--- | :---: | :---: | :--- |
| **Front** | **21** | **22** | Phase 0 (verified live via `u`) |
| **Left** | **32** | **33** | Phase 1 (verified live via `u`) |
| **Right** | **23** | **36** | Phase 2 (`VP` input-only, verified live via `u`) |

### C. 3× Digital IR Sensors (`digitalRead` `HIGH`/`LOW` — NO ADC!)
3-pin digital comparator IR modules (`LM393` / `FC-51` / `HW-201`) sampled at `200 Hz` via `digitalRead`:

| Sensor Position | `OUT` GPIO | Notes |
| :--- | :---: | :--- |
| **Left** | **39** | Input-only (`VN`) |
| **Center** | **34** | Input-only |
| **Right** | **35** | Input-only |

- Default polarity: `HIGH (1)` = `BLACK`, `LOW (0)` = `WHITE` (toggle live with `p` in Serial Monitor or `s_hwIrBlackIsHigh` in `hardware.ino`).

### D. Shared I2C Bus (`SDA = 18`, `SCL = 19`) — MPU-6050 Active + 6-Servo PCA9685 Ready (On Hold)
- **MPU-6050 6-Axis IMU (`0x68` / `0x69`):** Active on `SDA = GPIO 18`, `SCL = GPIO 19` (`100 kHz`, `15 ms` timeout, raw `<Wire.h>`, `100 Hz` 3D turn integration + stationary boot calibration).
- **PCA9685 16-Channel Servo Driver (`0x40`, On Hold via `#define ENABLE_ROBOT_ARM 0`):** Shares `SDA = GPIO 18`, `SCL = GPIO 19` (`100 kHz` I2C, `60 Hz` PWM prescale `101`, `150..600` ticks for `0°..180°`, default `375` ticks = `90°`) driving the **6-Servo Robotic Arm** on exact channels **`{ 0, 4, 8, 9, 10, 11 }`**.
- **Untouched System Pins:** `GPIO 1/3` (USB Serial `115200`), `GPIO 0` (BOOT), `GPIO 6–11` (SPI Flash).
