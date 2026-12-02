# Tech-Rumble

ESP32 firmware and schematics for the **Tech Rumble 2** competition robot — **Manual / Ramps & 4-DOF Arm**, **Line Follower**, **Maze (Learn & Replay)**, and **Sumo** — built on a **38-pin ESP32 DevKit V1** custom PCB (**2× TB6612FNG**, **PCA9685**, **MPU-6050**, **3× HC-SR04**, **3× TCRT5000**).

---

## Arduino IDE Setup (Required)

### 1. Add the ESP32 Board Manager URL
Open **Arduino IDE** → **File → Preferences** (or **Arduino IDE → Settings** on macOS), and paste the following URL into **Additional Boards Manager URLs**:

```text
https://espressif.github.io/arduino-esp32/package_esp32_index.json
```

*(If you already have other URLs listed, separate them with a comma or put each on a new line.)*

### 2. Install ESP32 Arduino Core `2.0.17` (CRITICAL — Do NOT Use `3.x`)
1. Open **Tools → Board → Boards Manager...**
2. Search for **`esp32`** by **Espressif Systems**.
3. Select version **`2.0.17`** from the version dropdown and click **Install**.
   - > **Why `2.0.17`?** The firmware uses ESP32 Core `2.x` LEDC APIs (`ledcSetup`, `ledcAttachPin`, `ledcWrite`) and the `ps5-esp32` Classic Bluetooth library, which breaks on Core `3.x`.

### 3. Board & Port Settings
- **Board:** `DOIT ESP32 DEVKIT V1` (or `ESP32 Dev Module`)
- **Upload Speed:** `921600` (drop to `115200` if flashing fails)
- **Serial Monitor Baud Rate:** `115200`

### 4. Required Libraries (Only 1 External Install!)
- **`ps5-esp32`** by **`rodneybakiskan`** (`https://github.com/rodneybakiskan/ps5-esp32`, header `<ps5Controller.h>`) — download ZIP → **Sketch → Include Library → Add .ZIP Library...**
- Built into ESP32 Core `2.0.17` (no extra install needed): **`Wire`** (drives both `PCA9685` & `MPU-6050` directly!) and **`Preferences`** (NVS Maze Replay)

---

## Sketch Structure (`TechRumbleRobot/`)

Open `TechRumbleRobot/TechRumbleRobot.ino` in Arduino IDE; all 6 flat `.ino` tabs load automatically:

| File | Responsibility |
| :--- | :--- |
| `TechRumbleRobot.ino` | Main state machine, mode dispatcher, PS5 DualSense watchdog, global constants & structs |
| `hardware.ino` | Isolated HAL — 2× `TB6612FNG` (`20 kHz` 4-ch LEDC), shared I2C (`IO18/IO19`) for `PCA9685` (`0x40`) servos & `MPU-6050` (`0x68`) IMU, 3× HC-SR04 ISRs, 3× TCRT5000 ADC1 IR, Serial bench-test (`?`) |
| `manual.ino` | PS5 DualSense arcade drive (Ramps / Loading Zone) & 4-DOF arm/gripper via `PCA9685` with Sudden Death Grip-Lock |
| `line_follower.ino` | Autonomous 3-IR PID line follower, MPU-6050 heading-held `5 cm` gap bridge, `90°`/`45°` corner recovery |
| `maze.ino` | Autonomous 3-ultrasonic wall-centering maze solver with closed-loop MPU-6050 gyro `90°`/`180°` turns (timed fallback), Lane A/B, dead-end simplification, NVS Learn & Replay |
| `sumo.ino` | Autonomous Sumo mode (`5 s` countdown, arm tuck, dohyo ring-edge escape with MPU-6050 `155°` pivot, 3-US Search/Align/Ram) |

---

## Project Documentation & Schematics
- `Full PinOut Scheme.png` — Complete PCB & 38-pin ESP32 schematic diagram
- `CONTEXT.md` — Locked hardware BOM, full 38-pin ESP32 pinout, TB6612FNG + PCA9685 + MPU-6050 wiring
- `RULES_CHECKLIST.md` — Tech Rumble 2 rulebook & arena constraints checklist
- `IMPLEMENTATION_PLAN.md` — Phased firmware architecture & verification plan
- `STATUS.md` — Current build progress & bench calibration checklist
