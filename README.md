# Tech Rumble 2 — `BAWADAAK` Robot Firmware

Step-by-step ESP32 firmware for the **Tech Rumble 2** robot inside `/home/goodkid/Desktop/Tech Rumble/BAWADAAK/`.

---

## 1. Arduino IDE Setup

1. **Boards Manager URL** (**File → Preferences → Additional Boards Manager URLs**):
   ```text
   https://espressif.github.io/arduino-esp32/package_esp32_index.json
   ```
2. **ESP32 Core Version:** Install **`esp32` by Espressif Systems version `2.0.17`** (**do NOT use `3.x`**, which breaks `PS4Controller` Classic Bluetooth).
3. **Board & Serial:**
   - **Board:** `DOIT ESP32 DEVKIT V1`
   - **Serial Monitor:** `115200` baud
4. **Required Library:**
   - **`PS4Controller`** by **`aed3`** (`<PS4Controller.h>`, already installed in `~/Arduino/libraries/PS4Controller`)
   - **How to connect PS4 controller:** Turn **OFF** Bluetooth on your laptop (`maadcity`, do **not** unpair), power on ESP32 (`PS4.begin("f4:c8:8a:4a:b6:08")`), and press **ONLY the PS button** once on the controller.

---

## 2. Active Sketch Files (`BAWADAAK/`)

Open [BAWADAAK.ino](file:///home/goodkid/Desktop/Tech%20Rumble/BAWADAAK/BAWADAAK.ino) in Arduino IDE (loads both `.ino` tabs automatically):

| File | Purpose |
| :--- | :--- |
| [BAWADAAK.ino](file:///home/goodkid/Desktop/Tech%20Rumble/BAWADAAK/BAWADAAK.ino) | `50 Hz` loop, **`Triangle` Ultrasonic Auto (Purple)** & **`Square` IR Line Follower (Yellow)** switchers (Rule 4 stick lockout), PS4 fail-safe, digital Manual drive (**Green**) |
| [hardware.ino](file:///home/goodkid/Desktop/Tech%20Rumble/BAWADAAK/hardware.ino) | Isolated GPIO/I2C/ISR layer: 8 digital motor pins (`27/26`, `14/12`, `4/2`, `16/17`), 3× HC-SR04 ISRs (`21/22`, `32/33`, `23/36`), 3× Digital IRs (`39`, `34`, `35`), 3-Axis MPU-6050 (`18/19`), Serial bench menu |
| [ultrasonic_auto.ino](file:///home/goodkid/Desktop/Tech%20Rumble/BAWADAAK/ultrasonic_auto.ino) | Full-speed 3-ultrasonic corridor centering + front-wall brake + closed-loop 3-Axis MPU-6050 `90°` / `180°` turns |
| [line_follower.ino](file:///home/goodkid/Desktop/Tech%20Rumble/BAWADAAK/line_follower.ino) | Pure digital 3-IR line follower (`5 cm` gap bridge, `90°`/`45°` corner spot-turns, End-Bar brake & stop) |
| [robot_arm.ino](file:///home/goodkid/Desktop/Tech%20Rumble/BAWADAAK/robot_arm.ino) | **ON HOLD (`#define ENABLE_ROBOT_ARM 0`)**: Converted 6-servo PCA9685 arm (`Ch {0, 4, 8, 9, 10, 11}` @ `60 Hz`, PS4 jog, pose save/play, Sudden Death Grip-Lock) |

---

## 3. Serial Monitor Bench Commands (`115200` baud)

| Command | Action |
| :---: | :--- |
| `?` or `h` | Show help menu |
| `g` | Toggle 5 Hz **MPU-6050 Gyro** live monitor (`Yaw deg + Rate dps`) |
| `c` | Recalibrate MPU-6050 stationary bias & zero Yaw |
| `i` | Scan I2C bus on `SDA=18, SCL=19` (`0x68` MPU-6050 / `0x40` PCA9685) |
| `r` | Toggle 5 Hz **Digital IR** live monitor (`Left 39 \| Center 34 \| Right 35`) |
| `p` | Flip Digital IR black/white polarity (`HIGH = BLACK` ↔ `LOW = BLACK`) |
| `u` | Toggle 5 Hz **Ultrasonic** live distance monitor (`Front 21/22 \| Left 32/33 \| Right 23/36`) |
| `s` | Toggle 5 Hz **Full Telemetry** (`Mode + Sticks + Motors + US + IR + Yaw`) |
| `m` | Spin each wheel forward one by one (`FL → FR → RL → RR`) |
| `x` | Immediate emergency motor STOP |
