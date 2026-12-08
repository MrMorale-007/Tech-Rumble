# Tech Rumble 2 — Project Status (`BAWADAAK/`)

**Last Updated:** 2026-12-08  
**Active Sketch:** `/home/goodkid/Desktop/Tech Rumble/BAWADAAK/` ([BAWADAAK.ino](file:///home/goodkid/Desktop/Tech%20Rumble/BAWADAAK/BAWADAAK.ino) + [hardware.ino](file:///home/goodkid/Desktop/Tech%20Rumble/BAWADAAK/hardware.ino) + [ultrasonic_auto.ino](file:///home/goodkid/Desktop/Tech%20Rumble/BAWADAAK/ultrasonic_auto.ino) + [line_follower.ino](file:///home/goodkid/Desktop/Tech%20Rumble/BAWADAAK/line_follower.ino) + [robot_arm.ino](file:///home/goodkid/Desktop/Tech%20Rumble/BAWADAAK/robot_arm.ino))  
**Current Stage:** Step 5 Active for Bench Test (`Square` = IR Line Follower) + Step 6 6-Servo Arm Converted & **ON HOLD (`#define ENABLE_ROBOT_ARM 0`)** — *GitHub pushes paused until firmware is finished.*

---

## Completed & Verified

- [x] **PS4 DualShock 4 Migration (2026-12-07):** Switched wireless stack to **`PS4Controller` (`<PS4Controller.h>`)** using saved Host MAC **`f4:c8:8a:4a:b6:08`** (`maadcity`).
- [x] **Step 1 — Pure Digital Car Movement:**
  - Pure `digitalWrite` (`HIGH`/`LOW`) on `FL(27,26)`, `FR(14,12)`, `RL(4,2)`, `RR(16,17)` (zero PWM/LEDC).
  - Arcade 2-Stick 8-direction mix (`LStickY` + `RStickX`), `L3` short-brake, `Share` pause, and instant disconnect fail-safe.
- [x] **Step 2 — 3× HC-SR04 Ultrasonics (Verified on Hardware):**
  - Remapped & confirmed live via Serial `'u'`: **Front = `21/22`**, **Left = `32/33`**, **Right = `23/36`**.
- [x] **Step 3 — 3× Digital IR Sensors:**
  - Pure `digitalRead` (`HIGH`/`LOW`) at `200 Hz` on **Left = `39`**, **Center = `34`**, **Right = `35`** (`r` monitor, `p` polarity flip).
- [x] **Step 4 — High-Speed Ultrasonic + 3-Axis MPU-6050 Autonomous Mode (`Triangle` = Purple LED):**
  - Raw `<Wire.h>` **3-Axis MPU-6050** driver on `SDA = 18`, `SCL = 19` (`100 kHz`, auto-retry & swapped-pin check, 3D turn angle $\sqrt{\omega_x^2 + \omega_y^2 + \omega_z^2}$).
  - [ultrasonic_auto.ino](file:///home/goodkid/Desktop/Tech%20Rumble/BAWADAAK/ultrasonic_auto.ino): `12 cm` Left/Right avoidance, `85 ms` short-brake at `Front <= 18 cm`, `160 ms` settle, `<= 22 cm` dead-end `180°` U-turn, closed-loop MPU `90°`/`180°` turns.
- [x] **Step 5 — Pure Digital 3-IR Autonomous Line Follower (`Square` = Yellow LED):**
  - Added [line_follower.ino](file:///home/goodkid/Desktop/Tech%20Rumble/BAWADAAK/line_follower.ino): `800 ms` start-bar pass-through, `010` full straight, `110`/`011` smooth arc turns (`FWD + STOP`), `100`/`001` sharp `90°`/`45°` corner spot turns (`REV + FWD`), `450 ms` straight `5 cm` white gap bridge, `2200 ms` Ring-Out stop fail-safe, and debounced `111` End-Bar `100 ms` short-brake & stop.
  - Added **`Square`** button toggle (**Yellow LED**) in [BAWADAAK.ino](file:///home/goodkid/Desktop/Tech%20Rumble/BAWADAAK/BAWADAAK.ino) with strict Rule 4 PS4 stick lockout.
- [x] **Step 6 Prep — 6-Servo PCA9685 Robotic Arm Converted to ESP32 & Put ON HOLD (`#define ENABLE_ROBOT_ARM 0`):**
  - Converted `Arduino_robot_arm_bluetooth.ino` into [robot_arm.ino](file:///home/goodkid/Desktop/Tech%20Rumble/BAWADAAK/robot_arm.ino) + raw `<Wire.h>` PCA9685 driver in [hardware.ino](file:///home/goodkid/Desktop/Tech%20Rumble/BAWADAAK/hardware.ino) (`0x40` @ `60 Hz`, channels `{0, 4, 8, 9, 10, 11}`, `150..600` ticks, zero `SoftwareSerial`, zero `Adafruit_PWMServoDriver`, zero `delay()`).
  - Removed `Arduino_robot_arm_bluetooth.ino` from `BAWADAAK/` so Arduino IDE compiles cleanly with zero duplicate `setup()`/`loop()` errors.
  - Verified both `ENABLE_ROBOT_ARM == 0` (zero `0x40` I2C traffic) and `ENABLE_ROBOT_ARM == 1` under `g++ -Wall -Wextra -Werror`.

---

## Next Step
- [ ] Upload `BAWADAAK.ino` (with `#define ENABLE_ROBOT_ARM 0`), test & approve **`Square` (IR Line Follower — Yellow LED)** on the black line (`r` to monitor IRs, `p` to flip polarity if needed).
- [ ] Once IR Line Follower is approved, flip `#define ENABLE_ROBOT_ARM 1` in [BAWADAAK.ino](file:///home/goodkid/Desktop/Tech%20Rumble/BAWADAAK/BAWADAAK.ino) to activate and test the **6-Servo PCA9685 Robotic Arm** last.
