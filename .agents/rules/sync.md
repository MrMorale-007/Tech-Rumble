---
trigger: always_on
---

# Tech Rumble 2 — Workspace Rules (`BAWADAAK/`)

Before editing code in `/home/goodkid/Desktop/Tech Rumble/BAWADAAK/`, read:

1. `CONTEXT.md` — Live verified ESP32 DevKit V1 pinout and hardware setup.
2. `RULES_CHECKLIST.md` — Tech Rumble 2 competition rules and safety limits.
3. `IMPLEMENTATION_PLAN.md` — Step-by-step build roadmap.
4. `STATUS.md` — Completed steps and next bench test.
5. `BAWADAAK/hardware.ino` — Single source of truth for all GPIO, sensor, and ISR definitions.

## Non-Negotiable Engineering Constraints

- **Active Sketch Only:** Work strictly inside `/home/goodkid/Desktop/Tech Rumble/BAWADAAK/` using flat `.ino` tabs only (`BAWADAAK.ino`, `hardware.ino`, plus future mode `.ino` tabs when requested). **Zero `.h` or `.cpp` files.**
- **Target Stack:** 38-Pin ESP32 DevKit V1 on **ESP32 Arduino Core `2.0.17`** + **`PS4Controller` (`aed3`, `<PS4Controller.h>`, Host MAC `f4:c8:8a:4a:b6:08`)**.
- **Pure Digital Motors & IR:**
  - Motors use pure `digitalWrite` (`HIGH`/`LOW`) on the 8 direction pins (`FL: 27/26`, `FR: 14/12`, `RL: 4/2`, `RR: 16/17`) — **no motor PWM / LEDC**.
  - IR sensors (`39, 34, 35`) use pure `digitalRead` (`HIGH`/`LOW`) — **no `analogRead`**.
- **Hardware Isolation:** All `pinMode`, `digitalWrite`, `digitalRead`, I2C (`Wire`), and `IRAM_ATTR` ISR code MUST stay strictly inside `BAWADAAK/hardware.ino`.
- **Non-Blocking Execution:** 100% `millis()` / `micros()` / ISR. Never use `delay()` or `pulseIn()`.
- **Competition Safety Invariants:**
  - Never process PS4 drive commands during autonomous Line Follower or autonomous Maze modes (Rule 4).
  - When robotic arm servos are added, enforce `<= 50 cm` height limits and never drop gripper holding torque on PS4 disconnect.
- **GitHub Push Policy:** **Do NOT commit or push to GitHub** until the user explicitly says we are finished and asks to upload to GitHub. Keep `STATUS.md` updated as steps progress.
