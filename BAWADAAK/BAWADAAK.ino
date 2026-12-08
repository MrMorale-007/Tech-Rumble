/*
 * ============================================================================
 *  Tech Rumble 2 — Step 5: PS4 Manual <-> Ultrasonic Auto <-> IR Line Follower
 *  File: BAWADAAK/BAWADAAK.ino
 *
 *  TARGET STACK:
 *   - Board:       38-Pin ESP32 DevKit V1 (DOIT ESP32 DEVKIT V1)
 *   - Core:        ESP32 Arduino Core 2.0.17
 *   - Controller:  Sony PS4 DualShock 4 via PS4Controller (aed3)
 *   - Motors:      Pure Digital ON/OFF (digitalWrite HIGH/LOW only — NO PWM!
 *                  FL 27/26, FR 14/12, RL 4/2, RR 16/17)
 *   - Ultrasonics: 3x HC-SR04 (Front 21/22, Left 32/33, Right 23/36 — ISR)
 *   - IR Sensors:  3x Digital IR Modules (digitalRead HIGH/LOW — Left 39, Center 34, Right 35)
 *   - IMU:         3-Axis MPU-6050 on I2C (SDA=18, SCL=19 @ 100 kHz)
 *   - Robot Arm:   6-Servo PCA9685 (0x40, Ch {0,4,8,9,10,11} @ 60 Hz) — ON HOLD
 *                  (Set ENABLE_ROBOT_ARM to 1 below after IR Line Follower is approved!)
 *   - Structure:   Flat .ino tabs (BAWADAAK.ino + hardware.ino + ultrasonic_auto.ino
 *                  + line_follower.ino + robot_arm.ino)
 *   - Isolation:   ZERO GPIO, I2C, or ISR calls here — all hardware lives
 *                  strictly inside hardware.ino.
 *   - Timing:      100% non-blocking millis() / micros() / ISR scheduling.
 *
 *  HOW TO CONNECT PS4 CONTROLLER:
 *   1. Turn OFF Bluetooth on your laptop ("maadcity") — do NOT unpair/remove!
 *   2. Power on the ESP32 (keep car still ~1 s for MPU-6050 calibration).
 *   3. Press ONLY the PS button once on the PS4 controller (do NOT hold Share+PS).
 *   4. Lightbar turns solid GREEN and rumbles when connected!
 *
 *  PS4 DUALSHOCK 4 CONTROLS:
 *   - TRIANGLE (tap) : Toggle ULTRASONIC + MPU-6050 AUTO (Purple LED) <-> MANUAL (Green LED)
 *   - SQUARE   (tap) : Toggle IR LINE FOLLOWER AUTO      (Yellow LED) <-> MANUAL (Green LED)
 *                      (Rule 4: ALL PS4 sticks/drive inputs are 100% locked out in Auto modes!)
 *   - Share    (tap) : Emergency Safe Pause -> Stops motors & enters Paused Manual (Blue LED)
 *
 *   In MANUAL Mode (Green LED):
 *   - Left Stick Y   : Forward / Reverse
 *   - Right Stick X  : Spot Turn Left/Right (when LStick centered), OR
 *                      Smooth Arc Turn (when combined with Forward/Reverse)
 *   - L3 (hold)      : Active H-Bridge Short-Brake (IN1=HIGH, IN2=HIGH)
 * ============================================================================
 */

#include <Wire.h>
#include <PS4Controller.h>

// ============================================================================
//  1. CONFIGURATION & MODE CONSTANTS
// ============================================================================

// ROBOT ARM HOLD SWITCH:
//   0 = ON HOLD (disabled while testing & approving IR Line Follower first!)
//   1 = ENABLED (activates 6-Servo PCA9685 Robotic Arm on I2C 0x40)
#define ENABLE_ROBOT_ARM 0

// Host/Master Bluetooth MAC address stored inside the PS4 DualShock 4
static const char* PS4_HOST_MAC_ADDRESS = "f4:c8:8a:4a:b6:08";

// Operating modes (primitive uint8_t for Arduino IDE auto-prototyper safety)
#define DRIVE_MODE_MANUAL   0   // Green LED  (Blue when paused)
#define DRIVE_MODE_AUTO_US  1   // Purple LED (Triangle: 3x Ultrasonic + MPU-6050)
#define DRIVE_MODE_AUTO_IR  2   // Yellow LED (Square:   3x Digital IR Line Follower)

// Non-blocking loop intervals
static const uint32_t CONTROL_TICK_MS     = 20UL;   // 50 Hz controller & autonomous update
static const uint32_t PS4_FEEDBACK_MIN_MS = 250UL;  // Rate-limit DualShock 4 LED/rumble packets

// Stick activation threshold (-128..+127) for clean ON/OFF switching in Manual mode
static const int      STICK_THRESHOLD     = 40;     // ~31% stick deflection required

// ============================================================================
//  2. HARDWARE.INO & AUTONOMOUS TAB PROTOTYPES
// ============================================================================

void initHardware();
void updateHardware(uint32_t nowMs);

// Pure Digital Motors: dir > 0 = FORWARD, dir < 0 = REVERSE, dir == 0 = STOP
void setMotorDir(int8_t leftDir, int8_t rightDir);
void setMotorDir4(int8_t flDir, int8_t frDir, int8_t rlDir, int8_t rrDir);
void stopMotorsImmediate();
void brakeMotorsImmediate();

// 3x HC-SR04 Ultrasonics (Front=21/22, Left=32/33, Right=23/36 — filtered cm)
void readUltrasonics(float &frontCm, bool &frontValid,
                     float &leftCm,  bool &leftValid,
                     float &rightCm, bool &rightValid);

// 3x Digital IR Sensors (Left=39, Center=34, Right=35 — raw 0/1 + 3-bit black mask)
void readIrSensors(uint8_t &pinLeft, uint8_t &pinCenter, uint8_t &pinRight, uint8_t &irMask);

// MPU-6050 IMU (SDA=18, SCL=19 — 3D turn angle & signed Z-yaw in degrees)
void readImu(float &yawDeg, float &turnAccumDeg, float &omegaDps, bool &imuOnline, bool &imuCalibrated);
void resetImuYaw();
void resetImuTurnAngle();
void startImuCalibration();

// Autonomous Ultrasonic + MPU-6050 Navigation (ultrasonic_auto.ino)
void initUltrasonicAuto(uint32_t nowMs);
void runUltrasonicAuto(uint32_t nowMs,
                       float frontCm, bool frontValid,
                       float leftCm,  bool leftValid,
                       float rightCm, bool rightValid,
                       float turnAccumDeg, bool imuOnline, bool imuCalibrated);

// Autonomous Digital IR Line Follower (line_follower.ino)
void initLineFollowerAuto(uint32_t nowMs);
void runLineFollowerAuto(uint32_t nowMs, uint8_t irMask);

#if ENABLE_ROBOT_ARM
// 6-Servo PCA9685 Robotic Arm (hardware.ino + robot_arm.ino — ON HOLD when 0)
void setArmServoTargetTicks(uint8_t servoIdx, uint16_t ticks);
void setArmServoAngleDeg(uint8_t servoIdx, int deg);
uint16_t getArmServoTargetTicks(uint8_t servoIdx);
uint16_t getArmServoCurrentTicks(uint8_t servoIdx);
bool areAllArmServosAtTarget();
void freezeArmServosInPlace();
void saveCurrentArmPose();
void startPlayingArmPoses();
void stopPlayingArmPoses();
void setArmLoopPlayback(bool enableLoop);
void resetArmPoses();
void initRobotArm(uint32_t nowMs);
void updateRobotArmManual(uint32_t nowMs, bool ps4Connected);
#endif

// Serial Bench & Live Telemetry (hardware.ino)
bool isBenchMotorTestRunning();
void cancelBenchTest();
void handleSerialBench(uint32_t nowMs, bool ps4Connected, uint8_t driveMode, bool drivePaused, int8_t rawLY, int8_t rawRX);

// ============================================================================
//  3. RUNTIME STATE
// ============================================================================

static volatile bool g_ps4DisconnectFlag = false;

static bool     s_ps4Connected       = false;
static bool     s_ps4WasConnected    = false;
static uint8_t  s_driveMode          = DRIVE_MODE_MANUAL;
static bool     s_drivePaused        = false; // Safe Pause inside Manual mode (Share button)
static bool     s_prevTriangleBtn    = false;
static bool     s_prevSquareBtn      = false;
static bool     s_prevShareBtn       = false;
static uint32_t s_lastControlTickMs  = 0;

// Latest sensor snapshots (refreshed every 20 ms tick)
static float    s_appUsFrontCm       = 400.0f;
static float    s_appUsLeftCm        = 400.0f;
static float    s_appUsRightCm       = 400.0f;
static bool     s_appUsFrontValid    = false;
static bool     s_appUsLeftValid     = false;
static bool     s_appUsRightValid    = false;

static uint8_t  s_appIrLeft          = 0;
static uint8_t  s_appIrCenter        = 0;
static uint8_t  s_appIrRight         = 0;
static uint8_t  s_appIrMask          = 0;

static float    s_appImuYawDeg       = 0.0f;
static float    s_appImuTurnDeg      = 0.0f;
static float    s_appImuOmegaDps     = 0.0f;
static bool     s_appImuOnline       = false;
static bool     s_appImuCalibrated   = false;

// DualShock 4 Lightbar & Rumble rate-limiter state
static uint8_t       s_ledR = 0, s_ledG = 0, s_ledB = 0;
static uint8_t       s_rumbleSmall = 0, s_rumbleLarge = 0;
static uint32_t      s_rumbleEndMs      = 0;
static volatile bool s_ps4FeedbackDirty = false;
static uint32_t      s_lastPs4SendMs    = 0;

// ============================================================================
//  4. PS4 BLUETOOTH CALLBACKS (Core 0 Safe — Flags Only!)
// ============================================================================

void onPs4Connect() {
  s_ps4FeedbackDirty = true;
}

void onPs4Disconnect() {
  g_ps4DisconnectFlag = true;
}

// ============================================================================
//  5. DUALSHOCK 4 FEEDBACK, MODE SWITCHER & MANUAL DRIVE
// ============================================================================

static void triggerRumble(uint8_t smallMotor, uint8_t largeMotor, uint32_t durationMs, uint32_t nowMs) {
  s_rumbleSmall      = smallMotor;
  s_rumbleLarge      = largeMotor;
  s_rumbleEndMs      = nowMs + durationMs;
  s_ps4FeedbackDirty = true;
}

static void refreshLightbar() {
  // Purple = Ultrasonic Auto, Yellow = IR Line Follower, Blue = Paused, Green = Manual
  uint8_t r = 0, g = 120, b = 0;
  if (s_driveMode == DRIVE_MODE_AUTO_US) {
    r = 120; g = 0;   b = 140; // Purple = Ultrasonic + MPU-6050 Auto
  } else if (s_driveMode == DRIVE_MODE_AUTO_IR) {
    r = 140; g = 100; b = 0;   // Yellow = Digital IR Line Follower Auto
  } else if (s_drivePaused) {
    r = 0;   g = 0;   b = 120; // Blue   = Safe Pause
  }

  if (r != s_ledR || g != s_ledG || b != s_ledB) {
    s_ledR             = r;
    s_ledG             = g;
    s_ledB             = b;
    s_ps4FeedbackDirty = true;
  }
}

static void servicePs4Feedback(uint32_t nowMs) {
  if (!s_ps4Connected) {
    return;
  }
  if (s_rumbleEndMs != 0 && (int32_t)(nowMs - s_rumbleEndMs) >= 0) {
    s_rumbleSmall      = 0;
    s_rumbleLarge      = 0;
    s_rumbleEndMs      = 0;
    s_ps4FeedbackDirty = true;
  }
  if (s_ps4FeedbackDirty && (nowMs - s_lastPs4SendMs >= PS4_FEEDBACK_MIN_MS)) {
    PS4.setLed(s_ledR, s_ledG, s_ledB);
    PS4.setRumble(s_rumbleSmall, s_rumbleLarge);
    PS4.sendToController();
    s_lastPs4SendMs    = nowMs;
    s_ps4FeedbackDirty = false;
  }
}

static void updateConnectionWatchdog(uint32_t nowMs) {
  bool connectedNow = PS4.isConnected();
  if (g_ps4DisconnectFlag) {
    g_ps4DisconnectFlag = false;
    connectedNow        = false;
  }
  s_ps4Connected = connectedNow;

  // Newly connected
  if (connectedNow && !s_ps4WasConnected) {
    cancelBenchTest();
    s_prevTriangleBtn = PS4.Triangle();
    s_prevSquareBtn   = PS4.Square();
    s_prevShareBtn    = PS4.Share();
    if (s_driveMode == DRIVE_MODE_MANUAL) {
      stopMotorsImmediate();
      s_drivePaused = false;
    }
    refreshLightbar();
    triggerRumble(90, 0, 160, nowMs);
    Serial.println(F("[PS4] CONNECTED (TRIANGLE = Ultrasonic Auto | SQUARE = IR Line Follower)."));
  }

  // Disconnected fail-safe:
  if (!connectedNow && s_ps4WasConnected) {
    if (s_driveMode == DRIVE_MODE_MANUAL) {
      stopMotorsImmediate();
      Serial.println(F("[FAILSAFE] PS4 DISCONNECTED in Manual -> Motors STOPPED."));
    } else {
      // Rule 4: Autonomous modes continue legally across the arena if BT drops briefly
      Serial.println(F("[FAILSAFE] PS4 DISCONNECTED -> Autonomous mode continuing."));
    }
  }

  s_ps4WasConnected = connectedNow;
}

static void switchMode(uint8_t nextMode, uint32_t nowMs) {
  cancelBenchTest();
  stopMotorsImmediate();
  s_driveMode   = nextMode;
  s_drivePaused = false;

  if (nextMode == DRIVE_MODE_AUTO_US) {
    initUltrasonicAuto(nowMs);
    refreshLightbar();
    triggerRumble(0, 160, 200, nowMs);
    Serial.println(F("[MODE] -> ULTRASONIC AUTO (Purple LED | PS4 sticks LOCKED OUT)."));
  } else if (nextMode == DRIVE_MODE_AUTO_IR) {
    initLineFollowerAuto(nowMs);
    refreshLightbar();
    triggerRumble(160, 80, 200, nowMs);
    Serial.println(F("[MODE] -> IR LINE FOLLOWER (Yellow LED | PS4 sticks LOCKED OUT)."));
  } else {
    refreshLightbar();
    triggerRumble(110, 0, 150, nowMs);
    Serial.println(F("[MODE] -> MANUAL (Green LED | PS4 sticks ACTIVE)."));
  }
}

static void updateModeButtons(uint32_t nowMs) {
  if (!s_ps4Connected) {
    return;
  }

  const bool triangleNow = PS4.Triangle();
  const bool squareNow   = PS4.Square();
  const bool shareNow    = PS4.Share();

  // 1. Share button: Emergency Safe Pause from ANY mode!
  if (shareNow && !s_prevShareBtn) {
    cancelBenchTest();
    stopMotorsImmediate();
    if (s_driveMode != DRIVE_MODE_MANUAL) {
      s_driveMode   = DRIVE_MODE_MANUAL;
      s_drivePaused = true;
      Serial.println(F("[MODE] EMERGENCY ABORT -> MANUAL PAUSED (Blue LED)."));
    } else {
      s_drivePaused = !s_drivePaused;
      Serial.print(F("[DRIVE] Manual State -> "));
      Serial.println(s_drivePaused ? F("PAUSED (Blue LED)") : F("ACTIVE (Green LED)"));
    }
    refreshLightbar();
    triggerRumble(120, 0, 150, nowMs);
  }
  s_prevShareBtn = shareNow;

  // 2. TRIANGLE button: Toggle ULTRASONIC + MPU-6050 AUTO <-> MANUAL
  if (triangleNow && !s_prevTriangleBtn) {
    const uint8_t target = (s_driveMode == DRIVE_MODE_AUTO_US) ? DRIVE_MODE_MANUAL
                                                               : DRIVE_MODE_AUTO_US;
    switchMode(target, nowMs);
  }
  s_prevTriangleBtn = triangleNow;

  // 3. SQUARE button: Toggle IR LINE FOLLOWER AUTO <-> MANUAL
  if (squareNow && !s_prevSquareBtn) {
    const uint8_t target = (s_driveMode == DRIVE_MODE_AUTO_IR) ? DRIVE_MODE_MANUAL
                                                               : DRIVE_MODE_AUTO_IR;
    switchMode(target, nowMs);
  }
  s_prevSquareBtn = squareNow;
}

static void updateManualDigitalDrive() {
  if (!s_ps4Connected || s_drivePaused) {
    if (!isBenchMotorTestRunning()) {
      stopMotorsImmediate();
    }
    return;
  }

  cancelBenchTest();

  // Hold L3 for active H-bridge short-brake (IN1=HIGH, IN2=HIGH)
  if (PS4.L3()) {
    brakeMotorsImmediate();
    return;
  }

  // Pure Digital 8-Direction Arcade Mix (no PWM):
  const int ly = (int)PS4.LStickY();
  const int rx = (int)PS4.RStickX();

  const bool fwd   = (ly >  STICK_THRESHOLD);
  const bool rev   = (ly < -STICK_THRESHOLD);
  const bool right = (rx >  STICK_THRESHOLD);
  const bool left  = (rx < -STICK_THRESHOLD);

  int8_t leftDir  = 0;
  int8_t rightDir = 0;

  if (fwd) {
    if      (right) { leftDir =  1; rightDir =  0; } // Smooth Forward-Right arc
    else if (left)  { leftDir =  0; rightDir =  1; } // Smooth Forward-Left arc
    else            { leftDir =  1; rightDir =  1; } // Straight Forward
  } else if (rev) {
    if      (right) { leftDir = -1; rightDir =  0; } // Smooth Reverse-Right arc
    else if (left)  { leftDir =  0; rightDir = -1; } // Smooth Reverse-Left arc
    else            { leftDir = -1; rightDir = -1; } // Straight Reverse
  } else {
    if      (right) { leftDir =  1; rightDir = -1; } // Spot Turn Right (in place)
    else if (left)  { leftDir = -1; rightDir =  1; } // Spot Turn Left  (in place)
    else            { leftDir =  0; rightDir =  0; } // Stop / Coast
  }

  setMotorDir(leftDir, rightDir);
}

// ============================================================================
//  6. ARDUINO SETUP & NON-BLOCKING MAIN LOOP
// ============================================================================

void setup() {
  Serial.begin(115200);
  Serial.println();
  Serial.println(F("========================================================="));
  Serial.println(F(" BAWADAAK — Step 5: PS4 + Ultrasonic Auto + IR Follower"));
  Serial.println(F(" TRIANGLE = Ultrasonic | SQUARE = IR Line | Share = Stop"));
  Serial.println(F("========================================================="));

  // 1. Initialize Motors (OFF), MPU-6050 I2C(18/19), 3x Ultrasonics, 3x Digital IRs
  initHardware();
#if ENABLE_ROBOT_ARM
  initRobotArm(millis());
#endif

  // 2. Start PS4 DualShock 4 Bluetooth listener using saved Host MAC
  PS4.attachOnConnect(onPs4Connect);
  PS4.attachOnDisconnect(onPs4Disconnect);
  PS4.begin(PS4_HOST_MAC_ADDRESS);

  s_lastControlTickMs = millis();

  Serial.print(F("[PS4] Listening as Host MAC: "));
  Serial.println(PS4_HOST_MAC_ADDRESS);
  Serial.println(F("[PS4] Turn laptop BT OFF, then press PS button once on PS4 controller!"));
  Serial.println(F("[BOOT] Send '?' for menu ('r'=IR, 'p'=IR flip, 'u'=US, 'g'=Gyro, 'm'=Wheels)."));
}

void loop() {
  const uint32_t nowMs = millis();

  // 1. High-frequency non-blocking hardware servicing:
  //    MPU-6050 100 Hz gyro, 3-phase Ultrasonics, 200 Hz Digital IRs, bench timer
  updateHardware(nowMs);

  // 2. Non-blocking Serial bench console
  const bool isManual = (s_driveMode == DRIVE_MODE_MANUAL);
  const int8_t rawLY  = (s_ps4Connected && isManual) ? PS4.LStickY() : 0;
  const int8_t rawRX  = (s_ps4Connected && isManual) ? PS4.RStickX() : 0;
  handleSerialBench(nowMs, s_ps4Connected, s_driveMode, s_drivePaused, rawLY, rawRX);

  // 3. Fixed 50 Hz (20 ms) mode dispatcher
  if (nowMs - s_lastControlTickMs >= CONTROL_TICK_MS) {
    s_lastControlTickMs = nowMs;

    // Refresh clean snapshots of all sensors
    readUltrasonics(s_appUsFrontCm, s_appUsFrontValid,
                    s_appUsLeftCm,  s_appUsLeftValid,
                    s_appUsRightCm, s_appUsRightValid);
    readIrSensors(s_appIrLeft, s_appIrCenter, s_appIrRight, s_appIrMask);
    readImu(s_appImuYawDeg, s_appImuTurnDeg, s_appImuOmegaDps, s_appImuOnline, s_appImuCalibrated);

    updateConnectionWatchdog(nowMs);
    updateModeButtons(nowMs);

    // RULE 4 DISPATCH: Never read PS4 drive sticks during any Autonomous mode!
    if (s_driveMode == DRIVE_MODE_AUTO_US) {
      runUltrasonicAuto(nowMs,
                        s_appUsFrontCm, s_appUsFrontValid,
                        s_appUsLeftCm,  s_appUsLeftValid,
                        s_appUsRightCm, s_appUsRightValid,
                        s_appImuTurnDeg, s_appImuOnline, s_appImuCalibrated);
    } else if (s_driveMode == DRIVE_MODE_AUTO_IR) {
      runLineFollowerAuto(nowMs, s_appIrMask);
    } else {
      updateManualDigitalDrive();
#if ENABLE_ROBOT_ARM
      updateRobotArmManual(nowMs, s_ps4Connected);
#endif
    }

    servicePs4Feedback(nowMs);
  }
}
