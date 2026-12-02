/*
 * ============================================================================
 *  Tech Rumble 2 — ESP32 DevKit V1 Competition Robot Firmware
 *  File: TechRumbleRobot/TechRumbleRobot.ino
 *  Repo: https://github.com/MrMorale-007/Tech-Rumble
 *
 *  LOCKED STACK (Synced to Full PinOut Scheme.png):
 *   - Board:      ESP32 DevKit V1 (38-pin ESP32-WROOM-32-D-U)
 *   - Core:       ESP32 Arduino Core 2.0.17 (2.x LEDC API)
 *                 URL: https://espressif.github.io/arduino-esp32/package_esp32_index.json
 *   - Controller: Sony PS5 DualSense via ps5-esp32 (rodneybakiskan, ps5Controller.h)
 *   - Motors:     2x TB6612FNG (U4 Front FL/FR, U5 Rear RL/RR — 4 independent PWM ch)
 *   - Servos:     4x MG996R via PCA9685 (J1, I2C 0x40 on SDA=18, SCL=19)
 *   - Sensors:    MPU-6050 6-axis IMU (J2, I2C 0x68 on SDA=18, SCL=19),
 *                 3x HC-SR04 ultrasonics (U9/U10/U11, independent TRIGs, 1k/2k dividers),
 *                 3x TCRT5000 IR line sensors (U6/U7/U8, ADC1 — NO encoders)
 *   - Structure:  Flat .ino tabs only (zero .h / .cpp files)
 *   - Isolation:  ALL GPIO, LEDC PWM, I2C (Wire), ADC, and IRAM_ATTR ISRs live
 *                 strictly inside hardware.ino.
 *   - Timing:     100% non-blocking millis() / micros() / ISR scheduling.
 *
 *  COMPETITION SAFETY INVARIANTS (see RULES_CHECKLIST.md):
 *   1. Boot into MODE_IDLE_SAFE (motors stopped, arm stowed) — prevents
 *      false starts before the referee's start signal (Rule 5).
 *   2. Never process PS5 drive inputs during autonomous MODE_LINE_FOLLOWER
 *      or autonomous MODE_MAZE (sending drive commands loses the match, Rule 4).
 *   3. Never drop servo/gripper holding torque on PS5 disconnect or mode
 *      switch — Sudden Death starts upon leaving Loading Zone (Rule 3.2).
 *   4. Hard-clamp arm servo angles in hardware.ino to stay <= 50 cm height
 *      at all times (Rule 2).
 * ============================================================================
 */

#include <Wire.h>
#include <ps5Controller.h>
#include <Preferences.h>

// ============================================================================
//  CONFIGURATION CONSTANTS
// ============================================================================

// PS5 DualSense controller Bluetooth MAC address (rodneybakiskan/ps5-esp32 uses
// ps5_l2cap_connect() to connect directly to the DualSense's own MAC address).
// To connect: disconnect PC/phone Bluetooth, power ESP32, hold PS + Create until
// the DualSense lightbar double-blinks blue -> ESP32 auto-connects within 5 s.
static const char* PS5_MAC_ADDRESS = "90:b6:85:ed:eb:5c";

// Set to 1 to stop motors even during autonomous modes if PS5 disconnects
// (useful for tethered bench testing). Keep 0 for competition so brief RF
// dropouts across the 10 m Knockout gauntlet do not abort autonomous runs.
#define FAILSAFE_STOP_AUTONOMOUS_ON_DISCONNECT 0

// Enable non-blocking Serial bench-test & telemetry helper (active only in
// MODE_IDLE_SAFE). Set to 0 for minimal serial overhead on competition day.
#define ENABLE_SERIAL_DIAG 1

static const uint32_t CONTROL_TICK_MS         = 20UL;   // 50 Hz main control loop
static const uint32_t MODE_HOLD_CONFIRM_MS    = 500UL;  // Hold Options + D-Pad to switch modes
static const uint32_t ABORT_HOLD_CONFIRM_MS   = 300UL;  // Hold Create(Share) to abort to IDLE_SAFE
static const uint32_t CONFIG_HOLD_CONFIRM_MS  = 500UL;  // Hold L3/R3 in IDLE_SAFE to toggle Lane/Stage
static const uint32_t PS5_FEEDBACK_MIN_MS     = 250UL;  // Rate-limit ps5.sendToController()

// ============================================================================
//  SHARED TYPES & ENUMS (Declared at top for Arduino multi-tab auto-prototyping)
// ============================================================================

enum RobotMode : uint8_t {
  MODE_IDLE_SAFE     = 0,  // Default boot state: motors stopped, arm held, bench diag active
  MODE_MANUAL        = 1,  // Wireless PS5 drive + arm (Ramps & Loading Zone pickup)
  MODE_LINE_FOLLOWER = 2,  // Fully autonomous 3-IR PID line follower (PS5 drive locked out!)
  MODE_MAZE          = 3,  // Autonomous ultrasonic maze solver (PS5 drive locked out!)
  MODE_COMBAT_SUMO   = 4   // Autonomous Mini/Mega Sumo combat + edge avoidance
};

enum LaneSide : uint8_t {
  LANE_A = 0,              // Left-side mirrored arena track
  LANE_B = 1               // Right-side mirrored arena track
};

enum StageType : uint8_t {
  STAGE_GROUP    = 0,      // 5 min single-arena two-way trials (wireless mode switches only)
  STAGE_KNOCKOUT = 1       // 10 min continuous gauntlet (CMZ mode switches + Battle Royale)
};

enum ArmPose : uint8_t {
  POSE_HOME_STOW    = 0,   // Compact safe boot/travel pose within 25x25x50 cm
  POSE_PICKUP_READY = 1,   // Forward reach for 20 g load pickup inside Loading Zone
  POSE_CARRY_SAFE   = 2,   // Stable carry pose (load held strictly by gripper, off chassis)
  POSE_DEPOSIT      = 3,   // Forward low release pose for 3-second Pocket deposit
  POSE_COMBAT_TUCK  = 4    // Low-CG retracted combat pose (load suspended off chassis)
};

enum ServoJoint : uint8_t {
  JOINT_BASE     = 0,
  JOINT_SHOULDER = 1,
  JOINT_ELBOW    = 2,
  JOINT_GRIPPER  = 3
};

struct SensorSnapshot {
  // HC-SR04 ultrasonics (filtered cm; 400.0f if out of range / timeout)
  float    usFrontCm;
  float    usLeftCm;
  float    usRightCm;
  bool     usFrontValid;
  bool     usLeftValid;
  bool     usRightValid;

  // TCRT5000 IR sensors (12-bit ADC1 raw 0..4095 + thresholded 3-bit mask)
  uint16_t irRawLeft;
  uint16_t irRawCenter;
  uint16_t irRawRight;
  uint8_t  irMask;         // bit2=Left, bit1=Center, bit0=Right (1 = black line)

  // MPU-6050 6-axis IMU (I2C 0x68 on SDA=18, SCL=19)
  // Yaw convention: positive = clockwise (Right), negative = counter-clockwise (Left)
  float    yawDeg;         // Integrated relative yaw heading (degrees)
  float    yawRateDps;     // Z-axis angular velocity (deg/s)
  float    pitchDeg;       // Pitch tilt angle from accelerometer (deg, Ramps telemetry)
  float    rollDeg;        // Roll tilt angle from accelerometer (deg, Ramps telemetry)
  float    accelMagG;      // Total acceleration magnitude in g (1.0 g = stationary)
  bool     imuOnline;      // True if MPU-6050 responded on I2C
  bool     imuCalibrated;  // True once stationary gyro-Z zero-bias calibration completes

  // PCA9685 16-ch servo driver health (I2C 0x40 on SDA=18, SCL=19)
  bool     pcaOnline;

  // Optional grip microswitch (HAS_GRIP_SWITCH=0 on Full PinOuts PCB — software Grip-Lock active!)
  bool     gripSwitchFitted;
  bool     gripSwitchPressed;
};

struct GripState {
  bool loadDetected;       // Debounced microswitch state
  bool suddenDeathArmed;   // True once robot leaves Loading Zone with load
  bool gripLockActive;     // Blocks accidental single-tap gripper release
  bool loadLostAlarm;      // Latched if load disappears while suddenDeathArmed
};

struct RobotContext {
  RobotMode mode;
  RobotMode prevMode;
  LaneSide  lane;
  StageType stage;
  bool      ps5Connected;
  bool      ps5WasConnected;
  uint32_t  modeEnteredMs;
  uint32_t  lastControlTickMs;
};

// ============================================================================
//  EXPLICIT HARDWARE.INO & MODE TAB API PROTOTYPES (Hardware Isolation Boundary)
// ============================================================================

void initHardware();
void updateHardware(uint32_t nowMs);
void readSensorSnapshot(SensorSnapshot &outSnap);

// Motors (2x TB6612FNG: U4 Front FL+FR, U5 Rear RL+RR — 4 independent PWM channels)
void setMotorSlewStep(int stepPer10Ms);
void setMotorTarget(int leftPwm, int rightPwm);
void setMotorTarget4(int flPwm, int frPwm, int rlPwm, int rrPwm);
void stopMotorsImmediate();
void brakeMotorsImmediate();

// Servos & Gripper (4x MG996R via PCA9685 I2C 0x40 with 50 cm height safety limits)
void applyArmPose(ArmPose pose);
void setServoTargetDeg(ServoJoint joint, float deg);
float getServoCurrentDeg(ServoJoint joint);
float getServoTargetDeg(ServoJoint joint);
void freezeArmInPlace();
void closeGripper();
void jogGripperClose(float stepDeg);
void clampGripperAtContact(float extraPreloadDeg);
bool isGripperNearClosed();
bool requestGripperOpen(bool overrideComboHeld);
void armSuddenDeathLock(bool armed);
void setGripLock(bool locked);
bool isGripSwitchPressed();

// MPU-6050 IMU helpers (hardware.ino)
void resetImuYaw();
void startImuCalibration();

// IR Calibration, Status LED & Non-Blocking Serial Bench Diagnostic (hardware.ino)
void setIrThresholds(uint16_t leftT, uint16_t centerT, uint16_t rightT);
void updateStatusLed(uint32_t nowMs, RobotMode mode, bool ps5Connected, bool gripLocked);
void cancelBenchTest();
void handleSerialBenchTest(uint32_t nowMs, RobotMode currentMode);

// Mode Tab Entry Points (manual.ino, line_follower.ino, maze.ino, sumo.ino)
void initManualMode(uint32_t nowMs);
void runManual(uint32_t nowMs);
void initLineFollowerMode(uint32_t nowMs);
void runLineFollower(uint32_t nowMs);
void initMazeMode(uint32_t nowMs);
void runMaze(uint32_t nowMs);
void clearSavedMazePaths();
void printSavedMazePaths();
void initCombatSumoMode(uint32_t nowMs);
void runCombatSumo(uint32_t nowMs);

// ============================================================================
//  GLOBAL ROBOT STATE
// ============================================================================

RobotContext   robot   = { MODE_IDLE_SAFE, MODE_IDLE_SAFE, LANE_A, STAGE_GROUP, false, false, 0, 0 };
SensorSnapshot sensors = {};
GripState      grip    = { false, false, false, false };

// Flag set from BT Core-0 disconnect callback; handled safely in Core-1 loop()
volatile bool g_ps5DisconnectFlag = false;

// Mode-switcher hold-to-confirm timers (non-blocking)
static uint32_t s_abortHoldStartMs   = 0;
static uint32_t s_modeHoldStartMs    = 0;
static uint8_t  s_pendingModeReq     = 0xFF;
static uint32_t s_laneHoldStartMs    = 0;
static uint32_t s_stageHoldStartMs   = 0;
static bool     s_laneToggleLatched  = false;
static bool     s_stageToggleLatched = false;

// PS5 lightbar / rumble rate-limiter state
static uint8_t       s_ledR = 0, s_ledG = 0, s_ledB = 0;
static uint8_t       s_rumbleSmall = 0, s_rumbleLarge = 0;
static uint32_t      s_rumbleEndMs      = 0;
static volatile bool s_ps5FeedbackDirty = false;
static uint32_t      s_lastPs5SendMs    = 0;

// ============================================================================
//  PS5 BLUETOOTH EVENT CALLBACKS (Minimal — Core 0 safe!)
// ============================================================================

void onPs5Connect() {
  s_ps5FeedbackDirty = true;
}

void onPs5Disconnect() {
  g_ps5DisconnectFlag = true;
}

// ============================================================================
//  HELPER FUNCTIONS — MODE NAMES, FEEDBACK & SAFE TRANSITIONS
// ============================================================================

const char* modeToString(RobotMode m) {
  switch (m) {
    case MODE_IDLE_SAFE:     return "IDLE_SAFE";
    case MODE_MANUAL:        return "MANUAL";
    case MODE_LINE_FOLLOWER: return "LINE_FOLLOWER";
    case MODE_MAZE:          return "MAZE";
    case MODE_COMBAT_SUMO:   return "COMBAT_SUMO";
    default:                 return "UNKNOWN";
  }
}

bool isAutonomousMode(RobotMode m) {
  return (m == MODE_LINE_FOLLOWER || m == MODE_MAZE);
}

void triggerPs5RumblePulse(uint8_t smallMotor, uint8_t largeMotor, uint32_t durationMs, uint32_t nowMs) {
  s_rumbleSmall      = smallMotor;
  s_rumbleLarge      = largeMotor;
  s_rumbleEndMs      = nowMs + durationMs;
  s_ps5FeedbackDirty = true;
}

void refreshPs5Lightbar() {
  uint8_t r = 0, g = 0, b = 40;
  switch (robot.mode) {
    case MODE_IDLE_SAFE:
      // Blue = Lane A, Cyan = Lane B
      if (robot.lane == LANE_A) { r = 0; g = 0; b = 80; }
      else                      { r = 0; g = 80; b = 80; }
      break;
    case MODE_MANUAL:
      r = 0; g = 100; b = 0;       // Green
      break;
    case MODE_LINE_FOLLOWER:
      r = 110; g = 90; b = 0;      // Yellow
      break;
    case MODE_MAZE:
      r = 90; g = 0; b = 110;      // Purple
      break;
    case MODE_COMBAT_SUMO:
      r = 140; g = 0; b = 0;       // Red
      break;
  }
  if (r != s_ledR || g != s_ledG || b != s_ledB) {
    s_ledR             = r;
    s_ledG             = g;
    s_ledB             = b;
    s_ps5FeedbackDirty = true;
  }
}

void servicePs5Feedback(uint32_t nowMs) {
  if (!robot.ps5Connected) {
    return;
  }
  if (s_rumbleEndMs != 0 && (int32_t)(nowMs - s_rumbleEndMs) >= 0) {
    s_rumbleSmall      = 0;
    s_rumbleLarge      = 0;
    s_rumbleEndMs      = 0;
    s_ps5FeedbackDirty = true;
  }
  if (s_ps5FeedbackDirty && (nowMs - s_lastPs5SendMs >= PS5_FEEDBACK_MIN_MS)) {
    ps5.setLed(s_ledR, s_ledG, s_ledB);
    ps5.setRumble(s_rumbleSmall, s_rumbleLarge);
    ps5.sendToController();
    s_lastPs5SendMs    = nowMs;
    s_ps5FeedbackDirty = false;
  }
}

void enterMode(RobotMode nextMode, uint32_t nowMs, const char* reason) {
  if (nextMode == robot.mode) {
    return;
  }

  // Cancel any bench test and stop motors cleanly on every mode transition.
  // NEVER drop servo/gripper holding torque here!
  cancelBenchTest();
  stopMotorsImmediate();

  robot.prevMode      = robot.mode;
  robot.mode          = nextMode;
  robot.modeEnteredMs = nowMs;

  // Mode-specific entry safety setup
  if (nextMode == MODE_IDLE_SAFE) {
    freezeArmInPlace();
  } else if (nextMode == MODE_MANUAL) {
    initManualMode(nowMs);
  } else if (nextMode == MODE_LINE_FOLLOWER) {
    initLineFollowerMode(nowMs);
  } else if (nextMode == MODE_MAZE) {
    initMazeMode(nowMs);
  } else if (nextMode == MODE_COMBAT_SUMO) {
    initCombatSumoMode(nowMs);
  }

  refreshPs5Lightbar();
  triggerPs5RumblePulse(120, 0, 180, nowMs);

  Serial.print(F("[MODE] "));
  Serial.print(modeToString(robot.prevMode));
  Serial.print(F(" -> "));
  Serial.print(modeToString(robot.mode));
  Serial.print(F(" ("));
  Serial.print(reason);
  Serial.println(F(")"));
}

// ============================================================================
//  PS5 CONNECTION WATCHDOG & FAIL-SAFE STOP
// ============================================================================

void updatePs5Watchdog(uint32_t nowMs) {
  bool connectedNow = ps5.isConnected();

  if (g_ps5DisconnectFlag) {
    g_ps5DisconnectFlag = false;
    connectedNow        = false;
  }

  robot.ps5Connected = connectedNow;

  // Edge: Newly connected
  if (connectedNow && !robot.ps5WasConnected) {
    Serial.println(F("[PS5] DualSense CONNECTED."));
    refreshPs5Lightbar();
    triggerPs5RumblePulse(80, 0, 150, nowMs);
  }

  // Edge: Disconnected — execute fail-safe!
  if (!connectedNow && robot.ps5WasConnected) {
    Serial.println(F("[FAILSAFE] PS5 DualSense DISCONNECTED!"));
    if (!isAutonomousMode(robot.mode) || FAILSAFE_STOP_AUTONOMOUS_ON_DISCONNECT) {
      // Stop drive motors immediately so robot cannot Ring-Out off the elevated arena,
      // while preserving full servo/gripper holding torque for the 20 g Sudden Death load!
      stopMotorsImmediate();
      freezeArmInPlace();
      enterMode(MODE_IDLE_SAFE, nowMs, "PS5_DISCONNECT_FAILSAFE");
    } else {
      // In competition autonomous mode (Maze / Line Follower), keep running legally
      // without wireless control per Rule 4.
      Serial.println(F("[FAILSAFE] Autonomous mode active — continuing without PS5."));
    }
  }

  // Continuous guard: never allow manual/combat modes to drive while disconnected
  if (!connectedNow && (robot.mode == MODE_MANUAL || robot.mode == MODE_COMBAT_SUMO)) {
    stopMotorsImmediate();
    freezeArmInPlace();
    enterMode(MODE_IDLE_SAFE, nowMs, "PS5_OFFLINE_GUARD");
  }

  robot.ps5WasConnected = connectedNow;
}

// ============================================================================
//  SAFE MODE SWITCHER (RULE 4 COMPLIANT)
// ============================================================================

void updateModeSwitcher(uint32_t nowMs) {
  if (!robot.ps5Connected) {
    s_abortHoldStartMs = 0;
    s_modeHoldStartMs  = 0;
    s_pendingModeReq   = 0xFF;
    return;
  }

  // 1. Emergency safe-stop to IDLE_SAFE from ANY mode: Hold CREATE (Share) for 300 ms
  if (ps5.Share()) {
    if (s_abortHoldStartMs == 0) {
      s_abortHoldStartMs = nowMs;
    } else if (nowMs - s_abortHoldStartMs >= ABORT_HOLD_CONFIRM_MS) {
      if (robot.mode != MODE_IDLE_SAFE) {
        enterMode(MODE_IDLE_SAFE, nowMs, "PS5_CREATE_ABORT");
      } else {
        stopMotorsImmediate();
        freezeArmInPlace();
      }
      s_abortHoldStartMs = 0;
      return;
    }
  } else {
    s_abortHoldStartMs = 0;
  }

  // 2. RULE 4 COMPLIANCE: During autonomous Line Follower or Maze, NEVER read
  //    drive sticks or triggers. Allow ONLY:
  //    - CREATE (Share) hold (handled above) to abort to IDLE_SAFE
  //    - OPTIONS + DOWN hold during Maze to enter MANUAL inside the Loading Zone
  //      (Group Stage has no Changing Mode Zones; switch is wireless per Rule 4).
  if (isAutonomousMode(robot.mode)) {
    if (robot.mode == MODE_MAZE && ps5.Options() && ps5.Down()) {
      if (s_modeHoldStartMs == 0) {
        s_modeHoldStartMs = nowMs;
      } else if (nowMs - s_modeHoldStartMs >= MODE_HOLD_CONFIRM_MS) {
        enterMode(MODE_MANUAL, nowMs, "MAZE_LOADING_ZONE_HANDOFF");
        s_modeHoldStartMs = 0;
      }
    } else {
      s_modeHoldStartMs = 0;
    }
    return;
  }

  // 3. Mode selection from IDLE_SAFE / MANUAL / COMBAT_SUMO:
  //    Hold OPTIONS + D-Pad for 500 ms:
  //      OPTIONS + UP    -> MODE_LINE_FOLLOWER
  //      OPTIONS + RIGHT -> MODE_MAZE
  //      OPTIONS + DOWN  -> MODE_MANUAL
  //      OPTIONS + LEFT  -> MODE_COMBAT_SUMO
  if (ps5.Options()) {
    uint8_t req = 0xFF;
    if      (ps5.Up())    req = MODE_LINE_FOLLOWER;
    else if (ps5.Right()) req = MODE_MAZE;
    else if (ps5.Down())  req = MODE_MANUAL;
    else if (ps5.Left())  req = MODE_COMBAT_SUMO;

    if (req != 0xFF) {
      if (req != s_pendingModeReq) {
        s_pendingModeReq  = req;
        s_modeHoldStartMs = nowMs;
      } else if (nowMs - s_modeHoldStartMs >= MODE_HOLD_CONFIRM_MS) {
        enterMode((RobotMode)req, nowMs, "PS5_OPTIONS_DPAD");
        s_pendingModeReq  = 0xFF;
        s_modeHoldStartMs = 0;
      }
    } else {
      s_pendingModeReq  = 0xFF;
      s_modeHoldStartMs = 0;
    }
  } else {
    s_pendingModeReq  = 0xFF;
    s_modeHoldStartMs = 0;
  }

  // 4. Pre-match arena config toggles (ONLY while in MODE_IDLE_SAFE):
  //    Hold L3 (500 ms) -> toggle LANE_A / LANE_B (mirrored track selector)
  //    Hold R3 (500 ms) -> toggle STAGE_GROUP / STAGE_KNOCKOUT
  if (robot.mode == MODE_IDLE_SAFE) {
    if (ps5.L3()) {
      if (s_laneHoldStartMs == 0) {
        s_laneHoldStartMs = nowMs;
      } else if (!s_laneToggleLatched && (nowMs - s_laneHoldStartMs >= CONFIG_HOLD_CONFIRM_MS)) {
        robot.lane          = (robot.lane == LANE_A) ? LANE_B : LANE_A;
        s_laneToggleLatched = true;
        refreshPs5Lightbar();
        triggerPs5RumblePulse(100, 0, 120, nowMs);
        Serial.print(F("[CFG] Mirrored Lane -> "));
        Serial.println(robot.lane == LANE_A ? F("LANE_A") : F("LANE_B"));
      }
    } else {
      s_laneHoldStartMs   = 0;
      s_laneToggleLatched = false;
    }

    if (ps5.R3()) {
      if (s_stageHoldStartMs == 0) {
        s_stageHoldStartMs = nowMs;
      } else if (!s_stageToggleLatched && (nowMs - s_stageHoldStartMs >= CONFIG_HOLD_CONFIRM_MS)) {
        robot.stage          = (robot.stage == STAGE_GROUP) ? STAGE_KNOCKOUT : STAGE_GROUP;
        s_stageToggleLatched = true;
        triggerPs5RumblePulse(0, 120, 160, nowMs);
        Serial.print(F("[CFG] Competition Stage -> "));
        Serial.println(robot.stage == STAGE_GROUP ? F("STAGE_GROUP (5 min, 2-way)")
                                                  : F("STAGE_KNOCKOUT (10 min, Gauntlet)"));
      }
    } else {
      s_stageHoldStartMs   = 0;
      s_stageToggleLatched = false;
    }
  }
}

// ============================================================================
//  IDLE SAFE MODE HANDLER
// ============================================================================

void runModeIdleSafe(uint32_t nowMs) {
  (void)nowMs;
  // Motors remain stopped unless Serial bench-test motor sequence is active
  // inside hardware.ino.
}

// ============================================================================
//  ARDUINO SETUP & NON-BLOCKING MAIN LOOP
// ============================================================================

void setup() {
  Serial.begin(115200);
  Serial.println();
  Serial.println(F("========================================================="));
  Serial.println(F(" Tech Rumble 2 — ESP32 DevKit V1 Firmware (v2.0 Full PCB)"));
  Serial.println(F(" Core 2.0.17 | 2x TB6612FNG | PCA9685 | MPU-6050 | PS5"));
  Serial.println(F("========================================================="));

  // 1. Initialize all hardware safely (motors OFF, arm smoothly stowed)
  initHardware();

  // 2. Initialize PS5 DualSense Classic Bluetooth stack
  ps5.attachOnConnect(onPs5Connect);
  ps5.attachOnDisconnect(onPs5Disconnect);
  ps5.begin(PS5_MAC_ADDRESS);

  robot.mode              = MODE_IDLE_SAFE;
  robot.prevMode          = MODE_IDLE_SAFE;
  robot.modeEnteredMs     = millis();
  robot.lastControlTickMs = robot.modeEnteredMs;

  Serial.print(F("[PS5] Waiting for DualSense on MAC: "));
  Serial.println(PS5_MAC_ADDRESS);
  Serial.println(F("[BOOT] Ready in MODE_IDLE_SAFE. Send '?' over Serial for bench tests."));
}

void loop() {
  const uint32_t nowMs = millis();

  // 1. High-frequency non-blocking hardware servicing:
  //    3-channel independent ultrasonics, IR sampling, MPU-6050 IMU,
  //    TB6612FNG motor slew-rate, 20 ms PCA9685 smooth servos, and bench tests.
  updateHardware(nowMs);

  // 2. Non-blocking Serial bench diagnostic console (guarded to MODE_IDLE_SAFE)
  #if ENABLE_SERIAL_DIAG
    handleSerialBenchTest(nowMs, robot.mode);
  #endif

  // 3. Fixed 50 Hz (20 ms) control scheduler
  if (nowMs - robot.lastControlTickMs >= CONTROL_TICK_MS) {
    robot.lastControlTickMs = nowMs;

    // Refresh clean sensor snapshot for control logic
    readSensorSnapshot(sensors);
    if (sensors.gripSwitchFitted) {
      grip.loadDetected = sensors.gripSwitchPressed;
      if (grip.suddenDeathArmed && !grip.loadDetected) {
        grip.loadLostAlarm = true;
      }
    } else {
      // No physical grip microswitch on PCB: track software-armed state cleanly
      grip.loadDetected  = grip.gripLockActive;
      grip.loadLostAlarm = false;
    }

    // Enforce PS5 disconnect fail-safe & safe mode transitions
    updatePs5Watchdog(nowMs);
    updateModeSwitcher(nowMs);

    // Dispatch current competition mode
    switch (robot.mode) {
      case MODE_IDLE_SAFE:
        runModeIdleSafe(nowMs);
        break;
      case MODE_MANUAL:
        runManual(nowMs);
        break;
      case MODE_LINE_FOLLOWER:
        runLineFollower(nowMs);
        break;
      case MODE_MAZE:
        runMaze(nowMs);
        break;
      case MODE_COMBAT_SUMO:
        runCombatSumo(nowMs);
        break;
    }

    // Update Status LED & rate-limited PS5 lightbar/rumble feedback
    updateStatusLed(nowMs, robot.mode, robot.ps5Connected, grip.gripLockActive);
    servicePs5Feedback(nowMs);
  }
}
