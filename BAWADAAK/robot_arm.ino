/*
 * ============================================================================
 *  Tech Rumble 2 — 6-Servo PCA9685 Robotic Arm (Converted from Arduino to ESP32)
 *  File: BAWADAAK/robot_arm.ino
 *
 *  STATUS: ON HOLD (#define ENABLE_ROBOT_ARM 0 in BAWADAAK.ino)
 *   - Disabled during compilation right now so you can test & approve the
 *     Digital IR Line Follower first with zero interference.
 *   - Flip `#define ENABLE_ROBOT_ARM 1` in BAWADAAK.ino when ready to test arm!
 *
 *  WHAT WAS CHANGED FROM Arduino_robot_arm_bluetooth.ino FOR ESP32:
 *   1. Removed AVR <SoftwareSerial.h> (BTSerial on pins 10, 11 — SPI Flash on ESP32!)
 *      -> Controlled via PS4 DualShock 4 + USB Serial commands ("1,90", S, P, St, R).
 *   2. Removed <Adafruit_PWMServoDriver.h> external library dependency
 *      -> Driven via raw <Wire.h> in hardware.ino on shared I2C (SDA=18, SCL=19)
 *         at 0x40, 60 Hz, exact same 6 channels {0, 4, 8, 9, 10, 11} and exact
 *         same 150..600 PWM tick mapping (375 = 90 deg middle)!
 *   3. Removed ALL blocking delay(10) and delay(1000) loops
 *      -> 100% non-blocking millis() smooth servo stepping & pose playback so
 *         moving the arm NEVER freezes PS4 driving or sensors!
 *   4. Added Rule 2 (<= 50 cm height clamp) & Rule 3 (Sudden Death Grip-Lock).
 * ============================================================================
 */

#if ENABLE_ROBOT_ARM

// ============================================================================
//  1. 6-SERVO ARM & POSE PLAYBACK CONSTANTS
// ============================================================================

#define ARM_NUM_SERVOS         6
#define ARM_MAX_SAVED_POSES   10

static const uint32_t ARM_POSE_PAUSE_MS       = 1000UL; // Non-blocking 1.0 s pause between played poses
static const uint32_t ARM_PS4_JOG_MS          = 20UL;   // 50 Hz PS4 incremental arm jog rate
static const int      ARM_JOG_TICKS_PER_STEP  = 4;      // Smooth PS4 jog speed (~1.6 deg per 20 ms)
static const uint32_t ARM_RELEASE_CONFIRM_MS  = 300UL;  // Hold L1 + Circle 300 ms to open when Grip-Locked

// ============================================================================
//  2. POSE MEMORY & NON-BLOCKING PLAYBACK STATE
// ============================================================================

static uint16_t s_savedPoses[ARM_MAX_SAVED_POSES][ARM_NUM_SERVOS];
static uint8_t  s_savedPoseCount     = 0;
static bool     s_posePlaying        = false;
static bool     s_poseLoopPlayback   = false;
static bool     s_poseWaitingPause   = false;
static uint8_t  s_currentPoseIdx     = 0;
static uint32_t s_posePauseStartMs   = 0;

// PS4 Manual Arm Control & Sudden Death Grip-Lock state
static bool     s_gripLocked         = false; // Blocks accidental single-tap gripper open
static bool     s_prevTouchpad       = false;
static uint32_t s_releaseHoldStartMs = 0;
static bool     s_releaseLatched     = false;
static uint32_t s_lastArmJogMs       = 0;

// ============================================================================
//  3. NON-BLOCKING POSE SAVE / PLAY / RESET (Converted from Arduino Sketch)
// ============================================================================

void saveCurrentArmPose() {
  if (s_savedPoseCount >= ARM_MAX_SAVED_POSES) {
    Serial.println(F("[ARM] Pose memory full (10/10)! Send 'R' to clear."));
    return;
  }
  for (uint8_t i = 0; i < ARM_NUM_SERVOS; i++) {
    s_savedPoses[s_savedPoseCount][i] = getArmServoTargetTicks(i);
    Serial.print(F("[ARM] Servo "));
    Serial.print(i + 1U);
    Serial.print(F(" saved at ticks: "));
    Serial.println(s_savedPoses[s_savedPoseCount][i]);
  }
  s_savedPoseCount++;
  Serial.print(F("[ARM] Pose saved! Total poses: "));
  Serial.println(s_savedPoseCount);
}

static void loadPoseTargets(uint8_t poseIdx) {
  for (uint8_t i = 0; i < ARM_NUM_SERVOS; i++) {
    // Respect Sudden Death Grip-Lock on Servo 6 (index 5 = Gripper)
    if (i == 5 && s_gripLocked) {
      continue;
    }
    setArmServoTargetTicks(i, s_savedPoses[poseIdx][i]);
  }
}

void startPlayingArmPoses() {
  if (s_savedPoseCount == 0) {
    Serial.println(F("[ARM] No saved poses to play."));
    return;
  }
  s_posePlaying      = true;
  s_poseWaitingPause = false;
  s_currentPoseIdx   = 0;
  Serial.println(F("[ARM] Starting non-blocking pose playback -> Pose 1"));
  loadPoseTargets(0);
}

void stopPlayingArmPoses() {
  s_posePlaying      = false;
  s_poseWaitingPause = false;
  freezeArmServosInPlace();
  Serial.println(F("[ARM] Pose playback STOPPED."));
}

void setArmLoopPlayback(bool enableLoop) {
  s_poseLoopPlayback = enableLoop;
  Serial.print(F("[ARM] Loop playback -> "));
  Serial.println(s_poseLoopPlayback ? F("ON") : F("OFF"));
}

void resetArmPoses() {
  s_savedPoseCount   = 0;
  s_posePlaying      = false;
  s_poseLoopPlayback = false;
  s_poseWaitingPause = false;
  s_currentPoseIdx   = 0;
  Serial.println(F("[ARM] All saved poses cleared."));
}

static void updateArmPosePlayback(uint32_t nowMs) {
  if (!s_posePlaying || s_savedPoseCount == 0) {
    return;
  }

  // Wait non-blockingly until all 6 servos finish their smooth glide to current pose
  if (!areAllArmServosAtTarget()) {
    return;
  }

  // Hold the reached pose for 1000 ms (replaces blocking delay(1000)!)
  if (!s_poseWaitingPause) {
    s_poseWaitingPause = true;
    s_posePauseStartMs = nowMs;
    return;
  }
  if (nowMs - s_posePauseStartMs < ARM_POSE_PAUSE_MS) {
    return;
  }

  // Advance to next pose
  s_poseWaitingPause = false;
  s_currentPoseIdx++;

  if (s_currentPoseIdx >= s_savedPoseCount) {
    if (s_poseLoopPlayback) {
      s_currentPoseIdx = 0;
    } else {
      s_posePlaying = false;
      Serial.println(F("[ARM] Pose playback FINISHED."));
      return;
    }
  }

  Serial.print(F("[ARM] Playing Pose "));
  Serial.println(s_currentPoseIdx + 1U);
  loadPoseTargets(s_currentPoseIdx);
}

// ============================================================================
//  4. PS4 DUALSHOCK 4 MANUAL 6-SERVO CONTROL (Active in DRIVE_MODE_MANUAL)
// ============================================================================
//  Default mapping (easy to customize when we enable Step 6):
//   - D-Pad Left / Right       : Servo 1 (PCA Ch 0  — Base)
//   - D-Pad Up   / Down        : Servo 2 (PCA Ch 4  — Shoulder)
//   - R1 / L1 (while L2=0)     : Servo 3 (PCA Ch 8  — Elbow)
//   - L2 + D-Pad Up / Down     : Servo 4 (PCA Ch 9  — Forearm/Pitch)
//   - L2 + D-Pad Left / Right  : Servo 5 (PCA Ch 10 — Wrist)
//   - R2 (hold)                : Servo 6 (PCA Ch 11 — Close Gripper)
//   - Circle (tap, unlocked)   : Servo 6 (PCA Ch 11 — Open Gripper)
//   - L1 + Circle (300 ms)     : Guarded Open Gripper when Grip-Lock is ON
//   - Touchpad (tap)           : Toggle Sudden Death Grip-Lock ON / OFF

static void jogServoTicks(uint8_t servoIdx, int deltaTicks) {
  if (servoIdx >= ARM_NUM_SERVOS) {
    return;
  }
  // Never open Gripper (servo 5) via accidental jog while Grip-Lock is ON
  if (servoIdx == 5 && s_gripLocked && deltaTicks < 0) {
    return;
  }
  int nextTicks = (int)getArmServoTargetTicks(servoIdx) + deltaTicks;
  if (nextTicks < 150) nextTicks = 150;
  if (nextTicks > 600) nextTicks = 600;
  setArmServoTargetTicks(servoIdx, (uint16_t)nextTicks);
}

void initRobotArm(uint32_t nowMs) {
  s_lastArmJogMs       = nowMs;
  s_releaseHoldStartMs = 0;
  s_releaseLatched     = false;
  s_prevTouchpad       = false;
}

void updateRobotArmManual(uint32_t nowMs, bool ps4Connected) {
  updateArmPosePlayback(nowMs);

  if (!ps4Connected) {
    // Rule 3: Keep full PCA9685 holding torque on disconnect!
    freezeArmServosInPlace();
    return;
  }

  // Touchpad toggles Sudden Death Grip-Lock
  const bool touchNow = PS4.Touchpad();
  if (touchNow && !s_prevTouchpad) {
    s_gripLocked = !s_gripLocked;
    Serial.print(F("[ARM] Sudden Death Grip-Lock -> "));
    Serial.println(s_gripLocked ? F("LOCKED") : F("UNLOCKED"));
  }
  s_prevTouchpad = touchNow;

  // Guarded Gripper Release: Hold L1 + Circle for 300 ms when Grip-Lock is ON
  const bool l1Now     = PS4.L1();
  const bool circleNow = PS4.Circle();
  if (l1Now && circleNow) {
    if (s_releaseHoldStartMs == 0) {
      s_releaseHoldStartMs = nowMs;
    } else if (!s_releaseLatched && (nowMs - s_releaseHoldStartMs >= ARM_RELEASE_CONFIRM_MS)) {
      s_releaseLatched = true;
      s_gripLocked     = false;
      setArmServoAngleDeg(5, 30); // Open Gripper for Pocket deposit
      Serial.println(F("[ARM] Guarded L1+Circle confirmed -> Gripper OPENED!"));
    }
    return;
  } else {
    s_releaseHoldStartMs = 0;
    s_releaseLatched     = false;
  }

  if (nowMs - s_lastArmJogMs < ARM_PS4_JOG_MS) {
    return;
  }
  s_lastArmJogMs = nowMs;

  const bool shiftL2 = (PS4.L2Value() > 100);

  if (!shiftL2) {
    if      (PS4.Left())  jogServoTicks(0, -ARM_JOG_TICKS_PER_STEP); // Servo 1 (Ch 0)
    else if (PS4.Right()) jogServoTicks(0, +ARM_JOG_TICKS_PER_STEP);

    if      (PS4.Up())    jogServoTicks(1, +ARM_JOG_TICKS_PER_STEP); // Servo 2 (Ch 4)
    else if (PS4.Down())  jogServoTicks(1, -ARM_JOG_TICKS_PER_STEP);

    if      (PS4.R1())    jogServoTicks(2, +ARM_JOG_TICKS_PER_STEP); // Servo 3 (Ch 8)
    else if (l1Now)       jogServoTicks(2, -ARM_JOG_TICKS_PER_STEP);
  } else {
    if      (PS4.Up())    jogServoTicks(3, +ARM_JOG_TICKS_PER_STEP); // Servo 4 (Ch 9)
    else if (PS4.Down())  jogServoTicks(3, -ARM_JOG_TICKS_PER_STEP);

    if      (PS4.Left())  jogServoTicks(4, -ARM_JOG_TICKS_PER_STEP); // Servo 5 (Ch 10)
    else if (PS4.Right()) jogServoTicks(4, +ARM_JOG_TICKS_PER_STEP);
  }

  // Gripper (Servo 6, Ch 11): R2 closes, Circle opens (only if unlocked!)
  if (PS4.R2Value() > 100) {
    jogServoTicks(5, +ARM_JOG_TICKS_PER_STEP);
  } else if (circleNow && !s_gripLocked) {
    jogServoTicks(5, -ARM_JOG_TICKS_PER_STEP);
  }
}

#endif // ENABLE_ROBOT_ARM
