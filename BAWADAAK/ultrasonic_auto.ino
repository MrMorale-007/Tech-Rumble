/*
 * ============================================================================
 *  Tech Rumble 2 — High-Speed Ultrasonic + 3-Axis MPU-6050 Autonomous Mode
 *  File: BAWADAAK/ultrasonic_auto.ino
 *
 *  STRICT ISOLATION & RULE 4 COMPLIANCE:
 *   - ZERO GPIO, I2C, or ISR calls here (uses hardware.ino API only).
 *   - ZERO PS4.* controller reads here (PS4 sticks 100% locked out!).
 *   - 100% non-blocking millis() state machine (called at 50 Hz from loop()).
 *
 *  MOVEMENT LOGIC:
 *   1. ADVANCE_FAST:
 *      - Drives full-speed straight (FWD, FWD).
 *      - Reacts clearly to Left & Right ultrasonics (< 12 cm or off-center in
 *        35 cm corridor) using fast Arc Nudges (FWD + STOP).
 *      - When Front <= 18 cm, fires active H-bridge short-brake -> BRAKE_WALL.
 *   2. BRAKE_WALL (85 ms):
 *      - Short-brakes all 4 wheels (HIGH/HIGH) -> SETTLE.
 *   3. SETTLE (160 ms):
 *      - Waits 2 full ultrasonic cycles so Left & Right median filters capture
 *        fresh stationary distances, then decides:
 *          * Both Left & Right <= 22 cm -> Dead-End! 180 deg U-Turn.
 *          * Left > Right               -> 90 deg Spot Turn LEFT  (REV, FWD).
 *          * Right >= Left              -> 90 deg Spot Turn RIGHT (FWD, REV).
 *   4. TURN_MPU:
 *      - Resets 3-axis orientation-independent MPU turn accumulator (0 deg) and
 *        spins until turnAccumDeg >= 85 deg (or 173 deg for 180 U-turn).
 *      - Works whether MPU-6050 is mounted flat, upside-down, or vertically!
 *      - Realistic 4WD skid-steer timed fallback (1500 ms / 2900 ms) if MPU offline.
 *   5. POST_BRAKE (70 ms):
 *      - Short-brake kills spin inertia, then resumes ADVANCE_FAST!
 * ============================================================================
 */

// ============================================================================
//  1. AUTONOMOUS ULTRASONIC & MPU-6050 TUNING CONSTANTS
// ============================================================================

// Ultrasonic distance thresholds (cm) — Arena corridor width = 35 cm
static const float    AUTO_FRONT_STOP_CM        = 18.0f;  // Brake before front wall
static const float    AUTO_SIDE_OPEN_MIN_CM     = 22.0f;  // <= 22 cm on BOTH sides = Dead-End (180 U-turn)
static const float    AUTO_WALL_CLOSE_CM        = 12.0f;  // < 12 cm on Left or Right -> clearly steer away!
static const float    AUTO_CORRIDOR_MAX_CM      = 24.0f;  // Both walls visible in 35 cm corridor
static const float    AUTO_CENTER_DIFF_CM       = 3.0f;   // Allowed |Left - Right| deadband

// Non-blocking brake & settle durations (ms)
static const uint32_t AUTO_WALL_BRAKE_MS        = 85UL;   // Short-brake duration when front wall seen
static const uint32_t AUTO_SETTLE_MS            = 160UL;  // 2 full 3-US cycles -> fresh Left/Right median!
static const uint32_t AUTO_POST_TURN_BRAKE_MS   = 70UL;   // Short-brake to stop spin inertia after turn

// Closed-loop 3-Axis MPU-6050 turn stop angles (degrees)
static const float    AUTO_TURN_90_STOP_DEG     = 85.0f;
static const float    AUTO_TURN_180_STOP_DEG    = 173.0f;

// 4WD rubber-tire skid-steer timed fallbacks (used ONLY if MPU-6050 is offline)
static const uint32_t AUTO_TURN_90_FALLBACK_MS  = 1500UL;
static const uint32_t AUTO_TURN_180_FALLBACK_MS = 2900UL;
static const uint32_t AUTO_TURN_MAX_TIMEOUT_MS  = 4500UL; // High enough for full 180 deg 4WD skid turn

// ============================================================================
//  2. INTERNAL AUTONOMOUS STATE MACHINE
// ============================================================================

#define US_STATE_ADVANCE     0
#define US_STATE_BRAKE_WALL  1
#define US_STATE_SETTLE      2
#define US_STATE_TURN_MPU    3
#define US_STATE_POST_BRAKE  4

static uint8_t  s_usAutoState      = US_STATE_ADVANCE;
static uint32_t s_usStateStartMs   = 0;
static int8_t   s_usTurnDir        = 1;      // +1 = Spot Right (L=FWD, R=REV), -1 = Spot Left (L=REV, R=FWD)
static float    s_usTurnTargetDeg  = 85.0f;
static uint32_t s_usTurnFallbackMs = 1500UL;
static bool     s_usTurnUseMpu     = false;

// ============================================================================
//  3. PUBLIC AUTONOMOUS ULTRASONIC API (Called by BAWADAAK.ino)
// ============================================================================

void initUltrasonicAuto(uint32_t nowMs) {
  s_usAutoState    = US_STATE_ADVANCE;
  s_usStateStartMs = nowMs;
  s_usTurnDir      = 1;
  resetImuYaw();
  Serial.println(F("[AUTO-US] Started -> ADVANCE_FAST (3x Ultrasonic + 3-Axis MPU-6050)."));
}

void runUltrasonicAuto(uint32_t nowMs,
                       float frontCm, bool frontValid,
                       float leftCm,  bool leftValid,
                       float rightCm, bool rightValid,
                       float turnAccumDeg, bool imuOnline, bool imuCalibrated) {
  switch (s_usAutoState) {

    // ------------------------------------------------------------------------
    // 1. ADVANCE_FAST: Maximum speed straight + responsive side-wall steering
    // ------------------------------------------------------------------------
    case US_STATE_ADVANCE: {
      // Immediate front-wall stop check
      if (frontValid && frontCm <= AUTO_FRONT_STOP_CM) {
        brakeMotorsImmediate();
        s_usAutoState    = US_STATE_BRAKE_WALL;
        s_usStateStartMs = nowMs;
        Serial.print(F("[AUTO-US] Front wall at "));
        Serial.print(frontCm, 1);
        Serial.println(F(" cm -> BRAKE!"));
        return;
      }

      int8_t leftCmd  = 1;
      int8_t rightCmd = 1;

      if (leftValid && rightValid &&
          leftCm <= AUTO_CORRIDOR_MAX_CM && rightCm <= AUTO_CORRIDOR_MAX_CM) {
        // Both Left & Right walls visible -> center between them
        const float diff = leftCm - rightCm;
        if (leftCm < AUTO_WALL_CLOSE_CM && leftCm <= rightCm) {
          leftCmd  = 1;
          rightCmd = 0; // Steer Right away from Left wall
        } else if (rightCm < AUTO_WALL_CLOSE_CM && rightCm < leftCm) {
          leftCmd  = 0;
          rightCmd = 1; // Steer Left away from Right wall
        } else if (diff < -AUTO_CENTER_DIFF_CM) {
          leftCmd  = 1;
          rightCmd = 0; // Nudge Right
        } else if (diff > AUTO_CENTER_DIFF_CM) {
          leftCmd  = 0;
          rightCmd = 1; // Nudge Left
        }
      } else if (leftValid && leftCm < AUTO_WALL_CLOSE_CM) {
        // Left obstacle/wall close (< 12 cm) -> steer Right
        leftCmd  = 1;
        rightCmd = 0;
      } else if (rightValid && rightCm < AUTO_WALL_CLOSE_CM) {
        // Right obstacle/wall close (< 12 cm) -> steer Left
        leftCmd  = 0;
        rightCmd = 1;
      }

      setMotorDir(leftCmd, rightCmd);
      break;
    }

    // ------------------------------------------------------------------------
    // 2. BRAKE_WALL: Active H-bridge short-brake kills forward momentum
    // ------------------------------------------------------------------------
    case US_STATE_BRAKE_WALL: {
      brakeMotorsImmediate();
      if (nowMs - s_usStateStartMs >= AUTO_WALL_BRAKE_MS) {
        stopMotorsImmediate();
        s_usAutoState    = US_STATE_SETTLE;
        s_usStateStartMs = nowMs;
      }
      break;
    }

    // ------------------------------------------------------------------------
    // 3. SETTLE (160 ms): Fresh Left vs Right distances -> launch 90 or 180 turn
    // ------------------------------------------------------------------------
    case US_STATE_SETTLE: {
      stopMotorsImmediate();
      if (nowMs - s_usStateStartMs < AUTO_SETTLE_MS) {
        return;
      }

      // Invalid/OUT means open space (> 400 cm); close hands (>= 0.5 cm) are valid!
      const float effLeft  = leftValid  ? leftCm  : 400.0f;
      const float effRight = rightValid ? rightCm : 400.0f;

      if (effLeft <= AUTO_SIDE_OPEN_MIN_CM && effRight <= AUTO_SIDE_OPEN_MIN_CM) {
        // Dead-End: Front + Left + Right all blocked (<= 22 cm) -> 180 deg U-Turn!
        s_usTurnDir        = (effLeft >= effRight) ? -1 : 1;
        s_usTurnTargetDeg  = AUTO_TURN_180_STOP_DEG;
        s_usTurnFallbackMs = AUTO_TURN_180_FALLBACK_MS;
        Serial.print(F("[AUTO-US] DEAD-END (L="));
        Serial.print(effLeft, 1);
        Serial.print(F(", R="));
        Serial.print(effRight, 1);
        Serial.println(F(" cm) -> 180 deg U-TURN!"));
      } else if (effLeft > effRight) {
        // More room on Left -> 90 deg Spot Turn LEFT
        s_usTurnDir        = -1;
        s_usTurnTargetDeg  = AUTO_TURN_90_STOP_DEG;
        s_usTurnFallbackMs = AUTO_TURN_90_FALLBACK_MS;
        Serial.print(F("[AUTO-US] Turn LEFT 90 (L="));
        Serial.print(effLeft, 1);
        Serial.print(F(" > R="));
        Serial.print(effRight, 1);
        Serial.println(F(" cm)"));
      } else {
        // More room on Right (or equal) -> 90 deg Spot Turn RIGHT
        s_usTurnDir        = 1;
        s_usTurnTargetDeg  = AUTO_TURN_90_STOP_DEG;
        s_usTurnFallbackMs = AUTO_TURN_90_FALLBACK_MS;
        Serial.print(F("[AUTO-US] Turn RIGHT 90 (R="));
        Serial.print(effRight, 1);
        Serial.print(F(" >= L="));
        Serial.print(effLeft, 1);
        Serial.println(F(" cm)"));
      }

      // Zero 3D turn accumulator right at turn start!
      resetImuTurnAngle();
      s_usTurnUseMpu   = (imuOnline && imuCalibrated);
      s_usAutoState    = US_STATE_TURN_MPU;
      s_usStateStartMs = nowMs;

      Serial.print(F("[AUTO-US] Turn mode: "));
      Serial.println(s_usTurnUseMpu ? F("MPU-6050 3-Axis Closed-Loop") : F("TIMED FALLBACK (MPU offline)"));

      // Spot turn in place: +1 => Left=FWD, Right=REV | -1 => Left=REV, Right=FWD
      setMotorDir(s_usTurnDir, (int8_t)(-s_usTurnDir));
      break;
    }

    // ------------------------------------------------------------------------
    // 4. TURN_MPU: Full-speed spot turn until 3D MPU accumulator hits target
    // ------------------------------------------------------------------------
    case US_STATE_TURN_MPU: {
      setMotorDir(s_usTurnDir, (int8_t)(-s_usTurnDir));

      const uint32_t elapsedMs = nowMs - s_usStateStartMs;
      bool turnDone = false;

      if (s_usTurnUseMpu && imuOnline) {
        if (turnAccumDeg >= s_usTurnTargetDeg || elapsedMs >= AUTO_TURN_MAX_TIMEOUT_MS) {
          turnDone = true;
        }
      } else {
        if (elapsedMs >= s_usTurnFallbackMs) {
          turnDone = true;
        }
      }

      if (turnDone) {
        brakeMotorsImmediate();
        s_usAutoState    = US_STATE_POST_BRAKE;
        s_usStateStartMs = nowMs;
      }
      break;
    }

    // ------------------------------------------------------------------------
    // 5. POST_BRAKE: Crisp 70 ms short-brake, then full-speed straight!
    // ------------------------------------------------------------------------
    case US_STATE_POST_BRAKE:
    default: {
      brakeMotorsImmediate();
      if (nowMs - s_usStateStartMs >= AUTO_POST_TURN_BRAKE_MS) {
        s_usAutoState    = US_STATE_ADVANCE;
        s_usStateStartMs = nowMs;
        setMotorDir(1, 1);
      }
      break;
    }
  }
}
