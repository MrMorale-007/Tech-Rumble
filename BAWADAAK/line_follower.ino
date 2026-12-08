/*
 * ============================================================================
 *  Tech Rumble 2 — Pure Digital 3-IR Autonomous Line Follower
 *  File: BAWADAAK/line_follower.ino
 *
 *  STRICT ISOLATION & RULE 4 COMPLIANCE:
 *   - ZERO GPIO, I2C, ADC, or ISR calls here (uses hardware.ino API only).
 *   - ZERO PS4.* controller reads here (PS4 sticks 100% locked out — Rule 4!).
 *   - 100% non-blocking millis() state machine (called at 50 Hz from loop()).
 *
 *  ARENA TRACK FEATURES HANDLED (RULES_CHECKLIST.md Section 6.2):
 *   - 25 mm black line on matte white 120 x 200 cm elevated board
 *   - Start Bar (111): Driven straight across during initial 800 ms window
 *   - Gentle R12 Curves & S-Bends (110 / 011): Smooth Arc Turn (FWD + STOP)
 *   - Sharp 90 deg & 45 deg Zig-Zag Corners (100 / 001): Spot Turn (REV + FWD)
 *   - 5 cm White Line Gap (000 after 010): Straight 450 ms bridge across gap!
 *   - Corner Overshoot (000 after 100/001): Immediate Spot Turn back to line!
 *   - Ring-Out Safety Stop: Brakes & stops if all-white (000) exceeds 2200 ms
 *   - End Bar (111 after 800 ms, debounced 60 ms): 100 ms Short-Brake & STOP!
 * ============================================================================
 */

// ============================================================================
//  1. LINE FOLLOWER TIMING CONSTANTS
// ============================================================================

static const uint32_t LF_START_CLEAR_MS     = 800UL;   // Ignore 111 end-bar during first 800 ms off start line
static const uint32_t LF_ENDBAR_CONFIRM_MS  = 60UL;    // Continuous 111 required to confirm 24 cm End Bar
static const uint32_t LF_GAP_BRIDGE_MS      = 450UL;   // Drive straight across 5 cm white gap when centered
static const uint32_t LF_LOST_STOP_MS       = 2200UL;  // Ring-Out protection if line completely lost > 2.2 s
static const uint32_t LF_FINISH_BRAKE_MS    = 100UL;   // Active HIGH/HIGH short-brake duration at End Bar

// ============================================================================
//  2. INTERNAL LINE FOLLOWER STATE MACHINE
// ============================================================================

#define LF_STATE_TRACKING    0
#define LF_STATE_BRAKE_STOP  1
#define LF_STATE_FINISHED    2

static uint8_t  s_lfState           = LF_STATE_TRACKING;
static uint32_t s_lfStartMs         = 0;
static uint32_t s_lfStateMs         = 0;
static uint32_t s_lfWhiteStartMs    = 0;   // 0 when any black seen; timestamp when 000 starts
static uint32_t s_lfEndBarStartMs   = 0;   // 0 unless 111 is currently active

// Remembers where the black line was last seen before 000 (all white):
//   0 = Centered (010 -> 5 cm gap ahead, go straight!)
//  -1 = Left side (110 / 100 -> sharp left corner, pivot left!)
//  +1 = Right side (011 / 001 -> sharp right corner, pivot right!)
static int8_t   s_lfLastDir         = 0;
static int8_t   s_lfLastNonZeroDir  = 1;   // Fallback search spin direction after gap bridge

// ============================================================================
//  3. PUBLIC LINE FOLLOWER API (Called by BAWADAAK.ino)
// ============================================================================

void initLineFollowerAuto(uint32_t nowMs) {
  s_lfState          = LF_STATE_TRACKING;
  s_lfStartMs        = nowMs;
  s_lfStateMs        = nowMs;
  s_lfWhiteStartMs   = 0;
  s_lfEndBarStartMs  = 0;
  s_lfLastDir        = 0;
  s_lfLastNonZeroDir = 1;
  Serial.println(F("[AUTO-IR] Line Follower STARTED (Yellow LED | 3x Digital IR)."));
}

void runLineFollowerAuto(uint32_t nowMs, uint8_t irMask) {
  switch (s_lfState) {

    // ------------------------------------------------------------------------
    // 1. TRACKING: Follow line, bridge 5 cm gap, recover 90 deg corners, detect End Bar
    // ------------------------------------------------------------------------
    case LF_STATE_TRACKING: {

      // --- A. Check All-3-Black (111 = 0b111): Start Bar vs End Bar ---
      if (irMask == 0b111) {
        s_lfWhiteStartMs = 0;

        // Still clearing the Starting Bar -> drive straight forward
        if (nowMs - s_lfStartMs < LF_START_CLEAR_MS) {
          setMotorDir(1, 1);
          return;
        }

        // Past start window -> debounce End Bar for 60 ms
        if (s_lfEndBarStartMs == 0) {
          s_lfEndBarStartMs = nowMs;
        } else if (nowMs - s_lfEndBarStartMs >= LF_ENDBAR_CONFIRM_MS) {
          brakeMotorsImmediate();
          s_lfState   = LF_STATE_BRAKE_STOP;
          s_lfStateMs = nowMs;
          Serial.println(F("[AUTO-IR] END BAR (111) confirmed -> BRAKE & STOP!"));
          return;
        }

        setMotorDir(1, 1);
        return;
      }

      // Reset End-Bar debounce timer whenever mask is not 111
      s_lfEndBarStartMs = 0;

      // --- B. Check All-3-White (000 = 0b000): 5 cm Gap vs Corner Recovery ---
      if (irMask == 0b000) {
        if (s_lfWhiteStartMs == 0) {
          s_lfWhiteStartMs = nowMs;
        }
        const uint32_t whiteElapsed = nowMs - s_lfWhiteStartMs;

        // Ring-Out fail-safe: never drive off the elevated board if lost > 2.2 s!
        if (whiteElapsed >= LF_LOST_STOP_MS) {
          brakeMotorsImmediate();
          s_lfState   = LF_STATE_BRAKE_STOP;
          s_lfStateMs = nowMs;
          Serial.println(F("[AUTO-IR] Line lost > 2.2 s -> RING-OUT FAILSAFE STOP!"));
          return;
        }

        if (s_lfLastDir == 0) {
          // Came straight off Center (010) -> bridge the 5 cm white gap straight!
          if (whiteElapsed <= LF_GAP_BRIDGE_MS) {
            setMotorDir(1, 1);
          } else {
            // Gap exceeded 450 ms -> spin gently toward last known curve side to find line
            setMotorDir(s_lfLastNonZeroDir, (int8_t)(-s_lfLastNonZeroDir));
          }
        } else if (s_lfLastDir < 0) {
          // Line exited on Left sensor (sharp 90/45 deg left corner) -> Spot Turn LEFT!
          setMotorDir(-1, 1);
        } else {
          // Line exited on Right sensor (sharp 90/45 deg right corner) -> Spot Turn RIGHT!
          setMotorDir(1, -1);
        }
        return;
      }

      // --- C. Active Black Line Seen -> Reset white timer & steer cleanly ---
      s_lfWhiteStartMs = 0;

      switch (irMask) {
        case 0b010: // Center only -> Full-speed Straight!
          s_lfLastDir = 0;
          setMotorDir(1, 1);
          break;

        case 0b110: // Left + Center -> Smooth Arc Left (Left=STOP, Right=FWD)
          s_lfLastDir        = -1;
          s_lfLastNonZeroDir = -1;
          setMotorDir(0, 1);
          break;

        case 0b011: // Center + Right -> Smooth Arc Right (Left=FWD, Right=STOP)
          s_lfLastDir        = 1;
          s_lfLastNonZeroDir = 1;
          setMotorDir(1, 0);
          break;

        case 0b100: // Far Left only -> Crisp Spot Turn Left (Left=REV, Right=FWD)
          s_lfLastDir        = -1;
          s_lfLastNonZeroDir = -1;
          setMotorDir(-1, 1);
          break;

        case 0b001: // Far Right only -> Crisp Spot Turn Right (Left=FWD, Right=REV)
          s_lfLastDir        = 1;
          s_lfLastNonZeroDir = 1;
          setMotorDir(1, -1);
          break;

        case 0b101: // Left + Right split -> Hold straight
        default:
          setMotorDir(1, 1);
          break;
      }
      break;
    }

    // ------------------------------------------------------------------------
    // 2. BRAKE_STOP: Active 100 ms short-brake kills momentum right on End Bar
    // ------------------------------------------------------------------------
    case LF_STATE_BRAKE_STOP: {
      brakeMotorsImmediate();
      if (nowMs - s_lfStateMs >= LF_FINISH_BRAKE_MS) {
        stopMotorsImmediate();
        s_lfState = LF_STATE_FINISHED;
        Serial.println(F("[AUTO-IR] Parked cleanly. Tap SQUARE (or Share) for Manual."));
      }
      break;
    }

    // ------------------------------------------------------------------------
    // 3. FINISHED: Hold motors stopped until driver switches mode
    // ------------------------------------------------------------------------
    case LF_STATE_FINISHED:
    default: {
      stopMotorsImmediate();
      break;
    }
  }
}
