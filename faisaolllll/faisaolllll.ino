/*
 * ============================================================================
 *  Tech Rumble 2 — Step 1 (From Zero): PS5 DualSense Car Movement
 *  File: faisaolllll/faisaolllll.ino
 *
 *  TARGET STACK:
 *   - Board:      38-Pin ESP32 DevKit V1 (DOIT ESP32 DEVKIT V1)
 *   - Core:       ESP32 Arduino Core 2.0.17 (2.x LEDC API)
 *   - Controller: Sony PS5 DualSense via ps5-esp32 (rodneybakiskan)
 *   - Drivers:    2x TB6612FNG (4 independent 20 kHz silent PWM channels)
 *   - Structure:  Flat .ino tabs only (faisaolllll.ino + hardware.ino)
 *   - Isolation:  ZERO GPIO or LEDC calls here — all motor hardware lives
 *                 strictly inside hardware.ino.
 *   - Timing:     100% non-blocking millis() scheduling (zero delay()).
 *
 *  PS5 DUALSENSE CONTROLS (ARCADE 2-STICK):
 *   - Left Stick Y         : Forward / Reverse throttle (deadzone + expo)
 *   - Right Stick X        : Left / Right steering (deadzone + expo)
 *   - L2 Trigger (hold)    : Slow / Precision Gear (~43% max PWM)
 *   - Default (no trigger) : Normal Gear (~73% max PWM)
 *   - R2 Trigger (hold)    : Boost Gear (100% max PWM)
 *   - L3 Button (hold)     : Active H-Bridge Short-Brake (holds car on slopes)
 *   - Create / Share (tap) : Toggle Safe Pause (Blue LED) <-> Drive Active (Green LED)
 *
 *  HOW TO PAIR PS5 CONTROLLER:
 *   1. Turn OFF Bluetooth on nearby phone/PC if previously paired to the controller.
 *   2. Power on the ESP32.
 *   3. Hold PS Button + Create(Share) on DualSense until lightbar double-blinks blue.
 *   4. DualSense lightbar turns solid GREEN and rumbles once connected!
 * ============================================================================
 */

#include <ps5Controller.h>

// ============================================================================
//  1. CONFIGURATION & TUNING CONSTANTS
// ============================================================================

// PS5 DualSense Bluetooth MAC address
static const char* PS5_MAC_ADDRESS = "90:b6:85:ed:eb:5c";

// Non-blocking loop intervals
static const uint32_t CONTROL_TICK_MS       = 20UL;   // 50 Hz controller & drive update
static const uint32_t PS5_FEEDBACK_MIN_MS   = 250UL;  // Rate-limit DualSense LED/rumble packets

// Stick & trigger feel
static const int      STICK_DEADZONE        = 16;     // ~12.5% center deadzone (eliminates drift)
static const uint8_t  TRIGGER_THRESHOLD     = 100;    // L2 / R2 activation threshold (0..255)
static const float    STICK_EXPO_BLEND      = 0.35f;  // 65% linear + 35% quadratic for smooth center
static const float    STEER_GAIN            = 0.85f;  // Crisp turning without over-sensitive spinout

// 3 Speed Gears (PWM 0..255 + slew step per 10 ms)
static const int      PWM_GEAR_SLOW         = 110;    // L2 held (~43% speed)
static const int      PWM_GEAR_NORMAL       = 185;    // Default (~73% speed)
static const int      PWM_GEAR_BOOST        = 255;    // R2 held (100% speed)

static const int      SLEW_GEAR_SLOW        = 12;     // Gentle acceleration
static const int      SLEW_GEAR_NORMAL      = 22;     // Balanced acceleration
static const int      SLEW_GEAR_BOOST        = 38;     // Punchy acceleration

// ============================================================================
//  2. HARDWARE.INO API PROTOTYPES (Strict Hardware Isolation Boundary)
// ============================================================================

void initMotorHardware();
void updateMotorHardware(uint32_t nowMs);
void setMotorSlewStep(int stepPer10Ms);
void setMotorTarget(int leftPwm, int rightPwm);
void setMotorTarget4(int flPwm, int frPwm, int rlPwm, int rrPwm);
void stopMotorsImmediate();
void brakeMotorsImmediate();
bool isBenchMotorTestRunning();
void cancelBenchTest();
void handleSerialBench(uint32_t nowMs, bool ps5Connected, bool drivePaused, int8_t rawLY, int8_t rawRX);

// ============================================================================
//  3. RUNTIME STATE
// ============================================================================

static volatile bool g_ps5DisconnectFlag = false;

static bool     s_ps5Connected       = false;
static bool     s_ps5WasConnected    = false;
static bool     s_drivePaused        = false;  // Toggled via Share(Create) button
static bool     s_prevShareBtn       = false;
static uint32_t s_lastControlTickMs  = 0;

// DualSense Lightbar & Rumble rate-limiter state
static uint8_t       s_ledR = 0, s_ledG = 0, s_ledB = 0;
static uint8_t       s_rumbleSmall = 0, s_rumbleLarge = 0;
static uint32_t      s_rumbleEndMs      = 0;
static volatile bool s_ps5FeedbackDirty = false;
static uint32_t      s_lastPs5SendMs    = 0;

// ============================================================================
//  4. PS5 BLUETOOTH CALLBACKS (Core 0 Safe — Flags Only!)
// ============================================================================

void onPs5Connect() {
  s_ps5FeedbackDirty = true;
}

void onPs5Disconnect() {
  g_ps5DisconnectFlag = true;
}

// ============================================================================
//  5. DUALSENSE FEEDBACK & ARCADE DRIVE HELPERS
// ============================================================================

static void triggerRumble(uint8_t smallMotor, uint8_t largeMotor, uint32_t durationMs, uint32_t nowMs) {
  s_rumbleSmall      = smallMotor;
  s_rumbleLarge      = largeMotor;
  s_rumbleEndMs      = nowMs + durationMs;
  s_ps5FeedbackDirty = true;
}

static void refreshLightbar() {
  // Green = Drive Active, Blue = Safe Pause
  const uint8_t r = 0;
  const uint8_t g = s_drivePaused ? 0   : 120;
  const uint8_t b = s_drivePaused ? 120 : 0;

  if (r != s_ledR || g != s_ledG || b != s_ledB) {
    s_ledR             = r;
    s_ledG             = g;
    s_ledB             = b;
    s_ps5FeedbackDirty = true;
  }
}

static void servicePs5Feedback(uint32_t nowMs) {
  if (!s_ps5Connected) {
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

static float applyDeadzoneAndExpo(int8_t rawStick, int deadzone) {
  const int val    = (int)rawStick;
  const int absVal = abs(val);
  if (absVal <= deadzone) {
    return 0.0f;
  }

  float norm = (float)(absVal - deadzone) / (127.0f - (float)deadzone);
  if (norm > 1.0f) {
    norm = 1.0f;
  }

  // Smooth blend of linear + quadratic response for fine low-speed control
  const float curved = (1.0f - STICK_EXPO_BLEND) * norm + STICK_EXPO_BLEND * (norm * norm);
  return (val < 0) ? -curved : curved;
}

static void updateConnectionWatchdog(uint32_t nowMs) {
  bool connectedNow = ps5.isConnected();
  if (g_ps5DisconnectFlag) {
    g_ps5DisconnectFlag = false;
    connectedNow        = false;
  }
  s_ps5Connected = connectedNow;

  // Newly connected
  if (connectedNow && !s_ps5WasConnected) {
    cancelBenchTest();
    stopMotorsImmediate();
    s_drivePaused  = false;
    s_prevShareBtn = ps5.Share();
    refreshLightbar();
    triggerRumble(90, 0, 160, nowMs);
    Serial.println(F("[PS5] DualSense CONNECTED -> Drive ACTIVE (Green LED)."));
  }

  // Disconnected fail-safe: stop all 4 wheels immediately!
  if (!connectedNow && s_ps5WasConnected) {
    stopMotorsImmediate();
    Serial.println(F("[FAILSAFE] PS5 DualSense DISCONNECTED -> Motors STOPPED."));
  }

  s_ps5WasConnected = connectedNow;
}

static void updateArcadeDrive(uint32_t nowMs) {
  if (!s_ps5Connected) {
    // Keep motors stopped unless user started Serial 'm' wheel test while offline
    if (!isBenchMotorTestRunning()) {
      stopMotorsImmediate();
    }
    return;
  }

  // Rising-edge Share(Create) button toggles Safe Pause ON/OFF
  const bool shareNow = ps5.Share();
  if (shareNow && !s_prevShareBtn) {
    s_drivePaused = !s_drivePaused;
    cancelBenchTest();
    stopMotorsImmediate();
    refreshLightbar();
    triggerRumble(110, 0, 140, nowMs);
    Serial.print(F("[DRIVE] State -> "));
    Serial.println(s_drivePaused ? F("PAUSED (Blue LED)") : F("ACTIVE (Green LED)"));
  }
  s_prevShareBtn = shareNow;

  if (s_drivePaused) {
    if (!isBenchMotorTestRunning()) {
      stopMotorsImmediate();
    }
    return;
  }

  // Any active driving cancels Serial bench test if one was running
  cancelBenchTest();

  // Hold L3 for active H-bridge short-brake (locks wheels immediately)
  if (ps5.L3()) {
    brakeMotorsImmediate();
    return;
  }

  // Speed gear selection (Slow L2 takes safety priority over Boost R2)
  int maxPwm   = PWM_GEAR_NORMAL;
  int slewStep = SLEW_GEAR_NORMAL;
  if (ps5.L2Value() >= TRIGGER_THRESHOLD) {
    maxPwm   = PWM_GEAR_SLOW;
    slewStep = SLEW_GEAR_SLOW;
  } else if (ps5.R2Value() >= TRIGGER_THRESHOLD) {
    maxPwm   = PWM_GEAR_BOOST;
    slewStep = SLEW_GEAR_BOOST;
  }
  setMotorSlewStep(slewStep);

  // Arcade 2-Stick Mix:
  //   ps5.LStickY(): +127 Forward, -128 Reverse
  //   ps5.RStickX(): +127 Right,   -128 Left
  const float throttle = applyDeadzoneAndExpo(ps5.LStickY(), STICK_DEADZONE);
  const float steer    = applyDeadzoneAndExpo(ps5.RStickX(), STICK_DEADZONE) * STEER_GAIN;

  float leftNorm  = throttle + steer;
  float rightNorm = throttle - steer;

  // Proportional normalization preserves crisp steering even at full throttle
  const float peak = fmaxf(fabsf(leftNorm), fabsf(rightNorm));
  if (peak > 1.0f) {
    leftNorm  /= peak;
    rightNorm /= peak;
  }

  const int leftPwm  = (int)(leftNorm  * (float)maxPwm);
  const int rightPwm = (int)(rightNorm * (float)maxPwm);
  setMotorTarget(leftPwm, rightPwm);
}

// ============================================================================
//  6. ARDUINO SETUP & NON-BLOCKING MAIN LOOP
// ============================================================================

void setup() {
  Serial.begin(115200);
  Serial.println();
  Serial.println(F("========================================================="));
  Serial.println(F(" Tech Rumble 2 — Step 1: PS5 Car Movement (faisaolllll)"));
  Serial.println(F(" ESP32 Core 2.0.17 | 2x TB6612FNG (20 kHz) | DualSense"));
  Serial.println(F("========================================================="));

  // 1. Initialize 2x TB6612FNG motor pins safely (all 4 motors OFF)
  initMotorHardware();

  // 2. Start PS5 DualSense Bluetooth connection listener
  ps5.attachOnConnect(onPs5Connect);
  ps5.attachOnDisconnect(onPs5Disconnect);
  ps5.begin(PS5_MAC_ADDRESS);

  s_lastControlTickMs = millis();

  Serial.print(F("[PS5] Waiting for DualSense MAC: "));
  Serial.println(PS5_MAC_ADDRESS);
  Serial.println(F("[BOOT] Send '?' in Serial Monitor (115200) for wheel bench test."));
}

void loop() {
  const uint32_t nowMs = millis();

  // 1. High-frequency non-blocking motor slew-rate & bench-test servicing (100 Hz)
  updateMotorHardware(nowMs);

  // 2. Non-blocking Serial bench console ('?', 'm' 4-wheel test, 's' telemetry, 'x' stop)
  const int8_t rawLY = s_ps5Connected ? ps5.LStickY() : 0;
  const int8_t rawRX = s_ps5Connected ? ps5.RStickX() : 0;
  handleSerialBench(nowMs, s_ps5Connected, s_drivePaused, rawLY, rawRX);

  // 3. Fixed 50 Hz (20 ms) PS5 controller & Arcade drive loop
  if (nowMs - s_lastControlTickMs >= CONTROL_TICK_MS) {
    s_lastControlTickMs = nowMs;

    updateConnectionWatchdog(nowMs);
    updateArcadeDrive(nowMs);
    servicePs5Feedback(nowMs);
  }
}
