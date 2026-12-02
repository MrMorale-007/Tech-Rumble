/*
 * ============================================================================
 *  Tech Rumble 2 — Step 1 Motor Hardware Layer (2x TB6612FNG)
 *  File: faisaolllll/hardware.ino
 *
 *  STRICT HARDWARE ISOLATION:
 *   - ALL GPIO definitions, pinMode/digitalWrite calls, ESP32 Core 2.0.17 LEDC
 *     PWM setup (ledcSetup / ledcAttachPin / ledcWrite), slew-rate limiting,
 *     and non-blocking Serial motor bench tests live strictly in this file.
 *   - Uses primitive parameter types only so Arduino IDE's auto-prototyper
 *     compiles cleanly with zero type-hoisting errors.
 *
 *  LOCKED PCB MOTOR PINOUT (Full PinOut Scheme.png — 38-Pin ESP32 DevKit V1):
 *   - U4 Front TB6612FNG:
 *       M1 Front-Left  (FL): PWMA = IO25 (LEDC Ch 0), AIN1 = IO27, AIN2 = IO26
 *       M2 Front-Right (FR): PWMB = IO13 (LEDC Ch 1), BIN1 = IO14, BIN2 = IO12
 *   - U5 Rear TB6612FNG:
 *       M3 Rear-Left   (RL): PWMA = IO15 (LEDC Ch 2), AIN1 = IO4,  AIN2 = IO2
 *       M4 Rear-Right  (RR): PWMB = IO5  (LEDC Ch 3), BIN1 = IO16, BIN2 = IO17
 *   - NOTE: IO2 & IO4 belong to U5 Rear-Left motor — NEVER toggle IO2 as LED!
 *   - NOTE: IO12 is MTDI boot strapping pin — TB6612FNG BIN2 internal pull-down
 *           keeps it LOW at boot (never add an external pull-up to IO12).
 * ============================================================================
 */

// ============================================================================
//  1. LOCKED 2x TB6612FNG GPIO & ESP32 CORE 2.0.17 LEDC DEFINITIONS
// ============================================================================

// U4 Front Driver (FL + FR)
#define PIN_M_FL_PWM        25   // U4 PWMA — LEDC Ch 0 (20 kHz, 8-bit)
#define PIN_M_FL_IN1        27   // U4 AIN1
#define PIN_M_FL_IN2        26   // U4 AIN2

#define PIN_M_FR_PWM        13   // U4 PWMB — LEDC Ch 1 (20 kHz, 8-bit)
#define PIN_M_FR_IN1        14   // U4 BIN1
#define PIN_M_FR_IN2        12   // U4 BIN2 (MTDI strapping pin)

// U5 Rear Driver (RL + RR)
#define PIN_M_RL_PWM        15   // U5 PWMA — LEDC Ch 2 (20 kHz, 8-bit)
#define PIN_M_RL_IN1         4   // U5 AIN1
#define PIN_M_RL_IN2         2   // U5 AIN2 (do NOT use as status LED!)

#define PIN_M_RR_PWM         5   // U5 PWMB — LEDC Ch 3 (20 kHz, 8-bit)
#define PIN_M_RR_IN1        16   // U5 BIN1
#define PIN_M_RR_IN2        17   // U5 BIN2

// Core 2.0.17 LEDC channels (20 kHz ultrasonic PWM = silent MOSFET operation)
#define LEDC_CH_M_FL         0
#define LEDC_CH_M_FR         1
#define LEDC_CH_M_RL         2
#define LEDC_CH_M_RR         3
#define LEDC_MOTOR_FREQ_HZ 20000
#define LEDC_MOTOR_RES_BITS  8

// ============================================================================
//  2. WHEEL DIRECTION POLARITY & SLEW CALIBRATION
// ============================================================================

// Flip any flag to `true` if that wheel spins backward during Serial 'm' test!
static const bool     MOTOR_FL_INVERT    = false;  // 0: U4 M1 Front-Left
static const bool     MOTOR_FR_INVERT    = false;  // 1: U4 M2 Front-Right
static const bool     MOTOR_RL_INVERT    = false;  // 2: U5 M3 Rear-Left
static const bool     MOTOR_RR_INVERT    = false;  // 3: U5 M4 Rear-Right

static const int      MOTOR_PWM_MAX      = 255;
static const int      MOTOR_DEADBAND_PWM = 22;     // Below 22 PWM, JGA25-370 stalls -> coast
static const uint32_t MOTOR_SLEW_MS      = 10UL;   // 100 Hz PWM ramp update

// ============================================================================
//  3. INTERNAL DRIVER STATE
// ============================================================================

struct MotorChannelMap {
  uint8_t in1;
  uint8_t in2;
  uint8_t pwmPin;
  uint8_t ledcCh;
  bool    invert;
};

static const MotorChannelMap MOTOR_MAP[4] = {
  { PIN_M_FL_IN1, PIN_M_FL_IN2, PIN_M_FL_PWM, LEDC_CH_M_FL, MOTOR_FL_INVERT }, // 0: FL
  { PIN_M_FR_IN1, PIN_M_FR_IN2, PIN_M_FR_PWM, LEDC_CH_M_FR, MOTOR_FR_INVERT }, // 1: FR
  { PIN_M_RL_IN1, PIN_M_RL_IN2, PIN_M_RL_PWM, LEDC_CH_M_RL, MOTOR_RL_INVERT }, // 2: RL
  { PIN_M_RR_IN1, PIN_M_RR_IN2, PIN_M_RR_PWM, LEDC_CH_M_RR, MOTOR_RR_INVERT }  // 3: RR
};

static int      s_motorTarget[4]   = { 0, 0, 0, 0 };
static int      s_motorCurrent[4]  = { 0, 0, 0, 0 };
static bool     s_brakeActive      = false;
static int      s_motorSlewStep    = 22;
static uint32_t s_lastMotorSlewMs  = 0;

// Serial bench-test state
static bool     s_telemetryOn      = false;
static uint32_t s_lastTelemetryMs  = 0;
static uint8_t  s_benchWheelStep   = 0;   // 0=idle, 1=FL, 2=FR, 3=RL, 4=RR
static uint32_t s_benchWheelMs     = 0;
static char     s_serialBuf[32];
static uint8_t  s_serialLen        = 0;

// ============================================================================
//  4. LOW-LEVEL TB6612FNG H-BRIDGE HELPERS
// ============================================================================

static void applyTb6612Raw(uint8_t idx, int pwm) {
  if (idx >= 4) {
    return;
  }
  const MotorChannelMap &m = MOTOR_MAP[idx];

  if (pwm >  MOTOR_PWM_MAX) pwm =  MOTOR_PWM_MAX;
  if (pwm < -MOTOR_PWM_MAX) pwm = -MOTOR_PWM_MAX;

  if (abs(pwm) < MOTOR_DEADBAND_PWM) {
    // TB6612FNG Coast (IN1=LOW, IN2=LOW, PWM=0)
    digitalWrite(m.in1, LOW);
    digitalWrite(m.in2, LOW);
    ledcWrite(m.ledcCh, 0);
    return;
  }

  const int signedCmd = m.invert ? -pwm : pwm;
  if (signedCmd > 0) {
    digitalWrite(m.in1, HIGH);
    digitalWrite(m.in2, LOW);
    ledcWrite(m.ledcCh, (uint32_t)signedCmd);
  } else {
    digitalWrite(m.in1, LOW);
    digitalWrite(m.in2, HIGH);
    ledcWrite(m.ledcCh, (uint32_t)(-signedCmd));
  }
}

static void updateMotorsSlew(uint32_t nowMs) {
  if (nowMs - s_lastMotorSlewMs < MOTOR_SLEW_MS) {
    return;
  }
  s_lastMotorSlewMs = nowMs;

  if (s_brakeActive) {
    return; // Keep active short-brake engaged until next drive/stop command
  }

  for (uint8_t i = 0; i < 4; i++) {
    const int diff = s_motorTarget[i] - s_motorCurrent[i];
    if      (diff >  s_motorSlewStep) s_motorCurrent[i] += s_motorSlewStep;
    else if (diff < -s_motorSlewStep) s_motorCurrent[i] -= s_motorSlewStep;
    else                              s_motorCurrent[i]  = s_motorTarget[i];

    applyTb6612Raw(i, s_motorCurrent[i]);
  }
}

static void updateBenchWheelSequence(uint32_t nowMs) {
  if (s_benchWheelStep == 0) {
    return;
  }
  if (nowMs - s_benchWheelMs < 750UL) {
    return;
  }
  s_benchWheelMs = nowMs;
  s_benchWheelStep++;

  switch (s_benchWheelStep) {
    case 2:
      Serial.println(F("[BENCH] 2/4 -> U4 M2 Front-Right (FR) FORWARD (+120)..."));
      setMotorTarget4(0, 120, 0, 0);
      break;
    case 3:
      Serial.println(F("[BENCH] 3/4 -> U5 M3 Rear-Left   (RL) FORWARD (+120)..."));
      setMotorTarget4(0, 0, 120, 0);
      break;
    case 4:
      Serial.println(F("[BENCH] 4/4 -> U5 M4 Rear-Right  (RR) FORWARD (+120)..."));
      setMotorTarget4(0, 0, 0, 120);
      break;
    default:
      s_benchWheelStep = 0;
      stopMotorsImmediate();
      Serial.println(F("[BENCH] 4-wheel test DONE. Flip MOTOR_*_INVERT in hardware.ino if any wheel spun backward."));
      break;
  }
}

// ============================================================================
//  5. PUBLIC MOTOR HARDWARE API
// ============================================================================

void initMotorHardware() {
  for (uint8_t i = 0; i < 4; i++) {
    // Set direction pins LOW before attaching PWM -> zero power-up wheel twitch!
    pinMode(MOTOR_MAP[i].in1, OUTPUT);
    digitalWrite(MOTOR_MAP[i].in1, LOW);
    pinMode(MOTOR_MAP[i].in2, OUTPUT);
    digitalWrite(MOTOR_MAP[i].in2, LOW);

    // ESP32 Arduino Core 2.0.17 LEDC setup (20 kHz, 8-bit)
    ledcSetup(MOTOR_MAP[i].ledcCh, LEDC_MOTOR_FREQ_HZ, LEDC_MOTOR_RES_BITS);
    ledcAttachPin(MOTOR_MAP[i].pwmPin, MOTOR_MAP[i].ledcCh);
    ledcWrite(MOTOR_MAP[i].ledcCh, 0);
  }

  s_lastMotorSlewMs = millis();
  Serial.println(F("[HW] 2x TB6612FNG initialized (FL:25/27/26, FR:13/14/12, RL:15/4/2, RR:5/16/17 @ 20 kHz)."));
}

void updateMotorHardware(uint32_t nowMs) {
  updateBenchWheelSequence(nowMs);
  updateMotorsSlew(nowMs);
}

void setMotorSlewStep(int stepPer10Ms) {
  if (stepPer10Ms < 5)   stepPer10Ms = 5;
  if (stepPer10Ms > 255) stepPer10Ms = 255;
  s_motorSlewStep = stepPer10Ms;
}

void setMotorTarget4(int flPwm, int frPwm, int rlPwm, int rrPwm) {
  s_brakeActive     = false;
  s_motorTarget[0]  = constrain(flPwm, -MOTOR_PWM_MAX, MOTOR_PWM_MAX);
  s_motorTarget[1]  = constrain(frPwm, -MOTOR_PWM_MAX, MOTOR_PWM_MAX);
  s_motorTarget[2]  = constrain(rlPwm, -MOTOR_PWM_MAX, MOTOR_PWM_MAX);
  s_motorTarget[3]  = constrain(rrPwm, -MOTOR_PWM_MAX, MOTOR_PWM_MAX);
}

void setMotorTarget(int leftPwm, int rightPwm) {
  setMotorTarget4(leftPwm, rightPwm, leftPwm, rightPwm);
}

void stopMotorsImmediate() {
  s_brakeActive = false;
  for (uint8_t i = 0; i < 4; i++) {
    s_motorTarget[i]  = 0;
    s_motorCurrent[i] = 0;
    digitalWrite(MOTOR_MAP[i].in1, LOW);
    digitalWrite(MOTOR_MAP[i].in2, LOW);
    ledcWrite(MOTOR_MAP[i].ledcCh, 0);
  }
}

void brakeMotorsImmediate() {
  // Active TB6612FNG short-brake on all 4 channels (IN1=HIGH, IN2=HIGH, PWM=255)
  s_brakeActive = true;
  for (uint8_t i = 0; i < 4; i++) {
    s_motorTarget[i]  = 0;
    s_motorCurrent[i] = 0;
    digitalWrite(MOTOR_MAP[i].in1, HIGH);
    digitalWrite(MOTOR_MAP[i].in2, HIGH);
    ledcWrite(MOTOR_MAP[i].ledcCh, MOTOR_PWM_MAX);
  }
}

bool isBenchMotorTestRunning() {
  return (s_benchWheelStep != 0);
}

void cancelBenchTest() {
  if (s_benchWheelStep != 0) {
    s_benchWheelStep = 0;
    stopMotorsImmediate();
  }
}

// ============================================================================
//  6. NON-BLOCKING SERIAL BENCH HELPER ('?', 'm', 's', 'x')
// ============================================================================

static void printBenchHelp() {
  Serial.println(F("\n--- faisaolllll Serial Menu ---"));
  Serial.println(F("  ? or h : Show this menu"));
  Serial.println(F("  m      : Spin each wheel forward one-by-one (FL -> FR -> RL -> RR)"));
  Serial.println(F("           (Works when PS5 is disconnected OR paused via Share button)"));
  Serial.println(F("  s      : Toggle 5 Hz live stick + motor PWM telemetry"));
  Serial.println(F("  x      : Immediate emergency motor STOP"));
  Serial.println(F("-------------------------------\n"));
}

static void processSerialCommand(const char* cmd, uint32_t nowMs, bool ps5Connected, bool drivePaused) {
  if (cmd[0] == '\0') {
    return;
  }
  switch (cmd[0]) {
    case '?':
    case 'h':
    case 'H':
      printBenchHelp();
      break;

    case 'x':
    case 'X':
      cancelBenchTest();
      stopMotorsImmediate();
      Serial.println(F("[BENCH] EMERGENCY STOP -> All 4 motors 0."));
      break;

    case 's':
    case 'S':
      s_telemetryOn = !s_telemetryOn;
      Serial.print(F("[BENCH] Live motor telemetry -> "));
      Serial.println(s_telemetryOn ? F("ON") : F("OFF"));
      break;

    case 'm':
    case 'M':
      if (ps5Connected && !drivePaused) {
        Serial.println(F("[BENCH] Tap Share(Create) on PS5 to pause driving before running 'm' wheel test."));
      } else {
        s_benchWheelStep = 1;
        s_benchWheelMs   = nowMs;
        Serial.println(F("[BENCH] 1/4 -> U4 M1 Front-Left  (FL) FORWARD (+120)..."));
        setMotorTarget4(120, 0, 0, 0);
      }
      break;

    default:
      Serial.println(F("[BENCH] Unknown command. Send '?' for help."));
      break;
  }
}

void handleSerialBench(uint32_t nowMs, bool ps5Connected, bool drivePaused, int8_t rawLY, int8_t rawRX) {
  while (Serial.available() > 0) {
    const char c = (char)Serial.read();
    if (c == '\r' || c == '\n') {
      if (s_serialLen > 0) {
        s_serialBuf[s_serialLen] = '\0';
        processSerialCommand(s_serialBuf, nowMs, ps5Connected, drivePaused);
        s_serialLen = 0;
      }
    } else if (s_serialLen < sizeof(s_serialBuf) - 1) {
      s_serialBuf[s_serialLen++] = c;
    }
  }

  if (s_telemetryOn && (nowMs - s_lastTelemetryMs >= 200UL)) {
    s_lastTelemetryMs = nowMs;
    Serial.print(F("[TEL] PS5:"));
    if (!ps5Connected)     Serial.print(F("WAIT"));
    else if (drivePaused)  Serial.print(F("PAUSED"));
    else if (s_brakeActive)Serial.print(F("BRAKE"));
    else                   Serial.print(F("ACTIVE"));
    Serial.print(F(" | LY:"));  Serial.print((int)rawLY);
    Serial.print(F(" RX:"));    Serial.print((int)rawRX);
    Serial.print(F(" | PWM FL:")); Serial.print(s_motorCurrent[0]);
    Serial.print(F(" FR:"));       Serial.print(s_motorCurrent[1]);
    Serial.print(F(" RL:"));       Serial.print(s_motorCurrent[2]);
    Serial.print(F(" RR:"));       Serial.println(s_motorCurrent[3]);
  }
}
