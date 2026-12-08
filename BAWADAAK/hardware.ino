/*
 * ============================================================================
 *  Tech Rumble 2 — Step 5/6 Hardware Layer
 *  (Pure Digital Motors + 3x HC-SR04 ISR + 3x Digital IR + 3-Axis MPU-6050
 *   + On-Hold 6-Servo PCA9685 Arm Driver)
 *  File: BAWADAAK/hardware.ino
 *
 *  STRICT HARDWARE ISOLATION:
 *   - ALL GPIO definitions, pinMode/digitalWrite/digitalRead calls, I2C (Wire)
 *     MPU-6050 driver, 3-channel HC-SR04 IRAM_ATTR ISRs, 3-channel Digital IR
 *     reads, and Serial bench/telemetry tools live strictly in this file.
 *   - NO motor PWM / LEDC and NO analog ADC reads — pure digital HIGH/LOW!
 *   - Uses primitive parameter types only so Arduino IDE's auto-prototyper
 *     compiles cleanly with zero type-hoisting errors.
 *
 *  LOCKED HARDWARE PINOUT (38-Pin ESP32 DevKit V1):
 *   - 4 Motors (Pure Digital ON/OFF — 8 direction pins, NO PWM pins):
 *       Front-Left  (FL): IN1 = IO27, IN2 = IO26
 *       Front-Right (FR): IN1 = IO14, IN2 = IO12 (MTDI strapping pin — no pull-up!)
 *       Rear-Left   (RL): IN1 = IO4,  IN2 = IO2  (NEVER toggle IO2 as status LED!)
 *       Rear-Right  (RR): IN1 = IO16, IN2 = IO17
 *   - 3x HC-SR04 Ultrasonic Sensors (+5V powered, 1k/(1k+1k) ECHO dividers -> 3.33V):
 *       Front : TRIG = IO21, ECHO = IO22 (ISR CHANGE, phase 0)
 *       Left  : TRIG = IO32, ECHO = IO33 (ISR CHANGE, phase 1)
 *       Right : TRIG = IO23, ECHO = IO36 (VP input-only, ISR CHANGE, phase 2)
 *   - 3x Digital IR Modules (LM393 / FC-51 / HW-201 — digitalRead HIGH/LOW):
 *       Left   : IO39 (VN, input-only)
 *       Center : IO34 (input-only)
 *       Right  : IO35 (input-only)
 *   - MPU-6050 6-Axis IMU (Shared Custom I2C Bus — raw Wire.h, 100 kHz robust):
 *       SDA = IO18, SCL = IO19 (auto-checks swapped 19/18 & 0x68/0x69 + auto-retries!)
 * ============================================================================
 */

// ============================================================================
//  1. LOCKED GPIO & I2C DEFINITIONS
// ============================================================================

// --- Drive Motors: 8 Direction Pins Only (PWMA/ENA tied to VCC / jumpers ON) ---
#define PIN_M_FL_IN1        27   // Front-Left  IN1
#define PIN_M_FL_IN2        26   // Front-Left  IN2

#define PIN_M_FR_IN1        14   // Front-Right IN1
#define PIN_M_FR_IN2        12   // Front-Right IN2 (MTDI strapping pin)

#define PIN_M_RL_IN1         4   // Rear-Left   IN1
#define PIN_M_RL_IN2         2   // Rear-Left   IN2 (do NOT use as status LED!)

#define PIN_M_RR_IN1        16   // Rear-Right  IN1
#define PIN_M_RR_IN2        17   // Rear-Right  IN2

// --- Ultrasonics: 3x HC-SR04 (Front=21/22, Left=32/33, Right=23/36) ---
#define PIN_US_FRONT_TRIG   21   // Front TRIG (phase 0)
#define PIN_US_FRONT_ECHO   22   // Front ECHO (1k/2k divider -> 3.33V, ISR CHANGE)
#define PIN_US_LEFT_TRIG    32   // Left  TRIG (phase 1 — zero crosstalk!)
#define PIN_US_LEFT_ECHO    33   // Left  ECHO (1k/2k divider -> 3.33V, ISR CHANGE)
#define PIN_US_RIGHT_TRIG   23   // Right TRIG (phase 2 — zero crosstalk!)
#define PIN_US_RIGHT_ECHO   36   // Right ECHO (VP input-only, 1k/2k divider -> 3.33V, ISR CHANGE)

// --- Digital IR Sensors (3-pin Digital OUT -> HIGH / LOW) ---
#define PIN_IR_LEFT         39   // Left   Digital IR (VN)
#define PIN_IR_CENTER       34   // Center Digital IR
#define PIN_IR_RIGHT        35   // Right  Digital IR

// --- Shared Custom I2C Bus (100 kHz for rock-solid GY-521 pull-up compatibility!) ---
#define PIN_I2C_SDA         18   // Primary SDA (J2 Pin 5)
#define PIN_I2C_SCL         19   // Primary SCL (J2 Pin 6)
#define I2C_CLOCK_HZ    100000UL // 100 kHz standard mode prevents GY-521 wire NACKs!
#define I2C_TIMEOUT_MS      15   // Safe non-hanging timeout
#define I2C_MPU6050_ADDR  0x68
#define I2C_PCA9685_ADDR  0x40   // 16-ch Servo Driver (shares SDA=18, SCL=19)

// ============================================================================
//  2. MOTOR, ULTRASONIC, DIGITAL IR & MPU-6050 CONSTANTS
// ============================================================================

// Flip any flag to `true` if that wheel spins backward during Serial 'm' test!
static const bool     MOTOR_FL_INVERT       = false;  // 0: Front-Left
static const bool     MOTOR_FR_INVERT       = false;  // 1: Front-Right
static const bool     MOTOR_RL_INVERT       = false;  // 2: Rear-Left
static const bool     MOTOR_RR_INVERT       = false;  // 3: Rear-Right

// HC-SR04 non-blocking 3-phase sequential timing (Front -> Left -> Right)
static const uint32_t US_PING_INTERVAL_MS   = 25UL;    // 25 ms between triggers (~13.3 Hz per sensor)
static const uint32_t US_ECHO_MIN_US        = 30UL;    // ~0.5 cm min (so close hand test registers BLOCKED, not OUT!)
static const uint32_t US_ECHO_MAX_US        = 23200UL; // ~400.0 cm maximum valid echo
static const uint32_t US_STALE_TIMEOUT_MS   = 260UL;   // Mark invalid if no valid echo for ~3.5 cycles
static const float    US_MAX_RANGE_CM       = 400.0f;

// Digital IR logic level on BLACK line (flip with 'p' in Serial if needed)
static bool           s_hwIrBlackIsHigh     = true;
static const uint32_t IR_SAMPLE_INTERVAL_MS = 5UL;     // 200 Hz non-blocking digitalRead

// MPU-6050 3-Axis Gyro configuration (+-500 deg/s so fast 12V spins never clip!)
// Uses full 3D angular rate sqrt(gx^2 + gy^2 + gz^2) for turn angle measurement,
// so 90/180 deg turns work whether GY-521 is mounted flat, upside-down, or vertically!
static const float    IMU_YAW_SIGN          = -1.0f;
static const float    IMU_GYRO_LSB_PER_DPS  = 65.5f;   // +-500 deg/s full-scale (GYRO_CONFIG=0x08)
static const float    IMU_RATE_DEADBAND_DPS = 1.2f;    // Rejects stationary 3D noise
static const uint32_t IMU_SAMPLE_MS         = 10UL;    // 100 Hz non-blocking I2C poll
static const uint32_t IMU_RETRY_MS          = 600UL;   // Auto-retry init if MPU wasn't ready at power-on
static const uint16_t IMU_CAL_SAMPLES       = 80U;     // ~0.8 s fast stationary 3-axis bias cal
static const uint32_t IMU_CAL_MAX_MS        = 3000UL;  // Finish cal even if slight vibration
static const uint8_t  IMU_MAX_ERR_STREAK    = 12U;     // Mark offline after 120 ms I2C loss

#if ENABLE_ROBOT_ARM
// --- 6-Servo PCA9685 Robotic Arm (Converted from Arduino_robot_arm_bluetooth.ino) ---
// Prescale for 60 Hz = round(25,000,000 / (4096 * 60)) - 1 = 101
static const uint8_t  PCA9685_PRESCALE_60HZ  = 101U;
static const uint8_t  PCA_ARM_CHANNELS[6]    = { 0, 4, 8, 9, 10, 11 }; // Exact channels from Arduino sketch!
static const uint16_t ARM_TICKS_0_DEG        = 150U;   // Exact map(0,   0, 180, 150, 600)
static const uint16_t ARM_TICKS_90_DEG       = 375U;   // Exact default middle position
static const uint16_t ARM_TICKS_180_DEG      = 600U;   // Exact map(180, 0, 180, 150, 600)
static const uint32_t ARM_STEP_INTERVAL_MS   = 10UL;   // Non-blocking 10 ms smooth step (replaces delay(10)!)
static const uint16_t ARM_STEP_TICKS         = 3U;     // ~1.2 deg per 10 ms smooth speed
// Per-servo safety limits (Rule 2: tune Shoulder/Elbow max so vertical height stays <= 50 cm!)
static const uint16_t ARM_MIN_TICKS[6]       = { 150, 150, 150, 150, 150, 150 };
static const uint16_t ARM_MAX_TICKS[6]       = { 600, 600, 600, 600, 600, 600 };
#endif

// ============================================================================
//  3. INTERNAL DRIVER STATE & THREAD-SAFE ISR SPINLOCK
// ============================================================================

static portMUX_TYPE s_hwMux = portMUX_INITIALIZER_UNLOCKED;

// --- Pure Digital Motors (0=FL, 1=FR, 2=RL, 3=RR) ---
struct MotorPinPair {
  uint8_t in1;
  uint8_t in2;
  bool    invert;
};

static const MotorPinPair MOTOR_PINS[4] = {
  { PIN_M_FL_IN1, PIN_M_FL_IN2, MOTOR_FL_INVERT }, // 0: FL
  { PIN_M_FR_IN1, PIN_M_FR_IN2, MOTOR_FR_INVERT }, // 1: FR
  { PIN_M_RL_IN1, PIN_M_RL_IN2, MOTOR_RL_INVERT }, // 2: RL
  { PIN_M_RR_IN1, PIN_M_RR_IN2, MOTOR_RR_INVERT }  // 3: RR
};

// Track current wheel command for telemetry: +1=FWD, -1=REV, 0=STOP, 2=BRAKE
static int8_t s_hwMotorState[4] = { 0, 0, 0, 0 };

// --- 3x Ultrasonics (0=Front, 1=Left, 2=Right) ---
struct UsChannelState {
  volatile uint32_t riseUs;
  volatile uint32_t pulseUs;
  volatile bool     newSample;
  volatile bool     inFlight;
  float             history[3];
  uint8_t           histIdx;
  float             filteredCm;
  uint32_t          lastValidMs;
  bool              valid;
};

static UsChannelState s_hwUs[3]        = {};
static uint32_t       s_lastUsPingMs   = 0;
static uint8_t        s_usPingPhase    = 0;  // 0=Front, 1=Left, 2=Right

// --- 3x Digital IR Sensors (0=Left, 1=Center, 2=Right) ---
static uint8_t        s_hwIrPin[3]     = { 0, 0, 0 };
static uint8_t        s_hwIrMask       = 0;  // bit2=Left, bit1=Center, bit0=Right (1=BLACK)
static uint32_t       s_lastIrMs       = 0;

// --- MPU-6050 3-Axis IMU State ---
static uint8_t        s_mpuAddr        = I2C_MPU6050_ADDR;
static uint8_t        s_activeSdaPin   = PIN_I2C_SDA;
static uint8_t        s_activeSclPin   = PIN_I2C_SCL;
static bool           s_imuOnline      = false;
static bool           s_imuCalibrated  = false;
static bool           s_imuCalActive   = false;
static uint16_t       s_imuCalCount    = 0;
static float          s_imuBiasSum[3]  = { 0.0f, 0.0f, 0.0f };
static float          s_imuGyroBias[3] = { 0.0f, 0.0f, 0.0f };
static uint32_t       s_imuCalStartMs  = 0;
static float          s_imuYawDeg      = 0.0f; // Signed Z-yaw for telemetry
static float          s_imuTurnDeg     = 0.0f; // 3D orientation-independent turn accumulator (>= 0)
static float          s_imuOmegaDps    = 0.0f; // Current 3D rotation speed (deg/s)
static uint32_t       s_lastImuMs      = 0;
static uint32_t       s_lastImuUs      = 0;
static uint32_t       s_lastImuRetryMs = 0;
static uint8_t        s_imuErrStreak   = 0;

#if ENABLE_ROBOT_ARM
// --- 6-Servo PCA9685 Arm Hardware State ---
static bool           s_pcaOnline         = false;
static uint16_t       s_armCurTicks[6]    = { 375, 375, 375, 375, 375, 375 };
static uint16_t       s_armTgtTicks[6]    = { 375, 375, 375, 375, 375, 375 };
static uint16_t       s_armLastWritten[6] = { 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF };
static uint32_t       s_lastArmStepMs     = 0;
static uint32_t       s_lastPcaRetryMs    = 0;
#endif

// --- Serial Bench & Stream Mode (0=OFF, 1=US 'u', 2=IR 'r', 3=Full 's', 4=MPU 'g') ---
static uint8_t        s_streamMode     = 0;
static uint32_t       s_lastStreamMs   = 0;
static uint8_t        s_benchWheelStep = 0;  // 0=idle, 1=FL, 2=FR, 3=RL, 4=RR
static uint32_t       s_benchWheelMs   = 0;
static char           s_serialBuf[32];
static uint8_t        s_serialLen      = 0;

// ============================================================================
//  4. IRAM_ATTR ULTRASONIC ECHO INTERRUPTS (Zero Blocking!)
// ============================================================================

static inline void IRAM_ATTR handleUsEchoIsr(uint8_t idx, uint8_t echoPin) {
  const uint32_t nowUs = micros();
  const int level = digitalRead(echoPin);

  portENTER_CRITICAL_ISR(&s_hwMux);
  if (level == HIGH) {
    s_hwUs[idx].riseUs   = nowUs;
    s_hwUs[idx].inFlight = true;
  } else if (s_hwUs[idx].inFlight) {
    s_hwUs[idx].pulseUs   = nowUs - s_hwUs[idx].riseUs;
    s_hwUs[idx].inFlight  = false;
    s_hwUs[idx].newSample = true;
  }
  portEXIT_CRITICAL_ISR(&s_hwMux);
}

void IRAM_ATTR isrUsFrontEcho() { handleUsEchoIsr(0, PIN_US_FRONT_ECHO); }
void IRAM_ATTR isrUsLeftEcho()  { handleUsEchoIsr(1, PIN_US_LEFT_ECHO);  }
void IRAM_ATTR isrUsRightEcho() { handleUsEchoIsr(2, PIN_US_RIGHT_ECHO); }

// ============================================================================
//  5. INTERNAL MPU-6050 3-AXIS I2C DRIVER (100 kHz + Auto-Pin/Addr Recovery)
// ============================================================================

static bool i2cWriteReg8(uint8_t addr, uint8_t reg, uint8_t val) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  Wire.write(val);
  return (Wire.endTransmission() == 0);
}

static void beginI2cPins(uint8_t sdaPin, uint8_t sclPin) {
  Wire.end();
  Wire.begin(sdaPin, sclPin, I2C_CLOCK_HZ);
  Wire.setTimeOut(I2C_TIMEOUT_MS);
  s_activeSdaPin = sdaPin;
  s_activeSclPin = sclPin;
}

static bool probeMpuOnCurrentBus(uint8_t &outAddr) {
  const uint8_t candidates[2] = { 0x68, 0x69 };
  for (uint8_t i = 0; i < 2; i++) {
    Wire.beginTransmission(candidates[i]);
    if (Wire.endTransmission() == 0) {
      outAddr = candidates[i];
      return true;
    }
  }
  return false;
}

static bool initMpu6050(uint32_t nowMs, bool verboseLog) {
  uint8_t foundAddr = 0;

  // 1. Try primary PCB pins (SDA=18, SCL=19)
  beginI2cPins(PIN_I2C_SDA, PIN_I2C_SCL);
  bool found = probeMpuOnCurrentBus(foundAddr);

  // 2. If no ACK, automatically check swapped jumper order (SDA=19, SCL=18)!
  if (!found) {
    beginI2cPins(PIN_I2C_SCL, PIN_I2C_SDA);
    found = probeMpuOnCurrentBus(foundAddr);
    if (!found) {
      // Restore primary pins (18, 19)
      beginI2cPins(PIN_I2C_SDA, PIN_I2C_SCL);
    }
  }

  if (!found) {
    s_imuOnline      = false;
    s_imuCalibrated  = false;
    s_imuCalActive   = false;
    s_lastImuRetryMs = nowMs;
    return false;
  }

  s_mpuAddr = foundAddr;

  // Reset & wake MPU-6050 cleanly (works on genuine MPU-6050, MPU-6500, and clones)
  bool ok = true;
  ok &= i2cWriteReg8(s_mpuAddr, 0x6B, 0x00); // PWR_MGMT_1: Wake from sleep (internal 8MHz osc)
  ok &= i2cWriteReg8(s_mpuAddr, 0x6B, 0x01); // PWR_MGMT_1: PLL with X-axis gyro reference
  ok &= i2cWriteReg8(s_mpuAddr, 0x1A, 0x03); // CONFIG: ~44 Hz DLPF (rejects motor vibration)
  ok &= i2cWriteReg8(s_mpuAddr, 0x19, 0x09); // SMPLRT_DIV: 100 Hz sample rate
  ok &= i2cWriteReg8(s_mpuAddr, 0x1B, 0x08); // GYRO_CONFIG: +-500 deg/s (65.5 LSB/dps)

  s_imuOnline      = ok;
  s_imuErrStreak   = 0;
  s_lastImuMs      = nowMs;
  s_lastImuUs      = micros();
  s_lastImuRetryMs = nowMs;

  if (ok) {
    if (verboseLog) {
      Serial.print(F("[MPU] Found at 0x"));
      Serial.print(s_mpuAddr, HEX);
      Serial.print(F(" on SDA="));
      Serial.print(s_activeSdaPin);
      Serial.print(F(", SCL="));
      Serial.println(s_activeSclPin);
    }
    startImuCalibration();
  }
  return ok;
}

static bool areAllMotorsStopped() {
  return (s_hwMotorState[0] == 0 && s_hwMotorState[1] == 0 &&
          s_hwMotorState[2] == 0 && s_hwMotorState[3] == 0);
}

static void updateMpu6050(uint32_t nowMs) {
  // Non-blocking auto-recovery: if MPU-6050 wasn't ready at t=0ms power-up,
  // retry every 600 ms whenever motors are stopped!
  if (!s_imuOnline) {
    if (areAllMotorsStopped() && (nowMs - s_lastImuRetryMs >= IMU_RETRY_MS)) {
      s_lastImuRetryMs = nowMs;
      initMpu6050(nowMs, true);
    }
    return;
  }

  if (nowMs - s_lastImuMs < IMU_SAMPLE_MS) {
    return;
  }
  s_lastImuMs = nowMs;

  const uint32_t nowUs = micros();
  float dtSec = (float)(nowUs - s_lastImuUs) * 1.0e-6f;
  s_lastImuUs = nowUs;
  if (dtSec < 0.001f) dtSec = 0.001f;
  if (dtSec > 0.050f) dtSec = 0.050f;

  // Read all 3 gyro axes: GYRO_XOUT_H..GYRO_ZOUT_L (registers 0x43..0x48, 6 bytes)
  Wire.beginTransmission(s_mpuAddr);
  Wire.write((uint8_t)0x43);
  if (Wire.endTransmission(false) != 0 || Wire.requestFrom(s_mpuAddr, (uint8_t)6) != 6) {
    s_imuErrStreak++;
    if (s_imuErrStreak >= IMU_MAX_ERR_STREAK) {
      s_imuOnline      = false;
      s_lastImuRetryMs = nowMs;
      Serial.println(F("[MPU] I2C lost -> OFFLINE (will auto-retry when stopped)."));
    }
    return;
  }
  s_imuErrStreak = 0;

  uint8_t raw[6];
  for (uint8_t i = 0; i < 6; i++) {
    raw[i] = (uint8_t)Wire.read();
  }

  const int16_t gxRaw = (int16_t)((raw[0] << 8) | raw[1]);
  const int16_t gyRaw = (int16_t)((raw[2] << 8) | raw[3]);
  const int16_t gzRaw = (int16_t)((raw[4] << 8) | raw[5]);

  const float gxDps = (float)gxRaw / IMU_GYRO_LSB_PER_DPS;
  const float gyDps = (float)gyRaw / IMU_GYRO_LSB_PER_DPS;
  const float gzDps = (float)gzRaw / IMU_GYRO_LSB_PER_DPS;

  // Non-blocking 3-axis stationary zero-bias calibration (~0.8 s)
  if (s_imuCalActive) {
    const float rawMag = sqrtf(gxDps * gxDps + gyDps * gyDps + gzDps * gzDps);
    if (rawMag > 35.0f && (nowMs - s_imuCalStartMs < IMU_CAL_MAX_MS - 900UL)) {
      // Car was moved during boot calibration -> restart window cleanly
      s_imuCalCount   = 0;
      s_imuBiasSum[0] = 0.0f;
      s_imuBiasSum[1] = 0.0f;
      s_imuBiasSum[2] = 0.0f;
      return;
    }
    s_imuBiasSum[0] += gxDps;
    s_imuBiasSum[1] += gyDps;
    s_imuBiasSum[2] += gzDps;
    s_imuCalCount++;

    if (s_imuCalCount >= IMU_CAL_SAMPLES || (nowMs - s_imuCalStartMs >= IMU_CAL_MAX_MS)) {
      if (s_imuCalCount > 0) {
        const float invN = 1.0f / (float)s_imuCalCount;
        s_imuGyroBias[0] = s_imuBiasSum[0] * invN;
        s_imuGyroBias[1] = s_imuBiasSum[1] * invN;
        s_imuGyroBias[2] = s_imuBiasSum[2] * invN;
      }
      s_imuCalActive  = false;
      s_imuCalibrated = true;
      s_imuYawDeg     = 0.0f;
      s_imuTurnDeg    = 0.0f;
      s_imuOmegaDps   = 0.0f;
      Serial.println(F("[MPU] 3-Axis Gyro Calibrated READY!"));
    }
    return;
  }

  const float wx = gxDps - s_imuGyroBias[0];
  const float wy = gyDps - s_imuGyroBias[1];
  const float wz = gzDps - s_imuGyroBias[2];

  // Signed Z-yaw for telemetry + 3D magnitude for orientation-independent spot turns!
  float zRate = wz * IMU_YAW_SIGN;
  if (fabsf(zRate) < 0.45f) {
    zRate = 0.0f;
  }
  s_imuYawDeg += zRate * dtSec;

  float omegaMag = sqrtf(wx * wx + wy * wy + wz * wz);
  if (omegaMag < IMU_RATE_DEADBAND_DPS) {
    omegaMag = 0.0f;
  }
  s_imuOmegaDps = omegaMag;
  s_imuTurnDeg += omegaMag * dtSec;
}

static void scanI2cBus() {
  Serial.print(F("[BENCH] Scanning I2C bus (SDA=IO"));
  Serial.print(s_activeSdaPin);
  Serial.print(F(", SCL=IO"));
  Serial.print(s_activeSclPin);
  Serial.println(F(" @ 100 kHz)..."));

  uint8_t count = 0;
  for (uint8_t addr = 1; addr < 127; addr++) {
    Wire.beginTransmission(addr);
    if (Wire.endTransmission() == 0) {
      Serial.print(F("  -> Found 0x"));
      if (addr < 16) Serial.print('0');
      Serial.print(addr, HEX);
      if (addr == 0x40) Serial.print(F(" (PCA9685 Servos)"));
      if (addr == 0x68 || addr == 0x69) Serial.print(F(" (MPU-6050 IMU)"));
      Serial.println();
      count++;
    }
  }
  if (count == 0) {
    Serial.println(F("  -> No I2C devices on current pins! Trying swapped (19, 18)..."));
    beginI2cPins(PIN_I2C_SCL, PIN_I2C_SDA);
    for (uint8_t addr = 1; addr < 127; addr++) {
      Wire.beginTransmission(addr);
      if (Wire.endTransmission() == 0) {
        Serial.print(F("  -> Found 0x"));
        if (addr < 16) Serial.print('0');
        Serial.print(addr, HEX);
        Serial.println(F(" on SWAPPED pins (SDA=19, SCL=18)!"));
        count++;
      }
    }
    if (count == 0) {
      beginI2cPins(PIN_I2C_SDA, PIN_I2C_SCL);
      Serial.println(F("  -> Still none! Check MPU-6050 VCC (5V/3V3), GND, IO18, IO19."));
    }
  }
}

// ============================================================================
//  6. INTERNAL ULTRASONIC & DIGITAL IR SERVICING
// ============================================================================

static float median3(float a, float b, float c) {
  if (a > b) { float t = a; a = b; b = t; }
  if (b > c) { float t = b; b = c; c = t; }
  if (a > b) { float t = a; a = b; b = t; }
  return b;
}

static void processUsChannel(uint8_t idx, uint32_t nowMs) {
  if (idx >= 3) {
    return;
  }
  UsChannelState &ch = s_hwUs[idx];
  bool     hasNew  = false;
  uint32_t pulseUs = 0;

  portENTER_CRITICAL(&s_hwMux);
  if (ch.newSample) {
    hasNew       = true;
    pulseUs      = ch.pulseUs;
    ch.newSample = false;
  }
  portEXIT_CRITICAL(&s_hwMux);

  if (hasNew && pulseUs >= US_ECHO_MIN_US && pulseUs <= US_ECHO_MAX_US) {
    const float cm = (float)pulseUs * 0.01715f; // Speed of sound (343 m/s) / 2 -> cm/us
    if (!ch.valid) {
      ch.history[0] = cm;
      ch.history[1] = cm;
      ch.history[2] = cm;
      ch.histIdx    = 0;
    } else {
      ch.history[ch.histIdx] = cm;
      ch.histIdx = (uint8_t)((ch.histIdx + 1U) % 3U);
    }
    ch.filteredCm  = median3(ch.history[0], ch.history[1], ch.history[2]);
    ch.lastValidMs = nowMs;
    ch.valid       = true;
  }

  if (ch.valid && (nowMs - ch.lastValidMs > US_STALE_TIMEOUT_MS)) {
    ch.valid      = false;
    ch.filteredCm = US_MAX_RANGE_CM;
  }
}

static void triggerUsPin(uint8_t trigPin) {
  digitalWrite(trigPin, LOW);
  delayMicroseconds(2);
  digitalWrite(trigPin, HIGH);
  delayMicroseconds(10); // Standard 10 us HC-SR04 trigger pulse
  digitalWrite(trigPin, LOW);
}

static void updateUltrasonics(uint32_t nowMs) {
  processUsChannel(0, nowMs);
  processUsChannel(1, nowMs);
  processUsChannel(2, nowMs);

  if (nowMs - s_lastUsPingMs < US_PING_INTERVAL_MS) {
    return;
  }
  s_lastUsPingMs = nowMs;

  if (s_usPingPhase == 0) {
    portENTER_CRITICAL(&s_hwMux);
    s_hwUs[0].inFlight = false;
    portEXIT_CRITICAL(&s_hwMux);
    triggerUsPin(PIN_US_FRONT_TRIG);
    s_usPingPhase = 1;
  } else if (s_usPingPhase == 1) {
    portENTER_CRITICAL(&s_hwMux);
    s_hwUs[1].inFlight = false;
    portEXIT_CRITICAL(&s_hwMux);
    triggerUsPin(PIN_US_LEFT_TRIG);
    s_usPingPhase = 2;
  } else {
    portENTER_CRITICAL(&s_hwMux);
    s_hwUs[2].inFlight = false;
    portEXIT_CRITICAL(&s_hwMux);
    triggerUsPin(PIN_US_RIGHT_TRIG);
    s_usPingPhase = 0;
  }
}

static void recomputeIrMask() {
  uint8_t mask = 0;
  for (uint8_t i = 0; i < 3; i++) {
    const bool isBlack = s_hwIrBlackIsHigh ? (s_hwIrPin[i] == HIGH)
                                           : (s_hwIrPin[i] == LOW);
    if (isBlack) {
      mask |= (uint8_t)(1U << (2U - i)); // bit2=Left, bit1=Center, bit0=Right
    }
  }
  s_hwIrMask = mask;
}

static void updateDigitalIrSensors(uint32_t nowMs) {
  if (nowMs - s_lastIrMs < IR_SAMPLE_INTERVAL_MS) {
    return;
  }
  s_lastIrMs = nowMs;

  s_hwIrPin[0] = (digitalRead(PIN_IR_LEFT)   == HIGH) ? 1U : 0U;
  s_hwIrPin[1] = (digitalRead(PIN_IR_CENTER) == HIGH) ? 1U : 0U;
  s_hwIrPin[2] = (digitalRead(PIN_IR_RIGHT)  == HIGH) ? 1U : 0U;
  recomputeIrMask();
}

// ============================================================================
//  7. LOW-LEVEL DIGITAL H-BRIDGE HELPERS (Pure HIGH/LOW — Zero PWM!)
// ============================================================================

static void applyMotorDigital(uint8_t idx, int8_t dir) {
  if (idx >= 4) {
    return;
  }
  const MotorPinPair &m = MOTOR_PINS[idx];

  if (dir == 0) {
    digitalWrite(m.in1, LOW);
    digitalWrite(m.in2, LOW);
    s_hwMotorState[idx] = 0;
    return;
  }

  const int8_t signedDir = m.invert ? (int8_t)(-dir) : dir;
  if (signedDir > 0) {
    digitalWrite(m.in1, HIGH);
    digitalWrite(m.in2, LOW);
    s_hwMotorState[idx] = 1;
  } else {
    digitalWrite(m.in1, LOW);
    digitalWrite(m.in2, HIGH);
    s_hwMotorState[idx] = -1;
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
      Serial.println(F("[BENCH] 2/4 -> Front-Right (FR: 14/12) FORWARD..."));
      setMotorDir4(0, 1, 0, 0);
      break;
    case 3:
      Serial.println(F("[BENCH] 3/4 -> Rear-Left   (RL:  4/2)  FORWARD..."));
      setMotorDir4(0, 0, 1, 0);
      break;
    case 4:
      Serial.println(F("[BENCH] 4/4 -> Rear-Right  (RR: 16/17) FORWARD..."));
      setMotorDir4(0, 0, 0, 1);
      break;
    default:
      s_benchWheelStep = 0;
      stopMotorsImmediate();
      Serial.println(F("[BENCH] 4-wheel test DONE. Flip MOTOR_*_INVERT in hardware.ino if any wheel spun backward."));
      break;
  }
}

// ============================================================================
//  8. PUBLIC HARDWARE API (Called by BAWADAAK.ino & autonomous tabs)
// ============================================================================

#if ENABLE_ROBOT_ARM
static bool initPca9685Arm(uint32_t nowMs);
static void updatePca9685ArmSmooth(uint32_t nowMs);
#endif

void initHardware() {
  const uint32_t nowMs = millis();

  // 1. Initialize all 8 digital motor direction pins LOW (zero twitch at boot)
  for (uint8_t i = 0; i < 4; i++) {
    pinMode(MOTOR_PINS[i].in1, OUTPUT);
    digitalWrite(MOTOR_PINS[i].in1, LOW);
    pinMode(MOTOR_PINS[i].in2, OUTPUT);
    digitalWrite(MOTOR_PINS[i].in2, LOW);
    s_hwMotorState[i] = 0;
  }

  // 2. Initialize 3x HC-SR04 Ultrasonic TRIG outputs & ECHO CHANGE interrupts
  pinMode(PIN_US_FRONT_TRIG, OUTPUT); digitalWrite(PIN_US_FRONT_TRIG, LOW);
  pinMode(PIN_US_LEFT_TRIG,  OUTPUT); digitalWrite(PIN_US_LEFT_TRIG,  LOW);
  pinMode(PIN_US_RIGHT_TRIG, OUTPUT); digitalWrite(PIN_US_RIGHT_TRIG, LOW);

  pinMode(PIN_US_FRONT_ECHO, INPUT);
  pinMode(PIN_US_LEFT_ECHO,  INPUT);
  pinMode(PIN_US_RIGHT_ECHO, INPUT);

  for (uint8_t ch = 0; ch < 3; ch++) {
    for (uint8_t k = 0; k < 3; k++) {
      s_hwUs[ch].history[k] = US_MAX_RANGE_CM;
    }
    s_hwUs[ch].filteredCm = US_MAX_RANGE_CM;
    s_hwUs[ch].valid      = false;
  }

  attachInterrupt(digitalPinToInterrupt(PIN_US_FRONT_ECHO), isrUsFrontEcho, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_US_LEFT_ECHO),  isrUsLeftEcho,  CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_US_RIGHT_ECHO), isrUsRightEcho, CHANGE);

  // 3. Initialize 3x Digital IR input pins (39, 34, 35)
  pinMode(PIN_IR_LEFT,   INPUT);
  pinMode(PIN_IR_CENTER, INPUT);
  pinMode(PIN_IR_RIGHT,  INPUT);

  // 4. Initialize Shared I2C Bus (100 kHz) + MPU-6050 (auto-retries in loop if still powering up!)
  initMpu6050(nowMs, false);

#if ENABLE_ROBOT_ARM
  initPca9685Arm(nowMs);
#endif

  s_lastUsPingMs = nowMs;
  s_lastIrMs     = nowMs;
  s_hwIrPin[0]   = (digitalRead(PIN_IR_LEFT)   == HIGH) ? 1U : 0U;
  s_hwIrPin[1]   = (digitalRead(PIN_IR_CENTER) == HIGH) ? 1U : 0U;
  s_hwIrPin[2]   = (digitalRead(PIN_IR_RIGHT)  == HIGH) ? 1U : 0U;
  recomputeIrMask();

  Serial.println(F("[HW] Pure Digital Motors ready (FL:27/26, FR:14/12, RL:4/2, RR:16/17 — NO PWM)"));
  Serial.println(F("[HW] 3x HC-SR04 ISR ready (Front:21/22, Left:32/33, Right:23/36)"));
  Serial.println(F("[HW] 3x Digital IR ready (Left:39, Center:34, Right:35)"));
  Serial.print(F("[HW] MPU-6050 I2C: "));
  if (s_imuOnline) {
    Serial.print(F("ONLINE at 0x"));
    Serial.print(s_mpuAddr, HEX);
    Serial.print(F(" (SDA="));
    Serial.print(s_activeSdaPin);
    Serial.print(F(", SCL="));
    Serial.print(s_activeSclPin);
    Serial.println(F(" — calibrating...)"));
  } else {
    Serial.println(F("WAITING (will auto-retry every 600 ms; send 'i' to scan I2C)"));
  }
#if ENABLE_ROBOT_ARM
  if (!s_pcaOnline) {
    Serial.println(F("[HW] PCA9685 (0x40): WAITING (will auto-retry every 1 s; send 'i' to scan I2C)"));
  }
#endif
}

void updateHardware(uint32_t nowMs) {
  updateMpu6050(nowMs);
#if ENABLE_ROBOT_ARM
  updatePca9685ArmSmooth(nowMs);
#endif
  updateUltrasonics(nowMs);
  updateDigitalIrSensors(nowMs);
  updateBenchWheelSequence(nowMs);
}

void readUltrasonics(float &frontCm, bool &frontValid,
                     float &leftCm,  bool &leftValid,
                     float &rightCm, bool &rightValid) {
  frontCm    = s_hwUs[0].filteredCm;
  frontValid = s_hwUs[0].valid;
  leftCm     = s_hwUs[1].filteredCm;
  leftValid  = s_hwUs[1].valid;
  rightCm    = s_hwUs[2].filteredCm;
  rightValid = s_hwUs[2].valid;
}

void readIrSensors(uint8_t &pinLeft, uint8_t &pinCenter, uint8_t &pinRight, uint8_t &irMask) {
  pinLeft   = s_hwIrPin[0];
  pinCenter = s_hwIrPin[1];
  pinRight  = s_hwIrPin[2];
  irMask    = s_hwIrMask;
}

void readImu(float &yawDeg, float &turnAccumDeg, float &omegaDps, bool &imuOnline, bool &imuCalibrated) {
  yawDeg        = s_imuYawDeg;
  turnAccumDeg  = s_imuTurnDeg;
  omegaDps      = s_imuOmegaDps;
  imuOnline     = s_imuOnline;
  imuCalibrated = s_imuCalibrated;
}

void resetImuYaw() {
  s_imuYawDeg  = 0.0f;
  s_imuTurnDeg = 0.0f;
}

void resetImuTurnAngle() {
  s_imuTurnDeg = 0.0f;
}

void startImuCalibration() {
  if (!s_imuOnline) {
    Serial.println(F("[MPU] Cannot calibrate: MPU-6050 is OFFLINE."));
    return;
  }
  s_imuCalActive   = true;
  s_imuCalibrated  = false;
  s_imuCalCount    = 0;
  s_imuBiasSum[0]  = 0.0f;
  s_imuBiasSum[1]  = 0.0f;
  s_imuBiasSum[2]  = 0.0f;
  s_imuCalStartMs  = millis();
  s_imuYawDeg      = 0.0f;
  s_imuTurnDeg     = 0.0f;
  s_imuOmegaDps    = 0.0f;
  Serial.println(F("[MPU] Keep car STILL (~0.8 s) -> calibrating 3-axis gyro..."));
}

void setMotorDir4(int8_t flDir, int8_t frDir, int8_t rlDir, int8_t rrDir) {
  applyMotorDigital(0, flDir);
  applyMotorDigital(1, frDir);
  applyMotorDigital(2, rlDir);
  applyMotorDigital(3, rrDir);
}

void setMotorDir(int8_t leftDir, int8_t rightDir) {
  setMotorDir4(leftDir, rightDir, leftDir, rightDir);
}

void stopMotorsImmediate() {
  for (uint8_t i = 0; i < 4; i++) {
    digitalWrite(MOTOR_PINS[i].in1, LOW);
    digitalWrite(MOTOR_PINS[i].in2, LOW);
    s_hwMotorState[i] = 0;
  }
}

void brakeMotorsImmediate() {
  // Active H-bridge short-brake on all 4 wheels (IN1=HIGH, IN2=HIGH)
  for (uint8_t i = 0; i < 4; i++) {
    digitalWrite(MOTOR_PINS[i].in1, HIGH);
    digitalWrite(MOTOR_PINS[i].in2, HIGH);
    s_hwMotorState[i] = 2;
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

#if ENABLE_ROBOT_ARM
// ============================================================================
//  8B. RAW I2C PCA9685 6-SERVO DRIVER (0x40, 60 Hz, Channels {0,4,8,9,10,11})
// ============================================================================

static void writePca9685ChannelTicks(uint8_t pcaCh, uint16_t offTicks) {
  const uint8_t reg = (uint8_t)(0x06U + 4U * pcaCh);
  Wire.beginTransmission(I2C_PCA9685_ADDR);
  Wire.write(reg);
  Wire.write((uint8_t)0x00);                       // LEDn_ON_L  = 0
  Wire.write((uint8_t)0x00);                       // LEDn_ON_H  = 0 (always active!)
  Wire.write((uint8_t)(offTicks & 0xFFU));         // LEDn_OFF_L
  Wire.write((uint8_t)((offTicks >> 8) & 0x0FU));  // LEDn_OFF_H (FULL_OFF=0 -> continuous holding torque!)
  Wire.endTransmission();
}

static bool initPca9685Arm(uint32_t nowMs) {
  s_lastPcaRetryMs = nowMs;
  Wire.beginTransmission(I2C_PCA9685_ADDR);
  if (Wire.endTransmission() != 0) {
    s_pcaOnline = false;
    return false;
  }

  bool ok = true;
  ok &= i2cWriteReg8(I2C_PCA9685_ADDR, 0x00, 0x10); // MODE1: SLEEP=1 to set 60 Hz prescaler
  ok &= i2cWriteReg8(I2C_PCA9685_ADDR, 0xFE, PCA9685_PRESCALE_60HZ);
  ok &= i2cWriteReg8(I2C_PCA9685_ADDR, 0x01, 0x04); // MODE2: OUTDRV=1 (totem-pole)
  ok &= i2cWriteReg8(I2C_PCA9685_ADDR, 0x00, 0x20); // MODE1: Wake + Auto-Increment
  delayMicroseconds(600);                            // Required >500 us oscillator wake (setup only)
  ok &= i2cWriteReg8(I2C_PCA9685_ADDR, 0x00, 0xA0); // MODE1: RESTART | Auto-Increment

  s_pcaOnline     = ok;
  s_lastArmStepMs = nowMs;

  if (ok) {
    // Move all 6 servos to default middle (375 ticks = ~90 deg) cleanly at boot
    for (uint8_t i = 0; i < 6; i++) {
      s_armCurTicks[i]    = ARM_TICKS_90_DEG;
      s_armTgtTicks[i]    = ARM_TICKS_90_DEG;
      writePca9685ChannelTicks(PCA_ARM_CHANNELS[i], s_armCurTicks[i]);
      s_armLastWritten[i] = s_armCurTicks[i];
    }
    Serial.println(F("[HW] PCA9685 (0x40 @ 60 Hz) READY on Ch {0,4,8,9,10,11}."));
  }
  return ok;
}

static void updatePca9685ArmSmooth(uint32_t nowMs) {
  if (!s_pcaOnline) {
    if (areAllMotorsStopped() && (nowMs - s_lastPcaRetryMs >= 1000UL)) {
      initPca9685Arm(nowMs);
    }
    return;
  }
  if (nowMs - s_lastArmStepMs < ARM_STEP_INTERVAL_MS) {
    return;
  }
  s_lastArmStepMs = nowMs;

  for (uint8_t i = 0; i < 6; i++) {
    const int diff = (int)s_armTgtTicks[i] - (int)s_armCurTicks[i];
    if (diff > (int)ARM_STEP_TICKS) {
      s_armCurTicks[i] = (uint16_t)(s_armCurTicks[i] + ARM_STEP_TICKS);
    } else if (diff < -(int)ARM_STEP_TICKS) {
      s_armCurTicks[i] = (uint16_t)(s_armCurTicks[i] - ARM_STEP_TICKS);
    } else {
      s_armCurTicks[i] = s_armTgtTicks[i];
    }

    if (s_armCurTicks[i] != s_armLastWritten[i]) {
      writePca9685ChannelTicks(PCA_ARM_CHANNELS[i], s_armCurTicks[i]);
      s_armLastWritten[i] = s_armCurTicks[i];
    }
  }
}

void setArmServoTargetTicks(uint8_t servoIdx, uint16_t ticks) {
  if (servoIdx >= 6) {
    return;
  }
  if (ticks < ARM_MIN_TICKS[servoIdx]) ticks = ARM_MIN_TICKS[servoIdx];
  if (ticks > ARM_MAX_TICKS[servoIdx]) ticks = ARM_MAX_TICKS[servoIdx];
  s_armTgtTicks[servoIdx] = ticks;
}

void setArmServoAngleDeg(uint8_t servoIdx, int deg) {
  if (servoIdx >= 6) {
    return;
  }
  if (deg < 0)   deg = 0;
  if (deg > 180) deg = 180;
  // Exact map(deg, 0, 180, 150, 600) from Arduino_robot_arm_bluetooth.ino
  const uint16_t ticks = (uint16_t)(ARM_TICKS_0_DEG + ((uint32_t)deg * (ARM_TICKS_180_DEG - ARM_TICKS_0_DEG)) / 180U);
  setArmServoTargetTicks(servoIdx, ticks);
}

uint16_t getArmServoTargetTicks(uint8_t servoIdx) {
  return (servoIdx < 6) ? s_armTgtTicks[servoIdx] : ARM_TICKS_90_DEG;
}

uint16_t getArmServoCurrentTicks(uint8_t servoIdx) {
  return (servoIdx < 6) ? s_armCurTicks[servoIdx] : ARM_TICKS_90_DEG;
}

bool areAllArmServosAtTarget() {
  for (uint8_t i = 0; i < 6; i++) {
    if (s_armCurTicks[i] != s_armTgtTicks[i]) {
      return false;
    }
  }
  return true;
}

void freezeArmServosInPlace() {
  // Keeps continuous PCA9685 PWM holding torque on all 6 servos (Rule 3 Sudden Death)
  for (uint8_t i = 0; i < 6; i++) {
    s_armTgtTicks[i] = s_armCurTicks[i];
  }
}
#endif // ENABLE_ROBOT_ARM

// ============================================================================
//  9. NON-BLOCKING SERIAL BENCH & SENSOR MONITORS ('?', 'g', 'c', 'i', 'r', 'p', 'u', 's', 'm', 'x')
// ============================================================================

static const char* motorStateLabel(int8_t st) {
  if (st ==  1) return "FWD";
  if (st == -1) return "REV";
  if (st ==  2) return "BRK";
  return "STP";
}

static void printUsValue(float cm, bool valid) {
  if (valid) {
    Serial.print(cm, 1);
    Serial.print(F(" cm"));
  } else {
    Serial.print(F("OUT"));
  }
}

static void printIrMaskBits(uint8_t mask) {
  Serial.print((mask >> 2) & 1U);
  Serial.print((mask >> 1) & 1U);
  Serial.print(mask & 1U);
}

static void printBenchHelp() {
  Serial.println(F("\n--- BAWADAAK Step 5 Serial Menu ---"));
  Serial.println(F("  ? or h : Show this menu"));
  Serial.println(F("  r      : Toggle 5 Hz Digital IR Monitor (Left 39 | Center 34 | Right 35)"));
  Serial.println(F("  p      : Flip Digital IR polarity (1=BLACK vs 0=BLACK)"));
  Serial.println(F("  u      : Toggle 5 Hz Ultrasonic Monitor (Front / Left / Right cm)"));
  Serial.println(F("  g      : Toggle 5 Hz MPU-6050 Gyro Monitor (TurnDeg + Yaw + Rate)"));
  Serial.println(F("  c      : Recalibrate MPU-6050 stationary bias & zero angles"));
  Serial.println(F("  i      : Scan I2C bus (auto-checks IO18/19 and IO19/18)"));
  Serial.println(F("  s      : Toggle 5 Hz Full Telemetry (Mode + Motors + US + IR + MPU)"));
  Serial.println(F("  m      : Spin each wheel forward one-by-one (FL -> FR -> RL -> RR)"));
  Serial.println(F("  x      : Immediate emergency motor STOP"));
#if ENABLE_ROBOT_ARM
  Serial.println(F("  <1..6>,<0..180> : Move Arm Servo 1..6 to angle (e.g. '1,90')"));
  Serial.println(F("  S / P / St / R  : Save / Play / Stop / Reset 6-Servo Arm Poses"));
  Serial.println(F("  LoopON / LoopOFF: Toggle continuous arm pose loop"));
#endif
  Serial.println(F("-----------------------------------\n"));
}

static void processSerialCommand(const char* cmd, uint32_t nowMs, bool ps4Connected, uint8_t driveMode, bool drivePaused) {
  const bool autoModeActive = (driveMode != 0);
  if (cmd[0] == '\0') {
    return;
  }

#if ENABLE_ROBOT_ARM
  // Support exact Arduino Bluetooth arm commands ("1,90", "S", "P", "St", "R", "LoopON", "LoopOFF")!
  if (!autoModeActive) {
    const char* comma = strchr(cmd, ',');
    if (comma != nullptr) {
      const int sNum = atoi(cmd);
      const int deg  = atoi(comma + 1);
      if (sNum >= 1 && sNum <= 6) {
        setArmServoAngleDeg((uint8_t)(sNum - 1), deg);
        Serial.print(F("[ARM] Servo "));
        Serial.print(sNum);
        Serial.print(F(" -> "));
        Serial.print(deg);
        Serial.print(F(" deg (ticks="));
        Serial.print(getArmServoTargetTicks((uint8_t)(sNum - 1)));
        Serial.println(')');
      } else {
        Serial.println(F("[ARM] Invalid servo index! Use 1..6,0..180 (e.g. 1,90)"));
      }
      return;
    }
    if (strcmp(cmd, "S") == 0) { saveCurrentArmPose(); return; }
    if (strcmp(cmd, "P") == 0) { startPlayingArmPoses(); return; }
    if (strcmp(cmd, "St") == 0 || strcmp(cmd, "ST") == 0) { stopPlayingArmPoses(); return; }
    if (strcmp(cmd, "R") == 0) { resetArmPoses(); return; }
    if (strcmp(cmd, "LoopON") == 0)  { setArmLoopPlayback(true);  return; }
    if (strcmp(cmd, "LoopOFF") == 0) { setArmLoopPlayback(false); return; }
  }
#endif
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
      Serial.println(F("[BENCH] EMERGENCY STOP -> All 8 motor pins LOW."));
      break;

    case 'g':
    case 'G':
      s_streamMode = (s_streamMode == 4) ? 0 : 4;
      Serial.print(F("[BENCH] MPU-6050 Gyro Monitor -> "));
      Serial.println((s_streamMode == 4) ? F("ON") : F("OFF"));
      break;

    case 'c':
    case 'C':
      if (autoModeActive) {
        Serial.println(F("[BENCH] Switch to MANUAL (Triangle) before recalibrating MPU-6050."));
      } else if (!s_imuOnline) {
        initMpu6050(nowMs, true);
      } else {
        startImuCalibration();
      }
      break;

    case 'i':
    case 'I':
      if (autoModeActive) {
        Serial.println(F("[BENCH] Switch to MANUAL (Triangle) before scanning I2C."));
      } else {
        scanI2cBus();
      }
      break;

    case 'r':
    case 'R':
      s_streamMode = (s_streamMode == 2) ? 0 : 2;
      Serial.print(F("[BENCH] Digital IR Monitor -> "));
      Serial.println((s_streamMode == 2) ? F("ON (Left 39 | Center 34 | Right 35)") : F("OFF"));
      break;

    case 'p':
    case 'P':
      s_hwIrBlackIsHigh = !s_hwIrBlackIsHigh;
      recomputeIrMask();
      Serial.print(F("[BENCH] Digital IR polarity -> BLACK is now "));
      Serial.println(s_hwIrBlackIsHigh ? F("HIGH (1)") : F("LOW (0)"));
      break;

    case 'u':
    case 'U':
      s_streamMode = (s_streamMode == 1) ? 0 : 1;
      Serial.print(F("[BENCH] Ultrasonic Monitor -> "));
      Serial.println((s_streamMode == 1) ? F("ON (Front 21/22 | Left 32/33 | Right 23/36)") : F("OFF"));
      break;

    case 's':
    case 'S':
      s_streamMode = (s_streamMode == 3) ? 0 : 3;
      Serial.print(F("[BENCH] Full Telemetry -> "));
      Serial.println((s_streamMode == 3) ? F("ON") : F("OFF"));
      break;

    case 'm':
    case 'M':
      if (autoModeActive) {
        Serial.println(F("[BENCH] Blocked in AUTONOMOUS mode! Tap Triangle for Manual first."));
      } else if (ps4Connected && !drivePaused) {
        Serial.println(F("[BENCH] Tap Share on PS4 to pause driving before running 'm' wheel test."));
      } else {
        s_benchWheelStep = 1;
        s_benchWheelMs   = nowMs;
        Serial.println(F("[BENCH] 1/4 -> Front-Left  (FL: 27/26) FORWARD..."));
        setMotorDir4(1, 0, 0, 0);
      }
      break;

    default:
      Serial.println(F("[BENCH] Unknown command. Send '?' for help."));
      break;
  }
}

void handleSerialBench(uint32_t nowMs, bool ps4Connected, uint8_t driveMode, bool drivePaused, int8_t rawLY, int8_t rawRX) {
  while (Serial.available() > 0) {
    const char c = (char)Serial.read();
    if (c == '\r' || c == '\n') {
      if (s_serialLen > 0) {
        s_serialBuf[s_serialLen] = '\0';
        processSerialCommand(s_serialBuf, nowMs, ps4Connected, driveMode, drivePaused);
        s_serialLen = 0;
      }
    } else if (s_serialLen < sizeof(s_serialBuf) - 1) {
      s_serialBuf[s_serialLen++] = c;
    }
  }

  if (s_streamMode != 0 && (nowMs - s_lastStreamMs >= 200UL)) {
    s_lastStreamMs = nowMs;

    if (s_streamMode == 1) {
      // Ultrasonic-only monitor ('u')
      Serial.print(F("[US] Front: "));
      printUsValue(s_hwUs[0].filteredCm, s_hwUs[0].valid);
      Serial.print(F(" | Left: "));
      printUsValue(s_hwUs[1].filteredCm, s_hwUs[1].valid);
      Serial.print(F(" | Right: "));
      printUsValue(s_hwUs[2].filteredCm, s_hwUs[2].valid);
      Serial.println();
      return;
    }

    if (s_streamMode == 2) {
      // Digital IR-only monitor ('r')
      Serial.print(F("[IR] L(39): "));
      Serial.print(s_hwIrPin[0]);
      Serial.print(((s_hwIrMask >> 2) & 1U) ? F("(BLK)") : F("(WHT)"));
      Serial.print(F(" | C(34): "));
      Serial.print(s_hwIrPin[1]);
      Serial.print(((s_hwIrMask >> 1) & 1U) ? F("(BLK)") : F("(WHT)"));
      Serial.print(F(" | R(35): "));
      Serial.print(s_hwIrPin[2]);
      Serial.print((s_hwIrMask & 1U) ? F("(BLK)") : F("(WHT)"));
      Serial.print(F(" | Mask: "));
      printIrMaskBits(s_hwIrMask);
      Serial.println();
      return;
    }

    if (s_streamMode == 4) {
      // MPU-6050 Gyro monitor ('g')
      Serial.print(F("[MPU] "));
      if (!s_imuOnline) {
        Serial.println(F("OFFLINE — check VCC/GND/IO18/IO19 (send 'i' to scan I2C)"));
      } else {
        Serial.print(s_imuCalibrated ? F("READY (0x") : F("CAL (0x"));
        Serial.print(s_mpuAddr, HEX);
        Serial.print(F(", SDA="));
        Serial.print(s_activeSdaPin);
        Serial.print(F("/SCL="));
        Serial.print(s_activeSclPin);
        Serial.print(F(") | 3D-Turn: "));
        Serial.print(s_imuTurnDeg, 1);
        Serial.print(F(" deg | Z-Yaw: "));
        Serial.print(s_imuYawDeg, 1);
        Serial.print(F(" deg | Rate: "));
        Serial.print(s_imuOmegaDps, 1);
        Serial.println(F(" dps"));
      }
      return;
    }

    // Full telemetry ('s')
    Serial.print(F("[TEL] MODE:"));
    if      (driveMode == 1) Serial.print(F("AUTO_US"));
    else if (driveMode == 2) Serial.print(F("AUTO_IR"));
    else if (!ps4Connected)  Serial.print(F("WAIT"));
    else if (drivePaused)    Serial.print(F("PAUSED"));
    else                     Serial.print(F("MANUAL"));
    Serial.print(F(" | LY:"));   Serial.print((int)rawLY);
    Serial.print(F(" RX:"));     Serial.print((int)rawRX);
    Serial.print(F(" | M:"));    Serial.print(motorStateLabel(s_hwMotorState[0]));
    Serial.print(',');           Serial.print(motorStateLabel(s_hwMotorState[1]));
    Serial.print(',');           Serial.print(motorStateLabel(s_hwMotorState[2]));
    Serial.print(',');           Serial.print(motorStateLabel(s_hwMotorState[3]));
    Serial.print(F(" | US F:")); printUsValue(s_hwUs[0].filteredCm, s_hwUs[0].valid);
    Serial.print(F(" L:"));      printUsValue(s_hwUs[1].filteredCm, s_hwUs[1].valid);
    Serial.print(F(" R:"));      printUsValue(s_hwUs[2].filteredCm, s_hwUs[2].valid);
    Serial.print(F(" | IR:"));   printIrMaskBits(s_hwIrMask);
    Serial.print(F(" | MPU:"));
    if (s_imuOnline) Serial.println(s_imuTurnDeg, 1);
    else             Serial.println(F("OFF"));
  }
}
