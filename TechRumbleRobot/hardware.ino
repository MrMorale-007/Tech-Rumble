/*
 * ============================================================================
 *  Tech Rumble 2 — Hardware Abstraction Layer (Single Source of Truth)
 *  File: TechRumbleRobot/hardware.ino
 *
 *  STRICT HARDWARE ISOLATION:
 *   - ALL GPIO definitions, ESP32 Core 2.0.17 LEDC PWM setup (2x TB6612FNG),
 *     custom I2C bus (SDA=18, SCL=19) for PCA9685 (0x40) 4x MG996R servos &
 *     MPU-6050 (0x68) 6-axis IMU, 3-channel independent HC-SR04 non-blocking
 *     ISRs, TCRT5000 ADC1 IR reads, and Serial bench-test helpers live here.
 *   - Zero GPIO / PWM / I2C / ISR code is permitted in any other .ino tab.
 *
 *  PINOUT LOCKED 100% TO Full PinOut Scheme.png (38-Pin ESP32 DevKit V1):
 *   - 2x TB6612FNG Motor Drivers (4 independent 20 kHz LEDC PWM channels!):
 *       U4 Front: M1 (FL) PWMA=25, AIN1=27, AIN2=26 | M2 (FR) PWMB=13, BIN1=14, BIN2=12
 *       U5 Rear:  M3 (RL) PWMA=15, AIN1=4,  AIN2=2  | M4 (RR) PWMB=5,  BIN1=16, BIN2=17
 *   - Shared Custom I2C Bus (400 kHz, 5 ms timeout):
 *       SDA = IO18, SCL = IO19 -> J1 PCA9685 (0x40, servos) + J2 MPU-6050 (0x68, IMU)
 *   - 3x TCRT5000 IR Sensors (3V3 powered, ADC1 Bluetooth-safe):
 *       U6 IR1 (Left)=39, U7 IR2 (Center)=34, U8 IR3 (Right)=35
 *   - 3x HC-SR04 Ultrasonics (+5V powered, 1k/(1k+1k) ECHO dividers -> 3.33V):
 *       U9 UC1 (Front)=32/33, U10 UC2 (Left)=23/36, U11 UC3 (Right)=21/22
 *   - GPIO 2 & GPIO 4 belong to U5 Motor2A (RL) -> HAS_STATUS_LED=0, HAS_GRIP_SWITCH=0!
 *   - GPIO 1/3 (UART0), GPIO 0 (BOOT), and GPIO 6–11 (SPI Flash) untouched.
 * ============================================================================
 */

// ============================================================================
//  1. LOCKED GPIO, I2C & PCA9685 CHANNEL DEFINITIONS (Full PinOut Scheme.png)
// ============================================================================

// Optional discrete pins disabled on Full PinOuts PCB (IO2 & IO4 are U5 Motor2A!)
#define HAS_GRIP_SWITCH      0
#define HAS_STATUS_LED       0

// --- Drive Motors: 2x TB6612FNG (4 independent channels; STBY wired to 3V3) ---
// U4 (Front Driver): M1 Motor1A = Front-Left, M2 Motor1B = Front-Right
#define PIN_M_FL_PWM        25   // U4 PWMA — LEDC HS Timer 0, Ch 0 (20 kHz, 8-bit)
#define PIN_M_FL_IN1        27   // U4 AIN1
#define PIN_M_FL_IN2        26   // U4 AIN2

#define PIN_M_FR_PWM        13   // U4 PWMB — LEDC HS Timer 0, Ch 1 (20 kHz, 8-bit)
#define PIN_M_FR_IN1        14   // U4 BIN1
#define PIN_M_FR_IN2        12   // U4 BIN2 (MTDI strapping pin: TB6612FNG input has internal pull-down)

// U5 (Rear Driver): M3 Motor2A = Rear-Left, M4 Motor2B = Rear-Right
#define PIN_M_RL_PWM        15   // U5 PWMA — LEDC HS Timer 1, Ch 2 (20 kHz, 8-bit)
#define PIN_M_RL_IN1         4   // U5 AIN1
#define PIN_M_RL_IN2         2   // U5 AIN2 (built-in LED pin — DO NOT toggle as Status LED!)

#define PIN_M_RR_PWM         5   // U5 PWMB — LEDC HS Timer 1, Ch 3 (20 kHz, 8-bit)
#define PIN_M_RR_IN1        16   // U5 BIN1
#define PIN_M_RR_IN2        17   // U5 BIN2

// --- Shared Custom I2C Bus: J1 PCA9685 (0x40) + J2 MPU-6050 (0x68) ---
#define PIN_I2C_SDA         18   // J1 Pin 3 (PCA9685 SDA) & J2 Pin 5 (MPU-6050 SDA)
#define PIN_I2C_SCL         19   // J1 Pin 4 (PCA9685 SCL) & J2 Pin 6 (MPU-6050 SCL)
#define I2C_CLOCK_HZ    400000UL
#define I2C_TIMEOUT_MS       5   // Prevents I2C wire disconnect from hanging loop()

#define I2C_PCA9685_ADDR  0x40   // Default PCA9685 address (A0..A5 open)
#define I2C_MPU6050_ADDR  0x68   // Default GY-521 MPU-6050 address (AD0 open/GND)

// PCA9685 Servo Output Channels (0..15) for 4x MG996R Robotic Arm
// Power PCA9685 V+ screw terminal from external high-current 5V Buck Converter!
#define PCA_CH_SERVO_BASE     0  // Full Metal MG996R
#define PCA_CH_SERVO_SHOULDER 1  // Full Metal MG996R
#define PCA_CH_SERVO_ELBOW    2  // Full Metal MG996R
#define PCA_CH_SERVO_GRIPPER  3  // Half Metal MG996R

// --- Line Sensors: 3x TCRT5000 (U6/U7/U8 — 3V3 powered, ADC1 Bluetooth-safe!) ---
#define PIN_IR_LEFT         39   // U6 IR1 (VN / ADC1_CH3)
#define PIN_IR_CENTER       34   // U7 IR2 (ADC1_CH6)
#define PIN_IR_RIGHT        35   // U8 IR3 (ADC1_CH7)

// --- Ultrasonics: 3x HC-SR04 (U9/U10/U11 — +5V, 1k/(1k+1k) ECHO dividers!) ---
#define PIN_US_FRONT_TRIG   32   // U9  UC1 TRIG (sequential phase 0)
#define PIN_US_FRONT_ECHO   33   // U9  UC1 ECHO (1k/2k divider -> 3.33V, ISR CHANGE)
#define PIN_US_LEFT_TRIG    23   // U10 UC2 TRIG (sequential phase 1 — zero crosstalk!)
#define PIN_US_LEFT_ECHO    36   // U10 UC2 ECHO (VP input-only, 1k/2k divider -> 3.33V, ISR CHANGE)
#define PIN_US_RIGHT_TRIG   21   // U11 UC3 TRIG (sequential phase 2 — zero crosstalk!)
#define PIN_US_RIGHT_ECHO   22   // U11 UC3 ECHO (1k/2k divider -> 3.33V, ISR CHANGE)

// ============================================================================
//  2. ESP32 ARDUINO CORE 2.0.17 LEDC CHANNEL & TIMER ALLOCATION (TB6612FNG)
// ============================================================================

// HS Timer 0 & 1: 4 independent TB6612FNG MOSFET PWM channels (20 kHz, 8-bit: silent!)
#define LEDC_CH_M_FL         0
#define LEDC_CH_M_FR         1
#define LEDC_CH_M_RL         2
#define LEDC_CH_M_RR         3
#define LEDC_MOTOR_FREQ_HZ 20000
#define LEDC_MOTOR_RES_BITS  8

// ============================================================================
//  3. CALIBRATION CONSTANTS (Verify & tune during bench bring-up via Serial '?')
// ============================================================================

// Per-wheel polarity flags (flip to true if that wheel spins backward in bench test 'm')
static const bool     MOTOR_FL_INVERT     = false; // U4 M1 Motor1A
static const bool     MOTOR_FR_INVERT     = false; // U4 M2 Motor1B
static const bool     MOTOR_RL_INVERT     = false; // U5 M3 Motor2A
static const bool     MOTOR_RR_INVERT     = false; // U5 M4 Motor2B

static const int      MOTOR_PWM_MAX       = 255;
static const int      MOTOR_DEADBAND_PWM  = 22;    // Below this, JGA25-370 stalls; clamp to 0
static const uint32_t MOTOR_SLEW_MS       = 10UL;  // Slew-rate update interval
static int            s_motorSlewStep     = 20;    // Max PWM change per 10 ms (smooth for 20 g load)

// PCA9685 50 Hz servo timing (12-bit: 0..4095 counts per 20,000 us period)
// Prescale = round(25,000,000 / (4096 * 50)) - 1 = 121 (tweak to 126 if 26 MHz clone osc)
static const uint8_t  PCA9685_PRESCALE_50HZ = 121;
static const float    SERVO_MIN_US          = 500.0f;
static const float    SERVO_MAX_US          = 2500.0f;
static const uint32_t SERVO_STEP_MS         = 20UL;  // 50 Hz servo interpolation frame
static const uint32_t SERVO_REFRESH_MS      = 250UL; // Periodic I2C refresh heartbeat
static const float    SERVO_MAX_DEG_STEP    = 2.0f;  // ~100 deg/s smooth speed (no load whip!)

// HARD SERVO LIMITS — ENFORCES RULE 2 (MAX 50 CM VERTICAL HEIGHT AT ALL TIMES)
// Bench-verify with a tape measure before competition and tighten if needed!
static const float SERVO_LIMIT_MIN[4] = {  15.0f,  20.0f,  25.0f,  30.0f }; // Base, Shld, Elb, Grip
static const float SERVO_LIMIT_MAX[4] = { 165.0f, 135.0f, 145.0f, 125.0f }; // Shld/Elb capped <= 50cm
static const float ARM_HEIGHT_SUM_MAX = 240.0f; // Extra envelope cap on (shoulder + elbow)

// Gripper calibrated endpoints (bench-tune using Serial 'a 3 <deg>')
static const float GRIPPER_OPEN_DEG   = 40.0f;
static const float GRIPPER_CLOSED_DEG = 115.0f;

// Named Arm Poses: { Base, Shoulder, Elbow, Gripper }
// NOTE: Gripper angle in poses is NOT forced open or crushed if gripLockActive == true!
static const float ARM_POSES[5][4] = {
  { 90.0f,  35.0f,  55.0f, GRIPPER_OPEN_DEG   }, // POSE_HOME_STOW
  { 90.0f,  85.0f,  75.0f, GRIPPER_OPEN_DEG   }, // POSE_PICKUP_READY
  { 90.0f,  60.0f,  75.0f, GRIPPER_CLOSED_DEG }, // POSE_CARRY_SAFE (strictly off chassis!)
  { 90.0f,  95.0f,  80.0f, GRIPPER_CLOSED_DEG }, // POSE_DEPOSIT (driver opens with L1+Circle)
  { 90.0f,  45.0f,  60.0f, GRIPPER_CLOSED_DEG }  // POSE_COMBAT_TUCK (low-CG, load off deck)
};

// MPU-6050 IMU configuration (J2, I2C 0x68, +-500 deg/s gyro, +-4 g accel, 44 Hz DLPF)
// Yaw sign convention: positive = clockwise (Right), negative = counter-clockwise (Left).
// Standard component-side-UP GY-521 needs -1.0f; flip to +1.0f if mounted upside down.
static const float    IMU_YAW_SIGN          = -1.0f;
static const float    IMU_GYRO_LSB_PER_DPS  = 65.5f;   // +-500 deg/s range (GYRO_CONFIG=0x08)
static const float    IMU_ACCEL_LSB_PER_G   = 8192.0f; // +-4 g range (ACCEL_CONFIG=0x08)
static const float    IMU_YAW_DEADBAND_DPS  = 0.35f;   // Eliminates stationary drift
static const uint32_t IMU_SAMPLE_MS         = 10UL;    // 100 Hz non-blocking I2C poll
static const uint16_t IMU_CAL_SAMPLES       = 120U;    // ~1.2 s stationary bias calibration
static const uint32_t IMU_CAL_MAX_MS        = 4500UL;  // Upper bound if bumped during boot
static const uint8_t  IMU_MAX_ERR_STREAK    = 10U;     // Mark offline after 100 ms I2C loss

// HC-SR04 non-blocking 3-phase round-robin ultrasonic timing (zero crosstalk!)
static const uint32_t US_PING_INTERVAL_MS   = 25UL;    // Front -> Left -> Right (~13.3 Hz each)
static const uint32_t US_ECHO_MIN_US        = 120UL;   // ~2 cm minimum valid echo
static const uint32_t US_ECHO_MAX_US        = 23200UL; // ~400 cm maximum valid echo
static const uint32_t US_STALE_TIMEOUT_MS   = 220UL;   // Mark invalid if no echo within ~3 cycles
static const float    US_MAX_RANGE_CM       = 400.0f;

// TCRT5000 IR configuration (matte white board, 25 mm black line)
static const bool     IR_BLACK_IS_HIGH      = true;    // Set false if module outputs LOW on black
static const uint32_t IR_SAMPLE_INTERVAL_MS = 5UL;     // 200 Hz sampling
static uint16_t       s_irThresh[3]         = { 2000, 2000, 2000 }; // IR1(L), IR2(C), IR3(R)

// ============================================================================
//  4. INTERNAL HARDWARE STATE & THREAD-SAFE ISR STRUCTURES
// ============================================================================

static portMUX_TYPE s_hwMux = portMUX_INITIALIZER_UNLOCKED;

// --- 4 Independent TB6612FNG Motors (0=FL, 1=FR, 2=RL, 3=RR) ---
struct MotorHwPinMap {
  uint8_t in1;
  uint8_t in2;
  uint8_t pwmPin;
  uint8_t ledcCh;
  bool    invert;
};

static const MotorHwPinMap MOTOR_HW[4] = {
  { PIN_M_FL_IN1, PIN_M_FL_IN2, PIN_M_FL_PWM, LEDC_CH_M_FL, MOTOR_FL_INVERT }, // 0: U4 M1 FL
  { PIN_M_FR_IN1, PIN_M_FR_IN2, PIN_M_FR_PWM, LEDC_CH_M_FR, MOTOR_FR_INVERT }, // 1: U4 M2 FR
  { PIN_M_RL_IN1, PIN_M_RL_IN2, PIN_M_RL_PWM, LEDC_CH_M_RL, MOTOR_RL_INVERT }, // 2: U5 M3 RL
  { PIN_M_RR_IN1, PIN_M_RR_IN2, PIN_M_RR_PWM, LEDC_CH_M_RR, MOTOR_RR_INVERT }  // 3: U5 M4 RR
};

static int      s_motorTarget[4]  = { 0, 0, 0, 0 };
static int      s_motorCurrent[4] = { 0, 0, 0, 0 };
static uint32_t s_lastMotorMs     = 0;

// --- PCA9685 Servos ---
static const uint8_t PCA_SERVO_CH[4] = {
  PCA_CH_SERVO_BASE, PCA_CH_SERVO_SHOULDER, PCA_CH_SERVO_ELBOW, PCA_CH_SERVO_GRIPPER
};
static bool     s_pcaOnline         = false;
static float    s_servoCurDeg[4]    = { 90.0f, 35.0f, 55.0f, GRIPPER_OPEN_DEG };
static float    s_servoTgtDeg[4]    = { 90.0f, 35.0f, 55.0f, GRIPPER_OPEN_DEG };
static uint16_t s_servoLastTicks[4] = { 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF };
static uint32_t s_lastServoMs       = 0;
static uint32_t s_lastServoRefreshMs = 0;

// --- MPU-6050 IMU ---
static bool     s_imuOnline        = false;
static bool     s_imuCalibrated    = false;
static bool     s_imuCalActive     = false;
static uint16_t s_imuCalCount      = 0;
static float    s_imuBiasSum       = 0.0f;
static uint32_t s_imuCalStartMs    = 0;
static float    s_imuGyroZBias     = 0.0f;
static float    s_imuYawDeg        = 0.0f;
static float    s_imuYawRateDps    = 0.0f;
static float    s_imuPitchDeg      = 0.0f;
static float    s_imuRollDeg       = 0.0f;
static float    s_imuAccelMagG     = 1.0f;
static uint32_t s_lastImuMs        = 0;
static uint32_t s_lastImuUs        = 0;
static uint8_t  s_imuErrStreak     = 0;

// --- Ultrasonic ISRs + 3-Sample Median Filter ---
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

static UsChannelState s_usFront      = {};
static UsChannelState s_usLeft       = {};
static UsChannelState s_usRight      = {};
static uint32_t       s_lastUsPingMs = 0;
static uint8_t        s_usPingPhase  = 0; // 0 = UC1 Front, 1 = UC2 Left, 2 = UC3 Right

// --- IR Array ---
static uint16_t s_irRaw[3]      = { 0, 0, 0 };
static uint8_t  s_irMask        = 0;
static uint32_t s_lastIrMs      = 0;

// --- Non-Blocking Serial Bench-Test State Machine ---
static bool     s_diagStreamOn    = false;
static uint32_t s_lastDiagPrintMs = 0;
static uint8_t  s_motorTestStep   = 0;   // 0=idle, 1=FL, 2=FR, 3=RL, 4=RR (each fwd)
static uint32_t s_motorTestMs     = 0;
static char     s_serialBuf[48];
static uint8_t  s_serialLen       = 0;

// ============================================================================
//  5. IRAM_ATTR INTERRUPT SERVICE ROUTINES (Zero Blocking!)
// ============================================================================

static inline void IRAM_ATTR handleUsEchoIsr(UsChannelState &ch, uint8_t pin) {
  const uint32_t nowUs = micros();
  const int level = digitalRead(pin);
  portENTER_CRITICAL_ISR(&s_hwMux);
  if (level == HIGH) {
    ch.riseUs   = nowUs;
    ch.inFlight = true;
  } else if (ch.inFlight) {
    ch.pulseUs   = nowUs - ch.riseUs;
    ch.inFlight  = false;
    ch.newSample = true;
  }
  portEXIT_CRITICAL_ISR(&s_hwMux);
}

void IRAM_ATTR isrUsFrontEcho() { handleUsEchoIsr(s_usFront, PIN_US_FRONT_ECHO); }
void IRAM_ATTR isrUsLeftEcho()  { handleUsEchoIsr(s_usLeft,  PIN_US_LEFT_ECHO);  }
void IRAM_ATTR isrUsRightEcho() { handleUsEchoIsr(s_usRight, PIN_US_RIGHT_ECHO); }

// ============================================================================
//  6. INTERNAL I2C DRIVERS — PCA9685 (0x40) & MPU-6050 (0x68) (Zero Extra Libs!)
// ============================================================================

static bool i2cWriteReg8(uint8_t addr, uint8_t reg, uint8_t val) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  Wire.write(val);
  return (Wire.endTransmission() == 0);
}

static bool initPca9685() {
  Wire.beginTransmission(I2C_PCA9685_ADDR);
  if (Wire.endTransmission() != 0) {
    s_pcaOnline = false;
    return false;
  }

  // Enter SLEEP mode to configure 50 Hz prescaler (datasheet section 7.3.1)
  bool ok = true;
  ok &= i2cWriteReg8(I2C_PCA9685_ADDR, 0x00, 0x10); // MODE1: SLEEP=1
  ok &= i2cWriteReg8(I2C_PCA9685_ADDR, 0xFE, PCA9685_PRESCALE_50HZ);
  ok &= i2cWriteReg8(I2C_PCA9685_ADDR, 0x01, 0x04); // MODE2: OUTDRV=1 (totem-pole)
  ok &= i2cWriteReg8(I2C_PCA9685_ADDR, 0x00, 0x20); // MODE1: Wake + Auto-Increment
  delayMicroseconds(600);                            // Required >500 us oscillator settle (setup only)
  ok &= i2cWriteReg8(I2C_PCA9685_ADDR, 0x00, 0xA0); // MODE1: RESTART | Auto-Increment

  s_pcaOnline = ok;
  return ok;
}

static uint16_t servoDegToPcaTicks(float deg) {
  if (deg < 0.0f)   deg = 0.0f;
  if (deg > 180.0f) deg = 180.0f;
  const float pulseUs = SERVO_MIN_US + (deg / 180.0f) * (SERVO_MAX_US - SERVO_MIN_US);
  long ticks = (long)(pulseUs * 4096.0f / 20000.0f + 0.5f);
  if (ticks < 80)  ticks = 80;
  if (ticks > 550) ticks = 550;
  return (uint16_t)ticks;
}

static void writeServoHw(uint8_t idx, float deg, bool forceWrite) {
  if (!s_pcaOnline || idx >= 4) {
    return;
  }
  const uint16_t offTicks = servoDegToPcaTicks(deg);
  if (!forceWrite && offTicks == s_servoLastTicks[idx]) {
    return;
  }

  const uint8_t baseReg = (uint8_t)(0x06U + 4U * PCA_SERVO_CH[idx]);
  Wire.beginTransmission(I2C_PCA9685_ADDR);
  Wire.write(baseReg);
  Wire.write((uint8_t)0x00);                     // LEDn_ON_L  = 0
  Wire.write((uint8_t)0x00);                     // LEDn_ON_H  = 0 (always active!)
  Wire.write((uint8_t)(offTicks & 0xFFU));       // LEDn_OFF_L
  Wire.write((uint8_t)((offTicks >> 8) & 0x0FU));// LEDn_OFF_H (bit4 FULL_OFF stays 0!)
  if (Wire.endTransmission() == 0) {
    s_servoLastTicks[idx] = offTicks;
  }
}

static bool initMpu6050(uint32_t nowMs) {
  Wire.beginTransmission(I2C_MPU6050_ADDR);
  if (Wire.endTransmission() != 0) {
    s_imuOnline     = false;
    s_imuCalibrated = false;
    s_imuCalActive  = false;
    return false;
  }

  bool ok = true;
  ok &= i2cWriteReg8(I2C_MPU6050_ADDR, 0x6B, 0x01); // PWR_MGMT_1: Wake, PLL X-gyro clock
  ok &= i2cWriteReg8(I2C_MPU6050_ADDR, 0x1A, 0x03); // CONFIG: DLPF ~44 Hz (rejects motor vibration)
  ok &= i2cWriteReg8(I2C_MPU6050_ADDR, 0x19, 0x09); // SMPLRT_DIV: 100 Hz internal sample rate
  ok &= i2cWriteReg8(I2C_MPU6050_ADDR, 0x1B, 0x08); // GYRO_CONFIG: +-500 deg/s
  ok &= i2cWriteReg8(I2C_MPU6050_ADDR, 0x1C, 0x08); // ACCEL_CONFIG: +-4 g

  s_imuOnline     = ok;
  s_imuErrStreak  = 0;
  s_lastImuMs     = nowMs;
  s_lastImuUs     = micros();

  if (ok) {
    startImuCalibration();
  }
  return ok;
}

static void updateMpu6050(uint32_t nowMs) {
  if (!s_imuOnline) {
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

  Wire.beginTransmission(I2C_MPU6050_ADDR);
  Wire.write((uint8_t)0x3B); // ACCEL_XOUT_H
  if (Wire.endTransmission(false) != 0 || Wire.requestFrom((uint8_t)I2C_MPU6050_ADDR, (uint8_t)14) != 14) {
    s_imuErrStreak++;
    if (s_imuErrStreak >= IMU_MAX_ERR_STREAK) {
      s_imuOnline = false;
      Serial.println(F("[IMU] MPU-6050 I2C timeout — marked OFFLINE (timed fallback active)."));
    }
    return;
  }
  s_imuErrStreak = 0;

  uint8_t raw[14];
  for (uint8_t i = 0; i < 14; i++) {
    raw[i] = (uint8_t)Wire.read();
  }

  const int16_t axRaw = (int16_t)((raw[0]  << 8) | raw[1]);
  const int16_t ayRaw = (int16_t)((raw[2]  << 8) | raw[3]);
  const int16_t azRaw = (int16_t)((raw[4]  << 8) | raw[5]);
  // raw[6..7] = temperature (unused)
  const int16_t gzRaw = (int16_t)((raw[12] << 8) | raw[13]);

  const float axG = (float)axRaw / IMU_ACCEL_LSB_PER_G;
  const float ayG = (float)ayRaw / IMU_ACCEL_LSB_PER_G;
  const float azG = (float)azRaw / IMU_ACCEL_LSB_PER_G;

  s_imuAccelMagG = sqrtf(axG * axG + ayG * ayG + azG * azG);
  s_imuPitchDeg  = atan2f(-axG, sqrtf(ayG * ayG + azG * azG)) * 57.2957795f;
  s_imuRollDeg   = atan2f(ayG, azG) * 57.2957795f;

  const float rawGzDps = (float)gzRaw / IMU_GYRO_LSB_PER_DPS;

  // Non-blocking stationary gyro-Z zero-bias calibration
  if (s_imuCalActive) {
    if (fabsf(rawGzDps) > 25.0f && (nowMs - s_imuCalStartMs < IMU_CAL_MAX_MS - 1000UL)) {
      // Robot moved while calibrating: restart cleanly so bias is accurate
      s_imuCalCount = 0;
      s_imuBiasSum  = 0.0f;
      return;
    }
    s_imuBiasSum += rawGzDps;
    s_imuCalCount++;

    if (s_imuCalCount >= IMU_CAL_SAMPLES || (nowMs - s_imuCalStartMs >= IMU_CAL_MAX_MS)) {
      s_imuGyroZBias  = (s_imuCalCount > 0) ? (s_imuBiasSum / (float)s_imuCalCount) : 0.0f;
      s_imuCalActive  = false;
      s_imuCalibrated = true;
      s_imuYawDeg     = 0.0f;
      s_imuYawRateDps = 0.0f;
      Serial.print(F("[IMU] MPU-6050 calibrated | gyroZ bias = "));
      Serial.print(s_imuGyroZBias, 3);
      Serial.println(F(" deg/s"));
    }
    return;
  }

  // Integrate yaw heading with small stationary deadband
  float rateDps = (rawGzDps - s_imuGyroZBias) * IMU_YAW_SIGN;
  if (fabsf(rateDps) < IMU_YAW_DEADBAND_DPS) {
    rateDps = 0.0f;
  }
  s_imuYawRateDps = rateDps;
  s_imuYawDeg    += rateDps * dtSec;
}

static void scanI2cBus() {
  Serial.println(F("[BENCH] Scanning I2C bus (SDA=IO18, SCL=IO19)..."));
  uint8_t found = 0;
  for (uint8_t addr = 1; addr < 127; addr++) {
    Wire.beginTransmission(addr);
    if (Wire.endTransmission() == 0) {
      Serial.print(F("  -> Found 0x"));
      if (addr < 16) Serial.print('0');
      Serial.print(addr, HEX);
      if (addr == I2C_PCA9685_ADDR) Serial.print(F(" (PCA9685 Servos)"));
      if (addr == I2C_MPU6050_ADDR) Serial.print(F(" (MPU-6050 IMU)"));
      Serial.println();
      found++;
    }
  }
  if (found == 0) {
    Serial.println(F("  -> No I2C devices responded! Check 3V3 (P4), GND, IO18/IO19."));
  }
}

// ============================================================================
//  7. INTERNAL MOTOR (TB6612FNG) & SERVO (PCA9685) LOW-LEVEL DRIVERS
// ============================================================================

static void clampArmTargets() {
  for (uint8_t i = 0; i < 4; i++) {
    if (s_servoTgtDeg[i] < SERVO_LIMIT_MIN[i]) s_servoTgtDeg[i] = SERVO_LIMIT_MIN[i];
    if (s_servoTgtDeg[i] > SERVO_LIMIT_MAX[i]) s_servoTgtDeg[i] = SERVO_LIMIT_MAX[i];
  }
  // Extra 50 cm vertical height envelope guard on Shoulder + Elbow combined
  const float sumSE = s_servoTgtDeg[JOINT_SHOULDER] + s_servoTgtDeg[JOINT_ELBOW];
  if (sumSE > ARM_HEIGHT_SUM_MAX) {
    const float excess = sumSE - ARM_HEIGHT_SUM_MAX;
    s_servoTgtDeg[JOINT_ELBOW] -= excess;
    if (s_servoTgtDeg[JOINT_ELBOW] < SERVO_LIMIT_MIN[JOINT_ELBOW]) {
      s_servoTgtDeg[JOINT_ELBOW] = SERVO_LIMIT_MIN[JOINT_ELBOW];
    }
  }
}

static void applyTb6612ChannelRaw(const MotorHwPinMap &m, int pwm) {
  if (pwm >  MOTOR_PWM_MAX) pwm =  MOTOR_PWM_MAX;
  if (pwm < -MOTOR_PWM_MAX) pwm = -MOTOR_PWM_MAX;

  if (abs(pwm) < MOTOR_DEADBAND_PWM) {
    // TB6612FNG Coast / Stop (IN1=LOW, IN2=LOW, PWM=0 -> High-Z)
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
  if (nowMs - s_lastMotorMs < MOTOR_SLEW_MS) {
    return;
  }
  s_lastMotorMs = nowMs;

  for (uint8_t i = 0; i < 4; i++) {
    const int diff = s_motorTarget[i] - s_motorCurrent[i];
    if      (diff >  s_motorSlewStep) s_motorCurrent[i] += s_motorSlewStep;
    else if (diff < -s_motorSlewStep) s_motorCurrent[i] -= s_motorSlewStep;
    else                              s_motorCurrent[i]  = s_motorTarget[i];

    applyTb6612ChannelRaw(MOTOR_HW[i], s_motorCurrent[i]);
  }
}

static void updateServosSmooth(uint32_t nowMs) {
  if (nowMs - s_lastServoMs < SERVO_STEP_MS) {
    return;
  }
  s_lastServoMs = nowMs;

  const bool forceRefresh = (nowMs - s_lastServoRefreshMs >= SERVO_REFRESH_MS);
  if (forceRefresh) {
    s_lastServoRefreshMs = nowMs;
  }

  clampArmTargets();
  for (uint8_t i = 0; i < 4; i++) {
    const float diff = s_servoTgtDeg[i] - s_servoCurDeg[i];
    if (diff > SERVO_MAX_DEG_STEP) {
      s_servoCurDeg[i] += SERVO_MAX_DEG_STEP;
    } else if (diff < -SERVO_MAX_DEG_STEP) {
      s_servoCurDeg[i] -= SERVO_MAX_DEG_STEP;
    } else {
      s_servoCurDeg[i] = s_servoTgtDeg[i];
    }
    writeServoHw(i, s_servoCurDeg[i], forceRefresh);
  }
}

// ============================================================================
//  8. INTERNAL SENSOR SERVICING (3-Channel Independent Ultrasonics & IR)
// ============================================================================

static float median3(float a, float b, float c) {
  if (a > b) { float t = a; a = b; b = t; }
  if (b > c) { float t = b; b = c; c = t; }
  if (a > b) { float t = a; a = b; b = t; }
  return b;
}

static void processUsChannel(UsChannelState &ch, uint32_t nowMs) {
  bool     hasNew  = false;
  uint32_t pulseUs = 0;

  portENTER_CRITICAL(&s_hwMux);
  if (ch.newSample) {
    hasNew       = true;
    pulseUs      = ch.pulseUs;
    ch.newSample = false;
  }
  portEXIT_CRITICAL(&s_hwMux);

  if (hasNew) {
    if (pulseUs >= US_ECHO_MIN_US && pulseUs <= US_ECHO_MAX_US) {
      const float cm = (float)pulseUs * 0.01715f; // (343 m/s) / 2 -> cm/us
      ch.history[ch.histIdx] = cm;
      ch.histIdx = (ch.histIdx + 1) % 3;
      ch.filteredCm  = median3(ch.history[0], ch.history[1], ch.history[2]);
      ch.lastValidMs = nowMs;
      ch.valid       = true;
    }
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
  processUsChannel(s_usFront, nowMs);
  processUsChannel(s_usLeft,  nowMs);
  processUsChannel(s_usRight, nowMs);

  if (nowMs - s_lastUsPingMs < US_PING_INTERVAL_MS) {
    return;
  }
  s_lastUsPingMs = nowMs;

  // Strictly sequential 3-phase round-robin (UC1 Front -> UC2 Left -> UC3 Right):
  // Zero acoustic crosstalk in narrow 35 cm maze corridors!
  if (s_usPingPhase == 0) {
    portENTER_CRITICAL(&s_hwMux);
    s_usFront.inFlight = false;
    portEXIT_CRITICAL(&s_hwMux);
    triggerUsPin(PIN_US_FRONT_TRIG);
    s_usPingPhase = 1;
  } else if (s_usPingPhase == 1) {
    portENTER_CRITICAL(&s_hwMux);
    s_usLeft.inFlight = false;
    portEXIT_CRITICAL(&s_hwMux);
    triggerUsPin(PIN_US_LEFT_TRIG);
    s_usPingPhase = 2;
  } else {
    portENTER_CRITICAL(&s_hwMux);
    s_usRight.inFlight = false;
    portEXIT_CRITICAL(&s_hwMux);
    triggerUsPin(PIN_US_RIGHT_TRIG);
    s_usPingPhase = 0;
  }
}

static void updateIrArray(uint32_t nowMs) {
  if (nowMs - s_lastIrMs < IR_SAMPLE_INTERVAL_MS) {
    return;
  }
  s_lastIrMs = nowMs;

  s_irRaw[0] = (uint16_t)analogRead(PIN_IR_LEFT);
  s_irRaw[1] = (uint16_t)analogRead(PIN_IR_CENTER);
  s_irRaw[2] = (uint16_t)analogRead(PIN_IR_RIGHT);

  uint8_t mask = 0;
  for (uint8_t i = 0; i < 3; i++) {
    const bool isBlack = IR_BLACK_IS_HIGH ? (s_irRaw[i] >= s_irThresh[i])
                                          : (s_irRaw[i] <= s_irThresh[i]);
    if (isBlack) {
      mask |= (uint8_t)(1U << (2 - i)); // bit2=IR1(Left), bit1=IR2(Center), bit0=IR3(Right)
    }
  }
  s_irMask = mask;
}

static void updateBenchMotorSequence(uint32_t nowMs) {
  if (s_motorTestStep == 0) {
    return;
  }
  if (nowMs - s_motorTestMs < 750UL) {
    return;
  }
  s_motorTestMs = nowMs;
  s_motorTestStep++;

  switch (s_motorTestStep) {
    case 2:
      Serial.println(F("[BENCH] U4 M2 Front-Right (FR) FORWARD (+120)..."));
      setMotorTarget4(0, 120, 0, 0);
      break;
    case 3:
      Serial.println(F("[BENCH] U5 M3 Rear-Left   (RL) FORWARD (+120)..."));
      setMotorTarget4(0, 0, 120, 0);
      break;
    case 4:
      Serial.println(F("[BENCH] U5 M4 Rear-Right  (RR) FORWARD (+120)..."));
      setMotorTarget4(0, 0, 0, 120);
      break;
    default:
      s_motorTestStep = 0;
      stopMotorsImmediate();
      Serial.println(F("[BENCH] 4-wheel TB6612FNG test COMPLETE. Flip MOTOR_*_INVERT if any wheel reversed."));
      break;
  }
}

// ============================================================================
//  9. PUBLIC HARDWARE API (Called by TechRumbleRobot.ino & Mode Tabs)
// ============================================================================

void initHardware() {
  const uint32_t nowMs = millis();

  // 1. All 4 TB6612FNG direction pins LOW first (zero twitch on power-up!)
  for (uint8_t i = 0; i < 4; i++) {
    pinMode(MOTOR_HW[i].in1, OUTPUT); digitalWrite(MOTOR_HW[i].in1, LOW);
    pinMode(MOTOR_HW[i].in2, OUTPUT); digitalWrite(MOTOR_HW[i].in2, LOW);
    // ESP32 Core 2.0.17 LEDC setup — 20 kHz 8-bit silent MOSFET PWM
    ledcSetup(MOTOR_HW[i].ledcCh, LEDC_MOTOR_FREQ_HZ, LEDC_MOTOR_RES_BITS);
    ledcAttachPin(MOTOR_HW[i].pwmPin, MOTOR_HW[i].ledcCh);
    ledcWrite(MOTOR_HW[i].ledcCh, 0);
  }

  // 2. Shared Custom I2C Bus (SDA=IO18, SCL=IO19) for PCA9685 + MPU-6050
  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);
  Wire.setClock(I2C_CLOCK_HZ);
  Wire.setTimeOut(I2C_TIMEOUT_MS);

  // 3. PCA9685 16-ch Servo Driver (0x40) -> Smooth initial HOME_STOW pose
  initPca9685();
  for (uint8_t i = 0; i < 4; i++) {
    s_servoCurDeg[i]    = ARM_POSES[POSE_HOME_STOW][i];
    s_servoTgtDeg[i]    = ARM_POSES[POSE_HOME_STOW][i];
    s_servoLastTicks[i] = 0xFFFF;
  }
  clampArmTargets();
  for (uint8_t i = 0; i < 4; i++) {
    s_servoCurDeg[i] = s_servoTgtDeg[i];
    writeServoHw(i, s_servoCurDeg[i], true);
  }

  // 4. MPU-6050 6-axis IMU (0x68) -> Starts non-blocking stationary calibration
  initMpu6050(nowMs);

  // 5. TCRT5000 IR sensors on ADC1 (12-bit, 11 dB attenuation -> 0..3.3 V)
  analogReadResolution(12);
  pinMode(PIN_IR_LEFT,   INPUT);
  pinMode(PIN_IR_CENTER, INPUT);
  pinMode(PIN_IR_RIGHT,  INPUT);
  analogSetPinAttenuation(PIN_IR_LEFT,   ADC_11db);
  analogSetPinAttenuation(PIN_IR_CENTER, ADC_11db);
  analogSetPinAttenuation(PIN_IR_RIGHT,  ADC_11db);

  // 6. HC-SR04 Ultrasonics (3 dedicated TRIG outputs LOW + 3 ECHO CHANGE ISRs)
  pinMode(PIN_US_FRONT_TRIG, OUTPUT); digitalWrite(PIN_US_FRONT_TRIG, LOW);
  pinMode(PIN_US_LEFT_TRIG,  OUTPUT); digitalWrite(PIN_US_LEFT_TRIG,  LOW);
  pinMode(PIN_US_RIGHT_TRIG, OUTPUT); digitalWrite(PIN_US_RIGHT_TRIG, LOW);
  pinMode(PIN_US_FRONT_ECHO, INPUT);
  pinMode(PIN_US_LEFT_ECHO,  INPUT);
  pinMode(PIN_US_RIGHT_ECHO, INPUT);

  for (uint8_t i = 0; i < 3; i++) {
    s_usFront.history[i] = US_MAX_RANGE_CM;
    s_usLeft.history[i]  = US_MAX_RANGE_CM;
    s_usRight.history[i] = US_MAX_RANGE_CM;
  }
  s_usFront.filteredCm = US_MAX_RANGE_CM;
  s_usLeft.filteredCm  = US_MAX_RANGE_CM;
  s_usRight.filteredCm = US_MAX_RANGE_CM;

  attachInterrupt(digitalPinToInterrupt(PIN_US_FRONT_ECHO), isrUsFrontEcho, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_US_LEFT_ECHO),  isrUsLeftEcho,  CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_US_RIGHT_ECHO), isrUsRightEcho, CHANGE);

  s_lastMotorMs        = nowMs;
  s_lastServoMs        = nowMs;
  s_lastServoRefreshMs = nowMs;
  s_lastUsPingMs       = nowMs;
  s_lastIrMs           = nowMs;

  Serial.print(F("[HW] 2x TB6612FNG (4ch 20kHz) | I2C(18/19): PCA9685="));
  Serial.print(s_pcaOnline ? F("ONLINE") : F("OFFLINE"));
  Serial.print(F(" MPU6050="));
  Serial.print(s_imuOnline ? F("ONLINE(calibrating...)") : F("OFFLINE(timed fallback)"));
  Serial.println(F(" | 3x US ISR | 3x IR ADC1."));
}

void updateHardware(uint32_t nowMs) {
  updateBenchMotorSequence(nowMs);
  updateMotorsSlew(nowMs);
  updateServosSmooth(nowMs);
  updateMpu6050(nowMs);
  updateUltrasonics(nowMs);
  updateIrArray(nowMs);
}

void readSensorSnapshot(SensorSnapshot &outSnap) {
  outSnap.usFrontCm         = s_usFront.filteredCm;
  outSnap.usLeftCm          = s_usLeft.filteredCm;
  outSnap.usRightCm         = s_usRight.filteredCm;
  outSnap.usFrontValid      = s_usFront.valid;
  outSnap.usLeftValid       = s_usLeft.valid;
  outSnap.usRightValid      = s_usRight.valid;

  outSnap.irRawLeft         = s_irRaw[0];
  outSnap.irRawCenter       = s_irRaw[1];
  outSnap.irRawRight        = s_irRaw[2];
  outSnap.irMask            = s_irMask;

  outSnap.yawDeg            = s_imuYawDeg;
  outSnap.yawRateDps        = s_imuYawRateDps;
  outSnap.pitchDeg          = s_imuPitchDeg;
  outSnap.rollDeg           = s_imuRollDeg;
  outSnap.accelMagG         = s_imuAccelMagG;
  outSnap.imuOnline         = s_imuOnline;
  outSnap.imuCalibrated     = s_imuCalibrated;

  outSnap.pcaOnline         = s_pcaOnline;

  outSnap.gripSwitchFitted  = (HAS_GRIP_SWITCH != 0);
  outSnap.gripSwitchPressed = false;
}

// --- Motors Public API ---

void setMotorSlewStep(int stepPer10Ms) {
  if (stepPer10Ms < 5)   stepPer10Ms = 5;
  if (stepPer10Ms > 255) stepPer10Ms = 255;
  s_motorSlewStep = stepPer10Ms;
}

void setMotorTarget4(int flPwm, int frPwm, int rlPwm, int rrPwm) {
  s_motorTarget[0] = constrain(flPwm, -MOTOR_PWM_MAX, MOTOR_PWM_MAX);
  s_motorTarget[1] = constrain(frPwm, -MOTOR_PWM_MAX, MOTOR_PWM_MAX);
  s_motorTarget[2] = constrain(rlPwm, -MOTOR_PWM_MAX, MOTOR_PWM_MAX);
  s_motorTarget[3] = constrain(rrPwm, -MOTOR_PWM_MAX, MOTOR_PWM_MAX);
}

void setMotorTarget(int leftPwm, int rightPwm) {
  setMotorTarget4(leftPwm, rightPwm, leftPwm, rightPwm);
}

void stopMotorsImmediate() {
  for (uint8_t i = 0; i < 4; i++) {
    s_motorTarget[i]  = 0;
    s_motorCurrent[i] = 0;
    digitalWrite(MOTOR_HW[i].in1, LOW);
    digitalWrite(MOTOR_HW[i].in2, LOW);
    ledcWrite(MOTOR_HW[i].ledcCh, 0);
  }
}

void brakeMotorsImmediate() {
  // Active TB6612FNG short-brake on all 4 channels (IN1=HIGH, IN2=HIGH, PWM=255)
  for (uint8_t i = 0; i < 4; i++) {
    s_motorTarget[i]  = 0;
    s_motorCurrent[i] = 0;
    digitalWrite(MOTOR_HW[i].in1, HIGH);
    digitalWrite(MOTOR_HW[i].in2, HIGH);
    ledcWrite(MOTOR_HW[i].ledcCh, MOTOR_PWM_MAX);
  }
}

// --- Servos (PCA9685) & Sudden Death Grip-Lock API ---

void applyArmPose(ArmPose pose) {
  const uint8_t idx = (uint8_t)pose;
  if (idx >= 5) return;

  s_servoTgtDeg[JOINT_BASE]     = ARM_POSES[idx][JOINT_BASE];
  s_servoTgtDeg[JOINT_SHOULDER] = ARM_POSES[idx][JOINT_SHOULDER];
  s_servoTgtDeg[JOINT_ELBOW]    = ARM_POSES[idx][JOINT_ELBOW];

  // SAFETY: Never open or over-crush gripper via a pose preset while Grip-Lock is active!
  if (!grip.gripLockActive) {
    s_servoTgtDeg[JOINT_GRIPPER] = ARM_POSES[idx][JOINT_GRIPPER];
  }
  clampArmTargets();
}

void setServoTargetDeg(ServoJoint joint, float deg) {
  const uint8_t idx = (uint8_t)joint;
  if (idx >= 4) return;

  // SAFETY: Prevent direct joint commands from opening gripper when Grip-Lock is active
  if (joint == JOINT_GRIPPER && grip.gripLockActive) {
    if (GRIPPER_OPEN_DEG < GRIPPER_CLOSED_DEG && deg < s_servoCurDeg[JOINT_GRIPPER]) {
      return;
    }
    if (GRIPPER_OPEN_DEG > GRIPPER_CLOSED_DEG && deg > s_servoCurDeg[JOINT_GRIPPER]) {
      return;
    }
  }
  s_servoTgtDeg[idx] = deg;
  clampArmTargets();
}

float getServoCurrentDeg(ServoJoint joint) {
  return ((uint8_t)joint < 4) ? s_servoCurDeg[(uint8_t)joint] : 0.0f;
}

float getServoTargetDeg(ServoJoint joint) {
  return ((uint8_t)joint < 4) ? s_servoTgtDeg[(uint8_t)joint] : 0.0f;
}

void freezeArmInPlace() {
  // Keeps full PCA9685 holding PWM on all 4 servos (NEVER disables OE or writes FULL_OFF!)
  for (uint8_t i = 0; i < 4; i++) {
    s_servoTgtDeg[i] = s_servoCurDeg[i];
  }
}

void closeGripper() {
  s_servoTgtDeg[JOINT_GRIPPER] = GRIPPER_CLOSED_DEG;
  clampArmTargets();
}

void jogGripperClose(float stepDeg) {
  if (stepDeg <= 0.0f) return;
  const float dir = (GRIPPER_CLOSED_DEG >= GRIPPER_OPEN_DEG) ? 1.0f : -1.0f;
  float nextDeg = s_servoTgtDeg[JOINT_GRIPPER] + dir * stepDeg;
  if (dir > 0.0f && nextDeg > GRIPPER_CLOSED_DEG) nextDeg = GRIPPER_CLOSED_DEG;
  if (dir < 0.0f && nextDeg < GRIPPER_CLOSED_DEG) nextDeg = GRIPPER_CLOSED_DEG;
  s_servoTgtDeg[JOINT_GRIPPER] = nextDeg;
  clampArmTargets();
}

void clampGripperAtContact(float extraPreloadDeg) {
  if (extraPreloadDeg < 0.0f) extraPreloadDeg = 0.0f;
  const float dir = (GRIPPER_CLOSED_DEG >= GRIPPER_OPEN_DEG) ? 1.0f : -1.0f;
  float holdDeg = s_servoCurDeg[JOINT_GRIPPER] + dir * extraPreloadDeg;
  if (dir > 0.0f && holdDeg > GRIPPER_CLOSED_DEG) holdDeg = GRIPPER_CLOSED_DEG;
  if (dir < 0.0f && holdDeg < GRIPPER_CLOSED_DEG) holdDeg = GRIPPER_CLOSED_DEG;
  s_servoTgtDeg[JOINT_GRIPPER] = holdDeg;
  clampArmTargets();
}

bool isGripperNearClosed() {
  const float span = GRIPPER_CLOSED_DEG - GRIPPER_OPEN_DEG;
  if (fabsf(span) < 1.0f) return false;
  const float progress = (s_servoCurDeg[JOINT_GRIPPER] - GRIPPER_OPEN_DEG) / span;
  return (progress >= 0.55f);
}

bool requestGripperOpen(bool overrideComboHeld) {
  if (grip.gripLockActive && !overrideComboHeld) {
    Serial.println(F("[GRIP] Release BLOCKED by Sudden Death Grip-Lock!"));
    return false;
  }
  grip.gripLockActive          = false;
  grip.suddenDeathArmed        = false;
  grip.loadLostAlarm           = false;
  s_servoTgtDeg[JOINT_GRIPPER] = GRIPPER_OPEN_DEG;
  clampArmTargets();
  Serial.println(F("[GRIP] Gripper OPENED."));
  return true;
}

void armSuddenDeathLock(bool armed) {
  grip.suddenDeathArmed = armed;
  if (armed) {
    grip.gripLockActive = true;
    grip.loadLostAlarm  = false;
    // Preserve driver's exact clamped jaw angle if already closed on the 20 g load
    if (isGripperNearClosed()) {
      clampGripperAtContact(2.0f);
    } else {
      closeGripper();
    }
  }
}

void setGripLock(bool locked) {
  grip.gripLockActive = locked;
  if (locked) {
    if (isGripperNearClosed()) {
      clampGripperAtContact(2.0f);
    } else {
      closeGripper();
    }
  }
}

bool isGripSwitchPressed() {
  return false; // HAS_GRIP_SWITCH == 0 on Full PinOuts PCB
}

// --- MPU-6050 IMU Public Helpers ---

void resetImuYaw() {
  s_imuYawDeg = 0.0f;
}

void startImuCalibration() {
  if (!s_imuOnline) {
    Serial.println(F("[IMU] Cannot calibrate: MPU-6050 is OFFLINE."));
    return;
  }
  s_imuCalActive  = true;
  s_imuCalibrated = false;
  s_imuCalCount   = 0;
  s_imuBiasSum    = 0.0f;
  s_imuCalStartMs = millis();
  s_imuYawDeg     = 0.0f;
  s_imuYawRateDps = 0.0f;
  Serial.println(F("[IMU] Keep robot STILL for 1.5 s — calibrating MPU-6050 gyro-Z bias..."));
}

// --- IR Calibration & Status LED API ---

void setIrThresholds(uint16_t leftT, uint16_t centerT, uint16_t rightT) {
  s_irThresh[0] = leftT;
  s_irThresh[1] = centerT;
  s_irThresh[2] = rightT;
}

void updateStatusLed(uint32_t nowMs, RobotMode mode, bool ps4Connected, bool gripLocked) {
  // HAS_STATUS_LED == 0: GPIO 2 is wired to U5 TB6612FNG AIN2 (Rear-Left motor)!
  // Visual status is shown on the DualShock 4 RGB Lightbar instead.
  (void)nowMs;
  (void)mode;
  (void)ps4Connected;
  (void)gripLocked;
}

void cancelBenchTest() {
  if (s_motorTestStep != 0) {
    s_motorTestStep = 0;
    stopMotorsImmediate();
  }
}

// ============================================================================
//  10. NON-BLOCKING SERIAL BENCH-TEST HELPER (Active Only in MODE_IDLE_SAFE)
// ============================================================================

static void printBenchMenu() {
  Serial.println(F("\n--- Tech Rumble 2 Serial Bench-Test Menu (IDLE_SAFE only) ---"));
  Serial.println(F("  ? or h       : Print this help menu"));
  Serial.println(F("  s            : Toggle 5 Hz live telemetry (US, IR, IMU, PCA, ARM)"));
  Serial.println(F("  i            : Scan I2C bus (IO18 SDA / IO19 SCL -> 0x40 & 0x68)"));
  Serial.println(F("  c            : Recalibrate MPU-6050 gyro-Z bias & zero Yaw"));
  Serial.println(F("  m            : Run 4-wheel TB6612FNG test (FL -> FR -> RL -> RR)"));
  Serial.println(F("  x            : Emergency STOP motors & freeze arm"));
  Serial.println(F("  1..5         : Arm poses (1=HOME 2=PICKUP 3=CARRY 4=DEPOSIT 5=COMBAT)"));
  Serial.println(F("  g / o        : Close gripper / Open gripper (blocked if Grip-Lock ON)"));
  Serial.println(F("  u            : Toggle Grip-Lock ON/OFF (bench override)"));
  Serial.println(F("  p / z        : Print / Clear saved NVS Maze Learn/Replay paths"));
  Serial.println(F("  a <j> <deg>  : Move PCA9685 joint j (0=Base 1=Shld 2=Elb 3=Grip)"));
  Serial.println(F("  t <val>      : Set all 3 IR black/white thresholds (0..4095)"));
  Serial.println(F("-------------------------------------------------------------\n"));
}

static void printTelemetryLine() {
  SensorSnapshot snap;
  readSensorSnapshot(snap);
  Serial.print(F("[TEL] US F:"));
  Serial.print(snap.usFrontValid ? snap.usFrontCm : -1.0f, 1);
  Serial.print(F(" L:"));
  Serial.print(snap.usLeftValid  ? snap.usLeftCm  : -1.0f, 1);
  Serial.print(F(" R:"));
  Serial.print(snap.usRightValid ? snap.usRightCm : -1.0f, 1);
  Serial.print(F(" | IR("));
  Serial.print((snap.irMask >> 2) & 1);
  Serial.print((snap.irMask >> 1) & 1);
  Serial.print(snap.irMask & 1);
  Serial.print(F("):"));
  Serial.print(snap.irRawLeft);   Serial.print(',');
  Serial.print(snap.irRawCenter); Serial.print(',');
  Serial.print(snap.irRawRight);
  Serial.print(F(" | IMU:"));
  if (snap.imuOnline) {
    Serial.print(snap.imuCalibrated ? F("Y=") : F("CAL Y="));
    Serial.print(snap.yawDeg, 1);
    Serial.print(F(" P="));
    Serial.print(snap.pitchDeg, 1);
    Serial.print(F(" R="));
    Serial.print(snap.rollDeg, 1);
  } else {
    Serial.print(F("OFF"));
  }
  Serial.print(F(" | PCA:"));
  Serial.print(snap.pcaOnline ? F("OK") : F("OFF"));
  Serial.print(F(" ARM:"));
  Serial.print((int)s_servoCurDeg[0]); Serial.print(',');
  Serial.print((int)s_servoCurDeg[1]); Serial.print(',');
  Serial.print((int)s_servoCurDeg[2]); Serial.print(',');
  Serial.print((int)s_servoCurDeg[3]);
  Serial.print(grip.gripLockActive ? F("[LOCK]") : F("[OPEN]"));
  Serial.print(F(" | PS4:"));
  Serial.println(robot.ps4Connected ? F("OK") : F("WAIT"));
}

static void executeBenchLine(const char* line, uint32_t nowMs, RobotMode currentMode) {
  if (line[0] == '\0') return;

  // 'x' emergency stop is ALWAYS allowed
  if (line[0] == 'x' || line[0] == 'X') {
    cancelBenchTest();
    stopMotorsImmediate();
    freezeArmInPlace();
    Serial.println(F("[BENCH] EMERGENCY STOP — motors 0, arm frozen."));
    return;
  }
  if (line[0] == '?' || line[0] == 'h' || line[0] == 'H') {
    printBenchMenu();
    return;
  }
  if (line[0] == 's' || line[0] == 'S') {
    s_diagStreamOn = !s_diagStreamOn;
    Serial.print(F("[BENCH] Sensor stream -> "));
    Serial.println(s_diagStreamOn ? F("ON") : F("OFF"));
    return;
  }

  // Block actuator / I2C bench commands outside MODE_IDLE_SAFE
  if (currentMode != MODE_IDLE_SAFE) {
    Serial.println(F("[BENCH] Ignored: switch to MODE_IDLE_SAFE first."));
    return;
  }

  switch (line[0]) {
    case 'i':
    case 'I':
      scanI2cBus();
      break;
    case 'c':
    case 'C':
      if (!s_imuOnline) {
        initMpu6050(nowMs);
      } else {
        startImuCalibration();
      }
      break;
    case 'm':
    case 'M':
      s_motorTestStep = 1;
      s_motorTestMs   = nowMs;
      Serial.println(F("[BENCH] U4 M1 Front-Left  (FL) FORWARD (+120)..."));
      setMotorTarget4(120, 0, 0, 0);
      break;
    case '1': applyArmPose(POSE_HOME_STOW);    Serial.println(F("[BENCH] Pose -> HOME_STOW"));    break;
    case '2': applyArmPose(POSE_PICKUP_READY); Serial.println(F("[BENCH] Pose -> PICKUP_READY")); break;
    case '3': applyArmPose(POSE_CARRY_SAFE);   Serial.println(F("[BENCH] Pose -> CARRY_SAFE"));   break;
    case '4': applyArmPose(POSE_DEPOSIT);      Serial.println(F("[BENCH] Pose -> DEPOSIT"));      break;
    case '5': applyArmPose(POSE_COMBAT_TUCK);  Serial.println(F("[BENCH] Pose -> COMBAT_TUCK"));  break;
    case 'g':
    case 'G':
      closeGripper();
      Serial.println(F("[BENCH] Gripper CLOSE."));
      break;
    case 'o':
    case 'O':
      requestGripperOpen(false);
      break;
    case 'u':
    case 'U':
      setGripLock(!grip.gripLockActive);
      Serial.print(F("[BENCH] Grip-Lock -> "));
      Serial.println(grip.gripLockActive ? F("LOCKED") : F("UNLOCKED"));
      break;
    case 'p':
    case 'P':
      printSavedMazePaths();
      break;
    case 'z':
    case 'Z':
      clearSavedMazePaths();
      break;
    case 'a':
    case 'A': {
      int j = -1;
      float deg = 90.0f;
      if (sscanf(line + 1, "%d %f", &j, &deg) == 2 && j >= 0 && j < 4) {
        setServoTargetDeg((ServoJoint)j, deg);
        Serial.print(F("[BENCH] PCA9685 Servo ")); Serial.print(j);
        Serial.print(F(" target -> ")); Serial.println(s_servoTgtDeg[j], 1);
      } else {
        Serial.println(F("[BENCH] Usage: a <joint 0..3> <deg>"));
      }
      break;
    }
    case 't':
    case 'T': {
      int thr = 0;
      if (sscanf(line + 1, "%d", &thr) == 1 && thr >= 0 && thr <= 4095) {
        setIrThresholds((uint16_t)thr, (uint16_t)thr, (uint16_t)thr);
        Serial.print(F("[BENCH] IR threshold -> ")); Serial.println(thr);
      } else {
        Serial.println(F("[BENCH] Usage: t <0..4095>"));
      }
      break;
    }
    default:
      Serial.println(F("[BENCH] Unknown cmd. Send '?' for help."));
      break;
  }
}

void handleSerialBenchTest(uint32_t nowMs, RobotMode currentMode) {
  while (Serial.available() > 0) {
    const char c = (char)Serial.read();
    if (c == '\r' || c == '\n') {
      if (s_serialLen > 0) {
        s_serialBuf[s_serialLen] = '\0';
        executeBenchLine(s_serialBuf, nowMs, currentMode);
        s_serialLen = 0;
      }
    } else if (s_serialLen < sizeof(s_serialBuf) - 1) {
      s_serialBuf[s_serialLen++] = c;
    }
  }

  if (s_diagStreamOn && (nowMs - s_lastDiagPrintMs >= 200UL)) {
    s_lastDiagPrintMs = nowMs;
    printTelemetryLine();
  }
}
