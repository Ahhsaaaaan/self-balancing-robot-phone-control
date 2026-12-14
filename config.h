#pragma once

#include <Arduino.h>

// ============================================================================
// 1. PIN DEFINITIONS (Exact match to wiring diagram — DO NOT CHANGE)
// ============================================================================

// L298N Dual Motor Driver
constexpr uint8_t PIN_MOTOR_LEFT_IN1  = 26;  // Left dir A  (IN1)
constexpr uint8_t PIN_MOTOR_LEFT_IN2  = 27;  // Left dir B  (IN2)
constexpr uint8_t PIN_MOTOR_LEFT_ENA  = 25;  // Left speed  (ENA PWM)

constexpr uint8_t PIN_MOTOR_RIGHT_IN3 = 18;  // Right dir A (IN3)
constexpr uint8_t PIN_MOTOR_RIGHT_IN4 = 19;  // Right dir B (IN4)
constexpr uint8_t PIN_MOTOR_RIGHT_ENB = 23;  // Right speed (ENB PWM)

// MPU6050 IMU (I2C)
constexpr uint8_t PIN_I2C_SDA         = 21;  // MPU6050 SDA
constexpr uint8_t PIN_I2C_SCL         = 22;  // MPU6050 SCL

// Quadrature Wheel Encoders (3.3V powered)
constexpr uint8_t PIN_ENC_LEFT_A      = 13;  // Left A  (interrupt)
constexpr uint8_t PIN_ENC_LEFT_B      = 14;  // Left B  (direction)
constexpr uint8_t PIN_ENC_RIGHT_A     = 32;  // Right A (interrupt)
constexpr uint8_t PIN_ENC_RIGHT_B     = 33;  // Right B (direction)

// ============================================================================
// 2. HARDWARE & PHYSICAL CONSTANTS
// ============================================================================

// JGB37-3530 12V 300 RPM motor with encoder:
// Motor shaft encoder is typically 11 PPR; gear ratio is ~1:34 (approx 374 CPR
// on single-edge Channel A interrupt). Verify with the encoder test procedure!
constexpr float   ENCODER_COUNTS_PER_REV = 472.0f;
constexpr float   WHEEL_DIAMETER_MM      = 70.0f;

// ============================================================================
// 3. CONTROL LOOP TIMING
// ============================================================================

constexpr uint32_t CONTROL_LOOP_HZ       = 200;
constexpr uint32_t CONTROL_PERIOD_US     = 1000000UL / CONTROL_LOOP_HZ;  // 5000 us

// ============================================================================
// 4. MPU6050 IMU CONFIGURATION & SENSOR FUSION
// ============================================================================

constexpr uint8_t  MPU6050_I2C_ADDR      = 0x68;    // 0x68 if AD0=GND/float, 0x69 if AD0=3V3
constexpr uint32_t I2C_CLOCK_HZ          = 100000;  // 400 kHz Fast I2C
constexpr uint16_t I2C_TIMEOUT_MS        = 5;       // Prevent bus hang from blocking 200 Hz loop

// Choose which IMU axis points forward/backward on your chassis:
//   0 = Pitch around Y-axis (MPU6050 X-axis points forward/backward, Z points up)
//   1 = Roll  around X-axis (MPU6050 Y-axis points forward/backward, Z points up)
constexpr uint8_t  IMU_AXIS_MODE         = 0;

// Sign adjustments (+1.0f or -1.0f) so tilting FORWARD gives:
//   - Positive tilt angle (deg)
//   - Positive gyro rate  (deg/s)
constexpr float    IMU_Z_SIGN            = -1.0f;
constexpr float    IMU_ACCEL_SIGN        = -1.0f;
constexpr float    IMU_GYRO_SIGN         = -1.0f;

// Gyro calibration samples taken at startup (robot must be held stationary)
constexpr uint16_t IMU_CALIB_SAMPLES     = 500;     // ~1 second at 2 ms/sample

// Complementary filter weight on gyro integration:
// tau = alpha * dt / (1 - alpha). At 200 Hz (dt=0.005s), 0.996 -> tau = 1.245s
constexpr float    COMPLEMENTARY_ALPHA   = 0.996f;

// Light low-pass filter on gyro rate used for PID derivative (1.0f = no extra filtering)
constexpr float    GYRO_DTERM_LPF_ALPHA  = 0.70f;

// Number of consecutive I2C/invalid-packet errors before entering safe fault state
constexpr uint8_t  IMU_MAX_ERRORS        = 15;





// ============================================================================
// 5. MOTOR PWM & DEADZONE TUNING
// ============================================================================

constexpr uint32_t PWM_FREQ_HZ           = 1000;   // 15 kHz (quiet, within L298N spec)
constexpr uint8_t  PWM_RESOLUTION_BITS   = 10;      // 10-bit resolution (0..1023)
constexpr int32_t  PWM_MAX               = (1 << PWM_RESOLUTION_BITS) - 1;  // 1023

// ESP32 Arduino Core 2.x LEDC channel assignments (ignored on Core 3.x)
constexpr uint8_t  PWM_CHAN_LEFT         = 0;
constexpr uint8_t  PWM_CHAN_RIGHT        = 1;

// Minimum PWM (0..1023) needed to overcome static friction / L298N dead zone.
// Determine experimentally by finding the lowest PWM where each wheel starts turning.
constexpr uint16_t MOTOR_MIN_PWM_LEFT    = 135;
constexpr uint16_t MOTOR_MIN_PWM_RIGHT   = 150;

// Commands smaller than this threshold turn the motor off (prevents buzzing at 0)
constexpr float    MOTOR_ZERO_THRESHOLD  = 10.0f;

// Motor polarity correction (+1 or -1).
// Set so a positive motor command drives the robot FORWARD (same direction as +tilt).
constexpr int8_t   MOTOR_LEFT_DIR_SIGN   = -1;
constexpr int8_t   MOTOR_RIGHT_DIR_SIGN  = -1;

// Left/right speed trim multipliers (0.70 .. 1.00) to match motor speeds
constexpr float    MOTOR_LEFT_SCALE      = 0.95f;
constexpr float    MOTOR_RIGHT_SCALE     = 1.00f;

// Encoder polarity correction (+1 or -1).
// Set so driving FORWARD produces POSITIVE encoder counts and POSITIVE RPM.
constexpr int8_t   ENCODER_LEFT_SIGN     = -1;
constexpr int8_t   ENCODER_RIGHT_SIGN    = 1;

// ============================================================================
// 6. PID BALANCE CONTROLLER & VELOCITY FEEDBACK
// ============================================================================
// Note on geometry: CoG ~40 mm above axle gives a fast natural frequency (~2.5 Hz).
// Always start tuning with velocity feedback DISABLED (false).

// Mechanical center-of-gravity angle offset (degrees).
// Adjust until the robot neither drifts forward nor backward while balancing.
constexpr float    DEFAULT_BALANCE_OFFSET_DEG = -1.50f;

// Inner Balance PID gains (output is in PWM units: -1023 .. +1023)
constexpr float    DEFAULT_KP                 = 115.0f;
constexpr float    DEFAULT_KI                 = 80.0f;
constexpr float    DEFAULT_KD                 = 7.5f;

// Anti-windup clamp on the I-term contribution (in PWM units)
constexpr float    PID_INTEGRAL_MAX_PWM       = 150.0f;

// Optional outer velocity feedback loop (uses wheel encoders to stop drift)
constexpr bool     DEFAULT_VELOCITY_FB_ENABLE = true;
constexpr float    VELOCITY_KP                = 0.07f;   // deg per RPM error
constexpr float    VELOCITY_KI                = 0.09f;   // deg per (RPM*s)
constexpr float    VELOCITY_INTEGRAL_MAX_DEG  = 5.0f;     // max integral trim (deg)
constexpr float    VELOCITY_TRIM_MAX_DEG      = 8.0f;     // max total angle trim (deg)

// Encoder RPM update interval and smoothing
constexpr uint32_t RPM_UPDATE_PERIOD_MS       = 20;       // 50 Hz
constexpr float    RPM_LPF_ALPHA              = 0.35f;    // EMA smoothing (0..1)

// ============================================================================
// 7. SAFETY CUTOFFS
// ============================================================================

// Cut motors immediately if tilt exceeds this angle from balance offset,
// OR if resting motionless on the floor past FLOOR_REST_ANGLE_DEG.
constexpr float    FALL_ANGLE_DEG             = 30.0f;
constexpr float    FLOOR_REST_ANGLE_DEG       = 18.0f;
constexpr float    FLOOR_REST_GYRO_DPS        = 15.0f;
constexpr uint32_t FLOOR_REST_HOLD_MS         = 80;

// Auto-recovery: if enabled, robot re-arms automatically after being held
// upright within RECOVERY_ANGLE_DEG for RECOVERY_HOLD_MS.
constexpr bool     AUTO_RECOVER_ENABLED       = true;
constexpr float    RECOVERY_ANGLE_DEG         = 7.0f;
constexpr uint32_t RECOVERY_HOLD_MS           = 500;

// Auto-stand-up from fallen / power-on resting state (STATE_STANDING_UP)
constexpr bool     AUTO_STANDUP_ON_BOOT       = true;
constexpr bool     AUTO_STANDUP_ON_FALL       = true;
constexpr uint32_t STANDUP_BOOT_DELAY_MS      = 1000;
constexpr uint32_t STANDUP_FALL_SETTLE_MS     = 1000;
constexpr uint32_t STANDUP_COOLDOWN_MS        = 2000;
constexpr uint8_t  STANDUP_MAX_AUTO_ATTEMPTS  = 2;
constexpr float    STANDUP_MAX_ANGLE_DEG      = 45.0f;    // Guard: don't kick if held sideways/upside down
constexpr float    STANDUP_STABLE_GYRO_DPS    = 15.0f;    // Must be resting still before auto-kick
constexpr float    STANDUP_KP                 = 60.0f;    // Stand-up proportional gain (PWM/deg)
constexpr float    STANDUP_KD                 = 2.8f;     // Gyro damping to brake upward swing near 0 deg
constexpr float    STANDUP_MAX_PWM            = 850.0f;
constexpr uint32_t STANDUP_RAMP_MS            = 60;       // Soft-start ramp to limit dead-stop inrush spike
constexpr float    STANDUP_HANDOFF_ANGLE_DEG  = 7.0f;
constexpr float    STANDUP_HANDOFF_GYRO_DPS   = 220.0f;
constexpr uint32_t STANDUP_TIMEOUT_MS         = 1200;

// Optional remote phone-tilt drive limits & watchdog
constexpr float    REMOTE_MAX_RPM             = 150.0f;   // Hard cap on remote target wheel RPM
constexpr float    REMOTE_VEL_SLEW_RPM_PER_S  = 180.0f;   // Smooth velocity ramp rate (RPM/s)
constexpr float    REMOTE_MAX_TURN_PWM        = 280.0f;   // Hard cap on differential steering PWM offset
constexpr float    REMOTE_TURN_SLEW_PWM_PER_S = 700.0f;   // Smooth steering ramp rate (PWM/s)
constexpr uint32_t REMOTE_CMD_TIMEOUT_MS      = 500;      // Reset drive & turn to 0 if phone stops streaming

// ============================================================================
// 8. SERIAL DEBUGGING OPTIONS
// ============================================================================

constexpr uint32_t SERIAL_BAUD_RATE           = 115200;
constexpr bool     DEFAULT_DEBUG_TELEMETRY    = true;
constexpr uint32_t DEBUG_TELEMETRY_MS         = 50;       // 20 Hz output rate

// Set true for Arduino Serial Plotter format ("Angle:1.2,Gyro:0.5,..."),
// or false for human-readable status lines.
constexpr bool     DEBUG_PLOTTER_FORMAT       = false;

// ============================================================================
// 9. WIRELESS TELEMETRY & TUNING (Built-in Wi-Fi AP Web Dashboard)
// ============================================================================
// Connect phone/laptop to Wi-Fi SSID below and open http://192.168.4.1
constexpr bool        WIFI_AP_ENABLED         = true;
constexpr const char* WIFI_AP_SSID            = "SelfBalanceBot";
constexpr const char* WIFI_AP_PASSWORD        = "12345678";  // Min 8 chars







