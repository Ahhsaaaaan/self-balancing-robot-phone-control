/*
 * Self-Balancing Robot Firmware for ESP32 DevKit V1
 * Hardware: ESP32 DevKit V1, MPU6050, 2x JGB37-3530 (300 RPM + encoders), L298N, 70mm wheels, 3S Li-ion
 * Control Rate: 200 Hz (5000 us fixed-step non-blocking loop)
 */

#include <Arduino.h>
#include "config.h"
#include "imu_mpu6050.h"
#include "motors.h"
#include "encoders.h"
#include "wireless_telemetry.h"

// ============================================================================
// ROBOT STATE MACHINE
// ============================================================================
enum RobotState : uint8_t {
  STATE_BALANCING = 0,
  STATE_FALLEN,
  STATE_STOPPED_BY_USER,
  STATE_SENSOR_FAULT,
  STATE_STANDING_UP
};

const char* stateToString(RobotState s) {
  switch (s) {
    case STATE_BALANCING:       return "BALANCING";
    case STATE_FALLEN:          return "FALLEN";
    case STATE_STOPPED_BY_USER: return "STOPPED";
    case STATE_SENSOR_FAULT:    return "IMU_FAULT";
    case STATE_STANDING_UP:     return "STANDING_UP";
    default:                    return "UNKNOWN";
  }
}

// ============================================================================
// GLOBAL INSTANCES & TUNABLE PARAMETERS
// ============================================================================
Mpu6050Imu        imu;
DualMotorDriver   motors;
WheelEncoders     encoders;
WirelessDashboard wireless;

RobotState robotState = STATE_FALLEN;

// Runtime-tunable PID & balance parameters (initialized from config.h)
float kp                = DEFAULT_KP;
float ki                = DEFAULT_KI;
float kd                = DEFAULT_KD;
float balanceOffsetDeg  = DEFAULT_BALANCE_OFFSET_DEG;
bool  velocityFbEnabled = DEFAULT_VELOCITY_FB_ENABLE;
float velKp             = VELOCITY_KP;
float velKi             = VELOCITY_KI;
bool  telemetryEnabled  = DEFAULT_DEBUG_TELEMETRY;

// Controller state variables
float pidIntegral       = 0.0f;
float velocityIntegral  = 0.0f;
float desiredRemoteRpm  = 0.0f;
float targetVelocityRpm = 0.0f;
float desiredTurnPwm    = 0.0f;
float targetTurnPwm     = 0.0f;
float lastPidOutput     = 0.0f;

// Timing & safety tracking
uint32_t lastLoopUs           = 0;
uint32_t lastLoopPeriodUs     = CONTROL_PERIOD_US;
uint32_t lastLoopExecUs       = 0;
uint32_t lastTelemetryMs      = 0;
uint32_t uprightStartMs       = 0;
bool     uprightTimerSet      = false;
uint32_t floorRestStartMs     = 0;
bool     floorRestTimerSet    = false;
uint32_t standupStartMs       = 0;
uint32_t standupStableStartMs = 0;
bool     standupStableSet     = false;
uint32_t standupDelayMs       = STANDUP_BOOT_DELAY_MS;
uint8_t  standupAttempts      = 0;
bool     autoStandupAllowed   = false;
uint32_t lastRemoteCmdMs      = 0;

// Non-blocking Serial command line buffer
char    serialCmdBuf[48];
uint8_t serialCmdLen = 0;

// ============================================================================
// HELPER FUNCTIONS
// ============================================================================
float slewToward(float current, float target, float maxStep) {
  float diff = target - current;
  if (fabsf(diff) <= maxStep) return target;
  return current + ((diff > 0.0f) ? maxStep : -maxStep);
}

void resetControllers() {
  pidIntegral = 0.0f;
  velocityIntegral = 0.0f;
  desiredRemoteRpm = 0.0f;
  targetVelocityRpm = 0.0f;
  desiredTurnPwm = 0.0f;
  targetTurnPwm = 0.0f;
  lastPidOutput = 0.0f;
}

void enterSafeStop(RobotState newState) {
  motors.stop();
  resetControllers();
  uprightTimerSet = false;
  floorRestTimerSet = false;
  standupStableSet = false;
  if (newState == STATE_STOPPED_BY_USER || newState == STATE_SENSOR_FAULT) {
    autoStandupAllowed = false;
    standupAttempts = 0;
  }
  robotState = newState;
}

bool startStandUp(bool countAutoAttempt) {
  if (robotState == STATE_SENSOR_FAULT || !imu.data().valid) {
    return false;
  }
  float tiltFromBalance = imu.data().angleDeg - balanceOffsetDeg;
  if (fabsf(tiltFromBalance) > STANDUP_MAX_ANGLE_DEG) {
    Serial.printf("[STANDUP] Tilt %.2f deg exceeds %.1f deg limit.\n",
                  tiltFromBalance, STANDUP_MAX_ANGLE_DEG);
    return false;
  }
  resetControllers();
  uprightTimerSet = false;
  floorRestTimerSet = false;
  standupStableSet = false;
  standupStartMs = millis();
  if (countAutoAttempt && standupAttempts < 255) {
    standupAttempts++;
  }
  robotState = STATE_STANDING_UP;
  Serial.printf("[STANDUP] Lifting from %.2f deg...\n", imu.data().angleDeg);
  return true;
}

void printHelp() {
  Serial.println("\n=== Self-Balancing Robot Serial Commands ===");
  Serial.println("  p<val>   Set Kp (e.g. p48.0)");
  Serial.println("  i<val>   Set Ki (e.g. i180.0)");
  Serial.println("  d<val>   Set Kd (e.g. d1.6)");
  Serial.println("  o<val>   Set balance angle offset deg (e.g. o-1.2)");
  Serial.println("  v0 / v1  Disable / enable encoder velocity feedback");
  Serial.println("  vp<val>  Set Velocity Kp (e.g. vp0.07)");
  Serial.println("  vi<val>  Set Velocity Ki (e.g. vi0.06)");
  Serial.println("  m<rpm>   Set target drive RPM (e.g. m40, m-40, m0)");
  Serial.println("  y<pwm>   Set differential turn PWM (e.g. y150, y-150, y0)");
  Serial.println("  t0 / t1  Disable / enable telemetry output");
  Serial.println("  s        Emergency stop (motors off until 'r')");
  Serial.println("  r        Resume / arm (or stand up if fallen)");
  Serial.println("  u        Stand up from fallen state");
  Serial.println("  c        Recalibrate MPU6050 gyro (hold robot still!)");
  Serial.println("  z        Zero encoder counts");
  Serial.println("  ?        Print current settings and help");
  Serial.println("============================================\n");
}

void printConfig() {
  Serial.printf("[CFG] Kp=%.2f Ki=%.2f Kd=%.2f Offset=%.2f deg VelFB=%d VelKp=%.3f VelKi=%.3f State=%s\n",
                kp, ki, kd, balanceOffsetDeg, velocityFbEnabled ? 1 : 0, velKp, velKi, stateToString(robotState));
}

void handleSerialCommand(const char* cmd) {
  if (cmd[0] == '\0') return;
  char key = tolower((unsigned char)cmd[0]);
  float val = (float)atof(cmd + 1);

  switch (key) {
    case 'p':
      if (val >= 0.0f) kp = val;
      printConfig();
      break;
    case 'i':
      if (val >= 0.0f) {
        ki = val;
        pidIntegral = 0.0f;
      }
      printConfig();
      break;
    case 'd':
      if (val >= 0.0f) kd = val;
      printConfig();
      break;
    case 'o':
      balanceOffsetDeg = constrain(val, -20.0f, 20.0f);
      printConfig();
      break;
    case 'v': {
      char sub = tolower((unsigned char)cmd[1]);
      if (sub == 'p') {
        if (cmd[2] != '\0') {
          float vVal = (float)atof(cmd + 2);
          if (vVal >= 0.0f) velKp = vVal;
        }
      } else if (sub == 'i') {
        if (cmd[2] != '\0') {
          float vVal = (float)atof(cmd + 2);
          if (vVal >= 0.0f) {
            velKi = vVal;
            velocityIntegral = 0.0f;
          }
        }
      } else {
        velocityFbEnabled = (atoi(cmd + 1) != 0);
        velocityIntegral = 0.0f;
      }
      printConfig();
      break;
    }
    case 't':
      telemetryEnabled = (atoi(cmd + 1) != 0);
      break;
    case 's':
      enterSafeStop(STATE_STOPPED_BY_USER);
      Serial.println("[SAFE] Stopped by user command. Send 'r' to resume.");
      break;
    case 'r':
    case 'u':
      if (robotState == STATE_SENSOR_FAULT) {
        Serial.println("[SAFE] Cannot resume: IMU fault active. Check wiring or send 'c'.");
      } else {
        resetControllers();
        uprightTimerSet = false;
        floorRestTimerSet = false;
        standupAttempts = 0;
        autoStandupAllowed = true;
        standupDelayMs = STANDUP_FALL_SETTLE_MS;
        float tiltNow = imu.data().angleDeg - balanceOffsetDeg;
        if (fabsf(tiltNow) > RECOVERY_ANGLE_DEG && fabsf(tiltNow) <= STANDUP_MAX_ANGLE_DEG) {
          startStandUp(false);
        } else {
          robotState = STATE_FALLEN;
          Serial.println("[SAFE] Armed. Hold robot upright to start balancing.");
        }
      }
      break;
    case 'c':
      enterSafeStop(STATE_STOPPED_BY_USER);
      Serial.println("[IMU] Recalibrating gyro... keep robot stationary.");
      if (imu.begin() && imu.calibrateGyro()) {
        Serial.println("[IMU] Calibration OK. Send 'r' to arm.");
      } else {
        enterSafeStop(STATE_SENSOR_FAULT);
        Serial.println("[IMU] Calibration FAILED!");
      }
      break;
    case 'z':
      encoders.reset();
      Serial.println("[ENC] Counts reset to 0.");
      break;
    case 'm': {
      float reqRpm = constrain(val, -REMOTE_MAX_RPM, REMOTE_MAX_RPM);
      desiredRemoteRpm = reqRpm;
      lastRemoteCmdMs = millis();
      Serial.printf("[DRIVE] Target RPM=%.1f\n", desiredRemoteRpm);
      break;
    }
    case 'y': {
      float reqTurn = constrain(val, -REMOTE_MAX_TURN_PWM, REMOTE_MAX_TURN_PWM);
      desiredTurnPwm = reqTurn;
      lastRemoteCmdMs = millis();
      Serial.printf("[DRIVE] Target Turn PWM=%.1f\n", desiredTurnPwm);
      break;
    }
    case '?':
      printConfig();
      printHelp();
      break;
    default:
      Serial.printf("[CMD] Unknown command '%s'. Send '?' for help.\n", cmd);
      break;
  }
}

void pollSerialNonBlocking() {
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\r' || c == '\n') {
      if (serialCmdLen > 0) {
        serialCmdBuf[serialCmdLen] = '\0';
        handleSerialCommand(serialCmdBuf);
        serialCmdLen = 0;
      }
    } else if (serialCmdLen < sizeof(serialCmdBuf) - 1) {
      serialCmdBuf[serialCmdLen++] = c;
    }
  }
}

void printTelemetry() {
  uint32_t nowMs = millis();
  if (nowMs - lastTelemetryMs < DEBUG_TELEMETRY_MS) return;
  lastTelemetryMs = nowMs;

  const ImuData& d = imu.data();

  wireless.updateSnapshot(
    stateToString(robotState),
    d.angleDeg,
    d.accelAngleDeg,
    d.gyroRateDegPerSec,
    lastPidOutput,
    motors.lastLeftPwm(),
    motors.lastRightPwm(),
    encoders.leftCounts(),
    encoders.rightCounts(),
    encoders.leftRpm(),
    encoders.rightRpm(),
    lastLoopPeriodUs,
    lastLoopExecUs,
    kp,
    ki,
    kd,
    balanceOffsetDeg,
    velocityFbEnabled,
    velKp,
    velKi,
    targetVelocityRpm,
    targetTurnPwm
  );

  if (!telemetryEnabled) return;

  if (DEBUG_PLOTTER_FORMAT) {
    Serial.printf("Angle:%.2f,Gyro:%.2f,PID:%.1f,LPWM:%ld,RPWM:%ld,LRPM:%.1f,RRPM:%.1f,LoopUs:%lu\n",
                  d.angleDeg,
                  d.gyroRateDegPerSec,
                  lastPidOutput,
                  (long)motors.lastLeftPwm(),
                  (long)motors.lastRightPwm(),
                  encoders.leftRpm(),
                  encoders.rightRpm(),
                  (unsigned long)lastLoopPeriodUs);
  } else {
    Serial.printf("[%s] Ang:%6.2f Acc:%6.2f Gyr:%7.2f | PID:%7.1f PWM:(%5ld,%5ld) | Enc:(%6ld,%6ld) RPM:(%6.1f,%6.1f) | dt:%luus exec:%luus\n",
                  stateToString(robotState),
                  d.angleDeg,
                  d.accelAngleDeg,
                  d.gyroRateDegPerSec,
                  lastPidOutput,
                  (long)motors.lastLeftPwm(),
                  (long)motors.lastRightPwm(),
                  (long)encoders.leftCounts(),
                  (long)encoders.rightCounts(),
                  encoders.leftRpm(),
                  encoders.rightRpm(),
                  (unsigned long)lastLoopPeriodUs,
                  (unsigned long)lastLoopExecUs);
  }
}

// ============================================================================
// SETUP
// ============================================================================
void setup() {
  Serial.begin(SERIAL_BAUD_RATE);
  delay(200);
  Serial.println("\n[BOOT] Self-Balancing Robot Initializing...");

  motors.begin();
  encoders.begin();

  if (!imu.begin()) {
    enterSafeStop(STATE_SENSOR_FAULT);
    Serial.println("[ERR] MPU6050 not detected on SDA=GPIO21, SCL=GPIO22!");
  } else {
    Serial.println("[IMU] Calibrating gyro — keep robot stationary...");
    if (!imu.calibrateGyro()) {
      enterSafeStop(STATE_SENSOR_FAULT);
      Serial.println("[ERR] MPU6050 calibration failed!");
    } else {
      Serial.println("[IMU] Calibration complete.");
      robotState = STATE_FALLEN;
      autoStandupAllowed = AUTO_STANDUP_ON_BOOT;
      standupDelayMs = STANDUP_BOOT_DELAY_MS;
      standupAttempts = 0;
      standupStableSet = false;
    }
  }

  printConfig();
  printHelp();
  wireless.begin();

  lastLoopUs = micros();
  lastRemoteCmdMs = millis();
}

// ============================================================================
// 200 HZ MAIN CONTROL LOOP
// ============================================================================
void loop() {
  pollSerialNonBlocking();
  char wifiCmd[48];
  if (wireless.popCommand(wifiCmd, sizeof(wifiCmd))) {
    handleSerialCommand(wifiCmd);
  }
  encoders.update();

  // Pop continuous phone-tilt drive & turn setpoints (non-blocking, separate from discrete cmds)
  float driveRpm = 0.0f;
  float driveTurnPwm = 0.0f;
  if (wireless.popDriveCommand(driveRpm, driveTurnPwm)) {
    desiredRemoteRpm = constrain(driveRpm, -REMOTE_MAX_RPM, REMOTE_MAX_RPM);
    desiredTurnPwm   = constrain(driveTurnPwm, -REMOTE_MAX_TURN_PWM, REMOTE_MAX_TURN_PWM);
    lastRemoteCmdMs  = millis();
  }

  // Remote drive/turn watchdog (resets targets to 0 if phone stops streaming)
  if ((desiredRemoteRpm != 0.0f || desiredTurnPwm != 0.0f) &&
      (millis() - lastRemoteCmdMs > REMOTE_CMD_TIMEOUT_MS)) {
    desiredRemoteRpm = 0.0f;
    desiredTurnPwm = 0.0f;
  }

  if (robotState != STATE_BALANCING) {
    desiredRemoteRpm = 0.0f;
    targetVelocityRpm = 0.0f;
    desiredTurnPwm = 0.0f;
    targetTurnPwm = 0.0f;
  }

  uint32_t nowUs = micros();
  uint32_t elapsedUs = nowUs - lastLoopUs;
  if (elapsedUs < CONTROL_PERIOD_US) {
    printTelemetry();
    return;
  }

  // Advance fixed schedule without burst catch-up after long stalls
  if (elapsedUs > CONTROL_PERIOD_US * 2) {
    lastLoopUs = nowUs;
  } else {
    lastLoopUs += CONTROL_PERIOD_US;
  }
  lastLoopPeriodUs = elapsedUs;

  // Clamp dt for filter/PID numerical stability
  float dtSec = constrain((float)elapsedUs * 1e-6f, 0.001f, 0.020f);

  // 1. Update IMU & check sensor health
  if (!imu.update(dtSec)) {
    if (robotState != STATE_SENSOR_FAULT) {
      Serial.println("[SAFE] IMU disconnected or invalid readings! Motors stopped.");
    }
    enterSafeStop(STATE_SENSOR_FAULT);
    lastLoopExecUs = micros() - nowUs;
    printTelemetry();
    return;
  }

  const ImuData& d = imu.data();
  float tiltFromBalance = d.angleDeg - balanceOffsetDeg;

  // 2. State machine & safety transitions
  if (robotState == STATE_STOPPED_BY_USER) {
    motors.stop();
    lastLoopExecUs = micros() - nowUs;
    printTelemetry();
    return;
  }

  if (robotState == STATE_SENSOR_FAULT) {
    // Auto-recover from fault only if IMU resumes valid readings -> move to FALLEN
    robotState = STATE_FALLEN;
    uprightTimerSet = false;
    Serial.println("[SAFE] IMU recovered. Hold robot upright to arm.");
  }

  if (robotState == STATE_FALLEN) {
    motors.stop();
    if (AUTO_RECOVER_ENABLED && fabsf(tiltFromBalance) <= RECOVERY_ANGLE_DEG) {
      standupStableSet = false;
      if (!uprightTimerSet) {
        uprightStartMs = millis();
        uprightTimerSet = true;
      } else if (millis() - uprightStartMs >= RECOVERY_HOLD_MS) {
        resetControllers();
        encoders.reset();
        standupAttempts = 0;
        robotState = STATE_BALANCING;
        Serial.println("[SAFE] Robot upright — BALANCING ACTIVE.");
      }
    } else {
      uprightTimerSet = false;
      if (autoStandupAllowed &&
          standupAttempts < STANDUP_MAX_AUTO_ATTEMPTS &&
          fabsf(tiltFromBalance) > RECOVERY_ANGLE_DEG &&
          fabsf(tiltFromBalance) <= STANDUP_MAX_ANGLE_DEG &&
          fabsf(d.filteredGyroDps) <= STANDUP_STABLE_GYRO_DPS) {
        if (!standupStableSet) {
          standupStableStartMs = millis();
          standupStableSet = true;
        } else {
          uint32_t waitMs = (standupAttempts == 0) ? standupDelayMs : STANDUP_COOLDOWN_MS;
          if (millis() - standupStableStartMs >= waitMs) {
            startStandUp(true);
          }
        }
      } else {
        standupStableSet = false;
      }
    }
    lastLoopExecUs = micros() - nowUs;
    printTelemetry();
    return;
  }

  if (robotState == STATE_STANDING_UP) {
    if (millis() - standupStartMs > STANDUP_TIMEOUT_MS) {
      enterSafeStop(STATE_FALLEN);
      standupDelayMs = STANDUP_COOLDOWN_MS;
      Serial.println("[STANDUP] Timeout — motors cut.");
      lastLoopExecUs = micros() - nowUs;
      printTelemetry();
      return;
    }

    if (fabsf(tiltFromBalance) <= STANDUP_HANDOFF_ANGLE_DEG &&
        fabsf(d.filteredGyroDps) <= STANDUP_HANDOFF_GYRO_DPS) {
      resetControllers();
      encoders.reset();
      standupAttempts = 0;
      floorRestTimerSet = false;
      robotState = STATE_BALANCING;
      Serial.println("[STANDUP] Upright reached — BALANCING ACTIVE.");
      lastLoopExecUs = micros() - nowUs;
      printTelemetry();
      return;
    }

    float standCmd = (STANDUP_KP * tiltFromBalance) + (STANDUP_KD * d.filteredGyroDps);
    float ramp = fminf(1.0f, (float)(millis() - standupStartMs) / (float)STANDUP_RAMP_MS);
    standCmd = constrain(standCmd, -STANDUP_MAX_PWM, STANDUP_MAX_PWM) * ramp;
    lastPidOutput = standCmd;
    motors.setMotors(standCmd * MOTOR_LEFT_SCALE, standCmd * MOTOR_RIGHT_SCALE);

    lastLoopExecUs = micros() - nowUs;
    printTelemetry();
    return;
  }

  // 3. Fall cutoff check while balancing (extreme tilt OR resting stationary on floor bumper)
  bool restingOnFloor = false;
  if (fabsf(tiltFromBalance) > FLOOR_REST_ANGLE_DEG &&
      fabsf(d.filteredGyroDps) < FLOOR_REST_GYRO_DPS) {
    if (!floorRestTimerSet) {
      floorRestStartMs = millis();
      floorRestTimerSet = true;
    } else if (millis() - floorRestStartMs >= FLOOR_REST_HOLD_MS) {
      restingOnFloor = true;
    }
  } else {
    floorRestTimerSet = false;
  }

  if (fabsf(tiltFromBalance) > FALL_ANGLE_DEG || restingOnFloor) {
    enterSafeStop(STATE_FALLEN);
    autoStandupAllowed = AUTO_STANDUP_ON_FALL;
    standupDelayMs = STANDUP_FALL_SETTLE_MS;
    standupAttempts = 0;
    Serial.printf("[SAFE] Fall detected (angle=%.2f deg). Motors cut.\n", d.angleDeg);
    lastLoopExecUs = micros() - nowUs;
    printTelemetry();
    return;
  }

  // 4. Optional outer velocity feedback loop (adjusts target tilt angle)
  targetVelocityRpm = slewToward(targetVelocityRpm, desiredRemoteRpm, REMOTE_VEL_SLEW_RPM_PER_S * dtSec);
  targetTurnPwm     = slewToward(targetTurnPwm, desiredTurnPwm, REMOTE_TURN_SLEW_PWM_PER_S * dtSec);

  float speedTrimDeg = 0.0f;
  if (velocityFbEnabled) {
    float avgRpm = encoders.averageRpm();
    float velError = targetVelocityRpm - avgRpm;

    float candidateVelInt = velocityIntegral + velKi * velError * dtSec;
    velocityIntegral = constrain(candidateVelInt,
                                 -VELOCITY_INTEGRAL_MAX_DEG,
                                 VELOCITY_INTEGRAL_MAX_DEG);

    speedTrimDeg = (velKp * velError) + velocityIntegral;
    speedTrimDeg = constrain(speedTrimDeg, -VELOCITY_TRIM_MAX_DEG, VELOCITY_TRIM_MAX_DEG);
  }

  // 5. Inner balance PID controller (200 Hz)
  // Positive error = tilted forward -> positive output drives wheels forward
  float targetAngleDeg = balanceOffsetDeg + speedTrimDeg;
  float angleError     = d.angleDeg - targetAngleDeg;

  float pTerm = kp * angleError;
  float dTerm = kd * d.filteredGyroDps;

  // Anti-windup: freeze integral accumulation if output is already saturated
  // in the same direction as the error.
  float tentativeOut = pTerm + pidIntegral + dTerm;
  bool saturatedPos = (tentativeOut >= (float)PWM_MAX) && (angleError > 0.0f);
  bool saturatedNeg = (tentativeOut <= -(float)PWM_MAX) && (angleError < 0.0f);

  if (!saturatedPos && !saturatedNeg) {
    pidIntegral += ki * angleError * dtSec;
    pidIntegral = constrain(pidIntegral, -PID_INTEGRAL_MAX_PWM, PID_INTEGRAL_MAX_PWM);
  }

  float pidOutput = pTerm + pidIntegral + dTerm;
  pidOutput = constrain(pidOutput, -(float)PWM_MAX, (float)PWM_MAX);
  lastPidOutput = pidOutput;

  // 6. Drive motors (differential mixing with balance-priority headroom)
  // Positive targetTurnPwm = steer RIGHT (left wheel faster forward, right wheel slower/reverse)
  float headroom = (float)PWM_MAX - fabsf(pidOutput);
  float maxAllowedTurn = fmaxf(0.0f, fminf(REMOTE_MAX_TURN_PWM, headroom));
  float appliedTurn = constrain(targetTurnPwm, -maxAllowedTurn, maxAllowedTurn);

  float leftDrive  = pidOutput - appliedTurn;
  float rightDrive = pidOutput + appliedTurn;
  motors.setMotors(leftDrive * MOTOR_LEFT_SCALE, rightDrive * MOTOR_RIGHT_SCALE);

  lastLoopExecUs = micros() - nowUs;
  printTelemetry();
}
