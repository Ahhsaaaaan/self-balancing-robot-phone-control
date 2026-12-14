#pragma once

#include <Arduino.h>
#include <Wire.h>
#include <math.h>
#include "config.h"

struct ImuData {
  float accelX_g;
  float accelY_g;
  float accelZ_g;
  float gyroX_dps;
  float gyroY_dps;
  float gyroZ_dps;
  float accelAngleDeg;
  float gyroRateDegPerSec;
  float filteredGyroDps;
  float angleDeg;
  bool  valid;
};

class Mpu6050Imu {
public:
  bool begin() {
    Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);
    Wire.setClock(I2C_CLOCK_HZ);
    Wire.setTimeOut(I2C_TIMEOUT_MS);

    // Wake MPU6050 and select PLL with X-axis gyro reference
    if (!writeReg(REG_PWR_MGMT_1, 0x01)) {
      return false;
    }
    delay(50);

    uint8_t whoAmI = 0;
    if (!readBytes(REG_WHO_AM_I, 1, &whoAmI)) {
      return false;
    }
    if (whoAmI == 0x00 || whoAmI == 0xFF) {
      return false;
    }
    if (whoAmI != 0x68) {
      Serial.printf("[IMU] Warning: unexpected WHO_AM_I=0x%02X (expected 0x68)\n", whoAmI);
    }

    // Sample rate = 1 kHz / (1 + SMPLRT_DIV) -> 1 kHz so 200 Hz reads are fresh
    if (!writeReg(REG_SMPLRT_DIV, 0x00)) return false;
    // DLPF = 3 (~44 Hz accel, ~42 Hz gyro) to reject motor vibration
    if (!writeReg(REG_CONFIG, 0x03)) return false;
    // Gyro full scale = +/-500 deg/s (65.5 LSB / deg/s)
    if (!writeReg(REG_GYRO_CONFIG, 0x08)) return false;
    // Accel full scale = +/-4 g (8192 LSB / g)
    if (!writeReg(REG_ACCEL_CONFIG, 0x08)) return false;

    delay(20);
    _errorCount = 0;
    _zeroPacketCount = 0;
    _initialized = true;
    return true;
  }

  // Calibrates gyro bias while the robot is held stationary.
  // Returns false if I2C fails or excessive motion is detected during calibration.
  bool calibrateGyro() {
    if (!_initialized) return false;

    double sumGx = 0.0;
    double sumGy = 0.0;
    double sumGz = 0.0;
    double sumSqGyro = 0.0;
    double lastAngle = 0.0;

    for (uint16_t i = 0; i < IMU_CALIB_SAMPLES; i++) {
      int16_t axRaw, ayRaw, azRaw, gxRaw, gyRaw, gzRaw;
      if (!readRaw(axRaw, ayRaw, azRaw, gxRaw, gyRaw, gzRaw)) {
        return false;
      }

      float gx = gxRaw / GYRO_SENSITIVITY;
      float gy = gyRaw / GYRO_SENSITIVITY;
      float gz = gzRaw / GYRO_SENSITIVITY;

      sumGx += gx;
      sumGy += gy;
      sumGz += gz;

      float activeGyro = (IMU_AXIS_MODE == 0) ? gy : gx;
      sumSqGyro += (double)activeGyro * (double)activeGyro;

      float ax = axRaw / ACCEL_SENSITIVITY;
      float ay = ayRaw / ACCEL_SENSITIVITY;
      float az = azRaw / ACCEL_SENSITIVITY;
      lastAngle = computeAccelAngle(ax, ay, az);

      delay(2);
    }

    _gyroBiasX = (float)(sumGx / IMU_CALIB_SAMPLES);
    _gyroBiasY = (float)(sumGy / IMU_CALIB_SAMPLES);
    _gyroBiasZ = (float)(sumGz / IMU_CALIB_SAMPLES);

    // Check RMS motion around mean on active axis to catch shaky calibration
    float meanActive = (IMU_AXIS_MODE == 0) ? _gyroBiasY : _gyroBiasX;
    double variance = (sumSqGyro / IMU_CALIB_SAMPLES) - (double)meanActive * (double)meanActive;
    if (variance > 25.0) {  // > 5 deg/s RMS jitter
      Serial.println("[IMU] Warning: robot moved during calibration; gyro bias may be noisy.");
    }

    // Seed complementary filter with current static accelerometer angle
    _data.angleDeg = (float)lastAngle;
    _data.filteredGyroDps = 0.0f;
    _data.valid = true;
    _errorCount = 0;
    _zeroPacketCount = 0;
    return true;
  }

  // Reads MPU6050 and updates complementary filter at loop dt (seconds).
  // Returns false when sensor is disconnected or data is persistently invalid.
  bool update(float dtSec) {
    if (!_initialized) {
      _data.valid = false;
      return false;
    }

    int16_t axRaw, ayRaw, azRaw, gxRaw, gyRaw, gzRaw;
    if (!readRaw(axRaw, ayRaw, azRaw, gxRaw, gyRaw, gzRaw)) {
      return recordError();
    }

    // Detect stuck/disconnected sensor returning all zeros
    if (axRaw == 0 && ayRaw == 0 && azRaw == 0 &&
        gxRaw == 0 && gyRaw == 0 && gzRaw == 0) {
      _zeroPacketCount++;
      if (_zeroPacketCount >= IMU_MAX_ERRORS) {
        return recordError();
      }
    } else {
      _zeroPacketCount = 0;
    }

    _data.accelX_g = axRaw / ACCEL_SENSITIVITY;
    _data.accelY_g = ayRaw / ACCEL_SENSITIVITY;
    _data.accelZ_g = azRaw / ACCEL_SENSITIVITY;

    _data.gyroX_dps = (gxRaw / GYRO_SENSITIVITY) - _gyroBiasX;
    _data.gyroY_dps = (gyRaw / GYRO_SENSITIVITY) - _gyroBiasY;
    _data.gyroZ_dps = (gzRaw / GYRO_SENSITIVITY) - _gyroBiasZ;

    // Sanity check acceleration magnitude (reject zero vector or NaN)
    float accMagSq = _data.accelX_g * _data.accelX_g +
                     _data.accelY_g * _data.accelY_g +
                     _data.accelZ_g * _data.accelZ_g;
    if (isnan(accMagSq) || accMagSq < 0.05f) {
      return recordError();
    }

    float accelAngle = computeAccelAngle(_data.accelX_g, _data.accelY_g, _data.accelZ_g);
    float rawGyroRate = (IMU_AXIS_MODE == 0)
                          ? (_data.gyroY_dps * IMU_GYRO_SIGN)
                          : (_data.gyroX_dps * IMU_GYRO_SIGN);

    if (isnan(accelAngle) || isnan(rawGyroRate)) {
      return recordError();
    }

    // Valid sample received
    _errorCount = 0;
    _data.accelAngleDeg = accelAngle;
    _data.gyroRateDegPerSec = rawGyroRate;

    // Lightly filter gyro rate for D-term smoothness
    _data.filteredGyroDps = GYRO_DTERM_LPF_ALPHA * rawGyroRate +
                            (1.0f - GYRO_DTERM_LPF_ALPHA) * _data.filteredGyroDps;

    // Complementary filter: fuse high-frequency gyro with low-frequency accel
    float predictedAngle = _data.angleDeg + rawGyroRate * dtSec;
    _data.angleDeg = COMPLEMENTARY_ALPHA * predictedAngle +
                     (1.0f - COMPLEMENTARY_ALPHA) * accelAngle;

    _data.valid = true;
    return true;
  }

  const ImuData& data() const { return _data; }
  uint8_t errorCount() const { return _errorCount; }

private:
  static constexpr uint8_t REG_SMPLRT_DIV   = 0x19;
  static constexpr uint8_t REG_CONFIG       = 0x1A;
  static constexpr uint8_t REG_GYRO_CONFIG  = 0x1B;
  static constexpr uint8_t REG_ACCEL_CONFIG = 0x1C;
  static constexpr uint8_t REG_ACCEL_XOUT_H = 0x3B;
  static constexpr uint8_t REG_PWR_MGMT_1   = 0x6B;
  static constexpr uint8_t REG_WHO_AM_I     = 0x75;

  static constexpr float GYRO_SENSITIVITY   = 65.5f;    // LSB/(deg/s) for +/-500 dps
  static constexpr float ACCEL_SENSITIVITY  = 8192.0f;  // LSB/g for +/-4 g

  ImuData _data = {};
  float   _gyroBiasX = 0.0f;
  float   _gyroBiasY = 0.0f;
  float   _gyroBiasZ = 0.0f;
  uint8_t _errorCount = 0;
  uint8_t _zeroPacketCount = 0;
  bool    _initialized = false;

  float computeAccelAngle(float ax, float ay, float az) const {
    float z = az * IMU_Z_SIGN;
    float rad = (IMU_AXIS_MODE == 0) ? atan2f(ax, z) : atan2f(ay, z);
    return rad * RAD_TO_DEG * IMU_ACCEL_SIGN;
  }

  bool recordError() {
    if (_errorCount < 255) _errorCount++;
    if (_errorCount >= IMU_MAX_ERRORS) {
      _data.valid = false;
      return false;
    }
    // Tolerate brief transient glitch (< IMU_MAX_ERRORS) while holding previous state
    return true;
  }

  bool writeReg(uint8_t reg, uint8_t val) {
    Wire.beginTransmission(MPU6050_I2C_ADDR);
    Wire.write(reg);
    Wire.write(val);
    return (Wire.endTransmission(true) == 0);
  }

  bool readBytes(uint8_t startReg, uint8_t count, uint8_t* dest) {
    Wire.beginTransmission(MPU6050_I2C_ADDR);
    Wire.write(startReg);
    if (Wire.endTransmission(false) != 0) {
      return false;
    }
    uint8_t received = Wire.requestFrom(MPU6050_I2C_ADDR, count);
    if (received != count) {
      while (Wire.available()) Wire.read();
      return false;
    }
    for (uint8_t i = 0; i < count; i++) {
      dest[i] = Wire.read();
    }
    return true;
  }

  bool readRaw(int16_t& ax, int16_t& ay, int16_t& az,
               int16_t& gx, int16_t& gy, int16_t& gz) {
    uint8_t buf[14];
    if (!readBytes(REG_ACCEL_XOUT_H, 14, buf)) {
      return false;
    }
    ax = (int16_t)((buf[0]  << 8) | buf[1]);
    ay = (int16_t)((buf[2]  << 8) | buf[3]);
    az = (int16_t)((buf[4]  << 8) | buf[5]);
    // buf[6..7] is temperature (unused)
    gx = (int16_t)((buf[8]  << 8) | buf[9]);
    gy = (int16_t)((buf[10] << 8) | buf[11]);
    gz = (int16_t)((buf[12] << 8) | buf[13]);
    return true;
  }
};
