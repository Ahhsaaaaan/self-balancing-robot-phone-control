#pragma once

#include <Arduino.h>
#if __has_include(<esp_arduino_version.h>)
  #include <esp_arduino_version.h>
#endif
#include "config.h"

class DualMotorDriver {
public:
  void begin() {
    pinMode(PIN_MOTOR_LEFT_IN1, OUTPUT);
    pinMode(PIN_MOTOR_LEFT_IN2, OUTPUT);
    pinMode(PIN_MOTOR_RIGHT_IN3, OUTPUT);
    pinMode(PIN_MOTOR_RIGHT_IN4, OUTPUT);

    // Configure ESP32 LEDC PWM compatible with both Core 2.x and Core 3.x
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
    ledcAttach(PIN_MOTOR_LEFT_ENA, PWM_FREQ_HZ, PWM_RESOLUTION_BITS);
    ledcAttach(PIN_MOTOR_RIGHT_ENB, PWM_FREQ_HZ, PWM_RESOLUTION_BITS);
#else
    ledcSetup(PWM_CHAN_LEFT, PWM_FREQ_HZ, PWM_RESOLUTION_BITS);
    ledcAttachPin(PIN_MOTOR_LEFT_ENA, PWM_CHAN_LEFT);
    ledcSetup(PWM_CHAN_RIGHT, PWM_FREQ_HZ, PWM_RESOLUTION_BITS);
    ledcAttachPin(PIN_MOTOR_RIGHT_ENB, PWM_CHAN_RIGHT);
#endif

    stop();
  }

  // Commands are in [-PWM_MAX, +PWM_MAX]. Positive = forward.
  void setMotors(float leftCmd, float rightCmd) {
    _lastLeftPwm = applySingleMotor(
      leftCmd * (float)MOTOR_LEFT_DIR_SIGN,
      MOTOR_MIN_PWM_LEFT,
      PIN_MOTOR_LEFT_IN1,
      PIN_MOTOR_LEFT_IN2,
      PIN_MOTOR_LEFT_ENA,
      PWM_CHAN_LEFT
    );

    _lastRightPwm = applySingleMotor(
      rightCmd * (float)MOTOR_RIGHT_DIR_SIGN,
      MOTOR_MIN_PWM_RIGHT,
      PIN_MOTOR_RIGHT_IN3,
      PIN_MOTOR_RIGHT_IN4,
      PIN_MOTOR_RIGHT_ENB,
      PWM_CHAN_RIGHT
    );
  }

  // Safely de-energizes both motors
  void stop() {
    digitalWrite(PIN_MOTOR_LEFT_IN1, LOW);
    digitalWrite(PIN_MOTOR_LEFT_IN2, LOW);
    digitalWrite(PIN_MOTOR_RIGHT_IN3, LOW);
    digitalWrite(PIN_MOTOR_RIGHT_IN4, LOW);
    writePwm(PIN_MOTOR_LEFT_ENA, PWM_CHAN_LEFT, 0);
    writePwm(PIN_MOTOR_RIGHT_ENB, PWM_CHAN_RIGHT, 0);
    _lastLeftPwm = 0;
    _lastRightPwm = 0;
  }

  int32_t lastLeftPwm() const { return _lastLeftPwm; }
  int32_t lastRightPwm() const { return _lastRightPwm; }

private:
  int32_t _lastLeftPwm = 0;
  int32_t _lastRightPwm = 0;

  void writePwm(uint8_t pin, uint8_t channel, uint32_t duty) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
    (void)channel;
    ledcWrite(pin, duty);
#else
    (void)pin;
    ledcWrite(channel, duty);
#endif
  }

  int32_t applySingleMotor(float cmd,
                           uint16_t minPwm,
                           uint8_t inA,
                           uint8_t inB,
                           uint8_t enaPin,
                           uint8_t pwmChan) {
    float absCmd = fabsf(cmd);

    if (absCmd <= MOTOR_ZERO_THRESHOLD) {
      digitalWrite(inA, LOW);
      digitalWrite(inB, LOW);
      writePwm(enaPin, pwmChan, 0);
      return 0;
    }

    // Clamp to [MOTOR_ZERO_THRESHOLD, PWM_MAX] and map smoothly from [minPwm, PWM_MAX]
    if (absCmd > (float)PWM_MAX) {
      absCmd = (float)PWM_MAX;
    }

    float normalized = (absCmd - MOTOR_ZERO_THRESHOLD) /
                       ((float)PWM_MAX - MOTOR_ZERO_THRESHOLD);
    uint32_t pwm = (uint32_t)lroundf((float)minPwm + normalized * ((float)PWM_MAX - (float)minPwm));
    if (pwm > (uint32_t)PWM_MAX) {
      pwm = (uint32_t)PWM_MAX;
    }

    if (cmd > 0.0f) {
      digitalWrite(inA, HIGH);
      digitalWrite(inB, LOW);
      writePwm(enaPin, pwmChan, pwm);
      return (int32_t)pwm;
    } else {
      digitalWrite(inA, LOW);
      digitalWrite(inB, HIGH);
      writePwm(enaPin, pwmChan, pwm);
      return -(int32_t)pwm;
    }
  }
};
