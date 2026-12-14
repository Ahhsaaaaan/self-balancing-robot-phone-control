#pragma once

#include <Arduino.h>
#include "config.h"

namespace EncodersInternal {
  static portMUX_TYPE encMux = portMUX_INITIALIZER_UNLOCKED;
  static volatile int32_t leftTotalCounts  = 0;
  static volatile int32_t rightTotalCounts = 0;

  static void IRAM_ATTR onLeftChannelA() {
    portENTER_CRITICAL_ISR(&encMux);
    if (digitalRead(PIN_ENC_LEFT_B) == HIGH) {
      leftTotalCounts += ENCODER_LEFT_SIGN;
    } else {
      leftTotalCounts -= ENCODER_LEFT_SIGN;
    }
    portEXIT_CRITICAL_ISR(&encMux);
  }

  static void IRAM_ATTR onRightChannelA() {
    portENTER_CRITICAL_ISR(&encMux);
    if (digitalRead(PIN_ENC_RIGHT_B) == HIGH) {
      rightTotalCounts += ENCODER_RIGHT_SIGN;
    } else {
      rightTotalCounts -= ENCODER_RIGHT_SIGN;
    }
    portEXIT_CRITICAL_ISR(&encMux);
  }
}

class WheelEncoders {
public:
  void begin() {
    pinMode(PIN_ENC_LEFT_A, INPUT_PULLUP);
    pinMode(PIN_ENC_LEFT_B, INPUT_PULLUP);
    pinMode(PIN_ENC_RIGHT_A, INPUT_PULLUP);
    pinMode(PIN_ENC_RIGHT_B, INPUT_PULLUP);

    reset();

    attachInterrupt(digitalPinToInterrupt(PIN_ENC_LEFT_A),
                    EncodersInternal::onLeftChannelA,
                    RISING);
    attachInterrupt(digitalPinToInterrupt(PIN_ENC_RIGHT_A),
                    EncodersInternal::onRightChannelA,
                    RISING);

    _lastRpmUpdateMs = millis();
  }

  void reset() {
    portENTER_CRITICAL(&EncodersInternal::encMux);
    EncodersInternal::leftTotalCounts = 0;
    EncodersInternal::rightTotalCounts = 0;
    portEXIT_CRITICAL(&EncodersInternal::encMux);

    _prevLeftCounts = 0;
    _prevRightCounts = 0;
    _leftRpm = 0.0f;
    _rightRpm = 0.0f;
    _lastRpmUpdateMs = millis();
  }

  // Non-blocking periodic RPM update (call from main loop)
  void update() {
    uint32_t nowMs = millis();
    uint32_t elapsedMs = nowMs - _lastRpmUpdateMs;
    if (elapsedMs < RPM_UPDATE_PERIOD_MS) {
      return;
    }

    int32_t leftNow, rightNow;
    portENTER_CRITICAL(&EncodersInternal::encMux);
    leftNow = EncodersInternal::leftTotalCounts;
    rightNow = EncodersInternal::rightTotalCounts;
    portEXIT_CRITICAL(&EncodersInternal::encMux);

    int32_t dLeft  = leftNow - _prevLeftCounts;
    int32_t dRight = rightNow - _prevRightCounts;

    _prevLeftCounts = leftNow;
    _prevRightCounts = rightNow;
    _lastRpmUpdateMs = nowMs;

    float dtMin = (float)elapsedMs / 60000.0f;
    if (dtMin <= 0.0f) return;

    float instLeftRpm  = ((float)dLeft  / ENCODER_COUNTS_PER_REV) / dtMin;
    float instRightRpm = ((float)dRight / ENCODER_COUNTS_PER_REV) / dtMin;

    _leftRpm  = RPM_LPF_ALPHA * instLeftRpm  + (1.0f - RPM_LPF_ALPHA) * _leftRpm;
    _rightRpm = RPM_LPF_ALPHA * instRightRpm + (1.0f - RPM_LPF_ALPHA) * _rightRpm;
  }

  int32_t leftCounts() const { return _prevLeftCounts; }
  int32_t rightCounts() const { return _prevRightCounts; }
  float   leftRpm() const { return _leftRpm; }
  float   rightRpm() const { return _rightRpm; }
  float   averageRpm() const { return 0.5f * (_leftRpm + _rightRpm); }

  float linearSpeedMps() const {
    float wheelCircumferenceM = (PI * WHEEL_DIAMETER_MM) / 1000.0f;
    return (averageRpm() / 60.0f) * wheelCircumferenceM;
  }

private:
  int32_t  _prevLeftCounts  = 0;
  int32_t  _prevRightCounts = 0;
  float    _leftRpm         = 0.0f;
  float    _rightRpm        = 0.0f;
  uint32_t _lastRpmUpdateMs = 0;
};
