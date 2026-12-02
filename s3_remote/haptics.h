#pragma once
#include <Arduino.h>

enum HapticEffect {
  FX_NONE = 0,
  FX_TICK,
  FX_CLICK,
  FX_DOUBLE_CLICK,
  FX_MODE_SWITCH,
  FX_THROTTLE_BOOST,
  FX_BRAKE,
  FX_ALERT,
  FX_ESTOP,
  FX_STARTUP,
  FX_CLUTCH_ENGAGE,
  FX_CLUTCH_RELEASE,
  FX_SUCCESS,
  FX_REACH_BOUNDARY,
  FX_IMPACT
};

class HapticEngine {
public:
  bool enabled = true;
  uint8_t pin = 21;
  uint8_t strength = 100; // 0 to 100% master intensity

  void begin(uint8_t hapticPin = 21) {
    pin = hapticPin;
    pinMode(pin, OUTPUT);
    digitalWrite(pin, LOW);
#if ESP_ARDUINO_VERSION_MAJOR >= 3
    ledcAttachChannel(pin, 500, 8, 4); // 500 Hz @ 8-bit: valid APB divider (625) on ESP32-S3, smooth ERM drive
    ledcWrite(pin, 0);
#else
    ledcSetup(4, 500, 8);
    ledcAttachPin(pin, 4);
    ledcWrite(4, 0);
#endif
    _currentFx = FX_NONE;
  }

  void play(HapticEffect effect) {
    if (!enabled || strength == 0 || effect == FX_NONE) return;
    // Allow rapid encoder ticks while debouncing identical long effects
    uint32_t debounceMs = (effect == FX_TICK) ? 45 : 180;
    if (_currentFx == effect && (millis() - _fxStart < debounceMs)) return;
    _currentFx = effect;
    _fxStart = millis();
    update();
  }

  void update() {
    HapticEffect fx = _currentFx;
    if (fx == FX_NONE) return;

    unsigned long elapsed = millis() - _fxStart;
    uint32_t s = (uint32_t)constrain((int)strength, 0, 100);
    if (!enabled || s == 0) {
      _currentFx = FX_NONE;
#if ESP_ARDUINO_VERSION_MAJOR >= 3
      ledcWrite(pin, 0);
#else
      ledcWrite(4, 0);
      digitalWrite(pin, LOW);
#endif
      return;
    }
    uint32_t durPct = 42u + (s * 58u) / 100u;
    unsigned long effElapsed = (elapsed * 100UL) / durPct;
    uint8_t duty = 0;

    switch (fx) {
      case FX_TICK: {
        if (effElapsed < 55) {
          duty = 240;
        } else {
          _currentFx = FX_NONE;
        }
        break;
      }
      case FX_CLICK: {
        if (effElapsed < 75) {
          duty = 255;
        } else {
          _currentFx = FX_NONE;
        }
        break;
      }
      case FX_DOUBLE_CLICK: {
        if (effElapsed < 65) {
          duty = 255;
        } else if (effElapsed < 110) {
          duty = 0;
        } else if (effElapsed < 185) {
          duty = 255;
        } else {
          _currentFx = FX_NONE;
        }
        break;
      }
      case FX_MODE_SWITCH: {
        if (effElapsed < 95) {
          duty = 220;
        } else if (effElapsed < 150) {
          duty = 0;
        } else if (effElapsed < 270) {
          duty = 255;
        } else {
          _currentFx = FX_NONE;
        }
        break;
      }
      case FX_REACH_BOUNDARY: {
        if (effElapsed < 50) {
          duty = 245;
        } else if (effElapsed < 90) {
          duty = 0;
        } else if (effElapsed < 140) {
          duty = 245;
        } else if (effElapsed < 180) {
          duty = 0;
        } else if (effElapsed < 250) {
          duty = 255;
        } else {
          _currentFx = FX_NONE;
        }
        break;
      }
      case FX_IMPACT:
      case FX_ESTOP: {
        if (effElapsed < 140) {
          duty = 255;
        } else if (effElapsed < 200) {
          duty = 0;
        } else if (effElapsed < 360) {
          duty = 255;
        } else if (effElapsed < 420) {
          duty = 0;
        } else if (effElapsed < 600) {
          duty = 255;
        } else {
          _currentFx = FX_NONE;
        }
        break;
      }
      case FX_ALERT: {
        if (effElapsed < 110) {
          duty = 255;
        } else if (effElapsed < 170) {
          duty = 0;
        } else if (effElapsed < 290) {
          duty = 255;
        } else {
          _currentFx = FX_NONE;
        }
        break;
      }
      case FX_STARTUP:
      case FX_SUCCESS: {
        if (effElapsed < 75) {
          duty = 210;
        } else if (effElapsed < 125) {
          duty = 0;
        } else if (effElapsed < 235) {
          duty = 255;
        } else {
          _currentFx = FX_NONE;
        }
        break;
      }
      default: {
        if (effElapsed < 70) {
          duty = 240;
        } else {
          _currentFx = FX_NONE;
        }
        break;
      }
    }

    uint32_t scaledDuty = 0;
    if (enabled && s > 0 && duty > 0) {
      scaledDuty = (duty > 78) ? (78u + ((uint32_t)(duty - 78) * s) / 100u) : (((uint32_t)duty * s) / 100u);
      if (scaledDuty > 255) scaledDuty = 255;
    }

#if ESP_ARDUINO_VERSION_MAJOR >= 3
    ledcWrite(pin, scaledDuty);
#else
    ledcWrite(4, scaledDuty);
    if (scaledDuty == 0) {
      digitalWrite(pin, LOW);
    }
#endif
  }

  void stop() {
    _currentFx = FX_NONE;
#if ESP_ARDUINO_VERSION_MAJOR >= 3
    ledcWrite(pin, 0);
#else
    ledcWrite(4, 0);
    digitalWrite(pin, LOW);
#endif
  }

private:
  volatile HapticEffect _currentFx = FX_NONE;
  volatile unsigned long _fxStart = 0;
};
