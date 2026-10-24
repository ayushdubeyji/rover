#pragma once
#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_VL53L0X.h>
#include <pico/mutex.h>
#include "pins.h"

class SensorChannel {
public:
  Adafruit_VL53L0X sensor;
  uint8_t xshut_pin = 0;
  uint8_t i2c_addr = 0;
  bool ready = false;
  uint16_t mm = 0;
  uint32_t last_read_ms = 0;
  uint16_t buf[5] = {0, 0, 0, 0, 0};
  uint8_t idx = 0;
  uint8_t count = 0;
  uint8_t spike_count = 0;
  uint8_t misses = 0;
};

class DualToFDriver {
public:
  SensorChannel channels[5];
  uint16_t us_mm[2] = {0, 0}; // [0]=Left, [1]=Right
  uint32_t last_us_ms = 0;
  uint8_t active_us = 0;
  uint32_t last_retry_ms = 0;

  // Backwards compatibility references and variables
  Adafruit_VL53L0X &tof_front;
  Adafruit_VL53L0X &tof_rear;
  bool front_ready = false;
  bool rear_ready = false;
  uint16_t front_mm = 0;
  uint16_t rear_mm = 0;

  DualToFDriver() : tof_front(channels[0].sensor), tof_rear(channels[2].sensor) {
    channels[0].xshut_pin = PIN_TOF_FL_XSHUT; channels[0].i2c_addr = TOF_ADDR_FL;
    channels[1].xshut_pin = PIN_TOF_FR_XSHUT; channels[1].i2c_addr = TOF_ADDR_FR;
    channels[2].xshut_pin = PIN_TOF_RL_XSHUT; channels[2].i2c_addr = TOF_ADDR_RL;
    channels[3].xshut_pin = PIN_TOF_RR_XSHUT; channels[3].i2c_addr = TOF_ADDR_RR;
    channels[4].xshut_pin = PIN_TOF_PT_XSHUT; channels[4].i2c_addr = TOF_ADDR_PT;
  }

  void begin(TwoWire &wire, mutex_t *i2c_lock = nullptr) {
    for (int i = 0; i < 5; i++) {
      pinMode(channels[i].xshut_pin, OUTPUT);
    }
    pinMode(PIN_US_L_TRIG, OUTPUT);
    pinMode(PIN_US_L_ECHO, INPUT);
    pinMode(PIN_US_R_TRIG, OUTPUT);
    pinMode(PIN_US_R_ECHO, INPUT);
    digitalWrite(PIN_US_L_TRIG, LOW);
    digitalWrite(PIN_US_R_TRIG, LOW);

    initSensors(wire, i2c_lock);
  }

  void initSensors(TwoWire &wire, mutex_t *i2c_lock = nullptr) {
    // 1. Reset all 5 ToF sensors
    for (int i = 0; i < 5; i++) {
      channels[i].ready = false;
      digitalWrite(channels[i].xshut_pin, LOW);
    }
    delay(30);

    // 2. Sequentially power up and initialize each ToF sensor with its designated address
    for (int i = 0; i < 5; i++) {
      digitalWrite(channels[i].xshut_pin, HIGH);
      delay(25);
      if (i2c_lock) mutex_enter_blocking(i2c_lock);
      channels[i].ready = channels[i].sensor.begin(channels[i].i2c_addr, false, &wire);
      if (channels[i].ready) {
        channels[i].sensor.configSensor(Adafruit_VL53L0X::VL53L0X_SENSE_LONG_RANGE);
        channels[i].sensor.startRangeContinuous(30);
        channels[i].last_read_ms = millis();
      }
      if (i2c_lock) mutex_exit(i2c_lock);

      if (!channels[i].ready) {
        digitalWrite(channels[i].xshut_pin, LOW);
      }
    }

    front_ready = channels[0].ready;
    rear_ready = channels[2].ready;
    last_retry_ms = millis();
  }

  // Non-blocking poll routine (called ~35 Hz from Core 1)
  void update(TwoWire &wire, uint32_t now, mutex_t *i2c_lock = nullptr) {
    bool any_offline = false;

    // 1. Stall Detection (> 2500 ms without completed range)
    for (int i = 0; i < 5; i++) {
      if (channels[i].ready && (now - channels[i].last_read_ms > 2500)) {
        channels[i].ready = false;
        channels[i].mm = 0;
        channels[i].count = 0;
        channels[i].idx = 0;
      }
      if (!channels[i].ready) {
        any_offline = true;
      }
    }

    // 2. Self-Healing background re-init every 5s if any sensor is offline
    if (any_offline && (now - last_retry_ms > 5000)) {
      initSensors(wire, i2c_lock);
      return;
    }

    // 3. Read & filter all ready ToF sensors
    for (int i = 0; i < 5; i++) {
      if (!channels[i].ready) continue;

      bool complete = false;
      uint16_t raw = 0;
      uint8_t status = 0;

      if (i2c_lock) mutex_enter_blocking(i2c_lock);
      complete = channels[i].sensor.isRangeComplete();
      if (complete) {
        raw = channels[i].sensor.readRangeResult();
        status = channels[i].sensor.readRangeStatus();
      }
      if (i2c_lock) mutex_exit(i2c_lock);

      if (complete) {
        // Status 4 is Phase Fail / Out of Bounds
        if (status != 4 && raw >= 30 && raw <= 1800) {
          channels[i].misses = 0;
          channels[i].last_read_ms = now;

          // Spike filter (> 250 mm difference from previous valid reading)
          bool is_spike = false;
          if (channels[i].mm > 0 && abs((int)raw - (int)channels[i].mm) > 250) {
            if (++channels[i].spike_count < 2) {
              is_spike = true;
            } else {
              for (int k = 0; k < 5; k++) channels[i].buf[k] = raw;
              channels[i].count = 5;
              channels[i].idx = 0;
              channels[i].spike_count = 0;
              channels[i].mm = raw;
            }
          } else {
            channels[i].spike_count = 0;
          }

          if (!is_spike) {
            channels[i].buf[channels[i].idx] = raw;
            channels[i].idx = (channels[i].idx + 1) % 5;
            if (channels[i].count < 5) channels[i].count++;
            channels[i].mm = computeMedian(channels[i].buf, channels[i].count);
          }
        } else {
          if (++channels[i].misses >= 4) {
            channels[i].mm = 0;
            channels[i].count = 0;
            channels[i].idx = 0;
          }
        }
      }
    }

    // 4. Alternating ultrasonic ping every 50ms (Left then Right)
    if (now - last_us_ms >= 50) {
      last_us_ms = now;
      uint8_t trig = (active_us == 0) ? PIN_US_L_TRIG : PIN_US_R_TRIG;
      uint8_t echo = (active_us == 0) ? PIN_US_L_ECHO : PIN_US_R_ECHO;

      digitalWrite(trig, HIGH);
      delayMicroseconds(10);
      digitalWrite(trig, LOW);

      unsigned long dur = pulseIn(echo, HIGH, 12000); // 12ms max (~2m)
      if (dur > 200 && dur < 11800) {
        uint16_t dist = (uint16_t)((dur * 10) / 58);
        if (dist >= 30 && dist <= 2000) {
          us_mm[active_us] = dist;
        } else {
          us_mm[active_us] = 0;
        }
      } else {
        us_mm[active_us] = 0;
      }
      active_us = (active_us + 1) % 2;
    }

    // Update backwards-compatibility properties
    front_ready = channels[0].ready;
    rear_ready = channels[2].ready;

    // front_mm: closest of FL and FR (or either non-zero)
    uint16_t fl = channels[0].mm;
    uint16_t fr = channels[1].mm;
    if (fl > 0 && fr > 0) front_mm = (fl < fr) ? fl : fr;
    else front_mm = (fl > 0) ? fl : fr;

    // rear_mm: closest of RL and RR
    uint16_t rl = channels[2].mm;
    uint16_t rr = channels[3].mm;
    if (rl > 0 && rr > 0) rear_mm = (rl < rr) ? rl : rr;
    else rear_mm = (rl > 0) ? rl : rr;
  }

  uint16_t getTofMm(uint8_t idx) const {
    return (idx < 5) ? channels[idx].mm : 0;
  }

  uint16_t getUsMm(uint8_t idx) const {
    return (idx < 2) ? us_mm[idx] : 0;
  }

private:
  uint16_t computeMedian(const uint16_t *buf, uint8_t n) {
    if (n == 0) return 0;
    if (n == 1) return buf[0];
    uint16_t s[5];
    for (uint8_t i = 0; i < n; i++) s[i] = buf[i];
    for (uint8_t i = 0; i < n - 1; i++) {
      for (uint8_t j = i + 1; j < n; j++) {
        if (s[i] > s[j]) {
          uint16_t tmp = s[i];
          s[i] = s[j];
          s[j] = tmp;
        }
      }
    }
    return s[n / 2];
  }
};
