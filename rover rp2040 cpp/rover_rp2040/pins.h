#pragma once
#include <Arduino.h>

// ==============================================================================
// Raspberry Pi Pico (RP2040 DIP-40) Ground Truth Pin Map
// ==============================================================================

// --- UART0: ESP32-C3 SuperMini ESP-NOW Bridge ---
#define PIN_UART0_TX            0   // GP0 -> C3 RX (GPIO 20)
#define PIN_UART0_RX            1   // GP1 <- C3 TX (GPIO 21)
#define ROVER_UART0_BAUD        921600
#define ROVER_UART0_BAUD_ALT    460800

// --- I2C1: Shared Sensor Bus (400 kHz) ---
// Connected: MPU6050 (0x68), MMC5603 (0x30), and 5x VL53L0X (0x31..0x35)
#define PIN_I2C1_SDA            2   // GP2 (I2C1 SDA)
#define PIN_I2C1_SCL            3   // GP3 (I2C1 SCL)
#define ROVER_I2C_FREQ          400000

// --- Gimbal Servos (MG90S, 50 Hz PWM) ---
#define PIN_SERVO_PAN           4   // GP4 (Pan Servo PWM)
#define PIN_SERVO_TILT          5   // GP5 (Tilt Servo PWM)

// --- 5x VL53L0X XSHUT Power Enable Pins & I2C Addresses ---
#define PIN_TOF_FL_XSHUT        6   // GP6  -> Front-Left ToF (addr 0x31)
#define PIN_TOF_FR_XSHUT        7   // GP7  -> Front-Right ToF (addr 0x32)
#define PIN_TOF_RL_XSHUT        16  // GP16 -> Rear-Left ToF (addr 0x33, +135 deg)
#define PIN_TOF_RR_XSHUT        17  // GP17 -> Rear-Right ToF (addr 0x34, -135 deg)
#define PIN_TOF_PT_XSHUT        18  // GP18 -> Pan-Tilt ToF (addr 0x35, mounted on pan-tilt)

#define TOF_ADDR_FL             0x31
#define TOF_ADDR_FR             0x32
#define TOF_ADDR_RL             0x33
#define TOF_ADDR_RR             0x34
#define TOF_ADDR_PT             0x35

// Legacy aliases for backwards compatibility
#define PIN_TOF_FRONT_XSHUT     PIN_TOF_FL_XSHUT
#define PIN_TOF_REAR_XSHUT      PIN_TOF_RL_XSHUT
#define TOF_ADDR_FRONT          TOF_ADDR_FL
#define TOF_ADDR_REAR           TOF_ADDR_RL

// --- Dual PWM Motor Drive Pins (20 kHz) ---
// FL (Motor 0): Forward GP9, Backward GP8
#define PIN_MOTOR_FL_BCK        8   // GP8  (PWM4 A)
#define PIN_MOTOR_FL_FWD        9   // GP9  (PWM4 B)

// RL (Motor 2): Forward GP11, Backward GP10
#define PIN_MOTOR_RL_BCK        10  // GP10 (PWM5 A)
#define PIN_MOTOR_RL_FWD        11  // GP11 (PWM5 B)

// FR (Motor 1): Forward GP12, Backward GP13
#define PIN_MOTOR_FR_FWD        12  // GP12 (PWM6 A)
#define PIN_MOTOR_FR_BCK        13  // GP13 (PWM6 B)

// RR (Motor 3): Forward GP14, Backward GP15
#define PIN_MOTOR_RR_FWD        14  // GP14 (PWM7 A)
#define PIN_MOTOR_RR_BCK        15  // GP15 (PWM7 B)

// PWM Specifications
#define MOTOR_PWM_FREQ          20000
#define MOTOR_PWM_MAX_DUTY      65535

// --- Dual Ultrasonic Sensor Pins (Left & Right) ---
#define PIN_US_L_TRIG           19  // GP19 -> Left Ultrasonic Trigger
#define PIN_US_L_ECHO           20  // GP20 <- Left Ultrasonic Echo (via 1k/2k divider)
#define PIN_US_R_TRIG           21  // GP21 -> Right Ultrasonic Trigger
#define PIN_US_R_ECHO           22  // GP22 <- Right Ultrasonic Echo (via 1k/2k divider)

// --- Analog Battery, Radar, and Spare Pins ---
#define PIN_BATTERY_ADC         26  // GP26 / ADC0 (External divider 200k/100k, Vbat = Vadc * 3.0)
#define BATTERY_DIVIDER_RATIO   3.0f

#define PIN_RADAR_OUT           27  // GP27 (HLK-LD2402 Radar presence OUT, HIGH = motion)
#define PIN_ENCODER_OPTIONAL    28  // GP28 (Optional single-encoder pulse counter, disabled by default)
#define PIN_SPARE               29  // GP29 (Spare ADC3 / GPIO)

// Onboard LED on Raspberry Pi Pico (GP25)
#define PIN_LED_ONBOARD         25

