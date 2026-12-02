# Master Rover Hardware Wiring Guide

This guide details the complete wiring for the upgraded Mecanum Rover:
* **Microcontroller**: Standard Raspberry Pi Pico (RP2040 DIP-40)
* **Wireless Bridge**: ESP32-C3 SuperMini
* **Distance Suite**: 5x VL53L0X ToF Sensors + 2x HC-SR04 Side Ultrasonic Sensors + HLK-LD2402 24GHz Radar
* **Actuation**: 4x Mecanum Motor H-Bridges + 2x MG90S Pan-Tilt Servos
* **Single-Board Computer & Audio**: Raspberry Pi 3B+ with Arducam IMX519 + 2x INMP441 I2S Mics + MAX98357A I2S 3W Speaker Amp

---

## 1. Raspberry Pi Pico (RP2040 DIP-40) Master Pin Map

```
                          ┌───────[ USB CDC to Pi ]───────┐
             UART0 RX ◄───┤  1 [GP0]             [VBUS] 40├──► 5V (USB)
             UART0 TX ───►┤  2 [GP1]             [VSYS] 39├──◄ 5V IN (Clean Logic BEC)
                   GND ───┤  3 [GND]              [GND] 38├─── GND
              I2C1 SDA ◄─►┤  4 [GP2]         [3V3_EN] 37│
              I2C1 SCL ───►┤  5 [GP3]        [3V3(OUT)] 36├──► 3.3V Sensor Rail (ToFs/IMU)
           Pan PWM 50Hz ───►┤  6 [GP4]             [ADC_V] 35│
          Tilt PWM 50Hz ───►┤  7 [GP5]             [GP28] 34├── Spare
                   GND ───┤  8 [GND]              [GND] 33├─── GND
      Front-Left XSHUT ───►┤  9 [GP6]             [GP27] 32├──◄ Radar OUT (HLK-LD2402)
     Front-Right XSHUT ───►┤ 10 [GP7]             [GP26] 31├──◄ Vbat ADC (200k/100k)
         Motor FL Back ───►┤ 11 [GP8]             [RUN]  30│
          Motor FL Fwd ───►┤ 12 [GP9]             [GP22] 29├──◄ Right US Echo (1k/2k div)
                   GND ───┤ 13 [GND]              [GND] 28├─── GND
         Motor RL Back ───►┤ 14 [GP10]            [GP21] 27├──► Right US Trig
          Motor RL Fwd ───►┤ 15 [GP11]            [GP20] 26├──◄ Left US Echo (1k/2k div)
          Motor FR Fwd ───►┤ 16 [GP12]            [GP19] 25├──► Left US Trig
         Motor FR Back ───►┤ 17 [GP13]            [GND] 24├─── GND
                   GND ───┤ 18 [GND]              [GP18] 23├──► Pan-Tilt ToF XSHUT
          Motor RR Fwd ───►┤ 19 [GP14]            [GP17] 22├──► Rear-Right ToF XSHUT
         Motor RR Back ───►┤ 20 [GP15]            [GP16] 21├──► Rear-Left ToF XSHUT
                          └───────────────────────────────┘
```

---

## 2. Power Rail & Ground Architecture

> [!CAUTION]
> **Ground Loop & Brownout Isolation**: Never power servos or high-draw motors from the Pico's 3.3V regulator!
> * **5V Motor / Servo BEC (5V/3A)**: Powers motor driver $V_m / V_{cc}$ and the 2x MG90S servos.
> * **5V Clean Logic BEC (5V/3A)**: Powers Pico `VSYS` (Pin 39), ESP32-C3 SuperMini `5V`, and Raspberry Pi 3B+ GPIO 5V.
> * **Common Ground**: All GND pins across Pico, C3, Pi, motor drivers, sensors, and battery MUST be tied to a single central ground bus bar.

---

## 3. Sensors Wiring

### 3.1 5x VL53L0X Time-of-Flight Sensors

All 5 ToFs share the same **I2C1 bus** (`GP2` SDA, `GP3` SCL) and start at default address `0x29`. The Pico brings each sensor out of shutdown sequentially and assigns individual unique addresses.

> [!IMPORTANT]
> **Magnetometer Address Conflict Avoidance**: The **MMC5603 magnetometer** is hardwired at `0x30`. The 5 ToFs are assigned addresses `0x31` through `0x35`.

| Sensor Location | Physical Chassis Position | I2C Bus | XSHUT Pin (Pico) | Dynamically Assigned Address |
| :--- | :--- | :--- | :--- | :--- |
| **Front-Left ToF** | $x=+80.0\text{ mm}, y=+69.6\text{ mm}, z=94\text{ mm}$ | `GP2` (SDA) / `GP3` (SCL) | **GP6** (Pin 9) | `0x31` |
| **Front-Right ToF**| $x=+80.0\text{ mm}, y=-69.6\text{ mm}, z=94\text{ mm}$ | `GP2` (SDA) / `GP3` (SCL) | **GP7** (Pin 10) | `0x32` |
| **Rear-Left ToF**  | $x=-80.0\text{ mm}, y=+69.6\text{ mm}, z=94\text{ mm}$ ($+135^\circ$) | `GP2` (SDA) / `GP3` (SCL) | **GP16** (Pin 21) | `0x33` |
| **Rear-Right ToF** | $x=-80.0\text{ mm}, y=-69.6\text{ mm}, z=94\text{ mm}$ ($-135^\circ$) | `GP2` (SDA) / `GP3` (SCL) | **GP17** (Pin 22) | `0x34` |
| **Pan-Tilt 5th ToF**| Co-axial with Arducam IMX519 on Pan-Tilt mount | `GP2` (SDA) / `GP3` (SCL) | **GP18** (Pin 23) | `0x35` |

* **Power**: Connect all ToF `VIN` to Pico **3V3(OUT)** (Pin 36), and all `GND` to Pico **GND**.

---

### 3.2 2x Side Ultrasonic Sensors (HC-SR04)

Mounted on the chassis horizontal center line at $y = \pm 51.5\text{ mm}$, $z = 94\text{ mm}$.

```
  5V HC-SR04 ECHO (5V Logic)
              │
             [1kΩ Resistor]
              │
              ├───► Connected to Pico GPIO Input (3.3V safe!)
              │
             [2kΩ Resistor]
              │
             GND
```

| Ultrasonic Sensor | HC-SR04 Pin | Connected To | Voltage Note |
| :--- | :--- | :--- | :--- |
| **Left Sensor** | **VCC** | 5V Clean Bus | 5V Power |
| | **GND** | System Ground | Ground |
| | **TRIG** | **Pico GP19** (Pin 25) | 3.3V drive is accepted by HC-SR04 |
| | **ECHO** | **1kΩ / 2kΩ divider $\to$ Pico GP20** (Pin 26) | Protects Pico from 5V echo pulse |
| **Right Sensor** | **VCC** | 5V Clean Bus | 5V Power |
| | **GND** | System Ground | Ground |
| | **TRIG** | **Pico GP21** (Pin 27) | 3.3V drive is accepted by HC-SR04 |
| | **ECHO** | **1kΩ / 2kΩ divider $\to$ Pico GP22** (Pin 29) | Protects Pico from 5V echo pulse |

---

### 3.3 HLK-LD2402 Radar & Battery Sense

* **Radar (HLK-LD2402)**:
  * `VCC` $\to$ 5V Clean Bus
  * `GND` $\to$ System Ground
  * `OUT` $\to$ **Pico GP27** (Pin 32)
* **Battery Monitor (2S / 3S LiPo)**:
  * Battery (+) $\to$ `200kΩ` resistor $\to$ Junction $\to$ `100kΩ` resistor $\to$ GND
  * Junction $\to$ **Pico GP26 (ADC0)** (Pin 31)

---

## 4. Motors & Pan-Tilt Actuation

### 4.1 4x Mecanum Motor PWM (20 kHz Dual PWM)

| Motor Corner | Function | Pico GP Pin | Pico Physical Pin | Driver Input (TB6612/DRV8833) |
| :--- | :--- | :--- | :--- | :--- |
| **Front-Left (FL)** | Forward PWM | **GP9** | Pin 12 | IN1 |
| | Backward PWM | **GP8** | Pin 11 | IN2 |
| **Rear-Left (RL)** | Forward PWM | **GP11** | Pin 15 | IN1 |
| | Backward PWM | **GP10** | Pin 14 | IN2 |
| **Front-Right (FR)** | Forward PWM | **GP12** | Pin 16 | IN1 |
| | Backward PWM | **GP13** | Pin 17 | IN2 |
| **Rear-Right (RR)** | Forward PWM | **GP14** | Pin 19 | IN1 |
| | Backward PWM | **GP15** | Pin 20 | IN2 |

### 4.2 Pan-Tilt Servos (2x MG90S)

* **Pan Servo**:
  * Orange / Signal $\to$ **Pico GP4** (Pin 6)
  * Red / Power $\to$ **5V Servo BEC**
  * Brown / Ground $\to$ System Ground
* **Tilt Servo**:
  * Orange / Signal $\to$ **Pico GP5** (Pin 7)
  * Red / Power $\to$ **5V Servo BEC**
  * Brown / Ground $\to$ System Ground

---

## 5. ESP32-C3 SuperMini Wireless Bridge

| SuperMini Pin | Connected To | Signal Description |
| :--- | :--- | :--- |
| **5V** | 5V Clean Bus | Power input |
| **GND** | System Ground | Ground reference |
| **GPIO 5** | WS2812 DIN (via 330Ω resistor) | 40x Status LEDs data |
| **GPIO 20 (RX)** | **Pico GP1 (UART0 TX)** (Pin 2) | Telemetry / Command @ 921,600 baud |
| **GPIO 21 (TX)** | **Pico GP0 (UART0 RX)** (Pin 1) | Telemetry / Command @ 921,600 baud |

---

## 6. Raspberry Pi 3B+ Full Duplex I2S Audio & Camera

### 6.1 Audio Wiring: 2x INMP441 Mics + MAX98357A 3W Speaker Amp

Both the microphones and the speaker amp run on the **same I2S bus** in hardware full-duplex mode:

```
Pi 3B+ Pin 12 [GPIO 18 - BCLK] ────┬───► INMP441 #1 SCK
                                  ├───► INMP441 #2 SCK
                                  └───► MAX98357A BCLK

Pi 3B+ Pin 35 [GPIO 19 - LRC]  ────┬───► INMP441 #1 WS
                                  ├───► INMP441 #2 WS
                                  └───► MAX98357A LRC

Pi 3B+ Pin 38 [GPIO 20 - DIN]  ◄───┬─── INMP441 #1 SD (Left Channel: L/R -> GND)
                                  └─── INMP441 #2 SD (Right Channel: L/R -> 3.3V)

Pi 3B+ Pin 40 [GPIO 21 - DOUT] ────────► MAX98357A DIN (Speaker Audio Output)
```

| Component | Component Pin | Pi 3B+ Physical Header Pin | Signal Name |
| :--- | :--- | :--- | :--- |
| **INMP441 #1 (Left Mic)** | **VDD** | **Pin 1** | 3.3V Power |
| | **GND** | **Pin 6** | Ground |
| | **L/R** | **Pin 6** (Tied to GND) | Selects Left Channel |
| | **SCK** | **Pin 12** | GPIO 18 (I2S BCLK) |
| | **WS** | **Pin 35** | GPIO 19 (I2S LRC / Word Select) |
| | **SD** | **Pin 38** | GPIO 20 (I2S DIN / Rx) |
| **INMP441 #2 (Right Mic)**| **VDD** | **Pin 1** | 3.3V Power |
| | **GND** | **Pin 6** | Ground |
| | **L/R** | **Pin 17** (Tied to 3.3V) | Selects Right Channel |
| | **SCK** | **Pin 12** | GPIO 18 (I2S BCLK) |
| | **WS** | **Pin 35** | GPIO 19 (I2S LRC / Word Select) |
| | **SD** | **Pin 38** | GPIO 20 (I2S DIN / Rx) |
| **MAX98357A Amp** | **VIN** | **Pin 2** | 5V Power (Clean) |
| | **GND** | **Pin 6** | Ground |
| | **BCLK** | **Pin 12** | GPIO 18 (I2S BCLK) |
| | **LRC** | **Pin 35** | GPIO 19 (I2S LRC) |
| | **DIN** | **Pin 40** | GPIO 21 (I2S DOUT / Tx) |
| | **GAIN** | Tie to GND (default 9dB) or 100kΩ to GND (12dB) | Gain control |
| | **SD_MODE**| Leave floating or pull up to 3.3V | Stereo mix to mono |
| | **SPK+ / SPK-** | Connect to 4Ω or 8Ω 3W Speaker | Speaker terminals |

### 6.2 Camera & USB CDC

* **Arducam IMX519**: 15-pin 1mm pitch FPC ribbon cable inserted into Pi 3B+ CSI camera connector (contacts facing HDMI port).
* **RP2040 Telemetry**: MicroUSB cable from Raspberry Pi Pico to any Pi 3B+ USB port (enumerates as `/dev/rover_rp2040` or `/dev/ttyACM0`).

---

## 7. Step-by-Step Connection Checklist

1. [ ] Connect all **Ground wires** to the central ground bus.
2. [ ] Wire the **5V Clean BEC** to Pico `VSYS` (Pin 39), ESP32-C3 `5V`, and MAX98357A `VIN`.
3. [ ] Wire the **5V Motor BEC** to motor driver $V_m$ and Pan-Tilt servo power leads.
4. [ ] Connect Pico `3V3(OUT)` (Pin 36) to MPU6050 `VCC`, MMC5603 `VCC`, and all 5x VL53L0X `VIN`.
5. [ ] Connect I2C SDA (`GP2`) and SCL (`GP3`) to all 5 ToFs, MPU6050, and MMC5603.
6. [ ] Connect each ToF `XSHUT` pin: FL to `GP6`, FR to `GP7`, RL to `GP16`, RR to `GP17`, Pan-Tilt to `GP18`.
7. [ ] Wire the **1kΩ / 2kΩ voltage dividers** on Left Echo (`GP20`) and Right Echo (`GP22`).
8. [ ] Wire the motor PWM outputs (`GP8`–`GP15`) to the H-bridge inputs.
9. [ ] Wire Pan servo signal to `GP4` and Tilt servo signal to `GP5`.
10. [ ] Wire the two INMP441 microphones and MAX98357A amplifier to Pi 3B+ GPIOs 18, 19, 20, 21.
11. [ ] Connect the IMX519 ribbon cable to the CSI port and Pico USB cable to a Pi USB port.
