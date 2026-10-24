# Comprehensive Wiring & Hardware Integration Guide
## 4-Wheel Mecanum Rover & Waveshare ESP32-S3 Remote Control System

---

### Table of Contents
1. [System Overview & Architecture](#1-system-overview--architecture)
2. [Waveshare ESP32-S3 Remote Controller Pinout & Wiring](#2-waveshare-esp32-s3-remote-controller-pinout--wiring)
   - [P1 and P2 Expansion Header Layout](#p1-and-p2-expansion-header-layout)
   - [1.3-Inch ST7789 SPI Display Wiring (Clustered on P2)](#13-inch-st7789-spi-display-wiring-clustered-on-p2)
   - [Analog Joystick Wiring (ADC1 Wi-Fi Safe)](#analog-joystick-wiring-adc1-wi-fi-safe)
   - [Rotary Encoder Wiring](#rotary-encoder-wiring)
   - [Tactile Push Buttons Wiring](#tactile-push-buttons-wiring)
   - [Haptic Vibration Motor Driver](#haptic-vibration-motor-driver)
   - [Onboard Hardwired Peripherals](#onboard-hardwired-peripherals)
3. [Rover ESP32 Pinout & Wiring](#3-rover-esp32-pinout--wiring)
   - [ESP32 to RP2040 UART Link](#esp32-to-rp2040-uart-link)
   - [MPU6050 6-Axis IMU Wiring](#mpu6050-6-axis-imu-wiring)
   - [Magnetometer (QMC5883L / HMC5883L / GY-271) Wiring](#magnetometer-qmc5883l--hmc5883l--gy-271-wiring)
   - [Shared I2C Bus Topology & Address Map](#shared-i2c-bus-topology--address-map)
4. [Power Architecture, Grounds & Brownout Prevention](#4-power-architecture-grounds--brownout-prevention)
5. [Pre-Flight Bench Testing & Verification Checklist](#5-pre-flight-bench-testing--verification-checklist)

---

### 1. System Overview & Architecture

The system consists of two coordinated subsystems communicating over low-latency **ESP-NOW** (bidirectional packet protocol `0xA7`):

1. **Handheld Remote Controller**:
   - Board: Waveshare ESP32-S3-Touch-LCD-2 (ESP32-S3R8, 8MB Octal PSRAM, 16MB Flash).
   - Display: 1.3-inch SPI ST7789 TFT (240x240 resolution).
   - Controls: Analog thumbstick (ADC1 channels), 360° Rotary Encoder with push-button, 2 auxiliary tactical buttons (Deadman trigger & Emergency Stop).
   - Air Remote Capability: Built-in 6-axis IMU (QMI8658) provides tilt-gesture driving.
   - Haptics: Discrete LEDC PWM vibration motor engine.

2. **Mecanum Rover Core**:
   - Primary Communications & Navigation: ESP32 DevKit running FreeRTOS/Arduino.
   - Motor & Kinematics Coprocessor: Raspberry Pi RP2040 running CircuitPython (`code.py`) driving 4 H-Bridges at 20kHz silent PWM.
   - Sensor Fusion: MPU6050 6-Axis Gyro/Accelerometer + QMC5883L/HMC5883L Magnetometer on I2C bus (GPIO 21 SDA / GPIO 22 SCL). Provides tilt-compensated magnetic heading, closed-loop drift-free Heading Lock, and absolute Field-Oriented driving.

```
+---------------------------------------------------------------------------------------+
|                               HANDHELD S3 REMOTE CONTROLLER                          |
|                                                                                       |
|  [1.3" ST7789 Display]  <--- SPI (MOSI:11, SCLK:12, DC:13, RST:14, CS:15, BL:9)       |
|  [Analog Joystick]      ---> ADC1 (VRx: IO2, VRy: IO4, SW: IO6)                       |
|  [Rotary Encoder]       ---> GPIO (CLK: IO16, DT: IO17, SW: IO18)                     |
|  [Tactile Buttons]      ---> GPIO (Btn1 Deadman: IO7, Btn2 E-Stop: IO8)               |
|  [Haptic Motor FET]     <--- LEDC PWM (IO21)                                          |
|  [Onboard QMI8658 IMU]  <--> I2C (SCL: IO47, SDA: IO48)                               |
+---------------------------------------------------------------------------------------+
                                        ▲
                                        │  Bidirectional ESP-NOW (2.4GHz, 40Hz)
                                        ▼
+---------------------------------------------------------------------------------------+
|                                    MECANUM ROVER                                      |
|                                                                                       |
|  ESP32 Main Controller:                                                               |
|    - MPU6050 6-Axis IMU         <--> I2C Bus (SDA: IO21, SCL: IO22, Addr: 0x68)      |
|    - Magnetometer (QMC/HMC)     <--> I2C Bus (SDA: IO21, SCL: IO22, Addr: 0x0D/0x1E)  |
|    - UART2 Serial Link          <--> TX: IO17 -> RP2040 GP1 | RX: IO16 <- RP2040 GP0 |
|                                                                                       |
|  RP2040 Motor Coprocessor:                                                            |
|    - Front-Left Motor  <--- PWM (GP9 Fwd, GP8 Bck)                                    |
|    - Front-Right Motor <--- PWM (GP12 Fwd, GP13 Bck)                                  |
|    - Rear-Left Motor   <--- PWM (GP11 Fwd, GP10 Bck)                                  |
|    - Rear-Right Motor  <--- PWM (GP14 Fwd, GP15 Bck)                                  |
+---------------------------------------------------------------------------------------+
```

---

### 2. Waveshare ESP32-S3 Remote Controller Pinout & Wiring

The Waveshare ESP32-S3 board features two 14-pin dual headers: **P1** (Left) and **P2** (Right).

#### P1 and P2 Expansion Header Layout

```
         +--------------------------------------------------------+
         |                 WAVESHARE ESP32-S3 PCB                 |
         |                                                        |
   P1    |                                                        |    P2
+--------+                                                        +--------+
| 1: IO2 (ADC1_CH1)  - Joy VRx     |     3V3        - VCC 3.3V  : 1 | Display VCC
| 2: IO4 (ADC1_CH3)  - Joy VRy     |     GND        - Ground    : 2 | Display GND
| 3: IO6 (ADC1_CH5)  - Joy SW      |     IO43(TXD0) - UART TX   : 3 |
| 4: IO16            - Enc CLK     |     IO44(RXD0) - UART RX   : 4 |
| 5: IO17            - Enc DT      |     IO47       - IMU SCL   : 5 | Onboard IMU
| 6: IO18            - Enc SW      |     IO48       - IMU SDA   : 6 | Onboard IMU
| 7: IO21            - Haptic PWM  |     IO15       - LCD CS    : 7 | Display CS
| 8: IO8 (ADC1_CH7)  - Btn2 E-Stop |     IO13       - LCD DC    : 8 | Display DC
| 9: IO7 (ADC1_CH6)  - Btn1 Trigger|     IO11       - LCD MOSI  : 9 | Display SDA
| 10:IO10            - Spare       |     IO12       - LCD SCLK  : 10| Display SCL
| 11:IO20            - Spare       |     IO14       - LCD RST   : 11| Display RES
| 12:IO19            - Spare       |     IO9        - LCD BL    : 12| Display BLK
| 13:GND             - Common GND  |     GND        - Ground    : 13|
| 14:5V              - 5V Rail     |     VBAT       - Battery + : 14|
+----------------------------------+--------------------------------+------+
```

---

#### 1.3-Inch ST7789 SPI Display Wiring (Clustered on P2)

The 1.3-inch ST7789 display (240x240, 7 or 8 pin module) wires **entirely to header P2** in a single consolidated block:

| 1.3" ST7789 Pin | Wire Label | Waveshare S3 Connection | Header Location | Description |
|:---|:---|:---|:---|:---|
| **VCC** | Power | **3V3** | **P2 Pin 1** | 3.3V Logic & Backlight Power |
| **GND** | Ground | **GND** | **P2 Pin 2** | Power Ground |
| **SCL / SCK** | Clock | **GPIO 12** | **P2 Pin 10** | SPI Serial Clock |
| **SDA / MOSI**| Data In | **GPIO 11** | **P2 Pin 9** | SPI Master-Out-Slave-In |
| **RES / RST** | Reset | **GPIO 14** | **P2 Pin 11** | Hardware Display Reset |
| **DC** | Data/Cmd | **GPIO 13** | **P2 Pin 8** | D/C Command Selection |
| **CS** | Chip Sel | **GPIO 15** | **P2 Pin 7** | SPI Chip Select (Active LOW) |
| **BLK / BL** | Backlight| **GPIO 9** | **P2 Pin 12** | Backlight PWM Brightness Control |

> **Note on Backlight**: If your ST7789 module has no `BLK` pin or it is internally tied HIGH, you can leave GPIO 9 unconnected. If present, the firmware automatically provides PWM brightness control on GPIO 9.

---

#### Analog Joystick Wiring (ADC1 Wi-Fi Safe)

> **CRITICAL ESP32-S3 HARDWARE CONSTRAINT**:
> Never connect analog inputs to **ADC2** when Wi-Fi / ESP-NOW is active. ADC2 is shared with the Wi-Fi SAR ADC controller and will return `0` or corrupted noise.
> We strictly route joystick analog potentiometers to **ADC1**:
> - VRx: **GPIO 2** (ADC1_CH1)
> - VRy: **GPIO 4** (ADC1_CH3)

| Joystick Module Pin | Waveshare S3 Connection | Header Location | Notes |
|:---|:---|:---|:---|
| **VCC** | **3V3** (or 5V) | **P2 Pin 1** (or P1 Pin 14) | Use 3.3V for 0-3.3V ADC matching |
| **GND** | **GND** | **P1 Pin 13** | Common Ground |
| **VRx** (X-Axis) | **GPIO 2** | **P1 Pin 1 (ADC1_CH1)** | Full 12-bit analog input (0-4095) |
| **VRy** (Y-Axis) | **GPIO 4** | **P1 Pin 2 (ADC1_CH3)** | Full 12-bit analog input (0-4095) |
| **SW** (Push Switch) | **GPIO 6** | **P1 Pin 3** | Active LOW (Firmware uses internal pull-up) |

---

#### Rotary Encoder Wiring

The rotary encoder allows scrolling through settings menus and fine-tuning speed limits.

| Encoder Pin | Waveshare S3 Connection | Header Location | Notes |
|:---|:---|:---|:---|
| **+ / VCC** | **3V3** | **P2 Pin 1** | Logic High supply |
| **GND** | **GND** | **P1 Pin 13** | Common Ground |
| **CLK (Phase A)** | **GPIO 16** | **P1 Pin 4** | Hardware ISR quadrature channel |
| **DT (Phase B)** | **GPIO 17** | **P1 Pin 5** | Direction decode channel |
| **SW (Push Switch)** | **GPIO 18** | **P1 Pin 6** | Menu Select (Active LOW, internal pull-up) |

---

#### Tactile Push Buttons Wiring

Two momentary push buttons wired directly to ground (no external pull-up resistors needed; firmware configures internal pull-ups):

| Button Function | Pin on Switch | Waveshare S3 Connection | Header Location | Logic Behavior |
|:---|:---|:---|:---|:---|
| **Button 1 (Deadman / Turbo)** | Pin A | **GPIO 7** | **P1 Pin 9** | Press to engage Air Tilt / Hold for Turbo |
| | Pin B | **GND** | **P1 Pin 13** | Ground return |
| **Button 2 (Emergency Stop)** | Pin A | **GPIO 8** | **P1 Pin 8** | Immediate stop command broadcast |
| | Pin B | **GND** | **P1 Pin 13** | Ground return |

---

#### Haptic Vibration Motor Driver

The ESP32-S3 GPIO outputs 3.3V at max 40mA, which is **not** sufficient to drive a DC coin vibration motor directly. Use an NPN transistor (2N2222 / S8050) or N-channel MOSFET (2N7000 / AO3400):

```
       5V (P1 Pin 14) or 3V3 (P2 Pin 1)
              │
              ├───[ + Motor - ]───┐
              │     ▲       │     │
              │     │ 1N4148│     │
              │     └───┤◀──┘     │
              │   (Flyback Diode) │
              │                   │
GPIO 21 ──────[ 1kΩ ]───┤ B (Base)   Collector
(P1 Pin 7)              │ 2N2222 NPN
                        │ E (Emitter)
                        └───┬─────
                            │
                           GND (P1 Pin 13)
```

| Component | Connected To | Header Location |
|:---|:---|:---|
| **Transistor Base** (via 1k resistor) | **GPIO 21** | **P1 Pin 7** |
| **Transistor Emitter** | **GND** | **P1 Pin 13** |
| **Motor Positive (+)** | **5V** or **3V3** | **P1 Pin 14** or **P2 Pin 1** |
| **Motor Negative (-)** | **Transistor Collector** | (Breadboard / Protoboard) |
| **Flyback Diode (1N4148)** | Across Motor terminals | Cathode to 5V/3V3, Anode to Collector |

---

#### Onboard Hardwired Peripherals

These are connected directly on the Waveshare PCB traces:
- **QMI8658 6-Axis IMU**:
  * I2C Clock: **GPIO 47**
  * I2C Data: **GPIO 48**
  * Interrupt 1: **GPIO 3**
  * I2C Address: **0x6B**
- **Battery Sense Voltage Divider**:
  * Voltage divider: 200kΩ (high side to VBAT) / 100kΩ (low side to GND).
  * Sense pin: **GPIO 5** (ADC1_CH4).
  * Multiplier formula: `Vbat = Vpin * (200k + 100k) / 100k = Vpin * 3.0`.

---

### 3. Rover Pico (RP2040 DIP-40), ESP32-C3 SuperMini & Pi 3B+ Wiring

The onboard rover architecture features a high-performance distributed processing topology:
- **Raspberry Pi Pico (RP2040 DIP-40):** Primary hard real-time vehicle controller. Manages 4-wheel mecanum kinematics, 20kHz silent PWM motor drives, 5x VL53L0X ToF sensors (`0x31..0x35`), 2x Lateral Ultrasonic sensors, MPU6050 (`0x68`), MMC5603 (`0x30`), Pan/Tilt MG90S gimbal servos (`GP4/GP5`), and hardware-level reactive crash protection. Communicates with Pi 3B+ via primary USB CDC Serial (`/dev/ttyACM0`).
- **ESP32-C3 SuperMini:** Dedicated 2.4GHz wireless bridge for ESP-NOW (S3 Air Remote 40Hz) and Wi-Fi UDP fallback. Drives 40x WS2812 RGB LED strip/matrix on `GPIO 5`. Bridges to RP2040 via UART0 (`GP0/GP1` <-> `GPIO 20/21` @ 921,600 baud).
- **Raspberry Pi 3B+:** Companion computer running Linux/ROS 2, Arducam IMX519 camera, 2x INMP441 stereo I2S audio capture, MAX98357A I2S audio playback, and connects to Xiaozhi Voice Hub at `ws://192.168.0.111/ws/xiaozhi`.

```
                                  +-----------------------+
                                  |   RP2040 PICO DIP-40  |
                                  |                       |
C3 SuperMini GPIO 20 (RX) ◀───────┤ GP0 (UART0 TX 921.6k) |
C3 SuperMini GPIO 21 (TX) ────────┤ GP1 (UART0 RX 921.6k) |
                                  |                       |
MPU6050 / MMC5603 / 5x ToF SDA ───┤ GP2 (I2C1 SDA)        |
MPU6050 / MMC5603 / 5x ToF SCL ───┤ GP3 (I2C1 SCL)        |
                                  |                       |
Gimbal Pan Servo (MG90S) ◀────────┤ GP4 (PWM2 A)          |
Gimbal Tilt Servo (MG90S) ◀───────┤ GP5 (PWM2 B)          |
                                  |                       |
VL53L0X FL XSHUT ◀────────────────┤ GP6                   |
VL53L0X FR XSHUT ◀────────────────┤ GP7                   |
VL53L0X RL XSHUT ◀────────────────┤ GP16                  |
VL53L0X RR XSHUT ◀────────────────┤ GP17                  |
VL53L0X PT XSHUT ◀────────────────┤ GP18                  |
                                  |                       |
Motor FL PWM (IN1/IN2) ◀──────────┤ GP8 / GP9             |
Motor FR PWM (IN1/IN2) ◀──────────┤ GP10 / GP11           |
Motor RL PWM (IN1/IN2) ◀──────────┤ GP12 / GP13           |
Motor RR PWM (IN1/IN2) ◀──────────┤ GP14 / GP15           |
                                  |                       |
Ultrasonic Left TRIG ◀────────────┤ GP19                  |
Ultrasonic Left ECHO ─────────────┤ GP20 (via 1k/2k div)  |
Ultrasonic Right TRIG ◀───────────┤ GP21                  |
Ultrasonic Right ECHO ────────────┤ GP22 (via 1k/2k div)  |
                                  |                       |
Battery Voltage Monitor ──────────┤ GP26 / ADC0 (200k/100k)|
HLK-LD2402 Radar OUT ─────────────┤ GP27                  |
                                  |                       |
5V Buck Regulator Rail ───────────┤ VSYS (Pin 39)         |
3.3V Logic Rail Out ──────────────┤ 3V3 (Pin 36)          |
Common Ground ────────────────────┤ GND (Pins 3,8,13,etc) |
                                  |                       |
USB Micro-B ◀═════════════════════╡ USB CDC Serial to Pi  |
                                  +-----------------------+
```

---

#### RP2040 DIP-40 Pin Assignment Table

| Pin # | Pico Label | Target Peripheral / Signal | Function / Protocol | Notes |
|:---|:---|:---|:---|:---|
| **Pin 1** | **GP0** | ESP32-C3 `GPIO 20` (RX) | UART0 TX (921,600 8N1) | Pico Telemetry -> C3 |
| **Pin 2** | **GP1** | ESP32-C3 `GPIO 21` (TX) | UART0 RX (921,600 8N1) | C3 Commands -> Pico |
| **Pin 4** | **GP2** | MPU6050, MMC5603, 5x VL53L0X | I2C1 SDA (400kHz) | Shared sensor data line |
| **Pin 5** | **GP3** | MPU6050, MMC5603, 5x VL53L0X | I2C1 SCL (400kHz) | Shared sensor clock line |
| **Pin 6** | **GP4** | Pan Servo (MG90S) | 50Hz PWM (1000..2000 µs) | Gimbal Pan |
| **Pin 7** | **GP5** | Tilt Servo (MG90S) | 50Hz PWM (1000..2000 µs) | Gimbal Tilt |
| **Pin 9** | **GP6** | VL53L0X #1 XSHUT (FL) | Digital Output (3.3V) | Address -> `0x31` |
| **Pin 10** | **GP7** | VL53L0X #2 XSHUT (FR) | Digital Output (3.3V) | Address -> `0x32` |
| **Pin 11** | **GP8** | Motor FL IN1 | 20kHz PWM | Forward H-Bridge |
| **Pin 12** | **GP9** | Motor FL IN2 | 20kHz PWM | Reverse H-Bridge |
| **Pin 14** | **GP10** | Motor FR IN1 | 20kHz PWM | Forward H-Bridge |
| **Pin 15** | **GP11** | Motor FR IN2 | 20kHz PWM | Reverse H-Bridge |
| **Pin 16** | **GP12** | Motor RL IN1 | 20kHz PWM | Forward H-Bridge |
| **Pin 17** | **GP13** | Motor RL IN2 | 20kHz PWM | Reverse H-Bridge |
| **Pin 19** | **GP14** | Motor RR IN1 | 20kHz PWM | Forward H-Bridge |
| **Pin 20** | **GP15** | Motor RR IN2 | 20kHz PWM | Reverse H-Bridge |
| **Pin 21** | **GP16** | VL53L0X #3 XSHUT (RL) | Digital Output (3.3V) | Address -> `0x33` |
| **Pin 22** | **GP17** | VL53L0X #4 XSHUT (RR) | Digital Output (3.3V) | Address -> `0x34` |
| **Pin 24** | **GP18** | VL53L0X #5 XSHUT (PT) | Digital Output (3.3V) | Address -> `0x35` |
| **Pin 25** | **GP19** | Left Ultrasonic TRIG | 10 µs Digital Pulse | Trigger Left US |
| **Pin 26** | **GP20** | Left Ultrasonic ECHO | Input via 1k/2k Divider | Protected from 5V echo |
| **Pin 27** | **GP21** | Right Ultrasonic TRIG | 10 µs Digital Pulse | Trigger Right US |
| **Pin 29** | **GP22** | Right Ultrasonic ECHO | Input via 1k/2k Divider | Protected from 5V echo |
| **Pin 31** | **GP26** | Battery ADC Sense | Analog 0..3.3V | 200k/100k divider ($V_{\text{bat}} = V_{\text{ADC}} \times 3.0$) |
| **Pin 32** | **GP27** | HLK-LD2402 Radar OUT | Digital Input (active HIGH) | 24GHz human detection |
| **Pin 36** | **3V3** | I2C Sensors & Logic VCC | 3.3V Clean Rail | Powers 5x ToF, IMU, Mag |
| **Pin 39** | **VSYS** | 5V 5A Buck Regulator Rail | 5.0V DC Input | Powers Pico onboard SMPS |
| **USB** | **Micro-B**| Raspberry Pi 3B+ USB Port | USB CDC 12Mbps | `/dev/ttyACM0` primary link |

---

#### Raspberry Pi 3B+ Audio & Xiaozhi Wiring

| Peripheral | Board Pin | Pi 3B+ Header | Notes |
|:---|:---|:---|:---|
| **INMP441 Left Mic** | SCK / WS / SD | GPIO 18 (Pin 12) / GPIO 19 (Pin 35) / GPIO 20 (Pin 38) | L/R tied to GND (Ch 0) |
| **INMP441 Right Mic**| SCK / WS / SD | Shared with Left Mic | L/R tied to 3.3V (Ch 1) |
| **MAX98357A Amp** | BCLK / LRC / DIN | GPIO 18 (Pin 12) / GPIO 19 (Pin 35) / GPIO 21 (Pin 40) | 5V power, 3W speaker |
| **Arducam IMX519** | 15-pin Ribbon | Dedicated CSI Port | Autofocus 16MP Camera |

---

### 4. Power Architecture, Dividers & Autonomous Navigation Plan

1. **Power Distribution System:**
   - **Battery**: 2S LiPo (7.4V nominal) or 3S LiPo (11.1V nominal) with 10A fuse and SPST master toggle switch.
   - **Main 5V 5A Buck Converter**: Powers Raspberry Pi 3B+ (Pins 2 & 4), RP2040 VSYS (Pin 39), ESP32-C3 5V (VIN), 2x MG90S Servos, 2x HC-SR04P Ultrasonics (5V VCC), and MAX98357A Amp (5V VIN).
   - **Motor Power**: High-current battery power routed directly to dual L298N/TB6612 motor driver power inputs.
   - **Common Star Ground**: All ground lines join at a single central copper bus terminal to prevent ground loops.

2. **Echo Pin Voltage Dividers:**
   - Ultrasonic ECHO pins (5V) connect to RP2040 `GP20` and `GP22` via a 1.0kΩ / 2.0kΩ resistor divider ($V_{\text{out}} = 5\text{V} \times 2 / 3 = 3.33\text{V}$).

3. **Autonomous Navigation Architecture Plan:**
   - **Layer 1: Hard Real-Time Reactive Crash Protection (RP2040 Firmware, 50Hz):**
     - Forward Emergency Brake: < 180mm (FL, FR, PT ToF) -> clamps forward velocity to 0.
     - Rear Emergency Brake: < 180mm (RL, RR ToF) -> clamps reverse velocity to 0.
     - Lateral Strafe Stops: < 140mm (Left/Right US) -> clamps lateral strafe velocity to 0.
   - **Layer 2: Real-Time Polar Obstacle Histogram (Web Telemetry Server, 20Hz):**
     - 12-sector polar histogram decaying at 0.96/tick, raycast from 5 ToFs + 2 Ultrasonics + camera depth.
   - **Layer 3: ROS 2 / Nav2 Full SLAM & Global Path Planning (Host Server `192.168.0.111`):**
     - Virtual LIDAR `/scan` generated by `tof_laserscan_publisher.py` projecting all 5 ToFs and 2 Ultrasonics into LaserScan ranges.
     - Static TF tree with chassis dimensions ($200\text{mm} \times 155\text{mm}$, wheelbase $170\text{mm}$, track $138\text{mm}$, wheel radius $33.5\text{mm}$, sensor height $94\text{mm}$).
     - Nav2 Smac/DWB costmaps and collision-free path planning.
   - **Layer 4: Xiaozhi Voice Autonomy & Follower (Pi 3B+ -> Host):**
     - OpenWakeWord triggers on "rover".
     - 2-mic GCC-PHAT computes speaker azimuth (-90° to +90°).
     - `voice_follower_node.py` FSM: IDLE_LISTEN -> COMPUTE_BEARING -> ROTATE_TO_SPEAKER -> RADAR_ACQUIRE -> APPROACH_HUMAN (stops smoothly at 1.0m) -> ARRIVED_HOLD.
     - Full natural conversational control via `ws://192.168.0.111/ws/xiaozhi`.

---

### 5. Pre-Flight Bench Testing & Verification Checklist

- [ ] **Step 1: Check Continuity & Pin Polarity**:
  Verify 3.3V and GND are not shorted before applying battery or USB power.
- [ ] **Step 2: Flash Rover Firmware**:
  Upload `C:\Users\dell\Desktop\rover\rover esp\rover\rover.ino`.
  Open Serial Monitor at 115200 baud. Check for output:
  `[IMU] MPU6050 ready.`
  `[MAG] Magnetometer ready: QMC5883L` (or `HMC5883L`).
- [ ] **Step 3: Flash Remote Firmware**:
  Upload `C:\Users\dell\Desktop\rover\s3_remote\s3_remote.ino` (or open `s3 remote\s3 remote.ino`).
  Verify ST7789 display lights up with the dark HUD theme, reticle circle, battery gauge, and mode badge.
- [ ] **Step 4: Check Link Acquisition**:
  Turn on both Rover and Remote. Within 500ms, the Remote status badge changes from `OFFLINE` (red) to `LINK OK` (green) with a haptic double-click.
- [ ] **Step 5: Test Joystick & Crosshair**:
  Move joystick. Observe the cyan dot inside the reticle moving smoothly.
- [ ] **Step 6: Test Air Remote Tilt Mode**:
  Click the Rotary Encoder knob to open the settings menu. Change `Control Input` from `Joy` to `AirTilt`. Press and hold Button 1 (GPIO 7). Tilt the remote forward/backward and side to side; verify Mecanum wheels rotate accordingly. Release Button 1 to confirm instant failsafe stop.
- [ ] **Step 7: Test Heading Lock & Field-Oriented Mode**:
  Switch mode to `Heading Lock` or `Field-Oriented`. Rotate the rover by hand; verify heading telemetry updates on the remote HUD (`HD: xxx deg`) and that the rover corrects its heading.
