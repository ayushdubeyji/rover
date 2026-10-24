# Comprehensive Hardware & Wiring Guide: Mecanum Rover & S3 Air Remote

This guide provides complete, pin-by-pin wiring instructions and schematics for both ends of the system:
1. **Waveshare ESP32-S3 Remote Controller** (1.3" ST7789 Display, Analog Joystick, Rotary Encoder, Buttons, Haptics, and Onboard QMI8658 IMU).
2. **Rover Generic ESP32** (MPU6050 6-Axis IMU, QMC5883L/HMC5883L Magnetometer Compass, and RP2040 Motor Controller UART).

---

## Part 1: Waveshare ESP32-S3-Touch-LCD-2 Remote Controller

### Board Overview & Header Layout
The original fried 2.0-inch capacitive display has been removed. The remote uses the two 14-pin 2.54mm pitch breakout headers (**P1** and **P2**) located on the board.

```
       +--------------------------------------------------------+
       |             Waveshare ESP32-S3-Touch-LCD-2             |
       |                   (Display Removed)                    |
       |                                                        |
       |   P1 (14-Pin Header)              P2 (14-Pin Header)   |
       |  --------------------            --------------------  |
       |  Pin  1: IO2   (ADC1_CH1)        Pin  1: 3V3           |
       |  Pin  2: IO4   (ADC1_CH3)        Pin  2: GND           |
       |  Pin  3: IO6   (ADC1_CH5)        Pin  3: IO43 (TXD0)   |
       |  Pin  4: IO16  (ADC2_CH5)        Pin  4: IO44 (RXD0)   |
       |  Pin  5: IO17  (ADC2_CH6)        Pin  5: IO47 (IMU SCL)|
       |  Pin  6: IO18  (ADC2_CH7)        Pin  6: IO48 (IMU SDA)|
       |  Pin  7: IO21                    Pin  7: IO15          |
       |  Pin  8: IO8   (ADC1_CH7)        Pin  8: IO13          |
       |  Pin  9: IO7   (ADC1_CH6)        Pin  9: IO11          |
       |  Pin 10: IO10  (ADC1_CH9)        Pin 10: IO12          |
       |  Pin 11: IO20  (USB D+)          Pin 11: IO14          |
       |  Pin 12: IO19  (USB D-)          Pin 12: IO9  (ADC1_CH8)|
       |  Pin 13: GND                     Pin 13: GND           |
       |  Pin 14: 5V                      Pin 14: VBAT          |
       +--------------------------------------------------------+
```

---

### Component Wiring Table (S3 Remote)

#### 1. 1.3-inch SPI TFT Display (ST7789 240×240)
All display signals are grouped on **Header P2** for clean, short ribbon-cable routing:

| Display Pin Label | Target Header & Pin | ESP32-S3 GPIO | Function / Notes |
| :--- | :--- | :--- | :--- |
| **GND** | **P2 Pin 2** | **GND** | Ground |
| **VCC** | **P2 Pin 1** | **3.3V** | Power (3.3V) |
| **SCL / SCK** | **P2 Pin 10** | **GPIO 12** | SPI Clock |
| **SDA / MOSI** | **P2 Pin 9** | **GPIO 11** | SPI Data |
| **RES / RST** | **P2 Pin 11** | **GPIO 14** | Display Reset (active LOW) |
| **DC** | **P2 Pin 8** | **GPIO 13** | Data / Command Select |
| **BLK / BL** | **P2 Pin 12** | **GPIO 9** | Backlight brightness (PWM) |
| *(CS Pin)* | *None* | *None* | **Tied to GND internally on 7-pin modules** (GPIO 15 is free) |

> [!NOTE]
> Standard 1.3" ST7789 7-pin breakout boards have their CS line tied directly to GND on the module PCB, so the display is permanently chip-selected. The firmware is configured with `LCD_CS_PIN = -1`, so no CS connection is needed. P2 Pin 7 (GPIO 15) remains completely free!

---

#### 2. Analog 2-Axis Joystick + Switch
> [!IMPORTANT]
> **ADC1 Wi-Fi Immunity Rule:**
> On the ESP32-S3, **ADC2 is shared with the Wi-Fi / ESP-NOW radio**. Reading ADC2 channels during transmission causes brownouts and noisy jitter. Joystick axes are strictly mapped to **ADC1** pins on Header P1.

| Joystick Pin | Target Header & Pin | ESP32-S3 GPIO | Function / Notes |
| :--- | :--- | :--- | :--- |
| **VCC** | **P2 Pin 1** | **3.3V** | Analog reference supply |
| **GND** | **P1 Pin 13** | **GND** | Analog ground |
| **VRx (X-Axis)** | **P1 Pin 1** | **GPIO 2** | ADC1_CH1 (Left / Right strafe) |
| **VRy (Y-Axis)** | **P1 Pin 2** | **GPIO 4** | ADC1_CH3 (Forward / Reverse) |
| **SW (Button)** | **P1 Pin 3** | **GPIO 6** | Digital IN (Deadman switch / Turbo) |

---

#### 3. Rotary Encoder (Menu Scroll & Detent Controls)
Used for 360° flick spins, menu navigation, and parameter adjustments:

| Encoder Pin | Target Header & Pin | ESP32-S3 GPIO | Function / Notes |
| :--- | :--- | :--- | :--- |
| **CLK / A** | **P1 Pin 4** | **GPIO 16** | Quadrature Channel A (Interrupt on CHANGE) |
| **DT / B** | **P1 Pin 5** | **GPIO 17** | Quadrature Channel B |
| **SW (Button)** | **P1 Pin 6** | **GPIO 18** | Push-button (Menu Select / Enter) |
| **+ / VCC** | **P2 Pin 1** | **3.3V** | Pull-up supply |
| **GND** | **P1 Pin 13** | **GND** | Ground |

---

#### 4. External Push Buttons (To Ground)
Tactile switches configured with ESP32-S3 internal pull-ups (`INPUT_PULLUP`):

| Button | Terminal 1 | Terminal 2 | ESP32-S3 GPIO | Function |
| :--- | :--- | :--- | :--- | :--- |
| **Button 1 (Trigger)** | **P1 Pin 9** | **P1 Pin 13 (GND)** | **GPIO 7** | Deadman safety switch (Air Remote) / Mode Toggle |
| **Button 2 (E-Stop)** | **P1 Pin 8** | **P1 Pin 13 (GND)** | **GPIO 8** | Immediate Emergency Stop / Zero Heading |

---

#### 5. ERM / LRA Haptic Vibration Motor
Connect using an NPN transistor (e.g., 2N2222, S8050) or N-channel MOSFET (e.g., 2N7002, AO3400) to protect the GPIO from inductive flyback:

```
                  +3.3V
                    |
                  [ + ] Haptic Motor
                  [ - ]
                    |--------+
                    |        |
                   ===     [1N4148 Diode: Cathode to +3.3V, Anode to Drain]
              Gate | |       |
  GPIO 21 ---[ 1k ]| |       |
  (P1 Pin 7)       | |-------+
                  ===
                   | Source
                  GND (P1 Pin 13)
```

| Signal | Target Header & Pin | ESP32-S3 GPIO | Notes |
| :--- | :--- | :--- | :--- |
| **Gate / Base** | **P1 Pin 7** | **GPIO 21** | 12 kHz LEDC PWM output |
| **Power (+)** | **P2 Pin 1** | **3.3V** | Motor positive terminal |
| **Ground (-)** | **P1 Pin 13** | **GND** | Transistor emitter/source ground |

---

#### 6. Onboard Peripherals (Zero Extra Wiring Needed)
* **QMI8658C 6-Axis IMU:** Internally wired to `GPIO 47` (SCL) and `GPIO 48` (SDA) with interrupt on `GPIO 3`. I2C Address = `0x6B`.
* **Battery ADC Monitor:** Internally wired to `GPIO 5` through a 200k/100k voltage divider to `VBAT`. Formula: $V_{\text{bat}} = V_{\text{ADC}} \times 3.0$.

---

## Part 2: Raspberry Pi Pico (RP2040 DIP-40) + ESP32-C3 SuperMini Controller

### Hardware Architecture Overview
The onboard rover brain consists of a distributed real-time coprocessor architecture:
1. **Raspberry Pi Pico (RP2040 DIP-40):** Primary hard real-time vehicle controller running C++ firmware. Directly manages 4-wheel mecanum kinematics, 20kHz silent PWM motor drives, 5x VL53L0X Time-of-Flight sensors (sequential XSHUT address assignment `0x31..0x35`), 2x Lateral Ultrasonic sensors, MPU6050 IMU (`0x68`), MMC5603 Magnetometer (`0x30`), Pan/Tilt MG90S gimbal servos, and hardware crash protection. Communicates with Pi 3B+ via primary USB CDC Serial (`/dev/ttyACM0`).
2. **ESP32-C3 SuperMini:** Dedicated wireless bridge handling ESP-NOW (S3 Air Remote 40Hz) and Wi-Fi UDP fallback. Drives 40x WS2812 addressable RGB matrix/strip on `GPIO 8`. Bridges to RP2040 via high-speed UART0 (`GP0/GP1` <-> `GPIO 20/21`).
3. **Raspberry Pi 3B+ (Companion Computer):** Runs Linux/ROS 2, Arducam IMX519 camera, 2x INMP441 stereo I2S audio capture, MAX98357A I2S audio playback, and connects to Xiaozhi Voice Hub at `ws://192.168.0.111/ws/xiaozhi`.

---

### RP2040 DIP-40 Complete Pinout & Wiring Table

| Pin # | Pico Net / Label | Connected Peripheral / Signal | Protocol / Voltage | Notes |
| :--- | :--- | :--- | :--- | :--- |
| **Pin 1** | **GP0** (UART0 TX) | ESP32-C3 `GPIO 20` (RX) | UART (3.3V, 921,600 8N1) | Pico Telemetry -> C3 Bridge |
| **Pin 2** | **GP1** (UART0 RX) | ESP32-C3 `GPIO 21` (TX) | UART (3.3V, 921,600 8N1) | C3 Commands -> Pico Controller |
| **Pin 3** | **GND** | System Ground Rail | 0V Reference | Common Star Ground |
| **Pin 4** | **GP2** (I2C1 SDA) | MPU6050, MMC5603, 5x VL53L0X | I2C (3.3V, 400kHz Fast Mode) | Shared sensor data line |
| **Pin 5** | **GP3** (I2C1 SCL) | MPU6050, MMC5603, 5x VL53L0X | I2C (3.3V, 400kHz Fast Mode) | Shared sensor clock line |
| **Pin 6** | **GP4** (PWM2 A) | Gimbal Pan Servo (MG90S) | 50Hz PWM (1000..2000 µs) | 3.3V signal, servo power on 5V |
| **Pin 7** | **GP5** (PWM2 B) | Gimbal Tilt Servo (MG90S) | 50Hz PWM (1000..2000 µs) | 3.3V signal, servo power on 5V |
| **Pin 8** | **GND** | System Ground Rail | 0V Reference | Common Star Ground |
| **Pin 9** | **GP6** (GPIO) | VL53L0X #1 XSHUT (FL - Front Left) | Digital Output (3.3V active HIGH) | Dynamic address assignment `0x31` |
| **Pin 10** | **GP7** (GPIO) | VL53L0X #2 XSHUT (FR - Front Right)| Digital Output (3.3V active HIGH) | Dynamic address assignment `0x32` |
| **Pin 11** | **GP8** (PWM4 A) | Motor Front-Left IN1 | 20kHz PWM (3.3V logic) | Silent H-Bridge drive |
| **Pin 12** | **GP9** (PWM4 B) | Motor Front-Left IN2 | 20kHz PWM (3.3V logic) | Silent H-Bridge drive |
| **Pin 13** | **GND** | System Ground Rail | 0V Reference | Common Star Ground |
| **Pin 14** | **GP10** (PWM5 A) | Motor Front-Right IN1 | 20kHz PWM (3.3V logic) | Silent H-Bridge drive |
| **Pin 15** | **GP11** (PWM5 B) | Motor Front-Right IN2 | 20kHz PWM (3.3V logic) | Silent H-Bridge drive |
| **Pin 16** | **GP12** (PWM6 A) | Motor Rear-Left IN1 | 20kHz PWM (3.3V logic) | Silent H-Bridge drive |
| **Pin 17** | **GP13** (PWM6 B) | Motor Rear-Left IN2 | 20kHz PWM (3.3V logic) | Silent H-Bridge drive |
| **Pin 18** | **GND** | System Ground Rail | 0V Reference | Common Star Ground |
| **Pin 19** | **GP14** (PWM7 A) | Motor Rear-Right IN1 | 20kHz PWM (3.3V logic) | Silent H-Bridge drive |
| **Pin 20** | **GP15** (PWM7 B) | Motor Rear-Right IN2 | 20kHz PWM (3.3V logic) | Silent H-Bridge drive |
| **Pin 21** | **GP16** (GPIO) | VL53L0X #3 XSHUT (RL - Rear Left) | Digital Output (3.3V active HIGH) | Dynamic address assignment `0x33` |
| **Pin 22** | **GP17** (GPIO) | VL53L0X #4 XSHUT (RR - Rear Right)| Digital Output (3.3V active HIGH) | Dynamic address assignment `0x34` |
| **Pin 23** | **GND** | System Ground Rail | 0V Reference | Common Star Ground |
| **Pin 24** | **GP18** (GPIO) | VL53L0X #5 XSHUT (PT - Pan-Tilt)  | Digital Output (3.3V active HIGH) | Dynamic address assignment `0x35` |
| **Pin 25** | **GP19** (GPIO) | Ultrasonic Left TRIG | 10 µs Pulse (3.3V directly drives 5V TRIG) | Lateral Left sensor |
| **Pin 26** | **GP20** (GPIO) | Ultrasonic Left ECHO | Input via Divider (5V -> 3.3V) | 1kΩ / 2kΩ divider protects GP20 |
| **Pin 27** | **GP21** (GPIO) | Ultrasonic Right TRIG | 10 µs Pulse (3.3V directly drives 5V TRIG) | Lateral Right sensor |
| **Pin 28** | **GND** | System Ground Rail | 0V Reference | Common Star Ground |
| **Pin 29** | **GP22** (GPIO) | Ultrasonic Right ECHO | Input via Divider (5V -> 3.3V) | 1kΩ / 2kΩ divider protects GP22 |
| **Pin 31** | **GP26** (ADC0) | Battery Voltage Monitor | Analog 0..3.3V (Divider: 200k / 100k) | Ratio = 3.0 ($V_{\text{bat}} = V_{\text{ADC}} \times 3.0$) |
| **Pin 32** | **GP27** (GPIO) | HLK-LD2402 mmWave Radar OUT | Digital Input (3.3V active HIGH) | 24GHz human presence detection |
| **Pin 36** | **3V3 OUT** | I2C Sensors VCC (5x ToF, IMU, Mag) | Regulated 3.3V (up to 300mA) | Clean logic rail |
| **Pin 38** | **GND** | System Ground Rail | 0V Reference | Common Star Ground |
| **Pin 39** | **VSYS** | 5V Regulated Buck Rail | 5.0V DC Input (1.8V to 5.5V) | Powers Pico onboard buck regulator |
| **USB** | **Micro-B** | Raspberry Pi 3B+ USB-A Port | USB CDC Serial (Full Speed 12Mbps) | Primary bidirectional telemetry & control |

---

### ESP32-C3 SuperMini Wiring Table

| C3 Pin | Target Destination | Function / Notes |
| :--- | :--- | :--- |
| **GPIO 21** (TX) | RP2040 `GP1` (RX) | UART TX to RP2040 (921,600 baud) |
| **GPIO 20** (RX) | RP2040 `GP0` (TX) | UART RX from RP2040 (921,600 baud) |
| **GPIO 5** | WS2812 40-LED RGB Matrix DIN | Addressable LED data (use 330Ω in series) |
| **5V / VBUS** | 5V Buck Regulator Rail | 5V Power |
| **GND** | Common Star Ground | Ground Reference |

---

## Part 3: Raspberry Pi 3B+ Audio (INMP441 & MAX98357A) & Vision

### 1. 2x INMP441 I2S MEMS Microphones (Direction of Arrival & Xiaozhi)
Both microphones share the same physical I2S clock lines on the Pi 3B+ 40-pin header. Stereo separation is achieved via the `L/R` pin:

| INMP441 Pin | Left Mic (Ch 0) Connection | Right Mic (Ch 1) Connection | Pi 3B+ Pin / GPIO | Notes |
| :--- | :--- | :--- | :--- | :--- |
| **VDD** | 3.3V | 3.3V | **Pin 1** (3V3) | Power (3.3V only) |
| **GND** | GND | GND | **Pin 6** (GND) | Ground |
| **SCK / BCLK** | GPIO 18 | GPIO 18 | **Pin 12** (GPIO 18) | Shared I2S Bit Clock |
| **WS / LRC** | GPIO 19 | GPIO 19 | **Pin 35** (GPIO 19) | Shared I2S Word Select |
| **SD / DIN** | GPIO 20 | GPIO 20 | **Pin 38** (GPIO 20) | Shared I2S Data In |
| **L/R** | **GND** (Channel 0 / Left) | **3.3V** (Channel 1 / Right) | Local jumper | Configures stereo Left / Right |

### 2. MAX98357A I2S Mono 3W Amplifier & Speaker
| MAX98357A Pin | Pi 3B+ Header Connection | Function / Notes |
| :--- | :--- | :--- |
| **VIN** | **Pin 2 or 4** (5V) | 5V High-Current Rail |
| **GND** | **Pin 9 or 14** (GND) | Ground |
| **BCLK** | **Pin 12** (GPIO 18) | Shared Bit Clock with INMP441 |
| **LRC** | **Pin 35** (GPIO 19) | Shared Word Select with INMP441 |
| **DIN** | **Pin 40** (GPIO 21) | Dedicated I2S Audio Out (PCM DOUT) |
| **GAIN** | **GND** | 12dB Gain configuration |
| **SD_MODE** | **Pin 17** (3.3V via 100kΩ) | Pull-up selects $(L+R)/2$ stereo downmix to mono |
| **SPK+ / SPK-**| 4Ω/8Ω 3W Speaker terminals | Audio output |

### 3. Arducam IMX519 16MP Camera
- Connected via standard 15-pin 1.0mm pitch CSI flex ribbon cable to Pi 3B+ CSI port.
- Supported in Linux via `libcamera` and `v4l2`. Optical axis co-aligned with 5th VL53L0X ToF sensor on Pan-Tilt gimbal.

---

## Part 4: Power Distribution, Dividers & Noise Isolation

```
                                  [ Main Battery: 2S/3S LiPo (7.4V - 11.1V) ]
                                                      |
                                               [ 10A Master Fuse ]
                                                      |
                                             [ SPST Toggle Switch ]
                                                      |
                         +----------------------------+----------------------------+
                         |                                                         |
                         ▼                                                         ▼
            [ High-Efficiency 5V 5A DC-DC Buck ]                       [ Dual Motor H-Bridges ]
                         |                                             (L298N / TB6612 / DRV8833)
     +-------------------+-------------------+                             |
     |                   |                   |                     [ 4x Mecanum Motors ]
     ▼                   ▼                   ▼                     (FL, FR, RL, RR)
[ Pi 3B+ 5V/GND ]   [ RP2040 VSYS ]   [ ESP32-C3 5V ]
     |                   |                   |
     |                   +--> 2x MG90S Servos (5V)
     |                   +--> 2x HC-SR04P Ultrasonics (5V VCC)
     |                   +--> 40x WS2812 LED Strip (5V, 1000µF cap)
     +--> MAX98357A Amp (5V)
```

### Voltage Divider Schematics for Ultrasonic Echo Pins
The HC-SR04 / JSN-SR04T Echo pin produces a 5V logic signal. RP2040 GPIOs are **not 5V tolerant**. You **must** attenuate the echo signals:

```
  Ultrasonic ECHO (5V) ────[ 1.0 kΩ ]────┬──── RP2040 GP20 / GP22 (3.33V)
                                         │
                                      [ 2.0 kΩ ]
                                         │
                                        GND
```

### Battery Voltage Monitor Divider (GP26 / ADC0)
```
  Battery (+) (7.4V - 12.6V) ────[ 200 kΩ ]────┬──── RP2040 GP26 / ADC0 (max 3.3V)
                                                │
                                             [ 100 kΩ ]
                                                │
                                               GND
```
$V_{\text{bat}} = V_{\text{ADC}} \times \frac{200\text{k} + 100\text{k}}{100\text{k}} = V_{\text{ADC}} \times 3.0$.

---

## Part 5: Autonomous Navigation Architecture Plan

The autonomous navigation system operates as a 4-layer hierarchical stack:

```
+-----------------------------------------------------------------------------------+
| LAYER 4: Xiaozhi Voice Autonomy & Natural Dialogue (Pi 3B+ -> Host 192.168.0.111) |
| - OpenWakeWord ("rover") + 2-mic GCC-PHAT DOA Azimuth [-90°, +90°]                |
| - Voice Follower FSM: IDLE_LISTEN -> COMPUTE_BEARING -> ROTATE_TO_SPEAKER ->     |
|   RADAR_ACQUIRE -> APPROACH_HUMAN (stops at 1.0m) -> ARRIVED_HOLD                 |
| - Natural voice control via ws://192.168.0.111/ws/xiaozhi                         |
+-----------------------------------------------------------------------------------+
                                          ▲
                                          │
+-----------------------------------------------------------------------------------+
| LAYER 3: ROS 2 / Nav2 Full SLAM & Global Navigation (Host Server 192.168.0.111)   |
| - Virtual LIDAR /scan from 5x ToF + 2x Ultrasonic (tof_laserscan_publisher.py)    |
| - Robot Model URDF (rover.urdf.xacro) & TF Tree (static_tf.launch.py)             |
| - Odometry & IMU Extended Kalman Filter (EKF) sensor fusion                       |
| - Nav2 Costmaps & Smac/DWB Collision Avoidance Path Planner                       |
+-----------------------------------------------------------------------------------+
                                          ▲
                                          │
+-----------------------------------------------------------------------------------+
| LAYER 2: Real-Time Polar Obstacle Histogram (Web Telemetry Server, 20Hz)          |
| - 12-sector circular histogram decaying at 0.96/tick                              |
| - Multi-sensor raycasting (5 ToFs + 2 Ultrasonics + Arducam depth)                |
| - Persistent 3D occupancy voxel grid displayed live on WebGL Dashboard           |
+-----------------------------------------------------------------------------------+
                                          ▲
                                          │
+-----------------------------------------------------------------------------------+
| LAYER 1: Hard Real-Time Reactive Crash Protection (RP2040 DIP-40 Firmware, 50Hz)  |
| - Hardware-level boundary enforcement in applyCrashProtection()                   |
| - Forward Emergency Brake: < 180mm (FL, FR, PT ToF) -> Zeroes Forward Velocity    |
| - Rear Emergency Brake:    < 180mm (RL, RR ToF)     -> Zeroes Reverse Velocity    |
| - Lateral Strafe Stops:    < 140mm (Left / Right US)-> Zeroes Strafe Velocity     |
| - Dynamic S-Curve Acceleration Profiling & Speed Clamping                         |
+-----------------------------------------------------------------------------------+
```

