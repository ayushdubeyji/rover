#include <Arduino.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <HTTPClient.h>
#include <WebServer.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <ArduinoOTA.h>
#include <Preferences.h>
#include <soc/gpio_struct.h>
#include <driver/gpio.h>
#include "pin_defs.h"
#include "secrets.h"
#include "rover_proto.h"
#include "rover2wd_proto.h"
#include "arm_link.h"
#include "qmi8658.h"
#include "haptics.h"
#include "display_ui.h"

// ---------------- Global Objects ----------------
QMI8658Driver qmi;
HapticEngine haptics;
DisplayUI ui;
Preferences prefs;

RemoteTelemetry telemetry;
float localYaw = 0.0f;
float filteredPitch = 0.0f;
float filteredRoll = 0.0f;

// ESP-NOW parameters (Mecanum Rover)
uint8_t targetRoverMac[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
bool roverLocked = false;
unsigned long lastAckTime = 0;
unsigned long modeLockUntil = 0;
uint16_t packetSeq = 0;

// ESP-NOW parameters (2WD Autonomous Rover)
uint8_t target2wdMac[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
bool r2wdLocked = false;
unsigned long last2wdAckTime = 0;
uint16_t r2wdPacketSeq = 0;
unsigned long r2wdScan360Until = 0;
uint8_t currentWifiCh = 1;
unsigned long r2wdModeAuthoritativeUntil = 0;
unsigned long r2wdLocalPwmUntil = 0;
unsigned long r2wdLocalMagUntil = 0;
bool r2wdLocalModePending = false;
bool r2wdLocalPwmPending = false;
unsigned long lastChanSwitchMs = 0;
unsigned long last2wdTxTime = 0;
unsigned long last2wdChanHop = 0;
uint8_t r2wdHopCh = 1;

struct EspNowRxMsg {
  uint8_t mac[6];
  uint8_t len;
  uint8_t data[96];
};
static const uint8_t RX_QUEUE_CAP = 16;
static EspNowRxMsg rxQueue[RX_QUEUE_CAP];
static volatile uint8_t rxHead = 0, rxTail = 0;
static portMUX_TYPE rxMux = portMUX_INITIALIZER_UNLOCKED;

// ESP-NOW parameters (6-DOF Robotic Arm Bridge)
uint8_t targetArmMac[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
bool armLocked = false;
unsigned long lastArmAckTime = 0;
uint16_t armPacketSeq = 0;
int8_t armCartDzRate = 0;
unsigned long armCartDzUntil = 0;

// Stored Arm Poses: [J1 Base, J2 Shoulder, J3 Elbow, J4 WristP, J5 WristR, J6 Claw]
static const float ARM_PRESETS[7][6] = {
  {  0.0f,  20.0f,  35.0f,  15.0f,   0.0f, 20.0f}, // Home
  {  0.0f,   0.0f,   0.0f,   0.0f,   0.0f, 10.0f}, // Vertical Candle
  {  0.0f,  38.0f,  48.0f,  28.0f,   0.0f,  5.0f}, // Ready Pick
  {  0.0f,  52.0f,  54.0f,  32.0f,   0.0f, 68.0f}, // Grasp Low
  { 55.0f,  35.0f,  45.0f,  25.0f,  30.0f, 10.0f}, // Place Left
  {-55.0f,  35.0f,  45.0f,  25.0f, -30.0f, 10.0f}, // Place Right
  {  0.0f, -55.0f,  75.0f,  45.0f,   0.0f, 45.0f}  // Compact Stow
};

// Joystick calibration & active deflection parameters
int joyCenterX = 2048;
int joyCenterY = 2048;
const float JOY_ACTIVE_SPAN = 1650.0f; // Full physical throw span (+/-1650 counts) for fine low-speed control


// Rotary Encoder variables
volatile int32_t encDelta = 0;
volatile int32_t encTotalSteps = 0;
volatile uint32_t encRawHits = 0;
volatile uint8_t encLastClk = 1;
volatile uint8_t encLastDt = 1;
volatile uint8_t encLastSw = 1;
volatile int8_t jogState = 0; // 0 = Neutral, +1 = Deflected CW, -1 = Deflected CCW
volatile bool jogArmed = true;  // Strict neutral re-arm: must return to (1,1) before next click
volatile bool isrSawClkLow = false;
volatile bool isrSawDtLow = false;
volatile int8_t isrFirstFall = 0; // -1=CLK first (UP), +1=DT first (DOWN)
volatile uint8_t jogIsrLastState = 0x03;
volatile uint32_t encClkFallHits = 0;
volatile uint32_t encDtFallHits = 0;
volatile uint32_t jogLastActivityUs = 0;
volatile uint32_t jogDeflectStartUs = 0;
volatile uint32_t jogLastRepeatUs = 0;
volatile uint8_t activeDtPinDetected = ENC_DT_PIN;
volatile bool encDtSeenHigh = false;
static uint8_t qdecLastPinState = 0x03;
static uint32_t qdecLastEdgeUs = 0;
static int8_t qdecSubStep = 0;
static bool jogEverSawDtOnly = false;
portMUX_TYPE encMux = portMUX_INITIALIZER_UNLOCKED;

// Standard 4-state quadrature lookup table (prev<<2 | curr)
static const int8_t qdec_table[16] = {
   0, -1,  1,  0,
   1,  0,  0, -1,
  -1,  0,  0,  1,
   0,  1, -1,  0
};

static inline uint8_t IRAM_ATTR readActiveDt(uint32_t gpio_in) {
  uint8_t pin = activeDtPinDetected;
  return (gpio_in >> pin) & 1;
}

void resolveActiveDtPin() {
  uint8_t raw17 = digitalRead(ENC_DT_PIN);
  uint8_t raw10 = digitalRead(ENC_DT_ALT_PIN);
  if (telemetry.encDtPin == 1) {
    activeDtPinDetected = ENC_DT_ALT_PIN;
  } else if (telemetry.encDtPin == 2) {
    activeDtPinDetected = ENC_DT_PIN;
  } else {
    if (raw17 == HIGH) {
      activeDtPinDetected = ENC_DT_PIN;
    } else if (raw10 == HIGH) {
      activeDtPinDetected = ENC_DT_ALT_PIN;
      Serial.println("[ENC] IO17 reads LOW (onboard 10k R6) -> Auto-selected IO10 (P1 Pin 10) for DT.");
    } else {
      activeDtPinDetected = ENC_DT_PIN;
    }
  }
  uint8_t curClk = digitalRead(ENC_CLK_PIN) & 1;
  uint8_t curDt = digitalRead(activeDtPinDetected) & 1;
  portENTER_CRITICAL(&encMux);
  encDtSeenHigh = (curDt == HIGH);
  qdecLastPinState = (curClk << 1) | curDt;
  qdecLastEdgeUs = 0;
  qdecSubStep = 0;
  jogIsrLastState = qdecLastPinState;
  jogArmed = true;
  jogState = 0;
  isrSawClkLow = false;
  isrSawDtLow = false;
  isrFirstFall = 0;
  jogEverSawDtOnly = false;
  portEXIT_CRITICAL(&encMux);
  telemetry.encRawClk = curClk;
  telemetry.encRawDt = curDt;
  Serial.printf("[ENC] Active DT=IO%u (IO17=%u, IO10=%u, dtHigh=%u, encMode=%u)\n",
                activeDtPinDetected, raw17, raw10, encDtSeenHigh ? 1 : 0, telemetry.encMode);
}

static void IRAM_ATTR processEncoderLocked() {
  uint32_t gpio_in = GPIO.in;
  uint8_t clk = (gpio_in >> ENC_CLK_PIN) & 1;
  uint8_t dt = readActiveDt(gpio_in);

  encLastClk = clk;
  encLastDt = dt;
  encLastSw = (gpio_in >> ENC_SW_PIN) & 1;

  uint8_t pinState = (clk << 1) | dt;
  if (clk == 0 && (jogIsrLastState & 0x02)) encClkFallHits++;
  if (dt == 0 && (jogIsrLastState & 0x01)) encDtFallHits++;

  if (telemetry.encMode != 2) {
    encRawHits++;
    if (jogArmed) {
      if (clk == 0) isrSawClkLow = true;
      if (dt == 0) isrSawDtLow = true;
      if (isrFirstFall == 0 && pinState != 0x03) {
        if (clk == 0 && dt == 1) isrFirstFall = -1;
        else if (dt == 0 && clk == 1) isrFirstFall = +1;
        else if (clk == 0 && dt == 0) isrFirstFall = -1;
      }
    }
    jogIsrLastState = pinState;
    return;
  }
  jogIsrLastState = pinState;

  if (pinState == qdecLastPinState) return;

  uint32_t nowUs = micros();
  if ((uint32_t)(nowUs - qdecLastEdgeUs) < 100UL) return;
  qdecLastEdgeUs = nowUs;

  uint8_t prevPin = qdecLastPinState;
  qdecLastPinState = pinState;
  encRawHits++;
  jogLastActivityUs = nowUs;

  int8_t step = qdec_table[((prevPin & 0x03) << 2) | (pinState & 0x03)];
  if (step == 0) return;

  qdecSubStep += step;
  int8_t thresh = (telemetry.encSens == 0) ? 1 : ((telemetry.encSens == 1) ? 2 : 4);

  if (telemetry.encSens < 2 && pinState == 0x03 && abs(qdecSubStep) >= 1) {
    int8_t dir = (qdecSubStep > 0) ? 1 : -1;
    encDelta += dir;
    encTotalSteps += dir;
    qdecSubStep = 0;
  } else if (qdecSubStep >= thresh) {
    encDelta++;
    encTotalSteps++;
    qdecSubStep = 0;
  } else if (qdecSubStep <= -thresh) {
    encDelta--;
    encTotalSteps--;
    qdecSubStep = 0;
  }
}

void IRAM_ATTR processEncoder() {
  portENTER_CRITICAL_SAFE(&encMux);
  processEncoderLocked();
  portEXIT_CRITICAL_SAFE(&encMux);
}

void pollJogEncoder(uint32_t curGpio, uint32_t nowUs) {
  uint8_t clk = (curGpio >> ENC_CLK_PIN) & 1;
  uint8_t dt = readActiveDt(curGpio);
  telemetry.encRawClk = clk;
  telemetry.encRawDt = dt;
  if (dt == 1) encDtSeenHigh = true;
  if (telemetry.encMode != 1) jogEverSawDtOnly = false;

  bool leftActive = (clk == 0);
  bool rightActive = (encDtSeenHigh && dt == 0);
  bool anyActive = leftActive || rightActive;

  static uint32_t neutralSinceUs = 0;
  static uint32_t deflectStartUs = 0;

  auto resolveJogDir = [&](bool sawC, bool sawD, int8_t firstFall) -> int8_t {
    if (sawD && !sawC) {
      if (telemetry.encMode == 1) jogEverSawDtOnly = true;
      return +1;
    }
    if (sawC && !sawD) {
      jogEverSawDtOnly = false;
      return -1;
    }
    if (sawC && sawD) {
      if (telemetry.encMode == 1 && jogEverSawDtOnly) return -1;
      return (firstFall != 0) ? firstFall : -1;
    }
    return 0;
  };

  if (!anyActive) {
    deflectStartUs = 0;
    bool armedSnap = false, sawCSnap = false, sawDSnap = false;
    int8_t firstFallSnap = 0;
    portENTER_CRITICAL(&encMux);
    armedSnap = jogArmed;
    sawCSnap = isrSawClkLow;
    sawDSnap = isrSawDtLow;
    firstFallSnap = isrFirstFall;
    if (armedSnap && (sawCSnap || sawDSnap)) {
      isrSawClkLow = false;
      isrSawDtLow = false;
      isrFirstFall = 0;
    }
    portEXIT_CRITICAL(&encMux);

    if (armedSnap && (sawCSnap || sawDSnap)) {
      int8_t quickDir = resolveJogDir(sawCSnap, sawDSnap, firstFallSnap);
      if (quickDir != 0) {
        portENTER_CRITICAL(&encMux);
        encDelta += quickDir;
        encTotalSteps += quickDir;
        jogState = quickDir;
        jogArmed = false;
        portEXIT_CRITICAL(&encMux);
        jogDeflectStartUs = nowUs;
        jogLastRepeatUs = nowUs;
      }
    }
    if (neutralSinceUs == 0) neutralSinceUs = nowUs;
    if ((!jogArmed || isrSawClkLow || isrSawDtLow || isrFirstFall != 0) &&
        (nowUs - neutralSinceUs >= 20000UL)) {
      portENTER_CRITICAL(&encMux);
      jogArmed = true;
      jogState = 0;
      isrSawClkLow = false;
      isrSawDtLow = false;
      isrFirstFall = 0;
      portEXIT_CRITICAL(&encMux);
    }
    return;
  }

  neutralSinceUs = 0;

  if (jogArmed) {
    if (deflectStartUs == 0) {
      deflectStartUs = nowUs;
      return;
    }
    if (nowUs - deflectStartUs >= 16000UL) {
      bool sawCSnap = false, sawDSnap = false;
      int8_t firstFallSnap = 0;
      portENTER_CRITICAL(&encMux);
      sawCSnap = isrSawClkLow || leftActive;
      sawDSnap = isrSawDtLow || rightActive;
      firstFallSnap = isrFirstFall;
      portEXIT_CRITICAL(&encMux);
      int8_t fireDir = resolveJogDir(sawCSnap, sawDSnap, firstFallSnap);
      if (fireDir != 0) {
        portENTER_CRITICAL(&encMux);
        encDelta += fireDir;
        encTotalSteps += fireDir;
        jogState = fireDir;
        jogArmed = false;
        isrSawClkLow = false;
        isrSawDtLow = false;
        isrFirstFall = 0;
        portEXIT_CRITICAL(&encMux);
        jogDeflectStartUs = nowUs;
        jogLastRepeatUs = nowUs;
        deflectStartUs = 0;
      }
    }
  } else if (jogState != 0 && telemetry.encRepeat != 0) {
    if (anyActive && (nowUs - jogDeflectStartUs >= 380000UL)) {
      uint32_t repUs = (telemetry.encRepeat == 2) ? 80000UL : (telemetry.encRepeat == 3 ? 220000UL : 140000UL);
      if (nowUs - jogLastRepeatUs >= repUs) {
        jogLastRepeatUs = nowUs;
        portENTER_CRITICAL(&encMux);
        encDelta += jogState;
        encTotalSteps += jogState;
        portEXIT_CRITICAL(&encMux);
      }
    }
  }
}

void IRAM_ATTR onClkISR() {
  processEncoder();
}

void IRAM_ATTR onDtISR() {
  processEncoder();
}

// ---------------- ESP-NOW Callbacks & Loop-Context RX Consumer ----------------
volatile bool g_s3_wifi_active = false;
static portMUX_TYPE s3CacheMux = portMUX_INITIALIZER_UNLOCKED;
static uint8_t s3CacheTelem[sizeof(RoverToS3Telemetry)];
static uint32_t s3CacheTelemMs = 0;
static uint8_t s3CacheGrid[sizeof(RoverToS3TofGrid)];
static uint32_t s3CacheGridMs = 0;
static uint8_t s3CacheAux[sizeof(RoverToS3AuxSensors)];
static uint32_t s3CacheAuxMs = 0;

static portMUX_TYPE pcBridgeMux = portMUX_INITIALIZER_UNLOCKED;
static PcBridgeCmdPkt pendingPcCmd;
static bool hasPendingPcCmd = false;
static PcBridgeTuningPkt pendingPcTune;
static bool hasPendingPcTune = false;
static volatile uint32_t g_lastUsbPcRxMs = 0;
static int16_t pcCmdThrPm = 0;
static int16_t pcCmdStrPm = 0;
static unsigned long pcCmdUntilMs = 0;
static uint8_t s3SavedEspCh = 1;
static volatile uint8_t s3RestoreChPending = 0;

static bool parsePcBridgeBytes(const uint8_t* raw, size_t len, bool fromUsb) {
  if (!raw || len < 4u) return false;
  if (raw[0] != R2WD_PC_SOF0 || raw[1] != R2WD_PC_SOF1 || raw[3] != R2WD_PC_VER) return false;
  if (raw[2] == R2WD_PC_PKT_CMD && len >= sizeof(PcBridgeCmdPkt)) {
    const PcBridgeCmdPkt* p = (const PcBridgeCmdPkt*)raw;
    if (rover2wd_crc16(raw, sizeof(PcBridgeCmdPkt) - sizeof(uint16_t)) != p->crc16) return false;
    portENTER_CRITICAL(&pcBridgeMux);
    memcpy(&pendingPcCmd, p, sizeof(PcBridgeCmdPkt));
    hasPendingPcCmd = true;
    portEXIT_CRITICAL(&pcBridgeMux);
    if (fromUsb) g_lastUsbPcRxMs = millis();
    return true;
  }
  if (raw[2] == R2WD_PC_PKT_TUNING && len >= sizeof(PcBridgeTuningPkt)) {
    const PcBridgeTuningPkt* t = (const PcBridgeTuningPkt*)raw;
    if (rover2wd_crc16(raw, sizeof(PcBridgeTuningPkt) - sizeof(uint16_t)) != t->crc16) return false;
    portENTER_CRITICAL(&pcBridgeMux);
    memcpy(&pendingPcTune, t, sizeof(PcBridgeTuningPkt));
    hasPendingPcTune = true;
    portEXIT_CRITICAL(&pcBridgeMux);
    if (fromUsb) g_lastUsbPcRxMs = millis();
    return true;
  }
  return false;
}

static void processUsbPcSerial() {
  static uint8_t sBuf[64];
  static size_t sLen = 0;
  int budget = 128;
  while (Serial.available() > 0 && budget-- > 0) {
    int c = Serial.read();
    if (c < 0) break;
    if (sLen >= sizeof(sBuf)) {
      memmove(sBuf, sBuf + 1, sizeof(sBuf) - 1);
      sLen = sizeof(sBuf) - 1;
    }
    sBuf[sLen++] = (uint8_t)c;
    while (sLen >= 4u) {
      if (sBuf[0] != R2WD_PC_SOF0) {
        size_t skip = 1u;
        while (skip < sLen && sBuf[skip] != R2WD_PC_SOF0) ++skip;
        sLen -= skip;
        if (sLen > 0u) memmove(sBuf, sBuf + skip, sLen);
        continue;
      }
      if (sBuf[1] != R2WD_PC_SOF1 || sBuf[3] != R2WD_PC_VER) {
        memmove(sBuf, sBuf + 1, --sLen);
        continue;
      }
      size_t need = 0;
      if (sBuf[2] == R2WD_PC_PKT_CMD) need = sizeof(PcBridgeCmdPkt);
      else if (sBuf[2] == R2WD_PC_PKT_TUNING) need = sizeof(PcBridgeTuningPkt);
      else {
        memmove(sBuf, sBuf + 1, --sLen);
        continue;
      }
      if (sLen < need) break;
      if (parsePcBridgeBytes(sBuf, need, true)) {
        sLen -= need;
        if (sLen > 0u) memmove(sBuf, sBuf + need, sLen);
      } else {
        memmove(sBuf, sBuf + 1, --sLen);
      }
    }
  }
}

static void drainPendingPcCommands(unsigned long now) {
  PcBridgeCmdPkt cmd;
  bool doCmd = false;
  PcBridgeTuningPkt tune;
  bool doTune = false;
  portENTER_CRITICAL(&pcBridgeMux);
  if (hasPendingPcCmd) {
    memcpy(&cmd, &pendingPcCmd, sizeof(cmd));
    hasPendingPcCmd = false;
    doCmd = true;
  }
  if (hasPendingPcTune) {
    memcpy(&tune, &pendingPcTune, sizeof(tune));
    hasPendingPcTune = false;
    doTune = true;
  }
  portEXIT_CRITICAL(&pcBridgeMux);

  if (doTune) {
    if (tune.max_pwm_pct >= 15 && tune.max_pwm_pct <= 95) {
      telemetry.r2wdMaxPwmPct = tune.max_pwm_pct;
      r2wdLocalPwmUntil = now + 900UL;
    }
    telemetry.r2wdUseMag = ((tune.flags & 0x01u) != 0);
    r2wdLocalMagUntil = now + 1200UL;
  }
  if (doCmd) {
    if ((cmd.cmd_flags & R2WD_PC_CMD_ESTOP) || cmd.mode == R2WD_MODE_ESTOP) {
      telemetry.r2wdEStop = true;
      telemetry.r2wdReturnHome = false;
      pcCmdThrPm = 0;
      pcCmdStrPm = 0;
      pcCmdUntilMs = 0;
      r2wdModeAuthoritativeUntil = now + 900UL;
    } else {
      telemetry.r2wdEStop = false;
      telemetry.r2wdReturnHome = false;
      if (cmd.mode <= R2WD_MODE_AUTO_MAP && cmd.mode != telemetry.r2wdMode) {
        telemetry.r2wdMode = cmd.mode;
        r2wdModeAuthoritativeUntil = now + 1200UL;
      } else {
        r2wdModeAuthoritativeUntil = max(r2wdModeAuthoritativeUntil, now + 600UL);
      }
      if (cmd.cmd_flags & R2WD_PC_CMD_360_SCAN) {
        r2wdScan360Until = now + 900UL;
      }
      if (cmd.cmd_flags & R2WD_PC_CMD_USE_MAG) {
        telemetry.r2wdUseMag = true;
        r2wdLocalMagUntil = now + 1200UL;
      }
      if (abs((int)cmd.throttle_permille) > 5 || abs((int)cmd.steer_permille) > 5) {
        pcCmdThrPm = constrain(cmd.throttle_permille, (int16_t)-1000, (int16_t)1000);
        pcCmdStrPm = constrain(cmd.steer_permille, (int16_t)-1000, (int16_t)1000);
        pcCmdUntilMs = now + 550UL;
      } else if (fabsf(cmd.linear_vel_mps) > 0.01f || fabsf(cmd.angular_vel_radps) > 0.02f) {
        pcCmdThrPm = (int16_t)constrain(lroundf((cmd.linear_vel_mps / 0.95f) * 1000.0f), -1000L, 1000L);
        pcCmdStrPm = (int16_t)constrain(lroundf((cmd.angular_vel_radps / 4.20f) * 1000.0f), -1000L, 1000L);
        pcCmdUntilMs = now + 550UL;
      }
    }
  }
}

void setWifiChannelSafe(uint8_t ch, unsigned long now) {
  if (ch < 1 || ch > 14 || g_s3_wifi_active) return;
  if (currentWifiCh != ch) {
    if (esp_wifi_set_channel(ch, WIFI_SECOND_CHAN_NONE) != ESP_OK) {
      esp_wifi_set_promiscuous(true);
      esp_wifi_set_channel(ch, WIFI_SECOND_CHAN_NONE);
      esp_wifi_set_promiscuous(false);
    }
    currentWifiCh = ch;
    lastChanSwitchMs = now;
  }
  if (!telemetry.r2wdLinked) telemetry.r2wdWifiCh = currentWifiCh;
}

static bool ensureEspNowPeer(const uint8_t* mac, uint8_t* targetMac, bool& locked, const char* lockMsg) {
  if (!locked) {
    memcpy(targetMac, mac, 6);
    locked = true;
    if (esp_now_is_peer_exist(targetMac)) esp_now_del_peer(targetMac);
    esp_now_peer_info_t peer = {};
    memcpy(peer.peer_addr, targetMac, 6);
    peer.channel = 0;
    peer.ifidx = WIFI_IF_STA;
    peer.encrypt = false;
    esp_now_add_peer(&peer);
    if (lockMsg) Serial.println(lockMsg);
    return true;
  }
  return (memcmp(mac, targetMac, 6) == 0);
}

#if ESP_ARDUINO_VERSION_MAJOR >= 3
void onEspNowRecv(const esp_now_recv_info_t* info, const uint8_t* data, int len) {
  const uint8_t* mac = info ? info->src_addr : nullptr;
#else
void onEspNowRecv(const uint8_t* mac, const uint8_t* data, int len) {
#endif
  if (!mac || !data || len <= 0 || len > (int)sizeof(rxQueue[0].data)) return;
  if (data[0] != R2WD_ESPNOW_MAGIC && data[0] != ARM_PKT_MAGIC && data[0] != PKT_MAGIC) return;

  portENTER_CRITICAL_SAFE(&rxMux);
  uint8_t next = (uint8_t)((rxHead + 1u) % RX_QUEUE_CAP);
  if (next == rxTail) {
    rxTail = (uint8_t)((rxTail + 1u) % RX_QUEUE_CAP);
  }
  memcpy(rxQueue[rxHead].mac, mac, 6);
  rxQueue[rxHead].len = (uint8_t)len;
  memcpy(rxQueue[rxHead].data, data, (size_t)len);
  rxHead = next;
  portEXIT_CRITICAL_SAFE(&rxMux);
}

void processEspNowRxQueue(unsigned long now) {
  EspNowRxMsg msg;
  while (true) {
    bool hasMsg = false;
    portENTER_CRITICAL(&rxMux);
    if (rxTail != rxHead) {
      msg = rxQueue[rxTail];
      rxTail = (uint8_t)((rxTail + 1u) % RX_QUEUE_CAP);
      hasMsg = true;
    }
    portEXIT_CRITICAL(&rxMux);
    if (!hasMsg) break;

    const uint8_t* mac = msg.mac;
    const uint8_t* data = msg.data;
    const int len = (int)msg.len;

    // 2WD Autonomous Rover Telemetry Frame (32 bytes, CRC16 validated)
    if (len == (int)sizeof(RoverToS3Telemetry) && data[0] == R2WD_ESPNOW_MAGIC && data[1] == R2WD_PKT_ROVER_TELEM) {
      const RoverToS3Telemetry* rt = (const RoverToS3Telemetry*)data;
      if (rover2wd_crc16(data, sizeof(RoverToS3Telemetry) - sizeof(uint16_t)) != rt->crc16) continue;
      if (!ensureEspNowPeer(mac, target2wdMac, r2wdLocked, "[REMOTE] Locked to 2WD Rover ESP-NOW MAC!")) continue;

      telemetry.r2wdXmm = rt->x_mm;
      telemetry.r2wdYmm = rt->y_mm;
      telemetry.r2wdYawCdeg = rt->yaw_cdeg;
      telemetry.r2wdReportedMode = rt->mode;

      if (rt->wifi_channel >= 1 && rt->wifi_channel <= 14) {
        telemetry.r2wdWifiCh = rt->wifi_channel;
        if (!g_s3_wifi_active && currentWifiCh != rt->wifi_channel) {
          setWifiChannelSafe(rt->wifi_channel, now);
        }
      }
      portENTER_CRITICAL(&s3CacheMux);
      memcpy(s3CacheTelem, data, sizeof(RoverToS3Telemetry));
      s3CacheTelemMs = now;
      portEXIT_CRITICAL(&s3CacheMux);
      if (Serial.availableForWrite() >= len) {
        Serial.write(data, (size_t)len);
      }
      r2wdHopCh = currentWifiCh;
      last2wdChanHop = now;

      if (r2wdLocalModePending) {
        r2wdLocalModePending = false;
        r2wdModeAuthoritativeUntil = now + 1200;
      }
      if (r2wdLocalPwmPending) {
        r2wdLocalPwmPending = false;
        r2wdLocalPwmUntil = now + 800;
      }
      if (now >= r2wdModeAuthoritativeUntil) {
        if (rt->mode == R2WD_MODE_ESTOP) {
          telemetry.r2wdEStop = true;
          telemetry.r2wdReturnHome = false;
        } else {
          telemetry.r2wdEStop = false;
          telemetry.r2wdMode = rt->mode;
        }
      }
      if (now >= r2wdLocalMagUntil) {
        telemetry.r2wdUseMag = ((rt->status_flags & R2WD_STATUS_USE_MAG) != 0);
      }

      telemetry.r2wdStatusFlags = rt->status_flags;
      telemetry.r2wdBatPct = rt->battery_pct;
      telemetry.r2wdBatMv = rt->battery_mv;
      telemetry.r2wdLinMms = rt->linear_vel_mms;
      telemetry.r2wdAngDps10 = rt->angular_vel_dps10;
      telemetry.r2wdMinFrontMm = rt->min_front_mm;
      telemetry.r2wdLeftClearMm = rt->left_clear_mm;
      telemetry.r2wdRightClearMm = rt->right_clear_mm;
      telemetry.r2wdLinked = true;
      telemetry.last2wdTelemMs = now;
      last2wdAckTime = now;
      continue;
    }

    // 2WD Autonomous Rover 8x8 VL53L5CX ToF Grid & Hardware Diagnostics Frame (82 bytes, CRC16 validated)
    if (len == (int)sizeof(RoverToS3TofGrid) && data[0] == R2WD_ESPNOW_MAGIC && data[1] == R2WD_PKT_ROVER_TOF_GRID) {
      const RoverToS3TofGrid* gt = (const RoverToS3TofGrid*)data;
      if (rover2wd_crc16(data, sizeof(RoverToS3TofGrid) - sizeof(uint16_t)) != gt->crc16) continue;
      if (!ensureEspNowPeer(mac, target2wdMac, r2wdLocked, "[REMOTE] Locked to 2WD Rover ESP-NOW MAC via ToF Grid!")) continue;

      telemetry.r2wdGridRes = (gt->resolution == 16) ? 16 : 64;
      telemetry.r2wdImuAddr = gt->imu_i2c_addr;
      telemetry.r2wdMagAddr = gt->mag_i2c_addr;
      telemetry.r2wdI2cCount = gt->i2c_dev_count & 0x3F;
      telemetry.r2wdTofDiag = gt->i2c_dev_count & 0xC0;
      telemetry.r2wdEncLeft = gt->enc_left_ticks_lo;
      telemetry.r2wdEncRight = gt->enc_right_ticks_lo;
      telemetry.r2wdPitchCdeg = gt->pitch_cdeg;
      telemetry.r2wdRollCdeg = gt->roll_cdeg;
      memcpy(telemetry.r2wdGrid2cm, gt->cells_2cm, 64);
      telemetry.r2wdHasGrid = true;
      telemetry.r2wdLinked = true;
      telemetry.last2wdTelemMs = now;
      last2wdAckTime = now;
      portENTER_CRITICAL(&s3CacheMux);
      memcpy(s3CacheGrid, data, sizeof(RoverToS3TofGrid));
      s3CacheGridMs = now;
      portEXIT_CRITICAL(&s3CacheMux);
      if (Serial.availableForWrite() >= len) {
        Serial.write(data, (size_t)len);
      }
      r2wdHopCh = currentWifiCh;
      last2wdChanHop = now;
      continue;
    }

    // 2WD Autonomous Rover Auxiliary Rear & Blind-Spot Sensors Frame (16 bytes, CRC16 validated)
    if (len == (int)sizeof(RoverToS3AuxSensors) && data[0] == R2WD_ESPNOW_MAGIC && data[1] == R2WD_PKT_ROVER_AUX) {
      const RoverToS3AuxSensors* ax = (const RoverToS3AuxSensors*)data;
      if (rover2wd_crc16(data, sizeof(RoverToS3AuxSensors) - sizeof(uint16_t)) != ax->crc16) continue;
      if (!ensureEspNowPeer(mac, target2wdMac, r2wdLocked, "[REMOTE] Locked to 2WD Rover ESP-NOW MAC via Aux!")) continue;

      telemetry.r2wdRearMm = ax->rear_mm;
      telemetry.r2wdSideLeftMm = ax->side_left_mm;
      telemetry.r2wdSideRightMm = ax->side_right_mm;
      telemetry.r2wdAuxMask = ax->sensor_mask;
      telemetry.r2wdCliffMask = ax->cliff_mask;
      telemetry.r2wdLinked = true;
      telemetry.last2wdTelemMs = now;
      last2wdAckTime = now;
      portENTER_CRITICAL(&s3CacheMux);
      memcpy(s3CacheAux, data, sizeof(RoverToS3AuxSensors));
      s3CacheAuxMs = now;
      portEXIT_CRITICAL(&s3CacheMux);
      if (Serial.availableForWrite() >= len) {
        Serial.write(data, (size_t)len);
      }
      r2wdHopCh = currentWifiCh;
      last2wdChanHop = now;
      continue;
    }

    // 6-DOF Robotic Arm Telemetry Frame
    if (len == sizeof(ArmTelemPkt) && data[0] == ARM_PKT_MAGIC) {
      if (!ensureEspNowPeer(mac, targetArmMac, armLocked, "[REMOTE] Locked to 6-DOF Robotic Arm ESP-NOW MAC!")) continue;

      const ArmTelemPkt* at = (const ArmTelemPkt*)data;
      telemetry.armLinked = true;
      telemetry.lastArmTelemMs = now;
      lastArmAckTime = now;
      telemetry.armState = at->state;
      telemetry.armGripStalled = (at->grip_stalled != 0);
      telemetry.armFlags = at->flags;
      for (int i = 0; i < 6; i++) {
        float telemDeg = at->current_cdeg[i] / 100.0f;
        telemetry.armJointsDeg[i] = telemetry.armJointsDeg[i] * 0.70f + telemDeg * 0.30f;
        telemetry.armPwmUs[i] = at->pwm_us[i];
      }
      for (int i = 0; i < 3; i++) telemetry.armGravityFfUs[i] = at->gravity_ff_us[i];

      ArmNode3D p0, p1, p2, p3, p4, p5, cL, cR;
      ArmRenderer::computeFK(telemetry.armJointsDeg, p0, p1, p2, p3, p4, p5, cL, cR);
      telemetry.armTcpMm[0] = p5.x;
      telemetry.armTcpMm[1] = p5.y;
      telemetry.armTcpMm[2] = p5.z;

      static bool prevArmStall = false;
      if (telemetry.armGripStalled && !prevArmStall && telemetry.hapticsOn) {
        haptics.play(FX_REACH_BOUNDARY);
      }
      prevArmStall = telemetry.armGripStalled;
      continue;
    }

    if (len == sizeof(TelemPkt) && data[0] == PKT_MAGIC && data[1] == PKT_TELEM) {
      if (!ensureEspNowPeer(mac, targetRoverMac, roverLocked, "[REMOTE] Locked to Rover ESP-NOW MAC from Telemetry!")) continue;

      const TelemPkt* t = (const TelemPkt*)data;
      float qMagSq = (float)t->q[0]*t->q[0] + (float)t->q[1]*t->q[1] + (float)t->q[2]*t->q[2] + (float)t->q[3]*t->q[3];
      if (qMagSq > 50000000.0f) {
        telemetry.q.w = t->q[0] / 16384.0f;
        telemetry.q.x = t->q[1] / 16384.0f;
        telemetry.q.y = t->q[2] / 16384.0f;
        telemetry.q.z = t->q[3] / 16384.0f;
        float q0 = telemetry.q.w, q1 = telemetry.q.x, q2 = telemetry.q.y, q3 = telemetry.q.z;
        float sinp = 2.0f * (q0 * q2 - q3 * q1);
        telemetry.imuRollDeg = atan2f(2.0f * (q0 * q1 + q2 * q3), 1.0f - 2.0f * (q1 * q1 + q2 * q2)) * RAD_TO_DEG;
        telemetry.imuPitchDeg = (fabsf(sinp) >= 1.0f) ? copysignf(90.0f, sinp) : asinf(sinp) * RAD_TO_DEG;
        float y = atan2f(2.0f * (q0 * q3 + q1 * q2), 1.0f - 2.0f * (q2 * q2 + q3 * q3)) * RAD_TO_DEG;
        telemetry.imuYawDeg = fmodf(y + 3600.0f, 360.0f);
        telemetry.roverHeading = (int16_t)lroundf(telemetry.imuYawDeg);
      }
      for (int i = 0; i < 3; i++) {
        telemetry.gyro[i] = t->gyro[i] / 16.0f;
        telemetry.acc[i] = t->acc[i] / 1000.0f;
      }
      telemetry.ultraMm = t->ultraMm;
      telemetry.tofMm[0] = t->tofMm[0]; telemetry.tofMm[1] = t->tofMm[1];
      for (int i = 0; i < 4; i++) telemetry.wheelMmS[i] = t->wheelMmS[i];
      telemetry.posCm[0] = t->posCm[0]; telemetry.posCm[1] = t->posCm[1];
      telemetry.calFlags = t->calFlags; telemetry.magCoverage = t->magCoverage;
      telemetry.autoState = (uint8_t)(t->batMv & 0xFF);
      telemetry.hasTelem = true; telemetry.lastTelemMs = now;
      lastAckTime = now;
      telemetry.linked = true;
      continue;
    }

    if (len != sizeof(RoverPkt)) continue;
    const RoverPkt* p = (const RoverPkt*)data;
    if (p->magic != PKT_MAGIC || p->type != PKT_ACK) continue;

    ensureEspNowPeer(mac, targetRoverMac, roverLocked, nullptr);
    lastAckTime = now;
    telemetry.linked = true;
    if (now >= modeLockUntil) {
      telemetry.roverMode = p->mode;
      telemetry.semiAuto = (p->mode == MODE_AUTO);
    }
    telemetry.roverSpeed = p->speed;
    telemetry.autoState = (uint8_t)p->x;

    static bool prevImpactFlag = false;
    static unsigned long lastImpactBuzzMs = 0;
    bool currentImpactFlag = ((p->flags & FLAG_IMPACT) != 0);
    if (currentImpactFlag && !prevImpactFlag && (now - lastImpactBuzzMs >= 1500)) {
      lastImpactBuzzMs = now;
      if (telemetry.hapticsOn) {
        haptics.play(FX_ALERT);
      }
    }
    prevImpactFlag = currentImpactFlag;

    if (telemetry.calFlags & CAL_MAG_OK) {
      telemetry.roverHeading = (int16_t)(((p->arg % 360) + 360) % 360);
    }
  }
}

void sendPacket(uint8_t type, int8_t x, int8_t y, int8_t z, int16_t arg, uint8_t flags) {
  RoverPkt pkt = {};
  pkt.magic = PKT_MAGIC;
  pkt.type = type;
  pkt.x = x;
  pkt.y = y;
  pkt.z = z;
  uint8_t effAutoSpd = min(telemetry.autoSpeed, telemetry.speedLimit);
  pkt.speed = (flags & FLAG_TURBO) ? 100 : ((telemetry.semiAuto || telemetry.roverMode == MODE_AUTO) ? effAutoSpd : telemetry.speedLimit);
  if (telemetry.semiAuto) telemetry.roverMode = MODE_AUTO;
  pkt.mode = telemetry.roverMode;
  uint8_t sysFlags = (telemetry.semiAuto || telemetry.roverMode == MODE_AUTO ? FLAG_AUTO : 0) |
                     (telemetry.crashProtect ? 0 : FLAG_CRASH_OFF);
  pkt.flags = flags | sysFlags;
  pkt.seq = ++packetSeq;
  pkt.arg = (type == PKT_DRIVE) ? 0 : arg;

  static const uint8_t bcastMac[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
  if (roverLocked && telemetry.linked) {
    esp_now_send(targetRoverMac, (uint8_t*)&pkt, sizeof(pkt));
  } else {
    esp_now_send(bcastMac, (uint8_t*)&pkt, sizeof(pkt));
    if (roverLocked) esp_now_send(targetRoverMac, (uint8_t*)&pkt, sizeof(pkt));
  }
}

uint8_t r2wdEffMode(int16_t thrPm, int16_t strPm) {
  if (telemetry.r2wdEStop) return R2WD_MODE_ESTOP;
  const bool isAutoMode = (telemetry.r2wdMode == R2WD_MODE_SCURVE ||
                           telemetry.r2wdMode == R2WD_MODE_AUTO_MAP ||
                           telemetry.r2wdMode == R2WD_MODE_ROS2_NAV ||
                           telemetry.r2wdMode == R2WD_MODE_TABLE);
  if (isAutoMode && !ui.inMenu && !telemetry.isBrake &&
      (abs(thrPm) > 180 || abs(strPm) > 180)) {
    return R2WD_MODE_MANUAL;
  }
  return telemetry.r2wdMode;
}

void send2wdPacket(int16_t thrPm, int16_t strPm, uint8_t s3Flags) {
  unsigned long now = millis();
  S3ToRoverCmd pkt = {};
  pkt.magic = R2WD_ESPNOW_MAGIC;
  pkt.pkt_type = R2WD_PKT_S3_CMD;
  pkt.seq = ++r2wdPacketSeq;
  pkt.mode = r2wdEffMode(thrPm, strPm);
  pkt.flags = s3Flags;
  pkt.throttle_permille = telemetry.r2wdEStop ? 0 : constrain(thrPm, (int16_t)-1000, (int16_t)1000);
  pkt.steer_permille = telemetry.r2wdEStop ? 0 : constrain(strPm, (int16_t)-1000, (int16_t)1000);
  pkt.max_pwm_pct = (now < r2wdLocalPwmUntil)
                        ? constrain(telemetry.r2wdMaxPwmPct, (uint8_t)15, (uint8_t)95)
                        : 0u;
  pkt.wifi_channel_hint = currentWifiCh;
  pkt.air_pitch_cdeg = (thrPm != 0 || strPm != 0)
                           ? (int16_t)constrain(lroundf(telemetry.ctrlPitchDeg * 100.0f), -9000L, 9000L)
                           : 0;
  pkt.air_roll_cdeg = (thrPm != 0 || strPm != 0)
                          ? (int16_t)constrain(lroundf(telemetry.ctrlRollDeg * 100.0f), -9000L, 9000L)
                          : 0;
  pkt.reserved = telemetry.r2wdRearGuard ? 0u : R2WD_S3_RESV_REAR_GUARD_OFF;
  pkt.crc16 = rover2wd_crc16((const uint8_t*)&pkt, sizeof(S3ToRoverCmd) - sizeof(uint16_t));

  last2wdTxTime = now;
  static const uint8_t bcastMac[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
  if (r2wdLocked && telemetry.r2wdLinked) {
    esp_now_send(target2wdMac, (const uint8_t*)&pkt, sizeof(pkt));
  } else {
    esp_now_send(bcastMac, (const uint8_t*)&pkt, sizeof(pkt));
    if (r2wdLocked) esp_now_send(target2wdMac, (const uint8_t*)&pkt, sizeof(pkt));
  }
}

void sendArmCartPacket(int8_t dx, int8_t dy, int8_t dz, int8_t dpitch, int8_t droll, uint8_t gripPct, uint8_t flags) {
  ArmCartCmdPkt pkt = {};
  pkt.magic = ARM_PKT_MAGIC;
  pkt.dx_mm_s = dx;
  pkt.dy_mm_s = dy;
  pkt.dz_mm_s = dz;
  pkt.dpitch_deg_s = dpitch;
  pkt.droll_deg_s = droll;
  pkt.grip_pct = gripPct;
  pkt.flags = flags;
  pkt.seq = ++armPacketSeq;
  static const uint8_t bcastMac[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
  if (armLocked && telemetry.armLinked) {
    esp_now_send(targetArmMac, (const uint8_t*)&pkt, sizeof(pkt));
  } else {
    esp_now_send(bcastMac, (const uint8_t*)&pkt, sizeof(pkt));
    if (armLocked) esp_now_send(targetArmMac, (const uint8_t*)&pkt, sizeof(pkt));
  }
}

void sendArmJointPacket(const float targetDeg[6], uint16_t moveTimeMs, uint8_t flags) {
  ArmJointCmdPkt pkt = {};
  pkt.magic = ARM_PKT_MAGIC;
  for (int i = 0; i < 6; i++) {
    pkt.target_cdeg[i] = (int16_t)lroundf(constrain(targetDeg[i], -90.0f, 90.0f) * 100.0f);
  }
  pkt.move_time_ms = moveTimeMs;
  pkt.flags = flags;
  pkt.seq = ++armPacketSeq;
  static const uint8_t bcastMac[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
  if (armLocked && telemetry.armLinked) {
    esp_now_send(targetArmMac, (const uint8_t*)&pkt, sizeof(pkt));
  } else {
    esp_now_send(bcastMac, (const uint8_t*)&pkt, sizeof(pkt));
    if (armLocked) esp_now_send(targetArmMac, (const uint8_t*)&pkt, sizeof(pkt));
  }
}

void sendArmConfigPacket() {
  ArmConfigPkt cfg = {};
  cfg.magic = ARM_PKT_MAGIC;
  static const uint16_t defMin[6] = {550, 550, 550, 600, 600, 1320};
  static const uint16_t defMax[6] = {2450, 2450, 2450, 2400, 2400, 1680};
  for (int i = 0; i < 6; i++) {
    cfg.trim_us[i] = telemetry.armTrimUs[i];
    cfg.pwm_min_us[i] = defMin[i];
    cfg.pwm_max_us[i] = defMax[i];
  }
  cfg.invert_mask = 0;
  cfg.claw_mode = telemetry.armClawMode;
  cfg.claw_stroke_ms = telemetry.armClawStrokeMs;
  cfg.claw_jog_cmd = telemetry.armClawJogCmd;
  telemetry.armClawJogCmd = 0;

  static const uint8_t bcastMac[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
  if (armLocked && telemetry.armLinked) {
    esp_now_send(targetArmMac, (const uint8_t*)&cfg, sizeof(cfg));
  } else {
    esp_now_send(bcastMac, (const uint8_t*)&cfg, sizeof(cfg));
    if (armLocked) esp_now_send(targetArmMac, (const uint8_t*)&cfg, sizeof(cfg));
  }
}

// (Display is updated directly in loop() for deterministic, crash-free SPI rendering)

// ---------------- Input Processing ----------------
void calibrateJoystick() {
  long sumX = 0, sumY = 0;
  for (int i = 0; i < 30; i++) {
    sumX += analogRead(JOY_X_PIN);
    sumY += analogRead(JOY_Y_PIN);
    delay(4);
  }
  joyCenterX = sumX / 30;
  joyCenterY = sumY / 30;
  Serial.printf("[REMOTE] Joystick Center Calibrated: X=%d, Y=%d (Active Span: +/-%.0f)\n", joyCenterX, joyCenterY, JOY_ACTIVE_SPAN);
}

void readBattery() {
  static unsigned long lastBatRead = 0;
  if (millis() - lastBatRead < 1000) return;
  lastBatRead = millis();

  // 12-bit ADC, divider is 200k / 100k (3.0x ratio)
  uint32_t mv = analogReadMilliVolts(BATTERY_ADC_PIN);
  float v = (mv * 3.0f) / 1000.0f;
  telemetry.vbat = v;

  // Approximate LiPo curve (3.40V = 0%, 4.20V = 100%)
  int pct = (int)((v - 3.40f) / (4.20f - 3.40f) * 100.0f);
  telemetry.vbatPct = constrain(pct, 0, 100);
}

// Progressive expo filter for ultra-smooth low-speed crawl and full authority at limits
float applyExpo(float val, float expo) {
  float sign = (val >= 0.0f) ? 1.0f : -1.0f;
  float a = fabsf(val);
  // Quadratic-linear blend provides soft, slow, high-precision control on slight stick movements
  return sign * ((1.0f - expo) * a + expo * a * a);
}

// ---------------- Settings Persistence (NVS Preferences) ----------------
void loadPreferences() {
  bool firstR2wdInit = false;
  bool firstJogMigr = false;
  bool firstR2wdV2Migr = false;
  bool firstR2wdV3Migr = false;
  bool firstR2wdV4Migr = false;
  if (prefs.begin("s3remote", true)) {
    firstR2wdInit = !prefs.getBool("r2init", false);
    firstJogMigr = !prefs.getBool("r2jog", false);
    firstR2wdV2Migr = !prefs.getBool("r2v2", false);
    firstR2wdV3Migr = !prefs.getBool("r2v3", false);
    firstR2wdV4Migr = !prefs.getBool("r2v4", false);
    telemetry.devMode = firstR2wdInit ? DEV_ROVER2WD : prefs.getUChar("dmode", DEV_ROVER2WD);
    if (telemetry.devMode >= DEV_COUNT) telemetry.devMode = DEV_ROVER2WD;
    telemetry.speedLimit = prefs.getUChar("spd", 50);
    telemetry.autoSpeed = prefs.getUChar("aspd", 50);
    if (telemetry.autoSpeed < 5 || telemetry.autoSpeed > 100) telemetry.autoSpeed = 50;
    telemetry.roverMode = prefs.getUChar("rmode", MODE_TANK);
    telemetry.ctrlSource = prefs.getUChar("csrc", CTRL_JOYSTICK);
    if (telemetry.ctrlSource > CTRL_AIR_REMOTE) telemetry.ctrlSource = CTRL_JOYSTICK;
    telemetry.deadzonePct = prefs.getUChar("dead", 6);
    telemetry.expoPct = prefs.getUChar("expo", 45);
    telemetry.airAxis = prefs.getUChar("aax", 0);
    telemetry.trimFwd = prefs.getChar("tfwd", 0);
    telemetry.trimStrafe = prefs.getChar("tstr", 0);
    telemetry.trimYaw = prefs.getChar("tyaw", 0);
    telemetry.gyroSmoothing = prefs.getUChar("gyros", 4);
    telemetry.brightness = prefs.getUChar("brt", 80);
    telemetry.hapticsOn = prefs.getBool("hapt", true);
    telemetry.hapticStrength = constrain((int)prefs.getUChar("hstr", 70), 0, 100);
    telemetry.encMode = firstJogMigr ? 0 : prefs.getUChar("emode", 0);
    telemetry.encRepeat = prefs.getUChar("erep", 1);
    telemetry.encDtPin = firstJogMigr ? 0 : prefs.getUChar("epin", 0);
    telemetry.encSens = prefs.getUChar("esens", 0);
    telemetry.crashProtect = prefs.getBool("cprot", true);
    telemetry.semiAuto = prefs.getBool("sauto", false);
    if (telemetry.semiAuto) telemetry.roverMode = MODE_AUTO;
    for (int i = 0; i < 6; i++) {
      char k[8];
      snprintf(k, sizeof(k), "atrm%d", i);
      telemetry.armTrimUs[i] = prefs.getShort(k, 0);
    }
    telemetry.armClawMode = prefs.getUChar("acmod", 1);
    telemetry.armClawStrokeMs = prefs.getUShort("acstr", 480);
    telemetry.r2wdMode = firstR2wdV2Migr ? R2WD_MODE_MANUAL : prefs.getUChar("r2mod", R2WD_MODE_MANUAL);
    if (telemetry.r2wdMode > R2WD_MODE_AUTO_MAP || telemetry.r2wdMode == R2WD_MODE_BENCH) telemetry.r2wdMode = R2WD_MODE_MANUAL;
    uint8_t loadedPwm = prefs.getUChar("r2pwm", 85);
    if (firstR2wdV4Migr && loadedPwm <= 72) loadedPwm = 85;
    telemetry.r2wdMaxPwmPct = constrain(loadedPwm, (uint8_t)15, (uint8_t)95);
    telemetry.r2wdUseMag = firstR2wdV3Migr ? false : prefs.getBool("r2mag", false);
    telemetry.r2wdInvLeft = firstR2wdV2Migr ? true : prefs.getBool("r2invl", true);
    telemetry.r2wdInvRight = firstR2wdV2Migr ? false : prefs.getBool("r2invr", false);
    telemetry.r2wdRearGuard = prefs.getBool("r2rg", true);
    prefs.end();
  }
  if ((firstR2wdInit || firstJogMigr || firstR2wdV2Migr || firstR2wdV3Migr || firstR2wdV4Migr) && prefs.begin("s3remote", false)) {
    if (firstR2wdInit) {
      prefs.putBool("r2init", true);
      prefs.putUChar("dmode", DEV_ROVER2WD);
    }
    if (firstJogMigr) {
      prefs.putBool("r2jog", true);
      prefs.putUChar("emode", 0);
      prefs.putUChar("epin", 0);
    }
    if (firstR2wdV2Migr) {
      prefs.putBool("r2v2", true);
      prefs.putUChar("r2mod", R2WD_MODE_MANUAL);
      prefs.putBool("r2invl", true);
      prefs.putBool("r2invr", false);
    }
    if (firstR2wdV3Migr) {
      prefs.putBool("r2v3", true);
      prefs.putBool("r2mag", false);
    }
    if (firstR2wdV4Migr) {
      prefs.putBool("r2v4", true);
      prefs.putUChar("r2pwm", telemetry.r2wdMaxPwmPct);
    }
    prefs.end();
  }
  ui.setDeviceMode(telemetry.devMode);
  haptics.enabled = telemetry.hapticsOn;
  haptics.strength = telemetry.hapticStrength;
}

void savePreferences() {
  if (prefs.begin("s3remote", false)) {
    prefs.putBool("r2init", true);
    prefs.putBool("r2jog", true);
    prefs.putBool("r2v2", true);
    prefs.putBool("r2v3", true);
    prefs.putBool("r2v4", true);
    prefs.putUChar("dmode", telemetry.devMode);
    prefs.putUChar("spd", telemetry.speedLimit);
    prefs.putUChar("aspd", telemetry.autoSpeed);
    prefs.putUChar("rmode", telemetry.roverMode);
    prefs.putUChar("csrc", telemetry.ctrlSource);
    prefs.putUChar("dead", telemetry.deadzonePct);
    prefs.putUChar("expo", telemetry.expoPct);
    prefs.putUChar("aax", telemetry.airAxis);
    prefs.putChar("tfwd", telemetry.trimFwd);
    prefs.putChar("tstr", telemetry.trimStrafe);
    prefs.putChar("tyaw", telemetry.trimYaw);
    prefs.putUChar("gyros", telemetry.gyroSmoothing);
    prefs.putUChar("brt", telemetry.brightness);
    prefs.putBool("hapt", telemetry.hapticsOn);
    prefs.putUChar("hstr", telemetry.hapticStrength);
    prefs.putUChar("emode", telemetry.encMode);
    prefs.putUChar("erep", telemetry.encRepeat);
    prefs.putUChar("epin", telemetry.encDtPin);
    prefs.putUChar("esens", telemetry.encSens);
    prefs.putBool("cprot", telemetry.crashProtect);
    prefs.putBool("sauto", telemetry.semiAuto);
    for (int i = 0; i < 6; i++) {
      char k[8];
      snprintf(k, sizeof(k), "atrm%d", i);
      prefs.putShort(k, telemetry.armTrimUs[i]);
    }
    prefs.putUChar("acmod", telemetry.armClawMode);
    prefs.putUShort("acstr", telemetry.armClawStrokeMs);
    prefs.putUChar("r2mod", telemetry.r2wdMode);
    prefs.putUChar("r2pwm", telemetry.r2wdMaxPwmPct);
    prefs.putBool("r2mag", telemetry.r2wdUseMag);
    prefs.putBool("r2invl", telemetry.r2wdInvLeft);
    prefs.putBool("r2invr", telemetry.r2wdInvRight);
    prefs.putBool("r2rg", telemetry.r2wdRearGuard);
    prefs.end();
    Serial.println("[REMOTE] Settings saved to NVS Preferences.");
  }
}

// ---------------- Menu Action Handler ----------------
void handleMenuAction(int act) {
  switch (act) {
    case ACT_DEV_TARGET:
      if (telemetry.devMode == DEV_ROVER2WD && !telemetry.r2wdLinked) {
        r2wdHopCh = 1;
        last2wdChanHop = millis();
        setWifiChannelSafe(1, millis());
      }
      haptics.play(FX_MODE_SWITCH);
      savePreferences();
      Serial.printf("[REMOTE] Target Device Mode: %s\n",
                    telemetry.devMode == DEV_ARM ? "ARM 6-DOF" : (telemetry.devMode == DEV_ROVER2WD ? "2WD ROVER" : "ROVER MECANUM"));
      break;
    case ACT_ARM_CTRL_MODE:
    case ACT_ARM_SEL_JOINT:
      haptics.play(FX_CLICK);
      break;
    case ACT_ARM_PRESET: {
      uint8_t pIdx = telemetry.armPresetIdx % 7;
      for (int i = 0; i < 6; i++) telemetry.armTargetDeg[i] = ARM_PRESETS[pIdx][i];
      sendArmJointPacket(telemetry.armTargetDeg, 45, ARM_FLAG_ENABLE_POWER | ARM_FLAG_GRAVITY_COMP | ARM_FLAG_WRIST_STAB | ARM_FLAG_GRIP_COMPLY);
      haptics.play(FX_SUCCESS);
      Serial.printf("[ARM] Executed Preset %d\n", pIdx);
      break;
    }
    case ACT_ARM_CAL_ANGLE: {
      static const float calAngles[5] = {-90.0f, -45.0f, 0.0f, 45.0f, 90.0f};
      uint8_t aj = telemetry.armActiveJoint % 6;
      float deg = calAngles[telemetry.armCalRefIdx % 5];
      if (aj == 5) {
        static const float clawCalAngles[5] = {0.0f, 20.0f, 40.0f, 60.0f, 80.0f};
        deg = clawCalAngles[telemetry.armCalRefIdx % 5];
      } else if (aj == 1 || aj == 3) {
        deg = constrain(deg, -85.0f, 85.0f);
      }
      telemetry.armTargetDeg[aj] = deg;
      telemetry.armJointsDeg[aj] = deg;
      sendArmJointPacket(telemetry.armTargetDeg, 60, ARM_FLAG_ENABLE_POWER | ARM_FLAG_GRAVITY_COMP | ARM_FLAG_WRIST_STAB | ARM_FLAG_GRIP_COMPLY);
      haptics.play(FX_CLICK);
      Serial.printf("[ARM-CAL] Snapped J%d to Calibration Ref Angle %.1f deg\n", aj + 1, deg);
      break;
    }
    case ACT_ARM_TRIM_US:
    case ACT_ARM_CLAW_MODE:
    case ACT_ARM_CLAW_STROKE:
    case ACT_ARM_CLAW_JOG: {
      if (act == ACT_ARM_CLAW_JOG && telemetry.armClawJogCmd == 2) {
        telemetry.armTargetDeg[5] = 0.0f;
        telemetry.armJointsDeg[5] = 0.0f;
      }
      sendArmConfigPacket();
      savePreferences();
      haptics.play(FX_CLICK);
      Serial.printf("[ARM-CAL] Sent ArmConfigPkt (J%d trim=%+dus, ClawMode=%d, Stroke=%dms)\n",
                    (telemetry.armActiveJoint % 6) + 1,
                    telemetry.armTrimUs[telemetry.armActiveJoint % 6],
                    telemetry.armClawMode,
                    telemetry.armClawStrokeMs);
      break;
    }
    case ACT_MODE:
    case ACT_SEMI_AUTO:
      modeLockUntil = millis() + 800;
      sendPacket(PKT_MODE, 0, 0, 0, 0, 0);
      haptics.play(FX_CLICK);
      break;
    case ACT_AUTO_SPEED:
      sendPacket(PKT_MODE, 0, 0, 0, 0, 0);
      haptics.play(FX_CLICK);
      break;
    case ACT_CRASH_PROT:
      sendPacket(PKT_MODE, 0, 0, 0, 0, 0);
      haptics.play(FX_CLICK);
      break;
    case ACT_CTRL:
    case ACT_AIR_AXIS:
    case ACT_SPEED:
    case ACT_DEADZONE:
    case ACT_EXPO:
    case ACT_TRIM_FWD:
    case ACT_TRIM_STR:
    case ACT_TRIM_YAW:
    case ACT_GYRO_SMOOTH:
      haptics.play(FX_CLICK);
      break;
    case ACT_HAPTICS:
      haptics.enabled = telemetry.hapticsOn;
      if (haptics.enabled) haptics.play(FX_CLICK);
      else haptics.stop();
      break;
    case ACT_HAPTIC_STR:
      haptics.strength = telemetry.hapticStrength;
      if (haptics.strength > 0) haptics.play(FX_CLICK);
      else haptics.stop();
      break;
    case ACT_BRIGHT: ui.setBacklight(telemetry.brightness); break;
    case ACT_ENC_MODE:
    case ACT_ENC_PIN:
      resolveActiveDtPin();
      haptics.play(FX_CLICK);
      break;
    case ACT_ENC_REPEAT:
    case ACT_ENC_SENS:
      resolveActiveDtPin();
      haptics.play(FX_CLICK);
      break;
    case ACT_CAL_JOY: calibrateJoystick(); haptics.play(FX_DOUBLE_CLICK); break;
    case ACT_CAL_AIR: qmi.calibrateZero(); localYaw = 0.0f; filteredPitch = 0.0f; filteredRoll = 0.0f; haptics.play(FX_DOUBLE_CLICK); break;
    case ACT_CAL_LEVEL: sendPacket(PKT_CALIB, 0, 0, 0, CAL_LEVEL, 0); break;
    case ACT_ZERO_YAW: localYaw = 0.0f; sendPacket(PKT_HEADING_RESET, 0, 0, 0, 0, 0); break;
    case ACT_R2WD_MODE:
      r2wdModeAuthoritativeUntil = millis() + 1200;
      if (!telemetry.r2wdLinked) r2wdLocalModePending = true;
      haptics.play(FX_CLICK);
      savePreferences();
      break;
    case ACT_R2WD_MAX_PWM:
      r2wdLocalPwmUntil = millis() + 800;
      if (!telemetry.r2wdLinked) r2wdLocalPwmPending = true;
      haptics.play(FX_CLICK);
      savePreferences();
      break;
    case ACT_R2WD_RET_HOME:
      if (telemetry.r2wdReturnHome) {
        telemetry.r2wdEStop = false;
        r2wdModeAuthoritativeUntil = millis() + 1200;
      }
      haptics.play(FX_CLICK);
      savePreferences();
      break;
    case ACT_R2WD_MAG_FUSE:
      r2wdLocalMagUntil = millis() + 1200;
      haptics.play(FX_CLICK);
      savePreferences();
      break;
    case ACT_R2WD_INV_L:
    case ACT_R2WD_INV_R:
    case ACT_R2WD_REAR_GUARD:
      haptics.play(FX_CLICK);
      savePreferences();
      break;
    case ACT_R2WD_TOF_VIEW:
      haptics.play(FX_CLICK);
      break;
    case ACT_R2WD_SCAN360:
      r2wdScan360Until = millis() + 350;
      haptics.play(FX_DOUBLE_CLICK);
      break;
    case ACT_SAVE_SETTINGS: savePreferences(); haptics.play(FX_SUCCESS); break;
    case ACT_EXIT: haptics.play(FX_DOUBLE_CLICK); break;
    default: break;
  }
  // Automatically persist any setting modification immediately to NVS Preferences
  if (act == ACT_CTRL || (act >= ACT_MODE && act <= ACT_ENC_SENS)) {
    savePreferences();
  }
}

// ---------------- Setup ----------------
void setup() {
  Serial.begin(115200);
  delay(100);
  Serial.println("[REMOTE] Starting Waveshare ESP32-S3 Remote Controller...");

  // Load persistent user settings
  loadPreferences();
  haptics.enabled = telemetry.hapticsOn;

  // Setup I/O pins
  pinMode(JOY_SW_PIN, INPUT_PULLUP);
  pinMode(ENC_CLK_PIN, INPUT_PULLUP);
  pinMode(ENC_DT_PIN, INPUT_PULLUP);
  pinMode(ENC_DT_ALT_PIN, INPUT_PULLUP);
  pinMode(ENC_SW_PIN, INPUT_PULLUP);
  pinMode(BTN_BRAKE_PIN, INPUT_PULLUP);
  pinMode(BTN_THROTTLE_PIN, INPUT_PULLUP);
  pinMode(BATTERY_ADC_PIN, INPUT);

  // Force hardware internal pullup registers
  gpio_set_pull_mode((gpio_num_t)ENC_CLK_PIN, GPIO_PULLUP_ONLY);
  gpio_set_pull_mode((gpio_num_t)ENC_DT_PIN, GPIO_PULLUP_ONLY);
  gpio_set_pull_mode((gpio_num_t)ENC_DT_ALT_PIN, GPIO_PULLUP_ONLY);
  gpio_set_pull_mode((gpio_num_t)ENC_SW_PIN, GPIO_PULLUP_ONLY);
  gpio_set_pull_mode((gpio_num_t)JOY_SW_PIN, GPIO_PULLUP_ONLY);
  gpio_set_pull_mode((gpio_num_t)BTN_BRAKE_PIN, GPIO_PULLUP_ONLY);
  delay(10);
  resolveActiveDtPin();
  // Attach encoder ISRs to CLK (IO16) and both DT (IO17) & DT_ALT (IO10)
  attachInterrupt(digitalPinToInterrupt(ENC_CLK_PIN), onClkISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_DT_PIN), onDtISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_DT_ALT_PIN), onDtISR, CHANGE);

  // Setup Haptics & play audible 2kHz startup chime
  haptics.begin(HAPTIC_PWM_PIN);
  haptics.play(FX_STARTUP);

  // Setup Display
  ui.begin();

  // Compute initial forward kinematics for Arm digital twin
  ArmNode3D p0, p1, p2, p3, p4, p5, cL, cR;
  ArmRenderer::computeFK(telemetry.armJointsDeg, p0, p1, p2, p3, p4, p5, cL, cR);
  telemetry.armTcpMm[0] = p5.x;
  telemetry.armTcpMm[1] = p5.y;
  telemetry.armTcpMm[2] = p5.z;

  // Setup Onboard QMI8658
  if (qmi.begin(QMI_SDA_PIN, QMI_SCL_PIN, QMI_I2C_ADDR)) {
    Serial.println("[REMOTE] QMI8658 IMU initialized successfully. Calibrating zero offsets...");
    qmi.calibrateZero();
    Serial.printf("[REMOTE] IMU Calibrated: P0=%.2f, R0=%.2f, Gz0=%.2f\n", qmi.pitchZero, qmi.rollZero, qmi.gzZero);
  } else {
    Serial.println("[REMOTE] QMI8658 IMU not found!");
  }

  // Setup Wi-Fi & ESP-NOW
  WiFi.persistent(false);
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(false);
  WiFi.setSleep(false);
  esp_wifi_set_ps(WIFI_PS_NONE);

  // Discover Rover / Router channel (load saved NVS channel for 2WD ESP-NOW)
  if (prefs.begin("s3remote", true)) {
    uint8_t savedCh = prefs.getUChar("r2wdCh", 1);
    prefs.end();
    if (savedCh >= 1 && savedCh <= 13) s3SavedEspCh = savedCh;
  }
  int targetCh = s3SavedEspCh;
  if (telemetry.devMode != DEV_ROVER2WD) {
    targetCh = 1;
    int nNets = WiFi.scanNetworks(false, false, false, 150);
    for (int i = 0; i < nNets; i++) {
      String s = WiFi.SSID(i);
      if (s == "Mecanum-Rover" || s == "rover2wd" || s == "REMOVED") {
        targetCh = WiFi.channel(i);
        break;
      }
    }
    WiFi.scanDelete();
  }
  currentWifiCh = 0; // force initial channel lock via setWifiChannelSafe
  setWifiChannelSafe((uint8_t)targetCh, millis());
  r2wdHopCh = (uint8_t)targetCh;
  last2wdChanHop = millis();
  telemetry.r2wdWifiCh = currentWifiCh;
  Serial.printf("[REMOTE] MAC: %s, Locked Ch: %d\n", WiFi.macAddress().c_str(), WiFi.channel());

  if (esp_now_init() == ESP_OK) {
    esp_now_register_recv_cb(onEspNowRecv);
    
    // Add broadcast peer for initial pairing
    esp_now_peer_info_t bcast = {};
    memset(bcast.peer_addr, 0xFF, 6);
    bcast.channel = 0;
    bcast.encrypt = false;
    esp_now_add_peer(&bcast);
    Serial.println("[REMOTE] ESP-NOW initialized.");
  }

  // Setup OTA
  ArduinoOTA.setHostname("S3-Mecanum-Remote");
  ArduinoOTA.begin();

  // Launch Core 0 non-blocking Wi-Fi + Telemetry Bridge + Server Map Sync Task
  xTaskCreatePinnedToCore(
    [](void*) {
      struct __attribute__((packed)) S3MapHdr {
        char magic[4];
        uint16_t w;
        uint16_t h;
        int16_t origin_x_mm;
        int16_t origin_y_mm;
        uint16_t res_mm;
        int16_t rover_x_mm;
        int16_t rover_y_mm;
        int16_t rover_yaw_cdeg;
        uint16_t surfels;
        uint16_t free_cells;
        uint16_t occ_cells;
        uint16_t flags;
      };
      static uint8_t rxBuf[28 + 1024];
      WiFiUDP udp;
      WiFiUDP s3RelayUdp;
      HTTPClient http;
      WebServer s3Http(80);
      bool s3HttpStarted = false;
      bool s3UdpStarted = false;
      String srvIp = S3_SERVER_FALLBACK;
      bool hasDiscoveredPcIp = false;
      bool wifiTrying = false;
      bool bgOneShotDone = false;
      uint32_t wifiTryStart = 0;
      uint32_t wifiRetryAfterMs = 0;
      uint32_t lastDiscoverMs = 0;
      uint32_t lastFetchMs = 0;
      uint32_t lastUdpRelayMs = 0;

      for (;;) {
        const uint32_t nowMs = millis();
        const bool onServerMap = (ui.view == VIEW_R2WD_SERVER_MAP);
        const bool usbPcActive = (g_lastUsbPcRxMs != 0UL) && ((nowMs - g_lastUsbPcRxMs) < 5000UL);
        const bool wifiConfigured = (strlen(S3_WIFI_SSID) > 0) && (strcmp(S3_WIFI_SSID, "YOUR_WIFI_SSID") != 0);
        const bool is2wd = (telemetry.devMode == DEV_ROVER2WD);
        const bool wantBridgeWifi = is2wd && wifiConfigured && !usbPcActive && (nowMs >= wifiRetryAfterMs);
        const bool allowBgPull = (!bgOneShotDone && !telemetry.srvMapValid &&
                                  !telemetry.r2wdLinked && nowMs >= 8000UL);
        const bool wantWifi = onServerMap || wantBridgeWifi || allowBgPull;
        const bool connected = (WiFi.status() == WL_CONNECTED);
        telemetry.srvWifiConnected = connected && wantWifi;

        if (!wantWifi) {
          if (wifiTrying || connected || g_s3_wifi_active) {
            wifiTrying = false;
            WiFi.disconnect(false);
            g_s3_wifi_active = false;
            s3RestoreChPending = is2wd ? s3SavedEspCh : 1;
            Serial.println("[MAP-SYNC] Wi-Fi OFF -> returned to ESP-NOW");
          }
          vTaskDelay(pdMS_TO_TICKS(120));
          continue;
        }

        if (connected) {
          g_s3_wifi_active = true;
          wifiTrying = false;
          currentWifiCh = (uint8_t)WiFi.channel();
          telemetry.r2wdWifiCh = currentWifiCh;

          if (!s3HttpStarted) {
            s3Http.on("/status", HTTP_GET, [&s3Http]() {
              s3Http.sendHeader("Access-Control-Allow-Origin", "*");
              const IPAddress ip = WiFi.localIP();
              char jbuf[256];
              snprintf(
                  jbuf,
                  sizeof(jbuf),
                  "{\"ok\":true,\"hostname\":\"rover2wd_s3\",\"ip\":\"%u.%u.%u.%u\",\"rover_linked\":%s,"
                  "\"wifi_channel\":%u,\"mode\":%u}",
                  ip[0], ip[1], ip[2], ip[3],
                  telemetry.r2wdLinked ? "true" : "false",
                  (unsigned)WiFi.channel(),
                  (unsigned)telemetry.r2wdMode);
              s3Http.send(200, "application/json", jbuf);
            });
            s3Http.on("/telemetry.bin", HTTP_GET, [&s3Http]() {
              s3Http.sendHeader("Access-Control-Allow-Origin", "*");
              s3Http.sendHeader("Cache-Control", "no-store");
              uint8_t outBuf[sizeof(RoverToS3Telemetry) + sizeof(RoverToS3TofGrid) + sizeof(RoverToS3AuxSensors)];
              size_t outLen = 0;
              const uint32_t tNow = millis();
              portENTER_CRITICAL(&s3CacheMux);
              const bool telemFresh = (s3CacheTelemMs != 0UL) && ((tNow - s3CacheTelemMs) < 2000UL);
              const bool gridFresh = (s3CacheGridMs != 0UL) && ((tNow - s3CacheGridMs) < 2500UL);
              const bool auxFresh = (s3CacheAuxMs != 0UL) && ((tNow - s3CacheAuxMs) < 2500UL);
              if (telemFresh) {
                memcpy(outBuf + outLen, s3CacheTelem, sizeof(RoverToS3Telemetry));
                outLen += sizeof(RoverToS3Telemetry);
                if (gridFresh) {
                  memcpy(outBuf + outLen, s3CacheGrid, sizeof(RoverToS3TofGrid));
                  outLen += sizeof(RoverToS3TofGrid);
                }
                if (auxFresh) {
                  memcpy(outBuf + outLen, s3CacheAux, sizeof(RoverToS3AuxSensors));
                  outLen += sizeof(RoverToS3AuxSensors);
                }
              }
              portEXIT_CRITICAL(&s3CacheMux);
              if (outLen == 0) {
                s3Http.send(204, "text/plain", "");
              } else {
                s3Http.send_P(200, "application/octet-stream", (const char*)outBuf, outLen);
              }
            });
            s3Http.on("/cmd", HTTP_POST, [&s3Http]() {
              s3Http.sendHeader("Access-Control-Allow-Origin", "*");
              const String& body = s3Http.arg("plain");
              const bool ok = parsePcBridgeBytes((const uint8_t*)body.c_str(), body.length(), false);
              s3Http.send(ok ? 200 : 400, "application/json", ok ? "{\"ok\":true}" : "{\"ok\":false}");
            });
            s3Http.begin();
            s3HttpStarted = true;
          }
          if (!s3UdpStarted) {
            if (s3RelayUdp.begin(14550)) {
              s3UdpStarted = true;
            }
          }

          s3Http.handleClient();

          if (s3UdpStarted) {
            uint8_t udpBuf[96];
            for (int iter = 0; iter < 6; ++iter) {
              int plen = s3RelayUdp.parsePacket();
              if (plen <= 0) break;
              int rlen = s3RelayUdp.read(udpBuf, sizeof(udpBuf));
              if (rlen > 0 && parsePcBridgeBytes(udpBuf, (size_t)rlen, false)) {
                srvIp = s3RelayUdp.remoteIP().toString();
                hasDiscoveredPcIp = true;
                snprintf(telemetry.srvIpStr, sizeof(telemetry.srvIpStr), "%s", srvIp.c_str());
              }
            }
          }

          if (lastDiscoverMs == 0 || (nowMs - lastDiscoverMs) >= 15000UL) {
            lastDiscoverMs = nowMs;
            if (udp.begin(0)) {
              IPAddress bcast = (~WiFi.subnetMask()) | WiFi.localIP();
              udp.beginPacket(bcast, S3_DISCOVERY_PORT);
              udp.print("ROVER2WD_DISCOVER");
              udp.endPacket();
              const uint32_t waitEnd = millis() + 280UL;
              while ((int32_t)(waitEnd - millis()) > 0) {
                int plen = udp.parsePacket();
                if (plen > 20 && plen < 512) {
                  char jbuf[512];
                  int n = udp.read((uint8_t*)jbuf, sizeof(jbuf) - 1);
                  jbuf[n] = '\0';
                  if (strstr(jbuf, "rover2wd_dashboard") != nullptr) {
                    srvIp = udp.remoteIP().toString();
                    hasDiscoveredPcIp = true;
                    snprintf(telemetry.srvIpStr, sizeof(telemetry.srvIpStr), "%s", srvIp.c_str());
                    break;
                  }
                }
                s3Http.handleClient();
                vTaskDelay(pdMS_TO_TICKS(10));
              }
              udp.stop();
            }
          }

          if (s3UdpStarted && (hasDiscoveredPcIp || srvIp.length() > 0) && (nowMs - lastUdpRelayMs) >= 65UL) {
            lastUdpRelayMs = nowMs;
            uint8_t tCopy[sizeof(RoverToS3Telemetry)];
            uint8_t gCopy[sizeof(RoverToS3TofGrid)];
            uint8_t aCopy[sizeof(RoverToS3AuxSensors)];
            bool sendT = false, sendG = false, sendA = false;
            portENTER_CRITICAL(&s3CacheMux);
            if (s3CacheTelemMs != 0UL && (nowMs - s3CacheTelemMs) < 2000UL) {
              memcpy(tCopy, s3CacheTelem, sizeof(tCopy));
              sendT = true;
            }
            if (s3CacheGridMs != 0UL && (nowMs - s3CacheGridMs) < 2500UL) {
              memcpy(gCopy, s3CacheGrid, sizeof(gCopy));
              sendG = true;
            }
            if (s3CacheAuxMs != 0UL && (nowMs - s3CacheAuxMs) < 2500UL) {
              memcpy(aCopy, s3CacheAux, sizeof(aCopy));
              sendA = true;
            }
            portEXIT_CRITICAL(&s3CacheMux);
            IPAddress dstIp;
            if (sendT && dstIp.fromString(srvIp)) {
              s3RelayUdp.beginPacket(dstIp, 14551);
              s3RelayUdp.write(tCopy, sizeof(tCopy));
              s3RelayUdp.endPacket();
              if (sendG) {
                s3RelayUdp.beginPacket(dstIp, 14551);
                s3RelayUdp.write(gCopy, sizeof(gCopy));
                s3RelayUdp.endPacket();
              }
              if (sendA) {
                s3RelayUdp.beginPacket(dstIp, 14551);
                s3RelayUdp.write(aCopy, sizeof(aCopy));
                s3RelayUdp.endPacket();
              }
            }
          }

          const uint32_t intervalMs = onServerMap ? 1000UL : 4000UL;
          if ((onServerMap || !telemetry.srvMapValid) && (nowMs - lastFetchMs) >= intervalMs) {
            lastFetchMs = nowMs;
            String url = "http://" + srvIp + ":" + String(S3_SERVER_PORT) + "/api/s3_map";
            http.setTimeout(900);
            if (http.begin(url)) {
              int code = http.GET();
              if (code == HTTP_CODE_OK && http.getSize() == (int)sizeof(rxBuf)) {
                WiFiClient *stream = http.getStreamPtr();
                size_t got = 0;
                uint32_t rdStart = millis();
                while (got < sizeof(rxBuf) && (millis() - rdStart) < 700UL) {
                  int avail = stream->available();
                  if (avail > 0) {
                    int chunk = stream->readBytes(rxBuf + got, min((size_t)avail, sizeof(rxBuf) - got));
                    if (chunk > 0) got += (size_t)chunk;
                  } else {
                    s3Http.handleClient();
                    vTaskDelay(pdMS_TO_TICKS(5));
                  }
                }
                if (got == sizeof(rxBuf) && memcmp(rxBuf, "S3MP", 4) == 0) {
                  S3MapHdr hdr;
                  memcpy(&hdr, rxBuf, sizeof(hdr));
                  memcpy(telemetry.srvMapBits, rxBuf + sizeof(S3MapHdr), 1024);
                  telemetry.srvOriginXmm = hdr.origin_x_mm;
                  telemetry.srvOriginYmm = hdr.origin_y_mm;
                  telemetry.srvResMm = hdr.res_mm;
                  telemetry.srvRoverXmm = hdr.rover_x_mm;
                  telemetry.srvRoverYmm = hdr.rover_y_mm;
                  telemetry.srvRoverYawCdeg = hdr.rover_yaw_cdeg;
                  telemetry.srvSurfels = hdr.surfels;
                  telemetry.srvFreeCells = hdr.free_cells;
                  telemetry.srvOccCells = hdr.occ_cells;
                  telemetry.srvMapUpdatedMs = millis();
                  telemetry.srvMapValid = true;
                  snprintf(telemetry.srvIpStr, sizeof(telemetry.srvIpStr), "%s", srvIp.c_str());
                }
              }
              http.end();
            }
          }
          if (!is2wd && !onServerMap && telemetry.srvMapValid) {
            bgOneShotDone = true;
            WiFi.disconnect(false);
            g_s3_wifi_active = false;
            s3RestoreChPending = 1;
            Serial.println("[MAP-SYNC] One-shot map synced -> returned to ESP-NOW Ch 1");
          }
          vTaskDelay(pdMS_TO_TICKS(15));
          continue;
        } else if (wifiTrying) {
          if ((nowMs - wifiTryStart) >= 6500UL) {
            wifiTrying = false;
            if (!onServerMap) bgOneShotDone = true;
            wifiRetryAfterMs = nowMs + 18000UL;
            WiFi.disconnect(false);
            g_s3_wifi_active = false;
            s3RestoreChPending = is2wd ? s3SavedEspCh : 1;
            Serial.println("[MAP-SYNC] Wi-Fi 'Ayush' unavailable -> parked on ESP-NOW");
          }
        } else {
          wifiTrying = true;
          g_s3_wifi_active = true;
          wifiTryStart = nowMs;
          WiFi.setTxPower(WIFI_POWER_11dBm);
          WiFi.begin(S3_WIFI_SSID, S3_WIFI_PASS);
          Serial.printf("[MAP-SYNC] Connecting Wi-Fi '%s' for S3 Bridge...\n", S3_WIFI_SSID);
        }
        vTaskDelay(pdMS_TO_TICKS(100));
      }
    },
    "s3_map_sync",
    10240,
    nullptr,
    1,
    nullptr,
    0
  );

  // Calibrate Joystick Center
  calibrateJoystick();

  // Play startup confirmation chime after display init
  haptics.play(FX_STARTUP);
  Serial.println("[REMOTE] Setup complete. Running main loop.");
}

// ---------------- Main Loop (Core 1: Sensor & Comm) ----------------
void loop() {
  unsigned long now = millis();

  // Drain ESP-NOW RX queue safely in loop() context (peer locking, channel lock, telemetry updates)
  processEspNowRxQueue(now);
  processUsbPcSerial();
  drainPendingPcCommands(now);
  if (s3RestoreChPending != 0 && !g_s3_wifi_active) {
    uint8_t rc = s3RestoreChPending;
    s3RestoreChPending = 0;
    setWifiChannelSafe(rc, now);
    r2wdHopCh = rc;
    last2wdChanHop = now;
  }
  if (g_s3_wifi_active && telemetry.srvWifiConnected && currentWifiCh >= 1 && currentWifiCh <= 13 && currentWifiCh != s3SavedEspCh) {
    s3SavedEspCh = currentWifiCh;
    if (prefs.begin("s3remote", false)) {
      prefs.putUChar("r2wdCh", s3SavedEspCh);
      prefs.end();
    }
  }

  // High-rate polling backup for continuous quadrature encoder
  if (telemetry.encMode == 2) {
    processEncoder();
  }

  static unsigned long encSpinUntil = 0;
  static int8_t encSpinZ = 0;

  // 1. Check Link Timeout & Auto Channel Hop if Unlinked
  if (telemetry.linked && (now - lastAckTime > 1200)) {
    telemetry.linked = false;
  }
  if (telemetry.r2wdLinked && (now - last2wdAckTime > 4000)) {
    telemetry.r2wdLinked = false;
  }
  if (telemetry.devMode == DEV_ROVER2WD) {
    if (telemetry.r2wdLinked || g_s3_wifi_active) {
      r2wdHopCh = currentWifiCh;
      last2wdChanHop = now;
    } else if (now > 1500) {
      unsigned long hopInterval = (r2wdHopCh == 1) ? 800UL : 120UL;
      if ((now - last2wdChanHop >= hopInterval) && (now - last2wdTxTime >= 15UL)) {
        last2wdChanHop = now;
        r2wdHopCh = (r2wdHopCh % 13) + 1;
        setWifiChannelSafe(r2wdHopCh, now);
      }
    }
  } else {
    static unsigned long lastChanHop = 0;
    static uint8_t hopCh = 1;
    if (!telemetry.linked && !telemetry.armLinked && (now - lastChanHop > 600)) {
      lastChanHop = now;
      hopCh = (hopCh % 13) + 1;
      setWifiChannelSafe(hopCh, now);
    }
  }

  // Haptics Requirement (b): Obstacle very close (<200mm Mecanum / <250mm 2WD), hysteresis, cooldown
  static bool obsCloseActive = false;
  static bool rearCloseActive = false;
  static unsigned long lastObsBuzzMs = 0;
  static unsigned long lastObsWarnTickMs = 0;
  static unsigned long lastRearBuzzMs = 0;
  static unsigned long lastRearTickMs = 0;
  if (telemetry.devMode == DEV_ROVER2WD) {
    if (telemetry.r2wdLinked) {
      const bool hasFrontUs = (telemetry.r2wdAuxMask & R2WD_AUX_SENS_US_FRONT) != 0;
      uint16_t fMm = telemetry.r2wdMinFrontMm;
      if (hasFrontUs && telemetry.r2wdSideLeftMm >= 25 && telemetry.r2wdSideLeftMm < fMm) {
        fMm = telemetry.r2wdSideLeftMm;
      }
      if (!obsCloseActive) {
        if (fMm >= 25 && fMm < 250) {
          obsCloseActive = true;
          if (now - lastObsBuzzMs >= 1000) {
            lastObsBuzzMs = now;
            if (telemetry.hapticsOn) haptics.play(FX_ALERT);
          }
        } else if (fMm >= 250 && fMm < 480 && telemetry.r2wdCmdThrPm > 150 && (now - lastObsWarnTickMs >= 1200)) {
          lastObsWarnTickMs = now;
          if (telemetry.hapticsOn) haptics.play(FX_TICK);
        }
      } else if (fMm > 300) {
        obsCloseActive = false;
      }

      const bool hasRear = (telemetry.r2wdAuxMask & R2WD_AUX_SENS_US_REAR) != 0;
      const bool rearStop = ((telemetry.r2wdAuxMask & R2WD_AUX_FLAG_REAR_STOP) != 0) || ((telemetry.r2wdCliffMask & 0x01) != 0);
      const bool reversing = (telemetry.r2wdCmdThrPm < -120) || (telemetry.r2wdLinMms < -60);
      if (hasRear && reversing) {
        if (rearStop || telemetry.r2wdRearMm < 250) {
          if ((!rearCloseActive || (now - lastRearBuzzMs >= 900)) && telemetry.hapticsOn) {
            rearCloseActive = true;
            lastRearBuzzMs = now;
            haptics.play(FX_ALERT);
          }
        } else if (telemetry.r2wdRearMm < 480 && (now - lastRearTickMs >= 900)) {
          lastRearTickMs = now;
          if (telemetry.hapticsOn) haptics.play(FX_TICK);
        }
      }
      if (!hasRear || (!rearStop && telemetry.r2wdRearMm > 300)) {
        rearCloseActive = false;
      }
    } else {
      obsCloseActive = false;
      rearCloseActive = false;
    }
  } else {
    uint16_t minFrontRangeMm = 9999;
    if (telemetry.ultraMm >= 25 && telemetry.ultraMm < minFrontRangeMm) minFrontRangeMm = telemetry.ultraMm;
    if (telemetry.tofMm[0] >= 25 && telemetry.tofMm[0] < minFrontRangeMm) minFrontRangeMm = telemetry.tofMm[0];
    if (telemetry.tofMm[1] >= 25 && telemetry.tofMm[1] < minFrontRangeMm) minFrontRangeMm = telemetry.tofMm[1];

    if (!obsCloseActive) {
      if (minFrontRangeMm < 200) {
        obsCloseActive = true;
        if (now - lastObsBuzzMs >= 1500) {
          lastObsBuzzMs = now;
          if (telemetry.hapticsOn) {
            haptics.play(FX_ALERT);
          }
        }
      }
    } else {
      if (minFrontRangeMm > 250) {
        obsCloseActive = false;
      }
    }
  }

  // 2. Battery Monitoring
  readBattery();

  // 2b. Continuously Poll Onboard IMU (Screen Rotated 180 deg)
  static unsigned long lastImuMs = 0;
  if (qmi.isConnected && (now - lastImuMs >= 10)) {
    float dt = (now - lastImuMs) / 1000.0f;
    lastImuMs = now;
    if (qmi.readSensor()) {
      static float prevGx = 0.0f, prevGy = 0.0f, prevGz = 0.0f;
      float dGx = fabsf(qmi.gx - prevGx), dGy = fabsf(qmi.gy - prevGy), dGz = fabsf(qmi.gz - prevGz);
      prevGx = qmi.gx; prevGy = qmi.gy; prevGz = qmi.gz;

      float cgx = qmi.gx - qmi.gxZero;
      float cgy = qmi.gy - qmi.gyZero;
      float cgz = qmi.gz - qmi.gzZero;
      float gNorm = sqrtf(qmi.ax * qmi.ax + qmi.ay * qmi.ay + qmi.az * qmi.az);
      if (gNorm < 0.1f) gNorm = 1.0f;

      // Upward vertical unit vector (toward ceiling) in QMI8658 frame is (+ax, +ay, +az)/gNorm.
      // Clockwise heading rate (+deg/s when turning Right/East, -deg/s when turning Left/West):
      float worldYawRate = -(cgx * qmi.ax + cgy * qmi.ay + cgz * qmi.az) / gNorm;

      // Variance-based stillness check: immune to initial boot gyro bias even when held in hand!
      bool lowVariance = (dGx < 3.5f && dGy < 3.5f && dGz < 3.5f);
      bool still = lowVariance && (fabsf(worldYawRate) < 8.5f);
      static uint16_t stillCount = 0;
      if (still) {
        stillCount++;
        // Fast auto-adapt 3-axis gyro bias so 3D car has 0.0 deg/s drift in hand or on desk
        qmi.gxZero += (qmi.gx - qmi.gxZero) * 0.06f;
        qmi.gyZero += (qmi.gy - qmi.gyZero) * 0.06f;
        qmi.gzZero += (qmi.gz - qmi.gzZero) * 0.06f;
        worldYawRate = 0.0f;

        // Smart posture auto-leveling when clutch is not engaged:
        if (!telemetry.deadmanEngaged) {
          float curP = atan2f(qmi.ay / gNorm, -qmi.az / gNorm) * (180.0f / (float)M_PI);
          float curR = asinf(constrain(-qmi.ax / gNorm, -1.0f, 1.0f)) * (180.0f / (float)M_PI);
          if (stillCount > 25 && (fabsf(qmi.pitch) > 25.0f || fabsf(qmi.roll) > 25.0f)) {
            qmi.pitchZero = curP;
            qmi.rollZero = curR;
            qmi.pitch = 0.0f;
            qmi.roll = 0.0f;
            filteredPitch = 0.0f;
            filteredRoll = 0.0f;
          } else if (stillCount > 45 && fabsf(qmi.pitch) < 6.0f && fabsf(qmi.roll) < 6.0f) {
            float dp0 = curP - qmi.pitchZero;
            while (dp0 > 180.0f) dp0 -= 360.0f;
            while (dp0 < -180.0f) dp0 += 360.0f;
            qmi.pitchZero += dp0 * 0.03f;
            qmi.rollZero += (curR - qmi.rollZero) * 0.03f;
          }
        }
      } else {
        stillCount = 0;
        if (fabsf(worldYawRate) > 8.5f) {
          localYaw += (worldYawRate * DEG_TO_RAD) * dt;
        }
      }

      // Use measured Rover IMU gyro motion, not commanded joystick deflection, so stiction doesn't rotate the display:
      if (telemetry.hasTelem && !(telemetry.calFlags & CAL_MAG_OK) && fabsf(telemetry.gyro[2]) > 2.0f) {
        localYaw += (telemetry.gyro[2] * DEG_TO_RAD) * dt;
      }
      while (localYaw >= 2.0f * (float)M_PI) localYaw -= 2.0f * (float)M_PI;
      while (localYaw < 0.0f) localYaw += 2.0f * (float)M_PI;

      float rawPitch = qmi.pitch * DEG_TO_RAD;
      float rawRoll = qmi.roll * DEG_TO_RAD;
      float alpha = constrain(1.8f / (telemetry.gyroSmoothing + 1.0f), 0.30f, 0.90f);
      filteredPitch += (rawPitch - filteredPitch) * alpha;
      filteredRoll += (rawRoll - filteredRoll) * alpha;

      telemetry.ctrlPitchDeg = filteredPitch * RAD_TO_DEG;
      telemetry.ctrlRollDeg = filteredRoll * RAD_TO_DEG;

      static unsigned long lastImuLog = 0;
      if (now - lastImuLog >= 1000) {
        lastImuLog = now;
        Serial.printf("[CTRL-TILT] R:%+5.1f P:%+5.1f | RoverHdg:%d\n",
                      telemetry.ctrlRollDeg, telemetry.ctrlPitchDeg, telemetry.roverHeading);
      }
    }
  }

  // 3. Buttons & Encoder Knob Navigation
  bool brakeBtn = (digitalRead(BTN_BRAKE_PIN) == LOW);
  static bool btn7SawChord = false;
  static bool lastBrakeState = false;
  if (brakeBtn && !lastBrakeState) {
    btn7SawChord = false;
  }
  uint32_t nowUs = micros();
  uint32_t curGpio = GPIO.in;
  int rawClk  = (curGpio >> ENC_CLK_PIN) & 1;
  int rawDt17 = (curGpio >> ENC_DT_PIN) & 1;
  int rawDt10 = (curGpio >> ENC_DT_ALT_PIN) & 1;
  int rawSw   = (curGpio >> ENC_SW_PIN) & 1;
  int activeDt = readActiveDt(curGpio);

  if (telemetry.encMode != 2) {
    pollJogEncoder(curGpio, nowUs);
  }

  int32_t delta = 0;
  portENTER_CRITICAL(&encMux);
  delta = encDelta;
  encDelta = 0;
  portEXIT_CRITICAL(&encMux);

  if (delta != 0) {
    const char* mStr = (telemetry.encMode == 0 ? "Jog" : (telemetry.encMode == 1 ? "3-Way" : "Cont"));
    Serial.printf("[ENC] CLK:%d DT:%d (IO%u) Step:%ld Mode:%s\n",
                  rawClk, activeDt, activeDtPinDetected, (long)delta, mStr);
    haptics.play(FX_TICK);
    if (ui.inMenu) {
      if (delta > 0) ui.menuNext(telemetry);
      else ui.menuPrev(telemetry);
    } else if (telemetry.devMode == DEV_ARM) {
      // 6-DOF Robotic Arm:
      if (brakeBtn) {
        // Holding Trigger IO7 + Knob: Orbit 3D arm model in real time for 360-degree inspection
        telemetry.armCamYaw = fmodf(telemetry.armCamYaw + (float)delta * 8.0f + 360.0f, 360.0f);
      } else if (telemetry.armCtrlMode == ARM_CTRL_PRESETS) {
        telemetry.armPresetIdx = (telemetry.armPresetIdx + (delta > 0 ? 1 : 6)) % 7;
        for (int i = 0; i < 6; i++) {
          telemetry.armTargetDeg[i] = ARM_PRESETS[telemetry.armPresetIdx][i];
          telemetry.armJointsDeg[i] = telemetry.armTargetDeg[i];
        }
        ArmNode3D p0, p1, p2, p3, p4, p5, cL, cR;
        ArmRenderer::computeFK(telemetry.armJointsDeg, p0, p1, p2, p3, p4, p5, cL, cR);
        telemetry.armTcpMm[0] = p5.x; telemetry.armTcpMm[1] = p5.y; telemetry.armTcpMm[2] = p5.z;
        sendArmJointPacket(telemetry.armTargetDeg, 45, ARM_FLAG_ENABLE_POWER | ARM_FLAG_GRAVITY_COMP | ARM_FLAG_WRIST_STAB | ARM_FLAG_GRIP_COMPLY);
      } else {
        // Immediate local kinematic feedback: Knob jogs active joint angle across all arm views
        uint8_t aj = (telemetry.armCtrlMode == ARM_CTRL_CARTESIAN && telemetry.armActiveJoint == 0) ? 2 : (telemetry.armActiveJoint % 6);
        float step = 1.0f;
        float prevVal = telemetry.armTargetDeg[aj];
        float minVal = (aj == 5 ? 0.0f : -90.0f);
        float maxVal = (aj == 5 ? 80.0f : 90.0f);
        telemetry.armTargetDeg[aj] = constrain(telemetry.armTargetDeg[aj] + (float)delta * step, minVal, maxVal);
        if ((telemetry.armTargetDeg[aj] == minVal || telemetry.armTargetDeg[aj] == maxVal) && telemetry.armTargetDeg[aj] != prevVal) {
          haptics.play(FX_REACH_BOUNDARY);
        }
        telemetry.armJointsDeg[aj] = telemetry.armTargetDeg[aj];
        ArmNode3D p0, p1, p2, p3, p4, p5, cL, cR;
        ArmRenderer::computeFK(telemetry.armJointsDeg, p0, p1, p2, p3, p4, p5, cL, cR);
        telemetry.armTcpMm[0] = p5.x; telemetry.armTcpMm[1] = p5.y; telemetry.armTcpMm[2] = p5.z;
        sendArmJointPacket(telemetry.armTargetDeg, 35, ARM_FLAG_ENABLE_POWER | ARM_FLAG_GRAVITY_COMP | ARM_FLAG_WRIST_STAB | ARM_FLAG_GRIP_COMPLY);
      }
    } else if (telemetry.devMode == DEV_ROVER2WD) {
      if (brakeBtn && ui.view == VIEW_R2WD_RADAR && telemetry.r2wdTof3dView) {
        btn7SawChord = true;
        telemetry.r2wdTofAzDeg += (float)delta * 10.0f;
        while (telemetry.r2wdTofAzDeg > 180.0f) telemetry.r2wdTofAzDeg -= 360.0f;
        while (telemetry.r2wdTofAzDeg < -180.0f) telemetry.r2wdTofAzDeg += 360.0f;
        Serial.printf("[2WD] 3D ToF Orbit Az=%.0f deg\n", telemetry.r2wdTofAzDeg);
      } else {
        telemetry.r2wdMaxPwmPct = constrain((int)telemetry.r2wdMaxPwmPct + (delta > 0 ? 5 : -5), 15, 95);
        r2wdLocalPwmUntil = now + 800;
        if (!telemetry.r2wdLinked) r2wdLocalPwmPending = true;
        Serial.printf("[2WD] Max PWM Cap: %u%%\n", telemetry.r2wdMaxPwmPct);
      }
    } else {
      if (ui.view == VIEW_ATTITUDE) {
        // On the Rover 3D HUD Screen: Turn knob to smoothly rotate the 3D rover 360 degrees for inspection
        telemetry.inspectYaw += (float)delta * 10.0f;
        while (telemetry.inspectYaw >= 360.0f) telemetry.inspectYaw -= 360.0f;
        while (telemetry.inspectYaw < 0.0f) telemetry.inspectYaw += 360.0f;
      }
      // Real-time Rover Spin Command based on encoder turns:
      // Clockwise (+delta) -> spin right (+z); Counter-clockwise (-delta) -> spin left (-z)
      int spinPower = constrain((int)telemetry.speedLimit, 45, 85);
      encSpinZ = (delta > 0) ? spinPower : -spinPower;
      unsigned long spinDurationMs = (unsigned long)(abs(delta) * 180);
      encSpinUntil = max(now, encSpinUntil) + spinDurationMs;
      if (encSpinUntil > now + 650) encSpinUntil = now + 650;
      sendPacket(PKT_DRIVE, 0, 0, encSpinZ, 0, 0);
      Serial.printf("[ENC] Realtime Spin: dir=%s, pwr=%d, durMs=%lu\n",
                    (delta > 0 ? "CW" : "CCW"), (int)encSpinZ, (unsigned long)(encSpinUntil - now));
    }
  }

  // Periodic encoder hardware diagnostics every 1000ms
  static unsigned long lastEncDiag = 0;
  if (now - lastEncDiag >= 1000) {
    lastEncDiag = now;
    const char* mStr = (telemetry.encMode == 0 ? "Jog/Spring" : (telemetry.encMode == 1 ? "3-Way Sw" : "Cont"));
    Serial.printf("[ENC] Diagnostic: CLK(16):%d DT(17):%d DT_ALT(10):%d SW(18):%d | Active:IO%u dtHigh:%u Mode:%s JogSt:%d Armed:%u | Steps:%ld | Hits:%lu (ClkF:%lu DtF:%lu)\n",
                  rawClk, rawDt17, rawDt10, rawSw, activeDtPinDetected, encDtSeenHigh ? 1u : 0u,
                  mStr, jogState, jogArmed ? 1u : 0u, (long)encTotalSteps, (unsigned long)encRawHits,
                  (unsigned long)encClkFallHits, (unsigned long)encDtFallHits);
    if (rawDt17 == 0 && activeDtPinDetected == ENC_DT_PIN && !encDtSeenHigh) {
      Serial.println("[ENC] WARNING: IO17 stuck LOW (onboard 10k R6)! Move DT wire to IO10 (P1 Pin 10) or add 1k pullup to 3V3.");
    }
  }

  // 4. Encoder Push Button (IO18):
  // - Press & hold >= 380ms: immediately opens/closes Settings Menu with FX_DOUBLE_CLICK
  // - Short release (< 380ms):
  //     In menu -> selects/adjusts highlighted parameter
  //     Outside menu -> cycles views (Attitude -> Map -> Sensors -> Drive)
  static bool lastEncSw = HIGH;
  static unsigned long encDownAt = 0;
  static bool longPressHandled = false;
  bool encSw = (rawSw == 0) ? LOW : HIGH;

  if (lastEncSw == HIGH && encSw == LOW) {
    encDownAt = now;
    longPressHandled = false;
  }

  // Active trigger WHILE holding knob down (no guessing when to release)
  if (encSw == LOW && !longPressHandled && (now - encDownAt >= 380)) {
    longPressHandled = true;
    ui.toggleMenu(telemetry);
    haptics.play(FX_DOUBLE_CLICK);
    Serial.printf("[REMOTE] Menu toggled via Knob Long-Press (inMenu=%d)\n", ui.inMenu);
  }

  // Short click action upon release
  if (lastEncSw == LOW && encSw == HIGH) {
    if (!longPressHandled && (now - encDownAt > 20)) {
      if (ui.inMenu) {
        haptics.play(FX_CLICK);
        int act = ui.menuSelect(telemetry);
        handleMenuAction(act);
      } else if (ui.view == VIEW_ATTITUDE && fabsf(telemetry.inspectYaw) > 0.1f) {
        telemetry.inspectYaw = 0.0f;
        localYaw = 0.0f;
        qmi.calibrateZero();
        filteredPitch = 0.0f;
        filteredRoll = 0.0f;
        haptics.play(FX_DOUBLE_CLICK);
        Serial.println("[ENC] 360 Inspection Yaw & IMU Reset to 0 deg");
      } else if (telemetry.devMode == DEV_ROVER2WD && ui.view == VIEW_R2WD_RADAR && brakeBtn) {
        btn7SawChord = true;
        telemetry.r2wdTof3dView = !telemetry.r2wdTof3dView;
        haptics.play(FX_CLICK);
        Serial.printf("[2WD] ToF Radar View: %s\n", telemetry.r2wdTof3dView ? "3D 64-RAY" : "8x8 GRID");
      } else {
        ui.nextView(telemetry.devMode);
        qmi.calibrateZero();
        filteredPitch = 0.0f;
        filteredRoll = 0.0f;
        haptics.play(FX_CLICK);
      }
    }
  }
  lastEncSw = encSw;
  if (telemetry.hasTelem && now - telemetry.lastTelemMs > 1500) telemetry.hasTelem = false;
  if (telemetry.armLinked && now - telemetry.lastArmTelemMs > 1500) telemetry.armLinked = false;

  // 5. Joystick Menu Navigation (Active only when ui.inMenu is true)
  static unsigned long joyNavLastMoveMs = 0;
  static unsigned long joyNavFirstMoveMs = 0;
  static bool joyNavNeutral = true;
  const unsigned long JOY_REPEAT_FIRST_DELAY = 380; // ms before auto-repeat begins
  const unsigned long JOY_REPEAT_INTERVAL = 180;    // ms repeat interval while held

  if (ui.inMenu) {
    int rawX = analogRead(JOY_X_PIN);
    int rawY = analogRead(JOY_Y_PIN);
    float nx = (float)(rawX - joyCenterX) / JOY_ACTIVE_SPAN;
    float ny = (float)(joyCenterY - rawY) / JOY_ACTIVE_SPAN; // Stick UP: ny > 0, Stick DOWN: ny < 0

    bool stickDeflected = (fabsf(ny) > 0.50f || fabsf(nx) > 0.50f);

    if (stickDeflected) {
      bool canMove = false;
      if (joyNavNeutral) {
        canMove = true;
        joyNavNeutral = false;
        joyNavFirstMoveMs = now;
        joyNavLastMoveMs = now;
      } else if (now - joyNavFirstMoveMs >= JOY_REPEAT_FIRST_DELAY && now - joyNavLastMoveMs >= JOY_REPEAT_INTERVAL) {
        canMove = true;
        joyNavLastMoveMs = now;
      }

      if (canMove) {
        if (fabsf(ny) >= fabsf(nx)) {
          // Stick UP / DOWN: moves selection between menu items
          if (ny > 0) {
            ui.menuPrev(telemetry);
            haptics.play(FX_TICK);
            Serial.printf("[MENU-JOY] Stick UP -> Item: %d\n", ui.menuIndex);
          } else {
            ui.menuNext(telemetry);
            haptics.play(FX_TICK);
            Serial.printf("[MENU-JOY] Stick DOWN -> Item: %d\n", ui.menuIndex);
          }
        } else {
          // Stick LEFT / RIGHT: adjusts parameters
          int dir = (nx > 0) ? +1 : -1;
          int act = ui.menuAdjust(telemetry, dir);
          handleMenuAction(act);
          haptics.play(FX_TICK);
          Serial.printf("[MENU-JOY] Stick %s -> Adjust Item %d (act=%d)\n",
                        (dir > 0 ? "RIGHT" : "LEFT"), ui.menuIndex, act);
        }
      }
    } else if (fabsf(nx) < 0.20f && fabsf(ny) < 0.20f) {
      // Hysteresis release: re-arms single-click deflection
      joyNavNeutral = true;
    }
  }

  // 5b. Joystick Button (IO6):
  // - In Menu: Confirms / Selects / Toggles current menu item (same as IO18)
  // - Long Press (>= 400ms): Toggles Settings Menu
  // - Short Click outside Menu: Cycles Primary Drive Modes (Normal -> Sport -> Tank -> Crawl -> Normal)
  static bool lastJoySw = HIGH;
  static unsigned long joySwDownAt = 0;
  static bool joyLongPressHandled = false;
  bool joySw = digitalRead(JOY_SW_PIN);

  if (lastJoySw == HIGH && joySw == LOW) {
    joySwDownAt = now;
    joyLongPressHandled = false;
  }

  // Long press while holding stick button down
  if (joySw == LOW && !joyLongPressHandled && (now - joySwDownAt >= 400)) {
    joyLongPressHandled = true;
    ui.toggleMenu(telemetry);
    haptics.play(FX_DOUBLE_CLICK);
    Serial.printf("[REMOTE] Menu toggled via Joystick Button Long-Press (inMenu=%d)\n", ui.inMenu);
  }

  // Release action for short click
  if (lastJoySw == LOW && joySw == HIGH) {
    if (!joyLongPressHandled && (now - joySwDownAt > 20)) {
      if (ui.inMenu) {
        haptics.play(FX_CLICK);
        int act = ui.menuSelect(telemetry);
        handleMenuAction(act);
        Serial.printf("[MENU-JOY] Confirmed Item %d via Joystick Button (IO6)\n", ui.menuIndex);
      } else if (telemetry.devMode == DEV_ARM) {
        if (telemetry.armCtrlMode == ARM_CTRL_PRESETS) {
          uint8_t pIdx = telemetry.armPresetIdx % 7;
          for (int i = 0; i < 6; i++) telemetry.armTargetDeg[i] = ARM_PRESETS[pIdx][i];
          sendArmJointPacket(telemetry.armTargetDeg, 45, ARM_FLAG_ENABLE_POWER | ARM_FLAG_GRAVITY_COMP | ARM_FLAG_WRIST_STAB | ARM_FLAG_GRIP_COMPLY);
          haptics.play(FX_SUCCESS);
          Serial.printf("[ARM] Executed Preset %d via Joystick Button\n", pIdx);
        } else if (ui.view == VIEW_ARM_JOINTS || telemetry.armCtrlMode == ARM_CTRL_JOINT) {
          telemetry.armActiveJoint = (telemetry.armActiveJoint + 1) % 6;
          haptics.play(FX_CLICK);
          Serial.printf("[ARM] Selected Joint via Joystick Button: J%d\n", telemetry.armActiveJoint + 1);
        } else if (ui.view == VIEW_ARM_CONTROL) {
          telemetry.armCtrlMode = (telemetry.armCtrlMode + 1) % 4;
          haptics.play(FX_CLICK);
          Serial.printf("[ARM] Control Mode cycled to: %d\n", telemetry.armCtrlMode);
        } else {
          telemetry.armActiveJoint = (telemetry.armActiveJoint + 1) % 6;
          haptics.play(FX_CLICK);
          Serial.printf("[ARM] Selected Joint via Joystick Button: J%d\n", telemetry.armActiveJoint + 1);
        }
      } else if (telemetry.devMode == DEV_ROVER2WD) {
        telemetry.r2wdEStop = false;
        telemetry.r2wdReturnHome = false;
        switch (telemetry.r2wdMode) {
          case R2WD_MODE_MANUAL:    telemetry.r2wdMode = R2WD_MODE_SCURVE; break;
          case R2WD_MODE_SCURVE:    telemetry.r2wdMode = R2WD_MODE_AUTO_MAP; break;
          case R2WD_MODE_AUTO_MAP:  telemetry.r2wdMode = R2WD_MODE_SEMI_AUTO; break;
          case R2WD_MODE_SEMI_AUTO: telemetry.r2wdMode = R2WD_MODE_ROS2_NAV; break;
          case R2WD_MODE_ROS2_NAV:  telemetry.r2wdMode = R2WD_MODE_TABLE; break;
          default:                  telemetry.r2wdMode = R2WD_MODE_MANUAL; break;
        }
        r2wdModeAuthoritativeUntil = now + 1200;
        if (!telemetry.r2wdLinked) r2wdLocalModePending = true;
        haptics.play(FX_MODE_SWITCH);
        savePreferences();
        Serial.printf("[2WD] Mode switched via Joystick SW to: %u\n", telemetry.r2wdMode);
      } else {
        uint8_t nextMode;
        switch (telemetry.roverMode) {
          case MODE_NORMAL: nextMode = MODE_SPORT; break;
          case MODE_SPORT:  nextMode = MODE_TANK; break;
          case MODE_TANK:   nextMode = MODE_CRAWL; break;
          case MODE_CRAWL:  nextMode = MODE_AUTO; break;
          case MODE_AUTO:   nextMode = MODE_NORMAL; break;
          default:          nextMode = MODE_NORMAL; break;
        }
        telemetry.roverMode = nextMode;
        telemetry.semiAuto = (nextMode == MODE_AUTO);
        modeLockUntil = millis() + 800;
        sendPacket(PKT_MODE, 0, 0, 0, 0, 0);
        savePreferences();
        Serial.printf("[REMOTE] Mode switched via Joystick Button to: %d\n", nextMode);
      }
    }
  }
  lastJoySw = joySw;

  // 6. Push Buttons: IO7 = Active Brake / 2WD E-STOP, IO8 = Full Throttle / Dead-man / Claw / Arm E-STOP
  brakeBtn = (digitalRead(BTN_BRAKE_PIN) == LOW);
  bool throttleBtn = (digitalRead(BTN_THROTTLE_PIN) == LOW);

  static bool lastThrottleState = false;

  // In Arm mode:
  // Button 2 (IO8) short click toggles claw open (0%) <-> closed (75%)!
  // Button 2 (IO8) long press (>= 500ms) triggers ARM E-STOP!
  static unsigned long btn8DownAt = 0;
  static bool btn8LongHandled = false;
  if (!lastThrottleState && throttleBtn) {
    btn8DownAt = now;
    btn8LongHandled = false;
  }
  if (throttleBtn && !btn8LongHandled && (now - btn8DownAt >= 500) && telemetry.devMode == DEV_ARM) {
    btn8LongHandled = true;
    telemetry.isEStop = !telemetry.isEStop;
    uint8_t flags = telemetry.isEStop ? 0x00 : (ARM_FLAG_ENABLE_POWER | ARM_FLAG_GRAVITY_COMP | ARM_FLAG_WRIST_STAB | ARM_FLAG_GRIP_COMPLY);
    sendArmCartPacket(0, 0, 0, 0, 0, (uint8_t)lroundf(telemetry.armTargetDeg[5]*100.0f/80.0f), flags);
    haptics.play(FX_IMPACT);
    Serial.println("[ARM] Emergency Stop Toggled via IO8 Long-Press!");
  }
  if (lastThrottleState && !throttleBtn && telemetry.devMode == DEV_ARM) {
    if (!btn8LongHandled && (now - btn8DownAt > 20)) {
      // Toggle gripper claw
      if (telemetry.armTargetDeg[5] > 40.0f) telemetry.armTargetDeg[5] = 5.0f; // Open
      else telemetry.armTargetDeg[5] = 68.0f; // Close
      telemetry.armJointsDeg[5] = telemetry.armTargetDeg[5];
      uint8_t gripPct = (uint8_t)lroundf(telemetry.armTargetDeg[5] * 100.0f / 80.0f);
      uint8_t flags = ARM_FLAG_ENABLE_POWER | ARM_FLAG_GRAVITY_COMP | ARM_FLAG_WRIST_STAB | ARM_FLAG_GRIP_COMPLY;
      sendArmCartPacket(0, 0, 0, 0, 0, gripPct, flags);
      sendArmJointPacket(telemetry.armTargetDeg, 45, flags);
      haptics.play(FX_CLICK);
      Serial.printf("[ARM] Gripper toggled to %.0f deg (%d%%)\n", telemetry.armTargetDeg[5], gripPct);
    }
  }

  // Quick device mode toggle chord: Holding Button 1 (IO7) + Button 2 (IO8) >= 600ms cycles MECANUM -> ARM -> 2WD!
  static unsigned long btnChordDownAt = 0;
  static bool btnChordHandled = false;
  bool isChordActive = (brakeBtn && throttleBtn);
  if (isChordActive) {
    btn7SawChord = true;
  }
  if (!isChordActive) {
    btnChordDownAt = now;
    btnChordHandled = false;
  } else if (!btnChordHandled && (now - btnChordDownAt >= 600)) {
    btnChordHandled = true;
    telemetry.devMode = (telemetry.devMode + 1) % DEV_COUNT;
    ui.setDeviceMode(telemetry.devMode);
    if (telemetry.devMode == DEV_ROVER2WD && !telemetry.r2wdLinked) {
      r2wdHopCh = 1;
      last2wdChanHop = now;
      setWifiChannelSafe(1, now);
    }
    haptics.play(FX_MODE_SWITCH);
    savePreferences();
    Serial.printf("[REMOTE] Device Mode switched via Button Chord (IO7+IO8) to: %s\n",
                  telemetry.devMode == DEV_ARM ? "ARM 6-DOF" : (telemetry.devMode == DEV_ROVER2WD ? "2WD ROVER" : "ROVER MECANUM"));
  }

  if (brakeBtn && !lastBrakeState && telemetry.devMode == DEV_ROVER) {
    sendPacket(PKT_STOP, 0, 0, 0, 0, 0); // Immediate dynamic brake stop
  }
  if (brakeBtn && !lastBrakeState && telemetry.devMode == DEV_ROVER2WD && !ui.inMenu) {
    if (now - lastChanSwitchMs >= 25UL) {
      send2wdPacket(0, 0, telemetry.r2wdEStop ? R2WD_S3_FLAG_ESTOP : 0);
    }
  }
  if (!brakeBtn && lastBrakeState && telemetry.devMode == DEV_ROVER2WD && !btn7SawChord && !ui.inMenu) {
    telemetry.r2wdEStop = !telemetry.r2wdEStop;
    r2wdModeAuthoritativeUntil = now + 1200;
    if (!telemetry.r2wdLinked) r2wdLocalModePending = true;
    if (telemetry.r2wdEStop) {
      telemetry.r2wdReturnHome = false;
      if (now - lastChanSwitchMs >= 25UL) {
        send2wdPacket(0, 0, R2WD_S3_FLAG_ESTOP);
      }
      haptics.play(FX_ESTOP);
      Serial.println("[2WD] E-STOP LATCHED via IO7");
    } else {
      haptics.play(FX_DOUBLE_CLICK);
      Serial.println("[2WD] E-STOP CLEARED via IO7");
    }
  }
  lastBrakeState = brakeBtn;
  lastThrottleState = throttleBtn;

  telemetry.isBrake = brakeBtn;
  telemetry.isTurbo = throttleBtn;

  // 7. Read Drive Commands
  int8_t cmdX = 0, cmdY = 0, cmdZ = 0;
  uint8_t flags = 0;

  // Ramp variables lifted out of Air Remote branch so menu/brake/E-Stop always resets slew momentum
  static float airRampY = 0.0f;
  static float airRampTurn = 0.0f;
  static unsigned long lastAirRampTime = 0;

  if (ui.inMenu) {
    // Menu active: rover clamped to 0 stop for safety
    cmdX = 0;
    cmdY = 0;
    cmdZ = 0;
    telemetry.deadmanEngaged = false;
    airRampY = 0.0f;
    airRampTurn = 0.0f;
    lastAirRampTime = now;
  } else if ((brakeBtn && (telemetry.devMode == DEV_ROVER || telemetry.devMode == DEV_ROVER2WD)) ||
             (telemetry.devMode == DEV_ROVER2WD && telemetry.r2wdEStop)) {
    // Dynamic brake / E-STOP zeroes all drive commands
    cmdX = 0;
    cmdY = 0;
    cmdZ = 0;
    telemetry.deadmanEngaged = false;
    airRampY = 0.0f;
    airRampTurn = 0.0f;
    lastAirRampTime = now;
  } else if (telemetry.ctrlSource == CTRL_AIR_REMOTE) {
    // ---------------- Fine-tuned IMU Air Tilt Motion Engine ----------------
    // Push-to-Gyrate Switch: IO8 acts as active deadman clutch switch.
    telemetry.deadmanEngaged = throttleBtn;

    if (!throttleBtn) {
      // Clutched / Stopped: immediately discharge ramp to zero
      airRampY = 0.0f;
      airRampTurn = 0.0f;
      lastAirRampTime = now;
      cmdX = 0;
      cmdY = 0;
      cmdZ = 0;
    } else {
      // Push-to-Gyrate clutch active! Gradual progressive speed buildup
      float dtRamp = (now - lastAirRampTime) / 1000.0f;
      lastAirRampTime = now;
      if (dtRamp <= 0.0f || dtRamp > 0.1f) dtRamp = 0.02f;

      float pDeg = telemetry.ctrlPitchDeg;
      float rDeg = telemetry.ctrlRollDeg;

      // User selectable Air Gyro Axis mapping:
      float throtDeg = pDeg;
      float steerDeg = -rDeg;
      if (telemetry.airAxis == 1) {
        throtDeg = rDeg;
        steerDeg = -pDeg;
      } else if (telemetry.airAxis == 2) {
        throtDeg = -pDeg;
        steerDeg = -rDeg;
      } else if (telemetry.airAxis == 3) {
        throtDeg = pDeg;
        steerDeg = rDeg;
      } else if (telemetry.airAxis == 4) {
        throtDeg = -pDeg;
        steerDeg = rDeg;
      } else if (telemetry.airAxis == 5) {
        throtDeg = -rDeg;
        steerDeg = pDeg;
      }

      // Ergonomic deadzone (filters hand tremor) and comfortable wrist tilt range
      const float DEADBAND_DEG = 9.0f;
      const float MAX_TILT_DEG = 45.0f;

      // Throttle mapping (Forward / Reverse) with progressive cubic easing (u^3):
      float effThrot = 0.0f;
      if (fabsf(throtDeg) > DEADBAND_DEG) {
        float u = (fabsf(throtDeg) - DEADBAND_DEG) / (MAX_TILT_DEG - DEADBAND_DEG);
        u = constrain(u, 0.0f, 1.0f);
        float eased = u * u * u;
        effThrot = (throtDeg > 0 ? 1.0f : -1.0f) * eased;
      }

      // Steering / Strafe / Tank Pivot mapping with progressive cubic easing:
      float effTurn = 0.0f;
      if (fabsf(steerDeg) > DEADBAND_DEG) {
        float u = (fabsf(steerDeg) - DEADBAND_DEG) / (MAX_TILT_DEG - DEADBAND_DEG);
        u = constrain(u, 0.0f, 1.0f);
        float eased = u * u * u;
        effTurn = (steerDeg > 0 ? 1.0f : -1.0f) * eased;
      }

      // 2WD uses r2wdMaxPwmPct on rover side rather than hidden Mecanum speedLimit
      float spdFactor = (telemetry.devMode == DEV_ROVER2WD) ? 1.0f : (telemetry.speedLimit / 100.0f);
      float targetY = effThrot * 100.0f * spdFactor;
      float targetTurn = effTurn * 100.0f * spdFactor;

      float rampUpStep = 24.0f * dtRamp;
      float rampDownStep = 150.0f * dtRamp;
      float rampUpTurnStep = 28.0f * dtRamp;
      float rampDownTurnStep = 150.0f * dtRamp;

      if (fabsf(targetY) > fabsf(airRampY)) {
        if (targetY > airRampY) airRampY = min(targetY, airRampY + rampUpStep);
        else airRampY = max(targetY, airRampY - rampUpStep);
      } else {
        if (targetY > airRampY) airRampY = min(targetY, airRampY + rampDownStep);
        else airRampY = max(targetY, airRampY - rampDownStep);
      }

      if (fabsf(targetTurn) > fabsf(airRampTurn)) {
        if (targetTurn > airRampTurn) airRampTurn = min(targetTurn, airRampTurn + rampUpTurnStep);
        else airRampTurn = max(targetTurn, airRampTurn - rampUpTurnStep);
      } else {
        if (targetTurn > airRampTurn) airRampTurn = min(targetTurn, airRampTurn + rampDownTurnStep);
        else airRampTurn = max(targetTurn, airRampTurn - rampDownTurnStep);
      }

      int finalY = (int)roundf(airRampY);
      int finalTurn = (int)roundf(airRampTurn);

      if (telemetry.devMode == DEV_ROVER2WD || telemetry.roverMode == MODE_TANK) {
        cmdY = constrain(finalY, -100, 100);
        cmdZ = constrain(finalTurn, -100, 100);
        cmdX = 0;
      } else {
        cmdY = constrain(finalY, -100, 100);
        cmdX = constrain(finalTurn, -100, 100);
        cmdZ = 0;
      }
    }
  } else {
    // Standard Analog Joystick Mode (VRx on GPIO 2, VRy on GPIO 4)
    telemetry.deadmanEngaged = false;
    airRampY = 0.0f;
    airRampTurn = 0.0f;
    lastAirRampTime = now;
    int rawX = analogRead(JOY_X_PIN);
    int rawY = analogRead(JOY_Y_PIN);

    // Normalize around calibrated center using responsive nominal active span
    float nx = (float)(rawX - joyCenterX) / JOY_ACTIVE_SPAN;
    // Invert Y so pushing stick forward (up) produces positive forward velocity
    float ny = (float)(joyCenterY - rawY) / JOY_ACTIVE_SPAN;

    nx = constrain(nx, -1.0f, 1.0f);
    ny = constrain(ny, -1.0f, 1.0f);

    // Deadzone filter from user setting
    float deadzone = constrain(telemetry.deadzonePct / 100.0f, 0.02f, 0.20f);
    if (fabsf(nx) < deadzone) nx = 0.0f;
    else nx = (nx > 0 ? 1.0f : -1.0f) * (fabsf(nx) - deadzone) / (1.0f - deadzone);

    if (fabsf(ny) < deadzone) ny = 0.0f;
    else ny = (ny > 0 ? 1.0f : -1.0f) * (fabsf(ny) - deadzone) / (1.0f - deadzone);

    // Apply user configurable expo curve
    float expo = constrain(telemetry.expoPct / 100.0f, 0.0f, 0.85f);
    nx = applyExpo(nx, expo);
    ny = applyExpo(ny, expo);

    int16_t trimX = (telemetry.devMode == DEV_ROVER2WD) ? 0 : telemetry.trimStrafe;
    int16_t trimY = (telemetry.devMode == DEV_ROVER2WD) ? 0 : telemetry.trimFwd;
    int16_t trimZ = (telemetry.devMode == DEV_ROVER2WD) ? 0 : telemetry.trimYaw;

    // Full resolution directional commands [-100 .. +100]
    cmdX = constrain((int)roundf(nx * 100.0f) + trimX, -100, 100);
    cmdY = constrain((int)roundf(ny * 100.0f) + trimY, -100, 100);
    cmdZ = constrain((int)trimZ, -100, 100);

    // Clean Boost/Deadman Button (IO8): boosts active stick direction, keeps neutral stick at 0
    if (throttleBtn && (telemetry.devMode == DEV_ROVER || telemetry.devMode == DEV_ROVER2WD)) {
      flags |= FLAG_TURBO;
      float mag = sqrtf(nx * nx + ny * ny);
      if (mag >= 0.08f) {
        cmdX = constrain((int)roundf(nx / mag * 100.0f), -100, 100);
        cmdY = constrain((int)roundf(ny / mag * 100.0f), -100, 100);
      } else {
        cmdX = 0;
        cmdY = 0;
      }
    }

    // Inject Rotary Encoder spin pulse only for Mecanum Rover (2WD uses encoder for Max PWM cap)
    if (telemetry.devMode == DEV_ROVER && now < encSpinUntil && abs(cmdZ) < 15) {
      cmdZ = encSpinZ;
    }
  }

  // Also inject encoder spin in Air Remote mode for Mecanum Rover only
  if (telemetry.devMode == DEV_ROVER && telemetry.ctrlSource == CTRL_AIR_REMOTE && now < encSpinUntil && abs(cmdZ) < 15) {
    cmdZ = encSpinZ;
  }

  if (telemetry.roverMode == MODE_CRAWL) {
    flags |= FLAG_CRAWL;
  }

  telemetry.curX = cmdX;
  telemetry.curY = cmdY;
  telemetry.curZ = cmdZ;

  // 8. Transmit Control Packet (50Hz = every 20ms, or immediately on command change for zero lag)
  if (telemetry.devMode == DEV_ARM) {
    // 6-DOF Robotic Arm Control Transmission (30ms rate)
    static unsigned long lastArmTxTime = 0;
    if (now - lastArmTxTime >= 30) {
      lastArmTxTime = now;
      if (!ui.inMenu && !telemetry.isEStop) {
        uint8_t flags = ARM_FLAG_ENABLE_POWER | ARM_FLAG_GRAVITY_COMP | ARM_FLAG_WRIST_STAB | ARM_FLAG_GRIP_COMPLY;
        uint8_t gripPct = (uint8_t)lroundf(telemetry.armTargetDeg[5] * 100.0f / 80.0f);
        if (telemetry.armCtrlMode == ARM_CTRL_CARTESIAN) {
          int8_t dx = cmdY;
          int8_t dy = cmdX;
          int8_t dz = (now < armCartDzUntil) ? armCartDzRate : 0;
          sendArmCartPacket(dx, dy, dz, 0, 0, gripPct, flags);

          // Immediate local kinematic feedback on screen (both online and offline)
          if (abs(dy) > 4 || abs(dx) > 4 || dz != 0) {
            telemetry.armTargetDeg[0] = constrain(telemetry.armTargetDeg[0] + (float)dy * 0.025f, -90.0f, 90.0f);
            telemetry.armTargetDeg[1] = constrain(telemetry.armTargetDeg[1] + (float)dx * 0.025f, -85.0f, 85.0f);
            if (dz != 0) {
              telemetry.armTargetDeg[2] = constrain(telemetry.armTargetDeg[2] + (float)dz * 0.025f, -90.0f, 90.0f);
            }
            telemetry.armJointsDeg[0] = telemetry.armTargetDeg[0];
            telemetry.armJointsDeg[1] = telemetry.armTargetDeg[1];
            if (dz != 0) telemetry.armJointsDeg[2] = telemetry.armTargetDeg[2];
            ArmNode3D p0, p1, p2, p3, p4, p5, cL, cR;
            ArmRenderer::computeFK(telemetry.armJointsDeg, p0, p1, p2, p3, p4, p5, cL, cR);
            telemetry.armTcpMm[0] = p5.x; telemetry.armTcpMm[1] = p5.y; telemetry.armTcpMm[2] = p5.z;
          }
        } else if (telemetry.armCtrlMode == ARM_CTRL_AIR_TILT) {
          int8_t dp = (int8_t)constrain(telemetry.ctrlPitchDeg * 2.0f, -80.0f, 80.0f);
          int8_t dr = (int8_t)constrain(telemetry.ctrlRollDeg * 2.0f, -80.0f, 80.0f);
          sendArmCartPacket(0, 0, 0, dp, dr, gripPct, flags);
          telemetry.armTargetDeg[3] = constrain(telemetry.ctrlPitchDeg, -85.0f, 85.0f);
          telemetry.armTargetDeg[4] = constrain(telemetry.ctrlRollDeg, -90.0f, 90.0f);
          telemetry.armJointsDeg[3] = telemetry.armTargetDeg[3];
          telemetry.armJointsDeg[4] = telemetry.armTargetDeg[4];
          ArmNode3D p0, p1, p2, p3, p4, p5, cL, cR;
          ArmRenderer::computeFK(telemetry.armJointsDeg, p0, p1, p2, p3, p4, p5, cL, cR);
          telemetry.armTcpMm[0] = p5.x; telemetry.armTcpMm[1] = p5.y; telemetry.armTcpMm[2] = p5.z;
        } else if (telemetry.armCtrlMode == ARM_CTRL_JOINT) {
          // Joint selection via Joy L/R & rapid jog via Joy U/D
          int rawX = analogRead(JOY_X_PIN);
          int rawY = analogRead(JOY_Y_PIN);
          float nx = (float)(rawX - joyCenterX) / JOY_ACTIVE_SPAN;
          float ny = (float)(joyCenterY - rawY) / JOY_ACTIVE_SPAN;

          static bool joyJointLatch = false;
          if (fabsf(nx) > 0.60f) {
            if (!joyJointLatch) {
              joyJointLatch = true;
              if (nx > 0) telemetry.armActiveJoint = (telemetry.armActiveJoint + 1) % 6;
              else telemetry.armActiveJoint = (telemetry.armActiveJoint + 5) % 6;
              haptics.play(FX_CLICK);
              Serial.printf("[ARM] Selected Joint via Joystick: J%d\n", telemetry.armActiveJoint + 1);
            }
          } else if (fabsf(nx) < 0.25f) {
            joyJointLatch = false;
          }

          static unsigned long lastJoyRapidJog = 0;
          if (fabsf(ny) > 0.35f && (now - lastJoyRapidJog >= 80)) {
            lastJoyRapidJog = now;
            uint8_t aj = telemetry.armActiveJoint % 6;
            float step = (ny > 0) ? 3.0f : -3.0f;
            float prevVal = telemetry.armTargetDeg[aj];
            float minVal = (aj == 5 ? 0.0f : -90.0f);
            float maxVal = (aj == 5 ? 80.0f : 90.0f);
            telemetry.armTargetDeg[aj] = constrain(telemetry.armTargetDeg[aj] + step, minVal, maxVal);
            if ((telemetry.armTargetDeg[aj] == minVal || telemetry.armTargetDeg[aj] == maxVal) && telemetry.armTargetDeg[aj] != prevVal) {
              haptics.play(FX_REACH_BOUNDARY);
            } else {
              haptics.play(FX_TICK);
            }
            telemetry.armJointsDeg[aj] = telemetry.armTargetDeg[aj];
            ArmNode3D p0, p1, p2, p3, p4, p5, cL, cR;
            ArmRenderer::computeFK(telemetry.armJointsDeg, p0, p1, p2, p3, p4, p5, cL, cR);
            telemetry.armTcpMm[0] = p5.x; telemetry.armTcpMm[1] = p5.y; telemetry.armTcpMm[2] = p5.z;
            sendArmJointPacket(telemetry.armTargetDeg, 35, flags);
          }
        }
      }
    }
    // Simulation / offline visual mirror: keep digital twin smoothly synchronized
    if (!telemetry.armLinked) {
      for (int i = 0; i < 6; i++) {
        telemetry.armJointsDeg[i] = telemetry.armJointsDeg[i] * 0.80f + telemetry.armTargetDeg[i] * 0.20f;
      }
      ArmNode3D p0, p1, p2, p3, p4, p5, cL, cR;
      ArmRenderer::computeFK(telemetry.armJointsDeg, p0, p1, p2, p3, p4, p5, cL, cR);
      telemetry.armTcpMm[0] = p5.x;
      telemetry.armTcpMm[1] = p5.y;
      telemetry.armTcpMm[2] = p5.z;
    }
  } else if (telemetry.devMode == DEV_ROVER2WD) {
    // 2WD Autonomous Rover ESP-NOW Control Transmission (50Hz, 10ms on change, guarded against mid-hop TX)
    static int16_t prev2wdThr = 0, prev2wdStr = 0;
    static uint8_t prev2wdFlags = 0, prev2wdMode = 255, prev2wdTxPwm = 0;

    int16_t thrPm = 0;
    int16_t strPm = 0;
    if (!ui.inMenu && !telemetry.r2wdEStop && !brakeBtn) {
      if (telemetry.ctrlSource == CTRL_AIR_REMOTE) {
        thrPm = (int16_t)cmdY * 10;
        strPm = (int16_t)cmdZ * 10;
      } else {
        thrPm = (int16_t)cmdY * 10;
        strPm = (int16_t)cmdX * 10;
      }
      if (thrPm == 0 && strPm == 0 && now < pcCmdUntilMs) {
        thrPm = pcCmdThrPm;
        strPm = pcCmdStrPm;
      } else if (thrPm != 0 || strPm != 0) {
        pcCmdUntilMs = 0;
      }
    }

    uint8_t s3Flags = 0;
    if (telemetry.r2wdEStop) s3Flags |= R2WD_S3_FLAG_ESTOP;
    if (throttleBtn) s3Flags |= R2WD_S3_FLAG_DEADMAN_HELD;
    if (telemetry.ctrlSource == CTRL_AIR_REMOTE && telemetry.deadmanEngaged &&
        !ui.inMenu && !telemetry.r2wdEStop && !brakeBtn && (thrPm != 0 || strPm != 0)) {
      s3Flags |= R2WD_S3_FLAG_AIR_GESTURE;
    }
    if (now < r2wdScan360Until) s3Flags |= R2WD_S3_FLAG_360_SCAN;
    if (telemetry.r2wdReturnHome && !telemetry.r2wdEStop) s3Flags |= R2WD_S3_FLAG_RETURN_HOME;
    if (telemetry.r2wdUseMag) s3Flags |= R2WD_S3_FLAG_USE_MAG;
    if (telemetry.r2wdInvLeft) s3Flags |= R2WD_S3_FLAG_INVERT_LEFT;
    if (telemetry.r2wdInvRight) s3Flags |= R2WD_S3_FLAG_INVERT_RIGHT;

    telemetry.r2wdCmdThrPm = thrPm;
    telemetry.r2wdCmdStrPm = strPm;

    uint8_t effMode = r2wdEffMode(thrPm, strPm);
    if (!telemetry.r2wdEStop && effMode == R2WD_MODE_MANUAL &&
        (telemetry.r2wdMode == R2WD_MODE_SCURVE ||
         telemetry.r2wdMode == R2WD_MODE_AUTO_MAP ||
         telemetry.r2wdMode == R2WD_MODE_ROS2_NAV ||
         telemetry.r2wdMode == R2WD_MODE_TABLE)) {
      telemetry.r2wdMode = R2WD_MODE_MANUAL;
      r2wdModeAuthoritativeUntil = now + 1200;
      Serial.println("[2WD] Intentional stick takeover -> MANUAL");
    }

    uint8_t txPwm = (now < r2wdLocalPwmUntil) ? telemetry.r2wdMaxPwmPct : 0u;
    bool changed = (abs(thrPm - prev2wdThr) >= 20 || abs(strPm - prev2wdStr) >= 20 ||
                    s3Flags != prev2wdFlags || effMode != prev2wdMode || txPwm != prev2wdTxPwm);
    bool chSettled = (now - lastChanSwitchMs >= 25UL);
    bool preHopQuiet = false;
    if (!telemetry.r2wdLinked && now > 1500) {
      unsigned long hopInterval = (r2wdHopCh == 1) ? 800UL : 120UL;
      if ((now - last2wdChanHop >= hopInterval) && (hopInterval >= 18UL) && (now - last2wdChanHop >= hopInterval - 18UL)) preHopQuiet = true;
    }
    unsigned long baseInterval = telemetry.r2wdLinked ? 20UL : 100UL;
    if (chSettled && !preHopQuiet &&
        ((changed && (now - last2wdTxTime >= 10UL)) || (now - last2wdTxTime >= baseInterval))) {
      prev2wdThr = thrPm;
      prev2wdStr = strPm;
      prev2wdFlags = s3Flags;
      prev2wdMode = effMode;
      prev2wdTxPwm = txPwm;
      send2wdPacket(thrPm, strPm, s3Flags);
    }
  } else {
    // Mecanum Rover Control Transmission
    static unsigned long lastTxTime = 0;
    static int8_t prevX = 0, prevY = 0, prevZ = 0;
    static uint8_t prevFlags = 0;
    bool isEncSpinning = (now < encSpinUntil);
    bool cmdChanged = (abs(cmdX - prevX) >= 2 || abs(cmdY - prevY) >= 2 || abs(cmdZ - prevZ) >= 2 || flags != prevFlags || isEncSpinning);
    if ((cmdChanged && (now - lastTxTime >= 8)) || (now - lastTxTime >= 20)) {
      lastTxTime = now;
      prevX = cmdX; prevY = cmdY; prevZ = cmdZ; prevFlags = flags;
      if (brakeBtn) {
        sendPacket(PKT_STOP, 0, 0, 0, 0, 0);
      } else {
        sendPacket(PKT_DRIVE, cmdX, cmdY, cmdZ, 0, flags);
      }
    }
  }

  // 9. Update Haptic Engine
  haptics.update();

  // 10. Periodic OTA handle (every 250ms, decoupled from display)
  static unsigned long lastOta = 0;
  if (now - lastOta >= 250) {
    lastOta = now;
    ArduinoOTA.handle();
  }

  // 11. Render Display UI (35 FPS = every 28ms so CPU spends >85% servicing IMU, Encoder, and ESP-NOW)
  static unsigned long lastUiRender = 0;
  if (now - lastUiRender >= 28) {
    lastUiRender = now;
    ui.render(telemetry);
  }
}
