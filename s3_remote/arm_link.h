#pragma once
#include <stdint.h>
#include <stddef.h>
#include <string.h>

#ifdef __cplusplus
extern "C" {
#endif

// ==============================================================================
// 6-DOF Robotic Arm Binary Link Protocol (RP2040 <-> ESP32 <-> S3 Remote)
// Compatible with Rover Rig CRC16-CCITT framing (0xAA 0x55 sync @ 921,600 baud)
// ==============================================================================

#define ARM_LINK_SYNC0          0xAA
#define ARM_LINK_SYNC1          0x55
#define ARM_LINK_MAX_PAYLOAD    64
#define ARM_LINK_MAX_FRAME_SIZE (ARM_LINK_MAX_PAYLOAD + 6)
#define ARM_PKT_MAGIC           0xB6
#define ARM_UART0_BAUD          921600
#define ARM_NUM_JOINTS          6

// Joint Indices:
// 0: Base Yaw       (MG946R)
// 1: Shoulder Pitch (MG946R)
// 2: Elbow Pitch    (MG946R)
// 3: Wrist Pitch    (MG90S - Finicky Top Motor 1)
// 4: Wrist Roll     (MG90S - Finicky Top Motor 2)
// 5: Gripper Claw   (SG90  - Anti-Stall Compliant)

enum ArmMsgType : uint8_t {
  ARM_MSG_NONE       = 0x00,
  ARM_MSG_JOINT_CMD  = 0x11, // Target angles (centi-degrees) + duration + flags
  ARM_MSG_CART_CMD   = 0x12, // Target Cartesian delta/pose from S3 Remote
  ARM_MSG_TELEM      = 0x13, // 50Hz RP2040 joint feedback + PWM + torque load
  ARM_MSG_ESTOP      = 0x14, // Immediate emergency stop / limp
  ARM_MSG_HOME       = 0x15, // Smooth minimum-jerk return to Home
  ARM_MSG_CONFIG     = 0x16  // Trim, deadband & gravity comp gains
};

enum ArmState : uint8_t {
  ARM_STATE_IDLE       = 0,
  ARM_STATE_MOVING     = 1,
  ARM_STATE_HOLDING    = 2,
  ARM_STATE_GRIP_COMPLY= 3,
  ARM_STATE_SINGULARITY= 4,
  ARM_STATE_ESTOP      = 5
};

// Command Flags
#define ARM_FLAG_ENABLE_POWER   0x01
#define ARM_FLAG_GRAVITY_COMP   0x02
#define ARM_FLAG_WRIST_STAB     0x04
#define ARM_FLAG_GRIP_COMPLY    0x08
#define ARM_FLAG_FAST_MODE      0x10

// Joint Command Packet (18 bytes)
typedef struct __attribute__((packed)) {
  uint8_t  magic;                        // 0xB6
  int16_t  target_cdeg[ARM_NUM_JOINTS];  // Joint angles in 0.01 deg (-9000..+9000)
  uint16_t move_time_ms;                 // Desired interpolation time (0 = auto velocity limit)
  uint8_t  flags;                        // ARM_FLAG_*
  uint16_t seq;                          // Rolling sequence number
} ArmJointCmdPkt;

// S3 Remote / Joystick / Air-Gesture Delta Command (12 bytes)
typedef struct __attribute__((packed)) {
  uint8_t  magic;        // 0xB6
  int8_t   dx_mm_s;      // Cartesian X velocity (-100..+100 mm/s)
  int8_t   dy_mm_s;      // Cartesian Y velocity (-100..+100 mm/s)
  int8_t   dz_mm_s;      // Cartesian Z velocity (-100..+100 mm/s)
  int8_t   dpitch_deg_s; // Wrist pitch rate (-100..+100 deg/s)
  int8_t   droll_deg_s;  // Wrist roll rate (-100..+100 deg/s)
  uint8_t  grip_pct;     // Gripper target (0..100%)
  uint8_t  flags;        // ARM_FLAG_*
  uint16_t seq;
} ArmCartCmdPkt;

// Telemetry Packet from RP2040 (34 bytes)
typedef struct __attribute__((packed)) {
  uint8_t  magic;                        // 0xB6
  uint8_t  state;                        // ArmState
  int16_t  current_cdeg[ARM_NUM_JOINTS]; // Interpolated actual joint angles (0.01 deg)
  uint16_t pwm_us[ARM_NUM_JOINTS];       // Actual hardware PWM output (500..2500 us)
  int16_t  gravity_ff_us[3];             // Gravity droop feedforward applied on J2, J3, J4
  uint8_t  grip_stalled;                 // 1 if SG90 soft-compliance active
  uint8_t  flags;                        // Active flags
  uint32_t uptime_ms;
} ArmTelemPkt;

enum ArmClawMode : uint8_t {
  ARM_CLAW_POSITIONAL  = 0, // Standard 0..180 deg SG90
  ARM_CLAW_CONT_360    = 1, // Continuous-Rotation 360 SG90 (Timed Velocity Integrator + Auto-Stop)
  ARM_CLAW_DIRECT_STOP = 2  // Calibration Hold at claw_stop_us (1500 + trim_us[5]) to zero creep
};

enum ArmClawJogCmd : int8_t {
  ARM_CLAW_JOG_NONE      =  0,
  ARM_CLAW_JOG_OPEN      = -1, // 120ms open pulse then auto-stop
  ARM_CLAW_JOG_CLOSE     =  1, // 120ms close pulse then auto-stop
  ARM_CLAW_SET_ZERO_OPEN =  2, // Anchor current physical jaw opening as 0.0 deg (0%)
  ARM_CLAW_SET_MAX_CLOSE =  3  // Anchor current physical jaw opening as 80.0 deg (100%)
};

// Calibration & Continuous-Rotation Claw Config Packet (42 bytes)
typedef struct __attribute__((packed)) {
  uint8_t  magic;                        // 0xB6
  int16_t  trim_us[ARM_NUM_JOINTS];      // Center/Stop pulse trim (-350..+350 us); J6 stop = 1500 + trim_us[5]
  uint16_t pwm_min_us[ARM_NUM_JOINTS];   // Min PWM per joint (for J6 360: Open spin PWM, default 1320 us)
  uint16_t pwm_max_us[ARM_NUM_JOINTS];   // Max PWM per joint (for J6 360: Close spin PWM, default 1680 us)
  uint8_t  invert_mask;                  // Bit i = invert direction of joint i
  uint8_t  claw_mode;                    // ArmClawMode (default ARM_CLAW_POSITIONAL = 0)
  uint16_t claw_stroke_ms;               // Full 0..80 deg travel time in ms for 360 SG90 (default 480 ms)
  int8_t   claw_jog_cmd;                 // ArmClawJogCmd (-1=Open, 0=None, +1=Close, 2=ZeroOpen, 3=MaxClose)
} ArmConfigPkt;

// CRC-16/CCITT-FALSE (poly=0x1021, init=0xFFFF)
static inline uint16_t arm_crc16_ccitt(const uint8_t *data, size_t len) {
  uint16_t crc = 0xFFFF;
  for (size_t i = 0; i < len; i++) {
    crc ^= ((uint16_t)data[i] << 8);
    for (uint8_t b = 0; b < 8; b++) {
      if (crc & 0x8000) crc = (uint16_t)((crc << 1) ^ 0x1021);
      else              crc <<= 1;
    }
  }
  return crc;
}

static inline size_t arm_encode_frame(uint8_t msg_type, const void *payload, uint8_t len, uint8_t *out_buf) {
  if (len > ARM_LINK_MAX_PAYLOAD) return 0;
  out_buf[0] = ARM_LINK_SYNC0;
  out_buf[1] = ARM_LINK_SYNC1;
  out_buf[2] = msg_type;
  out_buf[3] = len;
  if (len > 0 && payload != NULL) {
    memcpy(&out_buf[4], payload, len);
  }
  uint16_t crc = arm_crc16_ccitt(&out_buf[2], (size_t)len + 2);
  out_buf[4 + len] = (uint8_t)(crc & 0xFF);
  out_buf[5 + len] = (uint8_t)((crc >> 8) & 0xFF);
  return (size_t)len + 6;
}

typedef struct {
  uint8_t state;
  uint8_t msg_type;
  uint8_t len;
  uint8_t idx;
  uint8_t payload[ARM_LINK_MAX_PAYLOAD];
  uint8_t crc_lo;
} ArmFrameParser;

static inline void arm_parser_init(ArmFrameParser *p) {
  memset(p, 0, sizeof(ArmFrameParser));
}

static inline bool arm_parser_feed(ArmFrameParser *p, uint8_t byte_in) {
  switch (p->state) {
    case 0:
      if (byte_in == ARM_LINK_SYNC0) p->state = 1;
      break;
    case 1:
      if (byte_in == ARM_LINK_SYNC1) p->state = 2;
      else if (byte_in != ARM_LINK_SYNC0) p->state = 0;
      break;
    case 2:
      p->msg_type = byte_in;
      p->state = 3;
      break;
    case 3:
      p->len = byte_in;
      if (p->len > ARM_LINK_MAX_PAYLOAD) {
        p->state = 0;
      } else if (p->len == 0) {
        p->state = 5;
      } else {
        p->idx = 0;
        p->state = 4;
      }
      break;
    case 4:
      p->payload[p->idx++] = byte_in;
      if (p->idx >= p->len) p->state = 5;
      break;
    case 5:
      p->crc_lo = byte_in;
      p->state = 6;
      break;
    case 6: {
      uint16_t rx_crc = (uint16_t)p->crc_lo | ((uint16_t)byte_in << 8);
      uint8_t hdr[2] = {p->msg_type, p->len};
      uint16_t calc = arm_crc16_ccitt(hdr, 2);
      for (uint8_t i = 0; i < p->len; i++) {
        calc ^= ((uint16_t)p->payload[i] << 8);
        for (uint8_t b = 0; b < 8; b++) {
          if (calc & 0x8000) calc = (uint16_t)((calc << 1) ^ 0x1021);
          else               calc <<= 1;
        }
      }
      p->state = 0;
      return (rx_crc == calc);
    }
  }
  return false;
}

#ifdef __cplusplus
}
#endif
