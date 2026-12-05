#pragma once

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define R2WD_ESPNOW_MAGIC          0xA7u
#define R2WD_PKT_S3_CMD            0xE1u
#define R2WD_PKT_ROVER_TELEM       0xE2u
#define R2WD_PKT_ROVER_TOF_GRID    0xE3u
#define R2WD_PKT_ROVER_AUX         0xE4u
#define R2WD_TOF_INVALID_MM        4000u

#define R2WD_AUX_SENS_US_REAR      (1u << 0)
#define R2WD_AUX_SENS_L0X_REAR     (1u << 1)
#define R2WD_AUX_SENS_L0X_LEFT     (1u << 2)
#define R2WD_AUX_SENS_US_FRONT     R2WD_AUX_SENS_L0X_LEFT
#define R2WD_AUX_SENS_L0X_RIGHT    (1u << 3)
#define R2WD_AUX_SENS_CLIFF_REAR   (1u << 4)
#define R2WD_AUX_FLAG_REAR_STOP    (1u << 5)
#define R2WD_S3_RESV_REAR_GUARD_OFF (1u << 0)

typedef enum : uint8_t {
  R2WD_MODE_MANUAL     = 0,
  R2WD_MODE_SCURVE     = 1,
  R2WD_MODE_SEMI_AUTO  = 2,
  R2WD_MODE_ROS2_NAV   = 3,
  R2WD_MODE_BENCH      = 4,
  R2WD_MODE_TABLE      = 5,
  R2WD_MODE_AUTO_MAP   = 6,
  R2WD_MODE_ESTOP      = 255
} R2WDMode;

#define R2WD_S3_FLAG_ESTOP         (1u << 0)
#define R2WD_S3_FLAG_DEADMAN_HELD  (1u << 1)
#define R2WD_S3_FLAG_AIR_GESTURE   (1u << 2)
#define R2WD_S3_FLAG_360_SCAN      (1u << 3)
#define R2WD_S3_FLAG_RETURN_HOME   (1u << 4)
#define R2WD_S3_FLAG_USE_MAG       (1u << 5)
#define R2WD_S3_FLAG_INVERT_LEFT   (1u << 6)
#define R2WD_S3_FLAG_INVERT_RIGHT  (1u << 7)

#define R2WD_STATUS_TOF_OK           (1u << 0)
#define R2WD_STATUS_IMU_OK           (1u << 1)
#define R2WD_STATUS_MAG_OK           (1u << 2)
#define R2WD_STATUS_USE_MAG          (1u << 3)
#define R2WD_STATUS_ESPNOW_READY     (1u << 4)
#define R2WD_STATUS_ENC_DUAL         (1u << 5)
#define R2WD_STATUS_ESTOP_ACTIVE     (1u << 6)
#define R2WD_STATUS_360_SPIN_ACTIVE  (1u << 7)

#pragma pack(push, 1)

typedef struct {
  uint8_t  magic;
  uint8_t  pkt_type;
  uint16_t seq;
  uint8_t  mode;
  uint8_t  flags;
  int16_t  throttle_permille;
  int16_t  steer_permille;
  uint8_t  max_pwm_pct;
  uint8_t  wifi_channel_hint;
  int16_t  air_pitch_cdeg;
  int16_t  air_roll_cdeg;
  uint16_t reserved;
  uint16_t crc16;
} S3ToRoverCmd;

typedef struct {
  uint8_t  magic;
  uint8_t  pkt_type;
  uint16_t seq;
  int32_t  x_mm;
  int32_t  y_mm;
  int16_t  yaw_cdeg;
  uint8_t  mode;
  uint8_t  wifi_channel;
  uint8_t  status_flags;
  uint8_t  battery_pct;
  uint16_t battery_mv;
  int16_t  linear_vel_mms;
  int16_t  angular_vel_dps10;
  uint16_t min_front_mm;
  uint16_t left_clear_mm;
  uint16_t right_clear_mm;
  uint16_t crc16;
} RoverToS3Telemetry;

typedef struct {
  uint8_t  magic;
  uint8_t  pkt_type;
  uint16_t seq;
  uint8_t  resolution;
  uint8_t  imu_i2c_addr;
  uint8_t  mag_i2c_addr;
  uint8_t  i2c_dev_count;
  int16_t  enc_left_ticks_lo;
  int16_t  enc_right_ticks_lo;
  int16_t  pitch_cdeg;
  int16_t  roll_cdeg;
  uint8_t  cells_2cm[64];
  uint16_t crc16;
} RoverToS3TofGrid;

typedef struct {
  uint8_t  magic;
  uint8_t  pkt_type;
  uint16_t seq;
  uint16_t rear_mm;
  uint16_t side_left_mm;
  uint16_t side_right_mm;
  uint8_t  sensor_mask;
  uint8_t  cliff_mask;
  uint16_t reserved;
  uint16_t crc16;
} RoverToS3AuxSensors;

#define R2WD_PC_SOF0               0xA5u
#define R2WD_PC_SOF1               0x5Au
#define R2WD_PC_VER                1u
#define R2WD_PC_PKT_CMD            0x01u
#define R2WD_PC_PKT_TUNING         0x02u

#define R2WD_PC_CMD_ESTOP          (1u << 0)
#define R2WD_PC_CMD_360_SCAN       (1u << 1)
#define R2WD_PC_CMD_ZERO_ODOM      (1u << 2)
#define R2WD_PC_CMD_USE_MAG        (1u << 4)

typedef struct {
  uint8_t  sof0;
  uint8_t  sof1;
  uint8_t  pkt_type;
  uint8_t  version;
  uint32_t seq;
  uint8_t  mode;
  uint8_t  cmd_flags;
  float    linear_vel_mps;
  float    angular_vel_radps;
  int16_t  throttle_permille;
  int16_t  steer_permille;
  uint16_t crc16;
} PcBridgeCmdPkt;

typedef struct {
  uint8_t  sof0;
  uint8_t  sof1;
  uint8_t  pkt_type;
  uint8_t  version;
  uint8_t  max_pwm_pct;
  int8_t   left_trim_pct;
  int8_t   right_trim_pct;
  uint8_t  flags;
  float    scurve_kp;
  float    tof_pitch_deg;
  float    wheel_separation_m;
  uint16_t encoder_slots;
  uint16_t emergency_stop_mm;
  uint8_t  s3_peer_mac[6];
  uint16_t crc16;
} PcBridgeTuningPkt;

#pragma pack(pop)

static inline uint16_t rover2wd_crc16(const uint8_t* data, size_t len) {
  uint16_t crc = 0xFFFFu;
  for (size_t i = 0; i < len; ++i) {
    crc ^= (uint16_t)((uint16_t)data[i] << 8);
    for (uint8_t b = 0; b < 8; ++b) {
      if (crc & 0x8000u) {
        crc = (uint16_t)((crc << 1) ^ 0x1021u);
      } else {
        crc = (uint16_t)(crc << 1);
      }
    }
  }
  return crc;
}

#ifdef __cplusplus
static_assert(sizeof(S3ToRoverCmd) == 20, "S3ToRoverCmd must be 20 bytes");
static_assert(sizeof(RoverToS3Telemetry) == 32, "RoverToS3Telemetry must be 32 bytes");
static_assert(sizeof(RoverToS3TofGrid) == 82, "RoverToS3TofGrid must be 82 bytes");
static_assert(sizeof(RoverToS3AuxSensors) == 16, "RoverToS3AuxSensors must be 16 bytes");
static_assert(sizeof(PcBridgeCmdPkt) == 24, "PcBridgeCmdPkt must be 24 bytes");
static_assert(sizeof(PcBridgeTuningPkt) == 32, "PcBridgeTuningPkt must be 32 bytes");
}
#endif
