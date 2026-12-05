#pragma once
#include <Arduino.h>
#include <Arduino_GFX_Library.h>
#include <SPI.h>
#include "pin_defs.h"
#include "rover_proto.h"
#include "rover2wd_proto.h"
#include "car_render.h"
#include "arm_render.h"

enum DeviceMode { DEV_ROVER = 0, DEV_ARM, DEV_ROVER2WD, DEV_COUNT };
enum ArmCtrlMode { ARM_CTRL_JOINT = 0, ARM_CTRL_CARTESIAN, ARM_CTRL_AIR_TILT, ARM_CTRL_PRESETS, ARM_CTRL_COUNT };

enum ControlSource { CTRL_JOYSTICK = 0, CTRL_AIR_REMOTE };
enum UiView {
  VIEW_ATTITUDE = 0, VIEW_MAP, VIEW_SENSORS, VIEW_DRIVE, // Mecanum Rover views
  VIEW_ARM_3D, VIEW_ARM_JOINTS, VIEW_ARM_CONTROL,         // Arm views
  VIEW_R2WD_MAP, VIEW_R2WD_SERVER_MAP, VIEW_R2WD_DRIVE, VIEW_R2WD_RADAR, // 2WD Rover views
  VIEW_COUNT
};

enum UiAction {
  ACT_NONE = 0,
  ACT_DEV_TARGET, ACT_ARM_CTRL_MODE, ACT_ARM_SEL_JOINT, ACT_ARM_PRESET,
  ACT_ARM_CAL_ANGLE, ACT_ARM_TRIM_US, ACT_ARM_CLAW_MODE, ACT_ARM_CLAW_STROKE, ACT_ARM_CLAW_JOG,
  ACT_MODE, ACT_SEMI_AUTO, ACT_AUTO_SPEED, ACT_CRASH_PROT, ACT_CTRL, ACT_AIR_AXIS, ACT_SPEED, ACT_DEADZONE, ACT_EXPO,
  ACT_TRIM_FWD, ACT_TRIM_STR, ACT_TRIM_YAW, ACT_GYRO_SMOOTH,
  ACT_BRIGHT, ACT_HAPTICS, ACT_HAPTIC_STR,
  ACT_ENC_MODE, ACT_ENC_REPEAT, ACT_ENC_PIN, ACT_ENC_SENS,
  ACT_CAL_JOY, ACT_CAL_AIR,
  ACT_CAL_LEVEL, ACT_ZERO_YAW,
  ACT_R2WD_MODE, ACT_R2WD_MAX_PWM, ACT_R2WD_SCAN360, ACT_R2WD_RET_HOME, ACT_R2WD_MAG_FUSE,
  ACT_R2WD_INV_L, ACT_R2WD_INV_R, ACT_R2WD_REAR_GUARD, ACT_R2WD_TOF_VIEW,
  ACT_SAVE_SETTINGS, ACT_EXIT
};

struct RemoteTelemetry {
  uint8_t devMode = DEV_ROVER; // 0 = Rover, 1 = 6-DOF Robotic Arm
  float vbat = 4.0f;
  int vbatPct = 95;
  bool linked = false;
  int16_t roverHeading = 0;
  uint8_t roverMode = MODE_TANK;
  uint8_t roverSpeed = 60;
  bool semiAuto = false;
  bool crashProtect = true;
  int8_t curX = 0, curY = 0, curZ = 0;
  bool isTurbo = false, isEStop = false, isBrake = false, deadmanEngaged = false;
  uint8_t ctrlSource = CTRL_JOYSTICK;
  uint8_t airAxis = 0;         // 0=Std(P/R), 1=Swap(R/P), 2=Inv-P, 3=Inv-R, 4=Inv-Both, 5=Swap-Inv
  uint8_t renderMode = 1;      // 1 = CAD 3D Solid (60 FPS fluid), 0 = PBR Digital Twin
  float ctrlPitchDeg = 0.0f;   // Live handheld controller tilt pitch for Air Drive
  float ctrlRollDeg = 0.0f;    // Live handheld controller tilt roll for Air Drive
  float inspectYaw = 0.0f;     // 360-degree inspection rotation on Attitude HUD
  float imuPitchDeg = 0.0f;    // Rover pitch angle from Rover PKT_TELEM quaternion
  float imuRollDeg = 0.0f;     // Rover roll angle from Rover PKT_TELEM quaternion
  float imuYawDeg = 0.0f;      // Rover yaw angle from Rover PKT_TELEM quaternion

  // Finer controller tuning parameters
  uint8_t speedLimit = 50;     // 10% to 100%, 5% steps
  uint8_t autoSpeed = 50;      // 5% to 100%, 5% steps (Auto Navigation speed)
  uint8_t deadzonePct = 6;     // 2% to 20%, 2% steps
  uint8_t expoPct = 45;        // 0% (linear) to 90% (high expo), default 45% for smooth low-speed
  int8_t trimFwd = 0;          // -15% to +15%
  int8_t trimStrafe = 0;       // -15% to +15%
  int8_t trimYaw = 0;          // -15% to +15%
  uint8_t gyroSmoothing = 4;   // 1 to 10
  uint8_t brightness = 80;     // 10% to 100%, 5% steps
  bool hapticsOn = true;
  uint8_t hapticStrength = 70; // 0% to 100%, 10% steps

  // Rotary encoder dedicated parameters
  uint8_t encMode = 0;         // 0=Jog/Spring, 1=3-Way Switch, 2=Continuous
  uint8_t encRepeat = 1;       // 0=Off, 1=Normal (140ms), 2=Fast (80ms), 3=Slow (220ms)
  uint8_t encDtPin = 0;        // 0=Auto-detect, 1=IO10 (ALT), 2=IO17 (Std)
  uint8_t encSens = 0;         // 0=High (1-step), 1=Normal (2-step), 2=Low (4-step)
  uint8_t encRawClk = 1, encRawDt = 1;

  // Rover sensor telemetry (PKT_TELEM)
  bool hasTelem = false;
  unsigned long lastTelemMs = 0;
  Quat q;
  float gyro[3] = {0, 0, 0};   // deg/s
  float acc[3] = {0, 0, 1};    // g
  uint16_t ultraMm = 0, tofMm[2] = {0, 0};
  int16_t wheelMmS[4] = {0, 0, 0, 0};
  float posCm[2] = {0, 0};
  uint8_t calFlags = 0, magCoverage = 0;
  uint8_t autoState = 0;       // Autonomous Navigation State (0..11)

  // 6-DOF Robotic Arm Telemetry & State (Physical Arm Digital Twin)
  bool armLinked = false;
  unsigned long lastArmTelemMs = 0;
  uint8_t armState = 0;        // ArmState (0=IDLE, 1=MOVING, 2=HOLDING, 3=GRIP_COMPLY, 4=SINGULARITY, 5=ESTOP)
  float armJointsDeg[6] = {0.0f, 20.0f, 35.0f, 15.0f, 0.0f, 20.0f};
  float armTargetDeg[6] = {0.0f, 20.0f, 35.0f, 15.0f, 0.0f, 20.0f};
  uint16_t armPwmUs[6] = {1500, 1500, 1500, 1500, 1500, 1500};
  int16_t armGravityFfUs[3] = {0, 0, 0};
  bool armGripStalled = false;
  uint8_t armFlags = 0;
  uint8_t armActiveJoint = 0;  // 0..5 (selected joint for individual jog & calibration)
  uint8_t armCtrlMode = ARM_CTRL_JOINT; // ArmCtrlMode (0=Joint Jog (default), 1=Cartesian, 2=Air Tilt, 3=Presets)
  float armTcpMm[3] = {-28.0f, 0.0f, 395.0f};
  float armCamYaw = 45.0f;     // 3D Arm inspection orbit angle
  float armCamPitch = 24.0f;   // 3D Arm elevation angle
  uint8_t armPresetIdx = 0;

  // Multi-angle Servo Calibration & 360-deg Continuous SG90 Claw Settings
  uint8_t armCalRefIdx = 2;              // 0=-90, 1=-45, 2=0(Center), 3=+45, 4=+90 deg
  int16_t armTrimUs[6] = {0, 0, 0, 0, 0, 0}; // Per-joint trim (-350..+350 us); J6 stop = 1500 + armTrimUs[5]
  uint8_t armClawMode = 1;               // 0=180 Pos, 1=360 Cont Timed (default), 2=360 Stop Cal
  uint16_t armClawStrokeMs = 480;        // Full 0..80 deg stroke duration (ms) for 360 SG90
  int8_t armClawJogCmd = 0;              // -1=Open burst, 0=None, +1=Close burst, 2=Zero Open

  // 2WD Autonomous Rover Telemetry & Control State
  bool r2wdLinked = false;
  unsigned long last2wdTelemMs = 0;
  uint8_t r2wdMode = R2WD_MODE_MANUAL;   // Requested 2WD mode: 0=MANUAL, 1=S-CURVE, 2=EYES-CLOSED, 3=AUTO-NAV
  uint8_t r2wdReportedMode = R2WD_MODE_MANUAL;
  uint8_t r2wdMaxPwmPct = 85;            // 15..95% (default 85%)
  bool r2wdEStop = false;
  bool r2wdReturnHome = false;
  bool r2wdUseMag = false;
  bool r2wdInvLeft = true;               // Left BO motor inverted by default so L+R both drive forward
  bool r2wdInvRight = false;
  bool r2wdRearGuard = true;             // Enable rear collision/cliff reverse stop
  uint8_t r2wdWifiCh = 1;
  uint8_t r2wdStatusFlags = 0;
  int32_t r2wdXmm = 0, r2wdYmm = 0;
  int16_t r2wdYawCdeg = 0;
  uint8_t r2wdBatPct = 0;
  uint16_t r2wdBatMv = 0;
  int16_t r2wdLinMms = 0, r2wdAngDps10 = 0;
  uint16_t r2wdMinFrontMm = R2WD_TOF_INVALID_MM;
  uint16_t r2wdLeftClearMm = R2WD_TOF_INVALID_MM;
  uint16_t r2wdRightClearMm = R2WD_TOF_INVALID_MM;
  int16_t r2wdCmdThrPm = 0, r2wdCmdStrPm = 0;
  uint8_t r2wdGridRes = 64;              // 16 (4x4) or 64 (8x8)
  uint8_t r2wdGrid2cm[64] = {
    255,255,255,255,255,255,255,255, 255,255,255,255,255,255,255,255,
    255,255,255,255,255,255,255,255, 255,255,255,255,255,255,255,255,
    255,255,255,255,255,255,255,255, 255,255,255,255,255,255,255,255,
    255,255,255,255,255,255,255,255, 255,255,255,255,255,255,255,255
  };
  bool r2wdHasGrid = false;
  uint8_t r2wdImuAddr = 0, r2wdMagAddr = 0, r2wdI2cCount = 0, r2wdTofDiag = 0;
  int16_t r2wdEncLeft = 0, r2wdEncRight = 0;
  int16_t r2wdPitchCdeg = 0, r2wdRollCdeg = 0;
  uint16_t r2wdRearMm = R2WD_TOF_INVALID_MM;
  uint16_t r2wdSideLeftMm = R2WD_TOF_INVALID_MM;
  uint16_t r2wdSideRightMm = R2WD_TOF_INVALID_MM;
  uint8_t r2wdAuxMask = 0;
  uint8_t r2wdCliffMask = 0;
  bool r2wdTof3dView = true;             // Default ToF radar to Tim's 3D 64-ray perspective view
  float r2wdTofAzDeg = -40.0f;
  float r2wdTofElDeg = 22.0f;

  // Auto-downloaded 2D/3D Server Map (64x64 2-bit packed from /api/s3_map)
  bool srvWifiConnected = false;
  bool srvMapValid = false;
  uint32_t srvMapUpdatedMs = 0;
  int16_t srvOriginXmm = -4000;
  int16_t srvOriginYmm = -4000;
  uint16_t srvResMm = 125;
  int16_t srvRoverXmm = 0;
  int16_t srvRoverYmm = 0;
  int16_t srvRoverYawCdeg = 0;
  uint16_t srvSurfels = 0;
  uint16_t srvFreeCells = 0;
  uint16_t srvOccCells = 0;
  uint8_t srvMapBits[1024] = {0};
  char srvIpStr[20] = "192.168.0.106";
};

struct SensorDot {
  float x;
  float y;
  uint8_t type; // 0=US, 1=ToF L, 2=ToF R
  uint8_t age;
};

struct PathTrailNode {
  float x;
  float y;
};

class DisplayUI {
public:
  bool inMenu = false;
  int menuIndex = 0;
  UiView view = VIEW_ATTITUDE;
  static const int MENU_ITEM_COUNT = 44;

  void begin();
  void setBacklight(uint8_t percent);
  void render(const RemoteTelemetry &telemetry);
  void nextView(uint8_t devMode = DEV_ROVER) {
    if (devMode == DEV_ROVER) {
      if (view >= VIEW_DRIVE) view = VIEW_ATTITUDE;
      else view = (UiView)(view + 1);
    } else if (devMode == DEV_ARM) {
      if (view < VIEW_ARM_3D || view >= VIEW_ARM_CONTROL) view = VIEW_ARM_3D;
      else view = (UiView)(view + 1);
    } else {
      if (view < VIEW_R2WD_MAP || view >= VIEW_R2WD_RADAR) view = VIEW_R2WD_MAP;
      else view = (UiView)(view + 1);
    }
  }
  void setDeviceMode(uint8_t devMode) {
    menuDev = devMode;
    if (devMode == DEV_ROVER) {
      if (view > VIEW_DRIVE) view = VIEW_ATTITUDE;
    } else if (devMode == DEV_ARM) {
      if (view < VIEW_ARM_3D || view > VIEW_ARM_CONTROL) view = VIEW_ARM_3D;
    } else {
      if (view < VIEW_R2WD_MAP || view > VIEW_R2WD_RADAR) view = VIEW_R2WD_MAP;
    }
  }
  uint8_t menuDev = DEV_ROVER2WD;
  int getVisibleMenuList(const RemoteTelemetry &tm, int outVis[]) const;
  void toggleMenu(const RemoteTelemetry &tm);
  void menuNext(const RemoteTelemetry &tm);
  void menuPrev(const RemoteTelemetry &tm);
  int menuSelect(RemoteTelemetry &telemetry);
  int menuAdjust(RemoteTelemetry &telemetry, int dir);

private:
  Arduino_DataBus *bus = nullptr;
  Arduino_GFX *tft = nullptr;
  Arduino_Canvas *canvas = nullptr;
  CarRenderer car;
  ArmRenderer armRenderer;
  Quat shown;
  char stripLast[3][24] = {"", "", ""};
  PathTrailNode pathTrail[48];
  uint8_t pathTrailN = 0, pathTrailHead = 0;
  float lastTrailCmX = 0, lastTrailCmY = 0;

  PathTrailNode r2wdTrail[64];
  uint8_t r2wdTrailN = 0, r2wdTrailHead = 0;
  float r2wdLastTrailMmX = 0, r2wdLastTrailMmY = 0;
  SensorDot r2wdObsDots[64];
  uint8_t r2wdObsCount = 0, r2wdObsHead = 0;

  SensorDot sensorDots[48];
  uint8_t sensorDotCount = 0, sensorDotHead = 0;

  void drawHeader(const RemoteTelemetry &tm, const char *title);
  void drawAttitude(const RemoteTelemetry &tm);
  void drawMap(const RemoteTelemetry &tm);
  void drawSensors(const RemoteTelemetry &tm);
  void drawDrive(const RemoteTelemetry &tm);
  void drawArm3D(const RemoteTelemetry &tm);
  void drawArmJoints(const RemoteTelemetry &tm);
  void drawArmControl(const RemoteTelemetry &tm);
  void draw2wdMap(const RemoteTelemetry &tm);
  void draw2wdServerMap(const RemoteTelemetry &tm);
  void draw2wdDrive(const RemoteTelemetry &tm);
  void draw2wdTof3dRays(const RemoteTelemetry &tm, int vx, int vy, int vw, int vh);
  void draw2wdRadar(const RemoteTelemetry &tm);
  void drawMenu(const RemoteTelemetry &tm);
  void drawStrip(const RemoteTelemetry &tm);
  void bar(int x, int y, int w, int h, int val, int maxv, uint16_t col);
};
