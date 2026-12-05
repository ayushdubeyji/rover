#include "display_ui.h"
#include "FreeSerifItalic12pt7b.h"
#include "FreeSerifItalic9pt7b.h"

#define C_BG      0x0000
#define C_CARD    0x18E3
#define C_BORDER  0x3186
#define C_MUTED   0x7BEF
#define C_TEXT    0xFFFF
#define C_GREEN   0x07E0
#define C_CYAN    0x07FF
#define C_ORANGE  0xFD20
#define C_RED     0xF800
#define C_YELLOW  0xFFE0
#define C_BLUE    0x3CD7

#define CW 240
#define CH 156
#define STRIP_Y 156

static const char *MODE_NAMES_REMOTE[MODE_COUNT] = {"NORMAL", "CRAWL", "CRUISE", "SPORT", "FIELD", "HEAD-LOCK", "DRIFT", "ORBIT", "TANK", "AUTO"};
static const char *AUTO_STATE_WORDS[12] = {
  "CRUISE", "THINKING", "PLANNING", "AVOID", "AVOID", "CREEP",
  "STUCK", "REVERSE", "ESCAPE", "PIVOT", "WALL", "REFLEX"
};
static const char *AIR_AXIS_NAMES[6] = {"Std (P/R)", "Swap (R/P)", "Inv Pitch", "Inv Roll", "Inv Both", "Swap Inv"};
static const char *DEV_NAMES[DEV_COUNT] = {"MECANUM", "ARM 6-DOF", "2WD ROVER"};
static const char *R2WD_MODE_NAMES[4] = {"MANUAL", "S-CURVE", "EYES-CLS", "AUTO-NAV"};
static const uint8_t R2WD_MODE_CYCLE[6] = {
  R2WD_MODE_MANUAL, R2WD_MODE_SCURVE, R2WD_MODE_AUTO_MAP,
  R2WD_MODE_SEMI_AUTO, R2WD_MODE_ROS2_NAV, R2WD_MODE_TABLE
};

static uint8_t r2wdModeStep(uint8_t mode, int dir) {
  int idx = 0;
  for (int i = 0; i < 6; i++) if (R2WD_MODE_CYCLE[i] == mode) idx = i;
  idx = (idx + (dir > 0 ? 1 : 5)) % 6;
  return R2WD_MODE_CYCLE[idx];
}
static const char *ARM_CTRL_NAMES[4] = {"Joint Jog", "Cartesian", "Air Tilt", "Presets"};
static const char *ARM_JOINT_NAMES[6] = {"J1 Base", "J2 Shld", "J3 Elbw", "J4 WrPit", "J5 WrRol", "J6 Claw"};
static const char *ARM_PRESET_NAMES[7] = {"Home", "Candle", "Pick", "Grasp", "Place L", "Place R", "Stow"};

static const char *ARM_CAL_REF_NAMES[5] = {"-90 deg", "-45 deg", "0 (Ctr)", "+45 deg", "+90 deg"};
static const char *ARM_CLAW_MODE_NAMES[3] = {"180 POS", "360 CONT", "360 STOP"};

static uint16_t r2wdRangeCol(uint16_t mm) {
  if (mm < 250) return C_RED;
  if (mm <= 600) return C_ORANGE;
  return C_GREEN;
}

static const char *r2wdModeLabel(uint8_t mode) {
  if (mode == R2WD_MODE_TABLE) return "TABLE";
  if (mode == R2WD_MODE_AUTO_MAP) return "AUTO MAP";
  return (mode < 4) ? R2WD_MODE_NAMES[mode] : (mode == R2WD_MODE_ESTOP ? "E-STOP" : "BENCH");
}

static const char *MENU_ITEMS[DisplayUI::MENU_ITEM_COUNT] = {
  "Target Device", "Arm Ctrl Mode", "Arm Sel Joint", "Arm Preset",
  "Cal Ref Angle", "Servo Trim us", "J6 Claw Mode", "Claw Stroke ms", "Claw Jog/Zero",
  "Drive Mode", "Semi-Auto Mode", "Auto Speed", "Crash Protect", "Control Input", "Air Gyro Axis", "Speed Limit", "Deadzone", "Expo Curve",
  "Trim Fwd/Back", "Trim Strafe", "Trim Yaw", "Gyro Smooth", "Brightness",
  "Haptics", "Haptic Str",
  "Enc Mode", "Enc Repeat", "Enc DT Pin", "Enc Sens",
  "Cal Joystick", "Cal Air Tilt", "Level Rover", "Zero Yaw",
  "2WD Mode", "2WD Max PWM", "2WD 360 Scan", "2WD Ret Home", "2WD Mag Fuse",
  "2WD Inv Left", "2WD Inv Right", "2WD Rear Guard",
  "Save Settings", "Exit", "2WD ToF View"
};

void DisplayUI::begin() {
  pinMode(LCD_BL_PIN, OUTPUT);
  digitalWrite(LCD_BL_PIN, HIGH);
  pinMode(LCD_RST_PIN, OUTPUT);
  digitalWrite(LCD_RST_PIN, HIGH); delay(20);
  digitalWrite(LCD_RST_PIN, LOW);  delay(60);
  digitalWrite(LCD_RST_PIN, HIGH); delay(120);
  pinMode(LCD_DC_PIN, OUTPUT);
  digitalWrite(LCD_DC_PIN, HIGH);

  bus = new Arduino_ESP32SPI(LCD_DC_PIN, GFX_NOT_DEFINED, LCD_SCLK_PIN, LCD_MOSI_PIN);
  // Rotation 2 (180 deg): damaged top 8 mm becomes the bottom info strip. 240x240 needs row offset 80 on rot 2/3.
  tft = new Arduino_ST7789(bus, LCD_RST_PIN, 2, true, LCD_WIDTH, LCD_HEIGHT, 0, 0, 0, 80);
  tft->begin(80000000);
  tft->invertDisplay(false);
  tft->fillScreen(C_BG);

  canvas = new Arduino_Canvas(CW, CH, tft, 0, 0);
  canvas->begin(GFX_SKIP_OUTPUT_BEGIN);

  tft->setTextColor(C_GREEN); tft->setTextSize(2);
  tft->setCursor(40, 60); tft->print("S3 ROVER HUD");
  tft->setTextSize(1); tft->setTextColor(C_TEXT);
  tft->setCursor(70, 90); tft->print("booting...");
  delay(500);
  tft->fillScreen(C_BG);
  setBacklight(100);
}

void DisplayUI::setBacklight(uint8_t percent) {
  analogWrite(LCD_BL_PIN, constrain(percent, 5, 100) * 255 / 100);
}

void DisplayUI::bar(int x, int y, int w, int h, int val, int maxv, uint16_t col) {
  canvas->drawRect(x, y, w, h, C_BORDER);
  int f = constrain((long)val * (w - 2) / maxv, 0, w - 2);
  if (f > 0) canvas->fillRect(x + 1, y + 1, f, h - 2, col);
}

void DisplayUI::drawHeader(const RemoteTelemetry &tm, const char *title) {
  canvas->fillRect(0, 0, CW, 14, C_BG);
  canvas->drawFastHLine(0, 14, CW, C_BORDER);
  canvas->setTextSize(1);
  canvas->setTextColor(tm.devMode == DEV_ARM ? C_ORANGE : (tm.devMode == DEV_ROVER2WD ? C_GREEN : C_CYAN));
  canvas->setCursor(4, 3); canvas->print(title);

  // Persistent navigation hint visible across all views
  canvas->setTextColor(C_MUTED);
  canvas->setCursor(68, 3);
  canvas->print(inMenu ? "HOLD:EXIT" : "HOLD:MENU");

  bool isLinked = (tm.devMode == DEV_ARM) ? tm.armLinked : (tm.devMode == DEV_ROVER2WD ? tm.r2wdLinked : tm.linked);
  uint16_t lc = isLinked ? C_GREEN : (tm.devMode == DEV_ROVER ? C_RED : C_YELLOW);
  canvas->fillCircle(146, 7, 3, lc);
  canvas->setTextColor(lc);
  canvas->setCursor(153, 3);
  if (tm.devMode == DEV_ARM) canvas->print(tm.armLinked ? "ARM:OK" : "ARM:SIM");
  else if (tm.devMode == DEV_ROVER2WD) canvas->print(tm.r2wdLinked ? "2WD:OK" : "2WD:SCN");
  else canvas->print(tm.linked ? "ROV:OK" : "ROV:OFF");
  canvas->setTextColor(tm.vbatPct < 20 ? C_RED : C_TEXT);
  canvas->setCursor(194, 3); canvas->printf("%.1fV", tm.vbat);
}

void DisplayUI::drawAttitude(const RemoteTelemetry &tm) {
  drawHeader(tm, "ATTITUDE HUD");

  // Smooth decoupled Euler angles so pitch/roll never gimbal-lock or invert when yaw rotates
  static float sRoll = 0.0f, sPitch = 0.0f, sYaw = 0.0f;
  float targetRoll = constrain(tm.imuRollDeg, -65.0f, 65.0f);
  float targetPitch = constrain(tm.imuPitchDeg, -65.0f, 65.0f);
  float targetYaw = fmodf(tm.imuYawDeg + tm.inspectYaw + 3600.0f, 360.0f);


  sRoll += (targetRoll - sRoll) * 0.55f;
  sPitch += (targetPitch - sPitch) * 0.55f;
  float dYaw = targetYaw - sYaw;
  while (dYaw > 180.0f) dYaw -= 360.0f;
  while (dYaw < -180.0f) dYaw += 360.0f;
  sYaw = fmodf(sYaw + dYaw * 0.55f + 360.0f, 360.0f);

  float roll = sRoll;
  float pitch = sPitch;
  float yaw = sYaw;

  // Viewer-frame quaternion: Q = Qx(roll) * Qy(pitch) * Qz(-yaw)
  // First rotates car on ground plane to clockwise compass heading (-yaw around +Z),
  // then tilts in screen viewer frame (+pitch = nose/top down, +roll = right side down)
  float rRad = roll * DEG_TO_RAD * 0.5f;
  float pRad = pitch * DEG_TO_RAD * 0.5f;
  float zRad = -yaw * DEG_TO_RAD * 0.5f;
  float cr = cosf(rRad), sr = sinf(rRad);
  float cp = cosf(pRad), sp = sinf(pRad);
  float cz = cosf(zRad), sz = sinf(zRad);

  Quat sRot;
  sRot.w = cr * cp * cz - sr * sp * sz;
  sRot.x = sr * cp * cz + cr * sp * sz;
  sRot.y = cr * sp * cz - sr * cp * sz;
  sRot.z = sr * sp * cz + cr * cp * sz;

  // Render 3D Solid or PBR digital twin
  if (tm.renderMode == 1) {
    car.draw(canvas, 120, 76, 76.0f, sRot);
  } else {
    car.drawPBR(canvas, 120, 76, 360.0f - yaw, roll, pitch);
  }

  // Tactical Compass Reticle & Cardinal Directions (N, E, S, W) around 3D Rover
  const int cx = 120, cy = 76;
  canvas->drawCircle(cx, cy, 62, 0x18E3);
  canvas->drawCircle(cx, cy, 61, 0x10A2);

  // Cardinal Directions:
  // North (0 deg / Top)
  canvas->drawFastVLine(cx, 13, 6, C_GREEN);
  canvas->setTextColor(C_GREEN); canvas->setTextSize(1);
  canvas->setCursor(cx - 3, 21); canvas->print("N");

  // East (90 deg / Right)
  canvas->drawFastHLine(cx + 56, cy, 6, C_CYAN);
  canvas->setTextColor(C_CYAN);
  canvas->setCursor(cx + 47, cy - 4); canvas->print("E");

  // South (180 deg / Bottom)
  canvas->drawFastVLine(cx, cy + 56, 6, C_MUTED);
  canvas->setTextColor(C_MUTED);
  canvas->setCursor(cx - 3, cy + 46); canvas->print("S");

  // West (270 deg / Left)
  canvas->drawFastHLine(cx - 62, cy, 6, C_CYAN);
  canvas->setTextColor(C_CYAN);
  canvas->setCursor(cx - 53, cy - 4); canvas->print("W");

  // Sub-cardinal 30-degree tick marks
  for (int a = 30; a < 360; a += 30) {
    if (a == 90 || a == 180 || a == 270) continue;
    float rad = a * DEG_TO_RAD;
    float sa = sinf(rad), ca = cosf(rad);
    int x1 = cx + (int)(sa * 58.0f), y1 = cy - (int)(ca * 58.0f);
    int x2 = cx + (int)(sa * 62.0f), y2 = cy - (int)(ca * 62.0f);
    canvas->drawLine(x1, y1, x2, y2, 0x2945);
  }

  // Live heading pointer bug on compass ring
  float hRad = yaw * DEG_TO_RAD;
  int hx = cx + (int)(sinf(hRad) * 60.0f);
  int hy = cy - (int)(cosf(hRad) * 60.0f);
  canvas->fillCircle(hx, hy, 3, C_GREEN);

  // Cardinal quadrant text
  const char *card = "N";
  if (yaw >= 22.5f && yaw < 67.5f) card = "NE";
  else if (yaw >= 67.5f && yaw < 112.5f) card = "E";
  else if (yaw >= 112.5f && yaw < 157.5f) card = "SE";
  else if (yaw >= 157.5f && yaw < 202.5f) card = "S";
  else if (yaw >= 202.5f && yaw < 247.5f) card = "SW";
  else if (yaw >= 247.5f && yaw < 292.5f) card = "W";
  else if (yaw >= 292.5f && yaw < 337.5f) card = "NW";

  CarRenderer::drawGizmo(canvas, 206, 42, 16, sRot);
  canvas->setTextSize(1); canvas->setTextColor(C_MUTED);
  canvas->setCursor(4, 22);  canvas->printf("R %+5.1f", roll);
  canvas->setCursor(4, 32);  canvas->printf("P %+5.1f", pitch);
  canvas->setCursor(4, 42);  canvas->printf("Y %+5.1f", yaw);
  canvas->setCursor(4, 54);  canvas->setTextColor(C_GREEN);
  canvas->printf("%03.0f %s", yaw, card);

  canvas->setCursor(178, 92); canvas->setTextColor(C_MUTED);
  canvas->printf("G %+4.0f", tm.gyro[2]);
  canvas->setCursor(178, 102); canvas->printf("A %.2fg", sqrtf(tm.acc[0]*tm.acc[0] + tm.acc[1]*tm.acc[1] + tm.acc[2]*tm.acc[2]));

  // Inspection hint / status
  if (tm.roverMode == MODE_AUTO || tm.semiAuto) {
    const char *stWord = (tm.autoState < 12) ? AUTO_STATE_WORDS[tm.autoState] : "AUTO";
    canvas->setTextColor(C_GREEN); canvas->setCursor(4, 144);
    canvas->printf("AUTO: %s", stWord);
    canvas->setTextColor(C_CYAN); canvas->setCursor(154, 144);
    canvas->printf("[%s]", stWord);
  } else if (fabsf(tm.inspectYaw) > 0.5f) {
    canvas->setTextColor(C_CYAN); canvas->setCursor(34, 144);
    canvas->printf("360 INSPECT: %03.0f (CLICK:0)", tm.inspectYaw);
  } else {
    canvas->setTextColor(C_MUTED); canvas->setCursor(46, 144);
    canvas->print("KNOB: 360 ROTATE MODEL");
  }
}

void DisplayUI::drawMap(const RemoteTelemetry &tm) {
  drawHeader(tm, "RADAR / MAP");
  const int cx = 120, cy = 92;
  const float cmPerPx = 2.0f;

  // Concentric radar range rings (20cm, 40cm, 60cm)
  for (int r = 20; r <= 60; r += 20) canvas->drawCircle(cx, cy, r, 0x10A2);
  canvas->drawFastHLine(0, cy, CW, 0x0841); canvas->drawFastVLine(cx, 15, CH - 15, 0x0841);

  // 1. Update Breadcrumb Path Trail
  float dTrailSq = (tm.posCm[0] - lastTrailCmX) * (tm.posCm[0] - lastTrailCmX) + (tm.posCm[1] - lastTrailCmY) * (tm.posCm[1] - lastTrailCmY);
  if (dTrailSq >= 16.0f || pathTrailN == 0) { // 4cm movement step
    lastTrailCmX = tm.posCm[0]; lastTrailCmY = tm.posCm[1];
    pathTrail[pathTrailHead] = {tm.posCm[0], tm.posCm[1]};
    pathTrailHead = (pathTrailHead + 1) % 48;
    if (pathTrailN < 48) pathTrailN++;
  }

  // 2. Update Persisted Obstacle Dot Cloud (with spatial deduplication & age decay)
  float yaw = tm.imuYawDeg * DEG_TO_RAD;
  if (tm.hasTelem && (tm.calFlags & CAL_MAG_OK)) {
    yaw = (float)tm.roverHeading * DEG_TO_RAD;
  }

  struct RayHit { uint16_t mm; float relAng; uint8_t type; float sx; float sy; } rays[3] = {
    {tm.ultraMm, 0.0f, 0, 11.0f, 0.0f},
    {tm.tofMm[0], 0.5760f, 1, 8.39f, 5.45f},   // +33 deg, 10 cm from centre
    {tm.tofMm[1], -0.5760f, 2, 8.39f, -5.45f}  // -33 deg, 10 cm from centre
  };

  for (int i = 0; i < 3; i++) {
    if (rays[i].mm >= 25 && rays[i].mm <= 1500) {
      float distCm = rays[i].mm / 10.0f;
      float hitAng = yaw + rays[i].relAng;
      float ox = rays[i].sx * cosf(yaw) - rays[i].sy * sinf(yaw);
      float oy = rays[i].sx * sinf(yaw) + rays[i].sy * cosf(yaw);
      float wx = tm.posCm[0] + ox + distCm * cosf(hitAng);
      float wy = tm.posCm[1] + oy + distCm * sinf(hitAng);

      // Check for existing nearby hit to deduplicate (6cm clustering)
      bool found = false;
      for (int d = 0; d < (int)sensorDotCount; d++) {
        float dx = sensorDots[d].x - wx, dy = sensorDots[d].y - wy;
        if (dx * dx + dy * dy < 36.0f) {
          sensorDots[d].x = wx;
          sensorDots[d].y = wy;
          sensorDots[d].age = 0;
          found = true;
          break;
        }
      }
      if (!found) {
        sensorDots[sensorDotHead] = {wx, wy, rays[i].type, 0};
        sensorDotHead = (sensorDotHead + 1) % 48;
        if (sensorDotCount < 48) sensorDotCount++;
      }
    }
  }
  for (int i = 0; i < (int)sensorDotCount; i++) {
    if (sensorDots[i].age < 250) sensorDots[i].age++;
  }

  // 3. Render Connected Breadcrumb Path Trajectory (Gradient Cyan to Green)
  for (int i = 0; i < (int)pathTrailN - 1; i++) {
    int idx1 = (pathTrailHead - 1 - i + 48) % 48;
    int idx2 = (pathTrailHead - 2 - i + 48) % 48;
    int px1 = cx - (int)((pathTrail[idx1].y - tm.posCm[1]) / cmPerPx);
    int py1 = cy - (int)((pathTrail[idx1].x - tm.posCm[0]) / cmPerPx);
    int px2 = cx - (int)((pathTrail[idx2].y - tm.posCm[1]) / cmPerPx);
    int py2 = cy - (int)((pathTrail[idx2].x - tm.posCm[0]) / cmPerPx);
    if (px1 > 0 && px1 < CW && py1 > 15 && py1 < CH && px2 > 0 && px2 < CW && py2 > 15 && py2 < CH) {
      uint16_t col = (i < 10) ? C_GREEN : (i < 24 ? C_CYAN : 0x028A);
      canvas->drawLine(px1, py1, px2, py2, col);
      canvas->drawPixel(px1, py1, (i < 8) ? C_GREEN : C_CYAN);
    }
  }

  // 4. Render Rover Triangular Heading Glyph
  float fx = sinf(yaw), fy = -cosf(yaw); // screen forward vector (0=N/Up, 90=E/Right)
  float lx = -fy, ly = fx;              // screen right vector (perp)
  canvas->fillTriangle(cx + (int)(fx * 9), cy + (int)(fy * 9),
                       cx + (int)(-fx * 6 + lx * 6), cy + (int)(-fy * 6 + ly * 6),
                       cx + (int)(-fx * 6 - lx * 6), cy + (int)(-fy * 6 - ly * 6), C_GREEN);

  // 5. Render Live Sensor Raycasts & Obstacle Hit Points
  uint8_t obsCount = 0;
  for (int i = 0; i < 3; i++) {
    if (!rays[i].mm || rays[i].mm > 1800) continue;
    float d = rays[i].mm / 10.0f / cmPerPx + 8;
    float c = cosf(rays[i].relAng), s = sinf(rays[i].relAng);
    float dx = fx * c + lx * s, dy = fy * c + ly * s;
    int ox = cx + (int)(dx * d), oy = cy + (int)(dy * d);
    canvas->drawLine(cx + (int)(dx * 9), cy + (int)(dy * 9), ox, oy, 0x4000);
    canvas->fillCircle(ox, oy, 3, i == 0 ? C_RED : (i == 1 ? C_YELLOW : C_ORANGE));
    obsCount++;
  }

  // 6. Footer Status
  canvas->setTextSize(1); canvas->setTextColor(C_MUTED);
  canvas->setCursor(4, 144);
  canvas->printf("X:%+.0f Y:%+.0f cm  OBS:%d  TRL:%d", tm.posCm[0], tm.posCm[1], obsCount, pathTrailN);
}

void DisplayUI::drawSensors(const RemoteTelemetry &tm) {
  drawHeader(tm, "SENSORS");
  canvas->setTextSize(1);
  const char *names[3] = {"US ", "TOF L", "TOF R"};
  uint16_t vals[3] = {tm.ultraMm, tm.tofMm[0], tm.tofMm[1]};
  for (int i = 0; i < 3; i++) {
    int y = 20 + i * 14;
    canvas->setTextColor(C_MUTED); canvas->setCursor(4, y + 2); canvas->print(names[i]);
    uint16_t col = vals[i] && vals[i] < 250 ? C_RED : vals[i] && vals[i] < 600 ? C_ORANGE : C_GREEN;
    bar(44, y, 130, 10, vals[i] ? min((int)vals[i], 2000) : 0, 2000, col);
    canvas->setTextColor(C_TEXT); canvas->setCursor(180, y + 2);
    if (vals[i]) canvas->printf("%4dmm", vals[i]); else canvas->print("  ---");
  }
  const char *wn[4] = {"FL", "FR", "RL", "RR"};
  for (int i = 0; i < 4; i++) {
    int x = 4 + i * 58;
    canvas->setTextColor(C_MUTED); canvas->setCursor(x, 66); canvas->print(wn[i]);
    canvas->setTextColor(C_CYAN); canvas->setCursor(x + 14, 66); canvas->printf("%4d", tm.wheelMmS[i]);
  }
  canvas->setTextColor(C_MUTED);
  canvas->setCursor(4, 82);  canvas->printf("GYR %+6.1f %+6.1f %+6.1f dps", tm.gyro[0], tm.gyro[1], tm.gyro[2]);
  canvas->setCursor(4, 94);  canvas->printf("ACC %+5.2f %+5.2f %+5.2f g", tm.acc[0], tm.acc[1], tm.acc[2]);
  canvas->setCursor(4, 112); canvas->setTextColor(C_TEXT); canvas->print("CAL");
  const char *cn[4] = {"GYRO", "MAG", "LEVEL", "STILL"};
  for (int i = 0; i < 4; i++) {
    bool ok = tm.calFlags & (1 << i);
    int x = 30 + i * 52;
    canvas->fillRoundRect(x, 108, 48, 14, 3, ok ? 0x0320 : C_CARD);
    canvas->setTextColor(ok ? C_GREEN : C_MUTED); canvas->setCursor(x + 5, 112); canvas->print(cn[i]);
  }
  canvas->setTextColor(C_MUTED); canvas->setCursor(4, 128);
  canvas->printf("MAG COVERAGE %3d%%", tm.magCoverage);
  bar(110, 126, 120, 10, tm.magCoverage, 100, tm.magCoverage > 70 ? C_GREEN : C_YELLOW);
}

void DisplayUI::drawDrive(const RemoteTelemetry &tm) {
  drawHeader(tm, "IMU AIR DRIVE");
  const int cx = 68, cy = 82;

  // Outer bezel & deadband horizon ring
  canvas->drawCircle(cx, cy, 44, C_BORDER);
  canvas->drawCircle(cx, cy, 43, 0x18C3);
  canvas->drawCircle(cx, cy, 8, 0x10A2); // Deadband zone (3.5 deg)
  canvas->drawFastHLine(cx - 5, cy, 11, C_BORDER);
  canvas->drawFastVLine(cx, cy - 5, 11, C_BORDER);

  // Effective tilt angles according to user airAxis configuration
  float effP = tm.ctrlPitchDeg;
  float effR = -tm.ctrlRollDeg;
  if (tm.airAxis == 1) { effP = tm.ctrlRollDeg; effR = -tm.ctrlPitchDeg; }
  else if (tm.airAxis == 2) { effP = -tm.ctrlPitchDeg; effR = -tm.ctrlRollDeg; }
  else if (tm.airAxis == 3) { effP = tm.ctrlPitchDeg; effR = tm.ctrlRollDeg; }
  else if (tm.airAxis == 4) { effP = -tm.ctrlPitchDeg; effR = tm.ctrlRollDeg; }
  else if (tm.airAxis == 5) { effP = -tm.ctrlRollDeg; effR = tm.ctrlPitchDeg; }

  // Artificial horizon tilt bar
  float pClamped = constrain(effP, -25.0f, 25.0f);
  float rClamped = constrain(effR, -35.0f, 35.0f);
  int hy = cy - (int)(pClamped * 1.4f);
  float rRad = rClamped * DEG_TO_RAD;
  int hdx = (int)(cosf(rRad) * 26.0f);
  int hdy = (int)(sinf(rRad) * 26.0f);
  canvas->drawLine(cx - hdx, hy + hdy, cx + hdx, hy - hdy, 0x2145);

  // Live tilt vector bubble
  int bx = cx + (int)constrain(effR * 1.5f, -38.0f, 38.0f);
  int by = cy - (int)constrain(effP * 1.5f, -38.0f, 38.0f);
  canvas->drawLine(cx, cy, bx, by, 0x2987);

  bool inDeadband = (fabsf(effP) <= 3.5f && fabsf(effR) <= 3.5f);
  uint16_t bubbleCol = (tm.isBrake || tm.isEStop) ? C_RED : tm.deadmanEngaged ? (inDeadband ? C_GREEN : C_CYAN) : C_ORANGE;
  canvas->fillCircle(bx, by, 6, bubbleCol);
  canvas->drawCircle(bx, by, 7, C_TEXT);

  // Right Side Telemetry & Controls
  canvas->setTextSize(1);
  canvas->setTextColor(C_YELLOW);
  canvas->setCursor(128, 20);
  canvas->printf("MODE: %s", MODE_NAMES_REMOTE[tm.roverMode % MODE_COUNT]);

  canvas->setTextColor(C_TEXT);
  canvas->setCursor(128, 32);
  canvas->printf("PITCH: %+5.1f", effP);
  canvas->setCursor(128, 43);
  canvas->printf("ROLL:  %+5.1f", effR);


  // Throttle bar (measured motion strictly from encoders & IMU, never commanded joystick)
  float measuredFwd = (tm.wheelMmS[0] + tm.wheelMmS[1] + tm.wheelMmS[2] + tm.wheelMmS[3]) / 4.0f;
  bool isStationary = !tm.hasTelem || ((tm.calFlags & CAL_STILL) != 0) || (fabsf(measuredFwd) < 2.0f && fabsf(tm.gyro[2]) < 2.0f);
  int dispY = (isStationary || !tm.hasTelem) ? 0 : constrain((int)(measuredFwd * 100.0f / 500.0f), -100, 100);

  canvas->setTextColor(C_MUTED);
  canvas->setCursor(128, 56);
  canvas->print("THROTTLE");
  canvas->setTextColor(C_CYAN);
  canvas->setCursor(188, 56);
  canvas->printf("%+4d%%", dispY);
  canvas->drawRect(128, 66, 104, 7, C_BORDER);
  int tLen = constrain(abs(dispY) * 50 / 100, 0, 50);
  if (dispY > 0) canvas->fillRect(180, 68, tLen, 3, C_GREEN);
  else if (dispY < 0) canvas->fillRect(180 - tLen, 68, tLen, 3, C_CYAN);

  // Steering bar (measured strictly from IMU gyro rotation, never commanded joystick)
  int steerVal = (isStationary || !tm.hasTelem || fabsf(tm.gyro[2]) <= 2.0f) ? 0 : constrain((int)(tm.gyro[2] * 100.0f / 180.0f), -100, 100);
  canvas->setTextColor(C_MUTED);
  canvas->setCursor(128, 77);
  canvas->print("STEERING");
  canvas->setTextColor(C_CYAN);
  canvas->setCursor(188, 77);
  canvas->printf("%+4d%%", steerVal);
  canvas->drawRect(128, 87, 104, 7, C_BORDER);
  int sLen = constrain(abs(steerVal) * 50 / 100, 0, 50);
  if (steerVal > 0) canvas->fillRect(180, 89, sLen, 3, C_GREEN);
  else if (steerVal < 0) canvas->fillRect(180 - sLen, 89, sLen, 3, C_CYAN);

  // Status Badge on Right
  if (tm.isBrake || tm.isEStop) {
    canvas->fillRoundRect(128, 100, 104, 18, 3, 0x4800);
    canvas->drawRoundRect(128, 100, 104, 18, 3, C_RED);
    canvas->setTextColor(C_RED); canvas->setCursor(136, 105);
    canvas->print("ACTIVE BRAKE");
  } else if (tm.deadmanEngaged) {
    canvas->fillRoundRect(128, 100, 104, 18, 3, 0x0280);
    canvas->drawRoundRect(128, 100, 104, 18, 3, C_GREEN);
    canvas->setTextColor(C_GREEN); canvas->setCursor(131, 105);
    canvas->print("ENGAGED - DRV");
  } else {
    canvas->fillRoundRect(128, 100, 104, 18, 3, 0x2940);
    canvas->drawRoundRect(128, 100, 104, 18, 3, C_ORANGE);
    canvas->setTextColor(C_YELLOW); canvas->setCursor(133, 105);
    canvas->print("STANDBY CLUTCH");
  }

  // Full-Width Push-to-Gyrate Status Banner
  if (tm.isBrake || tm.isEStop) {
    canvas->fillRoundRect(6, 122, 228, 18, 3, 0x4800);
    canvas->drawRoundRect(6, 122, 228, 18, 3, C_RED);
    canvas->setTextColor(C_RED);
    canvas->setCursor(57, 127);
    canvas->print("ACTIVE BRAKE APPLIED");
  } else if (tm.deadmanEngaged) {
    canvas->fillRoundRect(6, 122, 228, 18, 3, 0x0320);
    canvas->drawRoundRect(6, 122, 228, 18, 3, C_GREEN);
    canvas->setTextColor(C_GREEN);
    canvas->setCursor(69, 127);
    canvas->print("ENGAGED - DRIVING");
  } else {
    canvas->fillRoundRect(6, 122, 228, 18, 3, 0x2940);
    canvas->drawRoundRect(6, 122, 228, 18, 3, C_ORANGE);
    canvas->setTextColor(C_YELLOW);
    canvas->setCursor(48, 127);
    canvas->print("HOLD [BOOST/IO8] TO DRIVE");
  }

  // Navigation hint
  canvas->setTextColor(C_MUTED);
  canvas->setCursor(4, 144);
  canvas->print("IO7:BRAKE | IO8:PUSH-TO-GYRATE | JOY:MODE");
}

void DisplayUI::drawArm3D(const RemoteTelemetry &tm) {
  drawHeader(tm, "ARM 3D TWIN");

  // Center articulated 3D CAD mesh projection on canvas (116, 134) at 0.40 scale
  armRenderer.draw(canvas, 116, 134, 0.40f,
                   tm.armCamYaw, tm.armCamPitch,
                   tm.armJointsDeg, tm.armGripStalled, tm.isEStop);

  // State pill indicator (top right)
  const char *stName = "HOLDING";
  uint16_t stCol = C_GREEN;
  if (tm.isEStop) { stName = "E-STOP"; stCol = C_RED; }
  else if (tm.armGripStalled) { stName = "STALL"; stCol = C_ORANGE; }
  else if (tm.armState == 1) { stName = "MOVING"; stCol = C_CYAN; }

  canvas->fillRoundRect(165, 17, 72, 12, 3, 0x1082);
  canvas->drawRoundRect(165, 17, 72, 12, 3, stCol);
  canvas->setTextColor(stCol);
  canvas->setTextSize(1);
  canvas->setCursor(171, 19);
  canvas->print(stName);

  // Live TCP coordinates readout
  canvas->setTextColor(C_CYAN);
  canvas->setCursor(4, 18);
  canvas->printf("TCP X:%+.0f Y:%+.0f Z:%+.0f", tm.armTcpMm[0], tm.armTcpMm[1], tm.armTcpMm[2]);

  // Mode & Grip percentage
  canvas->setCursor(4, 29);
  const char *cModes[4] = {"JOINT JOG", "CARTESIAN", "AIR TILT", "PRESET"};
  if (tm.armCtrlMode == ARM_CTRL_JOINT) {
    canvas->setTextColor(C_GREEN);
    canvas->printf("JOG: [%s] %+5.1f\xF7  CLAW: %d%%", ARM_JOINT_NAMES[tm.armActiveJoint % 6], tm.armJointsDeg[tm.armActiveJoint % 6], (int)(tm.armJointsDeg[5] * 100.0f / 80.0f));
  } else {
    canvas->setTextColor(C_TEXT);
    canvas->printf("CTRL: %s  CLAW: %d%%", cModes[tm.armCtrlMode % 4], (int)(tm.armJointsDeg[5] * 100.0f / 80.0f));
  }

  // Bottom navigation hint
  canvas->setTextColor(C_MUTED);
  canvas->setCursor(4, 144);
  if (tm.armCtrlMode == ARM_CTRL_JOINT) {
    canvas->print("JOY L/R:SEL | JOY U/D:JOG | KNOB:NUDGE | IO8:CLAW");
  } else {
    canvas->print("KNOB:JOG | IO7+KNOB:ORBIT | JOY:MOVE | IO8:CLAW");
  }
}

void DisplayUI::drawArmJoints(const RemoteTelemetry &tm) {
  drawHeader(tm, "ARM JOINTS & PWM");

  const char *jNames[6] = {"J1 BaseYaw", "J2 ShldPit", "J3 ElbwPit", "J4 WrstPit", "J5 WrstRol", "J6 ClawSG90"};
  const uint16_t jCols[6] = {C_CYAN, C_GREEN, C_GREEN, C_YELLOW, C_YELLOW, C_ORANGE};

  for (int i = 0; i < 6; i++) {
    int y = 17 + i * 19;
    bool sel = (tm.armActiveJoint == i);
    if (sel) {
      canvas->fillRoundRect(2, y - 1, CW - 4, 18, 3, 0x18E3);
      canvas->drawRoundRect(2, y - 1, CW - 4, 18, 3, C_GREEN);
    }

    canvas->setTextColor(sel ? C_GREEN : jCols[i]);
    canvas->setTextSize(1);
    canvas->setCursor(6, y + 3);
    canvas->print(jNames[i]);

    // Current angle
    canvas->setTextColor(C_TEXT);
    canvas->setCursor(84, y + 3);
    canvas->printf("%+5.1f\xF7", tm.armJointsDeg[i]); // degree symbol

    // PWM Pulse
    canvas->setTextColor(C_CYAN);
    canvas->setCursor(136, y + 3);
    canvas->printf("%4d\xE6s", tm.armPwmUs[i]); // microsecond

    // Bar meter
    int barVal = (int)lroundf((tm.armJointsDeg[i] + 90.0f) * 44.0f / 180.0f);
    if (i == 5) barVal = (int)lroundf(tm.armJointsDeg[5] * 44.0f / 80.0f);
    bar(190, y + 2, 44, 10, barVal, 44, jCols[i]);
  }

  // Gravity Feedforward footer
  canvas->setTextColor(C_MUTED);
  canvas->setCursor(4, 134);
  canvas->printf("\xEB_g: J2:%+d\xE6s J3:%+d\xE6s J4:%+d\xE6s", tm.armGravityFfUs[0], tm.armGravityFfUs[1], tm.armGravityFfUs[2]);
  canvas->setCursor(4, 145);
  canvas->print("JOY L/R:SELECT | KNOB:NUDGE ANGLE");
}

void DisplayUI::drawArmControl(const RemoteTelemetry &tm) {
  drawHeader(tm, "ARM CONTROL MAP");

  const char *ctrlTitles[4] = {"DISCRETE JOINT JOG", "CARTESIAN COORDINATES", "IMU AIR REMOTE TILT", "STORED PRESET POSES"};
  canvas->fillRoundRect(6, 18, CW - 12, 20, 4, 0x18E3);
  canvas->drawRoundRect(6, 18, CW - 12, 20, 4, C_CYAN);
  canvas->setTextSize(1);
  canvas->setTextColor(C_YELLOW);
  canvas->setCursor(14, 24);
  canvas->printf("MODE %d/4: %s", tm.armCtrlMode + 1, ctrlTitles[tm.armCtrlMode % 4]);

  // Content card
  canvas->fillRoundRect(6, 42, CW - 12, 94, 4, 0x0841);
  canvas->drawRoundRect(6, 42, CW - 12, 94, 4, C_BORDER);
  canvas->setTextColor(C_TEXT);

  switch (tm.armCtrlMode) {
    case ARM_CTRL_CARTESIAN:
      canvas->setCursor(12, 48); canvas->print("- JOY X/Y: Fore/Aft & Left/Right");
      canvas->setCursor(12, 60); canvas->print("- KNOB:    Elevate Tool Z Height");
      canvas->setCursor(12, 72); canvas->print("- IO7 BTN: Dead-man Clutch Hold");
      canvas->setCursor(12, 84); canvas->print("- IO8 BTN: Toggle Gripper Claw");
      canvas->setTextColor(C_CYAN);
      canvas->setCursor(12, 102); canvas->printf("TCP: [%+.0f, %+.0f, %+.0f] mm", tm.armTcpMm[0], tm.armTcpMm[1], tm.armTcpMm[2]);
      canvas->setCursor(12, 116); canvas->printf("Claw Aperture: %d%% (SG90 %s)", (int)(tm.armJointsDeg[5]*100.0f/80.0f), tm.armGripStalled ? "STALL" : "OK");
      break;
    case ARM_CTRL_JOINT:
      canvas->setCursor(12, 48); canvas->print("- JOY L/R: Cycle Active Joint (J1..J6)");
      canvas->setCursor(12, 60); canvas->print("- KNOB:    Jog Angle (+/- 1.0 deg)");
      canvas->setCursor(12, 72); canvas->print("- JOY U/D: Rapid Jog (+/- 5.0 deg)");
      canvas->setCursor(12, 84); canvas->print("- IO8 BTN: Gripper Toggle (Open/Close)");
      canvas->setTextColor(C_GREEN);
      canvas->setCursor(12, 104); canvas->printf("Active: J%d Target: %+.1f deg", tm.armActiveJoint + 1, tm.armTargetDeg[tm.armActiveJoint]);
      break;
    case ARM_CTRL_AIR_TILT:
      canvas->setCursor(12, 48); canvas->print("- QMI8658 6-Axis Motion Engine");
      canvas->setCursor(12, 60); canvas->print("- PITCH:   Wrist Pitch (+/- 85 deg)");
      canvas->setCursor(12, 72); canvas->print("- ROLL:    Wrist Roll (+/- 90 deg)");
      canvas->setCursor(12, 84); canvas->print("- IO7 BTN: Clutch (Hold to Stream)");
      canvas->setTextColor(C_YELLOW);
      canvas->setCursor(12, 104); canvas->printf("Remote Tilt: P:%+.1f R:%+.1f", tm.ctrlPitchDeg, tm.ctrlRollDeg);
      break;
    case ARM_CTRL_PRESETS:
      canvas->setCursor(12, 48); canvas->print("- Select Preset with KNOB");
      canvas->setCursor(12, 60); canvas->print("- Press JOY BTN to Execute");
      const char *pNames[7] = {"Home Default", "Vertical Candle", "Ready Pick", "Grasp Low", "Place Left", "Place Right", "Compact Stow"};
      canvas->setTextColor(C_GREEN);
      canvas->setCursor(12, 80); canvas->printf("-> %s", pNames[tm.armPresetIdx % 7]);
      canvas->setTextColor(C_MUTED);
      canvas->setCursor(12, 98); canvas->print("Applies Minimum-Jerk S-Curve");
      break;
  }

  canvas->setTextColor(C_MUTED);
  canvas->setCursor(4, 144);
  canvas->print("JOY BTN:NEXT MODE | ENC SW:TOGGLE VIEW");
}

void DisplayUI::draw2wdMap(const RemoteTelemetry &tm) {
  drawHeader(tm, "2WD 8x8 SLAM");
  const int vx = 4, vy = 17, vw = 144, vh = 123;
  const int cx = vx + vw / 2;
  const int cy = vy + vh / 2;
  const float radPx = 54.0f;

  canvas->drawRect(vx, vy, vw, vh, C_BORDER);
  canvas->drawFastHLine(vx + 2, cy, vw - 4, 0x0841);
  canvas->drawFastVLine(cx, vy + 2, vh - 4, 0x0841);
  canvas->drawCircle(cx, cy, 27, 0x10A2);
  canvas->drawCircle(cx, cy, 54, 0x10A2);

  if (tm.r2wdLinked) {
    float dSq = (tm.r2wdXmm - r2wdLastTrailMmX) * (tm.r2wdXmm - r2wdLastTrailMmX) +
                (tm.r2wdYmm - r2wdLastTrailMmY) * (tm.r2wdYmm - r2wdLastTrailMmY);
    if (dSq >= 900.0f || r2wdTrailN == 0) {
      r2wdLastTrailMmX = (float)tm.r2wdXmm;
      r2wdLastTrailMmY = (float)tm.r2wdYmm;
      r2wdTrail[r2wdTrailHead] = {(float)tm.r2wdXmm, (float)tm.r2wdYmm};
      r2wdTrailHead = (r2wdTrailHead + 1) % 64;
      if (r2wdTrailN < 64) r2wdTrailN++;
    }
  }

  float psi = (float)tm.r2wdYawCdeg * ((float)M_PI / 18000.0f);
  bool tofOk = tm.r2wdLinked && ((tm.r2wdStatusFlags & R2WD_STATUS_TOF_OK) != 0);

  // Project single VL53L5CX 8x8 / 4x4 columns into persistent 2D obstacle cloud
  if (tofOk && tm.r2wdHasGrid) {
    int dim = (tm.r2wdGridRes == 16) ? 4 : 8;
    int rStart = (dim == 8) ? 1 : 0;
    int rEnd = (dim == 8) ? 5 : 3; // exclude floor rows
    for (int c = 0; c < dim; c++) {
      uint16_t bestMm = 4000;
      for (int r = rStart; r < rEnd; r++) {
        uint8_t c2 = tm.r2wdGrid2cm[r * dim + c];
        if (c2 < 200) {
          uint16_t mm = (uint16_t)c2 * 20u;
          if (mm >= 40 && mm < bestMm) bestMm = mm;
        }
      }
      if (bestMm >= 40 && bestMm <= 2400) {
        float colAng = (0.5f - ((float)c + 0.5f) / (float)dim) * (45.0f * DEG_TO_RAD);
        float hitAng = psi + colAng;
        float wx = (float)tm.r2wdXmm + 90.0f * cosf(psi) + (float)bestMm * cosf(hitAng);
        float wy = (float)tm.r2wdYmm + 90.0f * sinf(psi) + (float)bestMm * sinf(hitAng);
        bool merged = false;
        for (int i = 0; i < (int)r2wdObsCount; i++) {
          float dx = r2wdObsDots[i].x - wx, dy = r2wdObsDots[i].y - wy;
          if (dx * dx + dy * dy < 6400.0f) {
            r2wdObsDots[i].x = 0.6f * r2wdObsDots[i].x + 0.4f * wx;
            r2wdObsDots[i].y = 0.6f * r2wdObsDots[i].y + 0.4f * wy;
            r2wdObsDots[i].age = 0;
            merged = true;
            break;
          }
        }
        if (!merged) {
          r2wdObsDots[r2wdObsHead] = {wx, wy, 1, 0};
          r2wdObsHead = (r2wdObsHead + 1) % 64;
          if (r2wdObsCount < 64) r2wdObsCount++;
        }
      }
    }
  }

  const float rBoundMm = 1800.0f;
  const float s = radPx / rBoundMm;
  const float rxMm = (float)tm.r2wdXmm;
  const float ryMm = (float)tm.r2wdYmm;

  // World home origin marker moving relative to ego-centered rover
  int hu = cx - (int)lroundf((0.0f - ryMm) * s);
  int hv = cy - (int)lroundf((0.0f - rxMm) * s);
  if (hu > vx + 3 && hu < vx + vw - 3 && hv > vy + 3 && hv < vy + vh - 3) {
    canvas->drawFastHLine(hu - 3, hv, 7, 0x39E7);
    canvas->drawFastVLine(hu, hv - 3, 7, 0x39E7);
  }

  // Draw mapped obstacle points relative to rover position (ego-centered)
  for (int i = 0; i < (int)r2wdObsCount; i++) {
    int ou = cx - (int)lroundf((r2wdObsDots[i].y - ryMm) * s);
    int ov = cy - (int)lroundf((r2wdObsDots[i].x - rxMm) * s);
    if (ou > vx + 1 && ou < vx + vw - 2 && ov > vy + 1 && ov < vy + vh - 2) {
      canvas->fillRect(ou - 1, ov - 1, 2, 2, C_ORANGE);
    }
  }

  for (int i = 0; i < (int)r2wdTrailN - 1; i++) {
    int idx1 = (r2wdTrailHead - 1 - i + 64) % 64;
    int idx2 = (r2wdTrailHead - 2 - i + 64) % 64;
    int u1 = cx - (int)lroundf((r2wdTrail[idx1].y - ryMm) * s);
    int v1 = cy - (int)lroundf((r2wdTrail[idx1].x - rxMm) * s);
    int u2 = cx - (int)lroundf((r2wdTrail[idx2].y - ryMm) * s);
    int v2 = cy - (int)lroundf((r2wdTrail[idx2].x - rxMm) * s);
    if (u1 > vx && u1 < vx + vw && v1 > vy && v1 < vy + vh &&
        u2 > vx && u2 < vx + vw && v2 > vy && v2 < vy + vh) {
      canvas->drawLine(u1, v1, u2, v2, (i < 16) ? C_GREEN : C_CYAN);
    }
  }

  // Always anchor the rover dead center on the map screen!
  const int ru = cx;
  const int rv = cy;
  float du = -sinf(psi), dv = -cosf(psi);
  float nu = -dv, nv = du;

  // Draw single 45-deg VL53L5CX frustum cone
  if (tofOk) {
    float coneLen = constrain((float)min((uint16_t)1600, tm.r2wdMinFrontMm) * s, 10.0f, 44.0f);
    float aL = psi + 0.3927f, aR = psi - 0.3927f;
    int lu = constrain(ru + (int)lroundf(-sinf(aL) * coneLen), vx + 2, vx + vw - 2);
    int lv = constrain(rv + (int)lroundf(-cosf(aL) * coneLen), vy + 2, vy + vh - 2);
    int rru = constrain(ru + (int)lroundf(-sinf(aR) * coneLen), vx + 2, vx + vw - 2);
    int rrv = constrain(rv + (int)lroundf(-cosf(aR) * coneLen), vy + 2, vy + vh - 2);
    uint16_t cc = r2wdRangeCol(tm.r2wdMinFrontMm);
    canvas->drawLine(ru, rv, lu, lv, cc);
    canvas->drawLine(ru, rv, rru, rrv, cc);
    canvas->drawLine(lu, lv, rru, rrv, cc);
  }

  // Draw front 0-deg low ultrasonic arc ahead of rover when active
  const bool frontUsActive = tm.r2wdLinked && ((tm.r2wdAuxMask & R2WD_AUX_SENS_US_FRONT) != 0);
  if (frontUsActive) {
    float fUsLen = (tm.r2wdSideLeftMm < R2WD_TOF_INVALID_MM) ? constrain((float)tm.r2wdSideLeftMm * s, 9.0f, 34.0f) : 30.0f;
    uint16_t fUsCol = r2wdRangeCol(tm.r2wdSideLeftMm);
    const float fStart = psi - 0.34f;
    const float fEnd = psi + 0.34f;
    int pfU = 0, pfV = 0;
    for (int seg = 0; seg <= 4; seg++) {
      float ang = fStart + (fEnd - fStart) * ((float)seg / 4.0f);
      int fu = constrain(ru + (int)lroundf(-sinf(ang) * fUsLen), vx + 2, vx + vw - 2);
      int fv = constrain(rv + (int)lroundf(-cosf(ang) * fUsLen), vy + 2, vy + vh - 2);
      if (seg > 0) {
        canvas->drawLine(pfU, pfV, fu, fv, fUsCol);
        if (tm.r2wdSideLeftMm < 1400) {
          int pu2 = constrain(ru + (int)lroundf(-sinf(fStart + (fEnd - fStart) * ((float)(seg - 1) / 4.0f)) * (fUsLen + 2.0f)), vx + 2, vx + vw - 2);
          int pv2 = constrain(rv + (int)lroundf(-cosf(fStart + (fEnd - fStart) * ((float)(seg - 1) / 4.0f)) * (fUsLen + 2.0f)), vy + 2, vy + vh - 2);
          int fu2 = constrain(ru + (int)lroundf(-sinf(ang) * (fUsLen + 2.0f)), vx + 2, vx + vw - 2);
          int fv2 = constrain(rv + (int)lroundf(-cosf(ang) * (fUsLen + 2.0f)), vy + 2, vy + vh - 2);
          canvas->drawLine(pu2, pv2, fu2, fv2, fUsCol);
        }
      }
      pfU = fu; pfV = fv;
    }
  }

  // Draw rear 180-deg ultrasonic arc/bar behind rover if rear sensor active (or dim reference arc)
  const bool rearActive = tm.r2wdLinked && ((tm.r2wdAuxMask & R2WD_AUX_SENS_US_REAR) != 0);
  const bool rearStop = tm.r2wdLinked && (((tm.r2wdAuxMask & R2WD_AUX_FLAG_REAR_STOP) != 0) || ((tm.r2wdCliffMask & 0x01) != 0));
  float rearLen = rearActive
                      ? ((tm.r2wdRearMm < R2WD_TOF_INVALID_MM) ? constrain((float)tm.r2wdRearMm * s, 9.0f, 34.0f) : 30.0f)
                      : 14.0f;
  uint16_t rearCol = rearActive ? (rearStop ? C_RED : r2wdRangeCol(tm.r2wdRearMm)) : 0x2965;
  const float bStart = psi + (float)M_PI - 0.50f;
  const float bEnd = psi + (float)M_PI + 0.50f;
  const int bSegs = 6;
  int pArcU = 0, pArcV = 0;
  int bStartU = ru, bStartV = rv, bEndU = ru, bEndV = rv;
  for (int seg = 0; seg <= bSegs; seg++) {
    float ang = bStart + (bEnd - bStart) * ((float)seg / (float)bSegs);
    int au = constrain(ru + (int)lroundf(-sinf(ang) * rearLen), vx + 2, vx + vw - 2);
    int av = constrain(rv + (int)lroundf(-cosf(ang) * rearLen), vy + 2, vy + vh - 2);
    if (seg == 0) { bStartU = au; bStartV = av; }
    if (seg == bSegs) { bEndU = au; bEndV = av; }
    if (seg > 0) {
      canvas->drawLine(pArcU, pArcV, au, av, rearCol);
      if (rearActive && (tm.r2wdRearMm < 1400 || rearStop)) {
        int au2 = constrain(ru + (int)lroundf(-sinf(ang) * (rearLen + 2.0f)), vx + 2, vx + vw - 2);
        int av2 = constrain(rv + (int)lroundf(-cosf(ang) * (rearLen + 2.0f)), vy + 2, vy + vh - 2);
        int pu2 = constrain(ru + (int)lroundf(-sinf(bStart + (bEnd - bStart) * ((float)(seg - 1) / (float)bSegs)) * (rearLen + 2.0f)), vx + 2, vx + vw - 2);
        int pv2 = constrain(rv + (int)lroundf(-cosf(bStart + (bEnd - bStart) * ((float)(seg - 1) / (float)bSegs)) * (rearLen + 2.0f)), vy + 2, vy + vh - 2);
        canvas->drawLine(pu2, pv2, au2, av2, rearCol);
      }
    }
    pArcU = au; pArcV = av;
  }
  if (rearActive) {
    canvas->drawLine(ru, rv, bStartU, bStartV, rearCol);
    canvas->drawLine(ru, rv, bEndU, bEndV, rearCol);
  }

  uint16_t arrowCol = tm.r2wdEStop ? C_RED : (tm.r2wdLinked ? C_GREEN : C_YELLOW);
  canvas->fillTriangle(
    ru + (int)lroundf(du * 9.0f), rv + (int)lroundf(dv * 9.0f),
    ru + (int)lroundf(-du * 6.0f - nu * 5.0f), rv + (int)lroundf(-dv * 6.0f - nv * 5.0f),
    ru + (int)lroundf(-du * 6.0f + nu * 5.0f), rv + (int)lroundf(-dv * 6.0f + nv * 5.0f),
    arrowCol
  );

  // Right Telemetry Summary Column
  const int rx = 154;
  uint16_t mCol = tm.r2wdEStop ? C_RED
                : ((tm.r2wdMode == R2WD_MODE_AUTO_MAP || tm.r2wdMode == R2WD_MODE_SEMI_AUTO) ? C_CYAN : C_YELLOW);
  canvas->fillRoundRect(rx, 17, 82, 15, 3, tm.r2wdEStop ? 0x4800 : C_CARD);
  canvas->drawRoundRect(rx, 17, 82, 15, 3, mCol);
  canvas->setTextSize(1);
  canvas->setTextColor(mCol);
  canvas->setCursor(rx + 6, 21);
  canvas->print(tm.r2wdEStop ? "E-STOP" : r2wdModeLabel(tm.r2wdMode));

  canvas->setTextColor(tm.r2wdLinked ? C_GREEN : C_YELLOW);
  canvas->setCursor(rx, 35);
  if (tm.r2wdLinked) canvas->printf("LINK OK CH%02u", tm.r2wdWifiCh);
  else canvas->printf("WAIT CH%02u..", tm.r2wdWifiCh);

  canvas->setCursor(rx, 46);
  if (!tm.r2wdLinked) {
    canvas->setTextColor(C_MUTED); canvas->print("FRONT: --");
  } else if (tofOk) {
    canvas->setTextColor(r2wdRangeCol(tm.r2wdMinFrontMm));
    if (tm.r2wdMinFrontMm < R2WD_TOF_INVALID_MM) canvas->printf("FRONT: %3dcm", (int)(tm.r2wdMinFrontMm / 10));
    else canvas->print("FRONT: CLEAR");
  } else {
    canvas->setTextColor(C_RED);
    if (tm.r2wdTofDiag & 0x80) canvas->print("TOF: LOADING");
    else if (tm.r2wdTofDiag & 0x40) canvas->print("TOF: START..");
    else if (tm.r2wdI2cCount == 0) canvas->print("I2C ERR 19/23");
    else canvas->print("TOF: OFFLINE");
  }

  float spdMs = constrain(tm.r2wdLinMms / 1000.0f, -9.99f, 9.99f);
  canvas->setTextColor(C_CYAN);
  canvas->setCursor(rx, 57); canvas->printf("SPD:%+5.2fm/s", spdMs);

  int hdg = ((int)lroundf(tm.r2wdYawCdeg / 100.0f) % 360 + 360) % 360;
  canvas->setTextColor(C_YELLOW);
  canvas->setCursor(rx, 68); canvas->printf("HDG: %3d deg", hdg);

  float posXm = constrain(tm.r2wdXmm / 1000.0f, -9.9f, 9.9f);
  float posYm = constrain(tm.r2wdYmm / 1000.0f, -9.9f, 9.9f);
  canvas->setTextColor(C_TEXT);
  canvas->setCursor(rx, 79); canvas->printf("POS:%+4.1f,%+4.1f", posXm, posYm);

  canvas->setTextColor(C_GREEN);
  canvas->setCursor(rx, 90);  canvas->printf("SLOT L:%+6d", (int)tm.r2wdEncLeft);
  canvas->setCursor(rx, 101); canvas->printf("SLOT R:%+6d", (int)tm.r2wdEncRight);

  canvas->setTextColor(C_TEXT);
  canvas->setCursor(rx, 112); canvas->printf("PWR:%3u%% %s", tm.r2wdMaxPwmPct, tm.ctrlSource == CTRL_AIR_REMOTE ? "AIR" : "JOY");

  canvas->setCursor(rx, 123);
  if (frontUsActive || rearActive) {
    char fTxt[6], rTxt[6];
    if (!frontUsActive) strcpy(fTxt, "---");
    else if (tm.r2wdSideLeftMm < R2WD_TOF_INVALID_MM) snprintf(fTxt, sizeof fTxt, "%3d", (int)(tm.r2wdSideLeftMm / 10));
    else strcpy(fTxt, "CLR");
    if (!rearActive) strcpy(rTxt, "---");
    else if (rearStop) strcpy(rTxt, "STP");
    else if (tm.r2wdRearMm < R2WD_TOF_INVALID_MM) snprintf(rTxt, sizeof rTxt, "%3d", (int)(tm.r2wdRearMm / 10));
    else strcpy(rTxt, "CLR");

    uint16_t fCol = frontUsActive ? r2wdRangeCol(tm.r2wdSideLeftMm) : C_MUTED;
    uint16_t rCol = rearActive ? rearCol : C_MUTED;
    uint16_t usCol = (rearStop || (frontUsActive && tm.r2wdSideLeftMm < 250) || (rearActive && tm.r2wdRearMm < 250))
                         ? C_RED
                         : (((frontUsActive && tm.r2wdSideLeftMm <= 600) || (rearActive && tm.r2wdRearMm <= 600)) ? C_ORANGE : C_GREEN);
    canvas->setTextColor(usCol);
    canvas->printf("US F:%-3s R:%-3s", fTxt, rTxt);
    int fBarVal = frontUsActive ? ((tm.r2wdSideLeftMm < R2WD_TOF_INVALID_MM) ? constrain((int)tm.r2wdSideLeftMm, 40, 1500) : 1500) : 0;
    int rBarVal = rearActive ? (rearStop ? 40 : ((tm.r2wdRearMm < R2WD_TOF_INVALID_MM) ? constrain((int)tm.r2wdRearMm, 40, 1500) : 1500)) : 0;
    bar(rx, 134, 40, 6, fBarVal, 1500, fCol);
    bar(rx + 42, 134, 40, 6, rBarVal, 1500, rCol);
  } else {
    bool imuOk = tm.r2wdLinked && ((tm.r2wdStatusFlags & R2WD_STATUS_IMU_OK) != 0);
    canvas->setTextColor(tm.r2wdLinked ? (imuOk ? C_GREEN : C_RED) : C_MUTED);
    canvas->printf("IMU:%s", tm.r2wdLinked ? (imuOk ? "OK" : "OFF") : "--");
  }

  canvas->setTextColor(C_MUTED);
  canvas->setCursor(4, 144);
  canvas->print("ENC SW:8x8 GRID | JOY:MODE | IO7:STOP");
}

void DisplayUI::draw2wdServerMap(const RemoteTelemetry &tm) {
  drawHeader(tm, "PC 2D/3D MAP");
  const int mx = 4, my = 16, mw = 128, mh = 128;
  canvas->fillRect(mx, my, mw, mh, C_BG);
  canvas->drawRect(mx - 1, my - 1, mw + 2, mh + 2, C_BORDER);

  if (tm.srvMapValid) {
    for (int r = 0; r < 64; r++) {
      int py = my + (63 - r) * 2;
      int rowOff = r * 64;
      for (int c = 0; c < 64; c++) {
        int idx = rowOff + c;
        uint8_t v = (tm.srvMapBits[idx >> 2] >> ((idx & 3) * 2)) & 0x03;
        if (v == 0) continue;
        uint16_t col = (v == 2) ? C_CYAN : ((v == 3) ? C_YELLOW : 0x1145);
        canvas->fillRect(mx + c * 2, py, 2, 2, col);
      }
    }

    float resMm = (tm.srvResMm > 0) ? (float)tm.srvResMm : 125.0f;
    float gx = ((float)tm.srvRoverXmm - (float)tm.srvOriginXmm) / resMm;
    float gy = ((float)tm.srvRoverYmm - (float)tm.srvOriginYmm) / resMm;
    if (gx >= 1.0f && gx <= 62.0f && gy >= 1.0f && gy <= 62.0f) {
      int ru = mx + (int)lroundf(gx * 2.0f);
      int rv = my + (int)lroundf((63.0f - gy) * 2.0f);
      float yaw = (float)tm.srvRoverYawCdeg * ((float)M_PI / 18000.0f);
      float du = cosf(yaw), dv = -sinf(yaw);
      float nu = -dv, nv = du;
      uint16_t pCol = tm.r2wdEStop ? C_RED : C_GREEN;
      canvas->fillTriangle(
        ru + (int)lroundf(du * 6.0f), rv + (int)lroundf(dv * 6.0f),
        ru + (int)lroundf(-du * 4.0f - nu * 4.0f), rv + (int)lroundf(-dv * 4.0f - nv * 4.0f),
        ru + (int)lroundf(-du * 4.0f + nu * 4.0f), rv + (int)lroundf(-dv * 4.0f + nv * 4.0f),
        pCol
      );
    }
  } else {
    canvas->setTextSize(1);
    canvas->setTextColor(tm.srvWifiConnected ? C_YELLOW : C_ORANGE);
    canvas->setCursor(mx + 14, my + 54);
    canvas->print(tm.srvWifiConnected ? "SYNCING SERVER..." : "WAIT WIFI Ayush");
  }

  const int rx = 136;
  uint16_t mCol = tm.r2wdEStop ? C_RED : (tm.r2wdMode == R2WD_MODE_AUTO_MAP ? C_CYAN : C_YELLOW);
  canvas->fillRoundRect(rx, 17, 100, 15, 3, tm.r2wdEStop ? 0x4800 : C_CARD);
  canvas->drawRoundRect(rx, 17, 100, 15, 3, mCol);
  canvas->setTextSize(1);
  canvas->setTextColor(mCol);
  canvas->setCursor(rx + 6, 21);
  canvas->print(tm.r2wdEStop ? "E-STOP" : r2wdModeLabel(tm.r2wdMode));

  canvas->setCursor(rx, 36);
  canvas->setTextColor(tm.srvWifiConnected ? C_GREEN : C_YELLOW);
  canvas->print(tm.srvWifiConnected ? "WIFI:Ayush OK" : "WIFI:CONNECT");

  canvas->setTextColor(C_CYAN);
  canvas->setCursor(rx, 48);
  canvas->printf("SRV:%s", tm.srvIpStr);

  uint32_t ageS = tm.srvMapValid ? ((millis() - tm.srvMapUpdatedMs) / 1000u) : 999u;
  canvas->setCursor(rx, 60);
  canvas->setTextColor((tm.srvMapValid && ageS <= 5u) ? C_GREEN : C_ORANGE);
  if (tm.srvMapValid) canvas->printf("SYNC: %lus ago", (unsigned long)ageS);
  else canvas->print("SYNC: WAIT...");

  canvas->setTextColor(C_CYAN);
  canvas->setCursor(rx, 74);
  canvas->printf("3D SQ : %u", (unsigned)tm.srvSurfels);

  canvas->setTextColor(C_GREEN);
  canvas->setCursor(rx, 86);
  canvas->printf("FREE  : %u", (unsigned)tm.srvFreeCells);

  canvas->setTextColor(C_ORANGE);
  canvas->setCursor(rx, 98);
  canvas->printf("WALLS : %u", (unsigned)tm.srvOccCells);

  canvas->setTextColor(C_TEXT);
  canvas->setCursor(rx, 110);
  canvas->printf("GRID  : %umm", (unsigned)tm.srvResMm);

  canvas->setTextColor(C_YELLOW);
  canvas->setCursor(rx, 122);
  canvas->printf("X:%+.1f Y:%+.1f", tm.srvRoverXmm / 1000.0f, tm.srvRoverYmm / 1000.0f);

  canvas->setTextColor(C_MUTED);
  canvas->setCursor(4, 146);
  canvas->print("JOY:MODE | IO7:STOP | ENC SW:DRIVE");
}

void DisplayUI::draw2wdDrive(const RemoteTelemetry &tm) {
  drawHeader(tm, "2WD AIR/DRIVE");
  const int cx = 64, cy = 76;

  canvas->drawCircle(cx, cy, 40, C_BORDER);
  canvas->drawCircle(cx, cy, 39, 0x18C3);
  canvas->drawCircle(cx, cy, 8, 0x10A2);
  canvas->drawFastHLine(cx - 5, cy, 11, C_BORDER);
  canvas->drawFastVLine(cx, cy - 5, 11, C_BORDER);

  float effP = tm.ctrlPitchDeg;
  float effR = -tm.ctrlRollDeg;
  if (tm.airAxis == 1) { effP = tm.ctrlRollDeg; effR = -tm.ctrlPitchDeg; }
  else if (tm.airAxis == 2) { effP = -tm.ctrlPitchDeg; effR = -tm.ctrlRollDeg; }
  else if (tm.airAxis == 3) { effP = tm.ctrlPitchDeg; effR = tm.ctrlRollDeg; }
  else if (tm.airAxis == 4) { effP = -tm.ctrlPitchDeg; effR = tm.ctrlRollDeg; }
  else if (tm.airAxis == 5) { effP = -tm.ctrlRollDeg; effR = tm.ctrlPitchDeg; }

  int bx = cx, by = cy;
  uint16_t bubbleCol = C_CYAN;
  if (tm.ctrlSource == CTRL_AIR_REMOTE) {
    float pClamped = constrain(effP, -25.0f, 25.0f);
    float rClamped = constrain(effR, -35.0f, 35.0f);
    int hy = cy - (int)(pClamped * 1.2f);
    float rRad = rClamped * DEG_TO_RAD;
    int hdx = (int)(cosf(rRad) * 24.0f);
    int hdy = (int)(sinf(rRad) * 24.0f);
    canvas->drawLine(cx - hdx, hy + hdy, cx + hdx, hy - hdy, 0x2145);

    bx = cx + (int)constrain(effR * 1.35f, -34.0f, 34.0f);
    by = cy - (int)constrain(effP * 1.35f, -34.0f, 34.0f);
    bool inDeadband = (fabsf(effP) <= 9.0f && fabsf(effR) <= 9.0f);
    bubbleCol = tm.r2wdEStop ? C_RED : (tm.deadmanEngaged ? (inDeadband ? C_GREEN : C_CYAN) : C_ORANGE);
  } else {
    bx = cx + (int)constrain((tm.r2wdCmdStrPm / 1000.0f) * 34.0f, -34.0f, 34.0f);
    by = cy - (int)constrain((tm.r2wdCmdThrPm / 1000.0f) * 34.0f, -34.0f, 34.0f);
    bubbleCol = tm.r2wdEStop ? C_RED : (tm.isTurbo ? C_YELLOW : C_GREEN);
  }
  canvas->drawLine(cx, cy, bx, by, 0x2987);
  canvas->fillCircle(bx, by, 6, bubbleCol);
  canvas->drawCircle(bx, by, 7, C_TEXT);

  const bool drvFrontUsOk = tm.r2wdLinked && ((tm.r2wdAuxMask & R2WD_AUX_SENS_US_FRONT) != 0);
  const bool drvRearOk = tm.r2wdLinked && ((tm.r2wdAuxMask & R2WD_AUX_SENS_US_REAR) != 0);
  const bool drvRearStop = tm.r2wdLinked && (((tm.r2wdAuxMask & R2WD_AUX_FLAG_REAR_STOP) != 0) || ((tm.r2wdCliffMask & 0x01) != 0));
  const bool drvFrontWarn = drvFrontUsOk && (tm.r2wdSideLeftMm < 200 || (tm.r2wdSideLeftMm < 380 && tm.r2wdCmdThrPm > 100));
  const bool drvRearWarn = drvRearOk && (drvRearStop || tm.r2wdRearMm < 250 || (tm.r2wdRearMm < 450 && tm.r2wdCmdThrPm < -100));

  canvas->setTextSize(1);
  canvas->setCursor(4, 17);
  if (!tm.r2wdLinked) {
    canvas->setTextColor(C_MUTED); canvas->print("F-US: --");
  } else if (!drvFrontUsOk) {
    canvas->setTextColor(C_MUTED); canvas->print("F-US: N/A");
  } else if (tm.r2wdSideLeftMm < R2WD_TOF_INVALID_MM) {
    canvas->setTextColor(r2wdRangeCol(tm.r2wdSideLeftMm));
    canvas->printf("F-US:%3dcm", (int)(tm.r2wdSideLeftMm / 10));
  } else {
    canvas->setTextColor(C_GREEN); canvas->print("F-US: CLR");
  }

  canvas->setCursor(4, 26);
  if (!tm.r2wdLinked) {
    canvas->setTextColor(C_MUTED); canvas->print("R-US: --");
  } else if (!drvRearOk) {
    canvas->setTextColor(C_MUTED); canvas->print("R-US: N/A");
  } else if (drvRearStop) {
    canvas->setTextColor(C_RED); canvas->print("R-US:STOP!");
  } else if (tm.r2wdRearMm < R2WD_TOF_INVALID_MM) {
    canvas->setTextColor(r2wdRangeCol(tm.r2wdRearMm));
    canvas->printf("R-US:%3dcm", (int)(tm.r2wdRearMm / 10));
  } else {
    canvas->setTextColor(C_GREEN); canvas->print("R-US: CLR");
  }

  if (drvFrontUsOk && tm.r2wdSideLeftMm < 600) {
    uint16_t fArcCol = r2wdRangeCol(tm.r2wdSideLeftMm);
    for (int a = 145; a <= 202; a += 13) {
      float a0 = (float)a * DEG_TO_RAD, a1 = (float)(a + 13) * DEG_TO_RAD;
      canvas->drawLine(cx + (int)lroundf(sinf(a0) * 42.0f), cy + (int)lroundf(cosf(a0) * 42.0f),
                       cx + (int)lroundf(sinf(a1) * 42.0f), cy + (int)lroundf(cosf(a1) * 42.0f), fArcCol);
    }
  }
  if (drvRearOk && (drvRearStop || tm.r2wdRearMm < 600)) {
    uint16_t arcCol = drvRearStop ? C_RED : r2wdRangeCol(tm.r2wdRearMm);
    for (int a = -35; a <= 30; a += 13) {
      float a0 = (float)a * DEG_TO_RAD, a1 = (float)(a + 13) * DEG_TO_RAD;
      canvas->drawLine(cx + (int)lroundf(sinf(a0) * 42.0f), cy + (int)lroundf(cosf(a0) * 42.0f),
                       cx + (int)lroundf(sinf(a1) * 42.0f), cy + (int)lroundf(cosf(a1) * 42.0f), arcCol);
    }
  }

  canvas->setTextSize(1);
  canvas->setTextColor(tm.r2wdEStop ? C_RED : C_YELLOW);
  canvas->setCursor(116, 19);
  canvas->printf("MODE: %s", tm.r2wdEStop ? "E-STOP" : r2wdModeLabel(tm.r2wdMode));

  canvas->setTextColor(C_TEXT);
  canvas->setCursor(116, 31); canvas->printf("PITCH: %+5.1f", effP);
  canvas->setCursor(116, 42); canvas->printf("ROLL : %+5.1f", effR);

  int thrPct = tm.r2wdCmdThrPm / 10;
  int strPct = tm.r2wdCmdStrPm / 10;
  canvas->setTextColor(C_MUTED); canvas->setCursor(116, 55); canvas->print("THROTTLE");
  canvas->setTextColor(C_CYAN);  canvas->setCursor(184, 55); canvas->printf("%+4d%%", thrPct);
  canvas->drawRect(116, 65, 116, 7, C_BORDER);
  int tLen = constrain(abs(thrPct) * 56 / 100, 0, 56);
  if (thrPct > 0) canvas->fillRect(174, 67, tLen, 3, C_GREEN);
  else if (thrPct < 0) canvas->fillRect(174 - tLen, 67, tLen, 3, C_CYAN);

  canvas->setTextColor(C_MUTED); canvas->setCursor(116, 76); canvas->print("STEER");
  canvas->setTextColor(C_CYAN);  canvas->setCursor(184, 76); canvas->printf("%+4d%%", strPct);
  canvas->drawRect(116, 86, 116, 7, C_BORDER);
  int sLen = constrain(abs(strPct) * 56 / 100, 0, 56);
  if (strPct > 0) canvas->fillRect(174, 88, sLen, 3, C_GREEN);
  else if (strPct < 0) canvas->fillRect(174 - sLen, 88, sLen, 3, C_CYAN);

  canvas->setTextColor(C_GREEN);
  canvas->setCursor(112, 96);
  canvas->printf("PWR:%3u%%", tm.r2wdMaxPwmPct);

  bool drvTofOk = tm.r2wdLinked && ((tm.r2wdStatusFlags & R2WD_STATUS_TOF_OK) != 0);
  canvas->setCursor(172, 96);
  if (!tm.r2wdLinked) {
    canvas->setTextColor(C_MUTED); canvas->print("TOF: --");
  } else if (!drvTofOk) {
    canvas->setTextColor(C_RED);   canvas->print("TOF:OFF");
  } else if (tm.r2wdMinFrontMm >= R2WD_TOF_INVALID_MM) {
    canvas->setTextColor(C_GREEN); canvas->print("TOF:CLEAR");
  } else {
    canvas->setTextColor(r2wdRangeCol(tm.r2wdMinFrontMm));
    canvas->printf("TOF:%3dcm", (int)(tm.r2wdMinFrontMm / 10));
  }

  float drvSpdMs = constrain(tm.r2wdLinMms / 1000.0f, -9.99f, 9.99f);
  canvas->setTextColor(C_CYAN);
  canvas->setCursor(112, 107);
  canvas->printf("SPEED:%+5.2f m/s", drvSpdMs);
  canvas->setTextColor(C_YELLOW);
  canvas->setCursor(216, 107);
  canvas->print(tm.ctrlSource == CTRL_AIR_REMOTE ? "AIR" : "JOY");

  if (tm.r2wdEStop) {
    canvas->fillRoundRect(6, 120, 228, 18, 3, 0x4800);
    canvas->drawRoundRect(6, 120, 228, 18, 3, C_RED);
    canvas->setTextColor(C_RED); canvas->setCursor(44, 125);
    canvas->print("E-STOP LATCHED (IO7 CLEAR)");
  } else if (drvRearWarn) {
    uint16_t rwCol = (drvRearStop || tm.r2wdRearMm < 250) ? C_RED : C_ORANGE;
    canvas->fillRoundRect(6, 120, 228, 18, 3, (rwCol == C_RED) ? 0x4800 : 0x4200);
    canvas->drawRoundRect(6, 120, 228, 18, 3, rwCol);
    canvas->setTextColor(rwCol == C_RED ? C_RED : C_YELLOW);
    canvas->setCursor(22, 125);
    if (drvRearStop) {
      canvas->printf("REAR US! STOP %dcm (180deg)", (int)(min(tm.r2wdRearMm, (uint16_t)9990) / 10));
    } else {
      canvas->printf("REAR US! PROX %dcm (180deg)", (int)(tm.r2wdRearMm / 10));
    }
  } else if (drvFrontWarn) {
    uint16_t fwCol = (tm.r2wdSideLeftMm < 200) ? C_RED : C_ORANGE;
    canvas->fillRoundRect(6, 120, 228, 18, 3, (fwCol == C_RED) ? 0x4800 : 0x4200);
    canvas->drawRoundRect(6, 120, 228, 18, 3, fwCol);
    canvas->setTextColor(fwCol == C_RED ? C_RED : C_YELLOW);
    canvas->setCursor(22, 125);
    canvas->printf("FRONT US! LOW OBS %dcm (0deg)", (int)(tm.r2wdSideLeftMm / 10));
  } else if (tm.ctrlSource == CTRL_AIR_REMOTE) {
    bool eng = tm.deadmanEngaged;
    canvas->fillRoundRect(6, 120, 228, 18, 3, eng ? 0x0320 : 0x2940);
    canvas->drawRoundRect(6, 120, 228, 18, 3, eng ? C_GREEN : C_ORANGE);
    canvas->setTextColor(eng ? C_GREEN : C_YELLOW);
    canvas->setCursor(eng ? 66 : 46, 125);
    canvas->print(eng ? "ENGAGED - DRIVING" : "HOLD [BOOST/IO8] TO DRIVE");
  } else {
    canvas->fillRoundRect(6, 120, 228, 18, 3, 0x0240);
    canvas->drawRoundRect(6, 120, 228, 18, 3, C_CYAN);
    canvas->setTextColor(C_CYAN);
    canvas->setCursor((tm.r2wdMode == R2WD_MODE_TABLE || tm.r2wdMode == R2WD_MODE_AUTO_MAP) ? 40 : 32, 125);
    canvas->print(tm.r2wdMode == R2WD_MODE_AUTO_MAP ? "3D FRONTIER AUTO-MAP"
                : (tm.r2wdMode == R2WD_MODE_TABLE ? "TABLE CLIFF GUARD AUTO"
                : (tm.r2wdMode == R2WD_MODE_SEMI_AUTO ? "EYES-CLOSED AUTO ASSIST"
                : "JOYSTICK LIVE | IO8:BOOST")));
  }

  canvas->setTextColor(C_MUTED);
  canvas->setCursor(4, 144);
  canvas->print("IO7:ESTOP | IO8:DEADMAN | ENC SW:VIEW");
}

void DisplayUI::draw2wdTof3dRays(const RemoteTelemetry &tm, int vx, int vy, int vw, int vh) {
  canvas->fillRect(vx, vy, vw, vh, 0x0841);
  canvas->drawRect(vx, vy, vw, vh, C_BORDER);

  const float az = tm.r2wdTofAzDeg * DEG_TO_RAD;
  const float el = constrain(tm.r2wdTofElDeg, 5.0f, 60.0f) * DEG_TO_RAD;
  const float ca = cosf(az), sa = sinf(az);
  const float ce = cosf(el), se = sinf(el);

  // Camera view projection in normalized ToF sensor units (1.0 unit ~ 1m, zoomed nicely for 128x118 viewport)
  const float camDist = 2.65f;
  const float focal = (float)vw * 1.15f;
  const float cx0 = (float)vx + (float)vw * 0.48f;
  const float cy0 = (float)vy + (float)vh * 0.56f;

  auto proj = [&](float wx, float wy, float wz, int &sx, int &sy, float &cz) -> bool {
    // World: +X forward, +Y left, +Z up; shift scene slightly forward (+0.55m) for centered framing
    const float sxp = wx - 0.55f;
    const float x1 = sxp * ca + wy * sa;
    const float y1 = -sxp * sa + wy * ca;
    const float z1 = wz;
    const float rx = x1 * ce + z1 * se;
    const float rz = -x1 * se + z1 * ce;
    const float depth = camDist + rx;
    if (depth < 0.25f) return false;
    cz = depth;
    sx = (int)lroundf(cx0 - (y1 / depth) * focal);
    sy = (int)lroundf(cy0 - (rz / depth) * focal);
    return true;
  };

  // Subtle floor perspective reference lines
  for (int i = 0; i <= 4; ++i) {
    const float fx = 0.25f * (float)i + 0.15f;
    int x0, y0, x1, y1;
    float d0, d1;
    if (proj(fx, -0.45f, -0.15f, x0, y0, d0) && proj(fx, 0.45f, -0.15f, x1, y1, d1)) {
      canvas->drawLine(x0, y0, x1, y1, 0x18E3);
    }
  }
  for (int i = -2; i <= 2; ++i) {
    const float fy = 0.20f * (float)i;
    int x0, y0, x1, y1;
    float d0, d1;
    if (proj(0.15f, fy, -0.15f, x0, y0, d0) && proj(1.15f, fy, -0.15f, x1, y1, d1)) {
      canvas->drawLine(x0, y0, x1, y1, 0x18E3);
    }
  }

  // Wireframe VL53L5CX breakout PCB at origin in neon mint (C_GREEN)
  const float pcbHalfW = 0.12f, pcbHalfH = 0.08f, pcbBack = -0.05f, pcbFront = 0.0f;
  int pSx[8], pSy[8];
  bool pOk[8];
  float pd;
  const float corners[8][3] = {
    {pcbBack, -pcbHalfW, -pcbHalfH}, {pcbBack, pcbHalfW, -pcbHalfH},
    {pcbBack, pcbHalfW, pcbHalfH},   {pcbBack, -pcbHalfW, pcbHalfH},
    {pcbFront, -pcbHalfW, -pcbHalfH},{pcbFront, pcbHalfW, -pcbHalfH},
    {pcbFront, pcbHalfW, pcbHalfH},  {pcbFront, -pcbHalfW, pcbHalfH}
  };
  for (int k = 0; k < 8; ++k) {
    pOk[k] = proj(corners[k][0], corners[k][1], corners[k][2], pSx[k], pSy[k], pd);
  }
  const uint8_t edges[12][2] = {
    {0,1},{1,2},{2,3},{3,0},{4,5},{5,6},{6,7},{7,4},{0,4},{1,5},{2,6},{3,7}
  };
  for (int e = 0; e < 12; ++e) {
    const int a = edges[e][0], b = edges[e][1];
    if (pOk[a] && pOk[b]) canvas->drawLine(pSx[a], pSy[a], pSx[b], pSy[b], C_GREEN);
  }

  // Emitter optical origin dot
  int ox = vx + vw / 2, oy = vy + vh / 2;
  float od = 1.0f;
  proj(0.01f, 0.0f, 0.0f, ox, oy, od);

  const int dim = (tm.r2wdGridRes == 16) ? 4 : 8;
  const float halfIdx = 0.5f * (float)(dim - 1);
  const float stepRad = (45.0f * DEG_TO_RAD) / (float)dim;

  struct RayDraw {
    int sx, sy;
    float depth;
    uint16_t col;
  } rays[64];
  int count = 0;

  const bool tofLive = tm.r2wdLinked && ((tm.r2wdStatusFlags & R2WD_STATUS_TOF_OK) != 0);
  if (tofLive) {
    for (int r = 0; r < dim; ++r) {
      const float tz = tanf((halfIdx - (float)r) * stepRad);
      for (int c = 0; c < dim; ++c) {
        const uint8_t c2 = tm.r2wdGrid2cm[r * dim + c];
        if (c2 >= 200) continue;
        uint16_t mm = (uint16_t)c2 * 20u;
        if (mm < 40u) continue;
        if (mm > 2000u) mm = 2000u;
        const float ty = tanf((halfIdx - (float)c) * stepRad);
        const float invN = 1.0f / sqrtf(1.0f + ty * ty + tz * tz);
        const float distM = (float)mm * 0.001f;
        const float hx = distM * invN;
        const float hy = distM * ty * invN;
        const float hz = distM * tz * invN;
        int ex, ey;
        float ed;
        if (!proj(hx, hy, hz, ex, ey, ed)) continue;
        uint16_t col = 0x1A7F;
        if (mm < 250u) col = C_RED;
        else if (mm < 500u) col = C_ORANGE;
        else if (mm < 800u) col = C_YELLOW;
        else if (mm < 1200u) col = C_GREEN;
        else col = C_CYAN;
        rays[count++] = {ex, ey, ed, col};
      }
    }
  }

  // Painter sort back-to-front (largest depth first)
  for (int i = 1; i < count; ++i) {
    RayDraw key = rays[i];
    int j = i - 1;
    while (j >= 0 && rays[j].depth < key.depth) {
      rays[j + 1] = rays[j];
      --j;
    }
    rays[j + 1] = key;
  }

  for (int i = 0; i < count; ++i) {
    const int sx = constrain(rays[i].sx, vx + 1, vx + vw - 2);
    const int sy = constrain(rays[i].sy, vy + 1, vy + vh - 2);
    canvas->drawLine(ox, oy, sx, sy, rays[i].col);
    canvas->fillRect(sx - 1, sy - 1, 3, 3, rays[i].col);
  }
  canvas->fillRect(ox - 1, oy - 1, 3, 3, C_YELLOW);
}

void DisplayUI::draw2wdRadar(const RemoteTelemetry &tm) {
  const int dim = (tm.r2wdGridRes == 16) ? 4 : 8;
  const bool use3d = tm.r2wdTof3dView;
  drawHeader(tm, use3d ? "VL53L5CX 3D RAY" : "VL53L5CX 8x8");

  const int vx = 2, vy = 17, vw = 128, vh = 112;
  const int gx = 4, gy = 18, gSize = 104;
  if (use3d) {
    draw2wdTof3dRays(tm, vx, vy, vw, vh);
  } else {
    const int cellPx = gSize / dim;
    for (int r = 0; r < dim; r++) {
      for (int c = 0; c < dim; c++) {
        uint8_t c2 = tm.r2wdGrid2cm[r * dim + c];
        uint16_t col = 0x10A2;
        if (tm.r2wdLinked && (tm.r2wdStatusFlags & R2WD_STATUS_TOF_OK) && c2 < 200) {
          uint16_t mm = (uint16_t)c2 * 20u;
          if (mm < 250) col = C_RED;
          else if (mm < 500) col = C_ORANGE;
          else if (mm < 950) col = C_GREEN;
          else if (mm < 1800) col = C_CYAN;
          else col = 0x1A7F;
        }
        canvas->fillRect(gx + c * cellPx, gy + r * cellPx, cellPx - 1, cellPx - 1, col);
      }
    }
    canvas->drawRect(gx - 1, gy - 1, gSize + 1, gSize + 1, C_BORDER);
  }

  const int boxX = use3d ? (vx + 16) : (gx + 4);
  const int boxY = use3d ? (vy + 45) : (gy + 41);
  if (!tm.r2wdLinked) {
    canvas->fillRect(boxX, boxY, 96, 22, C_BG);
    canvas->drawRect(boxX, boxY, 96, 22, C_YELLOW);
    canvas->setTextColor(C_YELLOW); canvas->setCursor(boxX + 6, boxY + 7);
    canvas->print("WAIT ROVER...");
  } else if (!(tm.r2wdStatusFlags & R2WD_STATUS_TOF_OK)) {
    canvas->fillRect(boxX - 2, boxY, 100, 22, 0x4800);
    canvas->drawRect(boxX - 2, boxY, 100, 22, C_RED);
    canvas->setTextColor(C_RED); canvas->setCursor(boxX + 2, boxY + 7);
    if (tm.r2wdTofDiag & 0x80) canvas->print("TOF INIT 84KB");
    else if (tm.r2wdTofDiag & 0x40) canvas->print("TOF 0x29 RETRY");
    else if (tm.r2wdI2cCount == 0) canvas->print("I2C:0 CHK19/23");
    else canvas->print("NO 0x29 ON I2C");
  }

  // Right Hardware Diagnostics Column
  const int rx = use3d ? 134 : 112;
  const bool radTofOk = tm.r2wdLinked && ((tm.r2wdStatusFlags & R2WD_STATUS_TOF_OK) != 0);
  canvas->setTextSize(1);
  canvas->setCursor(rx, 18);
  if (!tm.r2wdLinked) {
    canvas->setTextColor(C_YELLOW); canvas->print("TOF: WAIT LINK");
  } else if (radTofOk) {
    canvas->setTextColor(C_YELLOW); canvas->printf("TOF %dx%d %s", dim, dim, dim == 4 ? "60Hz" : "15Hz");
  } else {
    canvas->setTextColor(C_RED);
    if (tm.r2wdTofDiag & 0x80)      canvas->print("TOF: LOADING..");
    else if (tm.r2wdTofDiag & 0x40) canvas->print("TOF: START...");
    else                            canvas->print("TOF: OFFLINE");
  }

  canvas->setCursor(rx, 30);
  if (!radTofOk) {
    canvas->setTextColor(C_MUTED); canvas->print("FRN: --");
  } else if (tm.r2wdMinFrontMm < R2WD_TOF_INVALID_MM) {
    canvas->setTextColor(r2wdRangeCol(tm.r2wdMinFrontMm));
    canvas->printf("FRN:%4umm", tm.r2wdMinFrontMm);
  } else {
    canvas->setTextColor(C_GREEN); canvas->print("FRN: CLEAR");
  }

  char lStr[8], rStr[8];
  if (!radTofOk || tm.r2wdLeftClearMm >= R2WD_TOF_INVALID_MM) strcpy(lStr, "---");
  else snprintf(lStr, sizeof lStr, "%3ucm", (unsigned)(tm.r2wdLeftClearMm / 10));
  if (!radTofOk || tm.r2wdRightClearMm >= R2WD_TOF_INVALID_MM) strcpy(rStr, "---");
  else snprintf(rStr, sizeof rStr, "%3ucm", (unsigned)(tm.r2wdRightClearMm / 10));
  canvas->setTextColor(C_CYAN);
  canvas->setCursor(rx, 42);
  canvas->printf("L:%-4s R:%-4s", lStr, rStr);

  float radSpdMs = constrain(tm.r2wdLinMms / 1000.0f, -9.99f, 9.99f);
  canvas->setTextColor(C_CYAN);
  canvas->setCursor(rx, 54);
  canvas->printf("SPD:%+4.2fm/s", radSpdMs);

  float radDps = constrain(tm.r2wdAngDps10 / 10.0f, -999.9f, 999.9f);
  canvas->setTextColor(C_TEXT);
  canvas->setCursor(rx, 66);
  canvas->printf("TRN:%+5.1fd/s", radDps);

  canvas->setTextColor(C_GREEN);
  canvas->setCursor(rx, 78);
  canvas->printf("ENC:%+4d/%+4d", (int)tm.r2wdEncLeft, (int)tm.r2wdEncRight);

  canvas->setTextColor(C_TEXT);
  canvas->setCursor(rx, 90);
  canvas->printf("P:%+3d R:%+3d deg",
                 (int)lroundf(tm.r2wdPitchCdeg / 100.0f),
                 (int)lroundf(tm.r2wdRollCdeg / 100.0f));

  bool radImuOk = tm.r2wdLinked && ((tm.r2wdStatusFlags & R2WD_STATUS_IMU_OK) != 0);
  canvas->setTextColor(radImuOk ? C_GREEN : C_RED);
  canvas->setCursor(rx, 102);
  canvas->printf("IMU:%-3s CH:%02u", radImuOk ? "OK" : "OFF", tm.r2wdWifiCh);

  if (use3d) {
    canvas->setTextColor(C_ORANGE);
    canvas->setCursor(rx, 114);
    canvas->printf("AZ:%+4d EL:%2d", (int)lroundf(tm.r2wdTofAzDeg), (int)lroundf(tm.r2wdTofElDeg));
  }

  const bool radFrontUsOk = tm.r2wdLinked && ((tm.r2wdAuxMask & R2WD_AUX_SENS_US_FRONT) != 0);
  const bool radRearOk = tm.r2wdLinked && ((tm.r2wdAuxMask & R2WD_AUX_SENS_US_REAR) != 0);
  const bool radRearStop = tm.r2wdLinked && (((tm.r2wdAuxMask & R2WD_AUX_FLAG_REAR_STOP) != 0) || ((tm.r2wdCliffMask & 0x01) != 0));
  const int barX = use3d ? vx : gx;
  const int barY = use3d ? (vy + vh + 3) : (gy + gSize + 5);
  const int barW = use3d ? 62 : 50;
  if (radFrontUsOk || radRearOk) {
    uint16_t radFrontCol = radFrontUsOk ? r2wdRangeCol(tm.r2wdSideLeftMm) : C_MUTED;
    int radFrontBar = radFrontUsOk ? ((tm.r2wdSideLeftMm < R2WD_TOF_INVALID_MM) ? constrain((int)tm.r2wdSideLeftMm, 40, 1500) : 1500) : 0;
    uint16_t radRearCol = radRearOk ? (radRearStop ? C_RED : r2wdRangeCol(tm.r2wdRearMm)) : C_MUTED;
    int radRearBar = radRearOk ? (radRearStop ? 40 : ((tm.r2wdRearMm < R2WD_TOF_INVALID_MM) ? constrain((int)tm.r2wdRearMm, 40, 1500) : 1500)) : 0;
    bar(barX, barY, barW, 8, radFrontBar, 1500, radFrontCol);
    bar(barX + barW + 4, barY, barW, 8, radRearBar, 1500, radRearCol);
  }

  canvas->setCursor(rx, 128);
  if (!tm.r2wdLinked) {
    canvas->setTextColor(C_MUTED);
    canvas->print("F:--   R:--");
  } else {
    uint16_t fUsCol = radFrontUsOk ? r2wdRangeCol(tm.r2wdSideLeftMm) : C_MUTED;
    canvas->setTextColor(fUsCol);
    if (!radFrontUsOk) canvas->print("F:N/A");
    else if (tm.r2wdSideLeftMm < R2WD_TOF_INVALID_MM) canvas->printf("F:%3dcm", (int)(tm.r2wdSideLeftMm / 10));
    else canvas->print("F:CLR");

    uint16_t rUsCol = radRearOk ? (radRearStop ? C_RED : r2wdRangeCol(tm.r2wdRearMm)) : C_MUTED;
    canvas->setCursor(rx + 52, 128);
    canvas->setTextColor(rUsCol);
    if (!radRearOk) canvas->print("R:N/A");
    else if (radRearStop) canvas->print("R:STP");
    else if (tm.r2wdRearMm < R2WD_TOF_INVALID_MM) canvas->printf("R:%3dcm", (int)(tm.r2wdRearMm / 10));
    else canvas->print("R:CLR");
  }

  canvas->setTextColor(C_MUTED);
  canvas->setCursor(4, 144);
  canvas->print(use3d ? "IO7+KNOB:ORB | IO7+SW:8x8" : "IO7+SW:3D RAY | SW:VIEW");
}

int DisplayUI::getVisibleMenuList(const RemoteTelemetry &tm, int outVis[]) const {
  int n = 0;
  auto push = [&](int idx) {
    if (n < MENU_ITEM_COUNT) outVis[n++] = idx;
  };
  push(0); // Target Device
  if (tm.devMode == DEV_ROVER2WD) {
    const int k2wd[] = {33, 43, 34, 38, 39, 40, 35, 36, 37, 13};
    for (int k : k2wd) push(k);
    if (tm.ctrlSource == CTRL_AIR_REMOTE) { push(14); push(21); push(30); }
    push(16); push(17);
  } else if (tm.devMode == DEV_ROVER) {
    const int kmec[] = {9, 10, 11, 12, 15, 13};
    for (int k : kmec) push(k);
    if (tm.ctrlSource == CTRL_AIR_REMOTE) { push(14); push(21); push(30); }
    const int kmec2[] = {16, 17, 18, 19, 20, 31, 32};
    for (int k : kmec2) push(k);
  } else {
    for (int k = 1; k <= 8; k++) push(k);
  }
  const int kCommon[] = {23, 24, 22, 25, 27, 26, 29, 41, 42};
  for (int k : kCommon) push(k);
  return n;
}

void DisplayUI::toggleMenu(const RemoteTelemetry &tm) {
  inMenu = !inMenu;
  if (inMenu) {
    menuDev = tm.devMode;
    menuIndex = (tm.devMode == DEV_ROVER2WD) ? 33 : (tm.devMode == DEV_ROVER ? 9 : 1);
  }
}

void DisplayUI::menuNext(const RemoteTelemetry &tm) {
  if (!inMenu) return;
  int vis[MENU_ITEM_COUNT];
  int n = getVisibleMenuList(tm, vis);
  for (int i = 0; i < n; i++) {
    if (vis[i] == menuIndex) { menuIndex = vis[(i + 1) % n]; return; }
  }
  menuIndex = vis[0];
}

void DisplayUI::menuPrev(const RemoteTelemetry &tm) {
  if (!inMenu) return;
  int vis[MENU_ITEM_COUNT];
  int n = getVisibleMenuList(tm, vis);
  for (int i = 0; i < n; i++) {
    if (vis[i] == menuIndex) { menuIndex = vis[(i + n - 1) % n]; return; }
  }
  menuIndex = vis[0];
}

void DisplayUI::drawMenu(const RemoteTelemetry &tm) {
  const int rows = 6, rowH = 23, top = 18;
  int vis[MENU_ITEM_COUNT];
  int nVis = getVisibleMenuList(tm, vis);
  int pos = 0;
  for (int k = 0; k < nVis; k++) {
    if (vis[k] == menuIndex) { pos = k; break; }
  }
  char mTitle[20];
  snprintf(mTitle, sizeof(mTitle), "%s %d/%d",
           (tm.devMode == DEV_ROVER2WD) ? "2WD" : (tm.devMode == DEV_ROVER ? "MEC" : "ARM"),
           pos + 1, nVis);
  drawHeader(tm, mTitle);
  int first = constrain(pos - rows / 2, 0, max(0, nVis - rows));
  for (int r = 0; r < rows && (first + r) < nVis; r++) {
    int i = vis[first + r], y = top + r * rowH;
    bool sel = (i == menuIndex);
    canvas->fillRoundRect(4, y, 229, rowH - 3, 4, sel ? C_CARD : C_BG);
    if (sel) canvas->drawRoundRect(4, y, 229, rowH - 3, 4, C_GREEN);
    canvas->setTextSize(1);
    canvas->setTextColor(sel ? C_GREEN : C_TEXT);
    canvas->setCursor(10, y + 7); canvas->print(MENU_ITEMS[i]);
    canvas->setCursor(144, y + 7);
    switch (i) {
      case 0: canvas->setTextColor(C_YELLOW); canvas->print(DEV_NAMES[tm.devMode % DEV_COUNT]); break;
      case 1: canvas->setTextColor(C_CYAN); canvas->print(ARM_CTRL_NAMES[tm.armCtrlMode % 4]); break;
      case 2: canvas->setTextColor(C_GREEN); canvas->print(ARM_JOINT_NAMES[tm.armActiveJoint % 6]); break;
      case 3: canvas->setTextColor(C_YELLOW); canvas->print(ARM_PRESET_NAMES[tm.armPresetIdx % 7]); break;
      case 4: canvas->setTextColor(C_CYAN); canvas->print(ARM_CAL_REF_NAMES[tm.armCalRefIdx % 5]); break;
      case 5: {
        uint8_t aj = tm.armActiveJoint % 6;
        if (aj == 5 && tm.armClawMode != 0) {
          canvas->setTextColor(C_ORANGE);
          canvas->printf("Stop %d\xE6s", 1500 + tm.armTrimUs[5]);
        } else {
          canvas->setTextColor(C_GREEN);
          canvas->printf("J%d %+d\xE6s", aj + 1, tm.armTrimUs[aj]);
        }
        break;
      }
      case 6: canvas->setTextColor(C_ORANGE); canvas->print(ARM_CLAW_MODE_NAMES[tm.armClawMode % 3]); break;
      case 7: canvas->setTextColor(C_CYAN); canvas->printf("%dms", tm.armClawStrokeMs); break;
      case 8: canvas->setTextColor(C_YELLOW); canvas->print("L:Opn R:Cls C:0"); break;
      case 9: canvas->setTextColor(C_YELLOW); canvas->print(MODE_NAMES_REMOTE[tm.roverMode % MODE_COUNT]); break;
      case 10: canvas->setTextColor(tm.semiAuto ? C_GREEN : C_MUTED); canvas->print(tm.semiAuto ? "ON (TANK)" : "OFF"); break;
      case 11: canvas->setTextColor(C_GREEN); canvas->printf("%d%%", tm.autoSpeed); break;
      case 12: canvas->setTextColor(tm.crashProtect ? C_GREEN : C_RED); canvas->print(tm.crashProtect ? "ON (ALL)" : "OFF"); break;
      case 13: canvas->setTextColor(C_CYAN); canvas->print(tm.ctrlSource == CTRL_JOYSTICK ? "Joystick" : "Air tilt"); break;
      case 14: canvas->setTextColor(C_GREEN); canvas->print(AIR_AXIS_NAMES[tm.airAxis % 6]); break;
      case 15: canvas->setTextColor(C_GREEN); canvas->printf("%d%%", tm.speedLimit); break;
      case 16: canvas->setTextColor(C_CYAN); canvas->printf("%d%%", tm.deadzonePct); break;
      case 17: {
        const char *expStr = "Linear";
        if (tm.expoPct >= 80) expStr = "Precise";
        else if (tm.expoPct >= 50) expStr = "Sport";
        else if (tm.expoPct >= 20) expStr = "Mild";
        canvas->setTextColor(C_YELLOW); canvas->printf("%s (%d%%)", expStr, tm.expoPct);
        break;
      }
      case 18: canvas->setTextColor(tm.trimFwd == 0 ? C_MUTED : C_CYAN); canvas->printf("%+d%%", tm.trimFwd); break;
      case 19: canvas->setTextColor(tm.trimStrafe == 0 ? C_MUTED : C_CYAN); canvas->printf("%+d%%", tm.trimStrafe); break;
      case 20: canvas->setTextColor(tm.trimYaw == 0 ? C_MUTED : C_CYAN); canvas->printf("%+d%%", tm.trimYaw); break;
      case 21: canvas->setTextColor(C_GREEN); canvas->printf("%d / 10", tm.gyroSmoothing); break;
      case 22: canvas->setTextColor(C_GREEN); canvas->printf("%d%%", tm.brightness); break;
      case 23: canvas->setTextColor(tm.hapticsOn ? C_GREEN : C_RED); canvas->print(tm.hapticsOn ? "ON" : "OFF"); break;
      case 24: canvas->setTextColor(tm.hapticStrength == 0 ? C_RED : C_GREEN); canvas->printf("%d%%", tm.hapticStrength); break;
      case 25: {
        const char *mNames[3] = {"Jog", "3Way", "Cont"};
        canvas->setTextColor(C_CYAN);
        canvas->printf("%s C%uD%u", mNames[tm.encMode % 3], tm.encRawClk ? 1u : 0u, tm.encRawDt ? 1u : 0u);
        break;
      }
      case 26: {
        const char *repNames[4] = {"OFF", "Normal", "Fast", "Slow"};
        canvas->setTextColor(tm.encRepeat ? C_GREEN : C_MUTED);
        canvas->print(repNames[tm.encRepeat % 4]);
        break;
      }
      case 27: {
        const char *pinNames[3] = {"Auto", "IO10(ALT)", "IO17(Std)"};
        canvas->setTextColor(C_YELLOW);
        canvas->print(pinNames[tm.encDtPin % 3]);
        break;
      }
      case 28: {
        const char *sensNames[3] = {"High (1st)", "Norm (2st)", "Low (4st)"};
        canvas->setTextColor(C_CYAN); canvas->print(sensNames[tm.encSens % 3]);
        break;
      }
      case 29: canvas->setTextColor(C_MUTED); canvas->print("click"); break;
      case 30: canvas->setTextColor(C_MUTED); canvas->print("click"); break;
      case 31: canvas->setTextColor(tm.calFlags & CAL_LEVEL_OK ? C_GREEN : C_MUTED); canvas->print(tm.calFlags & CAL_LEVEL_OK ? "done" : "click"); break;
      case 32: canvas->setTextColor(C_MUTED); canvas->print("click"); break;
      case 33: canvas->setTextColor(C_YELLOW); canvas->print(r2wdModeLabel(tm.r2wdMode)); break;
      case 34: {
        uint16_t pwmCol = (tm.r2wdMaxPwmPct > 85) ? C_ORANGE : C_GREEN;
        canvas->setTextColor(pwmCol);
        canvas->printf("%2u%%%s", tm.r2wdMaxPwmPct, (tm.r2wdMaxPwmPct > 85) ? "!" : "");
        bar(172, y + 6, 56, 8, tm.r2wdMaxPwmPct, 95, pwmCol);
        break;
      }
      case 35: canvas->setTextColor(C_CYAN); canvas->print("trigger"); break;
      case 36: canvas->setTextColor(tm.r2wdReturnHome ? C_ORANGE : C_MUTED); canvas->print(tm.r2wdReturnHome ? "ACTIVE" : "OFF"); break;
      case 37: canvas->setTextColor(tm.r2wdUseMag ? C_GREEN : C_RED); canvas->print(tm.r2wdUseMag ? "ON" : "OFF"); break;
      case 38: canvas->setTextColor(tm.r2wdInvLeft ? C_YELLOW : C_MUTED); canvas->print(tm.r2wdInvLeft ? "INVERTED" : "NORMAL"); break;
      case 39: canvas->setTextColor(tm.r2wdInvRight ? C_YELLOW : C_MUTED); canvas->print(tm.r2wdInvRight ? "INVERTED" : "NORMAL"); break;
      case 40: canvas->setTextColor(tm.r2wdRearGuard ? C_GREEN : C_RED); canvas->print(tm.r2wdRearGuard ? "ON" : "OFF"); break;
      case 41: canvas->setTextColor(C_GREEN); canvas->print("SAVE NVS"); break;
      case 42: canvas->setTextColor(C_MUTED); canvas->print("close"); break;
      case 43: canvas->setTextColor(C_CYAN); canvas->print(tm.r2wdTof3dView ? "3D 64-RAY" : "8x8 GRID"); break;
      default: break;
    }
  }
  if (nVis > rows) {
    int barH = rows * rowH - 3;
    int thumbH = max(12, barH * rows / nVis);
    int thumbY = top + (barH - thumbH) * first / (nVis - rows);
    canvas->drawFastVLine(236, top, barH, C_BORDER);
    canvas->fillRect(235, thumbY, 3, thumbH, C_CYAN);
  }
}

void DisplayUI::drawStrip(const RemoteTelemetry &tm) {
  static bool stripInited = false;
  static uint8_t lastStripDevMode = 255;
  if (!stripInited || lastStripDevMode != tm.devMode) {
    tft->fillRect(0, STRIP_Y, 240, 240 - STRIP_Y, 0x0000);
    uint16_t divCol = (tm.devMode == DEV_ARM) ? 0xFD20 : (tm.devMode == DEV_ROVER2WD ? 0x07FF : 0x07E0);
    tft->drawFastHLine(0, STRIP_Y - 1, 240, divCol);
    stripInited = true;
    lastStripDevMode = tm.devMode;
    strcpy(stripLast[0], ""); strcpy(stripLast[1], ""); strcpy(stripLast[2], "");
  }

  char buf[3][24];
  if (tm.devMode == DEV_ARM) {
    // 6-DOF Robotic Arm Telemetry Strip
    snprintf(buf[0], sizeof buf[0], "TCP X%+.0f Y%+.0f", tm.armTcpMm[0], tm.armTcpMm[1]);
    const char *stWord = "HOLDING";
    if (tm.isEStop) stWord = "E-STOP";
    else if (tm.armGripStalled) stWord = "STALL";
    else if (tm.armState == 1) stWord = "MOVING";
    int gripPct = (int)(tm.armJointsDeg[5] * 100.0f / 80.0f);
    snprintf(buf[1], sizeof buf[1], "Z%+.0f  %-7s", tm.armTcpMm[2], stWord);
    snprintf(buf[2], sizeof buf[2], "CLW %2d%% BAT %.1fV", gripPct, tm.vbat);
  } else if (tm.devMode == DEV_ROVER2WD) {
    const char *stStr = tm.r2wdEStop
                            ? "E-STOP"
                            : ((tm.r2wdStatusFlags & R2WD_STATUS_360_SPIN_ACTIVE)
                                   ? "360SCAN"
                                   : r2wdModeLabel(tm.r2wdMode));
    const bool tofOk = (tm.r2wdStatusFlags & R2WD_STATUS_TOF_OK) != 0;
    const char *inTag = (tm.ctrlSource == CTRL_AIR_REMOTE) ? "AIR" : "JOY";
    if (!tm.r2wdLinked) {
      snprintf(buf[0], sizeof buf[0], "2WD WAIT ROVER..");
      snprintf(buf[1], sizeof buf[1], "CH%02u PWR:%3u%% %s", tm.r2wdWifiCh, tm.r2wdMaxPwmPct, inTag);
      snprintf(buf[2], sizeof buf[2], "MODE: %-8s", stStr);
    } else {
      if (tm.r2wdEStop) {
        snprintf(buf[0], sizeof buf[0], "E-STOP!     CH%02u", tm.r2wdWifiCh);
      } else {
        snprintf(buf[0], sizeof buf[0], "%-8s OK CH%02u", stStr, tm.r2wdWifiCh);
      }
      int hdg = ((int)lroundf(tm.r2wdYawCdeg / 100.0f) % 360 + 360) % 360;
      const bool sHasFrontUs = (tm.r2wdAuxMask & R2WD_AUX_SENS_US_FRONT) != 0;
      const bool sHasRear = (tm.r2wdAuxMask & R2WD_AUX_SENS_US_REAR) != 0;
      const bool sRearStop = ((tm.r2wdAuxMask & R2WD_AUX_FLAG_REAR_STOP) != 0) || ((tm.r2wdCliffMask & 0x01) != 0);
      const bool sFrontDanger = sHasFrontUs && (tm.r2wdSideLeftMm < 200 || (tm.r2wdSideLeftMm < 350 && tm.r2wdCmdThrPm > 120));
      const bool sRearDanger = sHasRear && (sRearStop || tm.r2wdRearMm < 250 || (tm.r2wdRearMm < 450 && tm.r2wdCmdThrPm < -120));
      const bool sRearWarn = sHasRear && (tm.r2wdRearMm < 600 && tm.r2wdCmdThrPm < -120);
      if (sRearDanger) {
        if (sRearStop) snprintf(buf[1], sizeof buf[1], "R-US!STOP! %3dcm", (int)(min(tm.r2wdRearMm, (uint16_t)9990) / 10));
        else snprintf(buf[1], sizeof buf[1], "R-US!%3dcm HDG%3d", (int)(tm.r2wdRearMm / 10), hdg);
      } else if (sFrontDanger) {
        snprintf(buf[1], sizeof buf[1], "F-US!%3dcm HDG%3d", (int)(tm.r2wdSideLeftMm / 10), hdg);
      } else if (!tofOk) {
        if (tm.r2wdTofDiag & 0x80)      snprintf(buf[1], sizeof buf[1], "TOF: LOADING FW..");
        else if (tm.r2wdTofDiag & 0x40) snprintf(buf[1], sizeof buf[1], "TOF: STARTING..");
        else if (tm.r2wdI2cCount == 0)  snprintf(buf[1], sizeof buf[1], "I2C ERR PIN 19/23");
        else                            snprintf(buf[1], sizeof buf[1], "TOF 0x29 OFFLINE");
      } else if (sRearWarn) {
        snprintf(buf[1], sizeof buf[1], "R-US:%3dcm HDG%3d", (int)(tm.r2wdRearMm / 10), hdg);
      } else if (tm.r2wdMinFrontMm >= R2WD_TOF_INVALID_MM) {
        snprintf(buf[1], sizeof buf[1], "TOF:CLR   HDG%3d", hdg);
      } else {
        snprintf(buf[1], sizeof buf[1], "TOF:%3dcm HDG%3d", (int)(tm.r2wdMinFrontMm / 10), hdg);
      }
      float spdMs = constrain(tm.r2wdLinMms / 1000.0f, -9.99f, 9.99f);
      snprintf(buf[2], sizeof buf[2], "SPD%+5.2fm/s P:%3u%%", spdMs, tm.r2wdMaxPwmPct);
    }
  } else {
    // Mecanum Rover Telemetry Strip
    float v = 0;
    for (int i = 0; i < 4; i++) v += abs(tm.wheelMmS[i]) / 4.0f;
    snprintf(buf[0], sizeof buf[0], "SPD %4.2f  BAT %.1fV", v / 1000.0f, tm.vbat);
    bool isAuto = (tm.roverMode == MODE_AUTO || tm.semiAuto);
    if (isAuto) {
      const char *stWord = (tm.autoState < 12) ? AUTO_STATE_WORDS[tm.autoState] : "AUTO";
      snprintf(buf[1], sizeof buf[1], "HDG %3d  %-8s", tm.roverHeading, stWord);
    } else {
      snprintf(buf[1], sizeof buf[1], "HDG %3d  %-8s", tm.roverHeading, MODE_NAMES_REMOTE[tm.roverMode % MODE_COUNT]);
    }
    char usStr[8];
    if (tm.ultraMm > 0) snprintf(usStr, sizeof usStr, "%3dcm", tm.ultraMm / 10);
    else snprintf(usStr, sizeof usStr, " --- ");

    char tofStr[8];
    uint16_t minTof = (tm.tofMm[0] > 0 && tm.tofMm[1] > 0) ? min(tm.tofMm[0], tm.tofMm[1]) : max(tm.tofMm[0], tm.tofMm[1]);
    if (minTof > 0) snprintf(tofStr, sizeof tofStr, "%3dcm", minTof / 10);
    else snprintf(tofStr, sizeof tofStr, " --- ");

    snprintf(buf[2], sizeof buf[2], "TOF %s US %s", tofStr, usStr);
  }

  tft->setTextSize(2);
  for (int i = 0; i < 3; i++) {
    if (strcmp(buf[i], stripLast[i]) == 0) continue;
    strcpy(stripLast[i], buf[i]);
    int y = STRIP_Y + 4 + i * 26;
    tft->fillRect(0, y - 2, 240, 24, 0x0000);

    uint16_t rowColor = 0xFFFF; // Pure bold white
    if (i == 0 && tm.vbatPct < 20) rowColor = 0xF800; // Low-battery red warning alert
    if (tm.devMode == DEV_ARM) {
      if (i == 1 && tm.isEStop) rowColor = 0xF800;
      else if (i == 1 && tm.armGripStalled) rowColor = 0xFD20;
    } else if (tm.devMode == DEV_ROVER2WD) {
      const bool sHasFrontUs = (tm.r2wdAuxMask & R2WD_AUX_SENS_US_FRONT) != 0;
      const bool sHasRear = (tm.r2wdAuxMask & R2WD_AUX_SENS_US_REAR) != 0;
      const bool sRearStop = ((tm.r2wdAuxMask & R2WD_AUX_FLAG_REAR_STOP) != 0) || ((tm.r2wdCliffMask & 0x01) != 0);
      const bool sFrontDanger = sHasFrontUs && (tm.r2wdSideLeftMm < 200 || (tm.r2wdSideLeftMm < 350 && tm.r2wdCmdThrPm > 120));
      const bool sRearDanger = sHasRear && (sRearStop || tm.r2wdRearMm < 250 || (tm.r2wdRearMm < 450 && tm.r2wdCmdThrPm < -120));
      const bool sRearWarn = sHasRear && (tm.r2wdRearMm < 600 && tm.r2wdCmdThrPm < -120);
      if (!tm.r2wdLinked && i == 0) rowColor = 0xFFE0;
      else if (i == 0 && tm.r2wdEStop) rowColor = 0xF800;
      else if (i == 0 && tm.r2wdLinked) rowColor = 0x07E0;
      else if (i == 1 && tm.r2wdLinked && (sRearDanger || sFrontDanger)) rowColor = 0xF800;
      else if (i == 1 && tm.r2wdLinked && !(tm.r2wdStatusFlags & R2WD_STATUS_TOF_OK)) rowColor = 0xF800;
      else if (i == 1 && tm.r2wdLinked && tm.r2wdMinFrontMm < 250) rowColor = 0xF800;
      else if (i == 1 && tm.r2wdLinked && sRearWarn) rowColor = 0xFD20;
      else if (i == 1 && tm.r2wdLinked) rowColor = 0x07FF;
    } else {
      bool isAuto = (tm.roverMode == MODE_AUTO || tm.semiAuto);
      if (i == 1 && isAuto) {
        if (tm.autoState == 6 || tm.autoState == 11) rowColor = 0xF800;
        else if (tm.autoState == 1 || tm.autoState == 2) rowColor = 0xFFE0;
        else if (tm.autoState == 0) rowColor = 0x07E0;
        else rowColor = 0x07FF;
      }
    }

    tft->setTextColor(rowColor, 0x0000);
    tft->setCursor(12, y);
    tft->print(buf[i]);
    tft->setCursor(13, y);
    tft->print(buf[i]);
  }
}

void DisplayUI::render(const RemoteTelemetry &tm) {
  canvas->fillScreen(C_BG);
  if (inMenu) drawMenu(tm);
  else if (tm.devMode == DEV_ARM) {
    switch (view) {
      case VIEW_ARM_3D:      drawArm3D(tm); break;
      case VIEW_ARM_JOINTS:  drawArmJoints(tm); break;
      case VIEW_ARM_CONTROL: drawArmControl(tm); break;
      default:               drawArm3D(tm); break;
    }
  } else if (tm.devMode == DEV_ROVER2WD) {
    switch (view) {
      case VIEW_R2WD_MAP:        draw2wdMap(tm); break;
      case VIEW_R2WD_SERVER_MAP: draw2wdServerMap(tm); break;
      case VIEW_R2WD_DRIVE:      draw2wdDrive(tm); break;
      case VIEW_R2WD_RADAR:      draw2wdRadar(tm); break;
      default:                   draw2wdMap(tm); break;
    }
  } else {
    switch (view) {
      case VIEW_ATTITUDE: drawAttitude(tm); break;
      case VIEW_MAP:      drawMap(tm); break;
      case VIEW_SENSORS:  drawSensors(tm); break;
      case VIEW_DRIVE:    drawDrive(tm); break;
      default:            drawAttitude(tm); break;
    }
  }
  canvas->flush();
  drawStrip(tm);
}

int DisplayUI::menuSelect(RemoteTelemetry &tm) {
  if (!inMenu) return ACT_NONE;
  switch (menuIndex) {
    case 0:
      tm.devMode = (tm.devMode + 1) % DEV_COUNT;
      setDeviceMode(tm.devMode);
      return ACT_DEV_TARGET;
    case 1:
      tm.armCtrlMode = (tm.armCtrlMode + 1) % 4;
      return ACT_ARM_CTRL_MODE;
    case 2:
      tm.armActiveJoint = (tm.armActiveJoint + 1) % 6;
      return ACT_ARM_SEL_JOINT;
    case 3:
      return ACT_ARM_PRESET;
    case 4:
      tm.armCalRefIdx = (tm.armCalRefIdx + 1) % 5;
      return ACT_ARM_CAL_ANGLE;
    case 5: {
      uint8_t aj = tm.armActiveJoint % 6;
      tm.armTrimUs[aj] = 0; // Click resets trim of active joint to 0 us
      return ACT_ARM_TRIM_US;
    }
    case 6:
      tm.armClawMode = (tm.armClawMode + 1) % 3;
      return ACT_ARM_CLAW_MODE;
    case 7:
      tm.armClawStrokeMs = (tm.armClawStrokeMs >= 1000) ? 240 : tm.armClawStrokeMs + 80;
      return ACT_ARM_CLAW_STROKE;
    case 8:
      tm.armClawJogCmd = 2; // Click anchors current physical jaw position as 0.0 deg (Open Zero)
      return ACT_ARM_CLAW_JOG;
    case 9:
      tm.roverMode = (tm.roverMode + 1) % MODE_COUNT;
      tm.semiAuto = (tm.roverMode == MODE_AUTO);
      return ACT_MODE;
    case 10:
      tm.semiAuto = !tm.semiAuto;
      tm.roverMode = tm.semiAuto ? MODE_AUTO : MODE_TANK;
      return ACT_SEMI_AUTO;
    case 11:
      tm.autoSpeed = (tm.autoSpeed >= 100) ? 5 : tm.autoSpeed + 5;
      return ACT_AUTO_SPEED;
    case 12:
      tm.crashProtect = !tm.crashProtect;
      return ACT_CRASH_PROT;
    case 13: tm.ctrlSource = (tm.ctrlSource == CTRL_JOYSTICK) ? CTRL_AIR_REMOTE : CTRL_JOYSTICK; return ACT_CTRL;
    case 14: tm.airAxis = (tm.airAxis + 1) % 6; return ACT_AIR_AXIS;
    case 15: tm.speedLimit = (tm.speedLimit >= 100) ? 10 : tm.speedLimit + 5; return ACT_SPEED;
    case 16: tm.deadzonePct = (tm.deadzonePct >= 20) ? 2 : tm.deadzonePct + 2; return ACT_DEADZONE;
    case 17: tm.expoPct = (tm.expoPct >= 90) ? 0 : tm.expoPct + 15; return ACT_EXPO;
    case 18: tm.trimFwd = (tm.trimFwd >= 10) ? -10 : tm.trimFwd + 2; return ACT_TRIM_FWD;
    case 19: tm.trimStrafe = (tm.trimStrafe >= 10) ? -10 : tm.trimStrafe + 2; return ACT_TRIM_STR;
    case 20: tm.trimYaw = (tm.trimYaw >= 10) ? -10 : tm.trimYaw + 2; return ACT_TRIM_YAW;
    case 21: tm.gyroSmoothing = (tm.gyroSmoothing >= 10) ? 1 : tm.gyroSmoothing + 1; return ACT_GYRO_SMOOTH;
    case 22: tm.brightness = (tm.brightness >= 100) ? 10 : tm.brightness + 10; setBacklight(tm.brightness); return ACT_BRIGHT;
    case 23: tm.hapticsOn = !tm.hapticsOn; return ACT_HAPTICS;
    case 24: tm.hapticStrength = (tm.hapticStrength >= 100) ? 0 : tm.hapticStrength + 10; return ACT_HAPTIC_STR;
    case 25: tm.encMode = (tm.encMode + 1) % 3; return ACT_ENC_MODE;
    case 26: tm.encRepeat = (tm.encRepeat + 1) % 4; return ACT_ENC_REPEAT;
    case 27: tm.encDtPin = (tm.encDtPin + 1) % 3; return ACT_ENC_PIN;
    case 28: tm.encSens = (tm.encSens + 1) % 3; return ACT_ENC_SENS;
    case 29: return ACT_CAL_JOY;
    case 30: return ACT_CAL_AIR;
    case 31: return ACT_CAL_LEVEL;
    case 32: return ACT_ZERO_YAW;
    case 33:
      tm.r2wdMode = r2wdModeStep(tm.r2wdMode, 1);
      tm.r2wdEStop = false;
      return ACT_R2WD_MODE;
    case 34:
      tm.r2wdMaxPwmPct = (tm.r2wdMaxPwmPct >= 95) ? 15 : min((int)tm.r2wdMaxPwmPct + 5, 95);
      return ACT_R2WD_MAX_PWM;
    case 35: return ACT_R2WD_SCAN360;
    case 36:
      tm.r2wdReturnHome = !tm.r2wdReturnHome;
      return ACT_R2WD_RET_HOME;
    case 37:
      tm.r2wdUseMag = !tm.r2wdUseMag;
      return ACT_R2WD_MAG_FUSE;
    case 38:
      tm.r2wdInvLeft = !tm.r2wdInvLeft;
      return ACT_R2WD_INV_L;
    case 39:
      tm.r2wdInvRight = !tm.r2wdInvRight;
      return ACT_R2WD_INV_R;
    case 40:
      tm.r2wdRearGuard = !tm.r2wdRearGuard;
      return ACT_R2WD_REAR_GUARD;
    case 41: return ACT_SAVE_SETTINGS;
    case 42: inMenu = false; return ACT_EXIT;
    case 43:
      tm.r2wdTof3dView = !tm.r2wdTof3dView;
      return ACT_R2WD_TOF_VIEW;
  }
  return ACT_NONE;
}

int DisplayUI::menuAdjust(RemoteTelemetry &tm, int dir) {
  if (!inMenu) return ACT_NONE;
  switch (menuIndex) {
    case 0: // Target Device
      if (dir > 0) tm.devMode = (tm.devMode + 1) % DEV_COUNT;
      else tm.devMode = (tm.devMode + DEV_COUNT - 1) % DEV_COUNT;
      setDeviceMode(tm.devMode);
      return ACT_DEV_TARGET;
    case 1: // Arm Ctrl Mode
      if (dir > 0) tm.armCtrlMode = (tm.armCtrlMode + 1) % 4;
      else tm.armCtrlMode = (tm.armCtrlMode + 3) % 4;
      return ACT_ARM_CTRL_MODE;
    case 2: // Arm Sel Joint
      if (dir > 0) tm.armActiveJoint = (tm.armActiveJoint + 1) % 6;
      else tm.armActiveJoint = (tm.armActiveJoint + 5) % 6;
      return ACT_ARM_SEL_JOINT;
    case 3: // Arm Preset
      if (dir > 0) tm.armPresetIdx = (tm.armPresetIdx + 1) % 7;
      else tm.armPresetIdx = (tm.armPresetIdx + 6) % 7;
      return ACT_ARM_PRESET;
    case 4: // Cal Ref Angle (-90, -45, 0, +45, +90)
      if (dir > 0) tm.armCalRefIdx = (tm.armCalRefIdx + 1) % 5;
      else tm.armCalRefIdx = (tm.armCalRefIdx + 4) % 5;
      return ACT_ARM_CAL_ANGLE;
    case 5: { // Servo Trim us (or Claw 360 Stop Pulse trim)
      uint8_t aj = tm.armActiveJoint % 6;
      tm.armTrimUs[aj] = constrain((int)tm.armTrimUs[aj] + dir * 10, -350, 350);
      return ACT_ARM_TRIM_US;
    }
    case 6: // J6 Claw Mode (180 Pos / 360 Cont / 360 Stop Cal)
      if (dir > 0) tm.armClawMode = (tm.armClawMode + 1) % 3;
      else tm.armClawMode = (tm.armClawMode + 2) % 3;
      return ACT_ARM_CLAW_MODE;
    case 7: // Claw Stroke ms
      tm.armClawStrokeMs = constrain((int)tm.armClawStrokeMs + dir * 40, 160, 2000);
      return ACT_ARM_CLAW_STROKE;
    case 8: // Claw Jog Open (-1) / Close (+1)
      tm.armClawJogCmd = (dir > 0) ? 1 : -1;
      return ACT_ARM_CLAW_JOG;
    case 9: // Drive Mode
      if (dir > 0) tm.roverMode = (tm.roverMode + 1) % MODE_COUNT;
      else tm.roverMode = (tm.roverMode + MODE_COUNT - 1) % MODE_COUNT;
      tm.semiAuto = (tm.roverMode == MODE_AUTO);
      return ACT_MODE;
    case 10: // Semi-Auto Mode
      tm.semiAuto = (dir > 0);
      tm.roverMode = tm.semiAuto ? MODE_AUTO : MODE_TANK;
      return ACT_SEMI_AUTO;
    case 11: // Auto Speed
      tm.autoSpeed = constrain((int)tm.autoSpeed + dir * 5, 5, 100);
      return ACT_AUTO_SPEED;
    case 12: // Crash Protect
      tm.crashProtect = (dir > 0);
      return ACT_CRASH_PROT;
    case 13: // Control Input
      tm.ctrlSource = (tm.ctrlSource == CTRL_JOYSTICK) ? CTRL_AIR_REMOTE : CTRL_JOYSTICK;
      return ACT_CTRL;
    case 14: // Air Gyro Axis
      if (dir > 0) tm.airAxis = (tm.airAxis + 1) % 6;
      else tm.airAxis = (tm.airAxis + 5) % 6;
      return ACT_AIR_AXIS;
    case 15: // Speed Limit
      tm.speedLimit = constrain((int)tm.speedLimit + dir * 5, 10, 100);
      return ACT_SPEED;
    case 16: // Deadzone
      tm.deadzonePct = constrain((int)tm.deadzonePct + dir * 2, 2, 20);
      return ACT_DEADZONE;
    case 17: // Expo Curve
      tm.expoPct = constrain((int)tm.expoPct + dir * 15, 0, 90);
      return ACT_EXPO;
    case 18: // Trim Fwd
      tm.trimFwd = constrain((int)tm.trimFwd + dir * 2, -10, 10);
      return ACT_TRIM_FWD;
    case 19: // Trim Strafe
      tm.trimStrafe = constrain((int)tm.trimStrafe + dir * 2, -10, 10);
      return ACT_TRIM_STR;
    case 20: // Trim Yaw
      tm.trimYaw = constrain((int)tm.trimYaw + dir * 2, -10, 10);
      return ACT_TRIM_YAW;
    case 21: // Gyro Smoothing
      tm.gyroSmoothing = constrain((int)tm.gyroSmoothing + dir * 1, 1, 10);
      return ACT_GYRO_SMOOTH;
    case 22: // Brightness
      tm.brightness = constrain((int)tm.brightness + dir * 10, 10, 100);
      setBacklight(tm.brightness);
      return ACT_BRIGHT;
    case 23: // Haptics
      tm.hapticsOn = (dir > 0);
      return ACT_HAPTICS;
    case 24: // Haptic Strength
      tm.hapticStrength = constrain((int)tm.hapticStrength + dir * 10, 0, 100);
      return ACT_HAPTIC_STR;
    case 25: // Enc Mode
      if (dir > 0) tm.encMode = (tm.encMode + 1) % 3;
      else tm.encMode = (tm.encMode + 2) % 3;
      return ACT_ENC_MODE;
    case 26: // Enc Repeat
      if (dir > 0) tm.encRepeat = (tm.encRepeat + 1) % 4;
      else tm.encRepeat = (tm.encRepeat + 3) % 4;
      return ACT_ENC_REPEAT;
    case 27: // Enc DT Pin
      if (dir > 0) tm.encDtPin = (tm.encDtPin + 1) % 3;
      else tm.encDtPin = (tm.encDtPin + 2) % 3;
      return ACT_ENC_PIN;
    case 28: // Enc Sens
      if (dir > 0) tm.encSens = (tm.encSens + 1) % 3;
      else tm.encSens = (tm.encSens + 2) % 3;
      return ACT_ENC_SENS;
    case 33: // 2WD Mode
      tm.r2wdMode = r2wdModeStep(tm.r2wdMode, dir);
      tm.r2wdEStop = false;
      return ACT_R2WD_MODE;
    case 34: // 2WD Max PWM
      tm.r2wdMaxPwmPct = constrain((int)tm.r2wdMaxPwmPct + dir * 5, 15, 95);
      return ACT_R2WD_MAX_PWM;
    case 35: // 2WD 360 Scan
      return ACT_R2WD_SCAN360;
    case 36: // 2WD Return Home
      tm.r2wdReturnHome = (dir > 0);
      return ACT_R2WD_RET_HOME;
    case 37: // 2WD Mag Fuse
      tm.r2wdUseMag = (dir > 0);
      return ACT_R2WD_MAG_FUSE;
    case 38: // 2WD Inv Left
      tm.r2wdInvLeft = (dir > 0);
      return ACT_R2WD_INV_L;
    case 39: // 2WD Inv Right
      tm.r2wdInvRight = (dir > 0);
      return ACT_R2WD_INV_R;
    case 40: // 2WD Rear Guard
      tm.r2wdRearGuard = (dir > 0);
      return ACT_R2WD_REAR_GUARD;
    case 43: // 2WD ToF View
      tm.r2wdTof3dView = (dir > 0);
      return ACT_R2WD_TOF_VIEW;
    default:
      break;
  }
  return ACT_NONE;
}


