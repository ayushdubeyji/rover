#pragma once
#include <Arduino.h>
#include <Arduino_GFX_Library.h>
#include <math.h>
#include "arm_model.h"

// =============================================================================
// Real-Time Articulated 3D Polygon Mesh Renderer for 6-DOF Robotic Claw Arm
// Renders the 8-Link Articulated CAD Mesh (Silver U-Brackets, MG946R/MG90S
// Servos, Brass Horns, SG90-360 Continuous Claw & Serrated Parallel Jaws)
// =============================================================================

#define ARM_3D_C_BG         0x0000
#define ARM_3D_C_GRID       0x18E3
#define ARM_3D_C_PEDESTAL   0x10A2
#define ARM_3D_C_TCP        0xFFFF
#define ARM_3D_C_STALL      0xF800
#define ARM_3D_C_ESTOP      0xF800

struct ArmNode3D {
  float x, y, z;
};

struct ArmNode2D {
  int16_t sx, sy;
  float depth;
};

class ArmRenderer {
public:
  ArmRenderer() {
    for (uint16_t i = 0; i < ARM_TRI_COUNT; i++) {
      m_order[i] = i;
      m_tri[i][0] = pgm_read_word(&ARM_TRIS[i][0]);
      m_tri[i][1] = pgm_read_word(&ARM_TRIS[i][1]);
      m_tri[i][2] = pgm_read_word(&ARM_TRIS[i][2]);
      m_col[i] = pgm_read_word(&ARM_COLORS[i]);
    }
    for (uint16_t i = 0; i < ARM_VERT_COUNT; i++) {
      m_lx[i] = (int8_t)pgm_read_byte(&ARM_VERTS[i][0]);
      m_ly[i] = (int8_t)pgm_read_byte(&ARM_VERTS[i][1]);
      m_lz[i] = (int8_t)pgm_read_byte(&ARM_VERTS[i][2]);
      m_lid[i] = pgm_read_byte(&ARM_VERTS[i][3]);
    }
  }

  // Forward Kinematics for B0GRRXLGY8:
  // d1 = 72.0mm, a2 = 105.0mm, a3 = 98.0mm, a4 = 28.0mm, d5 = 65.0mm, d6 = 55.0mm
  static void computeFK(const float q[6],
                        ArmNode3D &p0, ArmNode3D &p1, ArmNode3D &p2,
                        ArmNode3D &p3, ArmNode3D &p4, ArmNode3D &p5,
                        ArmNode3D &clawL, ArmNode3D &clawR) {
    const float DEG2RAD = (float)M_PI / 180.0f;
    float yawRad = q[0] * DEG2RAD;
    float cy = cosf(yawRad), sy = sinf(yawRad);

    p0 = {0.0f, 0.0f, 0.0f};
    p1 = {0.0f, 0.0f, 72.0f};

    float phi2 = (90.0f - q[1]) * DEG2RAD;
    float phi3 = (90.0f - q[1] - q[2]) * DEG2RAD;
    float phi4 = (90.0f - q[1] - q[2] - q[3]) * DEG2RAD;

    float r2 = 105.0f * cosf(phi2);
    float z2 = 72.0f + 105.0f * sinf(phi2);
    p2 = {r2 * cy, r2 * sy, z2};

    float r3 = r2 + 98.0f * cosf(phi3);
    float z3 = z2 + 98.0f * sinf(phi3);
    p3 = {r3 * cy, r3 * sy, z3};

    float uTool_r = cosf(phi4), uTool_z = sinf(phi4);
    float nBrk_r = -sinf(phi4), nBrk_z = cosf(phi4);
    float r4 = r3 + 28.0f * nBrk_r + 65.0f * uTool_r;
    float z4 = z3 + 28.0f * nBrk_z + 65.0f * uTool_z;
    p4 = {r4 * cy, r4 * sy, z4};

    float r5 = r4 + 55.0f * uTool_r;
    float z5 = z4 + 55.0f * uTool_z;
    p5 = {r5 * cy, r5 * sy, z5};

    float rollRad = q[4] * DEG2RAD;
    float cRoll = cosf(rollRad), sRoll = sinf(rollRad);

    float lat_x = -sy, lat_y = cy, lat_z = 0.0f;
    float n_x = nBrk_r * cy, n_y = nBrk_r * sy, n_z = nBrk_z;

    float span_x = lat_x * cRoll + n_x * sRoll;
    float span_y = lat_y * cRoll + n_y * sRoll;
    float span_z = lat_z * cRoll + n_z * sRoll;

    float gripRatio = constrain(q[5] / 80.0f, 0.0f, 1.0f);
    float halfSpan = 22.0f * (1.0f - gripRatio) + 4.5f;

    clawL = {
      p5.x - halfSpan * span_x,
      p5.y - halfSpan * span_y,
      p5.z - halfSpan * span_z
    };
    clawR = {
      p5.x + halfSpan * span_x,
      p5.y + halfSpan * span_y,
      p5.z + halfSpan * span_z
    };
  }

  static void projectToScreen(const ArmNode3D &p, int cx, int cy, float scale,
                              float cYaw, float sYaw, float cPitch, float sPitch,
                              ArmNode2D &out) {
    float x1 = -p.x * sYaw + p.y * cYaw;
    float y1 =  p.x * cYaw + p.y * sYaw;
    float z1 =  p.z;

    float yCam = -y1 * sPitch + z1 * cPitch;
    float depth = y1 * cPitch + z1 * sPitch;

    out.sx = cx + (int16_t)lroundf(x1 * scale);
    out.sy = cy - (int16_t)lroundf(yCam * scale);
    out.depth = depth;
  }

  // Complete Articulated 3D CAD Polygon Mesh Render
  void draw(Arduino_GFX *g, int cx, int cy, float scale,
            float camYawDeg, float camPitchDeg,
            const float jointsDeg[6], bool isStalled = false, bool isEStop = false) {
    const float DEG2RAD = (float)M_PI / 180.0f;
    float camYawRad = camYawDeg * DEG2RAD;
    float camPitchRad = camPitchDeg * DEG2RAD;
    float cCamY = cosf(camYawRad), sCamY = sinf(camYawRad);
    float cCamP = cosf(camPitchRad), sCamP = sinf(camPitchRad);

    // 1. Forward Kinematics & Link Coordinate Frames (Links 0..7)
    ArmNode3D p0, p1, p2, p3, p4, p5, clawL, clawR;
    computeFK(jointsDeg, p0, p1, p2, p3, p4, p5, clawL, clawR);

    float jYaw = jointsDeg[0] * DEG2RAD;
    float cYaw = cosf(jYaw), sYaw = sinf(jYaw);
    float phi2 = (90.0f - jointsDeg[1]) * DEG2RAD;
    float phi3 = (90.0f - jointsDeg[1] - jointsDeg[2]) * DEG2RAD;
    float phi4 = (90.0f - jointsDeg[1] - jointsDeg[2] - jointsDeg[3]) * DEG2RAD;
    float roll = jointsDeg[4] * DEG2RAD;
    float cr = cosf(roll), sr = sinf(roll);

    // Origins for Links 0..7
    ArmNode3D orig[8] = {p0, p0, p1, p2, p3, p4, clawL, clawR};

    // 3x3 Rotation Matrices R[link][0..8] (row-major: col0=ex, col1=ey, col2=ez)
    float R[8][9];
    // Link 0: World static base
    R[0][0] = 1; R[0][1] = 0; R[0][2] = 0;
    R[0][3] = 0; R[0][4] = 1; R[0][5] = 0;
    R[0][6] = 0; R[0][7] = 0; R[0][8] = 1;

    // Link 1: Turntable rotated by J1 yaw around Z
    R[1][0] = cYaw; R[1][1] = -sYaw; R[1][2] = 0;
    R[1][3] = sYaw; R[1][4] =  cYaw; R[1][5] = 0;
    R[1][6] =    0; R[1][7] =     0; R[1][8] = 1;

    // Helper for planar pitched links (Link 2, 3, 4)
    const float phis[3] = {phi2, phi3, phi4};
    for (int k = 0; k < 3; k++) {
      int lid = k + 2;
      float cp = cosf(phis[k]), sp = sinf(phis[k]);
      // ex = cp*rad + sp*up, ey = lat, ez = -sp*rad + cp*up
      R[lid][0] = cp * cYaw; R[lid][1] = -sYaw; R[lid][2] = -sp * cYaw;
      R[lid][3] = cp * sYaw; R[lid][4] =  cYaw; R[lid][5] = -sp * sYaw;
      R[lid][6] = sp;        R[lid][7] =     0; R[lid][8] =  cp;
    }

    // Links 5, 6, 7: Rolled around tool axis ex4 by J5 roll
    float ex4_x = R[4][0], ex4_y = R[4][3], ex4_z = R[4][6];
    float ey4_x = R[4][1], ey4_y = R[4][4], ey4_z = R[4][7];
    float ez4_x = R[4][2], ez4_y = R[4][5], ez4_z = R[4][8];

    float ey5_x = cr * ey4_x + sr * ez4_x;
    float ey5_y = cr * ey4_y + sr * ez4_y;
    float ey5_z = cr * ey4_z + sr * ez4_z;

    float ez5_x = -sr * ey4_x + cr * ez4_x;
    float ez5_y = -sr * ey4_y + cr * ez4_y;
    float ez5_z = -sr * ey4_z + cr * ez4_z;

    for (int lid = 5; lid <= 7; lid++) {
      R[lid][0] = ex4_x; R[lid][1] = ey5_x; R[lid][2] = ez5_x;
      R[lid][3] = ex4_y; R[lid][4] = ey5_y; R[lid][5] = ez5_y;
      R[lid][6] = ex4_z; R[lid][7] = ey5_z; R[lid][8] = ez5_z;
    }

    // 2. Ground Pedestal Shadow & Axis Grid
    ArmNode2D s0, s5;
    projectToScreen(p0, cx, cy, scale, cCamY, sCamY, cCamP, sCamP, s0);
    projectToScreen(p5, cx, cy, scale, cCamY, sCamY, cCamP, sCamP, s5);

    int shadowRx = (int)(scale * 62.0f);
    int shadowRy = (int)(scale * 62.0f * sCamP);
    if (shadowRy < 5) shadowRy = 5;
    g->fillEllipse(s0.sx, s0.sy, shadowRx, shadowRy, ARM_3D_C_PEDESTAL);
    g->drawEllipse(s0.sx, s0.sy, shadowRx, shadowRy, ARM_3D_C_GRID);
    g->drawLine(s0.sx - shadowRx, s0.sy, s0.sx + shadowRx, s0.sy, 0x1082);

    // 3. Transform All Mesh Vertices to Camera View Space & Screen Space
    for (uint16_t i = 0; i < ARM_VERT_COUNT; i++) {
      uint8_t lid = m_lid[i];
      if (lid > 7) lid = 0;
      float lx = (float)m_lx[i];
      float ly = (float)m_ly[i];
      float lz = (float)m_lz[i];

      const float *M = R[lid];
      float wx = orig[lid].x + M[0]*lx + M[1]*ly + M[2]*lz;
      float wy = orig[lid].y + M[3]*lx + M[4]*ly + M[5]*lz;
      float wz = orig[lid].z + M[6]*lx + M[7]*ly + M[8]*lz;

      float x1 = -wx * sCamY + wy * cCamY;
      float y1 =  wx * cCamY + wy * sCamY;
      float z1 =  wz;

      float yCam = -y1 * sCamP + z1 * cCamP;
      float depth = y1 * cCamP + z1 * sCamP;

      m_vx[i] = x1;
      m_vy[i] = yCam;
      m_vd[i] = depth;
      m_sx[i] = cx + (int16_t)lroundf(x1 * scale);
      m_sy[i] = cy - (int16_t)lroundf(yCam * scale);
    }

    // 4. Compute Triangle Depth Keys & Directional Flat Shading
    for (uint16_t t = 0; t < ARM_TRI_COUNT; t++) {
      uint16_t a = m_tri[t][0], b = m_tri[t][1], c = m_tri[t][2];
      m_key[t] = (m_vd[a] + m_vd[b] + m_vd[c]) * 0.33333f;

      float ux = m_vx[b] - m_vx[a], uy = m_vy[b] - m_vy[a], ud = m_vd[b] - m_vd[a];
      float wx = m_vx[c] - m_vx[a], wy = m_vy[c] - m_vy[a], wd = m_vd[c] - m_vd[a];
      float nx = uy*wd - ud*wy;
      float ny = ud*wx - ux*wd;
      float nd = ux*wy - uy*wx;
      float nl = sqrtf(nx*nx + ny*ny + nd*nd) + 1e-5f;
      float dot = fabsf((-0.38f*nx + 0.62f*ny - 0.68f*nd) / nl);
      m_shade[t] = (uint8_t)(175 + (int)(80.0f * dot));
    }

    // 5. Painter's Algorithm Depth Sort (Far -> Near) with Hysteresis
    for (uint16_t i = 1; i < ARM_TRI_COUNT; i++) {
      uint16_t v = m_order[i];
      float k = m_key[v];
      int j = (int)i - 1;
      while (j >= 0) {
        float diff = m_key[m_order[j]] - k;
        if (diff < -0.15f || (fabsf(diff) <= 0.15f && m_order[j] < v)) {
          m_order[j + 1] = m_order[j];
          j--;
        } else {
          break;
        }
      }
      m_order[j + 1] = v;
    }

    // 6. Rasterize Shaded 3D Triangles
    for (uint16_t i = 0; i < ARM_TRI_COUNT; i++) {
      uint16_t t = m_order[i];
      uint16_t a = m_tri[t][0], b = m_tri[t][1], c = m_tri[t][2];
      int16_t ax = m_sx[a], ay = m_sy[a];
      int16_t bx = m_sx[b], by = m_sy[b];
      int16_t cx_t = m_sx[c], cy_t = m_sy[c];
      if ((ax == bx && bx == cx_t) || (ay == by && by == cy_t)) continue;

      uint16_t col = m_col[t];
      if (isEStop) {
        col = ARM_3D_C_ESTOP;
      } else if (isStalled && m_lid[a] >= 5) {
        col = ARM_3D_C_STALL;
      }

      uint16_t s = m_shade[t];
      uint16_t r  = (((col >> 11) & 31) * s) >> 8;
      uint16_t gg = (((col >> 5)  & 63) * s) >> 8;
      uint16_t bl = ((col & 31) * s) >> 8;
      g->fillTriangle(ax, ay, bx, by, cx_t, cy_t, (r << 11) | (gg << 5) | bl);
    }

    // 7. Subtle TCP Crosshair Reticle at Claw Grasp Center
    g->drawCircle(s5.sx, s5.sy, 4, ARM_3D_C_TCP);
    g->drawPixel(s5.sx, s5.sy, 0x07FF);

    // 8. Base Coordinate Tripod Gizmo (X=Red, Y=Green, Z=Blue)
    ArmNode3D gX = {24.0f, 0.0f, 0.0f};
    ArmNode3D gY = {0.0f, 24.0f, 0.0f};
    ArmNode3D gZ = {0.0f, 0.0f, 24.0f};
    ArmNode2D sgX, sgY, sgZ;
    projectToScreen(gX, cx, cy, scale, cCamY, sCamY, cCamP, sCamP, sgX);
    projectToScreen(gY, cx, cy, scale, cCamY, sCamY, cCamP, sCamP, sgY);
    projectToScreen(gZ, cx, cy, scale, cCamY, sCamY, cCamP, sCamP, sgZ);

    g->drawLine(s0.sx, s0.sy, sgX.sx, sgX.sy, 0xF800);
    g->drawLine(s0.sx, s0.sy, sgY.sx, sgY.sy, 0x07E0);
    g->drawLine(s0.sx, s0.sy, sgZ.sx, sgZ.sy, 0x041F);
  }

private:
  int8_t   m_lx[ARM_VERT_COUNT], m_ly[ARM_VERT_COUNT], m_lz[ARM_VERT_COUNT];
  uint8_t  m_lid[ARM_VERT_COUNT];
  float    m_vx[ARM_VERT_COUNT], m_vy[ARM_VERT_COUNT], m_vd[ARM_VERT_COUNT];
  int16_t  m_sx[ARM_VERT_COUNT], m_sy[ARM_VERT_COUNT];
  float    m_key[ARM_TRI_COUNT];
  uint8_t  m_shade[ARM_TRI_COUNT];
  uint16_t m_order[ARM_TRI_COUNT];
  uint16_t m_tri[ARM_TRI_COUNT][3];
  uint16_t m_col[ARM_TRI_COUNT];
};
