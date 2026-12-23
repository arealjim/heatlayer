// SPDX-License-Identifier: MIT
// stereo_check.cpp — checks src/thermal-stereo.h on a synthetic scene (test_stereo.py builds and runs it).
// A wall at 3 m and a box 0.6 m out on the thermal camera's axis; the panel placed as heatlayer places it
// (2 m out, the number strip under the picture). A hot texel is painted where the camera sees the box centre and
// another where it sees a wall point; each eye's half must show them where that eye sees those points.
// Prints one line per check ("ok ..." / "FAIL ...") and exits 1 on any failure.
#include "../src/thermal-stereo.h"
#include <cstdio>
#include <vector>
using namespace tstereo;

static int fails = 0;
static void check(bool ok, const char *what, double a, double b) {
  printf("%s %s %.3f %.3f\n", ok ? "ok" : "FAIL", what, a, b);
  if (!ok) fails++;
}

int main() {
  Calib cal;  // the 2026-12-16 fingertip alignment
  cal.yaw = -2.514f; cal.pitch = 14.596f; cal.roll = 0; cal.fov = 47.947f; cal.sy = 0.999f;
  cal.dx = 0.011f; cal.dy = 0.019f; cal.pic_w = 256; cal.pic_h = 192;
  const int TW = 256, TH = 192 + 22, STRIP = 22;
  const float dist = 2.0f, d2r = 3.14159265f / 180;

  // heatlayer's panel_pose
  float w = 2 * dist * tanf(cal.fov * d2r / 2), drop = (STRIP / 2.f) * w / cal.pic_w * cal.sy;
  float fx = sinf(cal.yaw * d2r) * cosf(cal.pitch * d2r), fy = -sinf(cal.pitch * d2r),
        fz = -cosf(cal.yaw * d2r) * cosf(cal.pitch * d2r);
  M34 pose = ypr(-cal.yaw, -cal.pitch, cal.roll, cal.dx + dist * fx, cal.dy + dist * fy - drop, dist * fz);
  Panel pn = panel_from_pose(pose, w, 1.f / cal.sy, TW, TH);

  // the camera's axis (head frame) and the scene: a wall z = -3, a 0.2 m box face at 0.6 m along the axis
  V3 cam = v3(cal.dx, cal.dy, 0), ax = v3(fx, fy, fz);
  V3 boxc = cam + ax * 0.6f;
  std::vector<V3> vs;
  std::vector<uint32_t> ix;
  auto quad = [&](V3 c, float half, int n) {  // a z-facing grid of n x n cells
    uint32_t b = vs.size();
    for (int j = 0; j <= n; j++)
      for (int i = 0; i <= n; i++) vs.push_back(c + v3(half * (2.f * i / n - 1), half * (2.f * j / n - 1), 0));
    for (int j = 0; j < n; j++)
      for (int i = 0; i < n; i++) {
        uint32_t a = b + j * (n + 1) + i;
        ix.insert(ix.end(), {a, a + 1, a + n + 2, a, a + n + 2, a + n + 1});
      }
  };
  quad(v3(0, 0, -3), 4.0f, 80);
  quad(v3(boxc.x, boxc.y, boxc.z), 0.1f, 8);
  V3 wallp = v3(0.9f, -1.3f, -3);  // clear of the box from both eyes

  std::vector<uint8_t> mono((size_t)TW * TH * 4, 40);
  for (int y = 192; y < TH; y++)
    for (int x = 0; x < TW; x++) mono[((size_t)y * TW + x) * 4] = 7;  // the strip: a value to find again
  float bu, bv, wu, wv;
  thermal_project(cal, boxc, bu, bv);
  thermal_project(cal, wallp, wu, wv);
  auto paint = [&](float u, float v, uint8_t r) {
    for (int dy = -1; dy <= 1; dy++)
      for (int dx = -1; dx <= 1; dx++) {
        uint8_t *p = &mono[((size_t)((int)lroundf(v) + dy) * TW + (int)lroundf(u) + dx) * 4];
        p[0] = r; p[1] = 0; p[2] = 0; p[3] = 255;
      }
  };
  paint(bu, bv, 250);
  paint(wu, wv, 200);
  check(fabsf(bu - 127.5f) < 1 && fabsf(bv - 95.5f) < 1, "box on the camera axis -> picture centre", bu, bv);
  RGBA img; img.w = TW; img.h = TH; img.px = mono.data();

  std::vector<uint8_t> sbs((size_t)TW * 2 * TH * 4);
  Work wk;
  float ipd = 0.063f;
  long hits[2];
  for (int e = 0; e < 2; e++) {
    V3 eye = v3(e ? ipd / 2 : -ipd / 2, 0, 0);
    hits[e] = render_eye(img, cal, pn, eye, vs.data(), vs.size(), ix.data(), ix.size(), sbs.data() + (size_t)e * TW * 4,
                         (size_t)TW * 2 * 4, wk);
    // where this eye sees a point on the panel texture
    auto seen = [&](V3 P, float &x, float &y) {
      float t = dot(pn.F, pn.C - eye) / dot(pn.F, P - eye);
      V3 p = eye + (P - eye) * t - pn.C;
      x = (dot(pn.R, p) / pn.w + 0.5f) * TW - 0.5f;
      y = (0.5f - dot(pn.U, p) / pn.h) * TH - 0.5f;
    };
    auto centroid = [&](uint8_t r, float &x, float &y) {
      double sx = 0, sy = 0, n = 0;
      for (int yy = 0; yy < 192; yy++)
        for (int xx = 0; xx < TW; xx++) {
          const uint8_t *p = &sbs[((size_t)yy * TW * 2 + e * TW + xx) * 4];
          if (abs(p[0] - r) < 25 && p[0] > 150 && p[1] == 0) { sx += xx; sy += yy; n++; }
        }
      x = n ? sx / n : -99; y = n ? sy / n : -99;
    };
    float ex, ey, gx, gy;
    seen(boxc, ex, ey);
    centroid(250, gx, gy);
    check(fabsf(gx - ex) < 1.5f && fabsf(gy - ey) < 1.5f, e ? "R eye: box dot where the eye sees the box (x)"
                                                            : "L eye: box dot where the eye sees the box (x)", gx, ex);
    seen(wallp, ex, ey);
    centroid(200, gx, gy);
    check(fabsf(gx - ex) < 1.5f && fabsf(gy - ey) < 1.5f, e ? "R eye: wall dot where the eye sees the wall (x)"
                                                            : "L eye: wall dot where the eye sees the wall (x)", gx, ex);
    bool strip = true;
    for (int yy = 192; yy < TH; yy++)
      for (int xx = 0; xx < TW; xx++) strip &= sbs[((size_t)yy * TW * 2 + e * TW + xx) * 4] == 7;
    check(strip, "number strip copied unchanged", 0, 0);
  }
  check(hits[0] > TW * 192 / 2 && hits[1] > TW * 192 / 2, "most texels found a surface", hits[0], hits[1]);

  // the mono quad sits at 2 m: a 0.6 m box is off by ipd/2 * (1/0.6 - 1/2) in each eye, opposite ways; stereo fixes
  // that, so the box dot moves between the eyes by about ipd * (1/0.6 - 1/2) * dist / w * TW texels
  float xl = -1, xr = -1;
  for (int e = 0; e < 2; e++) {
    double sx = 0, n = 0;
    for (int yy = 0; yy < 192; yy++)
      for (int xx = 0; xx < TW; xx++) {
        const uint8_t *p = &sbs[((size_t)yy * TW * 2 + e * TW + xx) * 4];
        if (p[0] > 230 && p[1] == 0) { sx += xx; n++; }
      }
    (e ? xr : xl) = n ? sx / n : -99;
  }
  float want = ipd * (1 / 0.6f - 1 / dist) * dist / w * TW;
  check(fabsf((xl - xr) - want) < 0.25f * want, "box disparity between the halves", xl - xr, want);

  // no mesh: each half is the mono picture, byte for byte
  std::vector<uint8_t> one((size_t)TW * TH * 4);
  render_eye(img, cal, pn, v3(0, 0, 0), nullptr, 0, nullptr, 0, one.data(), (size_t)TW * 4, wk);
  check(one == mono, "no mesh -> the mono picture", 0, 0);
  return fails ? 1 : 0;
}
