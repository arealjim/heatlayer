// SPDX-License-Identifier: MIT
// camera_check.cpp — checks src/thermal-camera.h + the camera-model warp (render_eye_with) on synthetic scenes
// (test_camera.py builds and runs it). Prints one line per check ("ok ..." / "FAIL ...") and exits 1 on any failure.
//   1. camera.json is read (strings, nested lists, notes with quotes) and a bad one is refused;
//   2. a KB4 camera (distortion, off-centre principal point, pitched, rolled, offset from the eyes), a wall at 3 m
//      and a box 0.6 m out: hot dots painted on known pixels land where EACH eye sees those points, within 1 texel;
//      a dot with no mesh behind it lands on the 5 m far plane; the canvas covers the picture from both eyes;
//   3. the pinhole camera made from the panel calibration (tcam::pinhole_of) reproduces today's panel stereo.
//   camera_check --bench N   times the warp (both eyes + the mesh to the head frame) on a 135x128 RoomView-size
//                            grid, N frames, and prints ms per frame.
#include "../src/thermal-camera.h"
#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <vector>
using namespace tstereo;
using namespace tcam;

static int fails = 0;
static std::string here_dir() {  // this file's directory, as the compiler was given it
  std::string f = __FILE__;
  size_t k = f.rfind('/');
  return k == std::string::npos ? "." : f.substr(0, k);
}
static void check(bool ok, const char *what, double a, double b) {
  printf("%s %s %.3f %.3f\n", ok ? "ok" : "FAIL", what, a, b);
  if (!ok) fails++;
}

// a z-facing grid of n x n cells around c, half-size `half`
static void quad(std::vector<V3> &vs, std::vector<uint32_t> &ix, V3 c, float half, int n) {
  uint32_t b = vs.size();
  for (int j = 0; j <= n; j++)
    for (int i = 0; i <= n; i++) vs.push_back(c + v3(half * (2.f * i / n - 1), half * (2.f * j / n - 1), 0));
  for (int j = 0; j < n; j++)
    for (int i = 0; i < n; i++) {
      uint32_t a = b + j * (n + 1) + i;
      ix.insert(ix.end(), {a, a + 1, a + (uint32_t)n + 2, a, a + (uint32_t)n + 2, a + (uint32_t)n + 1});
    }
}

static Cam test_camera() {
  Calib k;
  k.yaw = -3.f; k.pitch = 14.f; k.roll = 2.f; k.fov = 47.f; k.sy = 1.f; k.dx = 0.011f; k.dy = 0.019f;
  Cam c = pinhole_of(k);  // only for its pose; the intrinsics are a real fisheye's
  c.kb4 = true;
  c.fx = 291.f; c.fy = 289.f; c.cx = 126.3f; c.cy = 97.1f;
  c.k[0] = 0.08f; c.k[1] = -0.03f; c.k[2] = 0.01f; c.k[3] = 0.f;
  c.head_from_cam.m[2][3] = -0.02f;  // the lens a little ahead of the eyes
  return c;
}

static int bench(int n) {
  Cam c = test_camera();
  const int TW = 256, TH = 214, PH = 192;
  Canvas cv = canvas_for(c, TW, TH, PH);
  // a RoomView-size mesh in its own frame: 135 x 128 vertices over +-62 x +-58 deg, a room 2-4 m out with a box
  const int GX = 135, GY = 128;
  std::vector<float> xyz;
  for (int j = 0; j < GY; j++)
    for (int i = 0; i < GX; i++) {
      float az = (-62.f + 124.f * i / (GX - 1)) * 3.14159265f / 180, el = (58.f - 116.f * j / (GY - 1)) * 3.14159265f / 180;
      V3 d = v3(sinf(az) * cosf(el), sinf(el), -cosf(az) * cosf(el));
      float r = 2.f + 2.f * (0.5f + 0.5f * sinf(az * 3)) ;
      if (fabsf(az) < 0.2f && fabsf(el + 0.2f) < 0.2f) r = 0.7f;  // a box
      xyz.push_back(d.x * r); xyz.push_back(d.y * r); xyz.push_back(d.z * r);
    }
  std::vector<uint32_t> ix;
  for (int j = 0; j + 1 < GY; j++)
    for (int i = 0; i + 1 < GX; i++) {
      uint32_t a = j * GX + i;
      ix.insert(ix.end(), {a, a + 1, a + GX + 1, a, a + GX + 1, a + GX});
    }
  std::vector<uint8_t> mono((size_t)TW * TH * 4, 60), sbs((size_t)TW * 2 * TH * 4);
  RGBA img; img.w = TW; img.h = TH; img.px = mono.data();
  Projector proj(c, TW, PH);
  M34 W = ypr(3, -2, 1, 0.01f, -0.02f, 0.03f), Hinv = ypr(-5, 4, 0, 0.1f, 1.6f, -0.2f).inverse_rigid();
  std::vector<V3> head(GX * GY);
  Work wk;
  V3 eyes[2] = {v3(-0.0315f, 0, 0), v3(0.0315f, 0, 0)};
  Calib cal;
  cal.yaw = -3.f; cal.pitch = 14.f; cal.roll = 2.f; cal.fov = 47.f; cal.dx = 0.011f; cal.dy = 0.019f;
  std::vector<double> tc, tp;
  long hits = 0;
  for (int f = 0; f < n; f++) {
    for (int model = 0; model < 2; model++) {
      auto t0 = std::chrono::steady_clock::now();
      for (int i = 0; i < GX * GY; i++) head[i] = Hinv.apply(W.apply(v3(xyz[i * 3], xyz[i * 3 + 1], xyz[i * 3 + 2])));
      for (int e = 0; e < 2; e++) {
        uint8_t *half = sbs.data() + (size_t)e * TW * 4;
        if (model == 0)
          hits += render_eye_with(img, proj, TW, PH, cv.panel, eyes[e], head.data(), GX * GY, ix.data(), ix.size(), half,
                                  (size_t)TW * 8, wk, 5.f);
        else
          render_eye(img, cal, cv.panel, eyes[e], head.data(), GX * GY, ix.data(), ix.size(), half, (size_t)TW * 8, wk);
      }
      double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
      (model ? tp : tc).push_back(ms);
    }
  }
  auto stat = [](std::vector<double> v, const char *what) {
    std::sort(v.begin(), v.end());
    double s = 0;
    for (double x : v) s += x;
    printf("bench %s: mean %.2f ms, median %.2f, p95 %.2f, max %.2f per frame (both eyes, %d frames)\n", what,
           s / v.size(), v[v.size() / 2], v[(size_t)(v.size() * 0.95)], v.back(), (int)v.size());
  };
  printf("bench mesh %d vertices, %zu triangles, texture %dx%d per eye; %ld surface texels/frame\n", GX * GY,
         ix.size() / 3, TW, TH, hits / n);
  stat(tc, "camera model");
  stat(tp, "panel model ");
  return 0;
}

int main(int argc, char **argv) {
  if (argc == 3 && !strcmp(argv[1], "--bench")) return bench(atoi(argv[2]));

  // ---------------------------------------------------------------- 1. camera.json
  {
    const char *good = R"({"version": 1, "model": "kb4", "w": 256, "h": 192,
      "fx": 291.5, "fy": 289.25, "cx": 126.3, "cy": 97.1, "k": [0.08, -0.03, 0.01, 0],
      "head_from_cam": [1, 0, 0, 0.011,  0, -1, 0, 0.019,  0, 0, -1, -0.02],
      "rms_deg": 0.142, "fitted_at": "2026-12-17T09:00:00Z",
      "from": ["bundles/a \"quoted\" {dir}", "lights.npz"], "notes": "a [note], with: braces {}", "extra": {"x": [1, [2]]}})";
    Cam c;
    const char *why = "";
    bool ok = parse_camera(good, c, why);
    check(ok && c.kb4 && c.w == 256 && c.h == 192 && fabsf(c.fy - 289.25f) < 1e-4f && fabsf(c.k[1] + 0.03f) < 1e-6f &&
              fabsf(c.head_from_cam.m[1][1] + 1) < 1e-6f && fabsf(c.head_from_cam.m[2][3] + 0.02f) < 1e-6f &&
              fabsf(c.rms_deg - 0.142f) < 1e-5f && c.fitted_at == "2026-12-17T09:00:00Z",
          "camera.json read", ok, c.rms_deg);
    std::string bad = good;
    bad.replace(bad.find("0, -1, 0, 0.019"), 15, "0, -2, 0, 0.019");
    check(!parse_camera(bad, c, why), "a head_from_cam that is not a rotation is refused", 0, 0);
    check(!parse_camera(R"({"w": 256, "h": 192, "fx": 290})", c, why), "missing keys are refused", 0, 0);
    check(!parse_camera("{\"w\": 256,", c, why), "broken JSON is refused", 0, 0);
    Cam p;
    ok = parse_camera(R"({"model": "pinhole", "w": 160, "h": 120, "fx": 200, "fy": 200, "cx": 79.5, "cy": 59.5,
                          "head_from_cam": [1,0,0,0, 0,-1,0,0, 0,0,-1,0]})", p, why);
    float u = 0, v = 0;
    check(ok && !p.kb4 && project_cam(p, v3(0.1f, 0, 1), u, v) && fabsf(u - 99.5f) < 1e-4f, "pinhole, no k", u, 99.5);
  }

  // ---------------------------------------------------------------- 2. a KB4 camera, a wall and a near box
  Cam cam = test_camera();
  {  // unproject inverts project
    float worst = 0;
    for (float u = -0.5f; u <= 255.5f; u += 32)
      for (float v = -0.5f; v <= 191.5f; v += 24) {
        V3 r = unproject(cam, u, v);
        float pu, pv;
        project_cam(cam, r, pu, pv);
        worst = fmaxf(worst, fmaxf(fabsf(pu - u), fabsf(pv - v)));
      }
    check(worst < 0.01f, "KB4 unproject -> project round trip (px)", worst, 0.01);
  }
  const int TW = 256, TH = 192 + 22, PH = 192;
  Canvas cv = canvas_for(cam, TW, TH, PH);
  const Panel &pn = cv.panel;
  Projector proj(cam, TW, PH);
  const M34 &Hc = cam.head_from_cam;
  V3 ct = Hc.col(3);
  auto ray = [&](float u, float v) {  // head-frame unit-ish direction through a pixel
    V3 r = unproject(cam, u, v);
    return Hc.col(0) * r.x + Hc.col(1) * r.y + Hc.col(2) * r.z;
  };
  // the box: 0.2 m square facing z, its centre 0.6 m out on the ray through pixel (130, 90); the wall z = -3
  V3 rb = ray(130, 90);
  V3 boxc = ct + rb * (0.6f / sqrtf(dot(rb, rb)));
  V3 rw = ray(40, 150);
  V3 wallp = ct + rw * ((-3.f - ct.z) / rw.z);
  std::vector<V3> vs;
  std::vector<uint32_t> ix;
  quad(vs, ix, v3(0, 0, -3), 5.0f, 100);
  uint32_t wall_end_v = vs.size(), wall_end_i = ix.size();
  quad(vs, ix, boxc, 0.1f, 8);
  (void)wall_end_v;

  std::vector<uint8_t> mono((size_t)TW * TH * 4, 40);
  for (size_t i = 3; i < mono.size(); i += 4) mono[i] = 255;
  for (int y = PH; y < TH; y++)
    for (int x = 0; x < TW; x++) mono[((size_t)y * TW + x) * 4] = 7;  // the strip
  auto paint = [&](int u, int v, int ch) {  // a 3x3 dot of pure colour on channel ch
    for (int dy = -1; dy <= 1; dy++)
      for (int dx = -1; dx <= 1; dx++) {
        uint8_t *p = &mono[((size_t)(v + dy) * TW + u + dx) * 4];
        p[0] = p[1] = p[2] = 0;
        p[ch] = 250;
      }
  };
  paint(130, 90, 0);   // red: the box
  paint(40, 150, 2);   // blue: the wall
  RGBA img; img.w = TW; img.h = TH; img.px = mono.data();
  float ipd = 0.063f;
  std::vector<uint8_t> sbs((size_t)TW * 2 * TH * 4);
  Work wk;
  // where an eye sees a head-frame point on the canvas texture (texel centres at integer coords)
  auto seen = [&](V3 eye, V3 P, float &x, float &y) {
    float t = dot(pn.F, pn.C - eye) / dot(pn.F, P - eye);
    V3 p = eye + (P - eye) * t - pn.C;
    x = (dot(pn.R, p) / pn.w + 0.5f) * TW - 0.5f;
    y = (0.5f - dot(pn.U, p) / pn.h) * TH - 0.5f;
  };
  // the weighted centre of channel ch's excess over the others, near (x0, y0), in one half
  auto centre = [&](const std::vector<uint8_t> &buf, int stride_px, int off, int ch, float x0, float y0, float &x,
                    float &y) {
    double sx = 0, sy = 0, n = 0;
    for (int yy = (int)y0 - 12; yy <= (int)y0 + 12; yy++)
      for (int xx = (int)x0 - 12; xx <= (int)x0 + 12; xx++) {
        if (xx < 0 || yy < 0 || xx >= TW || yy >= PH) continue;
        const uint8_t *p = &buf[((size_t)yy * stride_px + off + xx) * 4];
        int o1 = (ch + 1) % 3, o2 = (ch + 2) % 3;
        double w = p[ch] - (p[o1] > p[o2] ? p[o1] : p[o2]);
        if (w > 0) { sx += w * xx; sy += w * yy; n += w; }
      }
    x = n ? sx / n : -99;
    y = n ? sy / n : -99;
  };
  const char *names[2] = {"L", "R"};
  float bx[2];
  for (int e = 0; e < 2; e++) {
    V3 eye = v3(e ? ipd / 2 : -ipd / 2, 0, 0);
    render_eye_with(img, proj, TW, PH, pn, eye, vs.data(), vs.size(), ix.data(), ix.size(),
                    sbs.data() + (size_t)e * TW * 4, (size_t)TW * 2 * 4, wk, 5.f);
    float ex, ey, gx, gy;
    char what[96];
    seen(eye, boxc, ex, ey);
    centre(sbs, TW * 2, e * TW, 0, ex, ey, gx, gy);
    bx[e] = gx;
    snprintf(what, sizeof what, "%s eye: box dot where the eye sees the box (dx dy texels)", names[e]);
    check(hypotf(gx - ex, gy - ey) < 1.f, what, gx - ex, gy - ey);
    seen(eye, wallp, ex, ey);
    centre(sbs, TW * 2, e * TW, 2, ex, ey, gx, gy);
    snprintf(what, sizeof what, "%s eye: wall dot where the eye sees the wall (dx dy texels)", names[e]);
    check(hypotf(gx - ex, gy - ey) < 1.f, what, gx - ex, gy - ey);
    bool strip = true;
    for (int yy = PH; yy < TH; yy++)
      for (int xx = 0; xx < TW; xx++) strip &= sbs[((size_t)yy * TW * 2 + e * TW + xx) * 4] == 7;
    snprintf(what, sizeof what, "%s eye: number strip copied unchanged", names[e]);
    check(strip, what, 0, 0);
    // the canvas covers the picture from this eye: border pixels at 0.5 .. 5 m fall inside the picture rows
    float lo = 1e9f, hi = -1e9f, top = 1e9f, bot = -1e9f;
    for (float d : {0.5f, 1.f, 2.f, 5.f})
      for (int i = 0; i <= 16; i++) {
        float fu = -0.5f + 256.f * i / 16, fv = -0.5f + 192.f * i / 16;
        for (auto uv : {std::make_pair(fu, -0.5f), std::make_pair(fu, 191.5f), std::make_pair(-0.5f, fv),
                        std::make_pair(255.5f, fv)}) {
          V3 r = ray(uv.first, uv.second);
          float x, y;
          seen(eye, ct + r * (d / sqrtf(dot(r, r))), x, y);
          lo = fminf(lo, x); hi = fmaxf(hi, x); top = fminf(top, y); bot = fmaxf(bot, y);
        }
      }
    snprintf(what, sizeof what, "%s eye: canvas covers the picture at 0.5-5 m (x min max)", names[e]);
    check(lo >= -0.5f && hi <= TW - 0.5f && top >= -0.5f && bot <= PH - 0.5f, what, lo, hi);
  }
  // the near box sits at 0.6 m on a canvas 2 m out: its dot moves between the halves by about
  // ipd * (1/0.6 - 1/2) * 2 m / canvas width * TW texels (L minus R)
  float want = ipd * (1 / 0.6f - 1 / 2.f) * 2.f / pn.w * TW;
  check(fabsf((bx[0] - bx[1]) - want) < 0.15f * want, "box disparity between the halves", bx[0] - bx[1], want);

  {  // no mesh behind a dot: the far plane, 5 m out from each eye along the canvas normal
    std::vector<uint8_t> m2 = mono;
    for (int dy = -1; dy <= 1; dy++)
      for (int dx = -1; dx <= 1; dx++) {
        uint8_t *p = &m2[((size_t)(60 + dy) * TW + 200 + dx) * 4];
        p[0] = p[2] = 0; p[1] = 250;  // green
      }
    RGBA i2; i2.w = TW; i2.h = TH; i2.px = m2.data();
    std::vector<V3> v2(vs.begin() + wall_end_v, vs.end());  // the box only: nothing behind the green dot
    std::vector<uint32_t> x2;
    for (size_t k = wall_end_i; k < ix.size(); k++) x2.push_back(ix[k] - wall_end_v);
    for (int e = 0; e < 2; e++) {
      V3 eye = v3(e ? ipd / 2 : -ipd / 2, 0, 0);
      render_eye_with(i2, proj, TW, PH, pn, eye, v2.data(), v2.size(), x2.data(), x2.size(),
                      sbs.data() + (size_t)e * TW * 4, (size_t)TW * 2 * 4, wk, 5.f);
      V3 r = ray(200, 60);
      float s = (5.f + dot(pn.F, eye) - dot(pn.F, ct)) / dot(pn.F, r);
      float ex, ey, gx, gy;
      seen(eye, ct + r * s, ex, ey);
      centre(sbs, TW * 2, e * TW, 1, ex, ey, gx, gy);
      char what[96];
      snprintf(what, sizeof what, "%s eye: no mesh -> the 5 m far plane (dx dy texels)", names[e]);
      check(hypotf(gx - ex, gy - ey) < 1.f, what, gx - ex, gy - ey);
    }
  }
  {  // no mesh at all (the mono fallback): the canvas plane seen from the head's centre
    std::vector<uint8_t> one((size_t)TW * TH * 4);
    V3 c0 = v3(0, 0, 0);
    render_eye_with(img, proj, TW, PH, pn, c0, nullptr, 0, nullptr, 0, one.data(), (size_t)TW * 4, wk,
                    dot(pn.F, pn.C - c0));
    V3 r = ray(40, 150);
    float s = (dot(pn.F, pn.C) - dot(pn.F, ct)) / dot(pn.F, r);
    float ex, ey, gx, gy;
    seen(c0, ct + r * s, ex, ey);
    centre(one, TW, 0, 2, ex, ey, gx, gy);
    check(hypotf(gx - ex, gy - ey) < 1.f, "no mesh: the picture on the canvas plane (dx dy texels)", gx - ex, gy - ey);
  }

  // ---------------------------------------------------------------- 2b. the number strip, flat in the picture
  // The strip under the canvas was out of view, so each eye's half carries it flat, centred under the
  // picture just inside its bottom edge: every strip texel inside the canvas's picture rows and on a texel the eye's
  // own render shows as picture (no mesh: the 5 m far plane per eye; the mono fallback from the head's centre), its
  // bottom within a few texels of the picture's bottom, about as wide as the picture; the rows below left empty; a
  // transparent strip (readouts off) changes nothing. The fitted KB4 test camera and the shipped default camera.
  {
    Cam dflt;
    const char *why = "";
    bool dok = load_camera(here_dir() + "/../share/camera-default.json", dflt, why);  // built from its full path
    check(dok, "share/camera-default.json loads", 0, 0);
    struct Case { const char *name; Cam c; };
    std::vector<Case> cases = {{"kb4", cam}};
    if (dok) cases.push_back({"default", dflt});
    for (auto &k : cases) {
      Canvas kv = canvas_for(k.c, TW, TH, PH);
      const Panel &kp = kv.panel;
      Projector kj(k.c, TW, PH);
      std::vector<uint8_t> src((size_t)TW * TH * 4);
      for (int y = 0; y < TH; y++)
        for (int x = 0; x < TW; x++) {
          uint8_t *p = &src[((size_t)y * TW + x) * 4];
          if (y < PH) { p[0] = p[1] = p[2] = 40; p[3] = 255; continue; }   // the picture: grey 40
          p[0] = p[1] = p[2] = 0; p[3] = 255;                               // the strip: opaque black
          if ((x / 6) % 3 == 0 && y >= PH + 4 && y < TH - 4) { p[0] = 255; p[1] = 220; }  // "digits": yellow
        }
      std::vector<uint8_t> clear = src;  // readouts off: the strip rows fully transparent
      for (size_t i = (size_t)PH * TW * 4; i < clear.size(); i++) clear[i] = 0;
      RGBA si; si.w = TW; si.h = TH; si.px = src.data();
      RGBA ci; ci.w = TW; ci.h = TH; ci.px = clear.data();
      struct View { const char *name; V3 eye; float far; };
      View views[3] = {{"L eye", v3(-ipd / 2, 0, 0), 5.f}, {"R eye", v3(ipd / 2, 0, 0), 5.f},
                       {"mono", v3(0, 0, 0), dot(kp.F, kp.C)}};
      for (auto &vw : views) {
        std::vector<uint8_t> a((size_t)TW * TH * 4), b;
        render_eye_with(si, kj, TW, PH, kp, vw.eye, nullptr, 0, nullptr, 0, a.data(), (size_t)TW * 4, wk, vw.far);
        b = a;
        StripRect r = strip_rect(k.c, kv, vw.eye, TW, TH, PH, 2.0f);
        draw_strip(si, PH, r, b.data(), (size_t)TW * 4);
        long n = 0, yellow = 0, outside = 0;
        int xmin = TW, xmax = -1, ymax = -1;
        for (int y = 0; y < PH; y++)
          for (int x = 0; x < TW; x++) {
            size_t o = ((size_t)y * TW + x) * 4;
            if (!memcmp(&a[o], &b[o], 4)) continue;
            n++;
            yellow += b[o] > 200 && b[o + 1] > 150 && b[o + 2] < 60;
            outside += a[o + 3] != 255;  // not picture in this eye's own render
            xmin = std::min(xmin, x); xmax = std::max(xmax, x); ymax = std::max(ymax, y);
          }
        bool below_empty = true;
        for (size_t i = (size_t)PH * TW * 4; i < b.size(); i += 4) below_empty &= b[i + 3] == 0;
        char what[128];
        snprintf(what, sizeof what, "%s %s: strip drawn (texels, of the rect's)", k.name, vw.name);
        check(r.ok && n > 0.8f * r.w * r.h && yellow > 0, what, n, r.w * r.h);
        snprintf(what, sizeof what, "%s %s: every strip texel on this eye's picture (off it, of all)", k.name, vw.name);
        check(n > 0 && outside == 0, what, outside, n);
        snprintf(what, sizeof what, "%s %s: rows under the picture rows left empty", k.name, vw.name);
        check(below_empty, what, 0, 0);
        // the picture as this eye sees it, at the strip's centre column: its lowest row; its width on the strip's
        // bottom row
        int xc = (xmin + xmax) / 2, pbot = -1, pl = TW, pr = -1;
        for (int y = 0; y < PH; y++)
          if (a[((size_t)y * TW + xc) * 4 + 3] == 255) pbot = y;
        for (int x = 0; x < TW && ymax >= 0; x++)
          if (a[((size_t)ymax * TW + x) * 4 + 3] == 255) { pl = std::min(pl, x); pr = std::max(pr, x); }
        snprintf(what, sizeof what, "%s %s: strip's bottom just inside the picture's (rows above it, picture bottom)",
                 k.name, vw.name);
        check(pbot >= ymax && pbot - ymax <= 6, what, pbot - ymax, pbot);
        snprintf(what, sizeof what, "%s %s: strip centred under the picture (dx texels, width share)", k.name, vw.name);
        float share = (xmax - xmin + 1.f) / (pr - pl + 1.f);
        check(fabsf((xmin + xmax) / 2.f - (pl + pr) / 2.f) < 3.f && share > 0.8f && share <= 1.f, what,
              (xmin + xmax) / 2.f - (pl + pr) / 2.f, share);
        // its angular size: as tall, for its width, as the panel model's strip (22 of 256 picture widths)
        float hm = (r.h * kp.h / TH) / (r.w * kp.w / TW);
        snprintf(what, sizeof what, "%s %s: strip shape (height/width in metres, want)", k.name, vw.name);
        check(fabsf(hm - 22.f / 256) < 1e-3f, what, hm, 22.f / 256);
        // readouts off: the transparent strip leaves the heat as it was
        std::vector<uint8_t> c2((size_t)TW * TH * 4), d2;
        render_eye_with(ci, kj, TW, PH, kp, vw.eye, nullptr, 0, nullptr, 0, c2.data(), (size_t)TW * 4, wk, vw.far);
        d2 = c2;
        draw_strip(ci, PH, strip_rect(k.c, kv, vw.eye, TW, TH, PH, 2.0f), d2.data(), (size_t)TW * 4);
        snprintf(what, sizeof what, "%s %s: readouts off -> no strip, the heat unchanged", k.name, vw.name);
        check(d2 == c2, what, 0, 0);
      }
    }
  }

  // ---------------------------------------------------------------- 3. pinhole = the panel model
  {
    Calib cal;  // the 2026-12-16 fingertip alignment, the panel as heatlayer places it (stereo_check.cpp)
    cal.yaw = -2.514f; cal.pitch = 14.596f; cal.roll = 1.5f; cal.fov = 47.947f; cal.sy = 0.93f;
    cal.dx = 0.011f; cal.dy = 0.019f; cal.pic_w = 256; cal.pic_h = 192;
    const float dist = 2.0f, d2r = 3.14159265f / 180;
    float w = 2 * dist * tanf(cal.fov * d2r / 2), drop = (22 / 2.f) * w / cal.pic_w * cal.sy;
    float fx = sinf(cal.yaw * d2r) * cosf(cal.pitch * d2r), fy = -sinf(cal.pitch * d2r),
          fz = -cosf(cal.yaw * d2r) * cosf(cal.pitch * d2r);
    M34 pose = ypr(-cal.yaw, -cal.pitch, cal.roll, cal.dx + dist * fx, cal.dy + dist * fy - drop, dist * fz);
    Panel pp = panel_from_pose(pose, w, 1.f / cal.sy, TW, TH);
    Cam pin = pinhole_of(cal);
    Projector pj(pin, TW, PH);
    float worst = 0;  // the projections agree
    for (int i = 0; i < 200; i++) {
      V3 P = v3(-1.5f + 3.f * (i % 20) / 19, -1.2f + 2.4f * (i / 20) / 9, -0.7f - 2.5f * (i % 7) / 6);
      float u1, v1, u2, v2;
      bool a = thermal_project(cal, P, u1, v1), b = pj(P, u2, v2);
      if (a && b) worst = fmaxf(worst, fmaxf(fabsf(u1 - u2), fabsf(v1 - v2)));
      else if (a != b) worst = 99;
    }
    check(worst < 2e-3f, "pinhole_of projects as thermal_project (px)", worst, 2e-3);
    std::vector<uint8_t> ramp((size_t)TW * TH * 4);
    for (int y = 0; y < TH; y++)
      for (int x = 0; x < TW; x++) {
        uint8_t *p = &ramp[((size_t)y * TW + x) * 4];
        p[0] = x; p[1] = y; p[2] = (x * 7 + y * 13) & 255; p[3] = 255;
      }
    RGBA ri; ri.w = TW; ri.h = TH; ri.px = ramp.data();
    std::vector<uint8_t> a((size_t)TW * TH * 4), b((size_t)TW * TH * 4);
    long n = 0, off = 0;
    int worstb = 0;
    for (int e = 0; e < 2; e++) {
      V3 eye = v3(e ? ipd / 2 : -ipd / 2, 0, 0);
      render_eye(ri, cal, pp, eye, vs.data(), vs.size(), ix.data(), ix.size(), a.data(), (size_t)TW * 4, wk);
      render_eye_with(ri, pj, TW, PH, pp, eye, vs.data(), vs.size(), ix.data(), ix.size(), b.data(), (size_t)TW * 4, wk);
      for (size_t i = 0; i < a.size(); i++) {
        int d = abs(a[i] - b[i]);
        worstb = d > worstb ? d : worstb;
        off += d > 1;
        n++;
      }
    }
    check(off <= n / 2000, "pinhole camera model == panel stereo (bytes off by > 1, of all)", off, n);
    printf("info pinhole vs panel: largest byte difference %d\n", worstb);
  }
  return fails ? 1 : 0;
}
