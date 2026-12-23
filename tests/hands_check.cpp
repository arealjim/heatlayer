// SPDX-License-Identifier: MIT
// hands_check.cpp — checks src/thermal-hands.h + the occluder pass of the camera-model warp (render_eye_with with
// tstereo::Occluders) on synthetic scenes (test_hands.py builds and runs it). One line per check ("ok ..." /
// "FAIL ..."), exit 1 on any failure.
//   1. the ray-capsule test against brute force (body, caps, misses, a sphere);
//   2. a wall at 2 m (the only thing in the mesh) and a warm hand (a 4 cm sphere) 0.4 m out on the thermal camera's
//      axis: the thermal camera is the KB4 one of camera_check, above and between the eyes. With the hand as an
//      occluder the hot blob lands where EACH eye sees the hand, within ~1 texel; without, it lands where that eye
//      sees the wall point behind the hand along the camera's ray (the predicted parallax, several texels off);
//      the warm gate keeps a cold "hand" at the mesh's depth; a hand behind the wall changes nothing;
//   3. FHHANDS1 files: capsules read, landmarks turned into capsules, a torn or foreign file refused.
//   hands_check --bench N   the warp (both eyes) on a RoomView-size mesh, with and without two hands of 24 capsules
//                           each at 0.35-0.5 m, N frames: ms per frame.
#include "../src/thermal-camera.h"
#include "../src/thermal-hands.h"
#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>
using namespace tstereo;
using namespace tcam;

static int fails = 0;
static void check(bool ok, const char *what, double a, double b) {
  printf("%s %s %.3f %.3f\n", ok ? "ok" : "FAIL", what, a, b);
  if (!ok) fails++;
}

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

static Cam test_camera() {  // camera_check's: a real fisheye's intrinsics, pitched, rolled, above and ahead of the eyes
  Calib k;
  k.yaw = -3.f; k.pitch = 14.f; k.roll = 2.f; k.fov = 47.f; k.sy = 1.f; k.dx = 0.011f; k.dy = 0.019f;
  Cam c = pinhole_of(k);
  c.kb4 = true;
  c.fx = 291.f; c.fy = 289.f; c.cx = 126.3f; c.cy = 97.1f;
  c.k[0] = 0.08f; c.k[1] = -0.03f; c.k[2] = 0.01f; c.k[3] = 0.f;
  c.head_from_cam.m[2][3] = -0.02f;
  c.head_from_cam.m[1][3] = 0.045f;  // the lens ~4.5 cm above the eye line (the mount on the visor's brow)
  return c;
}

static float ray_sphere(V3 o, V3 d, V3 c, float r) {
  V3 oc = o - c;
  float b = dot(d, oc), h = b * b - (dot(oc, oc) - r * r);
  return h > 0 ? -b - sqrtf(h) : -1;
}

// the camera's picture: `hot` where its ray meets the sphere (c, r), else `cold`; strip rows transparent
static std::vector<uint8_t> picture(const Cam &cam, int TW, int TH, int PH, V3 c, float r, uint8_t hot, uint8_t cold) {
  std::vector<uint8_t> px((size_t)TW * TH * 4, 0);
  const M34 &H = cam.head_from_cam;
  for (int v = 0; v < PH; v++)
    for (int u = 0; u < TW; u++) {
      V3 q = unproject(cam, (u + 0.5f) * cam.w / TW - 0.5f, (v + 0.5f) * cam.h / PH - 0.5f);
      V3 d = H.apply(q) - H.col(3);
      d = d * (1.f / sqrtf(dot(d, d)));
      uint8_t g = ray_sphere(H.col(3), d, c, r) > 0 ? hot : cold;
      uint8_t *p = px.data() + ((size_t)v * TW + u) * 4;
      p[0] = p[1] = p[2] = g;
      p[3] = 255;
    }
  return px;
}

struct Blob {
  double x = 0, y = 0;
  long n = 0;
};
static Blob blob(const uint8_t *half, int TW, int PH, size_t stride, int level) {
  Blob b;
  for (int y = 0; y < PH; y++)
    for (int x = 0; x < TW; x++) {
      const uint8_t *p = half + (size_t)y * stride + (size_t)x * 4;
      if (p[0] >= level) b.x += x + 0.5, b.y += y + 0.5, b.n++;
    }
  if (b.n) b.x /= b.n, b.y /= b.n;
  return b;
}

static bool write_file(const char *path, const std::vector<uint8_t> &b) {
  FILE *f = fopen(path, "wb");
  if (!f) return false;
  bool ok = fwrite(b.data(), 1, b.size(), f) == b.size();
  fclose(f);
  return ok;
}
static void put32(std::vector<uint8_t> &b, size_t at, uint32_t v) { memcpy(b.data() + at, &v, 4); }
static void putf(std::vector<uint8_t> &b, size_t at, float v) { memcpy(b.data() + at, &v, 4); }
static void put64(std::vector<uint8_t> &b, size_t at, uint64_t v) { memcpy(b.data() + at, &v, 8); }
static std::vector<uint8_t> fh_file(uint64_t seq) {
  std::vector<uint8_t> b(thands::kV1Size + 1024 + 128, 0);  // a v3 file is longer; readers take the v1 part
  memcpy(b.data(), "FHHANDS1", 8);
  put32(b, 8, 3);
  put32(b, 12, (uint32_t)b.size());
  put64(b, 16, seq);
  put64(b, 24, 123456789000ull);
  return b;
}

// a flat open right hand, palm facing the head, wrist at w (head frame), fingers up: MediaPipe's 21 landmarks
static void flat_hand(V3 w, float pts[21][3]) {
  const float fx[5] = {-0.035f, -0.02f, 0.f, 0.018f, 0.034f};
  const float len[5] = {0.03f, 0.045f, 0.05f, 0.047f, 0.038f};
  V3 p[21];
  p[0] = w;
  for (int f = 0; f < 5; f++)
    for (int j = 0; j < 4; j++)
      p[1 + f * 4 + j] = w + v3(fx[f] * (f == 0 ? 1.4f - 0.1f * j : 1.f), (f == 0 ? 0.02f : 0.08f) + len[f] * j * 0.7f, 0);
  for (int i = 0; i < 21; i++) pts[i][0] = p[i].x, pts[i][1] = p[i].y, pts[i][2] = p[i].z;
}

static int bench(int n) {
  Cam c = test_camera();
  const int TW = 256, TH = 214, PH = 192;
  Canvas cv = canvas_for(c, TW, TH, PH);
  const int GX = 135, GY = 128;
  std::vector<V3> head;
  for (int j = 0; j < GY; j++)
    for (int i = 0; i < GX; i++) {
      float az = (-62.f + 124.f * i / (GX - 1)) * 3.14159265f / 180, el = (58.f - 116.f * j / (GY - 1)) * 3.14159265f / 180;
      V3 d = v3(sinf(az) * cosf(el), sinf(el), -cosf(az) * cosf(el));
      float r = 2.f + 2.f * (0.5f + 0.5f * sinf(az * 3));
      head.push_back(d * r);
    }
  std::vector<uint32_t> ix;
  for (int j = 0; j + 1 < GY; j++)
    for (int i = 0; i + 1 < GX; i++) {
      uint32_t a = j * GX + i;
      ix.insert(ix.end(), {a, a + 1, a + GX + 1, a, a + GX + 1, a + GX});
    }
  std::vector<Capsule> caps;
  float pts[21][3];
  flat_hand(v3(-0.08f, -0.12f, -0.38f), pts);
  thands::capsules_from_landmarks(pts, caps);
  flat_hand(v3(0.07f, -0.1f, -0.5f), pts);
  thands::capsules_from_landmarks(pts, caps);
  std::vector<uint8_t> mono((size_t)TW * TH * 4, 60), sbs((size_t)TW * 2 * TH * 4);
  RGBA img; img.w = TW; img.h = TH; img.px = mono.data();
  Projector proj(c, TW, PH);
  Work wk;
  V3 eyes[2] = {v3(-0.0315f, 0, 0), v3(0.0315f, 0, 0)};
  std::vector<double> t0v, t1v;
  long used = 0;
  thands::Shadow sh;
  sh.prepare(c, TW, PH, 1);  // once per camera model, not per picture
  for (int f = 0; f < n; f++)
    for (int with = 0; with < 2; with++) {
      Occluders oc;
      oc.caps = caps.data();
      oc.n = with ? (int)caps.size() : 0;
      auto t0 = std::chrono::steady_clock::now();
      if (with) oc.cam_dist = sh.build(caps.data(), (int)caps.size(), proj), oc.cam_o = sh.o;
      for (int e = 0; e < 2; e++)
        render_eye_with(img, proj, TW, PH, cv.panel, eyes[e], head.data(), head.size(), ix.data(), ix.size(),
                        sbs.data() + (size_t)e * TW * 4, (size_t)TW * 8, wk, 5.f, with ? &oc : nullptr);
      double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
      (with ? t1v : t0v).push_back(ms);
      used += oc.used;
    }
  auto stat = [](std::vector<double> v, const char *what) {
    std::sort(v.begin(), v.end());
    double s = 0;
    for (double x : v) s += x;
    printf("bench %s: mean %.2f ms, median %.2f, p95 %.2f per frame (both eyes, %d frames)\n", what, s / v.size(),
           v[v.size() / 2], v[(size_t)(v.size() * 0.95)], (int)v.size());
    return v[v.size() / 2];
  };
  printf("bench mesh %zu vertices, %zu triangles, %zu hand capsules, %ld hand texels/frame\n", head.size(),
         ix.size() / 3, caps.size(), used / n);
  double a = stat(t0v, "mesh only     "), b = stat(t1v, "mesh + 2 hands");
  printf("bench hands add %.2f ms per frame (median)\n", b - a);
  return 0;
}

int main(int argc, char **argv) {
  if (argc == 3 && !strcmp(argv[1], "--bench")) return bench(atoi(argv[2]));

  // ---------------------------------------------------------------- 1. ray-capsule
  {
    Capsule c;
    c.a = v3(-0.1f, 0, -1); c.b = v3(0.1f, 0, -1); c.r = 0.02f;
    float s = ray_capsule(v3(0, 0, 0), v3(0, 0, -1), c);
    check(fabsf(s - 0.98f) < 1e-4f, "ray meets a capsule's body at its near side", s, 0.98);
    V3 d = v3(0.115f, 0, -1);
    d = d * (1.f / sqrtf(dot(d, d)));
    s = ray_capsule(v3(0, 0, 0), d, c);  // past b: the cap
    float want = ray_sphere(v3(0, 0, 0), d, c.b, c.r);
    check(want > 0 && fabsf(s - want) < 1e-4f, "ray meets a capsule's end cap", s, want);
    s = ray_capsule(v3(0, 0, 0), v3(0, 1, 0), c);
    check(s < 0, "ray past a capsule misses", s, 0);
    Capsule sp;
    sp.a = sp.b = v3(0.01f, 0.005f, -0.4f); sp.r = 0.04f;
    s = ray_capsule(v3(0, 0, 0), v3(0, 0, -1), sp);
    want = ray_sphere(v3(0, 0, 0), v3(0, 0, -1), sp.a, sp.r);
    check(fabsf(s - want) < 1e-4f, "a capsule with both ends at one point is a sphere", s, want);
    // brute force: march along random rays
    srand(7);
    int bad = 0;
    for (int k = 0; k < 400; k++) {
      Capsule q;
      q.a = v3((rand() % 200 - 100) * 1e-3f, (rand() % 200 - 100) * 1e-3f, -0.3f - (rand() % 100) * 1e-3f);
      q.b = q.a + v3((rand() % 100 - 50) * 1e-3f, (rand() % 100 - 50) * 1e-3f, (rand() % 100 - 50) * 1e-3f);
      q.r = 0.005f + (rand() % 20) * 1e-3f;
      V3 dd = v3((rand() % 200 - 100) * 2e-3f, (rand() % 200 - 100) * 2e-3f, -1);
      dd = dd * (1.f / sqrtf(dot(dd, dd)));
      float got = ray_capsule(v3(0, 0, 0), dd, q), march = -1;
      for (float t = 0; t < 1.5f; t += 1e-4f) {
        V3 p = dd * t, ba = q.b - q.a;
        float h = dot(p - q.a, ba) / dot(ba, ba);
        h = h < 0 ? 0 : h > 1 ? 1 : h;
        V3 e = p - q.a - ba * h;
        if (dot(e, e) <= q.r * q.r) { march = t; break; }
      }
      if ((march < 0) != (got < 0) || (march >= 0 && fabsf(march - got) > 5e-4f)) bad++;
    }
    check(bad == 0, "ray-capsule agrees with marching on 400 random rays", bad, 0);
  }

  // ---------------------------------------------------------------- 2. the hand at 0.4 m in front of a wall at 2 m
  {
    Cam c = test_camera();
    const int TW = 256, TH = 214, PH = 192;
    Canvas cv = canvas_for(c, TW, TH, PH);
    const M34 &H = c.head_from_cam;
    V3 cam0 = H.col(3), axis = H.col(2);
    V3 hand = cam0 + axis * (0.4f / -axis.z);  // on the camera's axis, 0.4 m ahead
    hand = hand + H.col(0) * 0.03f;            // a little off-axis (right in the picture)
    const float R = 0.04f, wall = 2.f;
    std::vector<V3> vs;
    std::vector<uint32_t> ix;
    quad(vs, ix, v3(0, 0, -wall), 4.f, 40);
    std::vector<uint8_t> warm = picture(c, TW, TH, PH, hand, R, 255, 40), cold = picture(c, TW, TH, PH, hand, R, 60, 40);
    RGBA img; img.w = TW; img.h = TH; img.px = warm.data();
    Projector proj(c, TW, PH);
    Work wk;
    V3 eyes[2] = {v3(-0.0315f, 0, 0), v3(0.0315f, 0, 0)};
    Capsule cap;
    cap.a = cap.b = hand; cap.r = R;
    thands::Shadow sh;
    sh.prepare(c, TW, PH, 1);
    const float *cd = sh.build(&cap, 1, proj);
    // where the camera's ray through the hand meets the wall: what each eye sees hot without the hand's depth
    V3 ray = hand - cam0;
    V3 behind = cam0 + ray * ((-wall - cam0.z) / ray.z);
    std::vector<uint8_t> sbs((size_t)TW * 2 * TH * 4);
    for (int e = 0; e < 2; e++) {
      float hx, hy, wx, wy;
      canvas_texel(cv.panel, TW, TH, eyes[e], hand, hx, hy);
      canvas_texel(cv.panel, TW, TH, eyes[e], behind, wx, wy);
      uint8_t *half = sbs.data() + (size_t)e * TW * 4;
      render_eye_with(img, proj, TW, PH, cv.panel, eyes[e], vs.data(), vs.size(), ix.data(), ix.size(), half,
                      (size_t)TW * 8, wk, 5.f);
      Blob without = blob(half, TW, PH, (size_t)TW * 8, 200);
      Occluders oc;
      oc.caps = &cap; oc.n = 1; oc.cam_dist = cd; oc.cam_o = sh.o;
      render_eye_with(img, proj, TW, PH, cv.panel, eyes[e], vs.data(), vs.size(), ix.data(), ix.size(), half,
                      (size_t)TW * 8, wk, 5.f, &oc);
      Blob with = blob(half, TW, PH, (size_t)TW * 8, 200);
      double err = hypot(with.x - hx, with.y - hy), off = hypot(without.x - hx, without.y - hy),
             pred = hypot(wx - hx, wy - hy), vs_pred = hypot(without.x - wx, without.y - wy);
      char what[160];
      snprintf(what, sizeof what, "%s eye: with the hand's depth the hot hand is on the hand (texels off, blob size)",
               e ? "right" : "left");
      check(with.n > 50 && err < 1.0, what, err, with.n);
      snprintf(what, sizeof what, "%s eye: without, it is off by the predicted parallax (off, predicted)",
               e ? "right" : "left");
      check(without.n > 50 && pred > 4 && fabs(off - pred) < 1.0 && vs_pred < 1.0, what, off, pred);
      printf("info %s eye: hand seen at (%.1f, %.1f); without its depth the blob is at (%.1f, %.1f), %.1f texels "
             "(%.2f deg) %s and %s\n", e ? "right" : "left", hx, hy, without.x, without.y, off,
             off * cv.panel.w / TW / dot(cv.panel.F, cv.panel.C - eyes[e]) * 180 / 3.14159f,
             without.x > hx ? "right" : "left", without.y > hy ? "down" : "up");
      check(oc.used > 50 && oc.hidden > 20, "texels took the hand's depth; wall texels the camera cannot see left empty",
            oc.used, oc.hidden);

      // the warm gate: a cold "hand" (as dim as the wall) keeps the mesh's depth, exactly as with no occluder
      RGBA ci = img;
      ci.px = cold.data();
      std::vector<uint8_t> a((size_t)TW * TH * 4), b((size_t)TW * TH * 4);
      render_eye_with(ci, proj, TW, PH, cv.panel, eyes[e], vs.data(), vs.size(), ix.data(), ix.size(), a.data(),
                      (size_t)TW * 4, wk, 5.f);
      Occluders g;
      g.caps = &cap; g.n = 1; g.cam_dist = cd; g.cam_o = sh.o;
      g.warm_min = thands::warm_level(img, PH, 0.5f);  // the warm picture's level (147): the cold one never reaches it
      render_eye_with(ci, proj, TW, PH, cv.panel, eyes[e], vs.data(), vs.size(), ix.data(), ix.size(), b.data(),
                      (size_t)TW * 4, wk, 5.f, &g);
      check(g.used == 0, "warm gate: a cold hand does not take its depth", g.used, g.warm_min);
      g.warm_min = thands::warm_level(img, PH, 0.5f);
      g.used = 0;
      render_eye_with(img, proj, TW, PH, cv.panel, eyes[e], vs.data(), vs.size(), ix.data(), ix.size(), b.data(),
                      (size_t)TW * 4, wk, 5.f, &g);
      Blob gated = blob(b.data(), TW, PH, (size_t)TW * 4, 200);
      check(g.used > 50 && hypot(gated.x - hx, gated.y - hy) < 1.0, "warm gate: a warm hand still takes its depth",
            hypot(gated.x - hx, gated.y - hy), g.used);

      // a "hand" behind the wall is hidden by it: nothing changes
      Capsule far = cap;
      far.a = far.b = cam0 + ray * 6.f;  // ~2.4 m: beyond the wall
      Occluders o2;
      o2.caps = &far; o2.n = 1;
      render_eye_with(img, proj, TW, PH, cv.panel, eyes[e], vs.data(), vs.size(), ix.data(), ix.size(), a.data(),
                      (size_t)TW * 4, wk, 5.f);
      render_eye_with(img, proj, TW, PH, cv.panel, eyes[e], vs.data(), vs.size(), ix.data(), ix.size(), b.data(),
                      (size_t)TW * 4, wk, 5.f, &o2);
      check(a == b && o2.used == 0, "an occluder behind the mesh changes nothing", o2.used, 0);
    }
    // no mesh (the far plane only) + the hand: still on the hand
    Occluders oc;
    oc.caps = &cap; oc.n = 1; oc.cam_dist = cd; oc.cam_o = sh.o;
    float hx, hy;
    canvas_texel(cv.panel, TW, TH, eyes[0], hand, hx, hy);
    render_eye_with(img, proj, TW, PH, cv.panel, eyes[0], nullptr, 0, nullptr, 0, sbs.data(), (size_t)TW * 8, wk, 5.f,
                    &oc);
    Blob nb = blob(sbs.data(), TW, PH, (size_t)TW * 8, 200);
    check(hypot(nb.x - hx, nb.y - hy) < 1.0, "no mesh, far plane + the hand: on the hand", hypot(nb.x - hx, nb.y - hy), 0);
  }

  // ---------------------------------------------------------------- 3. FHHANDS1 files
  {
    char path[] = "/tmp/hands_check_XXXXXX";
    int fd = mkstemp(path);
    if (fd >= 0) close(fd);
    std::vector<uint8_t> b = fh_file(42);
    put32(b, thands::kNHands, 1);
    put32(b, thands::kNCaps, 2);
    float cap0[8] = {0.01f, -0.1f, -0.4f, 0.02f, -0.05f, -0.42f, 0.012f, 0.008f};
    float cap1[8] = {0, 0, 0, 0, 0, 0, NAN, 0.01f};  // not a number: dropped
    for (int k = 0; k < 8; k++) putf(b, thands::kCaps + k * 4, cap0[k]), putf(b, thands::kCaps + 32 + k * 4, cap1[k]);
    write_file(path, b);
    thands::Reader rd;
    rd.path = path;
    bool ok = rd.read();
    check(ok && rd.last.nhands == 1 && rd.last.caps.size() == 1 && fabsf(rd.last.caps[0].r - 0.01f) < 1e-6f &&
              fabsf(rd.last.caps[0].b.z + 0.42f) < 1e-6f && rd.last.capture_ns == 123456789000ull,
          "FHHANDS1 capsules read (a bad one dropped)", ok, rd.last.caps.size());
    // landmarks only: capsules made from them
    std::vector<uint8_t> l = fh_file(44);
    put32(l, thands::kNHands, 2);
    float pts[21][3];
    flat_hand(v3(-0.08f, -0.12f, -0.38f), pts);
    for (int h = 0; h < 2; h++)
      for (int j = 0; j < 21; j++)
        for (int k = 0; k < 3; k++) putf(l, thands::kHands + h * thands::kHandSize + 16 + (j * 3 + k) * 4, pts[j][k]);
    write_file(path, l);
    ok = rd.read();
    check(ok && rd.last.nhands == 2 && rd.last.caps.size() == 48, "FHHANDS1 landmarks only: 24 capsules a hand", ok,
          rd.last.caps.size());
    // being written (odd sequence): refused
    std::vector<uint8_t> t = fh_file(45);
    write_file(path, t);
    rd.close_fd();
    ok = rd.read();
    check(!ok, "a file being written (odd sequence) is refused", ok, 0);
    std::vector<uint8_t> x = fh_file(46);
    memcpy(x.data(), "FLRGBA01", 8);
    write_file(path, x);
    rd.close_fd();
    ok = rd.read();
    check(!ok, "a file that is not FHHANDS1 is refused", ok, 0);
    unlink(path);
    rd.close_fd();
    ok = rd.read();
    check(!ok && strstr(rd.why, "no hands file"), "no file: says so", ok, 0);
    // a rigid move: head at the hands' capture -> head at the picture's
    std::vector<Capsule> cs(1);
    cs[0].a = v3(0, 0, -0.4f); cs[0].b = v3(0, 0.05f, -0.4f);
    thands::transform(cs, ypr(10, 0, 0));
    check(fabsf(sqrtf(dot(cs[0].a, cs[0].a)) - 0.4f) < 1e-5f && cs[0].a.x < -0.05f, "capsules move with the head", cs[0].a.x, 0);
  }
  printf("%s\n", fails ? "FAILED" : "all ok");
  return fails ? 1 : 0;
}
