// SPDX-License-Identifier: MIT
// thermal-hands.h — hands (and other near warm things) as occluders for the camera model's warp.
//
// The RoomView mesh is the static room, so a hand held up takes the depth of the wall behind it, and the ~5 cm
// between the thermal camera and each eye turns that into a visible offset (2026-12-17, worn: the hand's heat drawn
// down-right of the hand at ~40 cm). Here: tracked hands as capsules in the head frame at the thermal picture's
// capture time, for tstereo::Occluders (thermal-stereo.h), which gives each eye's ray the hand's depth where it hits
// one nearer than the mesh.
//
// The source is a hands file in Frametop's FHHANDS1 layout (version 1 part only: the header, 2 hands of 21 MediaPipe
// landmarks, up to 64 capsules; metres, OpenVR's head frame at capture_ns, CLOCK_MONOTONIC; rewritten in place under
// a sequence lock). Layout from Frametop's hands/include/fh_hands.h (github.com/Frametop/frametop, MIT, (c) 2026 DeeJanuz): its ft-hands
// tracks bare hands from the headset's own cameras, on the headset, and publishes it at
// /run/user/UID/frametop-hands/hands. SteamVR itself gives no bare-hand joints on the Frame (its OpenVR skeleton is
// animated from the controllers' sensors: driver_cv's CHandPoseLogic), so this is the headset-local source.
// Any other producer can write the same layout (a warm-object feed: one capsule per thing, both ends at its centre,
// the radius its size): that is the hook for non-hand warm objects.
// Plain C++ (POSIX read/pread), no OpenVR: tests/hands_check.cpp exercises it on any machine.
#pragma once
#include <cmath>
#include <cstdint>
#include <cstring>
#include <ctime>
#include <fcntl.h>
#include <string>
#include <unistd.h>
#include <vector>
#include "thermal-camera.h"
#include "thermal-stereo.h"

namespace thands {

using tstereo::Capsule;
using tstereo::M34;
using tstereo::V3;
using tstereo::v3;

// FHHANDS1 version 1 offsets (fh_hands.h: fh_hands_t, 2656 bytes)
constexpr size_t kMagic = 0, kVersion = 8, kSeq = 16, kCapture = 24, kNHands = 40, kNCaps = 44, kHands = 64,
                 kHandSize = 272, kCaps = kHands + 2 * kHandSize, kCapSize = 32, kMaxCaps = 64,
                 kV1Size = kCaps + kMaxCaps * kCapSize;
static_assert(kV1Size == 2656, "FHHANDS1 v1 size");

struct Frame {
  uint64_t capture_ns = 0;
  int nhands = 0;
  std::vector<Capsule> caps;  // head frame at capture_ns
};

// MediaPipe's 21 landmarks -> capsules, for a producer that gives landmarks only: the five finger chains (wrist to
// each knuckle, then the phalanges) and the palm across the knuckles. Radii: fingers ~9 mm, the palm's spokes 14 mm.
inline void capsules_from_landmarks(const float pts[21][3], std::vector<Capsule> &out) {
  static const int bones[][2] = {{0, 1},  {1, 2},   {2, 3},   {3, 4},   {0, 5},   {5, 6},   {6, 7},
                                 {7, 8},  {0, 9},   {9, 10},  {10, 11}, {11, 12}, {0, 13},  {13, 14},
                                 {14, 15}, {15, 16}, {0, 17}, {17, 18}, {18, 19}, {19, 20}, {5, 9},
                                 {9, 13}, {13, 17}, {1, 5}};
  for (auto &b : bones) {
    Capsule c;
    c.a = v3(pts[b[0]][0], pts[b[0]][1], pts[b[0]][2]);
    c.b = v3(pts[b[1]][0], pts[b[1]][1], pts[b[1]][2]);
    bool palm = b[0] == 0 || (b[0] >= 5 && b[1] - b[0] == 4) || (b[0] == 1 && b[1] == 5);
    c.r = palm ? 0.014f : 0.009f;
    out.push_back(c);
  }
}

static inline float f32(const uint8_t *p) { float f; memcpy(&f, p, 4); return f; }
static inline uint32_t u32(const uint8_t *p) { uint32_t v; memcpy(&v, p, 4); return v; }
static inline uint64_t u64(const uint8_t *p) { uint64_t v; memcpy(&v, p, 8); return v; }

// A copy of the file's version 1 part (buf, n bytes) -> Frame. False (and why) when it is not one, or torn (the
// caller compares the sequence numbers). Capsules come from the file's own when it has any, else from the landmarks.
inline bool parse(const uint8_t *buf, size_t n, Frame &f, const char *&why) {
  if (n < kV1Size || memcmp(buf + kMagic, "FHHANDS1", 8) != 0) { why = "not a FHHANDS1 file"; return false; }
  if (u32(buf + kVersion) < 1) { why = "version 0"; return false; }
  uint32_t nh = u32(buf + kNHands), nc = u32(buf + kNCaps);
  if (nh > 2 || nc > kMaxCaps) { why = "implausible counts"; return false; }
  Frame q;
  q.capture_ns = u64(buf + kCapture);
  q.nhands = (int)nh;
  if (nc > 0) {
    for (uint32_t k = 0; k < nc; k++) {
      const uint8_t *p = buf + kCaps + k * kCapSize;
      Capsule c;
      c.a = v3(f32(p), f32(p + 4), f32(p + 8));
      c.b = v3(f32(p + 12), f32(p + 16), f32(p + 20));
      float ra = f32(p + 24), rb = f32(p + 28);
      c.r = 0.5f * (ra + rb);  // a round cone, as a capsule of the mean radius (a hand's are within a few mm)
      if (!std::isfinite(c.a.x + c.a.y + c.a.z + c.b.x + c.b.y + c.b.z + c.r) || !(c.r > 0.001f && c.r < 0.3f) ||
          tstereo::dot(c.a, c.a) > 4 || tstereo::dot(c.b, c.b) > 4)
        continue;  // not a number, or more than 2 m from the head: not a hand
      q.caps.push_back(c);
    }
  } else {
    for (uint32_t h = 0; h < nh; h++) {
      const uint8_t *p = buf + kHands + h * kHandSize + 16;  // id, flags, confidence, reserved, then pts[21][3]
      float pts[21][3];
      bool ok = true;
      for (int j = 0; j < 21 && ok; j++)
        for (int k = 0; k < 3; k++) {
          pts[j][k] = f32(p + (j * 3 + k) * 4);
          ok = ok && std::isfinite(pts[j][k]) && fabsf(pts[j][k]) < 2;
        }
      if (ok) capsules_from_landmarks(pts, q.caps);
    }
  }
  f = q;
  return true;
}

// Reads the hands file each picture (2.6 kB; the tracker rewrites it 20-60 times a second).
struct Reader {
  std::string path;
  Frame last;
  const char *why = "not read yet";
  int fd = -1;
  double next_open = 0;
  std::vector<uint8_t> buf;

  static double mono() {
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return t.tv_sec + t.tv_nsec * 1e-9;
  }
  void close_fd() {
    if (fd >= 0) ::close(fd);
    fd = -1;
  }
  ~Reader() { close_fd(); }
  // True with a fresh copy in `last`; false (and why) when there is no file, it is torn twice, or not one.
  bool read() {
    if (fd < 0) {
      if (mono() < next_open) return false;
      fd = ::open(path.c_str(), O_RDONLY | O_CLOEXEC);
      if (fd < 0) {
        next_open = mono() + 1;  // the tracker is not running: look again in a second
        why = "no hands file (is a hand tracker running?)";
        return false;
      }
    }
    buf.resize(kV1Size);
    for (int tries = 0; tries < 3; tries++) {
      uint8_t s0[8], s1[8];
      if (pread(fd, s0, 8, kSeq) != 8 || pread(fd, buf.data(), kV1Size, 0) != (ssize_t)kV1Size ||
          pread(fd, s1, 8, kSeq) != 8) {
        close_fd();  // replaced, or shrunk: open it again next time
        why = "hands file unreadable";
        return false;
      }
      uint64_t a = u64(s0), b = u64(s1), c = u64(buf.data() + kSeq);
      if (a != b || a != c || (a & 1)) continue;  // being written: again
      Frame f;
      if (!parse(buf.data(), buf.size(), f, why)) return false;
      last = f;
      return true;
    }
    why = "hands file busy (torn reads)";
    return false;
  }
};

// The capsules moved by a rigid transform (head at the hands' capture -> head at the picture's capture).
inline void transform(std::vector<Capsule> &caps, const M34 &m) {
  for (auto &c : caps) {
    c.a = m.apply(c.a);
    c.b = m.apply(c.b);
  }
}

// The camera's own view of the occluders, for Occluders::cam_dist: per picture pixel, the distance from the camera's
// centre to the nearest capsule along that pixel's ray. The rays (head frame, the KB4 lens undone) are worked out once
// per camera model; each picture only tests the pixels inside each capsule's footprint.
struct Shadow {
  std::vector<V3> dirs;
  std::vector<float> dist;
  V3 o;
  int w = 0, h = 0, gen = -1;
  void prepare(const tcam::Cam &cam, int pic_w, int pic_h, int cam_gen) {
    if (gen == cam_gen && w == pic_w && h == pic_h) return;
    gen = cam_gen; w = pic_w; h = pic_h;
    const M34 &H = cam.head_from_cam;
    o = H.col(3);
    dirs.resize((size_t)w * h);
    float su = (float)w / cam.w, sv = (float)h / cam.h;
    for (int v = 0; v < h; v++)
      for (int u = 0; u < w; u++) {
        V3 q = tcam::unproject(cam, (u + 0.5f) / su - 0.5f, (v + 0.5f) / sv - 0.5f);
        V3 d = H.apply(q) - o;
        dirs[(size_t)v * w + u] = d * (1.f / sqrtf(tstereo::dot(d, d)));
      }
  }
  // capsules -> dist (the caller has prepared it for this camera); proj: the same projector the warp uses
  const float *build(const Capsule *caps, int n, const tcam::Projector &proj) {
    dist.assign((size_t)w * h, INFINITY);
    V3 Z = proj.c.head_from_cam.col(2);
    float f = fmaxf(proj.c.fx * proj.su, proj.c.fy * proj.sv);
    for (int k = 0; k < n; k++) {
      const Capsule &c = caps[k];
      float za = tstereo::dot(Z, c.a - o), zb = tstereo::dot(Z, c.b - o);
      if (!(za > 0.03f) || !(zb > 0.03f)) continue;
      float ua, va, ub, vb;
      if (!proj(c.a, ua, va) || !proj(c.b, ub, vb)) continue;
      float zmin = fminf(za, zb) - c.r;
      if (zmin < 0.02f) zmin = 0.02f;
      float rp = c.r * f / zmin * 1.3f + 2;  // the lens's own stretch is within 30 % over this camera's field
      if (!std::isfinite(ua + va + ub + vb + rp)) continue;
      int u0 = (int)floorf(fminf(ua, ub) - rp), u1 = (int)ceilf(fmaxf(ua, ub) + rp);
      int v0 = (int)floorf(fminf(va, vb) - rp), v1 = (int)ceilf(fmaxf(va, vb) + rp);
      if (u1 < 0 || v1 < 0 || u0 >= w || v0 >= h) continue;
      if (u0 < 0) u0 = 0;
      if (v0 < 0) v0 = 0;
      if (u1 > w - 1) u1 = w - 1;
      if (v1 > h - 1) v1 = h - 1;
      for (int v = v0; v <= v1; v++)
        for (int u = u0; u <= u1; u++) {
          float s = tstereo::ray_capsule(o, dirs[(size_t)v * w + u], c);
          float &d = dist[(size_t)v * w + u];
          if (s > 0 && s < d) d = s;
        }
    }
    return dist.data();
  }
};

// The warm gate's level for one picture: `frac` of the way from its darkest to its brightest texel (max of R, G, B)
// in the picture rows. A hand is the warmest thing near most rooms; frac 0.5 keeps it and drops a cold sleeve.
inline float warm_level(const tstereo::RGBA &img, int pic_h, float frac) {
  int lo = 255, hi = 0;
  for (int y = 0; y < pic_h && y < img.h; y += 2)
    for (int x = 0; x < img.w; x += 2) {
      const uint8_t *p = img.px + ((size_t)y * img.w + x) * 4;
      int m = p[0] > p[1] ? (p[0] > p[2] ? p[0] : p[2]) : (p[1] > p[2] ? p[1] : p[2]);
      if (m < lo) lo = m;
      if (m > hi) hi = m;
    }
  return hi > lo ? lo + frac * (hi - lo) : 0;
}

}  // namespace thands
