// SPDX-License-Identifier: MIT
// thermal-posering.h — the head's recent poses, so heatlayer-overlay can place a picture where the head was when the
// camera took it (anchor world), not where it is now.
//
// The thermal picture is 40-110 ms old by the time it is shown. Head-locked, it is dragged along with every head turn
// relative to the passthrough. Placed in tracking space at tracking_from_head(t_capture) * head_from_panel, the
// compositor keeps it still in the room while the head moves on, and the warm things stay on what was warm.
//
// Ring: the overlay pushes the HMD pose (0 s prediction, stamped CLOCK_MONOTONIC) every loop pass, ~100 per second;
// a fixed array, no allocation. at(t) interpolates between the two samples around t (position linear, rotation
// slerp). It answers false (the caller falls back to head-locked) when the ring is empty, t is older than the oldest
// sample, the two samples around t are further apart than max_gap (tracking was lost), or t is more than max_ahead
// past the newest sample (no extrapolation; a little is clamped to the newest).
// Plain C++, no OpenVR: tests/posering_check.cpp exercises it off the headset.
#pragma once
#include <cmath>
#include "thermal-stereo.h"

namespace tpose {

using tstereo::M34;
using tstereo::V3;

struct Q {
  float w = 1, x = 0, y = 0, z = 0;
};

inline Q quat_of(const M34 &a) {  // rotation part of a (assumed orthonormal)
  const float(*m)[4] = a.m;
  Q q;
  float tr = m[0][0] + m[1][1] + m[2][2];
  if (tr > 0) {
    float s = sqrtf(tr + 1.f) * 2;
    q.w = 0.25f * s;
    q.x = (m[2][1] - m[1][2]) / s;
    q.y = (m[0][2] - m[2][0]) / s;
    q.z = (m[1][0] - m[0][1]) / s;
  } else if (m[0][0] > m[1][1] && m[0][0] > m[2][2]) {
    float s = sqrtf(1.f + m[0][0] - m[1][1] - m[2][2]) * 2;
    q.w = (m[2][1] - m[1][2]) / s;
    q.x = 0.25f * s;
    q.y = (m[0][1] + m[1][0]) / s;
    q.z = (m[0][2] + m[2][0]) / s;
  } else if (m[1][1] > m[2][2]) {
    float s = sqrtf(1.f + m[1][1] - m[0][0] - m[2][2]) * 2;
    q.w = (m[0][2] - m[2][0]) / s;
    q.x = (m[0][1] + m[1][0]) / s;
    q.y = 0.25f * s;
    q.z = (m[1][2] + m[2][1]) / s;
  } else {
    float s = sqrtf(1.f + m[2][2] - m[0][0] - m[1][1]) * 2;
    q.w = (m[1][0] - m[0][1]) / s;
    q.x = (m[0][2] + m[2][0]) / s;
    q.y = (m[1][2] + m[2][1]) / s;
    q.z = 0.25f * s;
  }
  float n = sqrtf(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
  if (n > 0) q.w /= n, q.x /= n, q.y /= n, q.z /= n;
  return q;
}

inline M34 mat_of(Q q, V3 t) {
  M34 o;
  float w = q.w, x = q.x, y = q.y, z = q.z;
  o.m[0][0] = 1 - 2 * (y * y + z * z); o.m[0][1] = 2 * (x * y - z * w);     o.m[0][2] = 2 * (x * z + y * w);
  o.m[1][0] = 2 * (x * y + z * w);     o.m[1][1] = 1 - 2 * (x * x + z * z); o.m[1][2] = 2 * (y * z - x * w);
  o.m[2][0] = 2 * (x * z - y * w);     o.m[2][1] = 2 * (y * z + x * w);     o.m[2][2] = 1 - 2 * (x * x + y * y);
  o.m[0][3] = t.x; o.m[1][3] = t.y; o.m[2][3] = t.z;
  return o;
}

inline Q slerp(Q a, Q b, float s) {
  float d = a.w * b.w + a.x * b.x + a.y * b.y + a.z * b.z;
  if (d < 0) { b.w = -b.w; b.x = -b.x; b.y = -b.y; b.z = -b.z; d = -d; }  // the short way round
  float ka, kb;
  if (d > 0.9995f) {
    ka = 1 - s; kb = s;  // nearly the same: lerp (normalised below)
  } else {
    float th = acosf(d), sn = sinf(th);
    ka = sinf((1 - s) * th) / sn; kb = sinf(s * th) / sn;
  }
  Q q;
  q.w = ka * a.w + kb * b.w; q.x = ka * a.x + kb * b.x; q.y = ka * a.y + kb * b.y; q.z = ka * a.z + kb * b.z;
  float n = sqrtf(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
  if (n > 0) q.w /= n, q.x /= n, q.y /= n, q.z /= n;
  return q;
}

// a * b, both rigid (rotation + translation)
inline M34 mul(const M34 &a, const M34 &b) {
  M34 o;
  for (int r = 0; r < 3; r++)
    for (int c = 0; c < 4; c++) {
      float s = c == 3 ? a.m[r][3] : 0;
      for (int k = 0; k < 3; k++) s += a.m[r][k] * b.m[k][c];
      o.m[r][c] = s;
    }
  return o;
}

inline M34 interp(const M34 &a, const M34 &b, float s) {
  V3 ta = a.col(3), tb = b.col(3);
  return mat_of(slerp(quat_of(a), quat_of(b), s), ta + (tb - ta) * s);
}

struct Ring {
  static const int N = 256;  // 2.5 s at 100 per second: room for any lag we would set
  double t[N];
  M34 m[N];
  int newest = -1, n = 0;

  void clear() { newest = -1; n = 0; }
  // Samples must come in time order; one not newer than the newest is dropped.
  void push(double ts, const M34 &pose) {
    if (n && !(ts > t[newest])) return;
    newest = (newest + 1) % N;
    t[newest] = ts;
    m[newest] = pose;
    if (n < N) n++;
  }
  int idx(int k) const { return ((newest - k) % N + N) % N; }  // k = 0: the newest, k = n-1: the oldest
  bool at(double tq, M34 &out, double max_gap = 0.1, double max_ahead = 0.05) const {
    if (!n || !std::isfinite(tq)) return false;
    if (tq >= t[newest]) {
      if (tq - t[newest] > max_ahead) return false;
      out = m[newest];
      return true;
    }
    for (int k = 1; k < n; k++) {  // from the newest back: the lags we look up are short
      int i0 = idx(k), i1 = idx(k - 1);
      if (t[i0] <= tq) {
        double dt = t[i1] - t[i0];
        if (dt > max_gap) return false;
        out = interp(m[i0], m[i1], dt > 0 ? (float)((tq - t[i0]) / dt) : 0.f);
        return true;
      }
    }
    return false;  // older than everything kept
  }
};

}  // namespace tpose
