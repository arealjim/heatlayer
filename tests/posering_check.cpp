// SPDX-License-Identifier: MIT
// posering_check.cpp — checks src/thermal-posering.h (test_lagfix.py builds and runs it).
// A head turning at a steady rate is sampled every 10 ms; a pose looked up between samples must be the pose of that
// moment; missing poses, old or future times and a tracking gap must answer false; the ring must stay bounded.
// Prints one line per check ("ok ..." / "FAIL ...") and exits 1 on any failure.
#include "../src/thermal-posering.h"
#include <cstdio>
using namespace tpose;
using tstereo::v3;

static int fails = 0;
static void check(bool ok, const char *what, double a = 0, double b = 0) {
  printf("%s %s %.5f %.5f\n", ok ? "ok" : "FAIL", what, a, b);
  if (!ok) fails++;
}
static float dist(const M34 &a, const M34 &b) {  // largest element difference
  float d = 0;
  for (int r = 0; r < 3; r++)
    for (int c = 0; c < 4; c++) d = fmaxf(d, fabsf(a.m[r][c] - b.m[r][c]));
  return d;
}
// the head at time t: yaw 90 deg/s, pitch 20 deg/s, walking 0.5 m/s along x, 1.6 m up
static M34 head(double t) {
  return tstereo::ypr((float)(90 * t), (float)(20 * t), 5.f, (float)(0.5 * t), 1.6f, -0.2f);
}

int main() {
  Ring r;
  M34 out;
  check(!r.at(1.0, out), "empty ring answers false");

  for (int i = 0; i <= 100; i++) r.push(10.0 + i * 0.01, head(i * 0.01));  // 10.00 .. 11.00 s
  check(r.n == 101, "count", r.n, 101);

  // exactly on a sample, and between two (rotation slerped, position lerped)
  check(r.at(10.5, out) && dist(out, head(0.5)) < 1e-4f, "on a sample", dist(out, head(0.5)));
  bool got = r.at(10.537, out);
  check(got && dist(out, head(0.537)) < 2e-4f, "between samples", got ? dist(out, head(0.537)) : -1);
  // the lags we use: 40-110 ms behind the newest
  got = r.at(11.0 - 0.071, out);
  check(got && dist(out, head(1.0 - 0.071)) < 2e-4f, "71 ms back", got ? dist(out, head(0.929)) : -1);

  // older than kept: false; a little past the newest: the newest; far past: false
  check(!r.at(9.5, out), "older than the ring answers false");
  check(r.at(11.02, out) && dist(out, head(1.0)) < 1e-5f, "20 ms ahead clamps to the newest");
  check(!r.at(11.2, out), "200 ms ahead answers false");
  check(!r.at(NAN, out), "NaN time answers false");

  // a sample not newer than the newest is dropped
  r.push(10.5, head(0));
  check(r.n == 101 && r.at(11.0, out) && dist(out, head(1.0)) < 1e-5f, "out-of-order sample dropped");

  // tracking lost for 300 ms: a time inside the gap answers false, after it works again
  r.push(11.3, head(1.3));
  r.push(11.31, head(1.31));
  check(!r.at(11.15, out), "inside a tracking gap answers false");
  check(r.at(11.305, out) && dist(out, head(1.305)) < 2e-4f, "after the gap");

  // bounded: 10 000 more samples keep N; the oldest kept is N-1 samples back
  for (int i = 0; i < 10000; i++) r.push(12.0 + i * 0.01, head(2.0 + i * 0.01));
  check(r.n == Ring::N, "bounded at N", r.n, Ring::N);
  double newest = 12.0 + 9999 * 0.01, oldest = newest - (Ring::N - 1) * 0.01;
  check(r.at(oldest + 0.005, out), "oldest kept still answers");
  check(!r.at(oldest - 0.005, out), "one before the oldest answers false");
  got = r.at(newest - 0.04, out);
  check(got && dist(out, head(2.0 + 9999 * 0.01 - 0.04)) < 5e-4f, "40 ms back after wrapping",
        got ? dist(out, head(2.0 + 9999 * 0.01 - 0.04)) : -1);

  // a half turn between samples takes the short way round (q and -q)
  Ring s;
  s.push(0, tstereo::ypr(170, 0, 0));
  s.push(0.01, tstereo::ypr(-170, 0, 0));
  got = s.at(0.005, out);
  check(got && dist(out, tstereo::ypr(180, 0, 0)) < 1e-4f, "slerp the short way", got ? dist(out, tstereo::ypr(180, 0, 0)) : -1);

  // placement: tracking_from_panel = tracking_from_head * head_from_panel puts a point 2 m ahead of the head
  // 2 m ahead of where the head looked then
  M34 H = head(0.3), P = tstereo::ypr(0, 0, 0, 0, 0, -2);
  tstereo::V3 a = mul(H, P).apply(v3(0, 0, 0)), b = H.apply(v3(0, 0, -2));
  check(fabsf(a.x - b.x) + fabsf(a.y - b.y) + fabsf(a.z - b.z) < 1e-5f, "compose head * panel");

  printf(fails ? "FAILED %d\n" : "all ok\n", fails);
  return fails ? 1 : 0;
}
