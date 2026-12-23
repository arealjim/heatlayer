// SPDX-License-Identifier: MIT AND BSD-3-Clause
// The types and FnTable layout re-declared from Valve's openvr_capi.h are BSD-3-Clause, Copyright (c) 2015, Valve
// Corporation; Valve's full notice is in CREDITS.md. The rest is MIT (LICENSE).
// thermal-roomview.h — reads SteamVR's RoomView depth mesh for heatlayer-overlay --stereo (C++, after <openvr.h>).
//
// A reader for the RoomView queue as a C program would write it against openvr_capi.h, written for the C++
// header: IVRBlockQueue_005 and IVRPaths_001 are served only as C++ objects on the Frame, so their methods are
// called through the object's vtable, in Valve's FnTable order, `this` first. The types the C++ openvr.h leaves out
// (PathRead_t, the queue enums) are declared here with the layout of openvr_capi.h.
// Mesh: vertices in RoomView's own frame; rawFromMeshPose x GetRawZeroPoseToStandingAbsoluteTrackingPose() takes
// them to standing space. Facts (rate ~7 per second worn, ~24 ms old, 135x128 grid), measured on a Frame.
//
// This interface is UNDOCUMENTED, so every step distrusts it (a SteamVR update may change it under us):
//   * the interface version strings must be ones this SteamVR says it serves (VR_IsInterfaceVersionValid) and the
//     ones this file was written and tested against (kBlockQueueVersion, kPathsVersion) before any call into them;
//   * every call into the interface and every copy out of its shared blocks runs under a fault guard: a SIGSEGV /
//     SIGBUS / SIGILL / SIGFPE there prints "mesh off fault ..." on stdout and ends this process with exit 75 (the
//     view then restarts it with --no-mesh: the picture without depth). A fault anywhere else is not caught here;
//   * every mesh is checked before use (check_mesh: counts, indices in range, finite points within 1 km, a rigid
//     pose); a bad one is dropped and `bad` says why.
// The reader only reads: it never creates, writes or destroys a queue. Every failure returns false with a reason,
// and the caller shows the mono picture.
#pragma once
#include <cmath>
#include <csignal>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <unistd.h>
#include <vector>

namespace troom {

// The interface versions this reader was written for and tested with (SteamVR on the Steam Frame, 2026-12).
static const char *const kBlockQueueVersion = "IVRBlockQueue_005";
static const char *const kPathsVersion = "IVRPaths_001";
static const int kFaultExit = 75;
static const uint32_t kMaxVerts = 4000000, kMaxIdx = 12000000;
static const float kMaxMetres = 1000.f;

// ---- the fault guard: while armed, a fault prints one line and ends the process (async-signal-safe: write, _exit)
inline volatile sig_atomic_t &guard_armed() { static volatile sig_atomic_t a = 0; return a; }
inline const char *&guard_what() { static const char *w = ""; return w; }
inline void guard_handler(int sig) {
  if (guard_armed()) {
    char line[200];
    const char *w = guard_what();
    int n = snprintf(line, sizeof line, "mesh off fault (signal %d) inside SteamVR's RoomView interface (%s)\n", sig, w);
    if (n > 0) { ssize_t r = write(1, line, (size_t)(n < (int)sizeof line ? n : (int)sizeof line - 1)); (void)r; }
    _exit(kFaultExit);
  }
  signal(sig, SIG_DFL);
  raise(sig);
}
struct Guard {  // arms the guard for one scope: `Guard g("poll");`
  struct sigaction old[4];
  static const int *sigs() { static const int s[4] = {SIGSEGV, SIGBUS, SIGILL, SIGFPE}; return s; }
  explicit Guard(const char *what) {
    struct sigaction sa;
    memset(&sa, 0, sizeof sa);
    sa.sa_handler = guard_handler;
    sigemptyset(&sa.sa_mask);
    for (int i = 0; i < 4; i++) sigaction(sigs()[i], &sa, &old[i]);
    guard_what() = what;
    guard_armed() = 1;
  }
  ~Guard() {
    guard_armed() = 0;
    for (int i = 0; i < 4; i++) sigaction(sigs()[i], &old[i], nullptr);
  }
};

// ---- the mesh check: true when the mesh can be drawn; else false and why
inline bool check_layout(uint32_t nv, const uint32_t *idx, uint32_t ni, const char *&why) {
  if (nv == 0) { why = "empty mesh (0 vertices)"; return false; }
  if (nv > kMaxVerts) { why = "absurd vertex count"; return false; }
  if (ni == 0 || ni > kMaxIdx || ni % 3) { why = "triangle list is not a sane multiple of 3"; return false; }
  uint32_t out = 0;  // a few out-of-range indices (a hole marker, say) are skipped by the warp; many mean garbage
  for (uint32_t k = 0; k < ni; k++) out += idx[k] >= nv;
  if (out > ni / 100) { why = "triangle indices out of range"; return false; }
  return true;
}
inline bool check_points(const float *xyz, uint32_t nv, const float raw[3][4], const char *&why) {
  for (int r = 0; r < 3; r++)
    for (int c = 0; c < 4; c++)
      if (!std::isfinite(raw[r][c]) || fabsf(raw[r][c]) > kMaxMetres) { why = "mesh pose not finite"; return false; }
  for (int a = 0; a < 3; a++)  // the pose's rotation: unit columns, at right angles (5 %)
    for (int b = a; b < 3; b++) {
      float d = raw[0][a] * raw[0][b] + raw[1][a] * raw[1][b] + raw[2][a] * raw[2][b];
      if (fabsf(d - (a == b ? 1.f : 0.f)) > 0.05f) { why = "mesh pose is not a rotation"; return false; }
    }
  uint32_t good = 0;
  for (uint32_t i = 0; i < nv * 3; i++) {
    float v = xyz[i];
    if (std::isnan(v)) continue;  // a hole: RoomView leaves some, the warp skips them
    if (!std::isfinite(v) || fabsf(v) > kMaxMetres) { why = "mesh point beyond 1 km"; return false; }
    good++;
  }
  if (good < nv) { why = "mesh is mostly NaN"; return false; }  // fewer than a third of the points are numbers
  return true;
}

typedef uint64_t QH;  // PropertyContainerHandle_t
typedef uint64_t PathHandle;
struct PathRead {  // openvr_capi.h PathRead_t
  PathHandle ulPath;
  void *pvBuffer;
  uint32_t unBufferSize;
  uint32_t unTag;
  uint32_t unRequiredBufferSize;
  int eError;  // ETrackedPropertyError, 0 = success
  char *pszPath;
};
enum { ReadLatest = 0, ReadNew = 1 };  // EBlockQueueReadType
struct BQ_vt {
  int (*Create)(void *, QH *, char *, uint32_t, uint32_t, uint32_t, uint32_t);
  int (*Connect)(void *, QH *, char *);
  int (*Destroy)(void *, QH);
  int (*AcquireWriteOnlyBlock)(void *, QH, QH *, void **);
  int (*ReleaseWriteOnlyBlock)(void *, QH, QH);
  int (*WaitAndAcquireReadOnlyBlock)(void *, QH, QH *, void **, int, uint32_t);
  int (*AcquireReadOnlyBlock)(void *, QH, QH *, void **, int);
  int (*ReleaseReadOnlyBlock)(void *, QH, QH);
  int (*QueueHasReader)(void *, QH, bool *);
};
struct Paths_vt {
  int (*ReadPathBatch)(void *, QH, PathRead *, uint32_t);
  int (*WritePathBatch)(void *, QH, void *, uint32_t);
  int (*StringToHandle)(void *, PathHandle *, char *);
  int (*HandleToString)(void *, PathHandle, char *, uint32_t, uint32_t *);
};
struct BQ { BQ_vt *vt; };
struct Paths { Paths_vt *vt; };

struct Room {
  BQ *bq = nullptr;
  Paths *paths = nullptr;
  QH qData = 0, qLayout = 0;
  PathHandle P_layoutId = 0, P_vcount = 0, P_icount = 0, P_meshId = 0, P_dataLayout = 0, P_elems = 0, P_raw = 0;
  std::vector<uint32_t> idx;  // the triangle layout (changes only with the mesh resolution)
  uint32_t nv = 0;
  uint64_t layout_id = 0, mesh_id = 0;
  std::vector<float> xyz;            // the latest mesh, RoomView's frame
  vr::HmdMatrix34_t raw{};           // its rawFromMeshPose
  bool have = false;

  const char *bad = nullptr;          // why the last mesh or layout was dropped; nullptr = none
  std::vector<uint32_t> idx_in;       // staging copies: filled from the shared blocks under the guard, then checked
  std::vector<float> xyz_in;

  bool ph(const char *s, PathHandle &h) { return paths->vt->StringToHandle(paths, &h, (char *)s) == 0 && h; }
  bool rd(QH root, PathHandle p, uint32_t tag, void *buf, uint32_t n) {
    PathRead r;
    memset(&r, 0, sizeof r);
    r.ulPath = p; r.pvBuffer = buf; r.unBufferSize = n; r.unTag = tag;
    paths->vt->ReadPathBatch(paths, root, &r, 1);
    return r.eError == 0;
  }
  // After VR_Init. False (and a reason) when this SteamVR has no RoomView or passthrough is off.
  bool open(const char *&why) {
    if (!vr::VR_IsInterfaceVersionValid(kBlockQueueVersion)) {
      why = "this SteamVR does not serve IVRBlockQueue_005 (the tested version)";
      return false;
    }
    if (!vr::VR_IsInterfaceVersionValid(kPathsVersion)) {
      why = "this SteamVR does not serve IVRPaths_001 (the tested version)";
      return false;
    }
    Guard g("open");
    vr::EVRInitError e = vr::VRInitError_None;
    bq = (BQ *)vr::VR_GetGenericInterface(kBlockQueueVersion, &e);
    if (!bq || e || !bq->vt) { why = "no IVRBlockQueue_005"; bq = nullptr; return false; }
    paths = (Paths *)vr::VR_GetGenericInterface(kPathsVersion, &e);
    if (!paths || e || !paths->vt) { why = "no IVRPaths_001"; paths = nullptr; return false; }
    if (bq->vt->Connect(bq, &qData, (char *)"/xrservice/roomview3d/meshData") ||
        bq->vt->Connect(bq, &qLayout, (char *)"/xrservice/roomview3d/meshLayout")) { why = "no RoomView queues"; return false; }
    if (!(ph("/meshLayout/layoutId", P_layoutId) && ph("/meshLayout/vertexCount", P_vcount) &&
          ph("/meshLayout/indexCount", P_icount) && ph("/meshData/meshId", P_meshId) &&
          ph("/meshData/layoutId", P_dataLayout) && ph("/meshData/elementCount", P_elems) &&
          ph("/meshData/rawFromMeshPose", P_raw))) { why = "RoomView paths"; return false; }
    return true;
  }
  bool read_layout() {
    Guard g("layout");
    QH blk; void *buf = nullptr;
    if (bq->vt->AcquireReadOnlyBlock(bq, qLayout, &blk, &buf, ReadLatest)) { bad = "no layout block"; return false; }
    int32_t v = 0, i = 0; uint64_t id = 0;
    bool ok = buf && rd(blk, P_layoutId, vr::k_unUint64PropertyTag, &id, 8) &&
              rd(blk, P_vcount, vr::k_unInt32PropertyTag, &v, 4) && rd(blk, P_icount, vr::k_unInt32PropertyTag, &i, 4);
    const char *why = "layout unreadable";
    if (ok && v == 0) ok = false, why = "empty mesh (0 vertices)";
    if (ok && (v <= 0 || i <= 0 || (uint32_t)v > kMaxVerts || (uint32_t)i > kMaxIdx)) ok = false, why = "absurd mesh size";
    if (ok) {
      idx_in.resize((size_t)i);
      memcpy(idx_in.data(), buf, (size_t)i * 4);  // a short block faults here, under the guard
    }
    bq->vt->ReleaseReadOnlyBlock(bq, qLayout, blk);
    if (ok) ok = check_layout((uint32_t)v, idx_in.data(), (uint32_t)i, why);
    if (!ok) { bad = why; nv = 0; idx.clear(); have = false; return false; }
    idx.swap(idx_in);
    nv = (uint32_t)v;
    layout_id = id;
    bad = nullptr;
    return true;
  }
  // Takes a newer mesh if there is one (never waits). True when a new one arrived.
  bool poll() {
    bool relayout = false, fresh = false;
    {
      Guard g("poll");
      QH blk; void *buf = nullptr;
      if (bq->vt->AcquireReadOnlyBlock(bq, qData, &blk, &buf, ReadNew)) return false;  // nothing new: normal
      uint64_t mid = 0, lid = 0; int32_t elems = 0; vr::HmdMatrix34_t m{};
      bool ok = buf && rd(blk, P_meshId, vr::k_unUint64PropertyTag, &mid, 8) &&
                rd(blk, P_dataLayout, vr::k_unUint64PropertyTag, &lid, 8) &&
                rd(blk, P_elems, vr::k_unInt32PropertyTag, &elems, 4) &&
                rd(blk, P_raw, vr::k_unHmdMatrix34PropertyTag, &m, sizeof m);
      if (!ok) bad = "mesh unreadable";
      else if (lid != layout_id) relayout = true;
      else if (mid != mesh_id) {
        if (elems <= 0 || (uint32_t)elems != nv * 3) {
          bad = "mesh size does not match its layout";
        } else {
          xyz_in.resize((size_t)elems);
          memcpy(xyz_in.data(), buf, (size_t)elems * 4);  // under the guard
          const char *why = nullptr;
          if (check_points(xyz_in.data(), nv, m.m, why)) {
            xyz.swap(xyz_in);
            raw = m;
            mesh_id = mid;
            have = fresh = true;
            bad = nullptr;
          } else {
            bad = why;
            have = false;
          }
        }
      }
      bq->vt->ReleaseReadOnlyBlock(bq, qData, blk);
    }
    if (relayout) {
      have = false;
      read_layout();
    }
    return fresh;
  }
};

}  // namespace troom
