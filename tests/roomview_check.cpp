// SPDX-License-Identifier: MIT
// roomview_check.cpp — checks src/thermal-roomview.h against a FAKE SteamVR (test_roomview.py builds and runs it):
// the interface missing or at another version, garbage meshes (NaN, absurd sizes, zero vertices, indices out of
// range, a pose that is not a rotation), a fault inside a vtable call and a block shorter than it claims. The rule
// under test: nothing here may crash the overlay except through the guard's exit 75, and every refusal says why.
// Prints one line per check ("ok ..." / "FAIL ...") and exits 1 on any failure.
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <map>
#include <string>
#include <sys/mman.h>
#include <sys/wait.h>
#include <unistd.h>
#include <vector>

// ---- the few openvr.h names thermal-roomview.h uses, faked
namespace vr {
typedef int EVRInitError;
enum { VRInitError_None = 0, VRInitError_Init_InterfaceNotFound = 105 };
struct HmdMatrix34_t { float m[3][4]; };
static const uint32_t k_unInt32PropertyTag = 2, k_unUint64PropertyTag = 3, k_unHmdMatrix34PropertyTag = 20;
}  // namespace vr
static bool g_valid_bq = true, g_valid_paths = true, g_serve = true;
static void *g_bq = nullptr, *g_paths = nullptr;
namespace vr {
inline bool VR_IsInterfaceVersionValid(const char *v) {
  return (!strcmp(v, "IVRBlockQueue_005") && g_valid_bq) || (!strcmp(v, "IVRPaths_001") && g_valid_paths);
}
inline void *VR_GetGenericInterface(const char *v, EVRInitError *e) {
  void *p = !g_serve ? nullptr : !strcmp(v, "IVRBlockQueue_005") ? g_bq : !strcmp(v, "IVRPaths_001") ? g_paths : nullptr;
  *e = p ? VRInitError_None : VRInitError_Init_InterfaceNotFound;
  return p;
}
}  // namespace vr

#include "../src/thermal-roomview.h"
#include "../src/thermal-stereo.h"

static int fails = 0;
static void check(bool ok, const char *what, const char *detail = "") {
  printf("%s %s %s\n", ok ? "ok" : "FAIL", what, detail ? detail : "");
  if (!ok) fails++;
}

// ---- a fake RoomView: queue 1 = layout, 2 = data; block handles 11 / 22
struct Fake {
  std::vector<uint32_t> idx;
  std::vector<float> xyz;
  int32_t vcount = 0, icount = 0, elems = 0;
  uint64_t layout_id = 7, data_layout = 7, mesh_id = 1;
  float raw[3][4] = {{1, 0, 0, 0}, {0, 1, 0, 0}, {0, 0, 1, 0}};
  void *layout_buf = nullptr, *data_buf = nullptr;  // where the blocks point (default: the vectors)
  bool fault_in_acquire = false;
  std::map<std::string, troom::PathHandle> h;
  std::map<troom::PathHandle, std::string> name;
} F;

static void grid(int n, float z) {  // an n x n grid of vertices, z metres ahead, two triangles a cell
  F.xyz.clear(); F.idx.clear();
  for (int j = 0; j < n; j++)
    for (int i = 0; i < n; i++) F.xyz.insert(F.xyz.end(), {(float)i * 0.1f, (float)j * 0.1f, -z});
  for (int j = 0; j + 1 < n; j++)
    for (int i = 0; i + 1 < n; i++) {
      uint32_t a = j * n + i, b = a + 1, c = a + n, d = c + 1;
      F.idx.insert(F.idx.end(), {a, b, c, b, d, c});
    }
  F.vcount = n * n; F.icount = (int32_t)F.idx.size(); F.elems = (int32_t)F.xyz.size();
  F.layout_buf = F.data_buf = nullptr;
  F.mesh_id++;
}

static int bq_create(void *, troom::QH *, char *, uint32_t, uint32_t, uint32_t, uint32_t) { return 1; }
static int bq_connect(void *, troom::QH *q, char *path) {
  *q = strstr(path, "meshLayout") ? 1 : 2;
  return 0;
}
static int bq_destroy(void *, troom::QH) { return 0; }
static int bq_awob(void *, troom::QH, troom::QH *, void **) { return 1; }
static int bq_rwob(void *, troom::QH, troom::QH) { return 1; }
static int bq_wait(void *, troom::QH, troom::QH *, void **, int, uint32_t) { return 1; }
static int bq_acquire(void *, troom::QH q, troom::QH *blk, void **buf, int) {
  if (F.fault_in_acquire) *(volatile int *)nullptr = 1;  // a vtable call gone wrong
  *blk = q == 1 ? 11 : 22;
  *buf = q == 1 ? (F.layout_buf ? F.layout_buf : (void *)F.idx.data()) : (F.data_buf ? F.data_buf : (void *)F.xyz.data());
  return 0;
}
static int bq_release(void *, troom::QH, troom::QH) { return 0; }
static int bq_hasreader(void *, troom::QH, bool *) { return 0; }
static troom::BQ_vt bq_vt = {bq_create, bq_connect, bq_destroy, bq_awob, bq_rwob, bq_wait, bq_acquire, bq_release, bq_hasreader};
static troom::BQ bq_obj = {&bq_vt};

static int p_read(void *, troom::QH root, troom::PathRead *r, uint32_t n) {
  for (uint32_t k = 0; k < n; k++) {
    const std::string &s = F.name[r[k].ulPath];
    const void *src = nullptr;
    size_t sz = 0;
    if (s == "/meshLayout/layoutId" && root == 11) src = &F.layout_id, sz = 8;
    else if (s == "/meshLayout/vertexCount" && root == 11) src = &F.vcount, sz = 4;
    else if (s == "/meshLayout/indexCount" && root == 11) src = &F.icount, sz = 4;
    else if (s == "/meshData/meshId" && root == 22) src = &F.mesh_id, sz = 8;
    else if (s == "/meshData/layoutId" && root == 22) src = &F.data_layout, sz = 8;
    else if (s == "/meshData/elementCount" && root == 22) src = &F.elems, sz = 4;
    else if (s == "/meshData/rawFromMeshPose" && root == 22) src = F.raw, sz = sizeof F.raw;
    if (!src || sz > r[k].unBufferSize) { r[k].eError = 1; continue; }
    memcpy(r[k].pvBuffer, src, sz);
    r[k].eError = 0;
  }
  return 0;
}
static int p_write(void *, troom::QH, void *, uint32_t) { return 1; }
static int p_s2h(void *, troom::PathHandle *h, char *s) {
  auto it = F.h.find(s);
  if (it == F.h.end()) {
    troom::PathHandle n = 100 + F.h.size();
    F.h[s] = n;
    F.name[n] = s;
    *h = n;
  } else {
    *h = it->second;
  }
  return 0;
}
static int p_h2s(void *, troom::PathHandle, char *, uint32_t, uint32_t *) { return 1; }
static troom::Paths_vt paths_vt = {p_read, p_write, p_s2h, p_h2s};
static troom::Paths paths_obj = {&paths_vt};

static bool opened(troom::Room &r, const char *&why) { return r.open(why) && r.read_layout(); }

// runs f in a child; returns its exit status and what it printed on stdout
template <class Fn>
static int in_child(Fn f, std::string &out) {
  int fd[2];
  if (pipe(fd)) return -1;
  fflush(stdout);
  pid_t pid = fork();
  if (pid == 0) {
    close(fd[0]);
    dup2(fd[1], 1);
    f();
    _exit(0);
  }
  close(fd[1]);
  char buf[512];
  ssize_t n;
  out.clear();
  while ((n = read(fd[0], buf, sizeof buf)) > 0) out.append(buf, n);
  close(fd[0]);
  int st = 0;
  waitpid(pid, &st, 0);
  return WIFEXITED(st) ? WEXITSTATUS(st) : -WTERMSIG(st);
}

int main() {
  g_bq = &bq_obj;
  g_paths = &paths_obj;
  const char *why = "";

  {  // the interface at a version this SteamVR does not serve: refused before any call into it
    g_valid_bq = false;
    troom::Room r;
    why = "";
    check(!r.open(why) && strstr(why, "IVRBlockQueue_005") && r.bq == nullptr, "version-mismatch-refused", why);
    g_valid_bq = true;
    g_valid_paths = false;
    troom::Room r2;
    check(!r2.open(why) && strstr(why, "IVRPaths_001"), "paths-version-mismatch-refused", why);
    g_valid_paths = true;
  }
  {  // the interface missing
    g_serve = false;
    troom::Room r;
    check(!r.open(why) && strstr(why, "no IVRBlockQueue_005"), "interface-missing", why);
    g_serve = true;
  }
  {  // a good mesh
    grid(10, 2.f);
    troom::Room r;
    bool ok = opened(r, why);
    check(ok && r.nv == 100 && r.idx.size() == 486, "good-layout");
    check(r.poll() && r.have && r.bad == nullptr && r.xyz.size() == 300, "good-mesh");
    check(!r.poll(), "same-mesh-not-fresh");
    // one hole (NaN point) is normal: kept
    F.xyz[5] = NAN; F.mesh_id++;
    check(r.poll() && r.bad == nullptr, "one-nan-hole-kept");
    // mostly NaN: dropped
    for (auto &v : F.xyz) v = NAN;
    F.mesh_id++;
    check(!r.poll() && !r.have && r.bad && strstr(r.bad, "NaN"), "nan-mesh-dropped", r.bad);
    grid(10, 2.f);
    check(r.poll() && r.have && !r.bad, "recovers-on-a-good-mesh");
    F.xyz[7] = INFINITY; F.mesh_id++;
    check(!r.poll() && r.bad && strstr(r.bad, "1 km"), "infinite-point-dropped", r.bad);
    grid(10, 2.f);
    F.xyz[7] = 5e6f; F.mesh_id++;
    check(!r.poll() && r.bad && strstr(r.bad, "1 km"), "absurd-point-dropped", r.bad);
    grid(10, 2.f);
    F.raw[0][0] = 3; F.mesh_id++;
    check(!r.poll() && r.bad && strstr(r.bad, "rotation"), "bad-pose-dropped", r.bad);
    F.raw[0][0] = NAN; F.mesh_id++;
    check(!r.poll() && r.bad && strstr(r.bad, "pose"), "nan-pose-dropped", r.bad);
    F.raw[0][0] = 1;
    F.elems = 299; F.mesh_id++;
    check(!r.poll() && r.bad && strstr(r.bad, "match"), "size-mismatch-dropped", r.bad);
    grid(10, 2.f);
    check(r.poll() && !r.bad, "recovers-again");
    // a new layout: re-read, and refused when garbage (indices out of range)
    F.layout_id = 8; F.data_layout = 8;
    for (auto &i : F.idx) i += 1000;
    check(!r.poll() && !r.have && r.bad && strstr(r.bad, "out of range"), "relayout-garbage-indices", r.bad);
    check(!r.poll() && !r.have, "no-mesh-while-layout-bad");
    F.layout_id = 7; F.data_layout = 7;
  }
  {  // zero vertices, absurd sizes
    grid(10, 2.f);
    F.vcount = 0;
    troom::Room r;
    check(!opened(r, why) && r.bad && strstr(r.bad, "0 vertices"), "zero-vertices-refused", r.bad);
    F.vcount = 100; F.icount = 2000000000;
    troom::Room r2;
    check(!opened(r2, why) && r2.bad && strstr(r2.bad, "absurd"), "absurd-index-count-refused", r2.bad);
    F.icount = 485;  // not a multiple of 3
    troom::Room r3;
    check(!opened(r3, why) && r3.bad, "ragged-triangles-refused", r3.bad);
  }
  {  // a fault inside a vtable call: the guard prints the reason and exits 75 (the view restarts with --no-mesh)
    grid(10, 2.f);
    std::string out;
    int rc = in_child([&] {
      troom::Room r;
      const char *w = "";
      if (opened(r, w)) {
        F.fault_in_acquire = true;
        r.poll();
      }
    }, out);
    F.fault_in_acquire = false;
    check(rc == troom::kFaultExit && out.find("mesh off fault") == 0, "vtable-fault-exits-75", out.c_str());
  }
  {  // a block shorter than its index count says: the copy faults on the guard page, caught the same way
    grid(10, 2.f);
    long pg = sysconf(_SC_PAGESIZE);
    char *mem = (char *)mmap(nullptr, 2 * pg, PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANON, -1, 0);
    mprotect(mem + pg, pg, PROT_NONE);
    size_t n = F.idx.size() * 4;
    char *at = mem + pg - n;
    memcpy(at, F.idx.data(), n);
    F.layout_buf = at;
    F.icount = (int32_t)F.idx.size() + 4096;  // claims more than the block holds
    std::string out;
    int rc = in_child([&] {
      troom::Room r;
      const char *w = "";
      opened(r, w);
    }, out);
    check(rc == troom::kFaultExit && out.find("mesh off fault") == 0, "short-block-exits-75", out.c_str());
    munmap(mem, 2 * pg);
    grid(10, 2.f);
  }
  {  // outside the guard, nothing is caught: a fault elsewhere still ends the program the usual way
    std::string out;
    int rc = in_child([&] { *(volatile int *)nullptr = 1; }, out);
    check(rc < 0 && out.empty(), "unguarded-fault-not-swallowed");
  }
  {  // the warp given garbage directly (were a check ever bypassed): no crash, mono texels kept
    tstereo::Calib cal;
    cal.fov = 50; cal.sy = 1; cal.pic_w = 64; cal.pic_h = 48;
    const int TW = 64, TH = 48;
    std::vector<uint8_t> px(TW * TH * 4, 128), out(TW * TH * 4);
    tstereo::RGBA in;
    in.w = TW; in.h = TH; in.px = px.data();
    tstereo::Panel pn = tstereo::panel_from_pose(tstereo::ypr(0, 0, 0, 0, 0, -2), 2.f, 1.f, TW, TH);
    std::vector<tstereo::V3> vs = {tstereo::v3(NAN, 0, -1), tstereo::v3(1e30f, 1e30f, -1e-30f),
                                   tstereo::v3(0, 0, -1e-6f), tstereo::v3(-1e20f, 5, -3), tstereo::v3(0.1f, 0.1f, -2)};
    std::vector<uint32_t> ix = {0, 1, 2, 1, 2, 3, 2, 3, 4, 0, 4, 99, 4294967295u, 0, 1};
    tstereo::Work wk;
    long hits = tstereo::render_eye(in, cal, pn, tstereo::v3(-0.03f, 0, 0), vs.data(), (uint32_t)vs.size(), ix.data(),
                                    (uint32_t)ix.size(), out.data(), TW * 4, wk);
    check(hits >= 0, "warp-survives-garbage");
  }
  printf("%s\n", fails ? "FAILED" : "ALL OK");
  return fails ? 1 : 0;
}
