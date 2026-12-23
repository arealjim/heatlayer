// SPDX-License-Identifier: MIT
// heatlayer-overlay: the SteamVR side of heatlayer. Two modes, one small program.
//
//   heatlayer-overlay panel --image F.rgba [--key K] [--name N] [--alpha A] [--poll MS]
//       A head-locked overlay showing F.rgba. The file is re-read whenever it changes, and so is the
//       sidecar F.rgba.pose ("x y z yaw pitch roll width [aspect]", metres and degrees, in the head's frame:
//       x right, y up, -z ahead; aspect = texel width / height, > 1 squashes the picture vertically), so the picture and its placement update live with no restart.
//       Each new picture goes into one of two GL textures in turn and is finished before SteamVR gets
//       it, so the compositor never shows a half-written frame (a plain SetOverlayRaw on a visible
//       overlay at 25 fps blinks now and then). Without a GL context it falls back to SetOverlayRaw.
//
//   heatlayer-overlay panel ... --stereo
//       The same panel, but each eye gets its own picture: the texture is [left | right] (SideBySide_Parallel)
//       and each half is the picture re-sampled for that eye through SteamVR's RoomView depth mesh, so what is
//       warm lines up at every depth, not only at the panel's distance (thermal-stereo.h, thermal-roomview.h).
//       Needs the sidecar F.rgba.view ("yaw pitch roll fov sy dx dy [pic_w pic_h]", the camera's calibration).
//       With no view file, no RoomView, or a mesh older than 0.5 s, both halves show the mono picture. The mesh's state
//       goes on stdout as it changes: "mesh on N" (vertices) or "mesh off <why>" (thermal-roomview.h checks the
//       interface's version and every mesh; a fault inside it ends this program with exit 75). --no-mesh: never
//       read RoomView (the mono picture, from the same camera model).
//   heatlayer-overlay panel ... --stereo --camera camera.json
//       The thermal camera as a real camera (camera.json: thermal-camera.h): per eye, every RoomView
//       surface point goes head frame (at the picture's capture time) -> the camera's own model (intrinsics, KB4
//       distortion, its pose in the head) -> the picture, sampled there; texels with no surface use a far plane
//       (5 m). The quad is only a canvas, placed from camera.json to cover the camera's field of view from each eye
//       (2 m out along its axis, its footprint + 6 deg): F.rgba.pose and .view are not used for it. camera.json is
//       re-read when it changes; unreadable: the panel model (--stereo alone). No mesh, or one older than 0.5 s: the
//       camera's picture on the canvas plane, the same in both halves (mono).
//       The number strip (or the note) is not warped: it is drawn flat in each eye's half, centred under the picture
//       just inside its bottom edge, as wide as the picture (tcam::strip_rect / draw_strip; below the
//       canvas it was out of view).
//   heatlayer-overlay panel ... --stereo --camera camera.json [--hands FILE]
//       Hands get their own depth (thermal-hands.h): the RoomView mesh is the static room, so a hand held up would take
//       the wall's depth behind it and its heat would land beside it (the camera sits ~5 cm from each eye). A hand
//       tracker's FHHANDS1 file (default $XDG_RUNTIME_DIR/frametop-hands/hands, where Frametop's ft-hands publishes;
//       any producer of that layout works) is read for each picture; its capsules, moved to the head at the picture's
//       capture time (the pose ring), are tested against each eye's rays, and where one is nearer than the mesh the
//       texel samples the camera at the hand. Mesh points the camera cannot see past a hand are left empty rather than
//       painted with the hand's heat a second time. No file, a stale one (> 0.15 s from the picture), no mesh, or
//       opts hands=0: as before. opts warmgate=1: a texel takes a hand's depth only where the picture there is in the
//       warm half of its range. State on stdout as it changes: "hands on FILE" | "hands off <why>".
//   heatlayer-overlay panel ... (F.rgba.opts: "anchor=world tint=0 swap=0", re-read when it changes)
//       anchor=world (lag fix): the panel is placed in tracking space where the head WAS when the camera took the
//       picture: tracking_from_head(t_capture) * head_from_panel (SetOverlayTransformAbsolute, standing universe).
//       The compositor keeps it still in the room as the head turns on, so the heat stays on what was hot instead
//       of being dragged along with the head for the picture's 40-110 ms of age. t_capture comes in the image
//       file's trailer (below); the head's poses (0 s prediction, CLOCK_MONOTONIC) are sampled every ~10 ms into a
//       ring (thermal-posering.h) and interpolated. No trailer, no opts file, anchor=head, or no pose for that
//       time (tracking lost, ring too short): head-locked, exactly as before.
//       tint=1 (with --stereo): the left eye's picture red, the right eye's blue, to see which eye gets which half.
//       swap=1 (with --stereo): the left eye's picture goes in the RIGHT half and the right eye's in the left.
//   heatlayer-overlay dash --image F.rgba --thumb T.rgba [--key K] [--name N] [--width M]
//       A page in the SteamVR dashboard. It shows F.rgba (re-read when it changes) and prints one line
//       per click on stdout: "click X Y", in the picture's pixels, top-left origin. The caller draws the
//       buttons and decides what a click means.
//
// Images are FLRGBA01 files: the 8 bytes "FLRGBA01", uint32 width, uint32 height (little-endian),
// then width*height*4 bytes of RGBA, rows top-down, then optionally the 16-byte trailer "FLTCAP01" + float64
// (little-endian): the picture's capture time, CLOCK_MONOTONIC seconds. Readers that stop after the pixels (an
// older heatlayer-overlay) never see it. Writers should replace the file by rename.
//
// Both modes survive SteamVR going away (standby, restart): they let go, wait, and come back.
// It runs as a SteamVR background application: it never starts SteamVR, never takes the compositor, never
// touches the cameras.
//
// Build (on the headset; install.sh does this):
//   g++ -O2 -o heatlayer-overlay heatlayer-overlay.cpp -I<openvr headers>
//       -L/opt/steamvr/bin/linuxarm64 -lopenvr_api -lEGL -lGLESv2 -lgbm -Wl,-rpath,/opt/steamvr/bin/linuxarm64
#include <openvr.h>
#include <EGL/egl.h>
#include <EGL/eglext.h>
#include <GLES2/gl2.h>
#include <gbm.h>
#include <atomic>
#include <cmath>
#include <csignal>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <fcntl.h>
#include <string>
#include <sys/stat.h>
#include <unistd.h>
#include <vector>
#include "thermal-stereo.h"
#include "thermal-roomview.h"
#include "thermal-posering.h"
#include "thermal-camera.h"
#include "thermal-hands.h"

using namespace vr;

static std::atomic<bool> g_stop{false};
static void on_sig(int) { g_stop = true; }
static void nap(double seconds) {
  for (int i = 0; i < (int)(seconds * 4) && !g_stop; i++) usleep(250000);
}

// ---------------------------------------------------------------- a GL context with no window
struct Gl {
  EGLDisplay dpy = EGL_NO_DISPLAY;
  EGLContext ctx = EGL_NO_CONTEXT;
  struct gbm_device *gbm = nullptr;
  int fd = -1;
  bool up() {
    auto getpd = (PFNEGLGETPLATFORMDISPLAYEXTPROC)eglGetProcAddress("eglGetPlatformDisplayEXT");
    if (!getpd) return false;
    EGLint maj = 0, min = 0;
    dpy = getpd(EGL_PLATFORM_SURFACELESS_MESA, EGL_DEFAULT_DISPLAY, nullptr);
    if (dpy == EGL_NO_DISPLAY || !eglInitialize(dpy, &maj, &min)) {
      dpy = EGL_NO_DISPLAY;
      for (const char *node : {"/dev/dri/renderD128", "/dev/dri/renderD129"}) {
        fd = ::open(node, O_RDWR | O_CLOEXEC);
        if (fd < 0) continue;
        gbm = gbm_create_device(fd);
        if (gbm) {
          dpy = getpd(EGL_PLATFORM_GBM_KHR, gbm, nullptr);
          if (dpy != EGL_NO_DISPLAY && eglInitialize(dpy, &maj, &min)) break;
          gbm_device_destroy(gbm);
          gbm = nullptr;
        }
        dpy = EGL_NO_DISPLAY;
        ::close(fd);
        fd = -1;
      }
    }
    if (dpy == EGL_NO_DISPLAY || !eglBindAPI(EGL_OPENGL_ES_API)) return false;
    EGLint ca[] = {EGL_SURFACE_TYPE, EGL_PBUFFER_BIT, EGL_RENDERABLE_TYPE, EGL_OPENGL_ES2_BIT,
                   EGL_RED_SIZE, 8, EGL_GREEN_SIZE, 8, EGL_BLUE_SIZE, 8, EGL_ALPHA_SIZE, 8, EGL_NONE};
    EGLConfig cfg;
    EGLint n = 0;
    if (!eglChooseConfig(dpy, ca, &cfg, 1, &n) || n < 1) return false;
    EGLint xa[] = {EGL_CONTEXT_CLIENT_VERSION, 2, EGL_NONE};
    ctx = eglCreateContext(dpy, cfg, EGL_NO_CONTEXT, xa);
    return ctx != EGL_NO_CONTEXT && eglMakeCurrent(dpy, EGL_NO_SURFACE, EGL_NO_SURFACE, ctx);
  }
  void down() {
    if (dpy != EGL_NO_DISPLAY) {
      eglMakeCurrent(dpy, EGL_NO_SURFACE, EGL_NO_SURFACE, EGL_NO_CONTEXT);
      if (ctx != EGL_NO_CONTEXT) eglDestroyContext(dpy, ctx);
      eglTerminate(dpy);
    }
    if (gbm) gbm_device_destroy(gbm);
    if (fd >= 0) ::close(fd);
  }
};

// ---------------------------------------------------------------- files
struct Img {
  uint32_t w = 0, h = 0;
  std::vector<uint8_t> px;
  double t_cap = 0;  // capture time (CLOCK_MONOTONIC s) from the file's trailer; 0 = none
};

static bool load_rgba(const std::string &path, Img &out) {
  FILE *f = fopen(path.c_str(), "rb");
  if (!f) return false;
  char magic[8] = {0};
  uint32_t wh[2] = {0, 0};
  bool ok = fread(magic, 1, 8, f) == 8 && memcmp(magic, "FLRGBA01", 8) == 0 && fread(wh, 4, 2, f) == 2 &&
            wh[0] && wh[1] && wh[0] <= 4096 && wh[1] <= 4096;
  std::vector<uint8_t> px;
  if (ok) {
    px.resize((size_t)wh[0] * wh[1] * 4);
    ok = fread(px.data(), 1, px.size(), f) == px.size();
  }
  double t_cap = 0;
  if (ok) {
    char tag[8];
    double t = 0;
    if (fread(tag, 1, 8, f) == 8 && memcmp(tag, "FLTCAP01", 8) == 0 && fread(&t, 8, 1, f) == 1 && std::isfinite(t) &&
        t > 0)
      t_cap = t;
  }
  fclose(f);
  if (!ok) return false;
  out.w = wh[0];
  out.h = wh[1];
  out.px.swap(px);
  out.t_cap = t_cap;
  return true;
}

static long long mtime_of(const std::string &p) {
  struct stat s;
  return stat(p.c_str(), &s) ? 0 : (long long)s.st_mtim.tv_sec * 1000000000LL + s.st_mtim.tv_nsec;
}

struct Pose {
  float x = 0, y = 0, z = -2, yaw = 0, pitch = 0, roll = 0, width = 2, aspect = 1;
};

static bool read_pose(const std::string &path, Pose &p) {
  FILE *f = fopen(path.c_str(), "r");
  if (!f) return false;
  Pose q = p;
  q.aspect = 1;
  int n = fscanf(f, "%f %f %f %f %f %f %f %f", &q.x, &q.y, &q.z, &q.yaw, &q.pitch, &q.roll, &q.width, &q.aspect);
  fclose(f);
  if (n < 7 || !(q.width > 0.001f && q.width < 100.f)) return false;
  if (n < 8 || !(q.aspect > 0.2f && q.aspect < 5.f)) q.aspect = 1;
  p = q;
  return true;
}

static HmdMatrix34_t to_mat(const Pose &p) {
  const float d = 3.14159265358979f / 180.f;
  float cy = cosf(p.yaw * d), sy = sinf(p.yaw * d), cp = cosf(p.pitch * d), sp = sinf(p.pitch * d);
  float cr = cosf(p.roll * d), sr = sinf(p.roll * d);
  HmdMatrix34_t o{};  // R = Ry(yaw) * Rx(pitch) * Rz(roll)
  o.m[0][0] = cy * cr + sy * sp * sr;  o.m[0][1] = -cy * sr + sy * sp * cr; o.m[0][2] = sy * cp;
  o.m[1][0] = cp * sr;                 o.m[1][1] = cp * cr;                 o.m[1][2] = -sp;
  o.m[2][0] = -sy * cr + cy * sp * sr; o.m[2][1] = sy * sr + cy * sp * cr;  o.m[2][2] = cy * cp;
  o.m[0][3] = p.x; o.m[1][3] = p.y; o.m[2][3] = p.z;
  return o;
}

// The view's switches (F.rgba.opts): "anchor=world|head tint=0|1 swap=0|1 [hands=0|1] [warmgate=0|1]", any order,
// unknown words ignored. No file: head-locked, no tint, no swap, hands on, no warm gate (an older view with this
// overlay behaves as before, plus the hands when a hand tracker publishes them).
struct Opts {
  bool world = false, tint = false, swap = false;
  bool hands = true, warmgate = false;  // hands: tracked hands get their own depth (camera model); warmgate: only where warm
  bool operator!=(const Opts &o) const {
    return world != o.world || tint != o.tint || swap != o.swap || hands != o.hands || warmgate != o.warmgate;
  }
};

static Opts read_opts(const std::string &path) {
  Opts o;
  FILE *f = fopen(path.c_str(), "r");
  if (!f) return o;
  char w[64];
  while (fscanf(f, "%63s", w) == 1) {
    std::string s = w;
    if (s == "anchor=world") o.world = true;
    else if (s == "anchor=head") o.world = false;
    else if (s == "tint=1") o.tint = true;
    else if (s == "tint=0") o.tint = false;
    else if (s == "swap=1") o.swap = true;
    else if (s == "swap=0") o.swap = false;
    else if (s == "hands=1") o.hands = true;
    else if (s == "hands=0") o.hands = false;
    else if (s == "warmgate=1") o.warmgate = true;
    else if (s == "warmgate=0") o.warmgate = false;
  }
  fclose(f);
  return o;
}

static double mono_now() {
  struct timespec t;
  clock_gettime(CLOCK_MONOTONIC, &t);
  return t.tv_sec + t.tv_nsec * 1e-9;
}

// ---------------------------------------------------------------- --stereo
static bool read_view(const std::string &path, tstereo::Calib &c) {
  FILE *f = fopen(path.c_str(), "r");
  if (!f) return false;
  tstereo::Calib q;
  int n = fscanf(f, "%f %f %f %f %f %f %f %d %d", &q.yaw, &q.pitch, &q.roll, &q.fov, &q.sy, &q.dx, &q.dy, &q.pic_w,
                 &q.pic_h);
  fclose(f);
  if (n < 7 || !(q.fov > 5 && q.fov < 170) || !(q.sy > 0.2f && q.sy < 5)) return false;
  if (n < 9 || q.pic_w < 2 || q.pic_h < 2) q.pic_w = 256, q.pic_h = 192;
  c = q;
  return true;
}

static tstereo::M34 m34(const HmdMatrix34_t &a) {
  tstereo::M34 o;
  memcpy(o.m, a.m, sizeof o.m);
  return o;
}

// Builds the [left | right] texture from the mono picture: the mesh is taken to the head's frame with the head pose
// given (anchor world: the head at the picture's capture time, the same pose the panel is placed with) or, with none,
// the head pose of now; each eye's half re-sampled. Falls back to the mono picture in both halves when anything is
// missing. tint: the left eye's picture red, the right eye's blue; swap: each eye's picture in the other half.
struct Stereo {
  troom::Room room;
  bool room_ok = false;
  bool no_mesh = false;   // --no-mesh: never touch RoomView (the view asks for it after the overlay died reading it)
  std::string mesh_said;  // the last "mesh ..." line printed on stdout, so each state is said once
  double last_open = -1e9, mesh_at = -1e9;
  tstereo::Calib cal;
  bool have_cal = false;
  long long t_view = 0;
  std::string camfile;  // --camera: the camera model; empty = the panel model
  tcam::Cam cam;
  bool have_cam = false;
  long long t_cam = 0;
  tcam::Canvas canvas;
  int canvas_gen = 0;  // bumped when the canvas moves (camera.json changed): the overlay is re-placed
  uint32_t canvas_w = 0, canvas_h = 0;
  static constexpr float kCanvasDist = 2.0f, kMarginDeg = 6.f, kFarDist = 5.0f;
  tstereo::Work wk;
  std::vector<tstereo::V3> head;
  Img out;
  long frames = 0, warped = 0;
  // hands (camera model, with the mesh): a hand tracker's FHHANDS1 file (thermal-hands.h), as occluders
  thands::Reader hands;
  thands::Shadow shadow;
  std::vector<tstereo::Capsule> hcaps;
  std::string hands_said;
  long hand_pics = 0, hand_texels = 0, hand_hidden = 0;
  static constexpr double kHandsFresh = 0.15;  // s between the hands' capture and the picture's: older ones are not used
  void say_hands(const std::string &line) {
    if (line == hands_said) return;
    hands_said = line;
    printf("%s\n", line.c_str());
    fprintf(stderr, "heatlayer-overlay: %s\n", line.c_str());
  }
  // The hands for this picture, in the head frame at its capture time (head pose H, from the ring when it has the
  // hands' own capture time; else taken as head-relative: the head's motion in between is the error). False: none.
  bool hands_for(const Img &mono, const tpose::Ring *ring, const tstereo::M34 &H, bool on) {
    hcaps.clear();
    if (!on) { say_hands("hands off turned off"); return false; }
    if (!hands.read()) { say_hands(std::string("hands off ") + hands.why); return false; }
    double th = hands.last.capture_ns * 1e-9, tref = mono.t_cap > 0 ? mono.t_cap : now();
    if (!(fabs(tref - th) < kHandsFresh)) {
      say_hands("hands off stale (the tracker stopped, or its clock differs)");
      return false;
    }
    say_hands("hands on " + hands.path);
    if (hands.last.caps.empty()) return false;  // ready, no hand in view
    hcaps = hands.last.caps;
    tstereo::M34 Hh;
    if (ring && ring->at(th, Hh)) thands::transform(hcaps, tpose::mul(H.inverse_rigid(), Hh));
    return true;
  }

  static double now() {
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return t.tv_sec + t.tv_nsec * 1e-9;
  }
  void reset() { room = troom::Room(); room_ok = false; last_open = -1e9; mesh_at = -1e9; }
  // "mesh on N" / "mesh off <why>" on stdout when the depth mesh's state changes: the view puts it in its status
  void say_mesh(const std::string &line) {
    if (line == mesh_said) return;
    mesh_said = line;
    printf("%s\n", line.c_str());
    fprintf(stderr, "heatlayer-overlay: %s\n", line.c_str());
  }
  int pic_h_for(uint32_t tw, uint32_t th) const {  // the camera's picture rows inside the texture
    int ph = (int)lroundf((float)cam.h * tw / cam.w);
    return ph < (int)th ? ph : (int)th;
  }
  void tick(const std::string &viewfile, uint32_t tex_w, uint32_t tex_h) {  // every pass: calibration, newest mesh
    long long nv = mtime_of(viewfile);
    if (nv != t_view) {
      t_view = nv;
      have_cal = nv && read_view(viewfile, cal);
    }
    if (!camfile.empty()) {
      long long nc = mtime_of(camfile);
      if (nc != t_cam) {
        t_cam = nc;
        const char *why = "missing";
        bool was = have_cam;
        have_cam = nc && tcam::load_camera(camfile, cam, why);
        if (have_cam)
          fprintf(stderr, "heatlayer-overlay: --camera: %s (%s %dx%d, rms %.3f deg, fitted %s)\n", camfile.c_str(),
                  cam.kb4 ? "kb4" : "pinhole", cam.w, cam.h, cam.rms_deg, cam.fitted_at.c_str());
        else
          fprintf(stderr, "heatlayer-overlay: --camera: %s unusable (%s); %s\n", camfile.c_str(), why,
                  was ? "back to the panel model" : "using the panel model");
        canvas_w = 0;  // recompute below
        canvas_gen++;  // and re-place the quad (canvas or sidecar pose)
      }
      if (have_cam && (canvas_w != tex_w || canvas_h != tex_h)) {
        canvas = tcam::canvas_for(cam, tex_w, tex_h, pic_h_for(tex_w, tex_h), kCanvasDist, kMarginDeg);
        canvas_w = tex_w;
        canvas_h = tex_h;
        canvas_gen++;
      }
    }
    if (no_mesh) {
      say_mesh("mesh off turned off (--no-mesh)");
      return;
    }
    if (!room_ok && now() - last_open > 5) {
      last_open = now();
      const char *why = "";
      bool opened = room.open(why);
      room_ok = opened && room.read_layout();
      if (opened && !room_ok) why = room.bad ? room.bad : "no layout";
      if (!room_ok) say_mesh(std::string("mesh off ") + why);
      if (room_ok) say_mesh("mesh off waiting for the first mesh");
    }
    if (room_ok) {
      if (room.poll()) mesh_at = now();
      if (room.bad) say_mesh(std::string("mesh off ") + room.bad);
      else if (room.have && now() - mesh_at < 2) say_mesh("mesh on " + std::to_string(room.nv));
      else if (now() - mesh_at > 2 && mesh_at > 0) say_mesh("mesh off no new mesh for 2 s");
      else if (mesh_at < 0) say_mesh("mesh off waiting for the first mesh");
    }
  }
  static void tint_half(uint8_t *p, uint32_t w, uint32_t h, size_t stride, int eye) {
    for (uint32_t y = 0; y < h; y++) {
      uint8_t *row = p + (size_t)y * stride;
      for (uint32_t x = 0; x < w; x++) {
        uint8_t *o = row + (size_t)x * 4;
        uint8_t v = o[0] > o[1] ? (o[0] > o[2] ? o[0] : o[2]) : (o[1] > o[2] ? o[1] : o[2]);
        if (eye == 0) o[0] = v, o[1] = v * 15 / 100, o[2] = v * 15 / 100;  // left eye: red
        else o[0] = v * 15 / 100, o[1] = v * 35 / 100, o[2] = v;           // right eye: blue
      }
    }
  }
  const Img &build(const Img &mono, const Pose &pose, const tstereo::M34 *head_pose, bool tint, bool swap,
                   const tpose::Ring *ring = nullptr, bool use_hands = false, bool warmgate = false) {
    out.w = mono.w * 2;
    out.h = mono.h;
    out.px.resize((size_t)out.w * out.h * 4);
    tstereo::RGBA in;
    in.w = mono.w; in.h = mono.h; in.px = mono.px.data();
    const tstereo::V3 *verts = nullptr;
    uint32_t nv = 0;
    tstereo::V3 eyes[2] = {tstereo::v3(-0.0315f, 0, 0), tstereo::v3(0.0315f, 0, 0)};
    frames++;
    const bool camera = have_cam && canvas_w == mono.w && canvas_h == mono.h;
    tstereo::M34 H;
    if ((camera || have_cal) && room_ok && room.have && now() - mesh_at < 0.5) {
      TrackedDevicePose_t hp[1];
      if (head_pose) {
        H = *head_pose;
        hp[0].bPoseIsValid = true;
      } else {
        VRSystem()->GetDeviceToAbsoluteTrackingPose(TrackingUniverseStanding, 0, hp, 1);
        if (hp[0].bPoseIsValid) H = m34(hp[0].mDeviceToAbsoluteTracking);
      }
      if (hp[0].bPoseIsValid) {
        HmdMatrix34_t z = VRSystem()->GetRawZeroPoseToStandingAbsoluteTrackingPose();
        tstereo::M34 Z = m34(z), Rw = m34(room.raw), W;  // standing <- RoomView = Z * raw
        for (int r = 0; r < 3; r++)
          for (int c = 0; c < 4; c++) {
            float s = c == 3 ? Z.m[r][3] : 0;
            for (int k = 0; k < 3; k++) s += Z.m[r][k] * Rw.m[k][c];
            W.m[r][c] = s;
          }
        tstereo::M34 Hinv = H.inverse_rigid();
        head.resize(room.nv);
        for (uint32_t i = 0; i < room.nv; i++)
          head[i] = Hinv.apply(W.apply(tstereo::v3(room.xyz[i * 3], room.xyz[i * 3 + 1], room.xyz[i * 3 + 2])));
        verts = head.data();
        nv = room.nv;
        for (int e = 0; e < 2; e++)
          eyes[e] = m34(VRSystem()->GetEyeToHeadTransform(e ? Eye_Right : Eye_Left)).col(3);
        warped++;
      }
    }
    const uint32_t ni = nv ? (uint32_t)room.idx.size() : 0;
    if (camera) {
      const int ph = pic_h_for(mono.w, mono.h);
      tcam::Projector proj(cam, mono.w, ph);
      const tstereo::Panel &pn = canvas.panel;
      if (nv) {
        tstereo::Occluders oc;
        if (hands_for(mono, ring, H, use_hands)) {
          shadow.prepare(cam, mono.w, ph, canvas_gen);
          oc.caps = hcaps.data();
          oc.n = (int)hcaps.size();
          oc.cam_dist = shadow.build(hcaps.data(), oc.n, proj);
          oc.cam_o = shadow.o;
          if (warmgate) oc.warm_min = thands::warm_level(in, ph, 0.5f);
          hand_pics++;
        }
        for (int e = 0; e < 2; e++)
          tstereo::render_eye_with(in, proj, mono.w, ph, pn, eyes[e], verts, nv, room.idx.data(), ni,
                                   out.px.data() + (size_t)(swap ? 1 - e : e) * mono.w * 4, (size_t)out.w * 4, wk,
                                   kFarDist, oc.n ? &oc : nullptr);
        hand_texels += oc.used;
        hand_hidden += oc.hidden;
      } else {  // mono: the picture on the canvas plane, seen from the head's centre, in both halves
        if (use_hands) say_hands("hands off no depth mesh (mono)");
        tstereo::V3 c0 = tstereo::v3(0, 0, 0);
        tstereo::render_eye_with(in, proj, mono.w, ph, pn, c0, nullptr, 0, nullptr, 0, out.px.data(),
                                 (size_t)out.w * 4, wk, tstereo::dot(pn.F, pn.C - c0));
        for (uint32_t y = 0; y < mono.h; y++) {
          uint8_t *row = out.px.data() + (size_t)y * out.w * 4;
          memcpy(row + (size_t)mono.w * 4, row, (size_t)mono.w * 4);
        }
      }
    } else {
      tstereo::Panel pn = tstereo::panel_from_pose(m34(to_mat(pose)), pose.width, pose.aspect, mono.w, mono.h);
      for (int e = 0; e < 2; e++)
        tstereo::render_eye(in, cal, pn, eyes[e], verts, nv, room.idx.data(), ni,
                            out.px.data() + (size_t)(swap ? 1 - e : e) * mono.w * 4, (size_t)out.w * 4, wk);
    }
    if (tint)
      for (int e = 0; e < 2; e++)
        tint_half(out.px.data() + (size_t)(swap ? 1 - e : e) * mono.w * 4, mono.w, mono.h, (size_t)out.w * 4, e);
    if (camera) {  // the number strip (or the note) flat inside the picture's bottom edge, in each eye's half
      const int ph = pic_h_for(mono.w, mono.h);
      for (int e = 0; e < 2; e++) {
        tstereo::V3 eye = nv ? eyes[e] : tstereo::v3(0, 0, 0);  // mono: both halves from the head's centre
        tcam::StripRect r = tcam::strip_rect(cam, canvas, eye, mono.w, mono.h, ph, kCanvasDist);
        tcam::draw_strip(in, ph, r, out.px.data() + (size_t)(swap ? 1 - e : e) * mono.w * 4, (size_t)out.w * 4);
      }
    }
    if (frames % 450 == 0)  // ~30 s at 15 fps, into overlay.log
      fprintf(stderr, "heatlayer-overlay: --stereo: %ld of %ld pictures warped by depth (%s model); hands in %ld "
              "(%ld texels on a hand, %ld hidden from the camera by one, per picture with hands)\n", warped, frames,
              camera ? "camera" : "panel", hand_pics, hand_pics ? hand_texels / hand_pics : 0,
              hand_pics ? hand_hidden / hand_pics : 0);
    return out;
  }
};

// ---------------------------------------------------------------- where the panel goes (anchor world | head)
// Head-locked: the sidecar pose relative to the HMD, as always. World: in the standing universe at
// tracking_from_head(t_capture) * head_from_panel, the head pose looked up in the ring for the picture's capture
// time. The ring and the placement use the same universe, so the result does not depend on which one the
// compositor itself runs in (logged once at start).
struct Placer {
  tpose::Ring ring;
  tstereo::M34 cap_head;  // the head when the picture now shown was taken
  bool have_cap = false;
  long pics = 0, anchored = 0;

  void sample() {  // every loop pass while anchored to the world
    TrackedDevicePose_t hp[1];
    VRSystem()->GetDeviceToAbsoluteTrackingPose(TrackingUniverseStanding, 0, hp, 1);
    double t = mono_now();
    if (hp[0].bPoseIsValid)
      ring.push(t, m34(hp[0].mDeviceToAbsoluteTracking));
  }
  // A new picture: find the head pose at its capture time (false: show it head-locked).
  void picture(double t_cap, bool world) {
    have_cap = world && t_cap > 0 && ring.at(t_cap, cap_head);
    if (!world) return;
    pics++;
    anchored += have_cap;
    if (pics % 450 == 0)  // ~30-45 s at 10-15 fps, into overlay.log
      fprintf(stderr, "heatlayer-overlay: anchor world: %ld of %ld pictures placed at their capture pose (ring %d)\n",
              anchored, pics, ring.n);
  }
  const tstereo::M34 *head() const { return have_cap ? &cap_head : nullptr; }
  void place(VROverlayHandle_t h, const HmdMatrix34_t &m) {
    if (have_cap) {
      tstereo::M34 T = tpose::mul(cap_head, m34(m));
      HmdMatrix34_t a;
      memcpy(a.m, T.m, sizeof a.m);
      VROverlay()->SetOverlayTransformAbsolute(h, TrackingUniverseStanding, &a);
    } else {
      VROverlay()->SetOverlayTransformTrackedDeviceRelative(h, k_unTrackedDeviceIndex_Hmd, &m);
    }
  }
  void reset() { ring.clear(); have_cap = false; }
};

// ---------------------------------------------------------------- texture upload
struct Uploader {
  bool gl = false;
  Gl ctx;
  GLuint tex[2] = {0, 0};
  uint32_t w = 0, h = 0;
  int next = 0;

  void init(bool want_gl) {
    if (want_gl && ctx.up()) {
      gl = true;
      glGenTextures(2, tex);
    } else if (want_gl) {
      fprintf(stderr, "heatlayer-overlay: no GL context; using SetOverlayRaw\n");
    }
  }
  void send(VROverlayHandle_t o, const Img &img) {
    if (!gl) {
      VROverlay()->SetOverlayRaw(o, (void *)img.px.data(), img.w, img.h, 4);
      return;
    }
    if (img.w != w || img.h != h) {
      for (GLuint t : tex) {
        glBindTexture(GL_TEXTURE_2D, t);
        glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, img.w, img.h, 0, GL_RGBA, GL_UNSIGNED_BYTE, nullptr);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
      }
      w = img.w;
      h = img.h;
    }
    glBindTexture(GL_TEXTURE_2D, tex[next]);
    glPixelStorei(GL_UNPACK_ALIGNMENT, 4);
    glTexSubImage2D(GL_TEXTURE_2D, 0, 0, 0, img.w, img.h, GL_RGBA, GL_UNSIGNED_BYTE, img.px.data());
    glFinish();
    Texture_t t{};
    t.handle = (void *)(uintptr_t)tex[next];
    t.eType = TextureType_OpenGL;
    t.eColorSpace = ColorSpace_Auto;
    VROverlay()->SetOverlayTexture(o, &t);
    next ^= 1;
  }
  void bounds(VROverlayHandle_t o) {  // file rows are top-down; GL textures are read bottom-up
    if (!gl) return;
    VRTextureBounds_t tb{0.f, 1.f, 1.f, 0.f};
    VROverlay()->SetOverlayTextureBounds(o, &tb);
  }
  void down() {
    if (gl) {
      glDeleteTextures(2, tex);
      ctx.down();
    }
  }
};

static void usage() {
  fprintf(stderr,
          "usage: heatlayer-overlay panel --image F.rgba [--key K] [--name N] [--alpha A] [--poll MS] [--no-gl] [--stereo [--camera camera.json] [--no-mesh] [--hands FILE]]\n"
          "       heatlayer-overlay dash  --image F.rgba --thumb T.rgba [--key K] [--name N] [--width M]\n");
}

int main(int argc, char **argv) {
  if (argc < 2) { usage(); return 2; }
  std::string mode = argv[1], image, thumb, key, name, camfile, handsfile;
  float alpha = 1.f, width = 1.2f;
  int poll_ms = 30;
  bool want_gl = true, stereo = false, no_mesh = false;
  for (int i = 2; i < argc; i++) {
    std::string a = argv[i];
    auto next = [&]() -> std::string { return (i + 1 < argc) ? argv[++i] : std::string(); };
    if (a == "--image") image = next();
    else if (a == "--thumb") thumb = next();
    else if (a == "--key") key = next();
    else if (a == "--name") name = next();
    else if (a == "--alpha") alpha = atof(next().c_str());
    else if (a == "--width") width = atof(next().c_str());
    else if (a == "--poll") poll_ms = atoi(next().c_str());
    else if (a == "--no-gl") want_gl = false;
    else if (a == "--stereo") stereo = true;
    else if (a == "--camera") camfile = next();
    else if (a == "--no-mesh") no_mesh = true;
    else if (a == "--hands") handsfile = next();
    else { fprintf(stderr, "heatlayer-overlay: unknown argument %s\n", a.c_str()); usage(); return 2; }
  }
  bool dash = mode == "dash";
  if ((mode != "panel" && !dash) || image.empty() || (dash && thumb.empty())) { usage(); return 2; }
  if (key.empty()) key = dash ? "heatlayer.dash" : "heatlayer.panel";
  if (name.empty()) name = "Thermal";
  if (poll_ms < 10) poll_ms = 10;

  Img img, th;
  if (!load_rgba(image, img)) { fprintf(stderr, "heatlayer-overlay: cannot read %s\n", image.c_str()); return 1; }
  if (dash && !load_rgba(thumb, th)) { fprintf(stderr, "heatlayer-overlay: cannot read %s\n", thumb.c_str()); return 1; }
  const std::string posefile = image + ".pose", viewfile = image + ".view", optsfile = image + ".opts";
  Pose pose;
  read_pose(posefile, pose);
  if (!camfile.empty()) stereo = true;  // the camera model is a per-eye render
  if (dash) stereo = false;
  Opts opts = dash ? Opts() : read_opts(optsfile);
  Stereo st;
  if (stereo) st.camfile = camfile;
  st.no_mesh = no_mesh;
  if (handsfile.empty()) {  // Frametop's ft-hands publishes here (thermal-hands.h)
    const char *rt = getenv("XDG_RUNTIME_DIR");
    handsfile = (rt && *rt ? std::string(rt) : "/run/user/" + std::to_string(getuid())) + "/frametop-hands/hands";
  }
  st.hands.path = handsfile;
  Placer pl;
  // where the quad goes, relative to the head: the camera model's canvas, else the sidecar pose
  auto use_canvas = [&]() { return stereo && st.have_cam && st.canvas_w; };
  auto quad_mat = [&]() -> HmdMatrix34_t {
    if (!use_canvas()) return to_mat(pose);
    HmdMatrix34_t m;
    memcpy(m.m, st.canvas.head_from_quad.m, sizeof m.m);
    return m;
  };
  auto quad_size = [&](VROverlayHandle_t h) {
    VROverlay()->SetOverlayWidthInMeters(h, use_canvas() ? st.canvas.width : pose.width);
    VROverlay()->SetOverlayTexelAspect(h, use_canvas() ? st.canvas.aspect : pose.aspect);
  };
  int placed_gen = -1;
  // the picture this program sends: the file's own (mono), or [left | right] built from it (--stereo), warped with
  // the same head pose the panel is placed with
  auto shown = [&]() -> const Img & {
    return stereo ? st.build(img, pose, pl.head(), opts.tint, opts.swap, &pl.ring, opts.hands, opts.warmgate) : img;
  };

  signal(SIGINT, on_sig);
  signal(SIGTERM, on_sig);
  setvbuf(stdout, nullptr, _IOLBF, 0);

  Uploader up;
  up.init(want_gl && !dash);  // the dashboard page changes a few times a minute: SetOverlayRaw is fine there

  bool said_waiting = false;
  while (!g_stop) {
    EVRInitError err = VRInitError_None;
    VR_Init(&err, VRApplication_Background);  // never starts SteamVR, never keeps it running
    if (err != VRInitError_None || !VROverlay()) {
      if (err == VRInitError_None) VR_Shutdown();
      if (!said_waiting) {
        if (!dash) printf("novr\n");
        fprintf(stderr, "heatlayer-overlay: waiting for SteamVR (%s)\n", VR_GetVRInitErrorAsEnglishDescription(err));
        said_waiting = true;
      }
      nap(5);
      continue;
    }
    said_waiting = false;

    VROverlayHandle_t h = k_ulOverlayHandleInvalid, ht = k_ulOverlayHandleInvalid;
    EVROverlayError cerr = dash ? VROverlay()->CreateDashboardOverlay(key.c_str(), name.c_str(), &h, &ht)
                                : VROverlay()->CreateOverlay(key.c_str(), name.c_str(), &h);
    if (cerr != VROverlayError_None) {
      fprintf(stderr, "heatlayer-overlay: creating overlay %s failed: %s%s\n", key.c_str(),
              VROverlay()->GetOverlayErrorNameFromEnum(cerr),
              cerr == VROverlayError_KeyInUse ? " (another copy is already running)" : "");
      VR_Shutdown();
      nap(5);
      continue;
    }
    if (dash) {
      VROverlay()->SetOverlayWidthInMeters(h, width);
      VROverlay()->SetOverlayInputMethod(h, VROverlayInputMethod_Mouse);
      HmdVector2_t scale{(float)img.w, (float)img.h};
      VROverlay()->SetOverlayMouseScale(h, &scale);
      VROverlay()->SetOverlayRaw(ht, th.px.data(), th.w, th.h, 4);
    } else {
      VROverlay()->SetOverlayAlpha(h, alpha);
      if (stereo) {
        VROverlay()->SetOverlayFlag(h, VROverlayFlags_SideBySide_Parallel, true);  // width below = one eye's half
        st.reset();
        st.tick(viewfile, img.w, img.h);
      }
      quad_size(h);
      placed_gen = st.canvas_gen;
      pl.reset();
      pl.place(h, quad_mat());  // head-locked until the ring has the first picture's capture time
      up.bounds(h);
      static bool said_universe = false;
      if (!said_universe && VRCompositor()) {
        fprintf(stderr, "heatlayer-overlay: compositor tracking universe %d (0 seated, 1 standing, 2 raw); anchor %s\n",
                (int)VRCompositor()->GetTrackingSpace(), opts.world ? "world" : "head");
        said_universe = true;
      }
    }
    up.send(h, shown());
    if (!dash) VROverlay()->ShowOverlay(h);
    printf("ready %s %ux%u\n", key.c_str(), img.w, img.h);

    long long t_img = mtime_of(image), t_pose = mtime_of(posefile), t_opts = mtime_of(optsfile);
    bool gone = false;
    int was_standby = -1, tick = 0;
    while (!g_stop && !gone) {
      // the view's idle guard (heatlayer _show) stops the camera after a while in SteamVR standby (headset off)
      if (!dash && tick++ % 10 == 0) {
        int sb = VRSystem()->GetTrackedDeviceActivityLevel(k_unTrackedDeviceIndex_Hmd) == k_EDeviceActivityLevel_Standby;
        if (sb != was_standby) printf("standby %d\n", sb);
        was_standby = sb;
      }
      VREvent_t ev;
      while (VRSystem()->PollNextEvent(&ev, sizeof(ev))) {  // SteamVR's quit arrives on the system queue
        if (ev.eventType == VREvent_Quit) {
          VRSystem()->AcknowledgeQuit_Exiting();
          gone = true;
        }
      }
      while (!gone && VROverlay()->PollNextOverlayEvent(h, &ev, sizeof(ev))) {
        if (ev.eventType == VREvent_Quit) {
          VRSystem()->AcknowledgeQuit_Exiting();
          gone = true;
        } else if (dash && ev.eventType == VREvent_MouseButtonUp) {
          // OpenVR gives GL coordinates (bottom-left origin) in mouse-scale units = picture pixels
          printf("click %d %d\n", (int)ev.data.mouse.x, (int)(img.h - 1 - ev.data.mouse.y));
        } else if (dash && ev.eventType == VREvent_DashboardActivated) {
          printf("shown\n");
        }
      }
      if (gone) break;
      if (!dash && (opts.world || (stereo && opts.hands))) pl.sample();  // the hands' capture time needs the ring too
      if (stereo) st.tick(viewfile, img.w, img.h);
      bool replace = false, resend = false;
      long long no = dash ? 0 : mtime_of(optsfile);
      if (!dash && no != t_opts) {
        t_opts = no;
        Opts o = read_opts(optsfile);
        if (o.world != opts.world) {
          replace = true;
          pl.reset();  // world: head-locked until the next picture; head: at once
          fprintf(stderr, "heatlayer-overlay: anchor %s\n", o.world ? "world" : "head");
        }
        resend = stereo && (o.tint != opts.tint || o.swap != opts.swap || o.hands != opts.hands ||
                            o.warmgate != opts.warmgate);
        opts = o;
      }
      long long ni = mtime_of(image);
      if (ni && ni != t_img && load_rgba(image, img)) {
        t_img = ni;
        if (dash) {
          HmdVector2_t scale{(float)img.w, (float)img.h};
          VROverlay()->SetOverlayMouseScale(h, &scale);
        } else {
          pl.picture(img.t_cap, opts.world);
          replace = true;
        }
        resend = true;
      }
      long long np = mtime_of(posefile);
      if (!dash && np && np != t_pose && read_pose(posefile, pose)) {
        t_pose = np;
        replace = replace || !use_canvas();  // the camera model's canvas does not follow the sidecar pose
        if (!use_canvas()) quad_size(h);
      }
      if (!dash && stereo && st.canvas_gen != placed_gen) {  // camera.json came, went or changed
        placed_gen = st.canvas_gen;
        quad_size(h);
        replace = resend = true;
      }
      if (resend) up.send(h, shown());
      if (replace) pl.place(h, quad_mat());  // right after the picture it belongs to
      // anchored to the world the head is sampled ~100 times a second; head-locked, the files every poll_ms
      usleep((dash ? 100 : opts.world ? (poll_ms < 10 ? poll_ms : 10) : poll_ms) * 1000);
    }
    VROverlay()->DestroyOverlay(h);
    VR_Shutdown();
    if (gone && !g_stop) {
      fprintf(stderr, "heatlayer-overlay: SteamVR went away; waiting for it\n");
      nap(5);
    }
  }
  up.down();
  return 0;
}
