// SPDX-License-Identifier: MIT
// thermal-camera.h — the thermal camera as a real camera (heatlayer-overlay --stereo --camera FILE).
//
// camera.json (fitted from calibration captures) gives the camera's intrinsics, its Kannala-Brandt (OpenCV fisheye,
// KB4) distortion and its pose in the head frame:
//   {"version": 1, "model": "kb4" | "pinhole", "w": 256, "h": 192,   the displayed picture, pixel centres at integers
//    "fx", "fy", "cx", "cy", "k": [k1, k2, k3, k4],   theta_d = theta (1 + k1 t^2 + k2 t^4 + k3 t^6 + k4 t^8),
//                                                    u = fx theta_d x / r + cx, v = fy theta_d y / r + cy
//    "head_from_cam": [12 floats],   3x4 row-major [R | t], camera axes OpenCV (x right, y down, z out of the lens)
//                                    -> head axes OpenVR (x right, y up, -z ahead), metres; c = R^T (p - t)
//    "rms_deg", "fitted_at", ...}    (other keys are ignored)
// Here: reading it, projecting a
// head-frame point to a displayed thermal pixel, and the canvas — the overlay quad that covers the camera's field of
// view from each eye. The quad is only a canvas: each eye's texels are re-sampled through the depth mesh and this
// model (tstereo::render_eye_with), so its own pose carries no calibration.
// Plain C++, no OpenVR: tests/camera_check.cpp exercises it on any machine.
#pragma once
#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>
#include "thermal-stereo.h"

namespace tcam {

using tstereo::M34;
using tstereo::V3;
using tstereo::v3;

struct Cam {
  int w = 256, h = 192;  // the displayed picture (after view.json "flip"); pixel centres at integer coords
  float fx = 0, fy = 0, cx = 0, cy = 0;
  float k[4] = {0, 0, 0, 0};  // KB4; all zero = pinhole
  bool kb4 = true;            // "model": "kb4" | "pinhole"
  M34 head_from_cam;          // OpenCV camera axes (x right, y down, z out of the lens) -> head (x right, y up, -z ahead)
  float rms_deg = -1;
  std::string fitted_at;
};

// ---------------------------------------------------------------- camera.json (a small JSON reader, enough for it)
struct JVal {
  enum T { Null, Num, Str, Arr, Obj, Bool } t = Null;
  double n = 0;
  std::string s;
  std::vector<JVal> a;
  std::vector<std::pair<std::string, JVal>> o;
  const JVal *get(const char *key) const {
    for (auto &kv : o)
      if (kv.first == key) return &kv.second;
    return nullptr;
  }
};

struct JParse {
  const char *p, *e;
  int depth = 0;
  void ws() { while (p < e && isspace((unsigned char)*p)) p++; }
  bool str(std::string &out) {
    if (p >= e || *p != '"') return false;
    p++;
    while (p < e && *p != '"') {
      if (*p == '\\') {
        if (++p >= e) return false;
        char c = *p;
        if (c == 'u') {  // keep it simple: \uXXXX becomes '?'
          if (e - p < 5) return false;
          p += 4;
          out += '?';
        } else {
          out += c == 'n' ? '\n' : c == 't' ? '\t' : c == 'r' ? '\r' : c == 'b' ? '\b' : c == 'f' ? '\f' : c;
        }
        p++;
      } else {
        out += *p++;
      }
    }
    if (p >= e) return false;
    p++;
    return true;
  }
  bool val(JVal &v) {
    if (++depth > 32) return false;
    ws();
    if (p >= e) return false;
    bool ok = true;
    if (*p == '{') {
      v.t = JVal::Obj;
      p++;
      ws();
      if (p < e && *p == '}') { p++; depth--; return true; }
      while (ok) {
        std::string k;
        ws();
        ok = str(k);
        ws();
        ok = ok && p < e && *p++ == ':';
        JVal x;
        ok = ok && val(x);
        if (ok) v.o.emplace_back(k, x);
        ws();
        if (ok && p < e && *p == ',') { p++; continue; }
        ok = ok && p < e && *p++ == '}';
        break;
      }
    } else if (*p == '[') {
      v.t = JVal::Arr;
      p++;
      ws();
      if (p < e && *p == ']') { p++; depth--; return true; }
      while (ok) {
        JVal x;
        ok = val(x);
        if (ok) v.a.push_back(x);
        ws();
        if (ok && p < e && *p == ',') { p++; continue; }
        ok = ok && p < e && *p++ == ']';
        break;
      }
    } else if (*p == '"') {
      v.t = JVal::Str;
      ok = str(v.s);
    } else if (e - p >= 4 && !strncmp(p, "true", 4)) {
      v.t = JVal::Bool; v.n = 1; p += 4;
    } else if (e - p >= 5 && !strncmp(p, "false", 5)) {
      v.t = JVal::Bool; p += 5;
    } else if (e - p >= 4 && !strncmp(p, "null", 4)) {
      p += 4;
    } else {
      std::string num;
      while (p < e && (isdigit((unsigned char)*p) || strchr("+-.eE", *p))) num += *p++;
      char *end = nullptr;
      v.t = JVal::Num;
      v.n = strtod(num.c_str(), &end);
      ok = !num.empty() && end && *end == 0;
    }
    depth--;
    return ok;
  }
};

inline bool num(const JVal &root, const char *key, double &out) {
  const JVal *v = root.get(key);
  if (!v || v->t != JVal::Num || !std::isfinite(v->n)) return false;
  out = v->n;
  return true;
}

// camera.json text -> Cam. False (and a reason) when anything the renderer needs is missing or implausible.
inline bool parse_camera(const std::string &text, Cam &c, const char *&why) {
  JParse jp{text.data(), text.data() + text.size()};
  JVal root;
  if (!jp.val(root) || root.t != JVal::Obj) { why = "not a JSON object"; return false; }
  Cam q;
  double w, h, fx, fy, cx, cy;
  if (!(num(root, "w", w) && num(root, "h", h) && num(root, "fx", fx) && num(root, "fy", fy) && num(root, "cx", cx) &&
        num(root, "cy", cy))) { why = "w, h, fx, fy, cx or cy missing"; return false; }
  if (!(w >= 2 && h >= 2 && w <= 4096 && h <= 4096 && fx > 1 && fy > 1)) { why = "implausible w/h/fx/fy"; return false; }
  q.w = (int)w; q.h = (int)h; q.fx = fx; q.fy = fy; q.cx = cx; q.cy = cy;
  const JVal *m = root.get("model");
  if (m && m->t == JVal::Str) {
    if (m->s == "pinhole") q.kb4 = false;
    else if (m->s != "kb4") { why = "unknown model (kb4 | pinhole)"; return false; }
  }
  const JVal *k = root.get("k");
  if (k) {
    if (k->t != JVal::Arr || k->a.size() > 4) { why = "k is not a list of up to 4 numbers"; return false; }
    for (size_t i = 0; i < k->a.size(); i++) {
      if (k->a[i].t != JVal::Num || !std::isfinite(k->a[i].n)) { why = "k is not a list of numbers"; return false; }
      q.k[i] = k->a[i].n;
    }
  }
  const JVal *hc = root.get("head_from_cam");
  if (!hc || hc->t != JVal::Arr || hc->a.size() != 12) { why = "head_from_cam is not 12 numbers"; return false; }
  for (int i = 0; i < 12; i++) {
    if (hc->a[i].t != JVal::Num || !std::isfinite(hc->a[i].n)) { why = "head_from_cam is not 12 numbers"; return false; }
    q.head_from_cam.m[i / 4][i % 4] = hc->a[i].n;
  }
  for (int a = 0; a < 3; a++)  // the rotation must be one (columns unit length and orthogonal), to 1 %
    for (int b = 0; b < 3; b++) {
      float d = tstereo::dot(q.head_from_cam.col(a), q.head_from_cam.col(b));
      if (fabsf(d - (a == b ? 1.f : 0.f)) > 0.01f) { why = "head_from_cam's rotation is not a rotation"; return false; }
    }
  double r;
  if (num(root, "rms_deg", r)) q.rms_deg = r;
  const JVal *fa = root.get("fitted_at");
  if (fa && fa->t == JVal::Str) q.fitted_at = fa->s;
  c = q;
  return true;
}

inline bool load_camera(const std::string &path, Cam &c, const char *&why) {
  FILE *f = fopen(path.c_str(), "rb");
  if (!f) { why = "cannot open"; return false; }
  std::string s;
  char buf[4096];
  size_t n;
  while ((n = fread(buf, 1, sizeof buf, f)) > 0 && s.size() < (1 << 20)) s.append(buf, n);
  fclose(f);
  return parse_camera(s, c, why);
}

// ---------------------------------------------------------------- projection
inline float distort(const Cam &c, float th) {  // KB4: theta_d = theta (1 + k1 t^2 + k2 t^4 + k3 t^6 + k4 t^8)
  float t2 = th * th;
  return th * (1 + t2 * (c.k[0] + t2 * (c.k[1] + t2 * (c.k[2] + t2 * c.k[3]))));
}

// A point in the camera's own (OpenCV) frame -> displayed pixel. False when behind the lens.
inline bool project_cam(const Cam &c, V3 q, float &u, float &v) {
  if (!(q.z > 1e-3f)) return false;
  float a = q.x / q.z, b = q.y / q.z;
  if (c.kb4) {
    float r = sqrtf(a * a + b * b);
    if (r > 1e-8f) {
      float s = distort(c, atanf(r)) / r;
      a *= s;
      b *= s;
    }
  }
  u = c.fx * a + c.cx;
  v = c.fy * b + c.cy;
  return true;
}

// The camera's frame from the head's, precomputed (R^T, -R^T t): c = R^T (p - t).
struct Projector {
  Cam c;
  M34 cam_from_head;
  float su = 1, sv = 1;  // camera pixels -> the texture's picture pixels (1 when camera.json's w,h is the picture's)
  int pic_w = 256, pic_h = 192;
  Projector() {}
  Projector(const Cam &cam, int tex_pic_w, int tex_pic_h) : c(cam), cam_from_head(cam.head_from_cam.inverse_rigid()) {
    pic_w = tex_pic_w;
    pic_h = tex_pic_h;
    su = (float)pic_w / c.w;
    sv = (float)pic_h / c.h;
  }
  // head-frame point -> the texture's picture pixel (centres at integer coords)
  bool operator()(V3 P, float &u, float &v) const {
    if (!project_cam(c, cam_from_head.apply(P), u, v)) return false;
    u = (u + 0.5f) * su - 0.5f;
    v = (v + 0.5f) * sv - 0.5f;
    return true;
  }
};

// The ray (camera frame, unit z) through a displayed pixel: KB4 inverted by Newton, as OpenCV's undistort.
inline V3 unproject(const Cam &c, float u, float v) {
  float a = (u - c.cx) / c.fx, b = (v - c.cy) / c.fy;
  float rd = sqrtf(a * a + b * b);
  if (c.kb4 && rd > 1e-8f) {
    float th = rd < 1.5f ? rd : 1.5f;
    for (int i = 0; i < 20; i++) {
      float t2 = th * th;
      float f = distort(c, th) - rd;
      float df = 1 + t2 * (3 * c.k[0] + t2 * (5 * c.k[1] + t2 * (7 * c.k[2] + t2 * 9 * c.k[3])));
      if (fabsf(df) < 1e-6f) break;
      th -= f / df;
      if (th < 0) th = 0;
      if (th > 1.55f) th = 1.55f;
    }
    float r = tanf(th);
    a *= r / rd;
    b *= r / rd;
  }
  return v3(a, b, 1);
}

// ---------------------------------------------------------------- the canvas
// A quad `dist` m out along the camera's axis (its z through the principal point), facing the camera, rolled with
// it, sized to the picture's footprint at that distance (border pixels unprojected) plus margin_deg on every side
// (room for the eyes' parallax: an eye 4 cm from the camera sees a thing 0.4 m out ~6 deg away from where the camera
// does). The picture's rows sit centred on the axis; the texture's number strip rows (tex_h - pic_h) stay below,
// left empty: the strip itself is drawn flat inside the picture's bottom edge (strip_rect + draw_strip below).
struct Canvas {
  M34 head_from_quad;  // an overlay's pose: x right, y up, +z toward the viewer
  float width = 1, aspect = 1;  // metres (one eye's half), texel width / height
  tstereo::Panel panel;
};

inline Canvas canvas_for(const Cam &c, int tex_w, int tex_h, int pic_h, float dist = 2.0f, float margin_deg = 6.f) {
  const M34 &H = c.head_from_cam;
  V3 X = H.col(0), Y = H.col(1), Z = H.col(2), t = H.col(3);
  float minx = 1e9f, maxx = -1e9f, miny = 1e9f, maxy = -1e9f;
  auto take = [&](float u, float v) {
    V3 r = unproject(c, u, v);  // camera frame, z = 1: at depth `dist`, (r.x, r.y) * dist
    float x = r.x * dist, y = r.y * dist;
    minx = fminf(minx, x); maxx = fmaxf(maxx, x); miny = fminf(miny, y); maxy = fmaxf(maxy, y);
  };
  const int S = 16;
  for (int i = 0; i <= S; i++) {
    float fu = -0.5f + (c.w) * (float)i / S, fv = -0.5f + (c.h) * (float)i / S;
    take(fu, -0.5f); take(fu, c.h - 0.5f); take(-0.5f, fv); take(c.w - 0.5f, fv);
  }
  float m = dist * tanf(margin_deg * 3.14159265f / 180.f);
  minx -= m; maxx += m; miny -= m; maxy += m;
  float W = maxx - minx, Hp = maxy - miny;           // the picture rows' extent (camera x right, y down)
  float Ht = Hp * tex_h / (pic_h > 0 ? pic_h : tex_h);  // with the strip
  V3 mid = t + Z * dist + X * ((minx + maxx) / 2) + Y * ((miny + maxy) / 2);
  V3 R = X, U = Y * -1.f, F = Z;
  Canvas cv;
  cv.panel.C = mid - U * ((Ht - Hp) / 2);  // the strip below: the quad's centre drops by half of it
  cv.panel.R = R; cv.panel.U = U; cv.panel.F = F;
  cv.panel.w = W; cv.panel.h = Ht;
  cv.width = W;
  cv.aspect = (W / tex_w) / (Ht / tex_h);
  V3 back = F * -1.f;
  for (int r = 0; r < 3; r++) {
    cv.head_from_quad.m[r][0] = r == 0 ? R.x : r == 1 ? R.y : R.z;
    cv.head_from_quad.m[r][1] = r == 0 ? U.x : r == 1 ? U.y : U.z;
    cv.head_from_quad.m[r][2] = r == 0 ? back.x : r == 1 ? back.y : back.z;
    cv.head_from_quad.m[r][3] = r == 0 ? cv.panel.C.x : r == 1 ? cv.panel.C.y : cv.panel.C.z;
  }
  return cv;
}

// ---------------------------------------------------------------- the number strip in the camera model
// The texture's strip (min / max / centre, or the yellow note: the tex_h - pic_h rows under the picture) is not part
// of the camera's picture, so the warp cannot place it. It goes in flat, like a label: horizontally centred under the
// picture as an eye sees it on the canvas, just inside the picture's bottom edge, as wide as the picture (less a
// little) and as tall as its own shape makes it (its pixels square in metres: the panel model's angular size).
// Texel coordinates of one eye's half: x 0..tex_w, y 0..tex_h (edges), y down.
struct StripRect {
  float x0 = 0, y0 = 0, w = 0, h = 0;  // texels
  bool ok = false;
};

// The head-frame point where an eye's ray through canvas texel (x, y) meets the camera's depth `dist` (camera frame
// z = dist); false when it does not reach it ahead.
inline bool texel_point(const Cam &c, const tstereo::Panel &pn, int tex_w, int tex_h, V3 eye, float dist, float x,
                        float y, V3 &P) {
  const M34 &H = c.head_from_cam;
  V3 Z = H.col(2), t = H.col(3);
  V3 pl = pn.C + pn.R * ((x / tex_w - 0.5f) * pn.w) + pn.U * ((0.5f - y / tex_h) * pn.h);
  float den = dot(Z, pl - eye);
  if (!(fabsf(den) > 1e-6f)) return false;
  float s = (dist - dot(Z, eye - t)) / den;
  if (!(s > 0)) return false;
  P = eye + (pl - eye) * s;
  return true;
}

// Where an eye sees head-frame point P on the canvas (texel edges, y down); false when behind the eye.
inline bool canvas_texel(const tstereo::Panel &pn, int tex_w, int tex_h, V3 eye, V3 P, float &x, float &y) {
  float den = dot(pn.F, P - eye), hd = dot(pn.F, pn.C - eye);
  if (!(den > 1e-6f) || !(hd > 1e-6f)) return false;
  V3 p = eye + (P - eye) * (hd / den) - pn.C;
  x = (dot(pn.R, p) / pn.w + 0.5f) * tex_w;
  y = (0.5f - dot(pn.U, p) / pn.h) * tex_h;
  return true;
}

// The strip's place for one eye: the picture's bottom edge taken at the camera's depth `dist` (the canvas's: then it
// is the same for both eyes, a label at the canvas's distance) and seen from `eye`. Shrinks until every point of the
// rectangle's border is inside both the picture and the canvas's picture rows; ok = false when nothing fits.
inline StripRect strip_rect(const Cam &c, const Canvas &cv, V3 eye, int tex_w, int tex_h, int pic_h, float dist) {
  StripRect r;
  const tstereo::Panel &pn = cv.panel;
  const int sh = tex_h - pic_h;
  if (sh <= 0 || tex_w <= 0 || pic_h <= 0) return r;
  const M34 &H = c.head_from_cam;
  M34 cfh = H.inverse_rigid();
  const float vb = c.h - 0.5f;  // the picture's bottom edge (camera pixels)
  auto at = [&](float u, float v, float &x, float &y) {
    V3 q = unproject(c, u, v);
    return canvas_texel(pn, tex_w, tex_h, eye, H.apply(q * dist), x, y);
  };
  float blx, bly, brx, bry, bcx, bcy;
  if (!at(-0.5f, vb, blx, bly) || !at(c.w - 0.5f, vb, brx, bry) || !at(c.w / 2.f - 0.5f, vb, bcx, bcy)) return r;
  const float full = brx - blx;
  if (!(full > 2)) return r;
  const int NB = 32;
  float ex[NB + 1], ey[NB + 1];  // the bottom edge, seen
  bool eok[NB + 1];
  for (int i = 0; i <= NB; i++) eok[i] = at(-0.5f + c.w * (float)i / NB, vb, ex[i], ey[i]);
  const float mx = pn.w / tex_w, my = pn.h / tex_h;  // a texel's width and height, metres
  const float inset = 1.5f;                          // texels inside the bottom edge
  auto inside = [&](float x, float y) {
    if (x < 0 || x > tex_w || y < 0 || y > pic_h) return false;
    V3 P;
    float u, v;
    if (!texel_point(c, pn, tex_w, tex_h, eye, dist, x, y, P) || !project_cam(c, cfh.apply(P), u, v)) return false;
    return u >= -0.5f && u <= c.w - 0.5f && v >= -0.5f && v <= c.h - 0.5f;
  };
  float s = 0.96f;
  for (int tries = 0; tries < 24; tries++, s *= 0.95f) {
    float w = s * full, h = w * mx * sh / tex_w / my;
    float x0 = bcx - w / 2, yb = bcy;
    for (int i = 0; i <= NB; i++)
      if (eok[i] && ex[i] >= x0 - 1 && ex[i] <= x0 + w + 1) yb = fminf(yb, ey[i]);
    yb -= inset;
    float y0 = yb - h;
    bool ok = true;
    const int NS = 12;
    for (int i = 0; i <= NS && ok; i++) {
      float fx = x0 + w * i / NS, fy = y0 + h * i / NS;
      ok = inside(fx, y0) && inside(fx, yb) && inside(x0, fy) && inside(x0 + w, fy);
    }
    if (ok) {
      r.x0 = x0; r.y0 = y0; r.w = w; r.h = h; r.ok = true;
      return r;
    }
  }
  return r;
}

// One eye's half: the texture's strip rows (pic_h .. img.h) emptied, then the strip drawn into r over what is there
// (source-over: a transparent strip, readouts off, leaves the heat as it is). out: img.w x img.h at out_stride bytes.
inline void draw_strip(const tstereo::RGBA &img, int pic_h, const StripRect &r, uint8_t *out, size_t out_stride) {
  const int tw = img.w, th = img.h, sh = th - pic_h;
  if (sh <= 0) return;
  for (int y = pic_h; y < th; y++) memset(out + (size_t)y * out_stride, 0, (size_t)tw * 4);
  if (!r.ok || !(r.w > 0) || !(r.h > 0)) return;
  int xa = (int)floorf(r.x0), xb = (int)ceilf(r.x0 + r.w), ya = (int)floorf(r.y0), yb = (int)ceilf(r.y0 + r.h);
  if (xa < 0) xa = 0;
  if (ya < 0) ya = 0;
  if (xb > tw) xb = tw;
  if (yb > pic_h) yb = pic_h;
  const uint8_t *src = img.px + (size_t)pic_h * tw * 4;
  for (int y = ya; y < yb; y++)
    for (int x = xa; x < xb; x++) {
      float fu = (x + 0.5f - r.x0) / r.w * tw - 0.5f, fv = (y + 0.5f - r.y0) / r.h * sh - 0.5f;
      if (fu < -0.5f || fu > tw - 0.5f || fv < -0.5f || fv > sh - 0.5f) continue;
      if (fu < 0) fu = 0;
      if (fv < 0) fv = 0;
      if (fu > tw - 1.001f) fu = tw - 1.001f;
      if (fv > sh - 1.001f) fv = sh > 1 ? sh - 1.001f : 0;
      int x0 = (int)fu, y0 = (int)fv, y1 = y0 + 1 < sh ? y0 + 1 : y0;
      float ax = fu - x0, ay = fv - y0;
      const uint8_t *a = src + ((size_t)y0 * tw + x0) * 4, *b = a + 4, *cc = src + ((size_t)y1 * tw + x0) * 4,
                    *d = cc + 4;
      float px[4];
      for (int k = 0; k < 4; k++)
        px[k] = a[k] * (1 - ax) * (1 - ay) + b[k] * ax * (1 - ay) + cc[k] * (1 - ax) * ay + d[k] * ax * ay;
      float al = px[3] / 255.f;
      if (al <= 0) continue;
      uint8_t *o = out + (size_t)y * out_stride + (size_t)x * 4;
      for (int k = 0; k < 3; k++) o[k] = (uint8_t)(px[k] * al + o[k] * (1 - al) + 0.5f);  // straight alpha
      o[3] = (uint8_t)(px[3] + o[3] * (1 - al) + 0.5f);
    }
}

// The pinhole camera that IS the panel model (heatlayer's yaw/pitch/roll/fov/sy/dx/dy): tests check that the
// camera path reproduces the panel stereo with it. thermal_project uses R = Ry(-yaw) Rx(-pitch) Rz(roll) in OpenVR
// axes, tangent scale T = 2 tan(fov/2): u = (a/T + 1/2) W - 1/2, v = H/2 - 1/2 - b W / (T sy) with b up, so
// fx = W / T, fy = fx / sy, cx = W/2 - 1/2, cy = H/2 - 1/2, and OpenCV's axes are OpenVR's with y and z flipped.
inline Cam pinhole_of(const tstereo::Calib &k) {
  Cam c;
  c.kb4 = false;
  c.w = k.pic_w; c.h = k.pic_h;
  float T = 2 * tanf(k.fov * 3.14159265358979f / 360.f);
  c.fx = k.pic_w / T;
  c.fy = c.fx / k.sy;
  c.cx = k.pic_w / 2.f - 0.5f;
  c.cy = k.pic_h / 2.f - 0.5f;
  M34 R = tstereo::ypr(-k.yaw, -k.pitch, k.roll);
  for (int r = 0; r < 3; r++) {
    c.head_from_cam.m[r][0] = R.m[r][0];
    c.head_from_cam.m[r][1] = -R.m[r][1];
    c.head_from_cam.m[r][2] = -R.m[r][2];
  }
  c.head_from_cam.m[0][3] = k.dx; c.head_from_cam.m[1][3] = k.dy; c.head_from_cam.m[2][3] = 0;
  return c;
}

}  // namespace tcam
