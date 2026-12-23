// SPDX-License-Identifier: MIT
// thermal-stereo.h — each eye its own thermal picture, warped by a depth mesh (heatlayer-overlay --stereo).
//
// No OpenVR, GL or OS here: plain C++ so it compiles and is tested anywhere (tests/stereo_check.cpp checks it
// against a reference implementation). Head frame throughout: x right, y up, -z ahead,
// metres. Steps, per eye:
//   1. project every mesh vertex through the eye onto the panel plane (t = plane distance / vertex distance;
//      t > 1 = nearer than the panel) and rasterise the triangles, keeping the NEAREST surface (largest t);
//   2. a texel's surface point is eye + (plane point - eye) / t;
//   3. that point goes into the thermal camera (the calibration: R = Ry(-yaw) Rx(-pitch) Rz(roll), the camera at
//      (dx, dy, 0), tangent scale 2 tan(fov/2), vertical x pic_h/pic_w x sy) and the picture is sampled there.
// A texel with no surface shows the mono picture's own texel (today's behaviour); one whose surface falls outside
// the thermal view is transparent. Rows below the picture (the number strip) are copied unchanged.
// render_eye_with takes any projector for step 3: the camera model (thermal-camera.h) uses it with a far plane for
// texels with no surface.
#pragma once
#include <cmath>
#include <cstdint>
#include <cstring>
#include <vector>

namespace tstereo {

struct V3 {
  float x = 0, y = 0, z = 0;
};
inline V3 v3(float x, float y, float z) { V3 r; r.x = x; r.y = y; r.z = z; return r; }
inline V3 operator+(V3 a, V3 b) { return v3(a.x + b.x, a.y + b.y, a.z + b.z); }
inline V3 operator-(V3 a, V3 b) { return v3(a.x - b.x, a.y - b.y, a.z - b.z); }
inline V3 operator*(V3 a, float s) { return v3(a.x * s, a.y * s, a.z * s); }
inline float dot(V3 a, V3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }

// A rotation + translation, row-major 3x4 (the layout of OpenVR's HmdMatrix34_t).
struct M34 {
  float m[3][4] = {{1, 0, 0, 0}, {0, 1, 0, 0}, {0, 0, 1, 0}};
  V3 col(int c) const { return v3(m[0][c], m[1][c], m[2][c]); }
  V3 apply(V3 p) const {
    return v3(m[0][0] * p.x + m[0][1] * p.y + m[0][2] * p.z + m[0][3],
              m[1][0] * p.x + m[1][1] * p.y + m[1][2] * p.z + m[1][3],
              m[2][0] * p.x + m[2][1] * p.y + m[2][2] * p.z + m[2][3]);
  }
  M34 inverse_rigid() const {  // R^T, -R^T t
    M34 o;
    for (int r = 0; r < 3; r++)
      for (int c = 0; c < 3; c++) o.m[r][c] = m[c][r];
    for (int r = 0; r < 3; r++) o.m[r][3] = -(o.m[r][0] * m[0][3] + o.m[r][1] * m[1][3] + o.m[r][2] * m[2][3]);
    return o;
  }
};

// R = Ry(yaw) * Rx(pitch) * Rz(roll), degrees, translation (x, y, z): heatlayer-overlay's to_mat, the overlay pose.
inline M34 ypr(float yaw, float pitch, float roll, float x = 0, float y = 0, float z = 0) {
  const float d = 3.14159265358979f / 180.f;
  float cy = cosf(yaw * d), sy = sinf(yaw * d), cp = cosf(pitch * d), sp = sinf(pitch * d);
  float cr = cosf(roll * d), sr = sinf(roll * d);
  M34 o;
  o.m[0][0] = cy * cr + sy * sp * sr;  o.m[0][1] = -cy * sr + sy * sp * cr; o.m[0][2] = sy * cp;
  o.m[1][0] = cp * sr;                 o.m[1][1] = cp * cr;                 o.m[1][2] = -sp;
  o.m[2][0] = -sy * cr + cy * sp * sr; o.m[2][1] = sy * sr + cy * sp * cr;  o.m[2][2] = cy * cp;
  o.m[0][3] = x; o.m[1][3] = y; o.m[2][3] = z;
  return o;
}

// The thermal camera, as heatlayer's settings give it (the sidecar F.rgba.view).
struct Calib {
  float yaw = 0, pitch = 0, roll = 0, fov = 56, sy = 1, dx = 0, dy = 0;
  int pic_w = 256, pic_h = 192;  // the picture's size inside the texture (rows below it: the number strip)
};

// Displayed thermal pixel (u, v) of a head-frame point; false when behind the camera.
inline bool thermal_project(const Calib &c, V3 P, float &u, float &v) {
  M34 R = ypr(-c.yaw, -c.pitch, c.roll);  // thermalalign.rot: Ry(-yaw) Rx(-pitch) Rz(roll)
  V3 d = P - v3(c.dx, c.dy, 0);
  V3 q = v3(dot(R.col(0), d), dot(R.col(1), d), dot(R.col(2), d));  // R^T d
  float z = -q.z;
  if (z <= 1e-3f) return false;
  float T = 2 * tanf(c.fov * 3.14159265358979f / 360.f);
  float a = q.x / z, b = q.y / z;
  u = (a / T + 0.5f) * c.pic_w - 0.5f;
  v = (0.5f - b / (T * (float)c.pic_h / c.pic_w * c.sy)) * c.pic_h - 0.5f;
  return true;
}

// The panel: the overlay's own placement (pose relative to the head), its width and its texture's shape.
struct Panel {
  V3 C, R, U, F;  // centre, unit right, unit up, unit away-from-viewer
  float w = 1, h = 1;
};
inline Panel panel_from_pose(const M34 &head_from_overlay, float width, float aspect, int tex_w, int tex_h) {
  Panel p;
  p.C = head_from_overlay.col(3);
  p.R = head_from_overlay.col(0);
  p.U = head_from_overlay.col(1);
  p.F = head_from_overlay.col(2) * -1.f;  // an overlay faces +z (toward the viewer)
  p.w = width;
  p.h = width * (float)tex_h / tex_w / (aspect > 0 ? aspect : 1.f);  // texel aspect = texel width / height
  return p;
}

struct RGBA {
  int w = 0, h = 0;
  const uint8_t *px = nullptr;  // w*h*4, rows top-down
};

// Scratch buffers kept between frames (no allocation per frame once sized).
struct Work {
  std::vector<float> px, py, pt;
  std::vector<uint8_t> pv;
  std::vector<float> best;
  std::vector<float> near;  // the occluders' t per texel (-inf: none), kept apart from the mesh's for the warm gate
};

// ---------------------------------------------------------------- occluders: things nearer than the room mesh
// The RoomView mesh is the static room: a hand held up takes the wall's depth behind it, and the baseline between the
// thermal camera and each eye turns that into an offset. Occluders are capsules (a segment and a radius, head frame at
// the picture's capture time: thermal-hands.h makes them from tracked hands) that each eye's ray is tested against;
// where one is hit nearer than the mesh, that texel's surface point is on it.
struct Capsule {
  V3 a, b;
  float r = 0.01f;
};

struct Occluders {
  const Capsule *caps = nullptr;
  int n = 0;
  // the warm gate: > 0 = a texel takes an occluder's depth only where the picture there is at least this bright
  // (max of R, G, B, 0-255; heatlayer's palettes run dark = cold to bright = hot). 0 = off.
  float warm_min = 0;
  // the camera's own view of the occluders (thands::Shadow): per picture pixel (pic_w x pic_h, row-major), the distance
  // from the camera's centre `cam_o` to the nearest occluder along that pixel's ray (+inf: none). A mesh point the
  // camera cannot see (an occluder is in front of it from the camera) has no heat of its own in the picture: the
  // picture there is the occluder's, so it is left transparent instead of painting the occluder's heat a second time
  // (the "ghost" beside a hand). nullptr: no such test.
  const float *cam_dist = nullptr;
  V3 cam_o;
  mutable long used = 0, hidden = 0;  // texels that took an occluder's depth / were hidden from the camera
};

// Distance along the unit ray o + s d to the capsule's surface (the near side); < 0 = missed. (The ray-capsule
// intersection in Inigo Quilez's form, MIT: iquilezles.org/articles/intersectors.)
inline float ray_capsule(V3 o, V3 d, const Capsule &c) {
  V3 ba = c.b - c.a, oa = o - c.a;
  float baba = dot(ba, ba), bard = dot(ba, d), baoa = dot(ba, oa), rdoa = dot(d, oa), oaoa = dot(oa, oa);
  float a = baba - bard * bard, b = baba * rdoa - baoa * bard, cc = baba * oaoa - baoa * baoa - c.r * c.r * baba;
  float h = b * b - a * cc;
  if (h >= 0 && a > 1e-12f) {
    float s = (-b - sqrtf(h)) / a, y = baoa + s * bard;
    if (y > 0 && y < baba) return s;  // the body
    V3 oc = y <= 0 ? oa : o - c.b;    // a cap
    float bb = dot(d, oc), c2 = dot(oc, oc) - c.r * c.r, h2 = bb * bb - c2;
    if (h2 > 0) return -bb - sqrtf(h2);
    return -1;
  }
  // parallel to the axis (or a degenerate segment): the end spheres
  float best = -1;
  for (int k = 0; k < 2; k++) {
    V3 oc = o - (k ? c.b : c.a);
    float bb = dot(d, oc), c2 = dot(oc, oc) - c.r * c.r, h2 = bb * bb - c2;
    if (h2 > 0) {
      float s = -bb - sqrtf(h2);
      if (s > 0 && (best < 0 || s < best)) best = s;
    }
  }
  return best;
}

// Each occluder's footprint on the panel from `eye` (a bounding box from its ends' projections, widened by the
// radius at the nearer end), and the ray test for each texel in it; wk.near[texel] = the largest t (nearest) hit.
inline void rasterise_occluders(const Occluders &oc, const Panel &pn, V3 eye, int tw, int th, int ph, float hdist,
                                Work &wk) {
  wk.near.assign((size_t)tw * th, -INFINITY);
  for (int k = 0; k < oc.n; k++) {
    const Capsule &c = oc.caps[k];
    float da = dot(pn.F, c.a - eye), db = dot(pn.F, c.b - eye);
    if (!(da > 0.02f) || !(db > 0.02f)) continue;  // behind the eye or touching it: not something seen through
    float x[2], y[2];
    for (int e = 0; e < 2; e++) {
      V3 q = e ? c.b : c.a;
      float den = e ? db : da;
      V3 p = eye + (q - eye) * (hdist / den) - pn.C;
      x[e] = (dot(pn.R, p) / pn.w + 0.5f) * tw;
      y[e] = (0.5f - dot(pn.U, p) / pn.h) * th;
    }
    float dmin = fminf(da, db) - c.r;
    if (dmin < 0.02f) dmin = 0.02f;
    float rx = c.r * hdist / dmin / pn.w * tw + 1, ry = c.r * hdist / dmin / pn.h * th + 1;
    if (!std::isfinite(x[0] + x[1] + y[0] + y[1] + rx + ry)) continue;
    int bx0 = (int)floorf(fminf(x[0], x[1]) - rx), bx1 = (int)ceilf(fmaxf(x[0], x[1]) + rx);
    int by0 = (int)floorf(fminf(y[0], y[1]) - ry), by1 = (int)ceilf(fmaxf(y[0], y[1]) + ry);
    if (bx1 < 0 || by1 < 0 || bx0 >= tw || by0 >= ph) continue;
    if (bx0 < 0) bx0 = 0;
    if (by0 < 0) by0 = 0;
    if (bx1 > tw - 1) bx1 = tw - 1;
    if (by1 > ph - 1) by1 = ph - 1;
    for (int yy = by0; yy <= by1; yy++)
      for (int xx = bx0; xx <= bx1; xx++) {
        V3 pl = pn.C + pn.R * (((xx + 0.5f) / tw - 0.5f) * pn.w) + pn.U * ((0.5f - (yy + 0.5f) / th) * pn.h);
        V3 d = pl - eye;
        float len = sqrtf(dot(d, d));
        float s = ray_capsule(eye, d * (1.f / len), c);
        if (!(s > 0.02f)) continue;
        float t = len / s;  // t = plane distance / surface distance, along this ray
        float &bt = wk.near[(size_t)yy * tw + xx];
        if (t > bt) bt = t;
      }
  }
}

static inline void sample_bilinear(const RGBA &img, int pic_h, float u, float v, uint8_t *out) {
  if (u < 0) u = 0;
  if (v < 0) v = 0;
  if (u > img.w - 1.001f) u = img.w - 1.001f;
  if (v > pic_h - 1.001f) v = pic_h - 1.001f;
  int x0 = (int)u, y0 = (int)v;
  float fx = u - x0, fy = v - y0;
  const uint8_t *a = img.px + ((size_t)y0 * img.w + x0) * 4, *b = a + 4, *c = a + (size_t)img.w * 4, *d = c + 4;
  for (int k = 0; k < 4; k++) {
    float s = a[k] * (1 - fx) * (1 - fy) + b[k] * fx * (1 - fy) + c[k] * (1 - fx) * fy + d[k] * fx * fy;
    out[k] = (uint8_t)(s + 0.5f);
  }
}

// One eye's half, the camera given as a projector: proj(head-frame point, u, v) -> false when behind it; (u, v) in
// the picture's pixels (pic_w x pic_h, the top rows of img). out is img.w x img.h x 4 bytes, at row stride out_stride.
// verts: head-frame mesh vertices (nv), idx: triangle indices (ni, multiple of 3).
// far_dist <= 0 (the panel model): a texel with no surface keeps the mono texel, and nv == 0 is the mono picture.
// far_dist > 0 (the camera model): a texel with no surface is taken to be on a plane far_dist m out from the eye
// (parallel to the canvas), so every texel of the picture rows is re-sampled, mesh or not.
// Returns the number of texels that found a surface.
template <class Proj>
inline long render_eye_with(const RGBA &img, const Proj &proj, int pic_w, int pic_h, const Panel &pn, V3 eye,
                            const V3 *verts, uint32_t nv, const uint32_t *idx, uint32_t ni, uint8_t *out,
                            size_t out_stride, Work &wk, float far_dist = 0, const Occluders *occ = nullptr) {
  const int tw = img.w, th = img.h;
  for (int y = 0; y < th; y++) memcpy(out + (size_t)y * out_stride, img.px + (size_t)y * tw * 4, (size_t)tw * 4);
  if (ni < 3) nv = 0;
  if (nv == 0 && !(far_dist > 0)) return 0;
  wk.px.resize(nv); wk.py.resize(nv); wk.pt.resize(nv); wk.pv.resize(nv);
  wk.best.assign((size_t)tw * th, -INFINITY);
  float hdist = dot(pn.F, pn.C - eye);
  if (hdist <= 0.02f) return 0;
  const float far_t = far_dist > 0 ? hdist / far_dist : 0;
  for (uint32_t i = 0; i < nv; i++) {
    V3 d = verts[i] - eye;
    float den = dot(pn.F, d);
    if (!(den > 1e-3f) || !std::isfinite(den)) { wk.pv[i] = 0; continue; }  // behind the eye, or not a point (NaN)
    float t = hdist / den;
    V3 p = eye + d * t - pn.C;
    wk.px[i] = (dot(pn.R, p) / pn.w + 0.5f) * tw;
    wk.py[i] = (0.5f - dot(pn.U, p) / pn.h) * th;
    wk.pt[i] = t;
    // a point that lands absurdly far off the picture (or is not a number) is dropped, so the pixel loops below only
    // ever see coordinates that fit an int
    wk.pv[i] = std::fabs(wk.px[i]) < 1e7f && std::fabs(wk.py[i]) < 1e7f && std::isfinite(t);
  }
  for (uint32_t k = 0; k + 2 < ni; k += 3) {
    uint32_t a = idx[k], b = idx[k + 1], c = idx[k + 2];
    if (a >= nv || b >= nv || c >= nv || !wk.pv[a] || !wk.pv[b] || !wk.pv[c]) continue;
    float x0 = wk.px[a], y0 = wk.py[a], x1 = wk.px[b], y1 = wk.py[b], x2 = wk.px[c], y2 = wk.py[c];
    int bx0 = (int)floorf(fminf(x0, fminf(x1, x2))), bx1 = (int)ceilf(fmaxf(x0, fmaxf(x1, x2)));
    int by0 = (int)floorf(fminf(y0, fminf(y1, y2))), by1 = (int)ceilf(fmaxf(y0, fmaxf(y1, y2)));
    if (bx1 < 0 || by1 < 0 || bx0 >= tw || by0 >= th) continue;
    if (bx1 - bx0 > tw || by1 - by0 > th) continue;  // a sliver stretched across the view (grazing): skip
    if (bx0 < 0) bx0 = 0;
    if (by0 < 0) by0 = 0;
    if (bx1 > tw - 1) bx1 = tw - 1;
    if (by1 > th - 1) by1 = th - 1;
    float area = (x1 - x0) * (y2 - y0) - (x2 - x0) * (y1 - y0);
    if (fabsf(area) < 1e-9f) continue;
    float ia = 1 / area;
    for (int y = by0; y <= by1; y++)
      for (int x = bx0; x <= bx1; x++) {
        float gx = x + 0.5f, gy = y + 0.5f;
        float w0 = ((x1 - gx) * (y2 - gy) - (x2 - gx) * (y1 - gy)) * ia;
        float w1 = ((x2 - gx) * (y0 - gy) - (x0 - gx) * (y2 - gy)) * ia;
        float w2 = 1 - w0 - w1;
        if (w0 < 0 || w1 < 0 || w2 < 0) continue;
        float t = w0 * wk.pt[a] + w1 * wk.pt[b] + w2 * wk.pt[c];
        float &bt = wk.best[(size_t)y * tw + x];
        if (t > bt) bt = t;
      }
  }
  long hits = 0;
  const int ph = pic_h < th ? pic_h : th;
  const bool occl = occ && occ->n > 0 && occ->caps;
  if (occl) rasterise_occluders(*occ, pn, eye, tw, th, ph, hdist, wk);
  long used = 0, hidden = 0;
  for (int y = 0; y < ph; y++)
    for (int x = 0; x < tw; x++) {
      float t = wk.best[(size_t)y * tw + x];
      bool hit = t > 0 && !std::isinf(t);
      if (!hit) {
        if (!(far_t > 0)) continue;  // no surface: the mono texel stays (panel model)
        t = far_t;                   // no surface: the far plane (camera model)
      }
      V3 pl = pn.C + pn.R * (((x + 0.5f) / tw - 0.5f) * pn.w) + pn.U * ((0.5f - (y + 0.5f) / th) * pn.h);
      uint8_t *o = out + (size_t)y * out_stride + (size_t)x * 4;
      float u, v;
      if (occl) {  // an occluder nearer than the mesh (or the far plane): its surface point, if the gate lets it
        float tn = wk.near[(size_t)y * tw + x];
        if (tn > t) {
          V3 Pn = eye + (pl - eye) * (1.f / tn);
          if (proj(Pn, u, v) && u >= -0.5f && u <= pic_w - 0.5f && v >= -0.5f && v <= ph - 0.5f) {
            uint8_t s[4];
            sample_bilinear(img, ph, u, v, s);
            float lum = s[0] > s[1] ? (s[0] > s[2] ? s[0] : s[2]) : (s[1] > s[2] ? s[1] : s[2]);
            if (!(occ->warm_min > 0) || lum >= occ->warm_min) {
              memcpy(o, s, 4);
              hits++;
              used++;
              continue;
            }
          }
        }
      }
      V3 P = eye + (pl - eye) * (1.f / t);
      hits += hit;
      if (!proj(P, u, v) || u < -0.5f || u > pic_w - 0.5f || v < -0.5f || v > ph - 0.5f) {
        o[0] = o[1] = o[2] = o[3] = 0;  // outside the thermal view: nothing
        continue;
      }
      if (occl && occ->cam_dist) {  // hidden from the camera by an occluder: the picture has no heat for it
        int ui = (int)(u + 0.5f), vi = (int)(v + 0.5f);
        ui = ui < 0 ? 0 : ui > pic_w - 1 ? pic_w - 1 : ui;
        vi = vi < 0 ? 0 : vi > ph - 1 ? ph - 1 : vi;
        V3 dc = P - occ->cam_o;
        if (occ->cam_dist[(size_t)vi * pic_w + ui] < sqrtf(dot(dc, dc)) - 0.03f) {
          o[0] = o[1] = o[2] = o[3] = 0;
          hidden++;
          continue;
        }
      }
      sample_bilinear(img, ph, u, v, o);
    }
  if (occl) occ->used += used, occ->hidden += hidden;
  return hits;
}

// The panel model (heatlayer's yaw/pitch/fov... calibration): as before.
inline long render_eye(const RGBA &img, const Calib &cal, const Panel &pn, V3 eye, const V3 *verts, uint32_t nv,
                       const uint32_t *idx, uint32_t ni, uint8_t *out, size_t out_stride, Work &wk) {
  auto proj = [&cal](V3 P, float &u, float &v) { return thermal_project(cal, P, u, v); };
  return render_eye_with(img, proj, cal.pic_w, cal.pic_h, pn, eye, verts, nv, idx, ni, out, out_stride, wk);
}

}  // namespace tstereo
