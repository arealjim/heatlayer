# SPDX-License-Identifier: MIT
"""p2thermal — the InfiRay P2 / P2 Pro frame, decoded without numpy (the headset has none), plus the recording format
and the false-colour panel texture. Pure: no USB here (that is lib/uvclite.py), so all of it runs on recordings.

The frame (UVC YUY2, 256 x 384 at 25 fps; checked on a real camera and against prior art — ks00x/p2pro-live,
LeoDJ/P2Pro-Viewer, stanelie/p2-viewer, the EEVblog P2 Pro thread):
  rows   0-191  the camera's own picture, YUYV 4:2:2 — its Y bytes are an 8-bit image the camera has already
                contrast-stretched, so a 256-entry palette on Y is the false colour at no per-pixel Python cost
  rows 192-383  the same scene as u16 little-endian kelvin * 64:  C = raw / 64 - 273.15  (1 count = 1/64 K)
The absolute reading is the camera's, uncalibrated (prior art adds a user offset against a known reference).

Recording (.p2rec): b"P2REC1\\n" then per frame b"FR" + <u32 len> + <f64 unix time> + the frame bytes. A raw stream
on stdout is the same thing, so `ssh <headset> heatlayer grab --raw > x.p2rec` records without a file on the headset.
"""
import array
import ctypes
import struct
import sys
import zlib

import thermalnative

W, H = 256, 192
PIC = W * H * 2                      # the YUYV half
FRAME = PIC * 2
MAGIC = b"P2REC1\n"
FR = struct.Struct("<2sId")


def kelvin64_to_c(v):
    return v / 64.0 - 273.15


class Frame:
    """One P2 frame. .luma = W*H bytes (the camera's picture), .raw = array('H') of W*H, row-major."""
    __slots__ = ("t", "luma", "raw", "_st")

    def __init__(self, data, t=0.0):
        if len(data) != FRAME:
            raise ValueError(f"P2 frame is {FRAME} bytes, got {len(data)}")
        self.t, self._st = t, None
        self.luma = bytes(data[0:PIC:2])
        self.raw = array.array("H")
        self.raw.frombytes(bytes(data[PIC:]))
        if sys.byteorder != "little":
            self.raw.byteswap()

    def temp_at(self, x, y):
        return kelvin64_to_c(self.raw[y * W + x])

    def stats(self):
        """min / max / centre in C, with where min and max sit (x, y). Computed once per frame (texture() and the
        panel loop both ask: a second pass cost ~1.3 ms a frame), the scan in Rust when
        native/ is built. Callers must not mutate the dict."""
        if self._st is None:
            self._st = self._stats()
        return self._st

    def _stats(self):
        r = self.raw
        L = thermalnative.lib()
        if L is not None and len(r):
            o = (ctypes.c_int64 * 4)()
            L.p2_minmax(r.buffer_info()[0], len(r), o)
            lo, hi, ilo, ihi = o
        else:
            lo, hi = min(r), max(r)
            ilo, ihi = r.index(lo), r.index(hi)
        return dict(min=round(kelvin64_to_c(lo), 2), max=round(kelvin64_to_c(hi), 2),
                    centre=round(self.temp_at(W // 2, H // 2), 2),
                    min_xy=(ilo % W, ilo // W), max_xy=(ihi % W, ihi // W))


# ---- recordings
def write_header(fh):
    fh.write(MAGIC)


def write_frame(fh, data, t):
    fh.write(FR.pack(b"FR", len(data), t))
    fh.write(data)


def read_rec(fh):
    """Yield (t, frame bytes) from a .p2rec stream; stops quietly at a cut-off tail."""
    if fh.read(len(MAGIC)) != MAGIC:
        raise ValueError("not a .p2rec stream")
    while True:
        hd = fh.read(FR.size)
        if len(hd) < FR.size:
            return
        tag, n, t = FR.unpack(hd)
        if tag != b"FR":
            raise ValueError("bad frame tag in .p2rec")
        data = fh.read(n)
        if len(data) < n:
            return
        yield t, data


# ---- false colour
def _ramp(stops):
    out = []
    for i in range(256):
        x = i / 255.0
        for (a, ca), (b, cb) in zip(stops, stops[1:]):
            if a <= x <= b:
                f = (x - a) / (b - a) if b > a else 0
                out.append(tuple(round(ca[k] + (cb[k] - ca[k]) * f) for k in range(3)))
                break
    return out


PALETTES = {
    "iron": _ramp([(0, (0, 0, 0)), (0.2, (40, 0, 110)), (0.4, (150, 0, 140)), (0.6, (230, 70, 20)),
                   (0.8, (255, 170, 0)), (1, (255, 255, 230))]),
    "rainbow": _ramp([(0, (0, 0, 140)), (0.25, (0, 120, 255)), (0.5, (0, 220, 80)), (0.75, (255, 220, 0)),
                      (1, (255, 30, 0))]),
    "grey": _ramp([(0, (0, 0, 0)), (1, (255, 255, 255))]),
}


def _tables(pal):
    p = PALETTES[pal]
    return tuple(bytes(c[k] for c in p) for k in range(3))


# 3x5 digits and the few letters the read needs, one string of 5 rows per glyph ('#' = lit)
FONT = {
    "0": "###|#.#|#.#|#.#|###", "1": ".#.|##.|.#.|.#.|###", "2": "###|..#|###|#..|###", "3": "###|..#|.##|..#|###",
    "4": "#.#|#.#|###|..#|..#", "5": "###|#..|###|..#|###", "6": "###|#..|###|#.#|###", "7": "###|..#|..#|.#.|.#.",
    "8": "###|#.#|###|#.#|###", "9": "###|#.#|###|..#|###", ".": "...|...|...|...|.#.", "-": "...|...|###|...|...",
    " ": "...|...|...|...|...", "L": "#..|#..|#..|#..|###", "O": "###|#.#|#.#|#.#|###", "H": "#.#|#.#|###|#.#|#.#",
    "I": "###|.#.|.#.|.#.|###", "C": "###|#..|#..|#..|###", "+": "...|.#.|###|.#.|...", "?": "###|..#|.##|...|.#.",
    # the rest of the alphabet, for status notes in the strip
    "A": ".#.|#.#|###|#.#|#.#", "B": "##.|#.#|##.|#.#|##.", "D": "##.|#.#|#.#|#.#|##.", "E": "###|#..|##.|#..|###",
    "F": "###|#..|##.|#..|#..", "G": "###|#..|#.#|#.#|###", "J": "..#|..#|..#|#.#|###", "K": "#.#|#.#|##.|#.#|#.#",
    "M": "#.#|###|###|#.#|#.#", "N": "##.|#.#|#.#|#.#|#.#", "P": "###|#.#|###|#..|#..", "Q": "###|#.#|#.#|###|..#",
    "R": "##.|#.#|##.|#.#|#.#", "S": "###|#..|###|..#|###", "T": "###|.#.|.#.|.#.|.#.", "U": "#.#|#.#|#.#|#.#|###",
    "V": "#.#|#.#|#.#|#.#|.#.", "W": "#.#|#.#|###|###|#.#", "X": "#.#|#.#|.#.|#.#|#.#", "Y": "#.#|#.#|.#.|.#.|.#.",
    "Z": "###|..#|.#.|#..|###", "/": "..#|..#|.#.|#..|#..", ":": "...|.#.|...|.#.|...", "!": ".#.|.#.|.#.|...|.#.",
}


def draw_text(buf, bw, x0, y0, text, scale, rgb):
    """Draw text into an RGBA bytearray of width bw (clipped at the right edge)."""
    px = bytes((*rgb, 255))
    x = x0
    for ch in text:
        g = FONT.get(ch, FONT["?"]).split("|")
        for gy, row in enumerate(g):
            for gx, c in enumerate(row):
                if c != "#":
                    continue
                for sy in range(scale):
                    yy = y0 + gy * scale + sy
                    o = (yy * bw + x + gx * scale) * 4
                    for sx in range(scale):
                        if x + gx * scale + sx < bw:
                            buf[o + sx * 4:o + sx * 4 + 4] = px
        x += 4 * scale


def _mark(buf, bw, bh, x, y, rgb):
    """A small open cross at (x, y)."""
    px = bytes((*rgb, 255))
    for d in (-4, -3, -2, 2, 3, 4):
        for xx, yy in ((x + d, y), (x, y + d)):
            if 0 <= xx < bw and 0 <= yy < bh:
                o = (yy * bw + xx) * 4
                buf[o:o + 4] = px


STRIP = 22                                   # rows under the picture for the read


def orient(f, flip):
    """flip: '' | 'h' | 'v' | 'hv' (hv = 180 deg). Returns (luma bytes, map (x,y) -> displayed (x,y))."""
    rows = [f.luma[y * W:(y + 1) * W] for y in range(H)]
    if "h" in flip:
        rows = [r[::-1] for r in rows]
    if "v" in flip:
        rows.reverse()

    def at(x, y):
        return (W - 1 - x if "h" in flip else x, H - 1 - y if "v" in flip else y)
    return b"".join(rows), at


def _marked(buf, s, at, markers):
    """The white cross on the hottest pixel, cyan on the coldest, a green tick at the centre."""
    if markers:
        _mark(buf, W, H, *at(*s["max_xy"]), (255, 255, 255))
        _mark(buf, W, H, *at(*s["min_xy"]), (0, 230, 255))
        cx, cy = W // 2, H // 2
        for d in (-2, -1, 1, 2):
            for xx, yy in ((cx + d, cy), (cx, cy + d)):
                buf[(yy * W + xx) * 4:(yy * W + xx) * 4 + 4] = b"\x80\xff\x80\xff"
    return buf


def texture(f, pal="iron", flip="", markers=True, readout=True, note=None):
    """Frame -> (w, h, RGBA bytes): the palette on the camera's picture, a hot (white) and cold (cyan) cross, and a
    strip under it: '21.8  34.6  27.0' in the crosses' colours = min, max, centre pixel (degrees C).
    markers=False leaves out the crosses and the centre tick; readout=False leaves the strip fully transparent
    (the texture keeps its size, so the panel's placement does not move when the numbers are switched off)."""
    luma, at = orient(f, flip)
    rt, gt, bt = _tables(pal)
    th = H + STRIP
    buf = bytearray(W * th * 4)
    n = W * H
    buf[0:n * 4:4] = luma.translate(rt)
    buf[1:n * 4:4] = luma.translate(gt)
    buf[2:n * 4:4] = luma.translate(bt)
    buf[3:n * 4:4] = b"\xff" * n
    s = f.stats()
    if note:                                         # a status note (a calibration talking to the wearer) in yellow
        buf[n * 4 + 3::4] = b"\xff" * (W * STRIP)
        _marked(buf, s, at, markers)
        draw_text(buf, W, 3, H + (STRIP - 10) // 2, note.upper()[:31], 2, (255, 220, 0))
        return W, th, bytes(buf)
    if not readout:                                  # the strip stays, fully transparent (zeroed RGBA)
        return W, th, bytes(_marked(buf, s, at, markers))
    buf[n * 4 + 3::4] = b"\xff" * (W * STRIP)          # the strip: opaque black
    _marked(buf, s, at, markers)
    y0 = H + (STRIP - 15) // 2
    draw_text(buf, W, 4, y0, f"{s['min']:.1f}", 3, (0, 230, 255))           # colour says which: cold cross,
    draw_text(buf, W, 92, y0, f"{s['max']:.1f}", 3, (255, 255, 255))        # hot cross, centre tick; 6 glyphs
    draw_text(buf, W, 180, y0, f"{s['centre']:.1f}", 3, (128, 255, 128))    # (-10.5, 100.5) fit 88 px each
    return W, th, bytes(buf)


def flrgba(w, h, rgba):
    """The FLRGBA01 file heatlayer-overlay reads."""
    return b"FLRGBA01" + struct.pack("<II", w, h) + rgba


def png(w, h, rgba):
    """A minimal PNG (RGBA 8-bit), no PIL."""
    def chunk(t, d):
        return struct.pack(">I", len(d)) + t + d + struct.pack(">I", zlib.crc32(t + d) & 0xFFFFFFFF)
    raw = b"".join(b"\x00" + rgba[y * w * 4:(y + 1) * w * 4] for y in range(h))
    return (b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", struct.pack(">IIBBBBB", w, h, 8, 6, 0, 0, 0))
            + chunk(b"IDAT", zlib.compress(raw, 6)) + chunk(b"IEND", b""))
