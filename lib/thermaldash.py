# SPDX-License-Identifier: MIT
"""thermaldash: draws the heatlayer page in the SteamVR dashboard, and its icon.

The page is one row of buttons, so a click only needs its x to say which button it hit. Each button shows its
name and its state; lit buttons are orange, unlit ones grey. Pictures are FLRGBA01 files (see heatlayer-overlay.cpp),
drawn with a built-in 5x7 font so nothing needs an image library.
"""
import struct

BW, BH, GAP = 300, 260, 12          # one button, in pixels
ON, OFF, INK, DIM, BG = (235, 120, 40), (70, 70, 78), (255, 255, 255), (190, 190, 200), (24, 24, 30)

# 5x7 glyphs, rows top-down, '#' = lit
GLYPHS = {
    "A": ".###.|#...#|#...#|#####|#...#|#...#|#...#", "B": "####.|#...#|#...#|####.|#...#|#...#|####.",
    "C": ".####|#....|#....|#....|#....|#....|.####", "D": "####.|#...#|#...#|#...#|#...#|#...#|####.",
    "E": "#####|#....|#....|####.|#....|#....|#####", "F": "#####|#....|#....|####.|#....|#....|#....",
    "G": ".####|#....|#....|#.###|#...#|#...#|.###.", "H": "#...#|#...#|#...#|#####|#...#|#...#|#...#",
    "I": "#####|..#..|..#..|..#..|..#..|..#..|#####", "K": "#...#|#..#.|#.#..|##...|#.#..|#..#.|#...#",
    "L": "#....|#....|#....|#....|#....|#....|#####", "M": "#...#|##.##|#.#.#|#.#.#|#...#|#...#|#...#",
    "N": "#...#|##..#|#.#.#|#..##|#...#|#...#|#...#", "O": ".###.|#...#|#...#|#...#|#...#|#...#|.###.",
    "P": "####.|#...#|#...#|####.|#....|#....|#....", "R": "####.|#...#|#...#|####.|#.#..|#..#.|#...#",
    "S": ".####|#....|#....|.###.|....#|....#|####.", "T": "#####|..#..|..#..|..#..|..#..|..#..|..#..",
    "U": "#...#|#...#|#...#|#...#|#...#|#...#|.###.", "V": "#...#|#...#|#...#|#...#|#...#|.#.#.|..#..",
    "W": "#...#|#...#|#...#|#.#.#|#.#.#|##.##|#...#", "X": "#...#|#...#|.#.#.|..#..|.#.#.|#...#|#...#",
    "Y": "#...#|#...#|.#.#.|..#..|..#..|..#..|..#..", "0": ".###.|#...#|#..##|#.#.#|##..#|#...#|.###.",
    "1": "..#..|.##..|..#..|..#..|..#..|..#..|.###.", "2": ".###.|#...#|....#|...#.|..#..|.#...|#####",
    "3": "####.|....#|....#|.###.|....#|....#|####.", "4": "#...#|#...#|#...#|#####|....#|....#|....#",
    "5": "#####|#....|####.|....#|....#|#...#|.###.", "6": ".###.|#....|#....|####.|#...#|#...#|.###.",
    "7": "#####|....#|...#.|..#..|..#..|..#..|..#..", "8": ".###.|#...#|#...#|.###.|#...#|#...#|.###.",
    "9": ".###.|#...#|#...#|.####|....#|....#|.###.", ".": ".....|.....|.....|.....|.....|.....|..#..",
    "-": ".....|.....|.....|#####|.....|.....|.....", ":": ".....|..#..|.....|.....|.....|..#..|.....",
    " ": ".....|.....|.....|.....|.....|.....|.....",
}


def text_width(s, scale):
    return len(s) * 6 * scale - scale


def draw_text(buf, w, h, x0, y0, s, scale, rgb):
    px = bytes((*rgb, 255))
    for i, ch in enumerate(s.upper()):
        rows = GLYPHS.get(ch, GLYPHS[" "]).split("|")
        for gy, row in enumerate(rows):
            for gx, c in enumerate(row):
                if c != "#":
                    continue
                for sy in range(scale):
                    y = y0 + gy * scale + sy
                    x = x0 + (i * 6 + gx) * scale
                    if 0 <= y < h and 0 <= x and x + scale <= w:
                        o = (y * w + x) * 4
                        buf[o:o + 4 * scale] = px * scale


def fill(buf, w, x0, y0, x1, y1, rgb):
    row = bytes((*rgb, 255)) * (x1 - x0)
    for y in range(y0, y1):
        o = (y * w + x0) * 4
        buf[o:o + len(row)] = row


def flrgba(w, h, rgba):
    return b"FLRGBA01" + struct.pack("<II", w, h) + bytes(rgba)


HINT_H = 80                          # the hint line under the buttons, when there is one
BH2, NOTE_H = 200, 70                # the second row (the nudge row) and its note line
# second-row buttons whose name is drawn as a picture (the font has no arrows); the name is printed small under it
SYMBOLS = {"LEFT": "<", "RIGHT": ">", "UP": "^", "DOWN": "v", "CCW": "ccw", "CW": "cw"}


def tri(buf, w, h, pts, rgb):
    """A filled triangle, pts = 3 (x, y) in pixels."""
    (ax, ay), (bx, by), (cx, cy) = pts
    area = (bx - ax) * (cy - ay) - (cx - ax) * (by - ay)
    if abs(area) < 1e-6:
        return
    px = bytes((*rgb, 255))
    for y in range(max(0, int(min(ay, by, cy))), min(h, int(max(ay, by, cy)) + 1)):
        for x in range(max(0, int(min(ax, bx, cx))), min(w, int(max(ax, bx, cx)) + 1)):
            gx, gy = x + 0.5, y + 0.5
            w0 = ((bx - gx) * (cy - gy) - (cx - gx) * (by - gy)) / area
            w1 = ((cx - gx) * (ay - gy) - (ax - gx) * (cy - gy)) / area
            if w0 >= 0 and w1 >= 0 and w0 + w1 <= 1:
                o = (y * w + x) * 4
                buf[o:o + 4] = px


def symbol(buf, w, h, cx, cy, r, sym, rgb):
    """An arrow (< > ^ v) or a turning arrow (ccw / cw, as the wearer sees it) centred at (cx, cy), radius r."""
    import math
    if sym in "<>^v" and len(sym) == 1:
        d = {"<": (-1, 0), ">": (1, 0), "^": (0, -1), "v": (0, 1)}[sym]
        tip = (cx + d[0] * r, cy + d[1] * r)
        b1 = (cx - d[0] * r * 0.8 - d[1] * r * 0.9, cy - d[1] * r * 0.8 - d[0] * r * 0.9)
        b2 = (cx - d[0] * r * 0.8 + d[1] * r * 0.9, cy - d[1] * r * 0.8 + d[0] * r * 0.9)
        tri(buf, w, h, (tip, b1, b2), rgb)
        return
    px = bytes((*rgb, 255))
    th = max(3.0, r * 0.22)
    a0, a1 = math.radians(115), math.radians(425)          # a ring open at the top, counter-clockwise from a0
    for y in range(max(0, int(cy - r - th)), min(h, int(cy + r + th) + 1)):
        for x in range(max(0, int(cx - r - th)), min(w, int(cx + r + th) + 1)):
            dx, dy = x + 0.5 - cx, cy - (y + 0.5)            # y up
            if abs(math.hypot(dx, dy) - r * 0.75) > th / 2:
                continue
            a = math.atan2(dy, dx) % (2 * math.pi)
            if a < a0 - 1e-9:
                a += 2 * math.pi
            if a0 <= a <= a1:
                o = (y * w + x) * 4
                buf[o:o + 4] = px
    end = a1 if sym == "ccw" else a0                       # the head where the turn ends, pointing along it
    s = 1 if sym == "ccw" else -1
    ex, ey = cx + r * 0.75 * math.cos(end), cy - r * 0.75 * math.sin(end)
    tx, ty = -math.sin(end) * s, -math.cos(end) * s        # tangent, screen coordinates (y down)
    nx, ny = math.cos(end), -math.sin(end)                 # outward, screen coordinates
    hl, hw = r * 0.55, r * 0.42
    tri(buf, w, h, ((ex + tx * hl, ey + ty * hl), (ex + nx * hw, ey + ny * hw), (ex - nx * hw, ey - ny * hw)), rgb)


def _fit_text(buf, w, h, x0, y0, bw, s, scale, rgb):
    sc = scale
    while text_width(s, sc) > bw - 20 and sc > 2:
        sc -= 1
    draw_text(buf, w, h, x0 + (bw - text_width(s, sc)) // 2, y0, s, sc, rgb)


def layout(n, row2_n=0, hint=False, note=False):
    """The page's size and its buttons: (w, h, [(row, i, x0, y0, x1, y1)]). Row 0 is the top row (BW wide); row 1,
    when there is one, shares the page width among its buttons."""
    w = GAP + n * (BW + GAP)
    rects = [(0, i, GAP + i * (BW + GAP), GAP, GAP + i * (BW + GAP) + BW, GAP + BH) for i in range(n)]
    y = GAP + BH + GAP
    if row2_n:
        bw2 = (w - GAP * (row2_n + 1)) // row2_n
        rects += [(1, j, GAP + j * (bw2 + GAP), y, GAP + j * (bw2 + GAP) + bw2, y + BH2) for j in range(row2_n)]
        y += BH2 + GAP
        if note:
            y += NOTE_H
    if hint:
        y += HINT_H
    return w, y, rects


def page(buttons, hint=None, row2=None, note=None):
    """buttons: [(name, state_text, lit)] -> (w, h, rgba). Button i spans x = GAP + i*(BW+GAP) .. +BW.
    hint: a line of text at the foot (what to do next), or None. row2: a second row of buttons (the nudge row),
    names in SYMBOLS drawn as arrows; note: a line of text under it."""
    n, row2 = len(buttons), list(row2 or ())
    w, h, rects = layout(n, len(row2), bool(hint), bool(note) and bool(row2))
    buf = bytearray(bytes((*BG, 255)) * (w * h))
    for (row, i, x0, y0, x1, y1) in rects:
        name, state, lit = (buttons if row == 0 else row2)[i]
        fill(buf, w, x0, y0, x1, y1, ON if lit else OFF)
        bw = x1 - x0
        if row == 0:
            _fit_text(buf, w, h, x0, y0 + 70, bw, name, 5, INK)
            _fit_text(buf, w, h, x0, y0 + 160, bw, state, 4, INK if lit else DIM)
        elif name in SYMBOLS:
            symbol(buf, w, h, x0 + bw / 2, y0 + 80, 52, SYMBOLS[name], INK)
            _fit_text(buf, w, h, x0, y0 + 158, bw, name, 3, DIM)
        else:
            _fit_text(buf, w, h, x0, y0 + (BH2 - 35) // 2, bw, name, 5, INK)
    y = GAP + BH + GAP + (BH2 + GAP if row2 else 0)
    if row2 and note:
        _fit_line(buf, w, h, y, NOTE_H, note, (230, 230, 240))
        y += NOTE_H
    if hint:
        _fit_line(buf, w, h, y - GAP // 2, HINT_H, hint, (255, 220, 90))
    return w, h, buf


def _fit_line(buf, w, h, y, band, s, rgb):
    sc = 5
    while text_width(s, sc) > w - 2 * GAP and sc > 2:
        sc -= 1
    draw_text(buf, w, h, (w - text_width(s, sc)) // 2, y + (band - 7 * sc) // 2, s, sc, rgb)


def hit(x, buttons_n, y=None, row2_n=0):
    """Which top-row button (index) a click at picture x lands on, or None for the gaps. With y (and a second row):
    (row, index) or None."""
    if y is None:
        i, r = divmod(x - GAP, BW + GAP)
        return i if 0 <= i < buttons_n and r < BW else None
    for (row, i, x0, y0, x1, y1) in layout(buttons_n, row2_n)[2]:
        if x0 <= x < x1 and y0 <= y < y1:
            return row, i
    return None


def icon():
    """The dashboard thumbnail: an orange square with a white T."""
    w = h = 128
    buf = bytearray(bytes((*ON, 255)) * (w * h))
    draw_text(buf, w, h, (w - text_width("T", 12)) // 2, 22, "T", 12, INK)
    return w, h, buf
