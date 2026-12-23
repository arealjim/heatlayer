# SPDX-License-Identifier: MIT
"""The lag fix (anchor world) and the eye tint: settings, verbs, the dashboard button, the sidecar panel.rgba.opts,
the capture-time trailer on panel.rgba, and the overlay's pose ring (tests/posering_check.cpp, built with whatever C++
compiler is here; skipped when there is none). No camera, headset or SteamVR."""
import json
import os
import shutil
import struct
import subprocess
import sys
import tempfile
import time
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from test_heatlayer import Settings, load_cli, p2  # noqa: E402


class LagSettings(unittest.TestCase):
    def setUp(self):
        self.home = tempfile.mkdtemp()
        self.m = load_cli(self.home)

    def tearDown(self):
        shutil.rmtree(self.home)

    def run_cli(self, *argv):
        sys.argv = ["heatlayer"] + list(argv)
        return self.m.main()

    def test_defaults(self):
        st = self.m.load_settings()
        self.assertEqual(self.m.anchor_of(st), "world")
        self.assertEqual(self.m.lag_of(st), 40.0)
        self.assertFalse(st["tint"])
        self.assertFalse(st["swap_eyes"])
        self.assertEqual(self.m.opts_line(st), b"anchor=world tint=0 swap=0\n")

    def test_anchor_verb_and_button(self):
        self.run_cli("lab", "on")                                      # the Anchor button is a lab button
        self.assertIn(("Anchor", "world", True), self.m.dash_buttons())
        self.assertEqual(self.run_cli("anchor", "head"), 0)
        self.assertEqual(self.m.load_settings()["anchor"], "head")
        self.assertIn(("Anchor", "head", False), self.m.dash_buttons())
        self.assertEqual(self.run_cli("anchor", "toggle"), 0)
        self.assertEqual(self.m.load_settings()["anchor"], "world")
        self.assertEqual(self.run_cli("anchor", "toggle"), 0)
        self.assertEqual(self.m.anchor_of(self.m.load_settings()), "head")
        # an unknown saved value means the default (world), never a crash
        self.m.save_settings(dict(self.m.load_settings(), anchor="sideways"))
        self.assertEqual(self.m.anchor_of(self.m.load_settings()), "world")

    def test_button_labels_have_glyphs(self):
        dash = __import__("thermaldash")
        for name, state, _ in [("Anchor", "world", 1), ("Anchor", "head", 0)]:
            for ch in (name + state).upper():
                self.assertIn(ch, dash.GLYPHS, ch)
        w, h, buf = dash.page(self.m.dash_buttons())
        self.assertEqual(len(buf), w * h * 4)

    def test_lag_verb(self):
        self.assertEqual(self.run_cli("lag", "65"), 0)
        self.assertEqual(self.m.lag_of(self.m.load_settings()), 65.0)
        self.assertEqual(self.run_cli("lag"), 0)                      # prints it
        for bad in ("-5", "1000", "abc", "nan"):
            self.assertEqual(self.run_cli("lag", bad), 2, bad)
        self.assertEqual(self.m.load_settings()["lag_ms"], 65.0)
        self.m.save_settings(dict(self.m.load_settings(), lag_ms="junk"))
        self.assertEqual(self.m.lag_of(self.m.load_settings()), 40.0)  # a bad saved value: the default
        self.m.save_settings(dict(self.m.load_settings(), lag_ms=5000))
        self.assertEqual(self.m.lag_of(self.m.load_settings()), self.m.LAG_MAX_MS)

    def test_tint_and_swap_eyes(self):
        self.assertEqual(self.run_cli("tint", "on"), 0)
        self.assertEqual(self.run_cli("swap-eyes", "toggle"), 0)
        st = self.m.load_settings()
        self.assertTrue(st["tint"])
        self.assertTrue(st["swap_eyes"])
        self.assertEqual(self.m.opts_line(dict(st, anchor="head")), b"anchor=head tint=1 swap=1\n")
        self.assertEqual(self.run_cli("swap-eyes", "off"), 0)
        self.assertFalse(self.m.load_settings()["swap_eyes"])

    def test_status_reports_them(self):
        import io
        import contextlib
        out = io.StringIO()
        with contextlib.redirect_stdout(out):
            self.run_cli("status")
        got = json.loads(out.getvalue())
        self.assertEqual((got["anchor"], got["lag_ms"], got["tint"], got["swap_eyes"]), ("world", 40.0, False, False))

    def test_trailer_keeps_the_picture_readable(self):
        w, h = 3, 2
        rgba = bytes(range(w * h * 4))
        data = p2.flrgba(w, h, rgba) + self.m.cap_trailer(1234.5)
        self.assertEqual(data[:8], b"FLRGBA01")
        self.assertEqual(struct.unpack("<II", data[8:16]), (w, h))
        self.assertEqual(data[16:16 + w * h * 4], rgba)                # what an older overlay reads, unchanged
        self.assertEqual(data[16 + w * h * 4:16 + w * h * 4 + 8], b"FLTCAP01")
        self.assertEqual(struct.unpack("<d", data[-8:])[0], 1234.5)
        self.assertEqual(len(data), 16 + w * h * 4 + 16)


class LagView(unittest.TestCase):
    """The running view: each picture carries its capture time (monotonic, lag_ms before arrival), and the opts
    sidecar follows the settings live and goes with the view."""
    setUp, tearDown, run_cli = Settings.setUp, Settings.tearDown, Settings.run_cli
    _rec = Settings._rec
    _frame_bytes = Settings.__dict__["_frame_bytes"]

    def _wait(self, cond, secs=10):
        end = time.time() + secs
        while time.time() < end:
            if cond():
                return True
            time.sleep(0.1)
        return False

    def _read(self, p):
        try:
            return open(p, "rb").read()
        except OSError:
            return b""

    def test_view_writes_trailer_and_opts(self):
        self.run_cli("lag", "100")
        self.assertEqual(self.run_cli("show", "--from", self._rec(), "--no-overlay"), 0)
        d = self.m.run_dir()
        tex, opts = os.path.join(d, "panel.rgba"), os.path.join(d, "panel.rgba.opts")
        try:
            data = self._read(tex)
            w, h = struct.unpack("<II", data[8:16])
            self.assertEqual(len(data), 16 + w * h * 4 + 16)
            self.assertEqual(data[-16:-8], b"FLTCAP01")
            t_cap = struct.unpack("<d", data[-8:])[0]
            age = time.monotonic() - t_cap
            self.assertTrue(0.1 <= age < 5, age)                       # monotonic, and lag_ms (100) before arrival
            self.assertEqual(self._read(opts), b"anchor=world tint=0 swap=0\n")
            self.run_cli("anchor", "head")
            self.run_cli("tint", "on")
            self.assertTrue(self._wait(lambda: self._read(opts) == b"anchor=head tint=1 swap=0\n"), self._read(opts))
        finally:
            self.assertEqual(self.run_cli("stop"), 0)
        self.assertFalse(os.path.exists(opts), "the opts sidecar outlived the view")


class PoseRing(unittest.TestCase):
    def test_cpp_check(self):
        cxx = shutil.which("c++") or shutil.which("g++") or shutil.which("clang++")
        if not cxx:
            self.skipTest("no C++ compiler here")
        t = tempfile.mkdtemp()
        try:
            exe = os.path.join(t, "posering_check")
            b = subprocess.run([cxx, "-std=c++17", "-O2", "-o", exe, os.path.join(HERE, "posering_check.cpp")],
                               capture_output=True, text=True)
            self.assertEqual(b.returncode, 0, b.stderr)
            r = subprocess.run([exe], capture_output=True, text=True, timeout=60)
            self.assertEqual(r.returncode, 0, r.stdout + r.stderr)
            self.assertNotIn("FAIL", r.stdout)
        finally:
            shutil.rmtree(t)


del Settings   # its own tests run from test_heatlayer.py, not twice

if __name__ == "__main__":
    unittest.main()
