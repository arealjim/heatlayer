# SPDX-License-Identifier: MIT
"""heatlayer's stereo switch (each eye its own picture, warped by depth) and the overlay's warp itself.

The Python side: the setting, the calibration sidecar panel.rgba.view, and the overlay's command line (--stereo only
when on; off = exactly the mono panel). The C++ side: tests/stereo_check.cpp exercises src/thermal-stereo.h on a
synthetic scene, built with whatever C++ compiler is here (skipped when there is none)."""
import os
import shutil
import subprocess
import sys
import tempfile
import time
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from test_heatlayer import ROOT, Settings, load_cli, p2  # noqa: E402


class StereoSettings(unittest.TestCase):
    def setUp(self):
        self.home = tempfile.mkdtemp()
        self.m = load_cli(self.home)

    def tearDown(self):
        shutil.rmtree(self.home)

    def run_cli(self, *argv):
        sys.argv = ["heatlayer"] + list(argv)
        return self.m.main()

    def test_on_by_default_and_switchable(self):
        self.assertTrue(self.m.load_settings()["stereo"])
        self.assertEqual(self.run_cli("stereo", "off"), 0)
        self.assertFalse(self.m.load_settings()["stereo"])
        self.assertEqual(self.run_cli("stereo", "on"), 0)
        self.assertTrue(self.m.load_settings()["stereo"])
        self.assertEqual(self.run_cli("stereo", "toggle"), 0)
        self.assertFalse(self.m.load_settings()["stereo"])

    def test_view_line_carries_the_calibration(self):
        st = dict(self.m.load_settings(), yaw=-2.514, pitch=14.596, roll=0.0, fov=47.947, sy=0.999, dx=0.011, dy=0.019)
        got = self.m.view_line(st).decode().split()
        self.assertEqual(len(got), 9)
        self.assertEqual([float(x) for x in got[:7]], [-2.514, 14.596, 0.0, 47.947, 0.999, 0.011, 0.019])
        self.assertEqual([int(x) for x in got[7:]], [p2.W, p2.H])
        self.assertEqual(float(self.m.view_line(dict(st, sy=0)).split()[4]), 1.0)   # a zero sy means "unset"

    def test_overlay_argv_mono_unchanged(self):
        st = dict(self.m.load_settings(), stereo=False, model="panel")
        mono = self.m.overlay_argv(st, "/r/panel.rgba")
        self.assertEqual(mono, ["nice", "-n", "5", self.m.OVERLAY, "panel", "--image", "/r/panel.rgba", "--alpha", "0.55"])
        self.assertEqual(self.m.overlay_argv(dict(st, stereo=True), "/r/panel.rgba"), mono + ["--stereo"])


class StereoView(unittest.TestCase):
    """The running view: switching stereo restarts the overlay with or without --stereo, the sidecar is there while
    stereo is on, and nothing is left behind."""
    setUp, tearDown, run_cli = Settings.setUp, Settings.tearDown, Settings.run_cli   # the view helpers, not its tests
    _view_with_overlay, _rec = Settings._view_with_overlay, Settings._rec
    _frame_bytes = Settings.__dict__["_frame_bytes"]

    def _argv_overlay(self):
        fake = os.path.join(self.home, "fake-overlay")
        self.calls = os.path.join(self.home, "calls")
        with open(fake, "w") as fh:
            fh.write(f'#!/bin/sh\necho "$*" >> {self.calls}\necho "ready heatlayer.panel 256x214"\nexec sleep 60\n')
        os.chmod(fake, 0o755)
        return fake

    def _wait(self, cond, secs=10):
        end = time.time() + secs
        while time.time() < end:
            if cond():
                return True
            time.sleep(0.1)
        return False

    def _lines(self):
        try:
            return open(self.calls).read().splitlines()
        except OSError:
            return []

    def test_switch_restarts_the_overlay(self):
        self.run_cli("model", "panel")
        self.run_cli("stereo", "off")
        p = self._view_with_overlay(self._argv_overlay(), 0)
        d = self.m.run_dir()
        view = os.path.join(d, "panel.rgba.view")
        try:
            self.assertTrue(self._wait(lambda: len(self._lines()) == 1), "the overlay did not start")
            self.assertNotIn("--stereo", self._lines()[0])
            self.assertFalse(os.path.exists(view), "no sidecar while stereo is off")
            self.assertEqual(self.run_cli("stereo", "on"), 0)
            self.assertTrue(self._wait(lambda: len(self._lines()) == 2), "stereo on did not restart the overlay")
            self.assertTrue(self._lines()[1].endswith("--stereo"), self._lines()[1])
            self.assertTrue(self._wait(lambda: os.path.exists(view)), "no sidecar while stereo is on")
            self.assertEqual(len(open(view).read().split()), 9)
            self.assertEqual(self.run_cli("stereo", "off"), 0)
            self.assertTrue(self._wait(lambda: len(self._lines()) == 3), "stereo off did not restart the overlay")
            self.assertNotIn("--stereo", self._lines()[2])
        finally:
            p.terminate()
            p.wait(timeout=10)
        self.assertFalse(os.path.exists(view), "the sidecar outlived the view")


class StereoWarp(unittest.TestCase):
    def test_cpp_check(self):
        cxx = shutil.which("c++") or shutil.which("g++") or shutil.which("clang++")
        if not cxx:
            self.skipTest("no C++ compiler here")
        t = tempfile.mkdtemp()
        try:
            exe = os.path.join(t, "stereo_check")
            b = subprocess.run([cxx, "-std=c++17", "-O2", "-o", exe, os.path.join(HERE, "stereo_check.cpp")],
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
