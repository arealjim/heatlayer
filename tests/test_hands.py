# SPDX-License-Identifier: MIT
"""Hands get their own depth in the camera model: the `hands` and `warm-gate` switches, their words in the sidecar
panel.rgba.opts, and the C++ side (tests/hands_check.cpp: the ray-capsule test, a hand at 0.4 m before a wall at 2 m
landing on the hand in both eyes, the FHHANDS1 reader; built with whatever C++ compiler is here, skipped with none).
No camera, headset or SteamVR."""
import os
import shutil
import subprocess
import sys
import tempfile
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from test_heatlayer import load_cli  # noqa: E402


class HandsSettings(unittest.TestCase):
    def setUp(self):
        self.home = tempfile.mkdtemp()
        self.m = load_cli(self.home)

    def tearDown(self):
        shutil.rmtree(self.home)

    def run_cli(self, *argv):
        sys.argv = ["heatlayer"] + list(argv)
        return self.m.main()

    def test_defaults_leave_the_opts_line_as_it_was(self):
        st = self.m.load_settings()
        self.assertTrue(st["hands"])
        self.assertFalse(st["warm_gate"])
        self.assertEqual(self.m.opts_line(st), b"anchor=world tint=0 swap=0\n")   # what an older view wrote

    def test_switches_reach_the_opts_line(self):
        self.assertEqual(self.run_cli("hands", "off"), 0)
        st = self.m.load_settings()
        self.assertFalse(st["hands"])
        self.assertEqual(self.m.opts_line(st), b"anchor=world tint=0 swap=0 hands=0\n")
        self.assertEqual(self.run_cli("hands", "toggle"), 0)
        self.assertEqual(self.run_cli("warm-gate", "on"), 0)
        st = self.m.load_settings()
        self.assertTrue(st["hands"])
        self.assertTrue(st["warm_gate"])
        self.assertEqual(self.m.opts_line(st), b"anchor=world tint=0 swap=0 warmgate=1\n")


class HandsWarp(unittest.TestCase):
    def test_cpp_check(self):
        cxx = shutil.which("c++") or shutil.which("g++") or shutil.which("clang++")
        if not cxx:
            self.skipTest("no C++ compiler here")
        t = tempfile.mkdtemp()
        try:
            exe = os.path.join(t, "hands_check")
            b = subprocess.run([cxx, "-std=c++17", "-O2", "-o", exe, os.path.join(HERE, "hands_check.cpp")],
                               capture_output=True, text=True)
            self.assertEqual(b.returncode, 0, b.stderr)
            r = subprocess.run([exe], capture_output=True, text=True, timeout=120)
            self.assertEqual(r.returncode, 0, r.stdout + r.stderr)
            self.assertNotIn("FAIL", r.stdout)
            self.assertIn("all ok", r.stdout)
        finally:
            shutil.rmtree(t)


if __name__ == "__main__":
    unittest.main()
