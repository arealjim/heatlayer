# SPDX-License-Identifier: MIT
"""SteamVR's RoomView depth mesh is an undocumented interface: when it changes or misbehaves the overlay must fall
back to the picture without depth and say why, never crash.

The C++ side: tests/roomview_check.cpp runs src/thermal-roomview.h against a fake SteamVR (version mismatch, missing
interface, garbage meshes, a fault inside a call; skipped with no compiler). The Python side: the view turns the
overlay's "mesh ..." lines into status, and restarts an overlay that died reading the mesh with --no-mesh."""
import json
import os
import shutil
import subprocess
import sys
import tempfile
import time
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from test_heatlayer import Settings  # noqa: E402
from test_stereo import StereoView  # noqa: E402


class RoomviewCheck(unittest.TestCase):
    def test_cpp_check(self):
        cxx = shutil.which("c++") or shutil.which("g++") or shutil.which("clang++")
        if not cxx:
            self.skipTest("no C++ compiler here")
        d = tempfile.mkdtemp()
        try:
            exe = os.path.join(d, "roomview_check")
            b = subprocess.run([cxx, "-std=c++17", "-O2", "-o", exe, os.path.join(HERE, "roomview_check.cpp")],
                               capture_output=True, text=True)
            self.assertEqual(b.returncode, 0, b.stderr)
            r = subprocess.run([exe], capture_output=True, text=True, timeout=60)
            self.assertEqual(r.returncode, 0, r.stdout + r.stderr)
            self.assertIn("ALL OK", r.stdout)
            self.assertIn("ok vtable-fault-exits-75", r.stdout)
            self.assertIn("ok version-mismatch-refused", r.stdout)
        finally:
            shutil.rmtree(d)


class MeshFallback(unittest.TestCase):
    setUp, tearDown, run_cli = Settings.setUp, Settings.tearDown, Settings.run_cli
    _view_with_overlay, _rec = Settings._view_with_overlay, Settings._rec
    _frame_bytes = Settings.__dict__["_frame_bytes"]
    _wait, _lines = StereoView._wait, StereoView._lines

    def _overlay(self, first):
        """A stand-in overlay: logs its argv; with --no-mesh it says so and runs; else it does `first`."""
        fake = os.path.join(self.home, "fake-overlay")
        self.calls = os.path.join(self.home, "calls")
        with open(fake, "w") as fh:
            fh.write(f'#!/bin/sh\necho "$*" >> {self.calls}\necho "ready heatlayer.panel 256x214"\n'
                     f'case "$*" in *--no-mesh*) echo "mesh off turned off (--no-mesh)"; exec sleep 60;; esac\n'
                     f'{first}\n')
        os.chmod(fake, 0o755)
        return fake

    def _status(self):
        try:
            return json.load(open(os.path.join(self.m.run_dir(), "status.json")))
        except (OSError, ValueError):
            return {}

    def test_mesh_state_reaches_status(self):
        self.run_cli("model", "panel")
        self.run_cli("stereo", "on")
        p = self._view_with_overlay(self._overlay('echo "mesh on 17280"; exec sleep 60'), 0)
        try:
            self.assertTrue(self._wait(lambda: self._status().get("mesh") == "on: 17280 vertices"),
                            self._status())
        finally:
            p.terminate()
            p.wait(timeout=10)

    def test_a_fault_in_the_mesh_restarts_without_it(self):
        self.run_cli("model", "panel")
        self.run_cli("stereo", "on")
        p = self._view_with_overlay(self._overlay(
            'echo "mesh off fault (signal 11) inside SteamVR\'s RoomView interface (poll)"; exit 75'), 0)
        try:
            self.assertTrue(self._wait(lambda: len(self._lines()) >= 2, 15), "not restarted")
            self.assertNotIn("--no-mesh", self._lines()[0])
            self.assertTrue(self._lines()[1].endswith("--stereo --no-mesh"), self._lines()[1])
            self.assertTrue(self._wait(lambda: "fault" in (self._status().get("mesh") or "")), self._status())
            self.assertTrue(self._status()["mesh"].startswith("mono: "), self._status())
            time.sleep(1)
            self.assertEqual(len(self._lines()), 2, "restarted again")
        finally:
            p.terminate()
            p.wait(timeout=10)

    def test_two_crashes_in_depth_mode_go_mono(self):
        self.run_cli("model", "panel")
        self.run_cli("stereo", "on")
        p = self._view_with_overlay(self._overlay("kill -SEGV $$"), 0)
        try:
            self.assertTrue(self._wait(lambda: len(self._lines()) >= 3, 20), self._lines())
            self.assertNotIn("--no-mesh", self._lines()[1])     # one crash: tried again as it was
            self.assertTrue(self._lines()[2].endswith("--no-mesh"), self._lines()[2])
            self.assertTrue(self._wait(lambda: "stopped 2x" in (self._status().get("mesh") or "")), self._status())
        finally:
            p.terminate()
            p.wait(timeout=10)


del Settings, StereoView   # their own tests run from their own files


if __name__ == "__main__":
    unittest.main()
