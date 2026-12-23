# SPDX-License-Identifier: MIT
"""heatlayer's camera model (the thermal camera as a real camera, camera.json) and the overlay's warp for it.

The Python side: the `model` setting, verb and dash button, camera.json checked before the overlay is given it, the
overlay's command line, status, and the running view restarting the overlay on a switch. The C++ side:
tests/camera_check.cpp exercises src/thermal-camera.h + the warp on synthetic scenes (skipped with no compiler)."""
import contextlib
import io
import json
import os
import shutil
import subprocess
import sys
import tempfile
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from test_heatlayer import Settings, load_cli  # noqa: E402
from test_stereo import StereoView  # noqa: E402

CAM = dict(version=1, model="kb4", w=256, h=192, fx=291.0, fy=289.0, cx=126.3, cy=97.1, k=[0.08, -0.03, 0.01, 0.0],
           head_from_cam=[1, 0, 0, 0.011, 0, -1, 0, 0.019, 0, 0, -1, -0.02], rms_deg=0.21,
           fitted_at="2026-12-17T09:00:00Z", **{"from": ["b1", "lights.npz"]}, notes="synthetic")


def write_camera(m, data=CAM):
    os.makedirs(os.path.dirname(m.CAMERA_JSON), exist_ok=True)
    with open(m.CAMERA_JSON, "w") as fh:
        fh.write(data if isinstance(data, str) else json.dumps(data))


class ModelSettings(unittest.TestCase):
    def setUp(self):
        self.home = tempfile.mkdtemp()
        self.m = load_cli(self.home)

    def tearDown(self):
        shutil.rmtree(self.home)

    def run_cli(self, *argv):
        sys.argv = ["heatlayer"] + list(argv)
        err = io.StringIO()
        with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(err):
            rc = self.m.main()
        self.err = err.getvalue()
        return rc

    def test_camera_by_default_and_switchable(self):
        self.run_cli("lab", "on")                                 # the Model button is a lab button
        self.assertEqual(self.m.model_of(self.m.load_settings()), "camera")
        self.assertEqual(self.run_cli("model", "panel"), 0)
        self.assertIn(("Model", "panel", False), self.m.dash_buttons())
        self.assertEqual(self.run_cli("model", "camera"), 0)
        self.assertEqual(self.m.load_settings()["model"], "camera")
        self.assertIn("no ", self.err)                            # says why it stays panel: no camera.json yet
        self.assertIn(("Model", "camera", False), self.m.dash_buttons())   # asked for, not lit: not in use
        write_camera(self.m)
        self.assertIn(("Model", "camera", True), self.m.dash_buttons())
        self.assertEqual(self.run_cli("model", "toggle"), 0)
        self.assertEqual(self.m.model_of(self.m.load_settings()), "panel")
        self.m.save_settings(dict(self.m.load_settings(), model="sideways"))   # unknown = the default
        self.assertEqual(self.m.model_of(self.m.load_settings()), "panel")

    def test_overlay_argv(self):
        st = dict(self.m.load_settings(), stereo=False, model="panel")
        mono = self.m.overlay_argv(st, "/r/panel.rgba")
        cam = dict(st, model="camera")
        self.assertEqual(self.m.overlay_argv(cam, "/r/panel.rgba"), mono)          # no camera.json: the panel
        self.assertEqual(self.m.model_in_use(cam)[0], "panel")
        write_camera(self.m)
        want = mono + ["--stereo", "--camera", self.m.CAMERA_JSON]
        self.assertEqual(self.m.overlay_argv(cam, "/r/panel.rgba"), want)       # implies stereo
        self.assertEqual(self.m.overlay_argv(dict(cam, stereo=True), "/r/panel.rgba"), want)
        self.assertEqual(self.m.overlay_argv(st, "/r/panel.rgba"), mono)         # model panel: unchanged

    def test_a_bad_camera_json_stays_panel(self):
        cam = dict(self.m.load_settings(), model="camera")
        for bad in ("{not json", json.dumps(dict(CAM, head_from_cam=[1, 0, 0])), json.dumps([1, 2]),
                    json.dumps({k: v for k, v in CAM.items() if k != "fx"}), json.dumps(dict(CAM, model="fov"))):
            write_camera(self.m, bad)
            os.utime(self.m.CAMERA_JSON, ns=(1, hash(bad) & 0xFFFFFFFF))          # a new mtime for the cache
            used, why = self.m.model_in_use(cam)
            self.assertEqual(used, "panel", bad)
            self.assertIn("unusable", why)

    def test_status_reports_model_and_fit(self):
        out = io.StringIO()
        sys.argv = ["heatlayer", "status"]
        with contextlib.redirect_stdout(out):
            self.m.main()
        got = json.loads(out.getvalue())
        # asked for (the default) but no camera file at all: says so, and the panel is what runs
        self.assertEqual((got["model"], got["model_in_use"], got["camera"]["ok"]), ("camera", "panel", False))
        write_camera(self.m)
        out = io.StringIO()
        sys.argv = ["heatlayer", "status"]
        with contextlib.redirect_stdout(out):
            self.m.main()
        got = json.loads(out.getvalue())
        self.assertEqual((got["model"], got["model_in_use"]), ("camera", "camera"))
        self.assertEqual((got["camera"]["rms_deg"], got["camera"]["fitted_at"]), (0.21, "2026-12-17T09:00:00Z"))
        self.assertEqual(got["camera"]["source"], "user")

    def test_button_labels_have_glyphs(self):
        dash = __import__("thermaldash")
        for word in ("Model", "panel", "camera"):
            for ch in word.upper():
                self.assertIn(ch, dash.GLYPHS, ch)
        w, h, buf = dash.page(self.m.dash_buttons())
        self.assertEqual(len(buf), w * h * 4)


class ModelView(unittest.TestCase):
    """The running view: `model camera` restarts the overlay with --stereo --camera FILE (and the .view sidecar the
    overlay falls back to), `model panel` restarts it as it was."""
    setUp, tearDown, run_cli = Settings.setUp, Settings.tearDown, Settings.run_cli
    _view_with_overlay, _rec = Settings._view_with_overlay, Settings._rec
    _frame_bytes = Settings.__dict__["_frame_bytes"]
    _argv_overlay, _wait, _lines = StereoView._argv_overlay, StereoView._wait, StereoView._lines

    def test_switch_restarts_the_overlay(self):
        write_camera(self.m)
        self.run_cli("model", "panel")
        self.run_cli("stereo", "off")
        p = self._view_with_overlay(self._argv_overlay(), 0)
        d = self.m.run_dir()
        view = os.path.join(d, "panel.rgba.view")
        try:
            self.assertTrue(self._wait(lambda: len(self._lines()) == 1), "the overlay did not start")
            self.assertNotIn("--camera", self._lines()[0])
            self.assertEqual(self.run_cli("model", "camera"), 0)
            self.assertTrue(self._wait(lambda: len(self._lines()) == 2), "model camera did not restart the overlay")
            self.assertTrue(self._lines()[1].endswith(f"--stereo --camera {self.m.CAMERA_JSON}"), self._lines()[1])
            self.assertTrue(self._wait(lambda: os.path.exists(view)), "no .view sidecar with the camera model")
            os.remove(self.m.CAMERA_JSON)                     # the fit taken away: back to the panel, by itself
            self.assertTrue(self._wait(lambda: len(self._lines()) == 3), "losing camera.json did not restart it")
            self.assertNotIn("--stereo", self._lines()[2])
        finally:
            p.terminate()
            p.wait(timeout=10)
        self.assertIn("staying on the panel model", p.stderr.read())


class CameraWarp(unittest.TestCase):
    def test_cpp_check(self):
        cxx = shutil.which("c++") or shutil.which("g++") or shutil.which("clang++")
        if not cxx:
            self.skipTest("no C++ compiler here")
        t = tempfile.mkdtemp()
        try:
            exe = os.path.join(t, "camera_check")
            b = subprocess.run([cxx, "-std=c++17", "-O2", "-o", exe, os.path.join(HERE, "camera_check.cpp")],
                               capture_output=True, text=True)
            self.assertEqual(b.returncode, 0, b.stderr)
            r = subprocess.run([exe], capture_output=True, text=True, timeout=60)
            self.assertEqual(r.returncode, 0, r.stdout + r.stderr)
            self.assertNotIn("FAIL", r.stdout)
        finally:
            shutil.rmtree(t)


del Settings, StereoView   # their own tests run from their own files, not again here

if __name__ == "__main__":
    unittest.main()
