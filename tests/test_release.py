# SPDX-License-Identifier: MIT
"""What a fresh install looks like: the defaults (camera model, world anchor, stereo), the shipped camera model and
the user's own camera.json winning over it, and the dashboard page showing only Thermal / Crosshairs / Readouts
unless `lab on`. No camera, headset or SteamVR."""
import contextlib
import io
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
from test_heatlayer import ROOT, load_cli  # noqa: E402
from test_camera import CAM, write_camera  # noqa: E402

SHIPPED = os.path.join(ROOT, "share", "camera-default.json")
USER_BUTTONS = ["Thermal", "Crosshairs", "Readouts", "Nudge"]


class Base(unittest.TestCase):
    def setUp(self):
        self.home = tempfile.mkdtemp()
        self.m = load_cli(self.home)

    def tearDown(self):
        shutil.rmtree(self.home)

    def run_cli(self, *argv):
        sys.argv = ["heatlayer"] + list(argv)
        with contextlib.redirect_stdout(io.StringIO()) as out, contextlib.redirect_stderr(io.StringIO()):
            rc = self.m.main()
        self.out = out.getvalue()
        return rc

    def shipped(self):
        """Point the tool at the real shipped camera model, as an installed copy finds it."""
        self.m.DEFAULT_CAMERA = SHIPPED


class FreshDefaults(Base):
    def test_a_fresh_config(self):
        st = self.m.load_settings()
        self.assertEqual((st["model"], self.m.anchor_of(st), st["stereo"], st["lab"]), ("camera", "world", True, False))

    def test_saved_values_are_kept(self):
        os.makedirs(self.m.CONFIG, exist_ok=True)
        with open(self.m.SETTINGS, "w") as fh:
            json.dump(dict(model="panel", stereo=False, anchor="head"), fh)
        st = self.m.load_settings()
        self.assertEqual((st["model"], st["stereo"], self.m.anchor_of(st)), ("panel", False, "head"))


class DefaultCamera(Base):
    def test_the_shipped_file_is_usable_and_neutral(self):
        d = json.load(open(SHIPPED))
        for k in self.m.CAMERA_KEYS:
            self.assertIn(k, d)
        self.assertEqual(len(d["head_from_cam"]), 12)
        self.assertIn(d["model"], ("kb4", "pinhole"))
        self.assertIn("front centre", d["notes"])
        for s in [d["notes"], d["fitted_at"]] + list(d.get("from") or []):     # provenance only: no paths
            self.assertIsInstance(s, str)
            self.assertNotRegex(s, r"(^|[\s\"'])/[A-Za-z]")                   # an absolute path
            self.assertNotIn(os.path.expanduser("~"), s)

    def test_used_when_there_is_no_camera_json(self):
        self.shipped()
        st = self.m.load_settings()
        self.assertEqual(self.m.camera_path(), (SHIPPED, "default"))
        self.assertEqual(self.m.model_in_use(st), ("camera", ""))
        self.assertEqual(self.m.overlay_argv(st, "/r/panel.rgba")[-3:], ["--stereo", "--camera", SHIPPED])
        self.assertEqual(self.run_cli("status"), 0)
        got = json.loads(self.out)
        self.assertEqual((got["model_in_use"], got["camera"]["source"]), ("camera", "default"))

    def test_your_camera_json_wins(self):
        self.shipped()
        write_camera(self.m)
        st = self.m.load_settings()
        self.assertEqual(self.m.camera_path(), (self.m.CAMERA_JSON, "user"))
        self.assertEqual(self.m.overlay_argv(st, "/r/panel.rgba")[-1], self.m.CAMERA_JSON)
        self.assertEqual(self.m.camera_info()[2]["fx"], CAM["fx"])
        os.remove(self.m.CAMERA_JSON)                                     # gone: back to the shipped one
        self.assertEqual(self.m.overlay_argv(st, "/r/panel.rgba")[-1], SHIPPED)

    def test_a_broken_camera_json_is_not_silently_replaced(self):
        self.shipped()
        write_camera(self.m, "{not json")
        used, why = self.m.model_in_use(self.m.load_settings())
        self.assertEqual(used, "panel")
        self.assertIn(self.m.CAMERA_JSON, why)

    def test_no_file_at_all(self):
        used, why = self.m.model_in_use(self.m.load_settings())          # load_cli points the default nowhere
        self.assertEqual(used, "panel")
        self.assertIn("no shipped default", why)


class LabGating(Base):
    def test_a_normal_user_sees_four_buttons_and_no_hint(self):
        with self.m.settings_changed() as st:
            st.update(fits={"a": {"yaw": 1.0}}, capture=True)              # lab state present, still hidden
        self.assertEqual([b[0] for b in self.m.dash_buttons()], USER_BUTTONS)
        self.run_cli("hint", "a", "lab", "hint")
        self.assertIsNone(self.m.read_hint())

    def test_lab_verb_shows_and_hides_the_rest(self):
        self.assertEqual(self.run_cli("lab", "on"), 0)
        self.assertEqual(self.out.strip(), "heatlayer lab: on")
        names = [b[0] for b in self.m.dash_buttons()]
        self.assertEqual(names[:8], USER_BUTTONS + ["Depth", "Stereo", "Anchor", "Model"])
        self.run_cli("hint", "both", "hands")
        self.assertEqual(self.m.read_hint(), "both hands")
        self.assertEqual(self.run_cli("lab", "toggle"), 0)
        self.assertEqual([b[0] for b in self.m.dash_buttons()], USER_BUTTONS)

    def test_developer_is_the_same_switch(self):
        self.assertEqual(self.run_cli("developer", "on"), 0)
        self.assertEqual(self.out.strip(), "heatlayer developer: on")
        self.assertTrue(self.m.load_settings()["lab"])
        self.assertEqual([b[0] for b in self.m.dash_buttons()][:5], USER_BUTTONS + ["Depth"])
        self.assertEqual(self.run_cli("developer", "off"), 0)
        self.assertEqual([b[0] for b in self.m.dash_buttons()], USER_BUTTONS)

    def test_nothing_user_facing_names_the_lab(self):
        doc = self.m.__doc__.lower()
        for word in (" mac ", "assistant", "the lab", "heatlayer lab"):
            self.assertNotIn(word, doc)

    def test_every_verb_works_without_lab(self):
        for argv in (("stereo", "off"), ("model", "panel"), ("anchor", "head"), ("depth", "near"),
                     ("align", "--yaw", "2"), ("fit", "save", "x")):
            self.assertEqual(self.run_cli(*argv), 0, argv)
        st = self.m.load_settings()
        self.assertEqual((st["stereo"], st["model"], st["anchor"], st["depth"], st["yaw"], st["fit"]),
                         (False, "panel", "head", "near", 2.0, "x"))


class DashWidth(Base):
    """The page is 0.3 m a button: `lab on` while the page runs starts its overlay again at the new width."""

    def test_lab_restarts_the_page_at_its_new_width(self):
        calls = os.path.join(self.home, "calls")
        fake = os.path.join(self.home, "fake-overlay")
        with open(fake, "w") as fh:
            fh.write(f'#!/bin/sh\necho "$*" >> {calls}\nexec sleep 60\n')
        os.chmod(fake, 0o755)
        p = subprocess.Popen([sys.executable, os.path.join(ROOT, "bin", "heatlayer"), "dash"],
                             env=dict(os.environ, HEATLAYER_OVERLAY=fake), stdout=subprocess.DEVNULL,
                             stderr=subprocess.PIPE, text=True)

        def lines():
            try:
                return open(calls).read().splitlines()
            except OSError:
                return []

        def wait(cond, secs=10):
            end = time.time() + secs
            while time.time() < end:
                if cond():
                    return True
                time.sleep(0.1)
            return False
        try:
            self.assertTrue(wait(lambda: len(lines()) == 1), "the page did not start")
            self.assertTrue(lines()[0].endswith("--width 1.20"), lines()[0])
            self.run_cli("lab", "on")
            self.assertTrue(wait(lambda: len(lines()) == 2), "lab on did not restart the page")
            self.assertTrue(lines()[1].endswith("--width 2.40"), lines()[1])
            self.run_cli("lab", "off")
            self.assertTrue(wait(lambda: len(lines()) == 3), "lab off did not restart the page")
            self.assertTrue(lines()[2].endswith("--width 1.20"), lines()[2])
            time.sleep(0.8)
            self.assertIsNone(p.poll(), "the page ended with its overlay's restart")
        finally:
            p.terminate()
            p.wait(timeout=10)


if __name__ == "__main__":
    unittest.main()


class NoRecord(Base):
    def setUp(self):
        super().setUp()
        self.env = {k: os.environ.pop(k) for k in ("HEATLAYER_NO_RECORD",) if k in os.environ}
        self.also = self.m.ALSO_NO_RECORD
        self.m.ALSO_NO_RECORD = []                                   # only heatlayer's own switch here

    def tearDown(self):
        os.environ.pop("HEATLAYER_NO_RECORD", None)
        os.environ.update(self.env)
        self.m.ALSO_NO_RECORD = self.also
        super().tearDown()

    def test_off_by_default(self):
        self.assertIsNone(self.m.no_record_on())

    def test_the_environment_turns_it_on(self):
        os.environ["HEATLAYER_NO_RECORD"] = "1"
        self.assertIn("HEATLAYER_NO_RECORD", self.m.no_record_on())
        for verb in ("grab", "tap"):
            with self.assertRaises(SystemExit) as e:
                self.run_cli(verb)
            self.assertEqual(e.exception.code, 77, verb)
        os.environ["HEATLAYER_NO_RECORD"] = "0"
        self.assertIsNone(self.m.no_record_on())

    def test_a_file_in_the_settings_folder_turns_it_on(self):
        os.makedirs(self.m.CONFIG, exist_ok=True)
        open(os.path.join(self.m.CONFIG, "no-record"), "w").close()
        self.assertIn("no-record", self.m.no_record_on())
        with self.assertRaises(SystemExit) as e:
            self.run_cli("record", "--out", os.path.join(self.home, "x.p2rec"))
        self.assertEqual(e.exception.code, 77)
