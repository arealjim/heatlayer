# SPDX-License-Identifier: MIT
"""nudge (a user whose mount differs turns the camera model by hand), the dashboard's Nudge row, and the one-time
copy of settings from the tool's old name. No camera, headset or SteamVR."""
import contextlib
import io
import json
import math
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


def axis(hfc):
    """The camera's optical axis (its +z) in the head frame: column 2 of R."""
    return hfc[2], hfc[6], hfc[10]


class Base(unittest.TestCase):
    def setUp(self):
        self.home = tempfile.mkdtemp()
        self.m = load_cli(self.home)
        self.m.DEFAULT_CAMERA = SHIPPED

    def tearDown(self):
        shutil.rmtree(self.home)

    def run_cli(self, *argv):
        sys.argv = ["heatlayer"] + list(argv)
        with contextlib.redirect_stdout(io.StringIO()) as out, contextlib.redirect_stderr(io.StringIO()) as err:
            rc = self.m.main()
        self.out, self.err = out.getvalue(), err.getvalue()
        return rc

    def user(self):
        return json.load(open(self.m.CAMERA_JSON))


class Nudge(Base):
    def test_first_nudge_starts_from_the_shipped_model(self):
        self.assertFalse(os.path.exists(self.m.CAMERA_JSON))
        self.assertEqual(self.run_cli("nudge", "left"), 0)
        d, shipped = self.user(), json.load(open(SHIPPED))
        self.assertEqual(d["nudge"]["base"], shipped["head_from_cam"])
        self.assertEqual(d["nudge"]["from"], "default")
        self.assertEqual(d["nudge"]["yaw"], 0.25)
        for k in ("fx", "fy", "cx", "cy", "w", "h", "model"):        # only the pose turns
            self.assertEqual(d[k], shipped[k])
        self.assertEqual(d["head_from_cam"][3::4], shipped["head_from_cam"][3::4])   # the camera stays put
        self.assertEqual(self.m.camera_path(), (self.m.CAMERA_JSON, "user"))
        self.assertTrue(self.m.camera_info()[0])

    def test_directions_move_the_axis_the_way_they_say(self):
        base = axis(json.load(open(SHIPPED))["head_from_cam"])
        for word, comp, sign in (("left", 0, -1), ("right", 0, 1), ("up", 1, 1), ("down", 1, -1)):
            self.run_cli("nudge", "reset")
            self.assertEqual(self.run_cli("nudge", word, "2"), 0)
            # the axis points out of the lens, which looks ahead (-z): left moves it toward -x, up toward +y
            got = axis(self.user()["head_from_cam"])
            self.assertAlmostEqual(got[comp] - base[comp], sign * math.sin(math.radians(2)), delta=0.004, msg=word)

    def test_roll_turns_about_the_view_axis(self):
        hfc0 = json.load(open(SHIPPED))["head_from_cam"]
        self.run_cli("nudge", "ccw", "3")
        hfc = self.user()["head_from_cam"]
        x0, x1 = (hfc0[0], hfc0[4]), (hfc[0], hfc[4])                  # the camera's +x (right) in head x, y
        ang = math.degrees(math.atan2(x1[1], x1[0]) - math.atan2(x0[1], x0[0]))
        self.assertAlmostEqual(ang, 3.0, delta=0.05)                    # counter-clockwise as the wearer sees it
        r = [hfc[0:3], hfc[4:7], hfc[8:11]]                             # still a rotation
        for i in range(3):
            for j in range(3):
                self.assertAlmostEqual(sum(r[k][i] * r[k][j] for k in range(3)), 1.0 if i == j else 0.0, places=5)

    def test_nudges_add_up_and_show(self):
        self.run_cli("nudge", "left")
        self.run_cli("nudge", "left", "0.5")
        self.run_cli("nudge", "down")
        self.run_cli("nudge", "cw")
        self.assertEqual(self.run_cli("nudge"), 0)
        got = json.loads(self.out)
        self.assertEqual(got["nudge"], dict(yaw=0.75, pitch=-0.25, roll=-0.25))
        self.assertEqual(got["camera"], "user")
        self.assertEqual(self.m.nudge_note(), "nudged left 0.75  down 0.25  cw 0.25 deg")

    def test_reset_from_the_default_goes_back_to_the_shipped_file(self):
        self.run_cli("nudge", "up")
        self.assertEqual(self.run_cli("nudge", "reset"), 0)
        self.assertFalse(os.path.exists(self.m.CAMERA_JSON))           # the shipped one again, updates and all
        self.assertEqual(self.m.camera_path(), (SHIPPED, "default"))
        self.assertEqual(self.run_cli("nudge", "reset"), 0)
        self.assertIn("nothing to reset", self.out)

    def test_reset_of_your_own_file_restores_it(self):
        write_camera(self.m)
        self.run_cli("nudge", "right", "1")
        self.run_cli("nudge", "ccw", "1")
        self.assertNotEqual(self.user()["head_from_cam"], CAM["head_from_cam"])
        self.run_cli("nudge", "reset")
        d = self.user()
        self.assertEqual(d["head_from_cam"], CAM["head_from_cam"])
        self.assertNotIn("nudge", d)
        self.assertEqual(d["fx"], CAM["fx"])

    def test_bad_words_and_sizes_are_refused(self):
        for argv in (("nudge", "sideways"), ("nudge", "left", "0"), ("nudge", "left", "-1"), ("nudge", "left", "99"),
                     ("nudge", "left", "nan"), ("nudge", "left", "x"), ("nudge", "left", "1", "2")):
            self.assertEqual(self.run_cli(*argv), 2, argv)
        self.assertFalse(os.path.exists(self.m.CAMERA_JSON))

    def test_no_camera_model_at_all(self):
        self.m.DEFAULT_CAMERA = os.path.join(self.home, "none.json")
        self.assertEqual(self.run_cli("nudge", "left"), 1)
        self.assertIn("no shipped default", self.err)

    def test_the_overlay_gets_the_nudged_file(self):
        st = self.m.load_settings()
        self.assertEqual(self.m.overlay_argv(st, "/r/p.rgba")[-1], SHIPPED)
        self.run_cli("nudge", "left")
        self.assertEqual(self.m.overlay_argv(st, "/r/p.rgba")[-1], self.m.CAMERA_JSON)


class NudgeLive(Base):
    """The running view picks a nudge up: the first one moves it to your own file (an overlay restart with the new
    --camera); later ones change that file in place, which the overlay re-reads by itself (its mtime)."""

    def test_view_follows(self):
        calls = os.path.join(self.home, "calls")
        fake = os.path.join(self.home, "fake-overlay")
        with open(fake, "w") as fh:
            fh.write(f'#!/bin/sh\necho "$*" >> {calls}\necho "ready heatlayer.panel 256x214"\nexec sleep 60\n')
        os.chmod(fake, 0o755)
        rec = os.path.join(self.home, "syn.p2rec")
        from test_heatlayer import Settings
        with open(rec, "wb") as fh:
            import p2thermal as p2
            p2.write_header(fh)
            for k in range(10):
                p2.write_frame(fh, Settings._frame_bytes(), k / 25)
        p = subprocess.Popen([sys.executable, os.path.join(ROOT, "bin", "heatlayer"), "_show", "--from", rec],
                             env=dict(os.environ, HEATLAYER_OVERLAY=fake, HEATLAYER_DEFAULT_CAMERA=SHIPPED),
                             stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)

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
            self.assertTrue(wait(lambda: len(lines()) == 1))
            self.assertTrue(lines()[0].endswith(f"--camera {SHIPPED}"), lines()[0])
            self.run_cli("nudge", "left")
            self.assertTrue(wait(lambda: len(lines()) == 2), "the first nudge did not move the view to your file")
            self.assertTrue(lines()[1].endswith(f"--camera {self.m.CAMERA_JSON}"), lines()[1])
            m0 = os.stat(self.m.CAMERA_JSON).st_mtime_ns
            time.sleep(0.05)
            self.run_cli("nudge", "left")
            self.assertGreater(os.stat(self.m.CAMERA_JSON).st_mtime_ns, m0)   # what the overlay watches
            time.sleep(1)
            self.assertEqual(len(lines()), 2, "a later nudge restarted the overlay")
        finally:
            p.terminate()
            p.wait(timeout=10)


class NudgeRow(Base):
    """The page: Nudge opens a row of arrows under the buttons; a press there nudges, Done closes it."""

    def test_page_and_clicks(self):
        import thermaldash as dash
        calls = os.path.join(self.home, "calls")
        fake = os.path.join(self.home, "fake-overlay")
        top = [b[0] for b in self.m.dash_buttons()]
        self.assertEqual(top[3], "Nudge")
        _, _, rects = dash.layout(len(top), len(self.m.NUDGE_ROW))
        at = {("top" if r == 0 else "row")+str(i): ((x0 + x1) // 2, (y0 + y1) // 2) for r, i, x0, y0, x1, y1 in rects}
        clicks = [at["top3"], at["row0"], at["row0"], at["row2"], at["row7"]]   # Nudge, LEFT x2, UP, Done
        body = "".join(f"sleep 1; echo 'click {x} {y}'\n" for x, y in clicks)
        with open(fake, "w") as fh:
            fh.write(f'#!/bin/sh\necho "$*" >> {calls}\n{body}exec sleep 60\n')
        os.chmod(fake, 0o755)
        p = subprocess.Popen([sys.executable, os.path.join(ROOT, "bin", "heatlayer"), "dash"],
                             env=dict(os.environ, HEATLAYER_OVERLAY=fake, HEATLAYER_DEFAULT_CAMERA=SHIPPED),
                             stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
        img = os.path.join(self.m.run_dir(), "dash.rgba")

        def page_h():
            try:
                with open(img, "rb") as fh:
                    return int.from_bytes(fh.read(16)[12:16], "little")
            except OSError:
                return 0
        try:
            end = time.time() + 15
            heights = set()
            while time.time() < end and not (os.path.exists(self.m.CAMERA_JSON) and
                                              self.user()["nudge"].get("pitch") == 0.25 and len(heights) >= 2 and
                                              page_h() == min(heights)):
                heights.add(page_h())
                heights.discard(0)                           # not drawn yet
                time.sleep(0.05)
            d = self.user()
            self.assertEqual((d["nudge"].get("yaw"), d["nudge"].get("pitch")), (0.5, 0.25))
            self.assertGreater(max(heights), min(heights), "the nudge row never opened")
            self.assertEqual(page_h(), min(heights), "Done did not close the row")
        finally:
            p.terminate()
            out, _ = p.communicate(timeout=10)
        self.assertEqual(out, "", "a click printed a line (it would land in the journal)")
        self.assertFalse(os.path.exists(img), "the page's picture outlived the page")

    def test_symbols_draw(self):
        import thermaldash as dash
        row = [(n, "", False) for n in self.m.NUDGE_ROW]
        w, h, buf = dash.page(self.m.dash_buttons(True), None, row, "nudged left 0.25 deg")
        self.assertEqual(len(buf), w * h * 4)
        for word in self.m.NUDGE_ROW + ("nudged left 0.25 deg", "not nudged. 0.25 deg a press", "none", "open"):
            for ch in word.upper():
                self.assertIn(ch, dash.GLYPHS, (word, ch))


class Migration(Base):
    def test_old_settings_are_copied_once_and_left(self):
        old = self.m.LEGACY_CONFIG
        os.makedirs(old)
        with open(os.path.join(old, "view.json"), "w") as fh:
            json.dump(dict(yaw=3.5, marks=False), fh)
        write_camera(type("M", (), {"CAMERA_JSON": os.path.join(old, "camera.json")}))
        with open(os.path.join(old, "on-change"), "w") as fh:
            fh.write("#!/bin/sh\n")
        self.assertEqual(self.run_cli("status"), 0)
        self.assertEqual(self.m.load_settings()["yaw"], 3.5)
        self.assertEqual(json.load(open(self.m.CAMERA_JSON))["fx"], CAM["fx"])
        self.assertFalse(os.path.exists(os.path.join(self.m.CONFIG, "on-change")))   # settings only
        self.assertTrue(os.path.exists(os.path.join(old, "view.json")))                # the old folder is left
        self.run_cli("marks", "on")                                                     # once: no copy over it
        with open(os.path.join(old, "view.json"), "w") as fh:
            json.dump(dict(yaw=-9.0), fh)
        self.run_cli("status")
        self.assertEqual(self.m.load_settings()["yaw"], 3.5)
        self.assertEqual(json.load(open(os.path.join(old, "view.json")))["yaw"], -9.0)

    def test_copies_when_the_folder_already_exists(self):
        old = self.m.LEGACY_CONFIG
        os.makedirs(old)
        with open(os.path.join(old, "view.json"), "w") as fh:
            json.dump(dict(yaw=2.0), fh)
        os.makedirs(self.m.CONFIG)                                # e.g. a hook made it first
        with open(os.path.join(self.m.CONFIG, "on-change"), "w") as fh:
            fh.write("#!/bin/sh\n")
        self.assertEqual(self.run_cli("status"), 0)
        self.assertEqual(self.m.load_settings()["yaw"], 2.0)

    def test_nothing_old_nothing_made(self):
        self.assertEqual(self.run_cli("status"), 0)
        self.assertFalse(os.path.exists(self.m.CONFIG))          # status alone writes no settings


if __name__ == "__main__":
    unittest.main()
