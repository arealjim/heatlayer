# SPDX-License-Identifier: MIT
"""Tests on synthetic data only: no camera, no headset, no SteamVR. Run: python3 tests/test_heatlayer.py"""
import importlib.machinery
import importlib.util
import json
import math
import os
import shutil
import struct
import subprocess
import sys
import tempfile
import time
import unittest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "lib"))
import p2thermal as p2  # noqa: E402
import thermaldash as dash  # noqa: E402


def load_cli(home):
    os.environ["XDG_CONFIG_HOME"] = os.path.join(home, ".config")
    os.environ["XDG_RUNTIME_DIR"] = os.path.join(home, "run")
    os.makedirs(os.environ["XDG_RUNTIME_DIR"], exist_ok=True)
    # run as if from a shell: under a systemd service (a nightly timer, a tmux started by one) INVOCATION_ID is set
    # and `show` would wrap the view in systemd-run --user --scope, which a test must not reach
    os.environ.pop("INVOCATION_ID", None)
    # no shipped camera model unless a test asks for it (DefaultCamera points this at share/camera-default.json)
    os.environ["HEATLAYER_DEFAULT_CAMERA"] = os.path.join(home, "no-default-camera.json")
    ld = importlib.machinery.SourceFileLoader("ft_cli", os.path.join(ROOT, "bin", "heatlayer"))
    spec = importlib.util.spec_from_loader("ft_cli", ld)
    m = importlib.util.module_from_spec(spec)
    ld.exec_module(m)
    return m


def synthetic_frame(hot=(200, 40), cold=(10, 150), base_c=21.0):
    """A P2 frame: a flat scene at base_c with one hot and one cold pixel; the picture half is a ramp."""
    raw = bytearray(p2.FRAME)
    for i in range(p2.W * p2.H):
        raw[2 * i] = i % 256
        raw[2 * i + 1] = 128
    k = lambda c: int(round((c + 273.15) * 64))   # noqa: E731
    for y in range(p2.H):
        for x in range(p2.W):
            c = base_c
            if (x, y) == hot:
                c = 60.0
            elif (x, y) == cold:
                c = 5.0
            struct.pack_into("<H", raw, p2.PIC + 2 * (y * p2.W + x), k(c))
    return p2.Frame(bytes(raw))


class Texture(unittest.TestCase):
    f = synthetic_frame()

    def test_reads(self):
        s = self.f.stats()
        self.assertAlmostEqual(s["max"], 60.0, delta=0.05)
        self.assertAlmostEqual(s["min"], 5.0, delta=0.05)
        self.assertEqual(tuple(s["max_xy"]), (200, 40))

    def test_switches_keep_the_size(self):
        sizes = {p2.texture(self.f, markers=m, readout=r)[:2] for m in (True, False) for r in (True, False)}
        self.assertEqual(sizes, {(p2.W, p2.H + p2.STRIP)})

    def test_readout_off_leaves_the_strip_clear(self):
        _, _, on = p2.texture(self.f, readout=True)
        _, _, off = p2.texture(self.f, readout=False)
        n = p2.W * p2.H * 4
        self.assertEqual(max(on[n + 3::4]), 255)
        self.assertEqual(max(off[n + 3::4]), 0)
        self.assertEqual(on[:n], off[:n])           # the picture itself is untouched

    def test_marks_off_draws_no_cross(self):
        def px(b, x, y):
            o = (y * p2.W + x) * 4
            return bytes(b[o:o + 3])
        _, _, on = p2.texture(self.f, markers=True)
        _, _, off = p2.texture(self.f, markers=False)
        self.assertEqual(px(on, 203, 40), b"\xff\xff\xff")     # 3 px right of the hottest pixel: the white cross
        self.assertNotEqual(px(off, 203, 40), b"\xff\xff\xff")


class Dash(unittest.TestCase):
    B = [("Thermal", "on", True), ("Crosshairs", "on", True), ("Readouts", "off", False), ("Depth", "room", False)]

    def test_page_and_hits(self):
        w, h, buf = dash.page(self.B)
        self.assertEqual(len(buf), w * h * 4)
        for i in range(4):
            x0 = dash.GAP + i * (dash.BW + dash.GAP)
            self.assertEqual(dash.hit(x0, 4), i)
            self.assertEqual(dash.hit(x0 + dash.BW - 1, 4), i)
            self.assertIsNone(dash.hit(x0 + dash.BW + 1, 4))   # the gap after it
        self.assertIsNone(dash.hit(w + 50, 4))
        self.assertIsNone(dash.hit(-5, 4))

    def test_every_label_has_glyphs(self):
        for name, state, _ in self.B + [("Depth", "auto", 0), ("Depth", "2.5 m", 0)]:
            for ch in (name + state).upper():
                self.assertIn(ch, dash.GLYPHS, ch)

    def test_file_header(self):
        w, h, buf = dash.icon()
        data = dash.flrgba(w, h, buf)
        self.assertEqual(data[:8], b"FLRGBA01")
        self.assertEqual(struct.unpack("<II", data[8:16]), (w, h))
        self.assertEqual(len(data), 16 + w * h * 4)


class Settings(unittest.TestCase):
    def setUp(self):
        self.home = tempfile.mkdtemp()
        self.m = load_cli(self.home)

    def tearDown(self):
        shutil.rmtree(self.home)

    def run_cli(self, *argv):
        sys.argv = ["heatlayer"] + list(argv)
        return self.m.main()

    def test_switches_and_depth_cycle(self):
        self.assertEqual(self.run_cli("marks", "off"), 0)
        self.assertEqual(self.run_cli("readout", "toggle"), 0)
        st = self.m.load_settings()
        self.assertFalse(st["marks"])
        self.assertFalse(st["readout"])
        seen = []
        for _ in range(3):
            self.run_cli("depth", "cycle")
            seen.append(self.m.load_settings()["depth"])
        self.assertEqual(seen, ["near", "room", "near"])
        self.run_cli("depth", "1.5")
        st = self.m.load_settings()
        self.assertEqual((st["depth"], st["dist"]), ("fixed", 1.5))
        self.assertEqual(self.run_cli("depth", "nowhere"), 2)

    def test_depth_feeds_join_the_cycle(self):
        with self.m.settings_changed() as st:
            st["feeds"] = ["eyes", "warm"]
        seen = []
        for _ in range(5):
            self.run_cli("depth", "cycle")
            st = self.m.load_settings()
            seen.append(self.m.depth_name(st))
            if seen[-1] in ("eyes", "warm"):
                self.assertEqual(st["depth"], "external")
        self.assertEqual(seen, ["eyes", "warm", "near", "room", "eyes"])   # starts at room
        self.assertEqual(self.run_cli("depth", "warm"), 0)
        self.assertEqual(self.m.load_settings()["feed"], "warm")
        self.run_cli("depth", "room")
        self.assertIsNone(self.m.load_settings()["feed"])
        names = [b[0] for b in self.m.dash_buttons()]
        self.assertEqual(names, ["Thermal", "Crosshairs", "Readouts", "Nudge"])  # a normal user's page
        self.run_cli("lab", "on")
        names = [b[0] for b in self.m.dash_buttons()]
        self.assertEqual(names, ["Thermal", "Crosshairs", "Readouts", "Nudge", "Depth", "Stereo", "Anchor", "Model"])

    def test_fits_save_switch_and_go_custom(self):
        self.run_cli("lab", "on")
        self.assertEqual(self.run_cli("fit", "cycle"), 1)              # none saved yet
        self.run_cli("align", "--yaw", "1", "--sy", "0.8")
        self.assertEqual(self.run_cli("fit", "save", "one"), 0)
        self.run_cli("align", "--yaw", "-3", "--sy", "1")
        self.assertIsNone(self.m.load_settings()["fit"])               # changed by hand
        self.run_cli("fit", "save", "two")
        self.assertEqual(self.run_cli("fit", "one"), 0)
        st = self.m.load_settings()
        self.assertEqual((st["yaw"], st["sy"], st["fit"]), (1.0, 0.8, "one"))
        self.run_cli("fit", "cycle")
        st = self.m.load_settings()
        self.assertEqual((st["yaw"], st["fit"]), (-3.0, "two"))
        self.assertEqual(self.run_cli("fit", "nope"), 2)
        self.assertEqual(self.m.dash_buttons()[-1], ("Fit", "two", False))
        self.assertEqual(dash.hit(dash.GAP + 5 * (dash.BW + dash.GAP) + 10, 6), 5)

    def test_capture_button_and_hint(self):
        self.assertNotIn("Capture", [b[0] for b in self.m.dash_buttons()])
        with self.m.settings_changed() as st:
            st["capture"] = True
        self.assertNotIn("Capture", [b[0] for b in self.m.dash_buttons()])     # lab only
        self.run_cli("hint", "not", "for", "users")
        self.assertIsNone(self.m.read_hint())
        self.run_cli("lab", "on")
        self.assertEqual(self.m.dash_buttons()[-1], ("Capture", "no collector", False))
        open(os.path.join(self.m.run_dir(), "calibd.alive"), "w").close()
        self.assertEqual(self.m.dash_buttons()[-1], ("Capture", "ready", False))
        self.assertEqual(self.run_cli("capture"), 0)
        self.assertEqual(self.m.dash_buttons()[-1], ("Capture", "busy", True))
        self.run_cli("hint", "both", "hands", "on", "the", "keys")
        self.assertEqual(self.m.read_hint(), "both hands on the keys")
        w, h, _ = dash.page(self.m.dash_buttons(), self.m.read_hint())
        self.assertEqual(h, dash.BH + 2 * dash.GAP + dash.HINT_H)
        self.run_cli("hint")
        self.assertIsNone(self.m.read_hint())

    def test_align_keeps_other_settings(self):
        self.run_cli("marks", "off")
        self.run_cli("align", "--yaw", "-4", "--pitch", "16")
        st = self.m.load_settings()
        self.assertEqual((st["yaw"], st["pitch"], st["marks"]), (-4.0, 16.0, False))
        self.run_cli("align", "--reset")
        self.assertEqual(self.m.load_settings()["yaw"], 0.0)

    def test_external_depth_freshness(self):
        p = os.path.join(self.m.run_dir(), "depth")
        self.assertIsNone(self.m.external_depth())
        with open(p, "w") as fh:
            fh.write("0.8\n")
        self.assertAlmostEqual(self.m.external_depth(), 0.8)
        old = time.time() - 5
        os.utime(p, (old, old))
        self.assertIsNone(self.m.external_depth())          # stale: the room distance takes over
        st = dict(self.m.DEFAULTS, depth="external")
        self.assertEqual(self.m.depth_of(st, None), self.m.DEPTHS["room"])

    def test_pose_centres_the_picture_on_the_axis(self):
        st = dict(self.m.DEFAULTS)
        x, y, z, yaw, pitch, roll, w, aspect = self.m.panel_pose(st, 2.0)
        self.assertAlmostEqual(w, 2 * 2.0 * math.tan(math.radians(56) / 2), places=6)
        self.assertAlmostEqual(z, -2.0, places=6)
        self.assertLess(y, 0)                                # lowered by half the number strip
        x, y, z, yaw, pitch, roll, w, aspect = self.m.panel_pose(dict(st, yaw=10.0), 2.0)
        self.assertGreater(x, 0)                             # + yaw = to the right
        self.assertEqual(yaw, -10.0)
        *_, aspect = self.m.panel_pose(dict(st, sy=0.8), 2.0)
        self.assertAlmostEqual(aspect, 1.25)                 # squashed: texels wider than tall

    def test_hook_gets_the_state(self):
        out = os.path.join(self.home, "hook.out")
        os.makedirs(self.m.CONFIG, exist_ok=True)
        with open(self.m.HOOK, "w") as fh:
            fh.write(f"#!/bin/sh\necho \"$HEATLAYER_ON $HEATLAYER_MARKS $HEATLAYER_DEPTH\" > {out}\n")
        os.chmod(self.m.HOOK, 0o755)
        self.run_cli("marks", "off")
        for _ in range(50):
            if os.path.exists(out) and open(out).read():
                break
            time.sleep(0.05)
        self.assertEqual(open(out).read().split(), ["0", "0", "room"])

    def test_view_runs_from_a_recording_and_cleans_up(self):
        self.assertEqual(self.run_cli("show", "--from", self._rec(), "--no-overlay"), 0)
        d = self.m.run_dir()
        self.assertTrue(os.path.exists(os.path.join(d, "panel.rgba.pose")))
        self.assertEqual(self.run_cli("stop"), 0)
        for name in ("panel.rgba", "panel.rgba.pose", "show.pid"):
            self.assertFalse(os.path.exists(os.path.join(d, name)), name)

    def _rec(self):
        rec = os.path.join(self.home, "syn.p2rec")
        with open(rec, "wb") as fh:
            p2.write_header(fh)
            for k in range(10):
                p2.write_frame(fh, self._frame_bytes(), k / 25)
        return rec

    def test_tap_reads_the_running_view(self):
        # autoalign needs thermal frames while the view holds the camera: the view feeds tap.p2 while tapped
        self.assertEqual(self.run_cli("show", "--from", self._rec(), "--no-overlay"), 0)
        try:
            r = subprocess.run([sys.executable, os.path.join(ROOT, "bin", "heatlayer"), "tap", "-n", "3",
                                "--fps", "20"], capture_output=True, env=os.environ, timeout=20)
            self.assertEqual(r.returncode, 0, r.stderr)
            got = list(p2.read_rec(__import__("io").BytesIO(r.stdout)))
            self.assertEqual(len(got), 3)
            self.assertEqual(len(got[0][1]), p2.FRAME)
            self.assertLess(abs(got[-1][0] - time.monotonic()), 5)       # headset-monotonic times
        finally:
            self.assertEqual(self.run_cli("stop"), 0)
        d = self.m.run_dir()
        self.assertFalse(os.path.exists(os.path.join(d, "tap.p2")))

    def test_a_second_view_cannot_break_the_first(self):
        rec = self._rec()
        self.assertEqual(self.run_cli("show", "--from", rec, "--no-overlay"), 0)
        pid = self.m.show_pid()
        self.assertTrue(pid and pid > 0)
        r = subprocess.run([sys.executable, os.path.join(ROOT, "bin", "heatlayer"), "_show", "--from", rec,
                            "--no-overlay"], capture_output=True, text=True, env=os.environ)
        self.assertEqual(r.returncode, 3, r.stderr)               # refused: one view at a time
        self.assertEqual(self.m.show_pid(), pid)                  # and the first one is still known
        self.assertEqual(self.run_cli("stop"), 0)
        self.assertIsNone(self.m.show_pid())

    def _fake_overlay(self, *lines):
        """A stand-in for heatlayer-overlay that prints the given lines, then waits to be stopped."""
        fake = os.path.join(self.home, "fake-overlay")
        with open(fake, "w") as fh:
            fh.write("#!/bin/sh\n" + "".join(f"echo '{ln}'\n" for ln in lines) + "exec sleep 60\n")
        os.chmod(fake, 0o755)
        return fake

    def _view_with_overlay(self, fake, idle_off_min):
        self.m.save_settings(dict(self.m.load_settings(), idle_off_min=idle_off_min))
        env = dict(os.environ, HEATLAYER_OVERLAY=fake)
        p = subprocess.Popen([sys.executable, os.path.join(ROOT, "bin", "heatlayer"), "_show", "--from",
                              self._rec()], env=env, stdout=subprocess.DEVNULL, stderr=subprocess.PIPE, text=True)
        return p

    def test_standby_turns_the_view_off(self):
        # the camera clicks its shutter whenever something reads it: a view left on with the headset off must end
        p = self._view_with_overlay(self._fake_overlay("ready heatlayer.panel 256x214", "standby 1"), 0.01)
        try:
            p.wait(timeout=10)
        except subprocess.TimeoutExpired:
            p.kill()
            self.fail("the view did not stop in SteamVR standby")
        self.assertIn("standby", p.stderr.read())
        self.assertIsNone(self.m.show_pid())

    def test_in_use_view_stays_on(self):
        p = self._view_with_overlay(self._fake_overlay("ready heatlayer.panel 256x214", "standby 1",
                                                       "standby 0"), 0.01)
        try:
            with self.assertRaises(subprocess.TimeoutExpired):
                p.wait(timeout=2)
        finally:
            p.terminate()
            p.wait(timeout=10)

    def test_a_killed_view_leaves_nothing_behind(self):
        self.assertEqual(self.run_cli("show", "--from", self._rec(), "--no-overlay"), 0)
        pid = self.m.show_pid()
        os.kill(pid, 9)
        time.sleep(0.3)
        d = self.m.run_dir()
        self.assertTrue(os.path.exists(os.path.join(d, "panel.rgba")))    # left by the kill...
        self.assertIsNone(self.m.show_pid())                               # ...seen as off, and cleaned
        for name in self.m.LIVE_FILES:
            self.assertFalse(os.path.exists(os.path.join(d, name)), name)

    def test_an_unreadable_settings_file_is_kept_aside(self):
        os.makedirs(self.m.CONFIG, exist_ok=True)
        with open(self.m.SETTINGS, "w") as fh:
            fh.write('{"yaw": -4.1, ')                             # torn
        self.run_cli("marks", "off")
        self.assertTrue(os.path.exists(self.m.SETTINGS + ".bad"))
        self.assertIn('"yaw": -4.1', open(self.m.SETTINGS + ".bad").read())
        self.assertFalse(self.m.load_settings()["marks"])

    @staticmethod
    def _frame_bytes():
        raw = bytearray(p2.FRAME)
        for i in range(p2.W * p2.H):
            struct.pack_into("<H", raw, p2.PIC + 2 * i, int((294.15 + (i % 7)) * 64))
        return bytes(raw)


class Install(unittest.TestCase):
    """install.sh and --uninstall in a throwaway home, with stand-ins for g++, systemctl and SteamVR's files."""

    def test_install_update_uninstall(self):
        t = tempfile.mkdtemp()
        try:
            home, stub, vr = os.path.join(t, "home"), os.path.join(t, "stub"), os.path.join(t, "steamvr")
            for d in (home, stub, os.path.join(vr, "bin", "linuxarm64"), os.path.join(vr, "hdr")):
                os.makedirs(d)
            open(os.path.join(vr, "bin", "linuxarm64", "libopenvr_api.so"), "w").close()
            open(os.path.join(vr, "hdr", "openvr.h"), "w").close()
            log = os.path.join(t, "calls")
            for name, body in (("g++", 'out=""; while [ $# -gt 0 ]; do [ "$1" = -o ] && out=$2; shift; done; '
                                       'printf "#!/bin/sh\\n" > "$out"; chmod +x "$out"'),
                               ("systemctl", f'echo "systemctl $*" >> {log}')):
                with open(os.path.join(stub, name), "w") as fh:
                    fh.write("#!/bin/sh\n" + body + "\n")
                os.chmod(os.path.join(stub, name), 0o755)
            env = dict(os.environ, HOME=home, PATH=stub + ":/usr/bin:/bin", STEAMVR=vr,
                       OPENVR_HEADERS=os.path.join(vr, "hdr"))
            env.pop("XDG_CONFIG_HOME", None)
            for _ in range(2):                                   # install, then update in place
                r = subprocess.run([os.path.join(ROOT, "install.sh")], env=env, capture_output=True, text=True)
                self.assertEqual(r.returncode, 0, r.stderr)
            share = os.path.join(home, ".local", "share", "heatlayer")
            for p in ("bin/heatlayer", "lib/p2thermal.py", "lib/uvclite.py", "lib/thermaldash.py", "heatlayer-overlay",
                      "share/camera-default.json"):
                self.assertTrue(os.path.exists(os.path.join(share, p)), p)
                self.assertFalse(os.path.islink(os.path.join(share, p)), p)
            self.assertTrue(os.path.islink(os.path.join(home, ".local", "bin", "heatlayer")))
            self.assertIn("enable heatlayer-dash.service", open(log).read())
            run = os.path.join(t, "run")                         # the installed copy finds its shipped camera model
            os.makedirs(run)
            env2 = dict(env, XDG_RUNTIME_DIR=run)
            env2.pop("HEATLAYER_DEFAULT_CAMERA", None)
            r = subprocess.run([os.path.join(home, ".local", "bin", "heatlayer"), "status"], env=env2,
                               capture_output=True, text=True)
            self.assertEqual(r.returncode, 0, r.stderr)
            got = json.loads(r.stdout)
            self.assertEqual((got["camera"]["ok"], got["camera"]["source"], got["model_in_use"]),
                             (True, "default", "camera"))
            self.assertEqual(os.path.realpath(got["camera"]["path"]),
                             os.path.realpath(os.path.join(share, "share", "camera-default.json")))
            self.assertTrue(os.path.exists(os.path.join(share, "uninstall.sh")))
            cfg = os.path.join(home, ".config", "heatlayer")
            os.makedirs(cfg)
            open(os.path.join(cfg, "view.json"), "w").write(json.dumps({"yaw": 3.0}))
            r = subprocess.run([os.path.join(ROOT, "install.sh"), "--uninstall"], env=env, capture_output=True, text=True)
            self.assertEqual(r.returncode, 0, r.stderr)
            self.assertFalse(os.path.exists(share))
            self.assertFalse(os.path.lexists(os.path.join(home, ".local", "bin", "heatlayer")))
            self.assertFalse(os.path.exists(os.path.join(home, ".config", "systemd", "user", "heatlayer-dash.service")))
            self.assertTrue(os.path.exists(os.path.join(cfg, "view.json")))   # settings are the user's: kept
            self.assertIn("disable --now heatlayer-dash.service", open(log).read())
            # installed again, then removed by the copy in share with --purge: nothing of ours is left in the home
            r = subprocess.run([os.path.join(ROOT, "install.sh")], env=env, capture_output=True, text=True)
            self.assertEqual(r.returncode, 0, r.stderr)
            r = subprocess.run([os.path.join(share, "uninstall.sh"), "--purge"], env=env, capture_output=True,
                               text=True)
            self.assertEqual(r.returncode, 0, r.stderr)
            left = [os.path.relpath(os.path.join(dp, f), home) for dp, dn, fn in os.walk(home) for f in fn + dn]
            self.assertEqual([x for x in left if "heatlayer" in x or "systemd" in x], [], left)
            self.assertEqual(subprocess.run([os.path.join(ROOT, "uninstall.sh"), "--bogus"], env=env,
                                            capture_output=True).returncode, 2)
        finally:
            shutil.rmtree(t)


if __name__ == "__main__":
    unittest.main()
