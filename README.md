# heatlayer

Thermal vision on the Steam Frame: an InfiRay P2 Pro thermal camera on the front of the headset, its heat picture
laid over passthrough and lined up with the room.

![A cat in an open suitcase, a stove and a Christmas tree, seen as heat over the headset's passthrough](docs/media/heatlayer-reel.gif)

![Two people waving, seen as heat over the headset's passthrough, with the subtitle "Wave to the folks on the GitHub!"](docs/media/heatlayer-wave.gif)

*The waving clip and the stove picture were recorded in the headset with an early version, before the room alignment
described below.*

![A stove still hot after use, glowing in the heat picture](docs/media/heatlayer-stove.jpg)

![The thermal camera in its printed mount on the front of the headset](docs/media/heatlayer-mount.jpg)

- A see-through, false-colour heat picture that stays on the room as you turn your head. Each eye gets its own
  picture, placed on the surfaces SteamVR sees, so warm things line up near and far.
- A white cross on the hottest spot, a cyan cross on the coldest, and min / max / centre readings in °C.
- A **Thermal** page in the SteamVR dashboard: four buttons, nothing to type once it is installed.
- Runs entirely on the headset, as your own user: no root, no kernel module, no account, no network.

## What you need

- A **Steam Frame** with Developer Mode on and SSH enabled (Settings → System), so you can get a shell on it once,
  to install. Two ways in:
  - **SSH** from another computer: `ssh steamos@<headset-ip>` (`steamos` is the default user, per Valve's developer
    docs). If it asks for a password you never set, set one first with `passwd` in a terminal in desktop mode. Not
    checked on a freshly reset headset.
  - **A terminal on the headset itself**, in desktop mode (enter it from the dashboard each time; don't make it the
    startup session).
- An **InfiRay P2 Pro**, the USB-C version (it shows up as `0bda:5830`, "USB Camera").
- The **printed mount**, which holds the camera at the front centre of the visor (a remix of
  [Bonn Mounts](https://www.printables.com/model/1902859); print files on
  [Printables](https://www.printables.com/model/1972508) and
  [MakerWorld](https://makerworld.com/en/models/3892088))
- A **slim, straight USB-C extension** from the camera to the headset's USB-C port (the plug end must be no bigger
  than about 12 × 7 mm to fit the mount's slot). The one known to fit is the 1 ft CLEEFUN male-to-female extension.

**Power and charging.** The camera draws power from the headset: expect shorter battery life while it is plugged in.
Plugged straight in, the camera takes the headset's USB-C port, so the headset can't charge at the same time.
The build this was made on puts a small USB-C hub with power-delivery passthrough (AreMe 2-in-1) in front of the
camera, so a power pack or wall charger can feed the headset while the camera is connected. Charging through that
hub works in that build; other hubs have not been tried.

Extensions, hubs and splitters sit outside the USB-C specification, so use them at your own risk. Use parts from
reputable makers, watch the headset's charging and temperature, and unplug if anything gets warm.

## Install

On the headset, over SSH or in a terminal on it:

```sh
git clone https://github.com/arealjim/heatlayer
cd heatlayer
./install.sh
```

It builds one small program with the headset's own compiler (a few seconds) and installs everything in your home
folder, where SteamOS updates leave it alone. Checked on SteamOS 0.5.11 with SteamVR 2.19.5 (December 2026).

What the build needs, all of which came with SteamOS 0.5.11 on the headset: `g++`, the OpenVR headers from SteamVR's
own `hellovr_vulkan_linux` sample, and `libEGL`, `libGLESv2` and `libgbm`. If `install.sh` says one is missing,
don't try to install it yourself (that means unlocking the read-only system, which an OS update undoes and which
can break the headset): open an issue with the output of `install.sh` instead.

- Update: `git pull && ./install.sh`
- Uninstall: `./uninstall.sh` (your settings in `~/.config/heatlayer/` are kept); `./uninstall.sh --purge`
  removes them too

## Use

Plug in the camera. In the headset, open the SteamVR dashboard and choose the **Thermal** page.

| Button | What it does |
|---|---|
| **Thermal** | heat view on / off |
| **Crosshairs** | hottest / coldest crosses on / off |
| **Readouts** | min / max / centre numbers on / off |
| **Nudge** | arrows that turn the heat picture a quarter degree at a time until it lines up with the room; Reset goes back to the shipped calibration |

The same from a shell. If your shell says `heatlayer: command not found`, use `~/.local/bin/heatlayer`, or add
`export PATH="$HOME/.local/bin:$PATH"` to `~/.bashrc`.

```sh
heatlayer toggle            # on / off
heatlayer marks off         # crosshairs: on | off | toggle
heatlayer readout off       # numbers:    on | off | toggle
heatlayer nudge             # line the picture up with the room
heatlayer status            # on?, frame rate, last reading, which camera model
heatlayer --help            # every command
```

## Your mount

heatlayer ships a camera model made for the printed mount: the P2 Pro at the front centre of the visor, angled
about 16° down. Mounted like that, the heat should line up closely with no setup (the model was fitted on one
headset and one mount).

If the picture sits a little off (every print and every fit differs slightly), use **Nudge**.

If your camera sits somewhere else entirely, describe it in `~/.config/heatlayer/camera.json` (lens and position;
the format is in [docs/camera-json.md](docs/camera-json.md)). Your file always wins over the shipped one; delete it
to go back. `heatlayer status` says which one is in use and, if yours cannot be used, why.

## Developer mode

`heatlayer developer on` adds more buttons to the Thermal page (Depth, Stereo, Anchor, Model, and Fit and Capture
when they apply) and a hint line under them; `heatlayer developer off` hides them again. They exist for
calibration work: Capture asks a calibration collector for a capture, and that collector is not part of this
release, so the button shows "no collector". `tint`, `swap-eyes`, `align`, `depth` and `fit` are developer verbs
too (`heatlayer --help`). An optional native speed-up for reading the camera is not included either; without it
the Python path runs, and `heatlayer status` says which. Normal use needs none of this.

## Safety

- **It covers part of your passthrough.** The heat picture sits over roughly the middle 52° × 42° of your view,
  freezes for about a second when the camera recalibrates, and is placed 5 m out where SteamVR has no surface. Any
  of that can hide or misplace a real obstacle. Stay put or move slowly in a cleared space while it is on. Don't
  walk around, use stairs or drive relying on the overlay; turn it off first.
- **Secure the cable.** Route it along the strap and clip it there, with some slack at both ends, so it can't snag
  on anything. If it does catch, the plug should pull out rather than the headset being pulled.
- **Never aim the camera at the sun or a laser.** It damages the sensor.

## Good to know

- Every so often the camera recalibrates itself: a soft click, and the picture freezes for about a second. It
  happens more while the camera warms up.
- Where SteamVR has no surface (far away, or a hole in its room mesh), the picture is placed 5 m out.
- Only one program can read the camera at a time.

## What it is not

- **Unofficial.** Not made, endorsed or supported by Valve or by InfiRay. Steam Frame and SteamVR are Valve's
  trademarks; InfiRay and P2 Pro are InfiRay's.
- **Not a measuring instrument.** InfiRay's datasheet gives the P2 Pro's accuracy as ±2 °C or ±2 % of the reading,
  whichever is greater. heatlayer shows the camera's own temperature stream with no emissivity or distance
  correction, so shiny, distant or small things can read further off than that. Trust differences more than
  absolute numbers.
- **Not for decisions that matter.** Do not use it for electrical, medical, fire or safety decisions.
- **Room alignment rests on an undocumented SteamVR interface.** heatlayer reads the room-depth mesh SteamVR uses
  for passthrough, using the types in Valve's published `openvr_capi.h` and the queue names FramePort published
  (see [CREDITS.md](CREDITS.md)). Valve does not document it, so a SteamVR update can break the depth alignment. If that happens
  heatlayer falls back to a flat picture in front of you, and the rest keeps working.

## Privacy

- It stores nothing but its settings (`~/.config/heatlayer/`). The live picture and its logs are kept in memory
  only (`$XDG_RUNTIME_DIR`), removed when the view stops and gone at logout.
- It sends nothing: no network connections, no telemetry, no update checks; install and uninstall don't touch the network either.
- It records nothing unless you ask it to: `grab` and `record` write thermal frames to a file you name, `tap`
  streams them to whatever you pipe it into, and `render` turns a recording you already made into a PNG.
- **The no-record switch.** Set `HEATLAYER_NO_RECORD=1`, or create an empty file named `no-record` in
  `~/.config/heatlayer/`, and `grab`, `record` and `tap` refuse. The live view keeps working.

A thermal camera can show things people do not expect to be visible: body heat through thin clothing, where
someone was just sitting, a warm hand print on a door. Be considerate of the people around you, and ask before
you point it at someone. A recording holds body-heat images of whoever was in view: get their consent before you
record people.

## Support

Best effort, by one person, in spare time. Issues are welcome; bug reports with `heatlayer status` output help
most. Out of scope: other thermal cameras, other headsets, and PC-VR.

## Credits and licence

MIT, see [LICENSE](LICENSE). The published work this builds on, and what each piece contributed, is in
[CREDITS.md](CREDITS.md).

---

Made with help from Claude.
