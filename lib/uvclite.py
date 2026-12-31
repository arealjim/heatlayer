# SPDX-License-Identifier: MIT
"""uvclite — a userspace UVC 1.x grabber on libusb-1.0 through ctypes. No kernel driver, no pip, no root.

Why it exists: the Steam Frame's kernel is built
without media USB support (CONFIG_MEDIA_USB_SUPPORT unset, so no uvcvideo and no /dev/video for a USB camera), and
the headset has neither pyusb nor numpy. It does ship /usr/lib/libusb-1.0.so.0, and a USB node is root:input 0660
with the steamos user in `input`, so a plain user process can drive a UVC camera itself.

Scope: uncompressed formats over an isochronous endpoint (what the InfiRay P2 offers); bulk is not done.

    with UvcCam(0x0bda, 0x5830, fmt=1, frame=2, interval=400000) as cam:
        for t, frame in cam.frames(n=25):     # t = time.time() at the frame's last packet; frame = bytes
            ...

The camera's own descriptor sets the frame size: `cam.frame_bytes` (w * h * 2 for YUY2). A frame that arrives short
or flagged with the UVC error bit is dropped and counted in `cam.stats`.

Native path: OPT-IN with HEATLAYER_NATIVE_USB=1 and a native build (thermalnative.py); off by default.
`cam.native` says which ran.
"""
import ctypes as C
import fcntl
import os
import struct
import time

import thermalnative

LIBUSB_TRANSFER_TYPE_ISOCHRONOUS = 1
LIBUSB_TRANSFER_COMPLETED = 0
LIBUSB_TRANSFER_CANCELLED = 3
LIBUSB_TRANSFER_NO_DEVICE = 5

CB = C.CFUNCTYPE(None, C.c_void_p)


class _IsoDesc(C.Structure):
    _fields_ = [("length", C.c_uint), ("actual_length", C.c_uint), ("status", C.c_int)]


class _Transfer(C.Structure):
    """struct libusb_transfer up to num_iso_packets. The iso descriptors follow at num_iso_packets' end (offset 60 on
    LP64), NOT at sizeof(): ctypes pads this struct to 64, the C flexible array does not."""
    _fields_ = [("dev_handle", C.c_void_p), ("flags", C.c_uint8), ("endpoint", C.c_ubyte), ("type", C.c_ubyte),
                ("timeout", C.c_uint), ("status", C.c_int), ("length", C.c_int), ("actual_length", C.c_int),
                ("callback", CB), ("user_data", C.c_void_p), ("buffer", C.c_void_p), ("num_iso_packets", C.c_int)]


ISO_OFF = _Transfer.num_iso_packets.offset + C.sizeof(C.c_int)


class _Timeval(C.Structure):
    _fields_ = [("tv_sec", C.c_long), ("tv_usec", C.c_long)]


def _lib():
    lib = C.CDLL("libusb-1.0.so.0")
    lib.libusb_open_device_with_vid_pid.restype = C.c_void_p
    lib.libusb_open_device_with_vid_pid.argtypes = [C.c_void_p, C.c_uint16, C.c_uint16]
    lib.libusb_alloc_transfer.restype = C.c_void_p
    lib.libusb_alloc_transfer.argtypes = [C.c_int]
    for f in ("libusb_submit_transfer", "libusb_cancel_transfer"):
        getattr(lib, f).argtypes = [C.c_void_p]
    lib.libusb_free_transfer.argtypes = [C.c_void_p]
    lib.libusb_control_transfer.argtypes = [C.c_void_p, C.c_uint8, C.c_uint8, C.c_uint16, C.c_uint16, C.c_void_p,
                                            C.c_uint16, C.c_uint]
    for f in ("libusb_claim_interface", "libusb_release_interface", "libusb_set_auto_detach_kernel_driver",
              "libusb_kernel_driver_active"):
        getattr(lib, f).argtypes = [C.c_void_p, C.c_int]
    lib.libusb_set_interface_alt_setting.argtypes = [C.c_void_p, C.c_int, C.c_int]
    lib.libusb_close.argtypes = [C.c_void_p]
    lib.libusb_exit.argtypes = [C.c_void_p]
    lib.libusb_handle_events_timeout.argtypes = [C.c_void_p, C.POINTER(_Timeval)]
    lib.libusb_error_name.restype = C.c_char_p
    return lib


def parse_config(desc):
    """Raw configuration descriptor bytes -> {(iface, alt): [(ep_addr, attrs, bytes_per_microframe)]} plus the
    VideoStreaming frame list [(iface, format_index, frame_index, w, h)]. Pure; tested on a recorded descriptor."""
    alts, frames, i, cur, vs = {}, [], 0, None, False
    while i + 2 <= len(desc):
        ln, ty = desc[i], desc[i + 1]
        if ln < 2:
            break
        d = desc[i:i + ln]
        if ty == 4 and ln >= 9:                       # INTERFACE
            cur, vs = (d[2], d[3]), d[5] == 14 and d[6] == 2      # class Video, subclass VideoStreaming
            alts.setdefault(cur, [])
        elif ty == 5 and ln >= 7 and cur:             # ENDPOINT
            w = struct.unpack_from("<H", d, 4)[0]
            alts[cur].append((d[2], d[3], (w & 0x7FF) * (1 + ((w >> 11) & 3))))
        elif ty == 0x24 and ln >= 9 and vs and d[2] in (5, 7):   # CS_INTERFACE, VS FRAME_UNCOMPRESSED / MJPEG
            frames.append((cur[0], None, d[3], *struct.unpack_from("<HH", d, 5)))
        i += ln
    return alts, frames


PROBE = struct.Struct("<HBBIHHHHHII")             # UVC 1.0 probe/commit, 26 bytes


class UsbError(RuntimeError):
    pass


GATE_DIR = os.environ.get("USB_GATE_DIR") or "/run/usb-gate"      # env: tests


class PortGate:
    """Optional: a camera whose hub port is OFF while nobody reads it. A root udev helper (where one is installed)
    writes GATE_DIR/<vid>:<pid>, one line: the sysfs folder of the camera's hub port, whose `disable` file this user
    may write. A reader holds a shared lock on that file while it uses the camera, so the helper leaves the port on;
    the last reader out switches it off. No such file = nothing here does anything."""

    def __init__(self, vid, pid):
        self.path, self.fd, self.port = os.path.join(GATE_DIR, f"{vid:04x}:{pid:04x}"), None, None

    def _set(self, v):
        with open(os.path.join(self.port, "disable"), "w") as f:
            f.write(v)

    def _ready(self):
        """The camera is enumerated and its /dev/bus/usb node is ours to open (udev has set the rights)."""
        try:
            bus, dev = (int(open(os.path.join(self.port, "device", k)).read()) for k in ("busnum", "devnum"))
        except (OSError, ValueError):
            return False
        return os.access(f"/dev/bus/usb/{bus:03d}/{dev:03d}", os.R_OK | os.W_OK)

    def on(self, wait=6.0):
        try:
            self.fd = os.open(self.path, os.O_RDONLY | os.O_CLOEXEC)
        except OSError:
            return
        fcntl.flock(self.fd, fcntl.LOCK_SH)
        try:
            self.port = os.pread(self.fd, 4096, 0).decode().strip()
            if open(os.path.join(self.port, "disable")).read().strip() != "0":
                self._set("0")
        except OSError:                                # the hub is gone, or no rights: open() says what is missing
            return
        t0 = time.monotonic()
        while not self._ready() and time.monotonic() - t0 < wait:
            time.sleep(0.05)

    def off(self):
        if self.fd is None:
            return
        fd, self.fd = self.fd, None
        try:
            fcntl.flock(fd, fcntl.LOCK_UN)
            fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)      # refused = another reader still has the camera
            self.port = os.pread(fd, 4096, 0).decode().strip()  # a re-plug may have moved it
            self._set("1")
        except OSError:
            pass
        finally:
            os.close(fd)


class UvcCam:
    def __init__(self, vid, pid, fmt=1, frame=1, interval=None, vs_iface=1, ntransfers=8, npackets=32):
        self.vid, self.pid, self.fmt, self.frame, self.interval = vid, pid, fmt, frame, interval
        self.vs, self.ntr, self.npk = vs_iface, ntransfers, npackets
        self.lib, self.ctx, self.h = _lib(), C.c_void_p(), None
        self.stats = dict(frames=0, short=0, err=0, hdr=0, packets=0, empty=0, dropped=0)
        self._xfers, self._bufs, self._live = [], [], 0
        self._cb = CB(self._on_xfer)
        self._acc, self._fid, self._bad, self._out, self._stop, self._gone = bytearray(), None, False, [], False, False
        self._nat, self.native = None, False
        self.gate = PortGate(vid, pid)

    # ---- setup / teardown
    def _ck(self, r, what):
        if r < 0:
            raise UsbError(f"{what}: {self.lib.libusb_error_name(r).decode()}")
        return r

    def _ctrl(self, rt, req, val, idx, data_or_len, timeout=1000):
        if isinstance(data_or_len, int):
            buf = C.create_string_buffer(data_or_len)
            n = self._ck(self.lib.libusb_control_transfer(self.h, rt, req, val, idx, buf, data_or_len, timeout), "control")
            return buf.raw[:n]
        buf = C.create_string_buffer(bytes(data_or_len), len(data_or_len))
        return self._ck(self.lib.libusb_control_transfer(self.h, rt, req, val, idx, buf, len(data_or_len), timeout), "control")

    def open(self):
        self.gate.on()
        try:
            return self._open()
        except BaseException:
            self.close()                               # `with` never reaches __exit__ when open fails
            raise

    def _open(self):
        self._ck(self.lib.libusb_init(C.byref(self.ctx)), "init")
        self.h = self.lib.libusb_open_device_with_vid_pid(self.ctx, self.vid, self.pid)
        if not self.h:
            raise UsbError(f"no {self.vid:04x}:{self.pid:04x} (unplugged, or no rw on its /dev/bus/usb node)")
        self.lib.libusb_set_auto_detach_kernel_driver(self.h, 1)
        cfg = self._ctrl(0x80, 6, 0x0200, 0, 4096)            # GET_DESCRIPTOR(CONFIGURATION)
        self.alts, self.frames_offered = parse_config(cfg)
        for iface in (0, self.vs):
            self._ck(self.lib.libusb_claim_interface(self.h, iface), f"claim {iface}")
        cur = PROBE.unpack(self._ctrl(0xA1, 0x81, 0x0100, self.vs, PROBE.size))     # GET_CUR probe
        want = list(cur)
        want[0], want[1], want[2] = 1, self.fmt, self.frame
        if self.interval:
            want[3] = self.interval
        self._ctrl(0x21, 0x01, 0x0100, self.vs, PROBE.pack(*want))                   # SET_CUR probe
        got = PROBE.unpack(self._ctrl(0xA1, 0x81, 0x0100, self.vs, PROBE.size))
        self._ctrl(0x21, 0x01, 0x0200, self.vs, PROBE.pack(*got))                    # SET_CUR commit
        self.probe = dict(zip(("hint", "format", "frame", "interval", "key", "pframe", "quality", "window", "delay",
                               "max_frame", "max_payload"), got))
        self.frame_bytes = got[9]
        need = got[10]
        cands = sorted((eps[0][2], alt) for (i, alt), eps in self.alts.items()
                       if i == self.vs and alt and eps and eps[0][2] >= need)
        if not cands:
            raise UsbError(f"no alt setting carries {need} bytes per microframe")
        self.pkt, self.alt = cands[0]
        self.ep = next(e for (i, a), eps in self.alts.items() if (i, a) == (self.vs, self.alt) for e, _, _ in eps)
        self._ck(self.lib.libusb_set_interface_alt_setting(self.h, self.vs, self.alt), "alt")
        return self

    def _submit_all(self):
        for _ in range(self.ntr):
            x = self.lib.libusb_alloc_transfer(self.npk)
            buf = C.create_string_buffer(self.pkt * self.npk)
            t = _Transfer.from_address(x)
            t.dev_handle, t.endpoint, t.type, t.timeout = self.h, self.ep, LIBUSB_TRANSFER_TYPE_ISOCHRONOUS, 0
            t.length, t.callback, t.buffer, t.num_iso_packets = self.pkt * self.npk, self._cb, C.addressof(buf), self.npk
            for d in (_IsoDesc * self.npk).from_address(x + ISO_OFF):
                d.length = self.pkt
            self._xfers.append(x)
            self._bufs.append(buf)
            self._ck(self.lib.libusb_submit_transfer(x), "submit")
            self._live += 1

    def _on_xfer(self, x):
        t = _Transfer.from_address(x)
        if t.status == LIBUSB_TRANSFER_COMPLETED:
            base = t.buffer
            for k, d in enumerate((_IsoDesc * t.num_iso_packets).from_address(x + ISO_OFF)):
                self.stats["packets"] += 1
                n = d.actual_length
                if d.status or n < 2:
                    self.stats["empty"] += 1
                    continue
                self._packet(C.string_at(base + k * self.pkt, n))
            if not self._stop:
                if self.lib.libusb_submit_transfer(x) == 0:
                    return
        elif t.status == LIBUSB_TRANSFER_NO_DEVICE:
            self._gone = True
        self._live -= 1

    def _packet(self, p):
        hl, fl = p[0], p[1]
        if hl > len(p) or hl < 2:
            self.stats["hdr"] += 1
            return
        fid = fl & 1
        if self._fid is not None and fid != self._fid and self._acc:
            self._finish()                                # FID toggled without an EOF: the old frame is done
        self._fid = fid
        if fl & 0x40:
            self._bad = True
        self._acc += p[hl:]
        if fl & 0x02:
            self._finish()

    def _finish(self):
        if self._bad:
            self.stats["err"] += 1
        elif len(self._acc) != self.frame_bytes:
            self.stats["short"] += 1
        else:
            self.stats["frames"] += 1
            self._out.append((time.time(), bytes(self._acc)))
        self._acc, self._bad = bytearray(), False

    def frames(self, n=None, timeout=5.0):
        """Yield (time, frame bytes) until n frames, a stop(), or `timeout` s with no frame (raises)."""
        L = thermalnative.lib() if not self._xfers and os.environ.get("HEATLAYER_NATIVE_USB") == "1" else None
        if L is not None:
            yield from self._frames_native(L, n, timeout)
            return
        if not self._xfers:
            self._submit_all()
        tv, got, last = _Timeval(0, 100000), 0, time.monotonic()
        while not self._stop and (n is None or got < n):
            self.lib.libusb_handle_events_timeout(self.ctx, C.byref(tv))
            if self._gone:
                raise UsbError("camera unplugged")
            while self._out and (n is None or got < n):
                last = time.monotonic()
                got += 1
                yield self._out.pop(0)
            if len(self._out) > 4:                         # a slow consumer gets the newest frames, not a backlog
                self.stats["dropped"] += len(self._out) - 2
                del self._out[:-2]
            if time.monotonic() - last > timeout:
                raise UsbError(f"no frame in {timeout:.0f} s ({self.stats})")

    def _frames_native(self, L, n, timeout):
        if self._nat is None:
            g = L.uvc_new(self.h, self.ep, self.pkt, self.ntr, self.npk, self.frame_bytes)
            if not g:
                raise UsbError("thermal_native: could not load libusb")
            self._nat, self.native = g, True
            r = L.uvc_submit(g)
            if r != 0:
                raise UsbError(f"submit: {self.lib.libusb_error_name(r).decode()}")
        buf, t, got, last = C.create_string_buffer(self.frame_bytes), C.c_double(), 0, time.monotonic()
        while not self._stop and (n is None or got < n):
            k = L.uvc_pump(self._nat, self.ctx, 100000, buf, self.frame_bytes, C.byref(t))
            if k < 0:
                self._gone = True
                self._sync_stats(L)
                raise UsbError("camera unplugged")
            if k:
                last = time.monotonic()
                got += 1
                self._sync_stats(L)
                yield t.value, buf.raw[:k]
            elif time.monotonic() - last > timeout:
                self._sync_stats(L)
                raise UsbError(f"no frame in {timeout:.0f} s ({self.stats})")

    def _sync_stats(self, L):
        a = (C.c_uint64 * 7)()
        L.uvc_stats(self._nat, a)
        self.stats.update(zip(("frames", "short", "err", "hdr", "packets", "empty", "dropped"), a))

    def stop(self):
        self._stop = True
        if self._nat:
            thermalnative.lib().uvc_stop(self._nat)

    def close(self):
        self._stop = True
        if self._nat:
            L = thermalnative.lib()
            self._sync_stats(L)
            if L.uvc_close(self._nat, self.ctx) > 0:      # transfers libusb kept: the grabber is leaked, not freed
                self.stats["unreturned"] = True
            self._nat = None
        if self.h:
            for x in self._xfers:
                self.lib.libusb_cancel_transfer(x)
            tv, t0 = _Timeval(0, 50000), time.monotonic()
            while self._live > 0 and time.monotonic() - t0 < 2:
                self.lib.libusb_handle_events_timeout(self.ctx, C.byref(tv))
            if self._live <= 0:                             # only free what libusb has handed back
                for x in self._xfers:
                    self.lib.libusb_free_transfer(x)
            self._xfers = []
            if not self._gone:
                self.lib.libusb_set_interface_alt_setting(self.h, self.vs, 0)   # alt 0 = the camera stops sending
                for iface in (self.vs, 0):
                    self.lib.libusb_release_interface(self.h, iface)
            self.lib.libusb_close(self.h)
            self.h = None
        if self.ctx:
            self.lib.libusb_exit(self.ctx)
            self.ctx = C.c_void_p()
        self.gate.off()

    def __enter__(self):
        return self.open()

    def __exit__(self, *a):
        self.close()
