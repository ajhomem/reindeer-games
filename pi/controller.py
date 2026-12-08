#!/usr/bin/env python3
"""Reindeer light controller for the Raspberry Pi touchscreen.

Talks to the bridge ESP32 on USB serial and serves a touch dashboard at
http://localhost:8080 (also reachable from a phone on the same network at
http://<pi-name>.local:8080).

    python3 controller.py              # find the bridge automatically
    python3 controller.py --port /dev/ttyUSB0
    python3 controller.py --demo       # fake reindeer, no hardware needed

Only needs python3-serial (sudo apt install python3-serial).
"""

import argparse
import base64
import collections
import glob
import hashlib
import hmac
import json
import logging
import logging.handlers
import os
import queue
import random
import re
import shutil
import signal
import struct
import subprocess
import sys
import threading
import time
import traceback
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

try:
    import numpy as np  # python3-numpy: only the camera mapping needs it
except ImportError:
    np = None

HERE = os.path.dirname(os.path.abspath(__file__))
STATIC = os.path.join(HERE, "static")
KNOWN_FILE = os.path.join(HERE, "nodes.json")
SCHED_FILE = os.path.join(HERE, "schedule.json")  # timed on / effect / off entries
OFFLINE_AFTER = 10.0  # seconds without a status message (statuses come every second; short radio blips are normal)
NEIGHBORS_STALE = 12.0  # seconds before a board's neighbour list is dropped (sent every 3 s)
FW_DIR = os.path.join(HERE, "firmware")       # newest node.bin / bridge.bin from the dashboard
KEY_FILE = os.path.join(HERE, "ota_key.txt")  # same text as RD_OTA_KEY in the sketches' ota_key.h
OTA_CHUNK = 200
OTA_ERRORS = {1: "wrong update key", 2: "image too big", 4: "flash write failed",
              5: "image damaged (checksum)", 6: "timed out", 8: "went back to the previous firmware"}
MAC_RE = re.compile(r"^([0-9A-F]{2}:){5}[0-9A-F]{2}$|^\*$")
FX_NAMES = ["Solid", "Breathe", "Rainbow", "Chase", "Twinkle", "Candy cane"]
ORDER_NAMES = ["GRBW", "RGBW", "WRGB", "RBGW", "GRB (no white)"]

# Connection / error log: logs/reindeer.log, rotated at 1 MB with 5 old files kept
LOG_DIR = os.path.join(HERE, "logs")
LOG_FILE = os.path.join(LOG_DIR, "reindeer.log")
LOG_KEEP = 400          # newest lines kept in memory for the dashboard
SUMMARY_EVERY = 1800.0  # seconds between status summary lines
NET_IFACES = ("wlan0", "eth0")  # the Pi's own network links, watched for drops


class EventLog:
    """Bridge, reindeer and network comings and goings, plus errors.

    Written to a rotating file that survives restarts and reboots, echoed to
    stdout (the systemd journal), and the newest lines kept for the dashboard.
    """

    def __init__(self, path=LOG_FILE):
        self.lock = threading.Lock()
        self.recent = collections.deque(maxlen=LOG_KEEP)
        self.log = logging.getLogger("reindeer")
        self.log.setLevel(logging.INFO)
        self.log.propagate = False
        self.path = None
        try:
            os.makedirs(os.path.dirname(path), exist_ok=True)
            self._load_tail(path)
            h = logging.handlers.RotatingFileHandler(path, maxBytes=1_000_000, backupCount=5, encoding="utf-8")
            h.setFormatter(logging.Formatter("%(asctime)s %(levelname)s %(message)s", "%Y-%m-%d %H:%M:%S"))
            self.log.addHandler(h)
            self.path = path
        except OSError as e:
            print(f"No log file ({e}); logging to the journal only", flush=True)

    def _load_tail(self, path):
        """Lines from before this start, so the dashboard shows what led up to a restart."""
        try:
            with open(path, encoding="utf-8", errors="replace") as f:
                lines = collections.deque(f, maxlen=LOG_KEEP)
        except OSError:
            return
        for ln in lines:
            p = ln.rstrip("\n").split(maxsplit=3)
            if len(p) < 4:
                continue
            try:
                t = time.mktime(time.strptime(p[0] + " " + p[1], "%Y-%m-%d %H:%M:%S"))
            except ValueError:
                continue
            self.recent.append({"t": t, "lvl": p[2], "msg": p[3]})

    def add(self, msg, lvl="INFO"):
        self.log.log(getattr(logging, lvl, logging.INFO), msg)
        print(f"{lvl} {msg}", flush=True)
        with self.lock:
            self.recent.append({"t": time.time(), "lvl": lvl, "msg": msg})

    def tail(self, n=LOG_KEEP):
        with self.lock:
            return list(self.recent)[-n:]


EV = None  # the EventLog, made in main()


def log_event(msg, lvl="INFO"):
    if EV:
        EV.add(msg, lvl)
    else:
        print(f"{lvl} {msg}", flush=True)


def fmt_secs(s):
    s = int(s)
    if s < 120:
        return f"{s} s"
    if s < 7200:
        return f"{s // 60} min"
    return f"{s // 3600} h {s % 3600 // 60} min"


# Node health reports (MSG_DIAG, firmware from Dec 6 2026 on)
RESET_NAMES = {0: "unknown", 1: "power on", 2: "reset pin", 3: "restart by firmware", 4: "crash",
               5: "interrupt watchdog", 6: "loop stuck (watchdog)", 7: "watchdog", 8: "deep sleep",
               9: "brownout (supply voltage dipped)", 10: "SDIO", 11: "USB", 12: "JTAG", 13: "eFuse",
               14: "power glitch", 15: "CPU lockup"}
RESET_BAD = {4, 5, 6, 7, 9, 14, 15}  # resets that mean something went wrong
CRUMB_NAMES = {1: "starting up", 2: "relaying messages", 3: "firmware update", 4: "pixel map",
               5: "handling commands", 6: "computing the effect", 7: "sending pixels to the strip",
               8: "sending messages", 9: "saving settings", 10: "buttons / serial",
               11: "its radio had been silent for over a minute (it restarted itself)"}


def reset_text(code, crumb=0):
    if crumb == 11:
        return "its radio had been silent for over a minute, so it restarted itself"
    t = RESET_NAMES.get(code, f"reason {code}")
    if crumb:
        t += f" while {CRUMB_NAMES.get(crumb, f'step {crumb}')}"
    return t


def node_signal(n):
    """Short signal description of a reindeer for the log."""
    parts = []
    if n.get("rssi") is not None:
        parts.append(f"rssi {n['rssi']} dBm")
    if n.get("nrssi") is not None:
        parts.append(f"it hears {n['nrssi']} dBm")
    if n.get("hops"):
        parts.append(f"{n['hops']} hops via {n.get('via') or '?'}")
    if n.get("up") is not None:
        parts.append(f"up {fmt_secs(n['up'])}")
    return ", ".join(parts) or "no signal info"

# Pixel map (see MapMsg in the firmware's protocol.h)
MAP_PER_MSG = 48
MAP_PARTS = 16
MAP_MAX = MAP_PER_MSG * MAP_PARTS
MAP_OFF = 0xFFFF
MAP_MAX_SECTIONS = 384         # an off section can need two anchors
MAP_MODES = ["path", "lr", "rl", "bt", "tb", "out", "in"]

# Scene chain (see SceneMsg in the firmware's protocol.h)
REINS_MAX_PIXELS = 600
SCENE_KEYS = ("reins", "chain", "drev", "rrev", "rbefore")  # kept per reindeer in nodes.json
SCENE_RETRY = 15.0  # seconds between automatic re-sends to a reindeer that has the wrong share


def map_crc(span, anchors):
    """CRC-16/CCITT the node computes over its map (rdMapCrc in protocol.h)."""
    data = struct.pack("<H", span) + b"".join(struct.pack("<HH", p, u) for p, u in anchors)
    crc = 0xFFFF
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) if crc & 0x8000 else crc << 1
            crc &= 0xFFFF
    return crc


def map_compute(px, size, taps, mode):
    """Turn the taps from the map setup into anchors for the node.

    taps has one entry per section of `size` pixels: [x, y] (0..1, where the
    section was tapped on the reindeer picture, y down) or None (hidden, kept
    dark). Each section's middle pixel gets a position u (0..65534) along the
    chosen direction; the node fills in the pixels between. Returns
    (anchors, span, u per section), span = length of the mapped line in pixels.
    """
    starts = list(range(0, px, size))
    if len(taps) != len(starts):
        raise ValueError("one tap per section needed")
    pts = [(float(t[0]), float(t[1])) if t else None for t in taps]
    on = [p for p in pts if p]
    if not on:
        raise ValueError("tap at least one section")

    # How much of the strip lies on top of itself: walking the taps in strip
    # order, a step to a spot tapped before adds nothing new.
    seen, total, uniq, path_u, prev = {}, 0.0, 0.0, [], None
    for p in pts:
        if p is None:
            path_u.append(None)
            continue
        key = (round(p[0], 4), round(p[1], 4))
        step = 0.0 if prev is None else ((p[0] - prev[0]) ** 2 + (p[1] - prev[1]) ** 2) ** 0.5
        total += step
        if key in seen:
            path_u.append(seen[key])
        else:
            base = max(seen.values(), default=0.0)
            v = base + step if seen else 0.0
            uniq += step if seen else 0.0
            seen[key] = v
            path_u.append(v)
        prev = p
    lit = sum(min(size, px - st) for st, p in zip(starts, pts) if p)
    span = max(1, round(lit * (uniq / total if total > 0 else 1.0)))

    xs, ys = [p[0] for p in on], [p[1] for p in on]
    cx, cy = (min(xs) + max(xs)) / 2, (min(ys) + max(ys)) / 2
    raw = []
    for p, pu in zip(pts, path_u):
        if p is None:
            raw.append(None)
            continue
        x, y = p
        raw.append({"path": pu, "lr": x, "rl": -x, "bt": -y, "tb": y,
                    "out": ((x - cx) ** 2 + (y - cy) ** 2) ** 0.5,
                    "in": -(((x - cx) ** 2 + (y - cy) ** 2) ** 0.5)}[mode])
    vals = [r for r in raw if r is not None]
    lo, hi = min(vals), max(vals)
    us = [None if r is None else (round((r - lo) / (hi - lo) * 65534) if hi > lo else 0) for r in raw]

    anchors = []
    for i, (st, u) in enumerate(zip(starts, us)):
        cnt = min(size, px - st)
        if u is None:
            anchors.append((st, MAP_OFF))
            continue
        if i > 0 and us[i - 1] is None:
            anchors.append((st, u))  # don't let the hidden part before reach into this one
        mid = st + (cnt - 1) // 2
        if not anchors or anchors[-1][0] < mid:
            anchors.append((mid, u))
    if len(anchors) > MAP_MAX:
        raise ValueError("too many sections")
    return anchors, span, us


# ---------------- camera mapping ----------------
# A USB webcam on the Pi (Logitech C922) watches the reindeer while each map
# section lights up in turn; the bright spot that appears is where that
# section is. Needs ffmpeg and python3-numpy (both on the Pi already).

CAM_DIR = os.path.join(HERE, "cam")   # camera pictures behind camera-made maps
CAM_W, CAM_H = 640, 360               # gray frames the scan looks at (16:9 like the camera)
CAM_EXPOSURES = [5, 15, 40, 100, 250]  # manual exposure steps, in 100 us (UVC units)
CAM_SCAN_EXP = 2                       # step the scan uses when the view is on auto
CAM_IDLE_STOP = 30.0                   # seconds without anyone looking before the camera stops
CAM_LIGHT_WAIT = 1.6                   # seconds to wait for a lit section to show
CAM_DARK_WAIT = 1.5                    # seconds to wait for it to go dark again


def bmp_gray(a):
    """8-bit gray picture as a BMP (any browser shows it; used by the demo camera)."""
    h, w = a.shape
    row = (w + 3) & ~3
    data = np.zeros((h, row), np.uint8)
    data[:, :w] = a[::-1]
    pal = bytes(v for i in range(256) for v in (i, i, i, 0))
    off = 14 + 40 + len(pal)
    return (struct.pack("<2sIHHI", b"BM", off + data.size, 0, 0, off)
            + struct.pack("<IiiHHIIiiII", 40, w, h, 1, 8, 0, data.size, 2835, 2835, 256, 0)
            + pal + data.tobytes())


class Camera:
    """The webcam, read through ffmpeg: colour JPEGs for the live view on the
    map screen and small gray frames for finding lit pixels. Runs only while
    someone looks at it or a scan is going."""

    def __init__(self):
        self.cv = threading.Condition()
        self.proc = None
        self.jpeg = None          # newest colour frame (JPEG bytes)
        self.ctype = "image/jpeg"
        self.gray = None          # newest gray frame (CAM_H x CAM_W uint8)
        self.seq = 0              # gray frames received
        self.ftime = 0.0          # when the newest gray frame arrived
        self.used = 0.0           # last time frames were wanted
        self.busy = False         # a scan is running: don't stop
        self.exp = None           # None = auto exposure, else index into CAM_EXPOSURES
        self.err = None
        self._dev, self._devt = None, 0.0
        threading.Thread(target=self._idle_stop, daemon=True, name="cam-idle").start()

    def device(self):
        if time.time() - self._devt > 5:
            self._devt = time.time()
            ids = sorted(glob.glob("/dev/v4l/by-id/*-video-index0"))
            self._dev = ids[0] if ids else None
        return self._dev

    def available(self):
        return np is not None and bool(shutil.which("ffmpeg")) and bool(self.device())

    def running(self):
        return self.proc is not None and self.proc.poll() is None

    def info(self):
        return {"have": self.available(), "live": self.running(), "exp": self.exp,
                "exps": len(CAM_EXPOSURES), "scanexp": CAM_SCAN_EXP, "err": self.err,
                "why": None if self.available() else
                ("python3-numpy missing" if np is None else "ffmpeg missing" if not shutil.which("ffmpeg")
                 else "no camera plugged into the Pi")}

    def want(self):
        """Keep the camera going; start it if needed. False if there is none."""
        self.used = time.time()
        with self.cv:
            if self.running():
                return True
            if not self.available():
                return False
            self._start(self.device())
            return True

    def _start(self, dev, mjpeg=True):
        r, w = os.pipe()
        cmd = ["ffmpeg", "-hide_banner", "-loglevel", "error", "-f", "v4l2"]
        if mjpeg:
            cmd += ["-input_format", "mjpeg"]
        cmd += ["-video_size", "1280x720", "-framerate", "30", "-i", dev,
                # live view: small JPEGs, 8 a second
                "-map", "0:v", "-vf", f"scale={CAM_W}:{CAM_H}", "-r", "8", "-c:v", "mjpeg", "-q:v", "6",
                "-f", "mjpeg", "pipe:1",
                # scan: every frame, gray, raw bytes
                "-map", "0:v", "-vf", f"scale={CAM_W}:{CAM_H},format=gray", "-f", "rawvideo", f"pipe:{w}"]
        try:
            p = subprocess.Popen(cmd, stdin=subprocess.DEVNULL, stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                                 pass_fds=(w,))
        except OSError as e:
            os.close(r)
            os.close(w)
            self.err = f"camera didn't start: {e}"
            return
        os.close(w)
        self.proc, self.err, self.jpeg, self.gray = p, None, None, None
        log_event(f"Camera on ({os.path.basename(dev)})")
        threading.Thread(target=self._read_jpeg, args=(p,), daemon=True, name="cam-jpeg").start()
        threading.Thread(target=self._read_gray, args=(p, r), daemon=True, name="cam-gray").start()
        threading.Thread(target=self._read_err, args=(p, dev, mjpeg), daemon=True, name="cam-err").start()
        threading.Thread(target=self._apply_exp, daemon=True).start()

    def _read_jpeg(self, p):
        buf = b""
        while True:
            chunk = p.stdout.read1(65536) if hasattr(p.stdout, "read1") else p.stdout.read(4096)
            if not chunk:
                return
            buf += chunk
            while True:
                s = buf.find(b"\xff\xd8")
                e = buf.find(b"\xff\xd9", s + 2) if s >= 0 else -1
                if e < 0:
                    if len(buf) > 4_000_000:
                        buf = b""
                    break
                self.jpeg = buf[s:e + 2]
                buf = buf[e + 2:]

    def _read_gray(self, p, fd):
        size = CAM_W * CAM_H
        with os.fdopen(fd, "rb", buffering=0) as f:
            while True:
                b = bytearray()
                while len(b) < size:
                    chunk = f.read(size - len(b))
                    if not chunk:
                        return
                    b += chunk
                with self.cv:
                    self.gray = np.frombuffer(bytes(b), np.uint8).reshape(CAM_H, CAM_W)
                    self.seq += 1
                    self.ftime = time.time()
                    self.cv.notify_all()

    def _read_err(self, p, dev, mjpeg):
        t0 = time.time()
        err = p.stderr.read().decode(errors="replace").strip().splitlines()
        p.wait()
        with self.cv:
            if self.proc is p:
                self.proc = None
            self.cv.notify_all()
        if p.returncode not in (0, -15, 255) and err:
            self.err = "camera stopped: " + err[-1][:160]
            log_event(f"Camera stopped: {' | '.join(err[-3:])}", "WARN")
            if mjpeg and time.time() - t0 < 5 and self.used > time.time() - 10:
                with self.cv:  # camera without MJPEG: let ffmpeg pick the format
                    if not self.running():
                        self._start(dev, mjpeg=False)
        else:
            log_event("Camera off")

    def _idle_stop(self):
        while True:
            time.sleep(5)
            if self.running() and not self.busy and time.time() - self.used > CAM_IDLE_STOP:
                try:
                    self.proc.terminate()
                except (OSError, AttributeError):
                    pass

    def set_exp(self, level):
        self.exp = level
        threading.Thread(target=self._apply_exp, daemon=True).start()

    def _apply_exp(self, level="cur"):
        """Exposure through v4l2-ctl. Auto for aiming; a fixed short one for the
        scan, so the camera doesn't brighten up while everything is dark."""
        level = self.exp if level == "cur" else level
        dev = self.device()
        if not dev or not shutil.which("v4l2-ctl"):
            return
        try:
            out = subprocess.run(["v4l2-ctl", "-d", dev, "--list-ctrls"], capture_output=True,
                                 text=True, timeout=5).stdout
        except (OSError, subprocess.SubprocessError):
            return
        names = set(re.findall(r"^\s*(\w+)\s+0x", out, re.M))
        pick = lambda *c: next((x for x in c if x in names), None)  # noqa: E731  (names differ by kernel)
        ae = pick("auto_exposure", "exposure_auto")
        et = pick("exposure_time_absolute", "exposure_absolute")
        pr = pick("exposure_dynamic_framerate", "exposure_auto_priority")
        steps = []
        if pr:
            steps.append(f"{pr}=0")  # keep 30 frames a second in the dark
        if ae:
            steps.append(f"{ae}={3 if level is None else 1}")
        if et and level is not None:
            steps.append(f"{et}={CAM_EXPOSURES[max(0, min(len(CAM_EXPOSURES) - 1, level))]}")
        for s in steps:  # one at a time: exposure time only takes once auto is off
            subprocess.run(["v4l2-ctl", "-d", dev, "-c", s], capture_output=True, timeout=5)

    def frame_after(self, t, timeout):
        """Next gray frame that arrived after time t (as float32), or None."""
        end = time.time() + timeout
        with self.cv:
            while self.ftime <= t or self.gray is None:
                left = end - time.time()
                if left <= 0 or not self.running():
                    return None
                self.cv.wait(min(left, 0.5))
            return self.gray.astype(np.float32)

    def snapshot(self):
        return self.jpeg, self.ctype


class DemoCamera(Camera):
    """Pretend camera for --demo: each reindeer is a loop of pixels in the
    picture, part of it hidden, and lights what the demo bridge was told."""

    def __init__(self, lit):
        self.lit = lit  # mac -> (start, n, when) from TST lines
        self.order = []
        super().__init__()
        self.ctype = "image/bmp"

    def device(self):
        return "demo"

    def available(self):
        return np is not None

    def running(self):
        return self.proc == "demo"

    def _apply_exp(self, level="cur"):
        pass

    def _start(self, dev, mjpeg=True):
        self.proc = "demo"
        threading.Thread(target=self._run, daemon=True, name="cam-demo").start()

    def _spot(self, mac, k, px):
        if mac not in self.order:
            self.order.append(mac)
        slot = self.order.index(mac)
        cx, cy = 130 + 190 * (slot % 3), 120 + 150 * (slot // 3 % 2)
        s = k / max(1, px)
        if 0.40 < s < 0.47:
            return None  # behind the reindeer
        a = 2 * np.pi * s
        return cx + 70 * np.cos(a) + 18 * np.cos(3 * a), cy + 55 * np.sin(a) * (1 + 0.3 * np.cos(a))

    def _run(self):
        yy, xx = np.mgrid[0:CAM_H, 0:CAM_W]
        rng = np.random.default_rng()
        last_jpeg = 0
        while self.running():
            img = rng.normal(14, 3, (CAM_H, CAM_W)).astype(np.float32)
            img[260:300, 40:120] += 60  # a porch light that stays on
            now = time.time()
            for mac, (st, n, when, px) in list(self.lit.items()):
                if now - when < 0.25:  # radio + strip delay
                    continue
                for k in range(st, min(st + n, px)):
                    p = self._spot(mac, k, px)
                    if p:
                        img += 220 * np.exp(-((xx - p[0]) ** 2 + (yy - p[1]) ** 2) / 8.0)
            g = np.clip(img, 0, 255).astype(np.uint8)
            with self.cv:
                self.gray, self.seq, self.ftime = g, self.seq + 1, time.time()
                self.cv.notify_all()
            if now - last_jpeg > 0.12:
                self.jpeg, last_jpeg = bmp_gray(g), now
            if time.time() - self.used > CAM_IDLE_STOP and not self.busy:
                self.proc = None
            time.sleep(1 / 15)


def cam_find_spot(d, thr):
    """Centre of the bright spot in a difference picture, or None."""
    peak = float(d.max())
    if peak < thr:
        return None
    y, x = np.unravel_index(int(d.argmax()), d.shape)
    r = 40  # look around the brightest point only, so a far reflection doesn't pull it away
    y0, y1, x0, x1 = max(0, y - r), min(CAM_H, y + r + 1), max(0, x - r), min(CAM_W, x + r + 1)
    win = d[y0:y1, x0:x1]
    m = win >= max(thr, peak * 0.5)
    if m.sum() < 2:
        return None  # a single hot pixel is noise
    w = win * m
    gy, gx = np.mgrid[y0:y1, x0:x1]
    tot = float(w.sum())
    return [float((gx * w).sum() / tot) / CAM_W, float((gy * w).sum() / tot) / CAM_H]


def cam_to_taps(pts):
    """Camera spots (0..1 of the frame) -> taps for map_compute (0..1 of a 4:3
    box around this reindeer) and that box (0..1 of the frame)."""
    on = [(p[0] * CAM_W, p[1] * CAM_H) for p in pts if p]
    xs, ys = [p[0] for p in on], [p[1] for p in on]
    x0, x1, y0, y1 = min(xs), max(xs), min(ys), max(ys)
    pad = 0.08 * max(x1 - x0, y1 - y0) + 10
    x0, x1, y0, y1 = x0 - pad, x1 + pad, y0 - pad, y1 + pad
    w, h = x1 - x0, y1 - y0
    if w / h < 4 / 3:
        x0, w = x0 - (h * 4 / 3 - w) / 2, h * 4 / 3
    else:
        y0, h = y0 - (w * 3 / 4 - h) / 2, w * 3 / 4
    taps = [None if not p else [round((p[0] * CAM_W - x0) / w, 4), round((p[1] * CAM_H - y0) / h, 4)] for p in pts]
    return taps, [round(x0 / CAM_W, 4), round(y0 / CAM_H, 4), round(w / CAM_W, 4), round(h / CAM_H, 4)]


class Hub:
    """Holds what we know about the bridge and nodes, and fans updates out to browsers."""

    def __init__(self):
        self.lock = threading.Lock()
        self.nodes = {}  # mac -> dict
        self.bridge = {"connected": False, "port": None, "mac": None, "last": 0}
        self.neighbors = {}  # reporting mac -> {"last": t, "hops": n, "n": {heard mac: dBm}}
        self.ota = {}        # mac -> {"state", "pct", "msg", "t"} for updates queued, running or ended
        self.ota_q = queue.Queue()   # (mac, kind) waiting to be updated
        self.ota_req = queue.Queue() # "oreq" messages for the running update
        self.ota_cur = None          # mac being updated now
        self.fw = {k: load_fw(k) for k in ("node", "bridge")}
        self.listeners = set()
        self.send_line = lambda line: None
        self.map_cv = threading.Condition(self.lock)  # woken by map reports
        self.cam = None              # Camera, set up in main()
        self.cam_state = {"state": "idle"}  # camera scan: idle / scanning / done / failed
        self.cam_cancel = threading.Event()
        self.cam_snap = None         # (bytes, content type) of the last scan's picture
        self._load_known()
        self.sched = Scheduler(self)

    def _load_known(self):
        try:
            with open(KNOWN_FILE) as f:
                for mac, info in json.load(f).items():
                    self.nodes[mac] = {"mac": mac, "name": info.get("name", mac[-5:]),
                                       "order": info.get("order", 0), "last": 0}
                    if isinstance(info.get("map"), dict):
                        self.nodes[mac]["map"] = info["map"]
                    for k in SCENE_KEYS:
                        if info.get(k) is not None:
                            self.nodes[mac][k] = info[k]
        except (OSError, ValueError):
            pass

    def _save_known(self):
        data = {m: {"name": n.get("name"), "order": n.get("order", 0),
                    **({"map": n["map"]} if n.get("map") else {}),
                    **{k: n[k] for k in SCENE_KEYS if n.get(k) is not None}} for m, n in self.nodes.items()}
        tmp = KNOWN_FILE + ".tmp"
        try:
            with open(tmp, "w") as f:
                json.dump(data, f, indent=1)
            os.replace(tmp, KNOWN_FILE)
        except OSError:
            pass

    def snapshot(self):
        now = time.time()
        with self.lock:
            nodes = []
            layout = self.scene_layout()
            for n in self.nodes.values():
                d = dict(n)
                d["online"] = now - n.get("last", 0) < OFFLINE_AFTER
                d["ago"] = round(now - n["last"], 1) if n.get("last") else None
                # Does the reindeer use the map saved here? ("on", "none", "differs", None = not reported)
                ms, mp = n.get("mapst"), n.get("map")
                d["mapok"] = None if ms is None else (
                    ("on" if ms.get("crc") == mp.get("crc") and ms.get("n") == len(mp.get("anchors", [])) else "differs")
                    if mp else ("none" if not ms.get("n") else "differs"))
                # Scene share: what it should use, and whether it does
                want = layout.get(n["mac"])
                d["scene"] = want
                ss = n.get("scenest")
                d["sceneok"] = (None if ss is None else
                                "ok" if self._scene_same(ss, want) else
                                n.get("scenejob") if n.get("scenejob") in ("sending", "failed") else "differs")
                d.pop("scenest", None)
                nodes.append(d)
            nodes.sort(key=lambda d: (d.get("order", 0), d.get("name", "")))
            b = dict(self.bridge)
            b["online"] = b["connected"] and now - b["last"] < OFFLINE_AFTER
            clk = b.pop("clk", None)
            if clk:  # the reindeer's effect clock right now, for the map screen's colors
                b["ms"] = (clk[0] + round((now - clk[1]) * 1000)) % (1 << 32)
            # Who hears whom: one entry per direction, "a" hears "b" at rssi dBm
            links = []
            reporters = []
            for a, rep in self.neighbors.items():
                if now - rep["last"] > NEIGHBORS_STALE:
                    continue
                reporters.append(a)
                links += [{"a": a, "b": m, "rssi": r} for m, r in rep["n"].items()]
            ota = {m: dict(o) for m, o in self.ota.items()}
            fw = {k: ({kk: v[kk] for kk in ("build", "size", "uploaded")} if v else None)
                  for k, v in self.fw.items()}
        sched = self.sched.snapshot()
        cam = dict(self.cam.info(), **self.cam_state) if self.cam else {"have": False}
        return {"bridge": b, "nodes": nodes, "fx": FX_NAMES, "orders": ORDER_NAMES, "sched": sched,
                "clock": Scheduler.clock(), "cam": cam,
                "links": links, "reporters": reporters, "ota": ota, "fw": fw, "ui": ui_version()}

    def broadcast(self):
        data = json.dumps(self.snapshot())
        for q in list(self.listeners):
            try:
                q.put_nowait(data)
            except queue.Full:
                pass

    def on_line(self, line):
        try:
            msg = json.loads(line)
        except ValueError:
            return  # boot noise from the ESP32
        t = msg.get("t")
        heal = None
        notes = []  # (text, level) for the event log, written after the lock is let go
        with self.lock:
            self.bridge["last"] = time.time()
            if t == "bridge":
                self.bridge["mac"] = msg.get("mac")
                if "rst" in msg and (msg.get("mac"), msg["rst"]) != self.bridge.get("rstseen"):
                    self.bridge["rstseen"] = (msg.get("mac"), msg["rst"])
                    notes.append((f"Bridge last restart: {reset_text(msg['rst'])}",
                                  "WARNING" if msg["rst"] in RESET_BAD else "INFO"))
            elif t == "hb" and isinstance(msg.get("ms"), int):
                old = self.bridge.get("clk")
                if old and msg["ms"] + 5000 < old[0]:
                    notes.append((f"Bridge restarted (it had been up {fmt_secs(old[0] / 1000)})", "WARNING"))
                self.bridge["clk"] = (msg["ms"], time.time())  # bridge clock = effect time
            elif t == "st":
                mac = msg["mac"]
                new = mac not in self.nodes
                n = self.nodes.setdefault(mac, {"mac": mac, "order": len(self.nodes)})
                if new:
                    notes.append((f"New reindeer {msg.get('name') or mac} ({mac})", "INFO"))
                if (isinstance(n.get("up"), int) and isinstance(msg.get("up"), int)
                        and msg["up"] + 5 < n["up"]):
                    notes.append((f"{n.get('name') or mac} restarted (it had been up {fmt_secs(n['up'])}, "
                                  f"rssi {msg.get('rssi')} dBm)", "WARNING"))
                renamed = n.get("name") != msg.get("name")
                n.update({k: msg[k] for k in ("name", "rssi", "nrssi", "on", "r", "g", "b", "w",
                                              "bri", "fx", "spd", "px", "ord", "up",
                                              "hops", "via", "bhops") if k in msg})
                n["last"] = time.time()
                if new or renamed:
                    self._save_known()
            elif t == "nb":
                mac = msg.get("mac")
                if msg.get("bridge"):
                    self.bridge["mac"] = mac
                heard = {}
                for e in msg.get("n", []):
                    m, r = e.get("mac"), e.get("rssi")
                    if isinstance(m, str) and isinstance(r, int) and m != mac:
                        heard[m.upper()] = r
                if isinstance(mac, str):
                    self.neighbors[mac.upper()] = {"last": time.time(), "hops": msg.get("hops", 0), "n": heard}
            elif t == "info":
                mac = str(msg.get("mac", "")).upper()
                info = {"build": msg.get("build"), "oerr": msg.get("oerr"), "ocount": msg.get("ocount")}
                if msg.get("bridge"):
                    if self.bridge.get("build") != info["build"]:
                        notes.append((f"Bridge firmware {info['build']}", "INFO"))
                    self.bridge.update(info, mac=mac)
                elif mac in self.nodes:
                    self.nodes[mac].update(info)
            elif t == "map":
                mac = str(msg.get("mac", "")).upper()
                if mac in self.nodes:
                    self.nodes[mac]["mapst"] = {k: msg.get(k) for k in ("s", "n", "span", "crc")}
                    self.map_cv.notify_all()
            elif t == "scn":
                mac = str(msg.get("mac", "")).upper()
                if mac in self.nodes:
                    n = self.nodes[mac]
                    n["scenest"] = {k: msg.get(k) for k in ("s", "total", "d", "rpx", "r")}
                    self.map_cv.notify_all()
                    # Heal on its own: a reindeer that rebooted, missed a change, or
                    # whose reindeer length changed (new map) gets its share again
                    want = self.scene_layout().get(mac)
                    if (not self._scene_same(n["scenest"], want) and n.get("scenejob") != "sending"
                            and time.time() - n.get("scenesent", 0) > SCENE_RETRY):
                        heal = mac
            elif t == "diag":
                mac = str(msg.get("mac", "")).upper()
                if mac in self.nodes:
                    n = self.nodes[mac]
                    name = n.get("name") or mac
                    old = n.get("diag") or {}
                    d = {k: msg.get(k) for k in ("rst", "crumb", "boots", "heap", "minheap",
                                                 "loopms", "sendfail", "lost", "nobeacon")}
                    d["t"] = time.time()
                    n["diag"] = d
                    if d["boots"] != old.get("boots"):  # first report since it started
                        notes.append((f"{name} started (start #{d['boots']}), last restart: "
                                      f"{reset_text(d['rst'], d['crumb'])}; free memory {d['heap']} KB",
                                      "WARNING" if d["rst"] in RESET_BAD or d["crumb"] == 11 else "INFO"))
                    problems = []
                    if (d["loopms"] or 0) >= 1000:
                        problems.append(f"loop stalled {d['loopms']} ms")
                    if d["sendfail"]:
                        problems.append(f"{d['sendfail']} sends refused")
                    if (d["minheap"] or 999) < 30:
                        problems.append(f"memory low ({d['minheap']} KB)")
                    if old and (d["lost"] or 0) > (old.get("lost") or 0) and d["boots"] == old.get("boots"):
                        problems.append(f"lost the bridge beacon {d['lost'] - old['lost']}x "
                                        f"({d['lost']} since start)")
                    if problems:
                        notes.append((f"{name} health: " + ", ".join(problems), "WARNING"))
            elif t == "crash":
                mac = str(msg.get("mac", "")).upper()
                if mac in self.nodes:
                    n = self.nodes[mac]
                    key = (msg.get("boots"), msg.get("pc"))
                    if n.get("crashseen") != key:  # sent several times; log once
                        n["crashseen"] = key
                        n["crash"] = {k: msg.get(k) for k in ("boots", "task", "pc", "cause", "corrupt", "elf", "bt")}
                        bt = " ".join(f"0x{int(a):08x}" for a in msg.get("bt") or [] if isinstance(a, int))
                        notes.append((f"{n.get('name') or mac} crash snapshot: task {msg.get('task')}, "
                                      f"pc 0x{int(msg.get('pc') or 0):08x}, cause {msg.get('cause')}, "
                                      f"firmware {msg.get('elf')}, backtrace {bt or 'none'}"
                                      f"{' (incomplete)' if msg.get('corrupt') else ''}", "WARNING"))
            elif t == "oreq":
                if str(msg.get("mac", "")).upper() == self.ota_cur:
                    self.ota_req.put(msg)
            bmac = self.bridge.get("mac")  # set by several message kinds
            if bmac and bmac != getattr(self, "_logged_bmac", None):
                self._logged_bmac = bmac
                notes.append((f"Bridge {bmac} answering", "INFO"))
        for text, lvl in notes:
            log_event(text, lvl)
        if heal:
            self.scene_push([heal])
        if t in ("st", "bridge", "nb", "info", "map", "scn", "diag", "crash"):
            self.broadcast()

    def command(self, body):
        """Turn a JSON request from the dashboard into a bridge command line."""
        kind = body.get("cmd")
        if kind == "scene":
            return self.scene_command(body)
        if kind in ("schedsave", "scheddel", "schedrun", "schedtest"):
            self.sched.command(kind, body)
            self.broadcast()
            return
        if kind in ("camscan", "camstop", "camexp"):
            self.cam_command(kind, body)
            self.broadcast()
            return
        target = str(body.get("mac", "")).upper()
        if not MAC_RE.match(target) and not (kind == "ota" and target == "BRIDGE"):
            raise ValueError("bad mac")
        if kind == "set":
            parts = []
            for k in ("on", "r", "g", "b", "w", "bri", "fx", "spd"):
                if k in body:
                    parts.append(f"{k}={int(body[k])}")
            if not parts:
                raise ValueError("nothing to set")
            line = f"SET {target} " + " ".join(parts)
            # Show the change right away instead of waiting for the next status
            with self.lock:
                for mac, n in self.nodes.items():
                    if target in ("*", mac):
                        n.update({k: int(body[k]) for k in ("on", "r", "g", "b", "w", "bri", "fx", "spd")
                                  if k in body})
        elif kind == "cfg":
            parts = []
            if "px" in body:
                parts.append(f"px={max(1, min(1000, int(body['px'])))}")
            if "ord" in body:
                parts.append(f"ord={int(body['ord'])}")
            if "name" in body:
                name = re.sub(r"[^A-Za-z0-9 _-]", "", str(body["name"]))[:15].strip()
                if name:
                    parts.append(f"name={name}")
            if not parts:
                raise ValueError("nothing to configure")
            line = f"CFG {target} " + " ".join(parts)
        elif kind == "id":
            line = f"ID {target}"
        elif kind == "maptest":  # light one section for the map setup
            n = max(0, min(1000, int(body.get("n", 0))))
            line = f"TST {target} start={max(0, int(body.get('start', 0)))} n={n} hold={int(body.get('hold', 60))}"
        elif kind == "maphilite":  # show sections at full brightness over the effect
            spans = []
            for r in body.get("ranges", []):
                st, n = max(0, int(r[0])), max(0, min(1000, int(r[1])))
                if not n:
                    continue
                if spans and spans[-1][0] + spans[-1][1] == st:
                    spans[-1][1] += n  # join neighbours, at most 8 ranges fit
                else:
                    spans.append([st, n])
            hold = max(1, min(255, int(body.get("hold", 20))))
            line = f"HIL {target} hold={hold}" + (" r=" + ",".join(f"{a}-{b}" for a, b in spans[:8]) if spans else "")
        elif kind in ("mapsave", "mapmode", "mapsend", "mapclear"):
            self.map_command(kind, target, body)
            return
        elif kind == "forget":
            with self.lock:
                self.nodes.pop(target, None)
                self.neighbors.pop(target, None)
                self._save_known()
            self.broadcast()
            return
        elif kind == "ota":  # firmware update: one board, "bridge", or "*" = everything out of date
            self.queue_ota(target)
            self.broadcast()
            return
        elif kind == "move":  # reorder cards on the screen
            with self.lock:
                order = [m for m in body.get("order", []) if m in self.nodes]
                for i, m in enumerate(order):
                    self.nodes[m]["order"] = i
                self._save_known()
            self.broadcast()
            return
        else:
            raise ValueError("unknown cmd")
        self.send_line(line)
        self.broadcast()


    # ---------- pixel map ----------

    def map_command(self, kind, mac, body):
        with self.lock:
            n = self.nodes.get(mac)
            if not n:
                raise ValueError("unknown reindeer")
            old = n.get("map")
            if kind == "mapclear":
                n.pop("map", None)
            else:
                if kind == "mapsave":
                    px = int(body.get("px") or n.get("px") or 0)
                    size = int(body.get("size", 0))
                    taps = body.get("taps")
                    if not 1 <= px <= 1000 or size < 1 or not isinstance(taps, list):
                        raise ValueError("bad map")
                    if -(-px // size) > MAP_MAX_SECTIONS:
                        raise ValueError(f"use bigger sections (at most {MAP_MAX_SECTIONS})")
                    taps = [[min(1.0, max(0.0, float(t[0]))), min(1.0, max(0.0, float(t[1])))]
                            if isinstance(t, list) and len(t) == 2 else None for t in taps]
                    mp = {"px": px, "size": size, "taps": taps, "mode": (old or {}).get("mode", "path")}
                    cam = body.get("cam")
                    if cam:  # made with the camera: keep its picture to show behind the dots
                        res = self.cam_state.get("result") or {}
                        if res.get("mac") != mac or not self.cam_snap:
                            raise ValueError("no camera scan for this reindeer")
                        data, ctype = self.cam_snap
                        ext = "bmp" if "bmp" in ctype else "jpg"
                        os.makedirs(CAM_DIR, exist_ok=True)
                        fn = os.path.join(CAM_DIR, mac.replace(":", "") + "." + ext)
                        with open(fn + ".tmp", "wb") as fh:
                            fh.write(data)
                        os.replace(fn + ".tmp", fn)
                        mp["cam"] = {"crop": res["crop"], "file": os.path.basename(fn), "v": int(time.time())}
                    elif cam is None and old and old.get("cam") and old.get("px") == px and old.get("size") == size:
                        mp["cam"] = old["cam"]  # dots moved by hand: same picture
                else:
                    if not old:
                        raise ValueError("no map saved for this reindeer")
                    mp = dict(old)
                if body.get("mode") in MAP_MODES:
                    mp["mode"] = body["mode"]
                anchors, span, us = map_compute(mp["px"], mp["size"], mp["taps"], mp["mode"])
                mp.update(anchors=anchors, span=span, u=us, crc=map_crc(span, anchors))
                n["map"] = mp
            n["mapjob"] = "sending"
            self._save_known()
        self.broadcast()
        threading.Thread(target=self._map_send, args=(mac,), daemon=True).start()
        self.scene_push()  # the reindeer's length on the chain may have changed

    def _map_send(self, mac):
        """Send the saved map (or its removal) until the reindeer reports it."""
        with self.lock:
            mp = self.nodes[mac].get("map")
        session = random.randint(1, 65535)
        if mp:
            raw = b"".join(struct.pack("<HH", p, u) for p, u in mp["anchors"])
            chunks = [raw[i:i + MAP_PER_MSG * 4] for i in range(0, len(raw), MAP_PER_MSG * 4)]
            lines = [f"MAP {mac} s={session} p={i} of={len(chunks)} span={mp['span']} d={base64.b64encode(c).decode()}"
                     for i, c in enumerate(chunks)]
        else:
            lines = [f"MAP {mac} s={session} p=0 of=0 span=1"]

        def taken():
            st = self.nodes.get(mac, {}).get("mapst") or {}
            if st.get("s") != session:
                return False
            return (st.get("crc") == mp["crc"] and st.get("n") == len(mp["anchors"])) if mp else not st.get("n")

        ok = False
        for _ in range(4):
            for line in lines:
                self.send_line(line)
                time.sleep(0.05)
            with self.lock:
                ok = self.map_cv.wait_for(taken, timeout=4)
            if ok:
                break
        with self.lock:
            if mac in self.nodes and self.nodes[mac].get("map") is mp:
                self.nodes[mac]["mapjob"] = "ok" if ok else "failed"
        self.broadcast()

    # ---------- camera mapping ----------

    def cam_command(self, kind, body):
        if not self.cam:
            raise ValueError("no camera")
        if kind == "camexp":  # None = auto
            e = body.get("exp")
            self.cam.set_exp(None if e is None else max(0, min(len(CAM_EXPOSURES) - 1, int(e))))
        elif kind == "camstop":
            self.cam_cancel.set()
        elif kind == "camscan":
            mac = str(body.get("mac", "")).upper()
            with self.lock:
                n = self.nodes.get(mac)
                if not n:
                    raise ValueError("unknown reindeer")
                px = int(body.get("px") or n.get("px") or 0)
            size = int(body.get("size", 0))
            if not 1 <= px <= 1000 or size < 1:
                raise ValueError("bad section size")
            if -(-px // size) > MAP_MAX_SECTIONS:
                raise ValueError(f"use bigger sections (at most {MAP_MAX_SECTIONS})")
            if self.cam_state.get("state") == "scanning":
                raise ValueError("a scan is already running")
            if not self.cam.available():
                raise ValueError(self.cam.info()["why"])
            self.cam_cancel.clear()
            self.cam_state = {"state": "scanning", "mac": mac, "i": 0, "n": -(-px // size), "pts": [],
                              "msg": "Starting the camera..."}
            threading.Thread(target=self._cam_scan, args=(mac, px, size), daemon=True, name="cam-scan").start()

    def _cam_scan(self, mac, px, size):
        cam, st = self.cam, self.cam_state
        secs = [(s, min(size, px - s)) for s in range(0, px, size)]
        now = time.time()
        with self.lock:
            others = [m for m, n in self.nodes.items() if m != mac and now - n.get("last", 0) < OFFLINE_AFTER]
        blank = lambda m: self.send_line(f"TST {m} start=1000 n=1 hold=30")  # noqa: E731  (strip dark)

        def update(**kw):
            st.update(kw)
            self.broadcast()

        def settle(base, thr, want_lit, wait):
            """Wait for the picture to show something lit (or nothing). Returns
            (spot or None, difference picture)."""
            t0, hits, d = time.time(), [], None
            while time.time() - t0 < wait and not self.cam_cancel.is_set():
                f = cam.frame_after(max(t0 + 0.06, cam.ftime), 1.0)
                if f is None:
                    if not cam.running():
                        raise RuntimeError(cam.err or "the camera stopped")
                    continue
                d = np.clip(f - base, 0, None)
                lit = float(d.max()) >= thr
                if not want_lit:
                    if not lit:
                        return None, d
                    continue
                if not lit:
                    hits = []
                    continue
                hits.append(d)
                if len(hits) >= 2:  # seen on two frames in a row: really on, not a flicker
                    dd = (hits[-1] + hits[-2]) / 2
                    return cam_find_spot(dd, thr), dd
            return None, d

        def dark_base():
            frames = []
            t = time.time()
            while len(frames) < 4 and time.time() - t < 5:
                f = cam.frame_after(cam.ftime, 1.0)
                if f is not None:
                    frames.append(f)
            if len(frames) < 2:
                raise RuntimeError(cam.err or "no picture from the camera")
            base = np.median(np.stack(frames), axis=0) if len(frames) > 2 else frames[0]
            noise = float(np.percentile(np.abs(frames[-1] - frames[-2]), 99.9))
            return base, max(30.0, noise * 4)

        cam.busy = True
        ok = False
        try:
            if not cam.want():
                raise RuntimeError(cam.info()["why"] or "no camera")
            t = time.time()
            while cam.jpeg is None and time.time() - t < 8:
                time.sleep(0.2)
            if cam.jpeg is None:
                raise RuntimeError(cam.err or "no picture from the camera")
            # Picture with the lights as they are (auto exposure), for behind the dots later
            cam._apply_exp(None)
            time.sleep(1.5)
            snap = cam.snapshot()
            update(msg="Turning the reindeer dark...")
            cam._apply_exp(cam.exp if cam.exp is not None else CAM_SCAN_EXP)
            for m in [mac] + others:
                blank(m)
            last_blank = time.time()
            time.sleep(1.5)
            base, thr = dark_base()
            pts, misses = [], 0
            for i, (s, c) in enumerate(secs):
                if self.cam_cancel.is_set():
                    break
                update(i=i, msg=f"Looking for pixels {s + 1}-{s + c}" if c > 1 else f"Looking for pixel {s + 1}")
                spot = None
                for _ in range(2):  # commands get lost now and then: ask twice
                    self.send_line(f"TST {mac} start={s} n={c} hold=20")
                    spot, _d = settle(base, thr, True, CAM_LIGHT_WAIT)
                    if spot or self.cam_cancel.is_set():
                        break
                pts.append(spot)
                misses += spot is None
                st["pts"] = pts[:]
                blank(mac)
                settle(base, thr, False, CAM_DARK_WAIT)
                if time.time() - last_blank > 15:  # keep the others dark
                    for m in others:
                        blank(m)
                    last_blank = time.time()
                if i % 25 == 24:  # the night changes: a fresh dark picture now and then
                    base, thr = dark_base()
            if self.cam_cancel.is_set():
                update(state="idle", msg="Scan stopped")
                return
            if not any(pts):
                raise RuntimeError("the camera didn't see any section light up. Is it pointing at the reindeer?")
            taps, crop = cam_to_taps(pts)
            self.cam_snap = snap
            update(state="done", i=len(secs), pts=pts, msg=f"Found {len(pts) - misses} of {len(pts)} sections",
                   result={"mac": mac, "px": px, "size": size, "taps": taps, "crop": crop,
                           "found": len(pts) - misses, "n": len(pts), "t": int(time.time() * 1000)})
            log_event(f"Camera scan of {mac}: found {len(pts) - misses} of {len(pts)} sections")
            ok = True
        except Exception as e:  # noqa: BLE001  (shown on the map screen)
            update(state="failed", msg=f"Scan failed: {e}")
            log_event(f"Camera scan of {mac} failed: {e}", "WARN")
        finally:
            cam.busy = False
            cam.used = time.time()
            cam._apply_exp()
            for m in [mac] + others:
                self.send_line(f"TST {m} start=0 n=0 hold=60")  # effects back on
            if not ok and st.get("state") == "scanning":
                update(state="idle")

    # ---------- scene chain ----------

    def scene_layout(self):
        """Each reindeer's share of the chain: Deer 1, its reins, Deer 2, its reins ...
        Call with the lock held. Returns mac -> {"total", "d": [off, len, rev], "rpx", "r": [...]}.
        Reindeer not in the chain get total 0 (they animate on their own) but keep their reins."""
        chain = sorted((n for n in self.nodes.values() if n.get("chain") is not None),
                       key=lambda n: (n["chain"], n.get("order", 0)))
        out, off = {}, 0
        for n in chain:
            mp = n.get("map") or {}
            dlen = max(1, int(mp.get("span") or n.get("px") or 50))
            rpx = int(n.get("reins") or 0)
            # Reins after the reindeer (toward the next one) or before it (toward the
            # previous one). rrev = wired from the far end, so pixel 1 sits away from
            # this reindeer; on the line that is reversed when the reins come after it.
            before = bool(n.get("rbefore")) and rpx
            far = bool(n.get("rrev"))
            d0, r0 = (off + rpx, off) if before else (off, off + dlen)
            out[n["mac"]] = {"d": [d0, dlen, int(bool(n.get("drev")))], "rpx": rpx, "rbefore": int(bool(before)),
                             "r": [r0, rpx, int(far != bool(before))] if rpx else [0, 0, 0]}
            off += dlen + rpx
        total = min(off, 65535)
        for v in out.values():
            v["total"] = total
        for m, n in self.nodes.items():
            if m not in out:
                out[m] = {"total": 0, "d": [0, 0, 0], "rpx": int(n.get("reins") or 0), "r": [0, 0, 0]}
        return out

    @staticmethod
    def _scene_same(st, want):
        if not st or not want:
            return False
        if st.get("total") != want["total"] or (st.get("rpx") or 0) != want["rpx"]:
            return False
        if want["total"] and list(st.get("d") or []) != want["d"]:
            return False
        return not (want["total"] and want["rpx"]) or list(st.get("r") or []) == want["r"]

    def scene_command(self, body):
        """Dashboard sends the whole chain: {"chain": [mac, ...], "nodes": {mac: {reins, drev, rrev}}}"""
        chain = [str(m).upper() for m in body.get("chain", [])]
        with self.lock:
            for n in self.nodes.values():
                n.pop("chain", None)
            for i, m in enumerate(chain):
                if m in self.nodes:
                    self.nodes[m]["chain"] = i
            for m, cfg in (body.get("nodes") or {}).items():
                n = self.nodes.get(str(m).upper())
                if not n or not isinstance(cfg, dict):
                    continue
                if "reins" in cfg:
                    n["reins"] = max(0, min(REINS_MAX_PIXELS, int(cfg["reins"])))
                for k in ("drev", "rrev", "rbefore"):
                    if k in cfg:
                        n[k] = 1 if cfg[k] else 0
            self._save_known()
        self.scene_push()

    def scene_push(self, macs=None):
        """Send every reindeer whose share differs from what it reported its new share."""
        with self.lock:
            layout = self.scene_layout()
            todo = []
            for m in (macs or list(self.nodes)):
                n = self.nodes.get(m)
                if not n or m not in layout:
                    continue
                if self._scene_same(n.get("scenest"), layout[m]):
                    n.pop("scenejob", None)
                    continue
                # Older firmware never reports a scene: only try if it is in the chain or has reins
                if n.get("scenest") is None and not layout[m]["total"] and not layout[m]["rpx"]:
                    continue
                n["scenejob"] = "sending"
                n["scenesent"] = time.time()
                todo.append(m)
        if todo:
            self.broadcast()
        for m in todo:
            threading.Thread(target=self._scene_send, args=(m,), daemon=True).start()

    def _scene_send(self, mac):
        session = random.randint(1, 65535)
        ok = False
        for _ in range(4):
            with self.lock:
                want = self.scene_layout().get(mac)
            if not want:
                return
            d, r = want["d"], want["r"]
            self.send_line(f"SCN {mac} s={session} total={want['total']} d={d[0]},{d[1]},{d[2]} "
                           f"rpx={want['rpx']} r={r[0]},{r[1]},{r[2]}")
            with self.lock:
                ok = self.map_cv.wait_for(
                    lambda: self._scene_same(self.nodes.get(mac, {}).get("scenest"), self.scene_layout().get(mac)),
                    timeout=3)
            if ok:
                break
        with self.lock:
            if mac in self.nodes:
                self.nodes[mac]["scenejob"] = "ok" if ok else "failed"
                self.nodes[mac]["scenesent"] = time.time()
        self.broadcast()

    # ---------- firmware updates ----------

    def queue_ota(self, target):
        jobs = []
        with self.lock:
            if target == "*":
                nfw, bfw = self.fw["node"], self.fw["bridge"]
                if nfw:
                    jobs += [(m, "node") for m, n in self.nodes.items()
                             if time.time() - n.get("last", 0) < OFFLINE_AFTER and n.get("build") != nfw["build"]]
                if bfw and self.bridge.get("build") != bfw["build"] and self.bridge.get("mac"):
                    jobs.append((self.bridge["mac"], "bridge"))  # last, so it can't cut the others off
            elif target == "BRIDGE":
                if not self.bridge.get("mac"):
                    raise ValueError("bridge not seen yet")
                jobs.append((self.bridge["mac"], "bridge"))
            else:
                if target not in self.nodes:
                    raise ValueError("unknown reindeer")
                jobs.append((target, "node"))
            for mac, kind in jobs:
                if not self.fw[kind]:
                    raise ValueError(f"upload a {kind} firmware first")
                if self.ota.get(mac, {}).get("state") in ("queued", "starting", "sending", "installing"):
                    continue
                self.ota[mac] = {"state": "queued", "pct": 0, "msg": "", "t": time.time()}
                self.ota_q.put((mac, kind))
        if target == "*" and not jobs:
            raise ValueError("everything is up to date")

    def _ota_set(self, mac, **kw):
        with self.lock:
            self.ota.setdefault(mac, {}).update(kw, t=time.time())
            name = self.nodes.get(mac, {}).get("name") or mac
        st = kw.get("state")
        if st in ("starting", "done", "failed"):
            log_event(f"Firmware update {name}: {st}" + (f" ({kw['msg']})" if kw.get("msg") else ""),
                      "WARNING" if st == "failed" else "INFO")
        self.broadcast()

    def health_worker(self):
        """Logs reindeer going on and off line, the Pi's own network links, and a
        regular summary, so a problem overnight can be traced the next day."""
        was = {}         # mac -> online
        links = {}       # iface -> operstate
        last_sum = time.time() - SUMMARY_EVERY + 60  # first summary a minute after start
        while True:
            try:
                now = time.time()
                with self.lock:
                    nodes = [dict(n) for n in self.nodes.values()]
                    b = dict(self.bridge)
                for n in nodes:
                    mac, name = n["mac"], n.get("name") or n["mac"]
                    on = bool(n.get("last")) and now - n["last"] < OFFLINE_AFTER
                    if on != was.get(mac, False):
                        if on:
                            log_event(f"{name} online ({node_signal(n)})")
                        else:
                            log_event(f"{name} offline (last heard: {node_signal(n)})", "WARNING")
                    was[mac] = on
                for iface in NET_IFACES:
                    try:
                        with open(f"/sys/class/net/{iface}/operstate") as f:
                            st = f.read().strip()
                    except OSError:
                        continue
                    if iface in links and st != links[iface]:
                        log_event(f"Pi network {iface} {links[iface]} -> {st}",
                                  "INFO" if st == "up" else "WARNING")
                    links[iface] = st
                if now - last_sum >= SUMMARY_EVERY:
                    last_sum = now
                    bon = b["connected"] and now - b["last"] < OFFLINE_AFTER
                    up = [n for n in nodes if n.get("last") and now - n["last"] < OFFLINE_AFTER]
                    sig = ", ".join(f"{n.get('name')} {n.get('rssi')} dBm" for n in up)
                    net = ", ".join(f"{k} {v}" for k, v in links.items())
                    log_event(f"Status: bridge {'OK' if bon else 'NOT talking'}, {len(up)} of {len(nodes)} "
                              f"reindeer online{' (' + sig + ')' if sig else ''}; Pi {net or 'no network info'}",
                              "INFO" if bon and len(up) == len(nodes) else "WARNING")
            except Exception:
                log_event("health check error: " + traceback.format_exc().strip().replace("\n", " | "), "ERROR")
            time.sleep(2)

    def ota_worker(self):
        while True:
            mac, kind = self.ota_q.get()
            with self.lock:
                self.ota_cur = mac
                while not self.ota_req.empty():
                    self.ota_req.get_nowait()
            try:
                err = self._ota_run(mac, kind)
            except Exception as e:  # never let one update stop the queue
                err = f"error: {e}"
            if err:
                self._ota_set(mac, state="failed", msg=err)
            with self.lock:
                self.ota_cur = None

    def _ota_run(self, mac, kind):
        fw = self.fw[kind]
        data = fw["data"]
        n = (len(data) + OTA_CHUNK - 1) // OTA_CHUNK
        session = random.randint(1, 65535)
        sha = hashlib.sha256(data).digest()
        with self.lock:
            node = self.nodes.get(mac, {})
            ttl = min(5, int(node.get("bhops") or 0) + 1)
        target = "SELF" if kind == "bridge" else mac
        line = f"OTB {target} s={session} size={len(data)} ttl={ttl} sha={sha.hex()}"
        if kind == "node":
            dst = bytes(int(x, 16) for x in mac.split(":"))
            tag = hmac.new(read_key().encode(), dst + struct.pack("<HI", session, len(data)) + sha,
                           hashlib.sha256).digest()[:8]
            line += f" tag={tag.hex()}"
        self._ota_set(mac, state="starting", pct=0, msg="")
        last_heard = started = time.time()
        heard = False
        self.send_line(line)
        while True:
            try:
                req = self.ota_req.get(timeout=3)
                while not self.ota_req.empty():  # act on the newest request only
                    req = self.ota_req.get_nowait()
            except queue.Empty:
                req = None
            if req is None or req.get("s") != session:
                quiet = time.time() - last_heard
                if not heard and time.time() - started > 12:
                    return "no answer (is it on and in range?)"
                if quiet > 45:
                    return "lost contact during the update"
                self.send_line(line)  # repeat begin: the board says where it is
                continue
            heard = True
            last_heard = time.time()
            st = req.get("st")
            if st == 3:
                return "failed: " + OTA_ERRORS.get(req.get("err"), f"error {req.get('err')}")
            if st == 2:
                break
            base, mask = int(req.get("base", 0)), int(req.get("mask", 0))
            self._ota_set(mac, state="sending", pct=round(100 * base / n))
            for i in range(32):
                idx = base + i
                if mask >> i & 1 and idx < n:
                    piece = data[idx * OTA_CHUNK:(idx + 1) * OTA_CHUNK]
                    self.send_line(f"OTD {target} s={session} i={idx} ttl={ttl} d={base64.b64encode(piece).decode()}")
        # Installed; wait for it to come back with the new build
        self._ota_set(mac, state="installing", pct=100, msg="restarting")
        deadline = time.time() + 90
        while time.time() < deadline:
            time.sleep(1)
            with self.lock:
                build = (self.bridge if kind == "bridge" else self.nodes.get(mac, {})).get("build")
            if build == fw["build"]:
                self._ota_set(mac, state="done", msg="")
                return None
        return "installed, but it didn't come back with the new build"

    def store_fw(self, data):
        kind, build = fw_identity(data)
        if not kind:
            raise ValueError("not a reindeer firmware .bin (use the .ino.bin from Export Compiled Binary)")
        os.makedirs(FW_DIR, exist_ok=True)
        tmp = os.path.join(FW_DIR, kind + ".bin.tmp")
        with open(tmp, "wb") as f:
            f.write(data)
        os.replace(tmp, os.path.join(FW_DIR, kind + ".bin"))
        with self.lock:
            self.fw[kind] = load_fw(kind)
        self.broadcast()
        return kind, build


def fw_identity(data):
    """('node' | 'bridge', build) from the build stamp inside a firmware image, or (None, None)."""
    if not data or data[0] != 0xE9:  # ESP32 image magic
        return None, None
    for kind in ("node", "bridge"):
        tag = b"RDFW:" + kind.encode() + b":"
        i = data.find(tag)
        if i >= 0:
            return kind, data[i + len(tag):i + len(tag) + 20].split(b"\0")[0].decode(errors="replace")
    return None, None


def load_fw(kind):
    try:
        path = os.path.join(FW_DIR, kind + ".bin")
        with open(path, "rb") as f:
            data = f.read()
    except OSError:
        return None
    k, build = fw_identity(data)
    if k != kind:
        return None
    return {"data": data, "build": build, "size": len(data), "uploaded": os.path.getmtime(path)}


def ui_version():
    """Changes whenever a dashboard file changes, so open pages know to reload."""
    try:
        return int(max(os.path.getmtime(os.path.join(STATIC, f)) for f in os.listdir(STATIC)))
    except (OSError, ValueError):
        return 0


def read_key():
    try:
        with open(KEY_FILE) as f:
            return f.read().strip()
    except OSError:
        return ""


# ---------------- serial link ----------------

def find_port():
    for pat in ("/dev/serial/by-id/*", "/dev/ttyUSB*", "/dev/ttyACM*"):
        hits = sorted(glob.glob(pat))
        if hits:
            return hits[0]
    return None


def serial_worker(hub, port_arg):
    import serial  # python3-serial

    problem = None  # last "no port" / "can't open" note, so a long outage logs once, not every 2 s
    since = time.time()
    while True:
        port = port_arg or find_port()
        if not port:
            if problem != "noport":
                log_event("No bridge USB port found (is the bridge plugged in?)", "WARNING")
                problem, since = "noport", time.time()
            with hub.lock:
                hub.bridge.update(connected=False, port=None)
            hub.broadcast()
            time.sleep(2)
            continue
        try:
            # Opening the port toggles DTR/RTS, which resets most ESP32 boards.
            # That's fine: the bridge comes back in about a second.
            ser = serial.Serial(port, 115200, timeout=1)
            # Right after boot the CP2102 can keep its power-on baud rate even though
            # Linux reports 115200, so everything arrives as garbage. Switching to
            # another rate and back makes the driver program the chip for real.
            ser.baudrate = 9600
            ser.baudrate = 115200
        except Exception as e:
            if problem != f"open:{e}":
                log_event(f"Can't open {port}: {e}", "ERROR")
                problem, since = f"open:{e}", time.time()
            time.sleep(2)
            continue
        log_event(f"Bridge port opened: {port}" +
                  (f" (after {fmt_secs(time.time() - since)} without it)" if problem else ""))
        problem = None
        wlock = threading.Lock()
        werr = [None]

        def send(line, ser=ser):
            with wlock:
                try:
                    ser.write((line + "\n").encode())
                    werr[0] = None
                except Exception as e:
                    if str(e) != werr[0]:  # once per kind of failure
                        log_event(f"Bridge write failed: {e}", "ERROR")
                    werr[0] = str(e)

        hub.send_line = send
        with hub.lock:
            hub.bridge.update(connected=True, port=port, last=time.time(), clk=None)
        hub.broadcast()
        time.sleep(1.5)
        send("PING")
        opened = last_ping = time.time()
        try:
            while True:
                if time.time() - last_ping > 20:  # also tells freshly updated bridge firmware it works
                    send("PING")
                    last_ping = time.time()
                raw = ser.readline()
                if raw:
                    hub.on_line(raw.decode(errors="replace").strip())
                # The bridge sends a heartbeat every 2 s. If nothing valid has come in
                # for 15 s, close the port and open it again.
                with hub.lock:
                    heard = max(hub.bridge["last"], opened)
                if time.time() - heard > 15:
                    raise IOError("no valid data from the bridge for 15 s")
        except Exception as e:
            problem, since = "lost", time.time()
            log_event(f"Bridge lost after {fmt_secs(time.time() - opened)}: {e}", "WARNING")
        try:
            ser.close()
        except Exception:
            pass
        hub.send_line = lambda line: None
        with hub.lock:
            hub.bridge["connected"] = False
        hub.broadcast()
        time.sleep(2)


DEMO_LIT = {}  # demo reindeer mac -> (start, n, when, px) of the section the map setup lit


def demo_worker(hub):
    """Pretend to be a bridge with four reindeer, one of which drops out now and then."""
    names = ["Dasher", "Dancer", "Prancer", "Rudolph"]
    nodes = {}
    for i, n in enumerate(names):
        mac = "24:6F:28:%02X:%02X:%02X" % (0xA0 + i, 0x10 * i, 0x33 + i)
        nodes[mac] = {"name": n, "on": 1, "r": 255, "g": 120, "b": 40, "w": 60, "bri": 160,
                      "fx": [0, 1, 4, 0][i], "spd": 128, "px": [200, 180, 220, 160][i], "ord": 1}
    nodes[list(nodes)[3]].update(r=255, g=0, b=0, w=0)

    demo_maps = {}  # mac -> pixel map the pretend node has
    demo_scenes = {m: {"t": "scn", "mac": m, "s": 0, "total": 0, "d": [0, 0, 0], "rpx": 0, "r": [0, 0, 0]}
                   for m in list(nodes)[:3]}  # Rudolph plays older firmware: no scene report
    builds = {m: "Dec  1 2026 10:00:00" for m in list(nodes)[:3]}  # Rudolph: older firmware, no build report
    builds["24:6F:28:00:00:01"] = "Dec  1 2026 10:00:00"
    ota = {}  # mac -> pretend update receiver

    def ota_reply(mac, o, st=1, err=0):
        mask = 0 if st != 1 else ((1 << 32) - 1 if o["n"] - o["base"] >= 32 else (1 << (o["n"] - o["base"])) - 1) & ~o["have"]
        o["asked"] = time.time()
        line = json.dumps({"t": "oreq", "mac": mac, "s": o["s"], "base": o["base"], "mask": mask, "st": st, "err": err})
        threading.Timer(0.05, hub.on_line, args=(line,)).start()

    def ota_line(cmd, target, args):
        kv = dict(a.split("=", 1) for a in args)
        mac = "24:6F:28:00:00:01" if target == "SELF" else target
        if mac not in builds and mac not in nodes:
            return
        s = int(kv["s"])
        o = ota.get(mac)
        if cmd == "OTB":
            if o and o["s"] == s:
                return ota_reply(mac, o, 2 if o["done"] else 1)
            size = int(kv["size"])
            o = ota[mac] = {"s": s, "size": size, "n": (size + OTA_CHUNK - 1) // OTA_CHUNK, "base": 0, "have": 0,
                            "buf": {}, "data": bytearray(), "sha": kv["sha"], "done": False, "last": time.time()}
            return ota_reply(mac, o)
        if not o or o["s"] != s or o["done"] or random.random() < 0.05:  # 5% of pieces lost
            return
        i = int(kv["i"]) - o["base"]
        if 0 <= i < 32 and not o["have"] >> i & 1:
            o["buf"][i] = base64.b64decode(kv["d"])
            o["have"] |= 1 << i
            o["last"] = time.time()
        full = (1 << 32) - 1 if o["n"] - o["base"] >= 32 else (1 << (o["n"] - o["base"])) - 1
        if o["have"] & full == full:
            for k in sorted(o["buf"]):
                o["data"] += o["buf"][k]
            o["buf"], o["have"] = {}, 0
            o["base"] += 32
            if o["base"] < o["n"]:
                return ota_reply(mac, o)
            o["done"] = True
            if hashlib.sha256(o["data"]).hexdigest() != o["sha"]:
                return ota_reply(mac, o, 3, 5)
            ota_reply(mac, o, 2)
            build = fw_identity(bytes(o["data"]))[1]
            threading.Timer(4, builds.__setitem__, args=(mac, build)).start()

    def ota_ticker():  # a receiver asks again when pieces stop coming
        while True:
            time.sleep(0.3)
            for mac, o in list(ota.items()):
                if not o["done"] and time.time() - o["last"] > 0.25 and time.time() - o["asked"] > 0.6:
                    ota_reply(mac, o)
    threading.Thread(target=ota_ticker, daemon=True).start()

    def send(line):
        parts = line.split()
        cmd, target, args = parts[0], (parts[1] if len(parts) > 1 else ""), parts[2:]
        if cmd in ("OTB", "OTD"):
            time.sleep(0.002)  # the serial line paces pieces on the real thing
            return ota_line(cmd, target, args)
        if cmd == "MAP" and target in nodes:
            kv = dict(a.split("=", 1) for a in args)
            o = demo_maps.setdefault(target, {})
            if o.get("s") != kv["s"]:
                o.clear()
                o["s"] = kv["s"]
            if kv["of"] == "0":
                demo_maps[target] = {"s": kv["s"], "n": 0, "span": 0, "crc": 0}
            else:
                o[int(kv["p"])] = base64.b64decode(kv["d"])
                if all(i in o for i in range(int(kv["of"]))):
                    raw = b"".join(o[i] for i in range(int(kv["of"])))
                    anchors = [struct.unpack_from("<HH", raw, i) for i in range(0, len(raw), 4)]
                    demo_maps[target] = {"s": kv["s"], "n": len(anchors), "span": int(kv["span"]),
                                         "crc": map_crc(int(kv["span"]), anchors)}
                else:
                    return
            m = demo_maps[target]
            line = json.dumps({"t": "map", "mac": target, "s": int(m["s"]), "n": m["n"], "span": m["span"], "crc": m["crc"]})
            threading.Timer(0.3, hub.on_line, args=(line,)).start()
            return
        if cmd == "SCN" and target in demo_scenes:
            kv = dict(a.split("=", 1) for a in args)
            demo_scenes[target] = {"t": "scn", "mac": target, "s": int(kv["s"]), "total": int(kv["total"]),
                                   "d": [int(x) for x in kv["d"].split(",")], "rpx": int(kv["rpx"]),
                                   "r": [int(x) for x in kv["r"].split(",")]}
            threading.Timer(0.3, hub.on_line, args=(json.dumps(demo_scenes[target]),)).start()
            return
        if cmd == "TST" and target in nodes:  # what the demo camera sees lit
            kv = dict(a.split("=", 1) for a in args)
            if int(kv.get("n", 0)):
                DEMO_LIT[target] = (int(kv.get("start", 0)), int(kv["n"]), time.time(), nodes[target]["px"])
            else:
                DEMO_LIT.pop(target, None)
            return
        if cmd in ("TST", "HIL"):
            return
        for mac, n in nodes.items():
            if target not in ("*", mac):
                continue
            if cmd == "SET":
                for a in args:
                    k, v = a.split("=")
                    n[k] = int(v)
            elif cmd == "CFG":
                rest = line.split(" ", 2)[2]
                if "name=" in rest:
                    n["name"] = rest.split("name=", 1)[1].strip()
                    rest = rest.split("name=", 1)[0]
                for a in rest.split():
                    k, v = a.split("=")
                    n[k] = int(v)
            report(mac)

    def report(mac):
        n = nodes[mac]
        # Prancer is out of the bridge's range and reaches it through Dancer
        relayed = n["name"] == "Prancer"
        hub.on_line(json.dumps({"t": "st", "mac": mac, "rssi": n.setdefault("rssi_base", random.randint(-78, -42)) + random.randint(-3, 3),
                                "nrssi": -55, "up": int(time.time() - start),
                                "hops": 1 if relayed else 0, "bhops": 1 if relayed else 0,
                                "via": list(nodes)[1] if relayed else "",
                                **{k: v for k, v in n.items() if k != "rssi_base"}}))

    # Made-up yard positions (in units of about 30 m) for fake neighbour signal.
    # Prancer is too far from the bridge and only hears Dancer and Dasher.
    bridge_mac = "24:6F:28:00:00:01"
    pos = {bridge_mac: (0, 0)}
    for mac, xy in zip(nodes, [(1.0, 0.3), (1.6, -0.6), (3.3, -1.0), (0.6, 1.3)]):
        pos[mac] = xy

    def neighbors(me):
        heard = []
        for mac, (x, y) in pos.items():
            if mac == me or mac == flaky_off():
                continue
            d = ((x - pos[me][0]) ** 2 + (y - pos[me][1]) ** 2) ** 0.5
            r = round(-38 - 17 * d + random.randint(-2, 2))
            if r > -92:
                heard.append({"mac": mac, "rssi": r})
        heard.sort(key=lambda e: -e["rssi"])
        return heard[:5]

    def flaky_off():
        flaky = list(nodes)[2]
        return flaky if int(time.time() / 20) % 3 == 2 else None

    start = time.time()
    hub.send_line = send
    with hub.lock:
        hub.bridge.update(connected=True, port="demo", mac="24:6F:28:00:00:01", last=time.time())
    tick = 0
    while True:
        for mac in nodes:
            if mac == flaky_off():
                continue  # Prancer is "out of range" every so often
            report(mac)
        if tick % 10 == 5:
            for mac, sc in list(demo_scenes.items()):
                if mac != flaky_off():
                    hub.on_line(json.dumps(sc))
        if tick % 5 == 0:
            for mac, b in builds.items():
                if mac != flaky_off():
                    hub.on_line(json.dumps({"t": "info", "mac": mac, "build": b, "oerr": 0, "ocount": 1,
                                            **({"bridge": 1} if mac == bridge_mac else {})}))
        if tick % 3 == 0:
            hub.on_line(json.dumps({"t": "nb", "mac": bridge_mac, "hops": 0, "bridge": 1,
                                    "n": neighbors(bridge_mac)}))
            for i, mac in enumerate(nodes):
                if mac == flaky_off() or i == 3:
                    continue  # Rudolph plays a board on older firmware: no neighbour list
                hub.on_line(json.dumps({"t": "nb", "mac": mac, "hops": 1 if i == 2 else 0,
                                        "n": neighbors(mac)}))
        hub.on_line(json.dumps({"t": "hb", "up": 1, "ms": int((time.time() - start) * 1000)}))
        tick += 1
        time.sleep(1)


# ---------------- scheduler ----------------

class Scheduler:
    """Timed entries: at a time of day, on chosen weekdays, within an optional
    season (e.g. Nov 28 to Jan 6), do an action on all reindeer, the scene
    chain or a few chosen ones. Times are the Pi's local time.

    Entry: {"id", "name", "on": true, "time": "HH:MM", "days": [0..6] (Mon = 0,
    empty = every day), "from": "MM-DD" | "", "to": "MM-DD" | "", "once": false,
    "target": "*" | "chain" | [mac, ...],
    "act": {"on": 1 | 0 | None, "fx", "spd", "bri", "r", "g", "b", "w"},
    "sweep": 0 | 1 | -1, "sweepsec": 2..60}
    sweep (only for "turn on"): the lights come on along the scene chain
    (1 = chain order, -1 = backwards) over sweepsec seconds, straight into the
    chosen look. Nodes with firmware built 2026-12-07 20:40 or later (and a bridge as new)
    sweep pixel by pixel along the mapped line; older ones step deer by deer.
    """
    FIELDS = ("on", "fx", "spd", "bri", "r", "g", "b", "w")

    def __init__(self, hub):
        self.hub = hub
        self.lock = threading.Lock()
        self.entries = []
        self.fired = {}  # id -> "YYYY-MM-DD" last run, so a minute isn't run twice
        try:
            with open(SCHED_FILE) as f:
                d = json.load(f)
            self.entries = [self._clean(e) for e in d.get("entries", [])]
            self.fired = d.get("fired", {})
        except (OSError, ValueError, TypeError):
            pass
        threading.Thread(target=self._run, daemon=True).start()

    @staticmethod
    def clock():
        now = time.localtime()
        return {"now": time.strftime("%a %b %d, %H:%M", now), "tz": time.strftime("%Z", now)}

    def _save(self):
        tmp = SCHED_FILE + ".tmp"
        try:
            with open(tmp, "w") as f:
                json.dump({"entries": self.entries, "fired": self.fired}, f, indent=1)
            os.replace(tmp, SCHED_FILE)
        except OSError:
            pass

    @staticmethod
    def _md(v):
        v = str(v or "")
        if not re.match(r"^\d\d-\d\d$", v):
            return ""
        m, d = int(v[:2]), int(v[3:])
        return v if 1 <= m <= 12 and 1 <= d <= 31 else ""

    def _clean(self, e):
        tm = str(e.get("time", "18:00"))
        if not re.match(r"^\d\d:\d\d$", tm) or int(tm[:2]) > 23 or int(tm[3:]) > 59:
            raise ValueError("time must be HH:MM")
        tgt = e.get("target", "*")
        if isinstance(tgt, list):
            tgt = [str(m).upper() for m in tgt if MAC_RE.match(str(m).upper()) and str(m) != "*"]
            if not tgt:
                raise ValueError("pick at least one reindeer")
        elif tgt not in ("*", "chain"):
            raise ValueError("bad target")
        act = {}
        for k in self.FIELDS:
            v = (e.get("act") or {}).get(k)
            if v is not None:
                act[k] = max(0, min(255, int(v)))
        if not act:
            raise ValueError("nothing to do")
        if "fx" in act and act["fx"] >= len(FX_NAMES):
            raise ValueError("bad effect")
        return {"id": str(e.get("id") or random.randint(1, 1 << 30)),
                "name": re.sub(r"[^A-Za-z0-9 _'-]", "", str(e.get("name", "")))[:24],
                "on": bool(e.get("on", True)), "time": tm,
                "days": sorted({int(d) for d in e.get("days", []) if 0 <= int(d) <= 6}),
                "from": self._md(e.get("from")), "to": self._md(e.get("to")),
                "once": bool(e.get("once")), "target": tgt, "act": act,
                "sweep": max(-1, min(1, int(e.get("sweep") or 0))) if act.get("on") == 1 else 0,
                "sweepsec": max(2, min(60, int(e.get("sweepsec") or 6)))}

    def _today(self, e, now):
        if e["days"] and now.tm_wday not in e["days"]:
            return False
        if e["from"] and e["to"]:
            md = time.strftime("%m-%d", now)
            a, b = e["from"], e["to"]
            return a <= md <= b if a <= b else (md >= a or md <= b)  # a season can run over New Year
        return True

    def _next(self, e):
        """When the entry runs next, as text for the screen (looks a year ahead)."""
        if not e["on"]:
            return None
        h, m = int(e["time"][:2]), int(e["time"][3:])
        base = time.time()
        for day in range(0, 367):
            t = time.localtime(base + day * 86400)
            t = time.localtime(time.mktime((t.tm_year, t.tm_mon, t.tm_mday, h, m, 0, 0, 0, -1)))
            if time.mktime(t) <= base or not self._today(e, t):
                continue
            if day == 0:
                return "today " + e["time"]
            if day == 1:
                return "tomorrow " + e["time"]
            return time.strftime("%a %b %d ", t) + e["time"]
        return None

    def snapshot(self):
        with self.lock:
            return [dict(e, next=self._next(e)) for e in self.entries]

    def command(self, kind, body):
        with self.lock:
            if kind == "schedsave":
                e = self._clean(body.get("entry") or {})
                self.entries = [x for x in self.entries if x["id"] != e["id"]] + [e]
                self.entries.sort(key=lambda x: x["time"])
                self.fired.pop(e["id"], None)
                # Saved after its time today: don't run it until its next day
                if e["time"] <= time.strftime("%H:%M"):
                    self.fired[e["id"]] = time.strftime("%Y-%m-%d")
            elif kind == "schedtest":  # run an entry now without saving it
                e = self._clean(body.get("entry") or {})
            elif kind == "scheddel":
                self.entries = [x for x in self.entries if x["id"] != str(body.get("id"))]
                self.fired.pop(str(body.get("id")), None)
            if kind != "schedtest":
                self._save()
                e = next((x for x in self.entries if x["id"] == str(body.get("id"))), None)
        if kind in ("schedrun", "schedtest"):
            if not e:
                raise ValueError("no such entry")
            # in the background: a sweep takes a few seconds
            threading.Thread(target=lambda: (self._do(e), self.hub.broadcast()), daemon=True).start()

    def _targets(self, e):
        if e["target"] == "*":
            return ["*"]
        if e["target"] == "chain":
            with self.hub.lock:
                return [m for m, n in self.hub.nodes.items() if n.get("chain") is not None]
        return list(e["target"])

    def _sweep_order(self, e):
        """Target reindeer in scene chain order (reindeer not in the chain go last)."""
        with self.hub.lock:
            nodes = dict(self.hub.nodes)
        macs = list(nodes) if e["target"] == "*" else self._targets(e)
        inchain = sorted((m for m in macs if m in nodes and nodes[m].get("chain") is not None),
                         key=lambda m: (nodes[m]["chain"], nodes[m].get("order", 0)))
        if e["sweep"] < 0:
            inchain.reverse()
        return inchain, [m for m in macs if m not in inchain]

    SWEEP_FW = (2026, 12, 7, 20, 40)  # firmware built on/after this (PC local time) sweeps pixel by pixel

    def _sweep_fw(self, build):
        try:
            t = time.strptime(" ".join(str(build).split()), "%b %d %Y %H:%M:%S")
            return (t.tm_year, t.tm_mon, t.tm_mday, t.tm_hour, t.tm_min) >= self.SWEEP_FW
        except (TypeError, ValueError):
            return False

    def _do_sweep(self, e):
        """New firmware sweeps pixel by pixel along the scene line (one command,
        each node runs the front itself). Older boards, or an older bridge, get
        the deer-by-deer version: look loaded dark, then on one by one."""
        steps, rest = self._sweep_order(e)
        look = {k: v for k, v in e["act"].items() if k != "on"}
        if not steps + rest:
            return
        with self.hub.lock:
            bridge_ok = self._sweep_fw(self.hub.bridge.get("build"))
            px = {m for m in steps + rest if bridge_ok and self._sweep_fw(self.hub.nodes.get(m, {}).get("build"))}
        code = 0x80 | (0x40 if e["sweep"] < 0 else 0) | min(63, e["sweepsec"])

        def send(mac, **kw):
            try:
                self.hub.command({"cmd": "set", "mac": mac, **kw})
            except ValueError:
                pass
            time.sleep(0.15)  # a moment between reindeer, so the radio isn't flooded

        old = [m for m in steps + rest if m not in px]
        for mac in old:  # load the look with the lights off, so each starts straight into it
            send(mac, on=0, **look)
        if old:
            time.sleep(0.6)  # let the ~300 ms fade-out finish
        t0 = time.monotonic()
        for mac in [m for m in steps + rest if m in px]:  # in sweep order: tiny start skew
            send(mac, on=code, **look)
        gap = e["sweepsec"] / max(1, len(steps) - 1) if len(steps) > 1 else 0
        for i, mac in enumerate(steps):
            if mac in px:
                continue
            time.sleep(max(0, t0 + i * gap - time.monotonic()))
            send(mac, on=1)
        if any(m not in px for m in rest):
            time.sleep(max(0, t0 + e["sweepsec"] - time.monotonic()))
            for mac in rest:
                if mac not in px:
                    send(mac, on=1)
        if px:  # the dashboard shows plain "on" once the sweep has started
            with self.hub.lock:
                for m in px:
                    if m in self.hub.nodes:
                        self.hub.nodes[m]["on"] = 1

    def _do(self, e):
        log_event(f"Schedule: {e['name'] or e['time']} -> {e['act']}"
                  + (f" (sweep {'forward' if e['sweep'] > 0 else 'backward'}, {e['sweepsec']} s)" if e.get("sweep") else ""))
        if e.get("sweep") and e["act"].get("on") == 1:
            return self._do_sweep(e)
        for mac in self._targets(e):
            try:
                self.hub.command({"cmd": "set", "mac": mac, **e["act"]})
            except ValueError:
                pass
            time.sleep(0.15)  # a moment between reindeer, so the radio isn't flooded

    def _run(self):
        while True:
            time.sleep(10)
            now = time.localtime()
            hm, today = time.strftime("%H:%M", now), time.strftime("%Y-%m-%d", now)
            due = []
            with self.lock:
                for e in self.entries:
                    if not e["on"] or self.fired.get(e["id"]) == today or not self._today(e, now):
                        continue
                    # Its time came within the last 5 minutes (the Pi may have been busy)
                    mins = lambda s: int(s[:2]) * 60 + int(s[3:])
                    if 0 <= mins(hm) - mins(e["time"]) < 5:
                        self.fired[e["id"]] = today
                        if e["once"]:
                            e["on"] = False
                        due.append(dict(e))
                if due:
                    self._save()
            for e in due:
                self._do(e)
            if due:
                self.hub.broadcast()


# ---------------- web server ----------------

def make_handler(hub):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *a):
            pass

        def _send(self, code, body, ctype="application/json"):
            data = body if isinstance(body, bytes) else body.encode()
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(data)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(data)

        def do_GET(self):
            path = self.path.split("?")[0]
            if path == "/api/state":
                return self._send(200, json.dumps(hub.snapshot()))
            if path == "/api/events":
                return self._events()
            if path == "/api/log":  # newest event log lines for the dashboard
                return self._send(200, json.dumps({"lines": EV.tail() if EV else [],
                                                   "file": EV.path if EV else None}))
            if path == "/log.txt":  # the whole current log file, to read or save from a browser
                try:
                    with open(EV.path if EV and EV.path else LOG_FILE, "rb") as fh:
                        return self._send(200, fh.read(), "text/plain; charset=utf-8")
                except OSError:
                    return self._send(404, "no log yet", "text/plain")
            if path == "/api/cam.jpg":  # newest live picture; asking keeps the camera on
                cam = hub.cam
                if not cam or not cam.want():
                    return self._send(503, "no camera", "text/plain")
                t = time.time()
                while cam.jpeg is None and time.time() - t < 5 and cam.running():
                    time.sleep(0.1)
                data, ctype = cam.snapshot()
                return self._send(200, data, ctype) if data else self._send(503, cam.err or "no picture", "text/plain")
            if path == "/api/cam/snap":  # picture from the last scan
                if not hub.cam_snap:
                    return self._send(404, "no scan yet", "text/plain")
                return self._send(200, *hub.cam_snap)
            if path == "/api/cam/map":  # picture behind a camera-made map: ?mac=..
                q = dict(p.split("=", 1) for p in self.path.partition("?")[2].split("&") if "=" in p)
                mac = q.get("mac", "").replace("%3A", ":").replace("%3a", ":").upper()
                with hub.lock:
                    mc = ((hub.nodes.get(mac) or {}).get("map") or {}).get("cam") or {}
                fn = os.path.join(CAM_DIR, os.path.basename(mc.get("file", "")))
                if not mc or not os.path.isfile(fn):
                    return self._send(404, "no picture", "text/plain")
                with open(fn, "rb") as fh:
                    return self._send(200, fh.read(), "image/bmp" if fn.endswith(".bmp") else "image/jpeg")
            if path == "/":
                path = "/index.html"
            f = os.path.normpath(os.path.join(STATIC, path.lstrip("/")))
            if not f.startswith(STATIC) or not os.path.isfile(f):
                return self._send(404, "not found", "text/plain")
            ctype = {"html": "text/html", "js": "text/javascript", "css": "text/css",
                     "svg": "image/svg+xml"}.get(f.rsplit(".", 1)[-1], "application/octet-stream")
            with open(f, "rb") as fh:
                self._send(200, fh.read(), ctype + "; charset=utf-8")

        def do_POST(self):
            if self.path == "/api/firmware":
                try:
                    n = int(self.headers.get("Content-Length", 0))
                    if n > 4 * 1024 * 1024:
                        raise ValueError("file too big")
                    kind, build = hub.store_fw(self.rfile.read(n))
                    return self._send(200, json.dumps({"ok": True, "kind": kind, "build": build}))
                except ValueError as e:
                    return self._send(400, json.dumps({"ok": False, "error": str(e)}))
            if self.path != "/api/cmd":
                return self._send(404, "{}")
            try:
                n = int(self.headers.get("Content-Length", 0))
                hub.command(json.loads(self.rfile.read(n) or b"{}"))
                self._send(200, '{"ok":true}')
            except (ValueError, KeyError, TypeError) as e:
                self._send(400, json.dumps({"ok": False, "error": str(e)}))

        def _events(self):
            q = queue.Queue(maxsize=20)
            hub.listeners.add(q)
            self.send_response(200)
            self.send_header("Content-Type", "text/event-stream")
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            try:
                self.wfile.write(f"data: {json.dumps(hub.snapshot())}\n\n".encode())
                self.wfile.flush()
                while True:
                    try:
                        data = q.get(timeout=1.0)
                        # drain to the newest snapshot
                        while not q.empty():
                            data = q.get_nowait()
                    except queue.Empty:
                        data = json.dumps(hub.snapshot())  # keeps "seen Xs ago" ticking
                    self.wfile.write(f"data: {data}\n\n".encode())
                    self.wfile.flush()
            except (BrokenPipeError, ConnectionResetError, OSError):
                pass
            finally:
                hub.listeners.discard(q)

    return Handler


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", help="serial port of the bridge ESP32 (default: auto)")
    ap.add_argument("--http", type=int, default=8080, help="web port (default 8080)")
    ap.add_argument("--bind", default="0.0.0.0", help="address to listen on (127.0.0.1 = screen only)")
    ap.add_argument("--demo", action="store_true", help="run with fake reindeer")
    args = ap.parse_args()

    global EV
    EV = EventLog(os.path.join(LOG_DIR, "demo.log") if args.demo else LOG_FILE)
    log_event(f"Controller started (pid {os.getpid()}{', demo' if args.demo else ''})")

    def thread_crash(a):
        if a.exc_type is not SystemExit:
            log_event(f"Thread {a.thread.name if a.thread else '?'} crashed: "
                      + "".join(traceback.format_exception(a.exc_type, a.exc_value, a.exc_traceback)).strip()
                      .replace("\n", " | "), "ERROR")
    threading.excepthook = thread_crash

    def stop(signum, _frame):
        log_event(f"Controller stopping ({signal.Signals(signum).name})")
        sys.exit(0)
    signal.signal(signal.SIGTERM, stop)

    hub = Hub()
    hub.cam = DemoCamera(DEMO_LIT) if args.demo else Camera()
    worker = demo_worker if args.demo else serial_worker
    wargs = (hub,) if args.demo else (hub, args.port)
    threading.Thread(target=worker, args=wargs, daemon=True, name="serial").start()
    threading.Thread(target=hub.ota_worker, daemon=True, name="ota").start()
    threading.Thread(target=hub.health_worker, daemon=True, name="health").start()

    srv = ThreadingHTTPServer((args.bind, args.http), make_handler(hub))
    srv.daemon_threads = True
    print(f"Dashboard on http://localhost:{args.http}", flush=True)
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        log_event("Controller stopping (Ctrl+C)")
    except Exception:
        log_event("Controller crashed: " + traceback.format_exc().strip().replace("\n", " | "), "ERROR")
        raise


if __name__ == "__main__":
    main()
