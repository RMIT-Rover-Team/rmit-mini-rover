#!/usr/bin/env python3
"""RMIT Mini Rover ground station (runs on the laptop).

One window with everything: a top-down diagram of the rover showing how hard
and which way each motor is being driven, the controller state, a scrolling
motor history, link and camera telemetry, an event log, and a box for every
camera the Pi streams.

It replaces control_broadcaster_d.py: it reads the Xbox controller (or the
keyboard), sends the same DATA packets to the Pi at 60 Hz, and works out each
wheel's output with the same mixer as control_listener_d.cpp. It also replaces
camera_listener.py / camera_vision.py: it receives the same RTP/H.264 streams
on ports 5000+ and, with --detect, runs YOLO on them. Run only one of these
programs at a time, since they share the same ports.

    python src/gui/rover_dashboard.py                 # drive the rover
    python src/gui/rover_dashboard.py --demo          # simulated rover, sends nothing
    python src/gui/rover_dashboard.py --detect        # plus YOLO object detection
    python src/gui/rover_dashboard.py --no-send       # watch only, never drive

Keyboard (window focused): W/S drive, A/D turn, Q/E strafe, Space brake,
hold Shift for full power. Click a camera to enlarge it. Esc quits.
"""
import argparse
import json
import math
import os
import random
import shlex
import shutil
import signal
import socket
import subprocess
import sys
import textwrap
import threading
import time
from collections import Counter, deque
from pathlib import Path

os.environ.setdefault("SDL_JOYSTICK_ALLOW_BACKGROUND_EVENTS", "1")
os.environ.setdefault("PYGAME_HIDE_SUPPORT_PROMPT", "1")
import pygame  # noqa: E402  (pip install pygame-ce)

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / "src"))
from autonomy import (ACQUIRE, LOST, NO_VISION, SEARCH, TRACK, Detection, DetectionResult,  # noqa: E402
                      FollowConfig, PersonFollower, body_motion, mix_packet)
from autonomy.follower import with_overrides  # noqa: E402
from autonomy.rover import CPP_NAMES, FORWARD_STICK, WHEELS, physical  # noqa: E402
from pygame._sdl2 import controller as sdl_controller  # noqa: E402
from autonomy.sim import SimWorld  # noqa: E402


def load_env():
    """Read IP/PORT from the first .env found (same file control_broadcaster_d.py uses)."""
    values = {}
    for folder in (Path.cwd(), REPO, REPO / "src/controllers/daniel", Path(__file__).parent):
        env = folder / ".env"
        if env.is_file():
            for line in env.read_text().splitlines():
                key, sep, value = line.partition("=")
                if sep and not key.strip().startswith("#"):
                    values[key.strip()] = value.strip().strip("\"'")
            break
    return values


ENV = load_env()
p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
p.add_argument("--ip", default=ENV.get("IP"), help="Raspberry Pi address (default: IP in .env)")
p.add_argument("--port", type=int, default=int(ENV.get("PORT", 5005)), help="control port (default: PORT in .env, else 5005)")
p.add_argument("--no-send", action="store_true", help="show everything but never send drive commands")
p.add_argument("--demo", action="store_true", help="simulate inputs and cameras; sends nothing")
p.add_argument("--base-port", type=int, default=5000, help="first camera port; must match the broadcaster")
p.add_argument("--cameras", type=int, default=8, help="how many camera ports to listen on")
p.add_argument("--announce-port", type=int, default=4999, help="camera-name port; must match the broadcaster")
p.add_argument("--latency", type=int, default=100, help="camera jitter buffer in ms; raise on flaky Wi-Fi")
p.add_argument("--cam-width", type=int, default=1280, help="camera frames are decoded at this size")
p.add_argument("--cam-height", type=int, default=720)
p.add_argument("--detect", action="store_true", help="run YOLO object detection on the cameras")
p.add_argument("--model", default="yolo26n.pt", help="Ultralytics model for --detect")
p.add_argument("--conf", type=float, default=0.35, help="minimum detection confidence")
p.add_argument("--device", help="mps, cuda or cpu for --detect (default: fastest available)")
p.add_argument("--size", help="window size in points, e.g. 1920x1080 (default: fits the screen)")
p.add_argument("--scale", type=float, default=1.0, help="make all text and graphics bigger or smaller, e.g. 1.25")
p.add_argument("--screenshot", metavar="PNG", help="save a screenshot after a few seconds and quit")
p.add_argument("--auto", action="store_true", help="start in autonomous (person following) mode")
p.add_argument("--follow-cam", type=int, metavar="PORT", help="camera the autonomy steers by (default: the Pi camera)")
p.add_argument("--follow-size", type=float, help="how big the person's box should be when following, as a "
               "fraction of frame height; bigger = follow closer (default 0.65)")
p.add_argument("--hfov", type=float, help="follow camera's horizontal field of view in degrees (default 66)")
p.add_argument("--flip-x", action="store_true", help="the follow camera's image is mirrored")
a = p.parse_args()

SENDING = bool(a.ip) and not a.no_send and not a.demo
DEADZONE = 0.15  # same as control_broadcaster_d.py
PI_FAILSAFE_MS = 200  # control_listener_d.cpp stops the motors after this long without a packet
CAM_W, CAM_H = a.cam_width, a.cam_height
CAM_FRAME_BYTES = CAM_W * CAM_H * 3
CAPS = "application/x-rtp,media=video,encoding-name=H264,payload=96,clock-rate=90000"
STALE_S, LOST_S = 1.0, 3.0
HISTORY = 600  # motor history samples (10 s at 60 Hz)
DESIGN_W, DESIGN_H = 1600, 940  # window size (points) the layout is drawn for at scale 1

# wiringPi pins from control_listener_d.cpp: (forward, backward)
# The real wheels and the pins that drive each one physically forward / backward. On this rover
# the C++ code's front is the real back, so each real wheel is a different C++ wheel (see rover.py).
MOTORS = [(code, name, pins) for code, name, _, pins in WHEELS]
MOTOR_CPP = [CPP_NAMES[k] for _, _, k, _ in WHEELS]  # the C++ name of each real wheel

# ---- Theme ----
BG = (5, 9, 14)
PANEL = (10, 17, 26)
PANEL_HI = (14, 24, 36)
EDGE = (26, 48, 66)
GRID = (12, 22, 32)
CYAN = (0, 229, 255)
CYAN_DIM = (0, 96, 116)
GREEN = (60, 255, 160)
AMBER = (255, 176, 40)
RED = (255, 60, 90)
VIOLET = (170, 120, 255)
TEXT = (205, 228, 238)
MUTED = (96, 126, 146)
FAINT = (52, 72, 90)
MOTOR_COLORS = [(0, 229, 255), (120, 150, 255), (255, 90, 200), (255, 196, 70)]
MODE_COLORS = {"DRIVE": GREEN, "PIVOT": AMBER, "STRAFE L": VIOLET, "STRAFE R": VIOLET,
               "BRAKE": RED, "IDLE": MUTED}

running = True
started = time.monotonic()


# ---- Event log ----

log_lock = threading.Lock()
events = deque(maxlen=200)


def log(msg, level="info"):
    with log_lock:
        events.append((time.strftime("%H:%M:%S"), level, msg))
    print(f"[{level}] {msg}")


# ---- Inputs, packets and the motor mixer ----

class Inputs:
    __slots__ = "lx ly rx ry a b x y lb rb lt rt".split()

    def __init__(self):
        self.lx = self.ly = self.rx = self.ry = 0.0
        self.a = self.b = self.x = self.y = self.lb = self.rb = 0
        self.lt = self.rt = -1.0  # Xbox triggers rest at -1


def dz(v):
    return 0.0 if abs(v) < DEADZONE else v


def read_gamepad(c):
    """Inputs from an SDL game controller: named sticks, triggers and buttons, right on every platform.

    The packet's left_ud is set so stick up drives the real rover forward (rover.FORWARD_STICK);
    the right stick is sent with up = +."""
    i = Inputs()
    ax = lambda a_: max(-1.0, min(1.0, c.get_axis(a_) / 32767))  # noqa: E731
    btn = lambda b_: int(c.get_button(b_))  # noqa: E731
    i.lx = dz(ax(pygame.CONTROLLER_AXIS_LEFTX))
    i.ly = dz(-ax(pygame.CONTROLLER_AXIS_LEFTY)) * FORWARD_STICK  # SDL: stick up = -1
    i.rx = dz(ax(pygame.CONTROLLER_AXIS_RIGHTX))
    i.ry = dz(-ax(pygame.CONTROLLER_AXIS_RIGHTY))
    i.lt = ax(pygame.CONTROLLER_AXIS_TRIGGERLEFT) * 2 - 1  # 0..1 -> -1 (released) .. 1
    i.rt = ax(pygame.CONTROLLER_AXIS_TRIGGERRIGHT) * 2 - 1
    i.a, i.b = btn(pygame.CONTROLLER_BUTTON_A), btn(pygame.CONTROLLER_BUTTON_B)
    i.x, i.y = btn(pygame.CONTROLLER_BUTTON_X), btn(pygame.CONTROLLER_BUTTON_Y)
    i.lb = btn(pygame.CONTROLLER_BUTTON_LEFTSHOULDER)
    i.rb = btn(pygame.CONTROLLER_BUTTON_RIGHTSHOULDER)
    return i


def read_controller(js):
    """Raw joystick fallback for controllers SDL has no mapping for (old broadcaster's axis/button numbers)."""
    i = Inputs()
    axis = lambda n: js.get_axis(n) if n < js.get_numaxes() else 0.0  # noqa: E731
    button = lambda n: int(js.get_button(n)) if n < js.get_numbuttons() else 0  # noqa: E731
    i.lx, i.ly, i.rx, i.ry = dz(axis(0)), dz(axis(1)), dz(axis(2)), dz(axis(3))
    i.lt, i.rt = (axis(4), axis(5)) if js.get_numaxes() > 5 else (-1.0, -1.0)
    i.a, i.b, i.x, i.y, i.lb, i.rb = (button(n) for n in range(6))
    return i


def read_keyboard():
    """Inputs from the keyboard, or None when no drive key is held."""
    if not pygame.key.get_focused():
        return None
    k = pygame.key.get_pressed()
    held = lambda *keys: any(k[key] for key in keys)  # noqa: E731
    keys = (pygame.K_w, pygame.K_s, pygame.K_a, pygame.K_d, pygame.K_UP, pygame.K_DOWN,
            pygame.K_LEFT, pygame.K_RIGHT, pygame.K_q, pygame.K_e, pygame.K_SPACE)
    if not held(*keys):
        return None
    power = 1.0 if pygame.key.get_mods() & pygame.KMOD_SHIFT else 0.6
    i = Inputs()
    i.ly = power * (held(pygame.K_w, pygame.K_UP) - held(pygame.K_s, pygame.K_DOWN)) * FORWARD_STICK
    i.lx = power * (held(pygame.K_d, pygame.K_RIGHT) - held(pygame.K_a, pygame.K_LEFT))
    i.lb, i.rb, i.a = int(held(pygame.K_q)), int(held(pygame.K_e)), int(held(pygame.K_SPACE))
    return i


DEMO_SCRIPT = [  # (seconds, label, lx, ly, lb, rb, a)
    (3.0, "forward", 0.0, -0.8, 0, 0, 0),
    (3.0, "arc right", 0.55, -0.7, 0, 0, 0),
    (2.5, "pivot left", -0.75, 0.0, 0, 0, 0),
    (2.5, "strafe right", 0.0, 0.0, 0, 1, 0),
    (2.5, "strafe left", 0.0, 0.0, 1, 0, 0),
    (3.0, "reverse", -0.3, 0.6, 0, 0, 0),
    (1.0, "brake", 0.0, 0.0, 0, 0, 1),
    (1.5, "idle", 0.0, 0.0, 0, 0, 0),
]
DEMO_LENGTH = sum(s[0] for s in DEMO_SCRIPT)


def demo_inputs(t):
    t %= DEMO_LENGTH
    for length, _, lx, ly, lb, rb, btn_a in DEMO_SCRIPT:
        if t < length:
            ease = min(1.0, t / 0.6, (length - t) / 0.6)  # ramp sticks in and out
            wobble = 0.08 * math.sin(time.monotonic() * 3.1)
            i = Inputs()
            i.lx = dz(lx * ease + (wobble if lx else 0))
            i.ly = dz(-ly * ease) * FORWARD_STICK  # script uses stick-up-negative, like SDL
            i.rx = dz(0.5 * math.sin(time.monotonic() * 0.7))
            i.lb, i.rb, i.a = lb, rb, btn_a
            return i
        t -= length
    return Inputs()


def packet(i):
    # Same format as control_broadcaster_d.py: DATA:leftX:rightX:rightY:A:B:X:Y:LB:RB:LT:RT:leftY
    return (f"DATA:{i.lx:.2f}:{i.rx:.2f}:{i.ry:.2f}:{i.a}:{i.b}:{i.x}:{i.y}:"
            f"{i.lb}:{i.rb}:{i.lt:.2f}:{i.rt:.2f}:{i.ly:.2f}")


def mix(message):
    """What control_listener_d.cpp does with a packet (shared with the autonomy code)."""
    return mix_packet(message)


# ---- Cameras ----

class Meter:
    """Events per second over the last second."""

    def __init__(self):
        self.times = deque()

    def tick(self, now):
        self.times.append(now)

    def rate(self, now):
        while self.times and now - self.times[0] > 1.0:
            self.times.popleft()
        return len(self.times)


class CameraFeed:
    """One camera port: gst-launch decodes it into fixed-size BGR frames on a background thread."""

    demo = False

    def __init__(self, port, receive=True):
        self.port = port
        self.label = None
        self.raw = None
        self.frame_id = 0
        self.frame_time = 0.0
        self.frames = 0
        self.restarts = 0
        self.meter = Meter()
        self.lock = threading.Lock()
        self.proc = None
        self.last_error = None
        self.fresh = False  # new frame not yet seen by the detector
        self.annotated = None
        self.annotated_time = 0.0
        self.detections = None
        self.det_result = None  # latest DetectionResult, for the autonomy
        self._surface = (None, None)
        self._scaled = (None, None)
        if GST and receive:
            threading.Thread(target=self.receive, daemon=True).start()

    def pipeline(self):
        return (f'udpsrc port={self.port} caps="{CAPS}" '
                f"! rtpjitterbuffer latency={a.latency} drop-on-latency=true "
                f"! rtph264depay ! h264parse ! decodebin ! videoconvert ! videoscale add-borders=true "
                f"! video/x-raw,format=BGR,width={CAM_W},height={CAM_H},pixel-aspect-ratio=1/1 "
                f"! fdsink fd=1 sync=false")

    def receive(self):
        while running:
            self.proc = subprocess.Popen([GST, "-q"] + shlex.split(self.pipeline()),
                                         stdout=subprocess.PIPE, stderr=subprocess.PIPE)
            threading.Thread(target=self.watch_errors, args=(self.proc,), daemon=True).start()
            had_frames = False
            while running:
                data = self.proc.stdout.read(CAM_FRAME_BYTES)
                if len(data) < CAM_FRAME_BYTES:
                    break
                now = time.monotonic()
                if not had_frames:
                    log(f"[{self.port}] video online{': ' + self.label if self.label else ''}", "ok")
                    had_frames = True
                with self.lock:
                    self.raw, self.frame_time, self.fresh = data, now, True
                    self.frame_id += 1
                    self.frames += 1
                self.meter.tick(now)
            self.proc.wait()
            if running:
                self.restarts += 1
                if had_frames:
                    log(f"[{self.port}] stream stopped, restarting", "warn")
                time.sleep(2)

    def watch_errors(self, proc):
        for line in proc.stderr:
            text = line.decode(errors="replace").strip()
            if (text.startswith("ERROR") or "erroneous pipeline" in text) and text != self.last_error:
                self.last_error = text
                log(f"[{self.port}] {text[:110]}", "error")

    def take_fresh(self):
        with self.lock:
            if not self.fresh:
                return None
            self.fresh = False
            return self.raw

    def age(self, now):
        return now - self.frame_time if self.frame_time else None

    def surface(self, now):
        """Latest frame as a pygame Surface (annotated if detection is keeping up)."""
        use_annotated = self.annotated is not None and now - self.annotated_time < 1.0
        key = ("a", self.annotated_time) if use_annotated else ("r", self.frame_id)
        if self._surface[0] != key:
            data = self.annotated if use_annotated else self.raw
            if data is None:
                return None
            self._surface = (key, pygame.image.frombuffer(data, (CAM_W, CAM_H), "BGR"))
        return self._surface[1]

    def scaled(self, now, size):
        surf = self.surface(now)
        if surf is None:
            return None
        key = (self._surface[0], size)
        if self._scaled[0] != key:
            self._scaled = (key, pygame.transform.smoothscale(surf, size))
        return self._scaled[1]

    def stop(self):
        if self.proc is not None and self.proc.poll() is None:
            self.proc.terminate()


class DemoFeed(CameraFeed):
    """A fake camera that renders a moving floor grid from the commanded motion."""

    demo = True

    def __init__(self, port, label, facing):
        super().__init__(port, receive=False)
        self.label, self.facing = label, facing
        self.dist = self.side = self.yaw = 0.0
        self.canvas = pygame.Surface((CAM_W, CAM_H))
        self.person_box = None  # simulated person's box (fractions of the frame), drawn into the picture
        self.last = 0.0

    def update(self, now, motion, dt):
        vx, vy, w = motion
        self.dist += self.facing * vy * dt * 0.04
        self.side += self.facing * vx * dt * 1.6
        self.yaw += self.facing * w * dt * 2.0
        if now - self.last < 1 / 30:
            return
        self.last = now
        c, wd, ht = self.canvas, CAM_W, CAM_H
        horizon = int(ht * 0.42)
        for y in range(0, horizon, 4):  # sky
            t = y / horizon
            c.fill((int(8 + 20 * t), int(16 + 34 * t), int(30 + 50 * t)), (0, y, wd, 4))
        for y in range(horizon, ht, 4):  # floor
            t = (y - horizon) / (ht - horizon)
            c.fill((int(16 + 24 * t), int(20 + 18 * t), int(18 + 10 * t)), (0, y, wd, 4))
        vp = (wd / 2 + math.sin(self.yaw * 0.02) * wd * 0.3, horizon)
        for k in range(-12, 13):
            x = wd / 2 + (k + (self.side / 40) % 1) * wd * 0.18
            pygame.draw.aaline(c, (40, 120, 110), vp, (x, ht))
        for k in range(12):
            z = (k + (self.dist % 1)) / 12
            y = horizon + (ht - horizon) * (z ** 2.2)
            shade = int(40 + 100 * z)
            pygame.draw.line(c, (20, shade, shade - 10), (0, y), (wd, y))
        pygame.draw.line(c, (60, 160, 170), (0, horizon), (wd, horizon))
        for n, (bx, size) in enumerate(((0.2, 60), (0.72, 90), (0.5, 40))):  # distant blocks
            x = (bx * wd - math.sin(self.yaw * 0.02) * wd * 0.3 + self.side * 0.5 * (n + 1)) % (wd + 200) - 100
            pygame.draw.rect(c, (24, 40, 58), (x, horizon - size, size * 0.8, size))
            pygame.draw.rect(c, (40, 80, 100), (x, horizon - size, size * 0.8, size), 1)
        if self.person_box:
            draw_person(c, self.person_box)
        self.frame_time = now
        self.frame_id += 1
        self.frames += 1
        self.meter.tick(now)

    def surface(self, now):
        self._surface = (("demo", self.frame_id), self.canvas)  # new key per frame, so scaled() refreshes
        return self.canvas if self.frames else None


def draw_person(c, box):
    """A simple standing figure filling box (fractions of the canvas)."""
    W, H = c.get_size()
    x1, y1, x2, y2 = box[0] * W, box[1] * H, box[2] * W, box[3] * H
    w, h = x2 - x1, y2 - y1
    if w < 2 or h < 4:
        return
    leg = (34, 44, 70)
    pygame.draw.rect(c, leg, (x1 + w * 0.12, y1 + h * 0.52, w * 0.32, h * 0.48))
    pygame.draw.rect(c, leg, (x1 + w * 0.56, y1 + h * 0.52, w * 0.32, h * 0.48))
    pygame.draw.rect(c, (196, 84, 64), (x1 + w * 0.08, y1 + h * 0.17, w * 0.84, h * 0.38), border_radius=int(w * 0.15))
    pygame.draw.rect(c, (170, 70, 54), (x1 - w * 0.06, y1 + h * 0.19, w * 0.16, h * 0.32), border_radius=int(w * 0.08))
    pygame.draw.rect(c, (170, 70, 54), (x2 - w * 0.10, y1 + h * 0.19, w * 0.16, h * 0.32), border_radius=int(w * 0.08))
    pygame.draw.ellipse(c, (224, 182, 150), (x1 + w * 0.28, y1, w * 0.44, h * 0.15))


def listen_for_announcements(feeds_by_port):
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        sock.bind(("", a.announce_port))
    except OSError as e:
        log(f"camera names unavailable, port {a.announce_port} busy ({e.strerror})", "warn")
        return
    sock.settimeout(1)
    while running:
        try:
            data, sender = sock.recvfrom(65536)
            announced = {int(port): info if isinstance(info, str) else info["label"]
                         for port, info in json.loads(data)["cameras"].items()}
        except socket.timeout:
            continue
        except (ValueError, KeyError, AttributeError, TypeError):
            log("ignoring a malformed camera announcement", "warn")
            continue
        global broadcaster_seen
        broadcaster_seen = (sender[0], time.monotonic())
        for port, feed in feeds_by_port.items():
            label = announced.get(port)
            if label != feed.label:
                log(f"[{port}] {'camera: ' + label if label else 'camera gone'}", "ok" if label else "warn")
                feed.label = label


broadcaster_seen = (None, 0.0)
detector = {"status": "off", "fps": 0.0, "device": None}


def ensure_detector(feeds):
    """Start YOLO once, if it isn't running already (--detect, or on switching to autonomous)."""
    if detector["status"] == "off":
        detector["status"] = "starting"
        threading.Thread(target=detector_loop, args=(feeds,), daemon=True).start()


def detector_loop(feeds):
    detector["status"] = "loading"
    try:
        import numpy as np
        import torch
        from ultralytics import YOLO
    except ImportError as e:
        detector["status"] = "missing packages"
        log(f"detection off: {e} (pip install -r src/cameras/requirements-vision.txt)", "error")
        return
    device = a.device or ("mps" if torch.backends.mps.is_available()
                          else "cuda" if torch.cuda.is_available() else "cpu")
    detector["device"] = device
    try:
        model = YOLO(a.model)
    except Exception as e:  # bad path, download failure, ...
        detector["status"] = "model failed"
        log(f"detection off: could not load {a.model}: {e}", "error")
        return
    detector["status"] = "running"
    log(f"YOLO {a.model} running on {device}", "ok")
    meter = Meter()
    while running:
        batch = [(f, raw) for f in feeds if (raw := f.take_fresh()) is not None]
        if not batch:
            time.sleep(0.005)
            continue
        frames = [np.frombuffer(raw, np.uint8).reshape(CAM_H, CAM_W, 3) for _, raw in batch]
        results = model(frames, device=device, conf=a.conf, verbose=False)
        now = time.monotonic()
        meter.tick(now)
        detector["fps"] = meter.rate(now)
        for (feed, _), r in zip(batch, results):
            feed.annotated, feed.annotated_time = r.plot().tobytes(), now
            b = r.boxes
            feed.det_result = DetectionResult(now, [
                Detection(*xyxy, conf=conf, label=r.names[int(cls)])
                for xyxy, conf, cls in zip(b.xyxyn.tolist(), b.conf.tolist(), b.cls.tolist())])
            counts = Counter(r.names[int(c)] for c in r.boxes.cls)
            seen = ", ".join(f"{n} {name}" if n > 1 else name for name, n in sorted(counts.items())) or "nothing"
            if seen != feed.detections:
                feed.detections = seen
                if seen != "nothing":
                    log(f"[{feed.port}] sees {seen}", "detect")


# ---- Drawing helpers ----
#
# All sizes below are written in points (the layout at 1600x940) and go through
# u() / font(), which multiply by U: the display's pixel ratio (2 on a Retina
# Mac) times a zoom that keeps the layout in proportion to the window size.
# That way the window is drawn at the screen's full resolution and looks the
# same, just sharper, at any size.

U = 1.0
_fonts = {}
_text_cache = {}


def set_scale(scale):
    """Change U. Caches are keyed by pixel size, so switching back and forth within a frame is cheap."""
    global U
    U = scale


def u(v):
    """Points -> pixels (at least 1 pixel for anything non-zero)."""
    px = int(round(v * U))
    return px if px or not v else (1 if v > 0 else -1)


def font(size, bold=False):
    key = (u(size), bold)
    if key not in _fonts:
        _fonts[key] = pygame.font.SysFont("menlo,sfmono,consolas,dejavusansmono,monospace", key[0], bold=bold)
    return _fonts[key]


def text(surf, s, pos, size=13, color=TEXT, bold=False, anchor="topleft"):
    key = (s, u(size), color, bold)
    img = _text_cache.get(key)
    if img is None:
        if len(_text_cache) > 4000:
            _text_cache.clear()
        img = _text_cache[key] = font(size, bold).render(s, True, color)
    r = img.get_rect(**{anchor: (int(pos[0]), int(pos[1]))})
    surf.blit(img, r)
    return r


def lerp(c1, c2, t):
    t = max(0.0, min(1.0, t))
    return tuple(int(x + (y - x) * t) for x, y in zip(c1, c2))


def speed_color(v):
    return GREEN if v > 0 else AMBER if v < 0 else MUTED


def glow(surf, rect, color, strength, radius=10):
    """Soft halo around rect."""
    if strength <= 0.02:
        return
    pad = u(14)
    g = pygame.Surface((rect.w + pad * 2, rect.h + pad * 2), pygame.SRCALPHA)
    for k in range(5, 0, -1):
        alpha = int(strength * 26 * (6 - k))
        grow = k * 2.5 * U
        pygame.draw.rect(g, (*color, alpha), (pad - grow, pad - grow, rect.w + grow * 2, rect.h + grow * 2),
                         width=u(3), border_radius=u(radius + k * 2))
    surf.blit(g, (rect.x - pad, rect.y - pad))


def brackets(surf, rect, color, length=12, width=2):
    x0, y0, x1, y1 = rect.left, rect.top, rect.right - 1, rect.bottom - 1
    length, width = u(length), u(width)
    for (cx, cy, dx, dy) in ((x0, y0, 1, 1), (x1, y0, -1, 1), (x0, y1, 1, -1), (x1, y1, -1, -1)):
        pygame.draw.line(surf, color, (cx, cy), (cx + dx * length, cy), width)
        pygame.draw.line(surf, color, (cx, cy), (cx, cy + dy * length), width)


def panel(surf, rect, title, accent=CYAN, right=None, right_color=MUTED):
    """Framed HUD panel; returns the content rect."""
    pygame.draw.rect(surf, PANEL, rect, border_radius=u(6))
    pygame.draw.rect(surf, EDGE, rect, u(1), border_radius=u(6))
    brackets(surf, rect, accent)
    pygame.draw.rect(surf, accent, (rect.x + u(12), rect.y + u(11), u(3), u(13)))
    text(surf, title, (rect.x + u(22), rect.y + u(9)), 13, TEXT, bold=True)
    if right:
        text(surf, right, (rect.right - u(14), rect.y + u(10)), 12, right_color, anchor="topright")
    pygame.draw.line(surf, EDGE, (rect.x + u(10), rect.y + u(32)), (rect.right - u(10), rect.y + u(32)), u(1))
    return pygame.Rect(rect.x + u(12), rect.y + u(40), rect.w - u(24), rect.h - u(50))


def pill(surf, pos, label, value, color, anchor="topright"):
    """Header status chip: small LABEL then value, with a status dot."""
    w = font(11).size(label)[0] + font(13, True).size(value)[0] + u(44)
    r = pygame.Rect(0, 0, w, u(28))
    setattr(r, anchor, pos)
    pygame.draw.rect(surf, PANEL_HI, r, border_radius=u(14))
    pygame.draw.rect(surf, lerp(color, PANEL, 0.55), r, u(1), border_radius=u(14))
    pygame.draw.circle(surf, color, (r.x + u(14), r.centery), u(4))
    lx = text(surf, label, (r.x + u(24), r.centery), 11, MUTED, anchor="midleft").right
    text(surf, value, (lx + u(8), r.centery), 13, TEXT, bold=True, anchor="midleft")
    return r


def arrow(surf, start, end, color, width=3, head=10):
    sx, sy = start
    ex, ey = end
    width, head = u(width), u(head)
    length = math.hypot(ex - sx, ey - sy)
    if length < head * 0.5:
        return
    ux, uy = (ex - sx) / length, (ey - sy) / length
    base = (ex - ux * head, ey - uy * head)
    pygame.draw.line(surf, color, start, base, width)
    pygame.draw.polygon(surf, color, [(ex, ey), (base[0] - uy * head * 0.6, base[1] + ux * head * 0.6),
                                      (base[0] + uy * head * 0.6, base[1] - ux * head * 0.6)])


def triangle(surf, center, size, up, color):
    cx, cy = center
    size = u(size)
    s = size if up else -size
    pygame.draw.polygon(surf, color, [(cx, cy - s), (cx - size, cy + s * 0.7), (cx + size, cy + s * 0.7)])


def fmt_duration(s):
    s = int(s)
    return f"{s // 3600:02d}:{s // 60 % 60:02d}:{s % 60:02d}"


# ---- Panels ----

def draw_background(size):
    bg = pygame.Surface(size)
    bg.fill(BG)
    step = u(32)
    for x in range(0, size[0], step):
        pygame.draw.line(bg, GRID, (x, 0), (x, size[1]), u(1))
    for y in range(0, size[1], step):
        pygame.draw.line(bg, GRID, (0, y), (size[0], y), u(1))
    vignette = pygame.Surface(size, pygame.SRCALPHA)
    for k in range(40):
        pygame.draw.rect(vignette, (0, 0, 0, 5), (k * u(6), k * u(4), size[0] - k * u(12), size[1] - k * u(8)), u(8))
    bg.blit(vignette, (0, 0))
    return bg


def draw_header(surf, rect, st, now):
    pygame.draw.rect(surf, PANEL, rect)
    pygame.draw.line(surf, CYAN_DIM, rect.bottomleft, rect.bottomright, u(1))
    pygame.draw.line(surf, CYAN, (rect.x, rect.bottom), (rect.x + u(260), rect.bottom), u(2))
    # Logo mark
    cx, cy = rect.x + u(34), rect.centery
    pygame.draw.circle(surf, CYAN, (cx, cy), u(15), u(2))
    pygame.draw.circle(surf, CYAN, (cx, cy), u(5))
    angle = now * 2
    pygame.draw.line(surf, CYAN, (cx, cy), (cx + math.cos(angle) * u(15), cy + math.sin(angle) * u(15)), u(2))
    text(surf, "RMIT MINI ROVER", (rect.x + u(60), rect.y + u(9)), 20, TEXT, bold=True)
    text(surf, "GROUND STATION  //  DRIVE + VISION TELEMETRY", (rect.x + u(61), rect.y + u(34)), 11, MUTED)

    # Mode badge
    mode = st["mode"]
    color = MODE_COLORS.get(mode, TEXT)
    badge = pygame.Rect(0, 0, u(220), u(38))
    badge.center = (rect.centerx - u(40), rect.centery)
    pulse = 0.5 + 0.5 * math.sin(now * 6) if mode == "BRAKE" else 1.0
    pygame.draw.rect(surf, lerp(PANEL, color, 0.12 * pulse), badge, border_radius=u(6))
    pygame.draw.rect(surf, color, badge, u(2), border_radius=u(6))
    text(surf, "MODE", (badge.x + u(12), badge.centery), 11, MUTED, anchor="midleft")
    text(surf, mode, (badge.right - u(14), badge.centery), 18, color, bold=True, anchor="midright")
    if a.demo:
        text(surf, "SIMULATION", (badge.centerx, badge.bottom + u(1)), 10, AMBER, bold=True, anchor="midtop")

    # Control badge: manual / autonomous
    auto = st["control"] == "AUTO"
    ccol = VIOLET if auto else CYAN
    cb = pygame.Rect(0, 0, u(196), u(38))
    cb.midright = (badge.left - u(10), rect.centery)
    glow_t = 0.5 + 0.5 * math.sin(now * 3) if auto else 0.0
    pygame.draw.rect(surf, lerp(PANEL, ccol, 0.10 + 0.12 * glow_t), cb, border_radius=u(6))
    pygame.draw.rect(surf, ccol, cb, u(2), border_radius=u(6))
    text(surf, "CONTROL", (cb.x + u(12), cb.centery), 11, MUTED, anchor="midleft")
    text(surf, "AUTONOMOUS" if auto else "MANUAL", (cb.right - u(14), cb.centery), 16, ccol, bold=True,
         anchor="midright")
    text(surf, "M / Y to switch", (cb.centerx, cb.bottom + u(1)), 10, FAINT, anchor="midtop")

    # Status chips, right to left
    x = rect.right - u(14)
    y = rect.y + u(15)
    r = pill(surf, (x, y), "", time.strftime("%H:%M:%S"), CYAN)
    x = r.left - u(8)
    if a.demo:
        link_color, link = AMBER, "DEMO / NOT SENDING"
    elif not SENDING:
        link_color, link = (MUTED, "WATCH ONLY") if a.no_send else (RED, "NO TARGET (.env IP)")
    elif st["send_error"]:
        link_color, link = RED, f"{a.ip}:{a.port} ERROR"
    else:
        link_color, link = GREEN, f"{a.ip}:{a.port}  {st['pkt_rate']} Hz"
    r = pill(surf, (x, y), "CTRL LINK", link, link_color)
    x = r.left - u(8)
    src_color = {"CONTROLLER": GREEN, "KEYBOARD": CYAN, "DEMO": AMBER, "AUTONOMY": VIOLET}.get(st["source"], RED)
    pill(surf, (x, y), "INPUT", st["source"], src_color)


_rings = {}


def floor_rings(ch):
    """Static rings under the rover, cached per size."""
    if ch not in _rings:
        ring = pygame.Surface((ch * 2, ch * 2), pygame.SRCALPHA)
        step = max(1, int(ch * 0.14))
        for k, rr in enumerate(range(int(ch * 0.98), int(ch * 0.55), -step)):
            pygame.draw.circle(ring, (*CYAN, 14 + k * 4), (ch, ch), rr, u(1))
        _rings.clear()
        _rings[ch] = ring
    return _rings[ch]


def draw_rover(surf, rect, st, now):
    inner = panel(surf, rect, "DRIVE SYSTEM  //  4WD MECANUM", right="wiringPi softPWM 0-100")
    motors, phases = st["motors"], st["phases"]
    vx, vy, w = body_motion(motors)

    # Size everything off the panel.
    cw = int(min(inner.w * 0.22, inner.h * 0.40))
    ch = int(cw * 1.45)
    cx, cy = inner.centerx, int(inner.y + inner.h * 0.47)
    chassis = pygame.Rect(0, 0, cw, ch)
    chassis.center = (cx, cy)
    ww, wh = int(cw * 0.30), int(ch * 0.36)

    # Floor rings + radar sweep (drawn straight on, faded toward the panel colour)
    surf.blit(floor_rings(ch), (cx - ch, cy - ch))
    sweep = now * 1.4
    for k in range(17, -1, -1):
        ang = sweep - k * 0.03
        pygame.draw.line(surf, lerp(PANEL, CYAN, max(0, 60 - k * 3) / 255), (cx, cy),
                         (cx + math.cos(ang) * ch * 0.98, cy + math.sin(ang) * ch * 0.98), u(2))

    # Chassis
    pygame.draw.rect(surf, (16, 30, 44), chassis, border_radius=u(14))
    pygame.draw.rect(surf, CYAN_DIM, chassis, u(2), border_radius=u(14))
    deck = chassis.inflate(-cw * 0.28, -ch * 0.22)
    pygame.draw.rect(surf, (12, 22, 33), deck, border_radius=u(8))
    pygame.draw.rect(surf, EDGE, deck, u(1), border_radius=u(8))
    for k in range(1, 4):  # vents
        y = deck.bottom - k * u(7)
        pygame.draw.line(surf, EDGE, (deck.x + u(10), y), (deck.right - u(10), y), u(1))
    # Front: camera mount + chevron
    cam = pygame.Rect(0, 0, cw * 0.34, u(12))
    cam.midtop = (cx, chassis.top + u(6))
    pygame.draw.rect(surf, (30, 50, 66), cam, border_radius=u(3))
    pygame.draw.circle(surf, CYAN, cam.center, u(4))
    text(surf, "FRONT", (cx, chassis.top - u(22)), 11, CYAN, bold=True, anchor="midbottom")
    triangle(surf, (cx, chassis.top - u(12)), 6, True, CYAN)
    # Pi board
    pi = pygame.Rect(0, 0, cw * 0.42, ch * 0.2)
    pi.center = (cx, cy - ch * 0.26)
    pygame.draw.rect(surf, (14, 48, 40), pi, border_radius=u(3))
    pygame.draw.rect(surf, (40, 120, 90), pi, u(1), border_radius=u(3))
    text(surf, "Pi 4", pi.center, 10, (90, 200, 150), bold=True, anchor="center")

    # Commanded motion vector and spin
    hub = (cx, cy + ch * 0.14)
    pygame.draw.circle(surf, EDGE, hub, int(cw * 0.32), u(1))
    k = cw * 0.32 / 100 * 1.6
    if math.hypot(vx, vy) > 1:
        arrow(surf, hub, (hub[0] + vx * k, hub[1] - vy * k), TEXT, 3, 9)
    if abs(w) > 1:
        r = cw * 0.36
        sweep_a = w / 100 * math.pi * 1.2
        start_a = math.pi / 2
        pts = [(hub[0] + math.cos(start_a - t * sweep_a / 24) * r, hub[1] - math.sin(start_a - t * sweep_a / 24) * r)
               for t in range(25)]
        pygame.draw.lines(surf, AMBER, False, pts, u(3))
        end_a = start_a - sweep_a
        ex, ey = pts[-1]
        d = 1 if w > 0 else -1  # clockwise tangent
        tx, ty = math.sin(end_a) * d, math.cos(end_a) * d
        h1, h2 = u(9), u(5)
        pygame.draw.polygon(surf, AMBER, [(ex + tx * h1, ey + ty * h1), (ex - ty * h2, ey + tx * h2),
                                          (ex + ty * h2, ey - tx * h2)])
    pygame.draw.circle(surf, CYAN, hub, u(4))

    # Wheels + gauges
    off = u(6)
    slots = {
        0: (chassis.left - ww - off, chassis.top + ch * 0.04, -1),
        1: (chassis.left - ww - off, chassis.bottom - wh - ch * 0.04, -1),
        2: (chassis.right + off, chassis.top + ch * 0.04, 1),
        3: (chassis.right + off, chassis.bottom - wh - ch * 0.04, 1),
    }
    gauge_w = u(16)
    for idx, (code, name, pins) in enumerate(MOTORS):
        x, y, side = slots[idx]
        wheel = pygame.Rect(int(x), int(y), ww, wh)
        v = motors[idx]
        col = speed_color(v)
        glow(surf, wheel, col, abs(v) / 100, 8)
        draw_wheel(surf, wheel, v, phases[idx], 1 if idx in (0, 3) else -1)
        # direction arrow on the wheel's outer edge
        if v:
            ax = wheel.left - u(10) if side < 0 else wheel.right + u(10)
            triangle(surf, (ax, wheel.centery), 5, v > 0, col)
        # LED bar gauge
        gx = wheel.left - u(26) - gauge_w if side < 0 else wheel.right + u(26)
        gauge = pygame.Rect(gx, wheel.top - wh * 0.15, gauge_w, wh * 1.3)
        draw_vgauge(surf, gauge, v)
        # Readout block
        bx = gauge.left - u(14) if side < 0 else gauge.right + u(14)
        anchor = "topright" if side < 0 else "topleft"
        by = gauge.top
        text(surf, f"{code}  {name}", (bx, by), 11, MOTOR_COLORS[idx], bold=True, anchor=anchor)
        text(surf, f"{v:+4d}%", (bx, by + u(16)), 30, col if v else FAINT, bold=True, anchor=anchor)
        state = "FORWARD" if v > 0 else "REVERSE" if v < 0 else "STOPPED"
        text(surf, state, (bx, by + u(54)), 11, col if v else MUTED, bold=True, anchor=anchor)
        fwd_pwm, bwd_pwm = (abs(v), 0) if v > 0 else (0, abs(v))
        text(surf, f"PIN {pins[0]:>2} FWD  PWM {fwd_pwm:3d}", (bx, by + u(72)), 11,
             GREEN if fwd_pwm else MUTED, anchor=anchor)
        text(surf, f"C++ {MOTOR_CPP[idx]} wheel", (bx, by + u(103)), 10, FAINT, anchor=anchor)
        text(surf, f"PIN {pins[1]:>2} BWD  PWM {bwd_pwm:3d}", (bx, by + u(87)), 11,
             AMBER if bwd_pwm else MUTED, anchor=anchor)

    # Footer strip: motion summary
    fy = inner.bottom - u(18)
    effort = sum(abs(m) for m in motors) / 4
    items = [("FWD", f"{vy:+.0f}%"), ("STRAFE", f"{vx:+.0f}%"), ("SPIN", f"{w:+.0f}%"), ("EFFORT", f"{effort:.0f}%")]
    seg = inner.w / len(items)
    for n, (label, value) in enumerate(items):
        x = inner.x + seg * n + seg / 2
        r = text(surf, label, (x - u(4), fy), 11, MUTED, anchor="midright")
        text(surf, value, (r.right + u(8), fy), 14, TEXT, bold=True, anchor="midleft")
    bar = pygame.Rect(inner.x, fy + u(12), inner.w, u(3))
    pygame.draw.rect(surf, FAINT, bar)
    pygame.draw.rect(surf, lerp(CYAN, RED, effort / 100), (bar.x, bar.y, bar.w * effort / 100, bar.h))


def draw_wheel(surf, rect, v, phase, slant):
    pygame.draw.rect(surf, (14, 20, 28), rect, border_radius=u(7))
    clip = surf.get_clip()
    surf.set_clip(rect.inflate(-u(4), -u(4)))
    spacing = 9 * U
    offset = (-phase * U) % spacing
    color = lerp((40, 56, 70), speed_color(v), 0.25 + 0.75 * abs(v) / 100) if v else (40, 56, 70)
    dy = rect.w * 0.8 * slant
    for k in range(-int(rect.w / spacing) - 3, int(rect.h / spacing) + int(rect.w / spacing) + 3):
        y = rect.top + k * spacing + offset
        pygame.draw.line(surf, color, (rect.left, y), (rect.right, y + dy), u(3))
    surf.set_clip(clip)
    pygame.draw.rect(surf, speed_color(v) if v else EDGE, rect, u(2), border_radius=u(7))
    pygame.draw.line(surf, (60, 80, 96), (rect.centerx, rect.top + u(4)), (rect.centerx, rect.bottom - u(4)), u(1))


def draw_vgauge(surf, rect, v):
    rect = pygame.Rect(rect)
    pygame.draw.rect(surf, (8, 13, 20), rect, border_radius=u(3))
    pygame.draw.rect(surf, EDGE, rect, u(1), border_radius=u(3))
    segments = 10
    pad = u(3)
    half = (rect.h - pad * 2) / 2
    seg_h = half / segments
    mid = rect.centery
    lit = abs(v) / 100 * segments
    for k in range(segments):
        frac = max(0.0, min(1.0, lit - k))
        for sign, col in ((1, GREEN), (-1, AMBER)):
            on = frac if (v > 0 and sign == 1) or (v < 0 and sign == -1) else 0
            seg = pygame.Rect(rect.x + pad, 0, rect.w - pad * 2, max(1, seg_h - u(2)))
            seg.centery = int(mid - sign * (k + 0.5) * seg_h)
            fill = lerp((16, 24, 32), lerp(col, RED, k / segments * 0.5), 0.15 + 0.85 * on) if on else (16, 24, 32)
            pygame.draw.rect(surf, fill, seg, border_radius=u(1))
    pygame.draw.line(surf, TEXT, (rect.x - u(3), mid), (rect.right + u(2), mid), u(1))


def draw_controller(surf, rect, st):
    i = st["inputs"]
    name = st["controller_name"] or "none"
    inner = panel(surf, rect, "CONTROL INPUT", right=name[:28])
    r = int(min(inner.w * 0.14, inner.h * 0.2))
    top = inner.y + u(4)
    stick_y = top + u(50) + r
    lc = (inner.x + r + u(16), stick_y)
    rc = (inner.right - r - u(16), stick_y)

    for center, (sx, sy), label, sub, (trig, bump, tname, bname) in (
            (lc, (i.lx, i.ly * FORWARD_STICK), "L-STICK", "drive / turn", (i.lt, i.lb, "LT", "LB  STRAFE L")),
            (rc, (i.rx, i.ry), "R-STICK", "camera (reserved)", (i.rt, i.rb, "RT", "RB  STRAFE R"))):
        # trigger bar + bumper
        tb = pygame.Rect(0, 0, r * 2, u(6))
        tb.midtop = (center[0], top)
        pygame.draw.rect(surf, FAINT, tb, border_radius=u(3))
        fill = (trig + 1) / 2
        pygame.draw.rect(surf, CYAN, (tb.x, tb.y, tb.w * fill, tb.h), border_radius=u(3))
        text(surf, tname, (tb.left - u(6), tb.centery), 10, MUTED, anchor="midright")
        bb = pygame.Rect(0, 0, max(r * 2, font(10, True).size(bname)[0] + u(18)), u(20))
        bb.midtop = (center[0], top + u(13))
        pygame.draw.rect(surf, VIOLET if bump else PANEL_HI, bb, border_radius=u(10))
        pygame.draw.rect(surf, VIOLET if bump else EDGE, bb, u(1), border_radius=u(10))
        text(surf, bname, bb.center, 10, BG if bump else MUTED, bold=True, anchor="center")
        # stick
        pygame.draw.circle(surf, (8, 14, 22), center, r)
        pygame.draw.circle(surf, EDGE, center, r, u(1))
        pygame.draw.circle(surf, FAINT, center, int(r * DEADZONE), u(1))
        pygame.draw.line(surf, FAINT, (center[0] - r, center[1]), (center[0] + r, center[1]), u(1))
        pygame.draw.line(surf, FAINT, (center[0], center[1] - r), (center[0], center[1] + r), u(1))
        knob = (center[0] + sx * (r - u(8)), center[1] - sy * (r - u(8)))  # sy: + = stick pushed up
        active = sx or sy
        if active:
            pygame.draw.line(surf, CYAN_DIM, center, knob, u(2))
        pygame.draw.circle(surf, CYAN if active else MUTED, knob, u(8))
        pygame.draw.circle(surf, BG, knob, u(3))
        text(surf, label, (center[0], center[1] + r + u(8)), 11, TEXT, bold=True, anchor="midtop")
        text(surf, f"X{sx:+.2f} UP{sy:+.2f}", (center[0], center[1] + r + u(23)), 11, MUTED, anchor="midtop")
        text(surf, sub, (center[0], center[1] + r + u(38)), 10, FAINT, anchor="midtop")

    # Face buttons
    bc = (inner.centerx, stick_y)
    s = r * 0.62
    br = max(u(9), int(r * 0.26))
    for label, (dx, dy), col, on in (("Y", (0, -1), (255, 210, 60), i.y), ("X", (-1, 0), (70, 140, 255), i.x),
                                     ("B", (1, 0), (255, 70, 80), i.b), ("A", (0, 1), (70, 220, 110), i.a)):
        c = (bc[0] + dx * s, bc[1] + dy * s)
        if on:
            pygame.draw.circle(surf, lerp(PANEL, col, 0.35), c, br + u(5))
        pygame.draw.circle(surf, col if on else PANEL_HI, c, br)
        pygame.draw.circle(surf, col, c, br, u(2))
        text(surf, label, c, 12, BG if on else col, bold=True, anchor="center")
    text(surf, "A brake · Y auto", (bc[0], bc[1] + s + br + u(8)), 10, MUTED, anchor="midtop")

    text(surf, "KEYS  W/S drive · A/D turn · Q/E strafe", (inner.centerx, inner.bottom - u(14)), 10, FAINT,
         anchor="midbottom")
    text(surf, "SPACE brake · SHIFT full · M auto/manual", (inner.centerx, inner.bottom), 10, FAINT,
         anchor="midbottom")


def draw_telemetry(surf, rect, st, feeds, now):
    inner = panel(surf, rect, "TELEMETRY")
    live = sum(1 for f in feeds if f.age(now) is not None and f.age(now) < STALE_S)
    vx, vy, w = body_motion(st["motors"])
    bc_ip, bc_time = broadcaster_seen
    bc_age = now - bc_time if bc_ip else None
    rows = [
        ("Pi target", f"{a.ip}:{a.port}" if a.ip else "not set", TEXT if a.ip else RED),
        ("Commands", ("sending" if SENDING else "demo" if a.demo else "off") + f"  {st['pkt_total']:,} pkts",
         GREEN if SENDING else AMBER),
        ("Send rate", f"{st['pkt_rate']} Hz  (failsafe {PI_FAILSAFE_MS} ms)", TEXT),
        ("Mixer", st["mode"].lower(), MODE_COLORS.get(st["mode"], TEXT)),
        ("Body cmd", f"F{vy:+.0f} S{vx:+.0f} R{w:+.0f}", TEXT),
        ("Cameras", f"{live} live / {len(feeds)} ports", GREEN if live else MUTED),
        ("Broadcaster", f"{bc_ip}  {bc_age:.0f}s ago" if bc_ip else ("demo" if a.demo else "not heard"),
         GREEN if bc_age is not None and bc_age < 8 else MUTED),
        ("Detection", (f"{detector['status']} {detector['device'] or ''} {detector['fps']} fps"
                       if detector["status"] != "off" else "off (--detect or M)"),
         GREEN if detector["status"] == "running" else MUTED),
        ("GUI", f"{st['gui_fps']:.0f} fps  {st['res']}", TEXT),
        ("Uptime", fmt_duration(now - started), TEXT),
    ]
    line_h = min(u(24), (inner.h - u(34)) / len(rows))
    for n, (label, value, color) in enumerate(rows):
        y = inner.y + n * line_h
        if n % 2 == 0:
            pygame.draw.rect(surf, PANEL_HI, (inner.x - u(4), y - u(2), inner.w + u(8), line_h), border_radius=u(3))
        text(surf, label.upper(), (inner.x + u(2), y + line_h / 2 - u(1)), 10, MUTED, anchor="midleft")
        text(surf, value, (inner.right - u(2), y + line_h / 2 - u(1)), 12, color, anchor="midright")
    # Last packet, as sent
    y = inner.bottom - u(26)
    text(surf, "LAST PACKET", (inner.x + u(2), y), 10, MUTED)
    pkt = st["packet"]
    max_chars = max(10, int(inner.w / font(10).size("0")[0]))
    text(surf, pkt if len(pkt) <= max_chars else pkt[:max_chars - 1] + "…", (inner.x + u(2), y + u(13)), 10, CYAN_DIM)


STATE_STYLE = {
    SEARCH: ("SEARCHING", AMBER), ACQUIRE: ("ACQUIRING", CYAN), TRACK: ("FOLLOWING", GREEN),
    LOST: ("TARGET LOST", AMBER), NO_VISION: ("NO VISION", RED),
}


def draw_autonomy(surf, rect, st, follower, now):
    auto = st["control"] == "AUTO"
    inner = panel(surf, rect, "AUTONOMY  //  PERSON FOLLOW", accent=VIOLET if auto else CYAN,
                  right="ACTIVE" if auto else "STANDBY", right_color=VIOLET if auto else MUTED)
    label, color = STATE_STYLE[follower.state]
    if not auto:
        label, color = "MANUAL", MUTED
    pulse = 0.55 + 0.45 * math.sin(now * 5) if auto and follower.state in (SEARCH, LOST) else 1.0
    text(surf, label, (inner.x, inner.y), 20, lerp(PANEL, color, pulse), bold=True)
    since = now - follower.state_since
    text(surf, f"{since:4.1f}s" if auto else "", (inner.right, inner.y + u(4)), 11, MUTED, anchor="topright")
    reason = follower.reason if auto else f"would be: {STATE_STYLE[follower.state][0].lower()}  ·  {follower.reason}"
    max_chars = max(10, int(inner.w / font(10).size("0")[0]))
    text(surf, reason if len(reason) <= max_chars else reason[:max_chars - 1] + "…",
         (inner.x, inner.y + u(28)), 10, TEXT if auto else MUTED)

    body = pygame.Rect(inner.x, inner.y + u(48), inner.w, inner.h - u(48) - u(16))
    # Target radar: the follow camera's field of view, seen from above
    radar_w = int(body.w * 0.46)
    radius = int(min(radar_w * 0.92, body.h * 0.95))
    origin = (body.x + radar_w // 2, body.bottom - u(4))
    half = math.radians(follower.cfg.hfov_deg / 2)
    for frac in (1.0, 0.66, 0.33):
        r = radius * frac
        pts = [(origin[0] + math.sin(a_) * r, origin[1] - math.cos(a_) * r)
               for a_ in [-half + 2 * half * k / 24 for k in range(25)]]
        pygame.draw.lines(surf, EDGE if frac < 1 else CYAN_DIM, False, pts, u(1))
    for side in (-1, 1):
        pygame.draw.line(surf, CYAN_DIM, origin,
                         (origin[0] + math.sin(side * half) * radius, origin[1] - math.cos(side * half) * radius), u(1))
    db = math.atan(follower.cfg.turn_deadband * math.tan(half))  # "centred" band
    band = [origin] + [(origin[0] + math.sin(a_) * radius, origin[1] - math.cos(a_) * radius)
                       for a_ in (-db, -db / 2, 0, db / 2, db)]
    pygame.draw.polygon(surf, lerp(PANEL, GREEN, 0.12), band)
    if auto and follower.state == SEARCH:  # sweeping beam
        ang = math.sin(now * 2.2) * half
        pygame.draw.line(surf, AMBER, origin, (origin[0] + math.sin(ang) * radius, origin[1] - math.cos(ang) * radius), u(2))
    target = follower.target if follower.target_visible(now) else None
    if target is not None:
        ang = math.radians(follower.bearing_deg())
        closeness = min(1.0, target.h / max(0.05, follower.cfg.target_size))
        r = radius * (1.05 - 0.75 * closeness)  # bigger box = closer to the rover
        pos = (origin[0] + math.sin(ang) * r, origin[1] - math.cos(ang) * r)
        goal = radius * (1.05 - 0.75)  # where the person should be: an arc across the field of view
        pygame.draw.lines(surf, FAINT, False, [(origin[0] + math.sin(a_) * goal, origin[1] - math.cos(a_) * goal)
                                               for a_ in [-half + 2 * half * k / 16 for k in range(17)]], u(1))
        pygame.draw.line(surf, lerp(PANEL, GREEN, 0.6), origin, pos, u(1))
        pygame.draw.circle(surf, lerp(PANEL, GREEN, 0.35), pos, u(11))
        pygame.draw.circle(surf, GREEN, pos, u(6))
    pygame.draw.polygon(surf, CYAN, [(origin[0], origin[1] - u(9)), (origin[0] - u(6), origin[1] + u(2)),
                                     (origin[0] + u(6), origin[1] + u(2))])

    # Readouts
    rx = body.x + radar_w + u(12)
    rows = [
        ("CAMERA", f"{st['follow_port']}", TEXT),
        ("PEOPLE", f"{follower.people}", TEXT if follower.people else MUTED),
        ("TARGET", f"{target.conf:.0%}" if target else "none", GREEN if target else MUTED),
        ("BEARING", f"{follower.bearing_deg():+.0f}°" if target else "—", TEXT),
        ("SIZE", f"{target.h:.2f} / {follower.cfg.target_size:.2f}" if target else
         f"— / {follower.cfg.target_size:.2f}", TEXT),
        ("TURN", f"{follower.cmd.turn:+.2f}" if auto else "—", AMBER if auto and follower.cmd.turn else MUTED),
        ("DRIVE", f"{follower.cmd.forward:+.2f}" if auto else "—",
         speed_color(follower.cmd.forward) if auto and follower.cmd.forward else MUTED),
    ]
    line_h = min(u(20), body.h / len(rows))
    for n, (k, v, c) in enumerate(rows):
        y = body.y + n * line_h + line_h / 2
        text(surf, k, (rx, y), 10, MUTED, anchor="midleft")
        text(surf, v, (inner.right, y), 12, c, bold=True, anchor="midright")
    text(surf, "M/Y switch · stick, key or A takes over", (inner.centerx, inner.bottom + u(2)),
         10, FAINT, anchor="midbottom")


def draw_history(surf, rect, history):
    inner = panel(surf, rect, "MOTOR OUTPUT HISTORY" if rect.w > u(330) else "MOTOR HISTORY",
                  right="last 10 s" if rect.w > u(400) else "10 s")
    plot = pygame.Rect(inner.x + u(34), inner.y + u(4), inner.w - u(40), inner.h - u(26))
    for v in (100, 50, 0, -50, -100):
        y = plot.centery - v / 100 * plot.h / 2
        pygame.draw.line(surf, EDGE if v == 0 else GRID, (plot.x, y), (plot.right, y), u(1))
        text(surf, f"{v:+d}" if v else "0", (plot.x - u(6), y), 10, MUTED, anchor="midright")
    for s in range(1, 10):
        x = plot.right - plot.w * s / 10
        pygame.draw.line(surf, GRID, (x, plot.top), (x, plot.bottom), u(1))
    n = len(history)
    if n > 1:
        dx = plot.w / (HISTORY - 1)
        for m in range(4):
            jitter = (m - 1.5) * 1.2 * U  # keep identical lines from hiding each other
            pts = [(plot.right - (n - 1 - k) * dx, plot.centery - history[k][m] / 100 * plot.h / 2 + jitter)
                   for k in range(n)]
            pygame.draw.lines(surf, MOTOR_COLORS[m], False, pts, u(2))
    x = inner.x + u(34)
    for m, (code, _, _) in enumerate(MOTORS):
        pygame.draw.rect(surf, MOTOR_COLORS[m], (x, inner.bottom - u(9), u(14), u(4)))
        r = text(surf, code, (x + u(20), inner.bottom - u(7)), 11, TEXT, anchor="midleft")
        x = r.right + u(18)


def draw_log(surf, rect):
    inner = panel(surf, rect, "EVENT LOG")
    colors = {"info": MUTED, "ok": GREEN, "warn": AMBER, "error": RED, "detect": VIOLET}
    with log_lock:
        items = list(events)
    line_h = u(16)
    narrow = inner.w < u(300)
    indent = 0 if narrow else u(74)  # narrow panels put the time on its own line
    chars = max(8, int((inner.w - indent - u(10)) / font(11).size("0")[0]))
    clip = surf.get_clip()
    surf.set_clip(inner)
    y = inner.y
    for stamp, level, msg in reversed(items):
        lines = textwrap.wrap(msg, chars, break_long_words=True) or [""]
        dot_x = inner.x + (u(4) if narrow else u(64))
        if narrow:
            text(surf, stamp, (inner.x + u(12), y), 10, FAINT)
            y += line_h
        else:
            text(surf, stamp, (inner.x, y), 10, FAINT)
        pygame.draw.circle(surf, colors.get(level, MUTED), (dot_x, y + u(7)), u(3))
        for ln in lines:
            text(surf, ln, (inner.x + (u(12) if narrow else indent), y), 11, TEXT if level != "info" else MUTED)
            y += line_h
        y += u(3)
        if y > inner.bottom:
            break
    surf.set_clip(clip)


NOISE = []


def make_noise():
    for _ in range(8):
        s = pygame.Surface((96, 54))
        for y in range(54):
            for x in range(96):
                g = random.randint(0, 46)
                s.set_at((x, y), (g, g + 6, g + 10))
        NOISE.append(s)


def draw_cameras(surf, rect, feeds, now, st=None):
    shown = [f for f in feeds if f.label or (f.age(now) is not None and f.age(now) < LOST_S)]
    live = sum(1 for f in shown if f.age(now) is not None and f.age(now) < STALE_S)
    inner = panel(surf, rect, "CAMERAS", right=f"{live} LIVE  //  UDP {a.base_port}-{a.base_port + len(feeds) - 1}"
                  + ("  //  YOLO" if a.detect else ""), right_color=GREEN if live else MUTED)
    idle = [f for f in feeds if f not in shown]
    slots = shown + idle[:max(0, min(4, len(feeds)) - len(shown))]
    tiles = list(zip(slots, grid(len(slots), inner, u(10))))
    for feed, tile in tiles:
        draw_camera_tile(surf, tile, feed, now, False, st)
    return tiles


def grid(n, rect, gap, aspect=16 / 9):
    best = None
    for cols in range(1, n + 1):
        rows = math.ceil(n / cols)
        tw = (rect.w - gap * (cols - 1)) / cols
        th = (rect.h - gap * (rows - 1)) / rows
        fit_w = min(tw, th * aspect)
        if best is None or fit_w > best[0]:
            best = (fit_w, cols, tw, th)
    _, cols, tw, th = best
    return [pygame.Rect(int(rect.x + (k % cols) * (tw + gap)), int(rect.y + (k // cols) * (th + gap)), int(tw), int(th))
            for k in range(n)]


def shade_bar(surf, rect):
    bar = pygame.Surface(rect.size, pygame.SRCALPHA)
    bar.fill((0, 0, 0, 150))
    surf.blit(bar, rect)


def draw_camera_tile(surf, tile, feed, now, focused, st=None):
    pygame.draw.rect(surf, (4, 7, 11), tile, border_radius=u(4))
    age = feed.age(now)
    status = "LIVE" if age is not None and age < STALE_S else "STALE" if age is not None and age < LOST_S else "NO SIGNAL"
    color = {"LIVE": GREEN, "STALE": AMBER, "NO SIGNAL": RED}[status]
    view = tile.inflate(-u(4), -u(4))
    frame = None
    if status != "NO SIGNAL":
        fw = min(view.w, int(view.h * CAM_W / CAM_H))
        fh = int(fw * CAM_H / CAM_W)
        frame = feed.scaled(now, (fw, fh))
    if frame is not None:
        fr = frame.get_rect(center=view.center)
        surf.blit(frame, fr)
        if status == "STALE":
            dim = pygame.Surface(fr.size, pygame.SRCALPHA)
            dim.fill((0, 0, 0, 120))
            surf.blit(dim, fr)
        # crosshair
        c = fr.center
        for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            pygame.draw.line(surf, CYAN, (c[0] + dx * u(8), c[1] + dy * u(8)), (c[0] + dx * u(18), c[1] + dy * u(18)),
                             u(1))
        surf.blit(scanlines(fr.size), fr)
        if st and feed.port == st["follow_port"]:
            draw_follow_overlay(surf, fr, st, now)
    else:
        noise = NOISE[int(now * 15) % len(NOISE)]
        surf.blit(pygame.transform.scale(noise, view.size), view)
        msg = "NO GSTREAMER" if not GST and not a.demo else "NO SIGNAL"
        text(surf, msg, (view.centerx, view.centery - u(8)), 18 if view.w > u(300) else 14, RED, bold=True,
             anchor="center")
        sub = "brew install gstreamer" if not GST and not a.demo else f"waiting for stream on UDP {feed.port}"
        text(surf, sub, (view.centerx, view.centery + u(14)), 11, MUTED, anchor="center")
    brackets(surf, tile, color if status == "LIVE" else EDGE, 16, 2)
    pygame.draw.rect(surf, EDGE, tile, u(1), border_radius=u(4))

    # Top bar
    top_y = tile.y + u(13)
    shade_bar(surf, pygame.Rect(tile.x + u(1), tile.y + u(1), tile.w - u(2), u(24)))
    blink = status == "LIVE" and int(now * 2) % 2 == 0
    pygame.draw.circle(surf, color if blink or status != "LIVE" else lerp(color, BG, 0.6), (tile.x + u(13), top_y), u(5))
    r = text(surf, status, (tile.x + u(23), top_y), 11, color, bold=True, anchor="midleft")
    label = f"CAM {feed.port - a.base_port + 1}  ·  {feed.port}" + (f"  ·  {feed.label}" if feed.label else "")
    max_chars = max(8, int((tile.right - r.right - u(90)) / font(11).size("0")[0]))
    if len(label) > max_chars:
        label = label[:max_chars - 1] + "…"
    text(surf, label, (r.right + u(10), top_y), 11, TEXT, anchor="midleft")
    if status != "NO SIGNAL":
        text(surf, f"{feed.meter.rate(now):2d} FPS", (tile.right - u(10), top_y), 11, CYAN, bold=True, anchor="midright")

    # Bottom bar
    if status != "NO SIGNAL" or feed.restarts:
        bot_y = tile.bottom - u(12)
        shade_bar(surf, pygame.Rect(tile.x + u(1), tile.bottom - u(23), tile.w - u(2), u(22)))
        info = f"{CAM_W}x{CAM_H}  age {age * 1000:.0f} ms  frames {feed.frames:,}" if age is not None else ""
        if feed.restarts and not feed.demo:
            info += f"  restarts {feed.restarts}"
        text(surf, info, (tile.x + u(10), bot_y), 10, MUTED, anchor="midleft")
        if a.detect and feed.detections:
            text(surf, feed.detections[:40], (tile.right - u(10), bot_y), 11, VIOLET, bold=True, anchor="midright")


def draw_follow_overlay(surf, fr, st, now):
    """On the camera the autonomy steers by: the centring band and the person being followed."""
    auto = st["control"] == "AUTO"
    f = st["follower"]
    band = f.cfg.turn_deadband * fr.w / 2
    for x in (fr.centerx - band, fr.centerx + band):
        for y in range(fr.top + u(30), fr.bottom - u(28), u(10)):
            pygame.draw.line(surf, lerp((0, 0, 0), GREEN, 0.5), (x, y), (x, y + u(4)), u(1))
    tag = pygame.Rect(0, 0, u(96), u(18))
    tag.topright = (fr.right - u(8), fr.top + u(30))
    pygame.draw.rect(surf, VIOLET if auto else PANEL_HI, tag, border_radius=u(9))
    pygame.draw.rect(surf, VIOLET, tag, u(1), border_radius=u(9))
    text(surf, "FOLLOW CAM", tag.center, 10, BG if auto else VIOLET, bold=True, anchor="center")
    t = f.target if f.target_visible(now) else None
    if t is None:
        return
    box = pygame.Rect(fr.x + t.x1 * fr.w, fr.y + t.y1 * fr.h, t.w * fr.w, t.h * fr.h)
    col = GREEN if f.state == TRACK else CYAN
    clip = surf.get_clip()
    surf.set_clip(fr)  # keep the box and its label inside the picture
    pygame.draw.line(surf, lerp((0, 0, 0), col, 0.7), fr.center, box.center, u(1))
    pygame.draw.rect(surf, col, box, u(2))
    brackets(surf, box.inflate(u(8), u(8)), col, 14, 3)
    lbl = f"TARGET {t.conf:.0%}  {f.bearing_deg():+.0f}°"
    lw, lh = font(11, True).size(lbl)
    # Above the box, unless that would go under the camera's top bar: then just inside the box.
    label_bottom = box.y - u(4) if box.y - u(8) - lh > fr.top + u(26) else box.y + u(8) + lh
    label_bottom = max(label_bottom, fr.top + u(28) + lh)  # never under the camera's top bar
    lx = max(fr.x + u(6), min(box.x, fr.right - lw - u(10)))
    pygame.draw.rect(surf, col, pygame.Rect(lx - u(4), label_bottom - lh - u(1), lw + u(8), lh + u(2)))
    text(surf, lbl, (lx, label_bottom), 11, BG, bold=True, anchor="bottomleft")
    surf.set_clip(clip)


_scan = {}


def scanlines(size):
    if size not in _scan:
        s = pygame.Surface(size, pygame.SRCALPHA)
        for y in range(0, size[1], u(3)):
            pygame.draw.line(s, (0, 0, 0, 40), (0, y), (size[0], y), u(1))
        if len(_scan) > 20:
            _scan.clear()
        _scan[size] = s
    return _scan[size]


# ---- Main ----

def find_gst():
    """A gst-launch-1.0 that has the plugins the camera pipeline needs.

    The first one on PATH can be missing them (e.g. Anaconda ships a minimal
    GStreamer without udpsrc), so check each install and fall back to the first."""
    dirs = os.environ.get("PATH", "").split(os.pathsep) + [
        "/opt/homebrew/bin", "/usr/local/bin", "/usr/bin", "/Library/Frameworks/GStreamer.framework/Commands"]
    found = []
    for d in dict.fromkeys(dirs):
        launch, inspect = Path(d) / "gst-launch-1.0", Path(d) / "gst-inspect-1.0"
        if not launch.is_file() or str(launch.resolve()) in {str(f.resolve()) for f in found}:
            continue
        found.append(launch)
        try:
            if inspect.is_file() and all(
                    subprocess.run([str(inspect), "--exists", el], capture_output=True, timeout=20).returncode == 0
                    for el in ("udpsrc", "rtph264depay", "h264parse", "decodebin")):
                return str(launch), None
        except (OSError, subprocess.TimeoutExpired):
            continue
    if found:
        return str(found[0]), f"{found[0]} is missing camera plugins (udpsrc/rtph264depay); brew install gstreamer"
    return None, None


GST = None


def hover_hint(surf, rect, label="CLICK TO EXPAND"):
    """Highlight the panel or camera under the mouse."""
    pygame.draw.rect(surf, lerp(EDGE, CYAN, 0.55), rect, u(2), border_radius=u(6))
    w, h = font(10, True).size(label)
    tag = pygame.Rect(0, 0, w + u(16), h + u(6))
    tag.bottomright = (rect.right - u(8), rect.bottom - u(8))
    pygame.draw.rect(surf, PANEL_HI, tag, border_radius=u(4))
    pygame.draw.rect(surf, CYAN_DIM, tag, u(1), border_radius=u(4))
    text(surf, label, tag.center, 10, CYAN, bold=True, anchor="center")


def back_hint(surf, rect):
    label = "CLICK ANYWHERE OR PRESS ESC TO GO BACK"
    w, h = font(11, True).size(label)
    tag = pygame.Rect(0, 0, w + u(28), h + u(10))
    tag.center = (rect.centerx, rect.top)  # a tab on the expanded frame's top edge, clear of the content
    pygame.draw.rect(surf, PANEL_HI, tag, border_radius=u(12))
    pygame.draw.rect(surf, CYAN, tag, u(1), border_radius=u(12))
    text(surf, label, tag.center, 11, CYAN, bold=True, anchor="center")


def main():
    global running, GST
    pygame.init()
    sdl_controller.init()
    if a.size:
        try:
            w, h = (int(v) for v in a.size.lower().split("x"))
        except ValueError:
            sys.exit("--size must look like 1600x940")
    else:
        # Fit the design size (1600x940) inside most of the screen.
        dw, dh = (pygame.display.get_desktop_sizes() or [(1600, 1000)])[0]
        fit = min(1.0, dw * 0.96 / DESIGN_W, dh * 0.88 / DESIGN_H)
        w, h = int(DESIGN_W * fit), int(DESIGN_H * fit)
    # allow_high_dpi: draw at the screen's real pixel resolution (2x on Retina) instead of being upscaled.
    window = pygame.Window("RMIT Mini Rover // Ground Station", (w, h), position=pygame.WINDOWPOS_CENTERED,
                           resizable=True, allow_high_dpi=True)
    window.minimum_size = (1024, 640)
    clock = pygame.time.Clock()
    make_noise()

    log("ground station started")
    if a.demo:
        log("demo mode: simulated inputs and cameras, nothing is sent", "warn")
    elif SENDING:
        log(f"sending drive commands to {a.ip}:{a.port} at 60 Hz", "ok")
    elif a.no_send:
        log("watch only (--no-send): drive commands are not sent", "warn")
    else:
        log("no Pi address: add IP=... and PORT=... to .env or pass --ip", "error")

    if a.demo:
        feeds = [DemoFeed(a.base_port, "pi imx708 (front)", 1), DemoFeed(a.base_port + 1, "usb 1.2 HD Webcam (rear)", -1)]
        feeds += [CameraFeed(a.base_port + n, receive=False) for n in (2, 3)]  # empty slots
    else:
        GST, problem = find_gst()
        if not GST:
            log("gst-launch-1.0 not found: cameras disabled (brew install gstreamer)", "error")
        elif problem:
            log(problem, "error")
        else:
            log(f"using {GST}")
        feeds = [CameraFeed(port) for port in range(a.base_port, a.base_port + a.cameras)]
        if GST:
            log(f"listening for cameras on UDP {a.base_port}-{a.base_port + a.cameras - 1}")
        threading.Thread(target=listen_for_announcements, args=({f.port: f for f in feeds},), daemon=True).start()
        if a.detect:
            ensure_detector(feeds)

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    joysticks = {}
    background, bg_size = None, None
    history = deque(maxlen=HISTORY)
    pkt_meter = Meter()
    st = {"motors": (0, 0, 0, 0), "phases": [0.0] * 4, "mode": "IDLE", "source": "NONE", "inputs": Inputs(),
          "controller_name": None, "pkt_total": 0, "pkt_rate": 0, "send_error": None, "packet": "",
          "gui_fps": 0.0, "res": "", "control": "MANUAL", "follow_port": None}
    pixel_ratio = 1.0
    follower = PersonFollower(with_overrides(FollowConfig(), target_size=a.follow_size, hfov_deg=a.hfov,
                                             flip_x=True if a.flip_x else None))
    world = SimWorld(hfov_deg=follower.cfg.hfov_deg) if a.demo else None
    next_sim_detect = 0.0
    y_was_down = False
    toggle = a.auto
    last_follow_state = None

    def follow_feed():
        if a.follow_cam:
            return next((f for f in feeds if f.port == a.follow_cam), feeds[0])
        return next((f for f in feeds if f.label and f.label.startswith("pi")), feeds[0])

    def set_control(mode, why=""):
        if mode == st["control"]:
            return
        st["control"] = mode
        if mode == "AUTO":
            follower.engage(now)
            if not a.demo:
                ensure_detector(feeds)  # the autonomy needs YOLO
            log(f"AUTONOMOUS mode: following people with camera {follow_feed().port}", "ok")
        else:
            log(f"MANUAL mode{': ' + why if why else ''}", "warn")
    expanded = None  # None, ("panel", name) or ("camera", feed): what's filling the screen
    tiles = []  # (feed, rect) of the camera boxes last drawn
    panel_rects = {}  # name -> rect of the panels last drawn
    hand_cursor = False
    last_mode = None

    def stop(*_):
        global running
        running = False

    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)

    while running:
        dt = clock.tick(60) / 1000
        now = time.monotonic()
        for event in pygame.event.get():
            if event.type == pygame.KEYDOWN and event.key == pygame.K_ESCAPE and expanded is not None:
                expanded = None  # Esc first leaves the expanded view, then quits
            elif event.type in (pygame.QUIT, pygame.WINDOWCLOSE) or (
                    event.type == pygame.KEYDOWN and event.key == pygame.K_ESCAPE):
                running = False
            elif event.type == pygame.KEYDOWN and event.key == pygame.K_m:
                toggle = True
            elif event.type == pygame.JOYDEVICEADDED:
                if sdl_controller.is_controller(event.device_index):
                    gc = sdl_controller.Controller(event.device_index)
                    js = gc.as_joystick()
                    joysticks[js.get_instance_id()] = (js, gc)
                    log(f"controller connected: {js.get_name()}", "ok")
                else:
                    js = pygame.joystick.Joystick(event.device_index)
                    joysticks[js.get_instance_id()] = (js, None)
                    log(f"controller connected: {js.get_name()} (no SDL mapping, using raw axes)", "warn")
            elif event.type == pygame.JOYDEVICEREMOVED:
                js, _ = joysticks.pop(event.instance_id, (None, None))
                log(f"controller disconnected{': ' + js.get_name() if js else ''}", "warn")
            elif event.type == pygame.MOUSEBUTTONDOWN and event.button == 1:
                pos = (event.pos[0] * pixel_ratio, event.pos[1] * pixel_ratio)  # points -> pixels
                camera = next((f for f, r in tiles if r.collidepoint(pos)), None)
                if expanded is None or expanded == ("panel", "cameras"):
                    if camera is not None:
                        expanded = ("camera", camera)  # a camera box: that camera fills the screen
                    elif expanded is None:
                        name = next((n for n, r in panel_rects.items() if r.collidepoint(pos)), None)
                        expanded = ("panel", name) if name else None
                    else:
                        expanded = None
                else:
                    expanded = None

        # Inputs: keyboard overrides controller while a drive key is held.
        keys = read_keyboard()
        js, gc = next(iter(joysticks.values()), (None, None))
        pad = (read_gamepad(gc) if gc is not None else read_controller(js)) if js is not None else None
        y_down = bool(pad and pad.y)
        if y_down and not y_was_down:
            toggle = True  # Y on the controller switches modes, like M on the keyboard
        y_was_down = y_down
        if toggle:
            toggle = False
            set_control("MANUAL" if st["control"] == "AUTO" else "AUTO", "switched by operator")
        if st["control"] == "AUTO":
            # Any manual input takes over at once: a drive key, a stick, a bumper or the brake.
            if keys is not None:
                set_control("MANUAL", "keyboard took over")
            elif pad is not None and (pad.lx or pad.ly or pad.lb or pad.rb or pad.a):
                set_control("MANUAL", "brake pressed" if pad.a else "controller took over")

        # The autonomy always looks (so the panel can show what it sees), but only drives in AUTO.
        feed = follow_feed()
        st["follow_port"] = feed.port
        cmd = follower.update(now, feed.det_result)
        settling = follower.state == NO_VISION and now - follower.state_since < 1.0
        if st["control"] == "AUTO" and follower.state != last_follow_state and not settling:
            messages = {SEARCH: ("searching for people", "info"), ACQUIRE: ("person spotted", "info"),
                        TRACK: ("person found, following", "ok"), LOST: ("lost the person", "warn"),
                        NO_VISION: ("no detections, stopped", "error")}
            msg_text, level = messages[follower.state]
            log(f"autonomy: {msg_text}", level)
            last_follow_state = follower.state
        if st["control"] != "AUTO":
            last_follow_state = None

        if st["control"] == "AUTO":
            inp, source = Inputs(), "AUTONOMY"
            inp.lx, inp.ly = cmd.sticks()
        elif a.demo:
            inp, source = demo_inputs(now - started), "DEMO"
        elif keys is not None:
            inp, source = keys, "KEYBOARD"
        elif pad is not None:
            inp, source = pad, "CONTROLLER"
        else:
            inp, source = Inputs(), "NONE"
        st["inputs"], st["source"] = inp, source
        st["controller_name"] = js.get_name() if js else ("simulated" if a.demo else None)

        msg = packet(inp)
        st["packet"] = msg
        if SENDING:
            try:
                sock.sendto(msg.encode(), (a.ip, a.port))
                st["pkt_total"] += 1
                pkt_meter.tick(now)
                if st["send_error"]:
                    log("link restored", "ok")
                st["send_error"] = None
            except OSError as e:
                if st["send_error"] != e.strerror:
                    log(f"send failed: {e.strerror}", "error")
                st["send_error"] = e.strerror
        st["pkt_rate"] = pkt_meter.rate(now)

        motors, mode = mix(msg)
        motors = physical(motors)  # what the real wheels do (see autonomy/rover.py)
        st["motors"], st["mode"] = motors, mode
        if mode != last_mode and mode in ("BRAKE", "STRAFE L", "STRAFE R"):
            log(f"mode {mode.lower()}", "warn" if mode == "BRAKE" else "info")
        last_mode = mode
        for k in range(4):
            st["phases"][k] += motors[k] / 100 * dt * 90
        history.append(motors)
        motion = body_motion(motors)
        if world is not None:
            # The simulated rover only moves under autonomy; in manual demo it stays parked.
            world.step(motors if st["control"] == "AUTO" else (0, 0, 0, 0), dt)
            feeds[0].person_box, feeds[1].person_box = world.project(), world.project(rear=True)
            if now >= next_sim_detect:  # a 15 Hz "detector"
                next_sim_detect = now + 1 / 15
                feeds[0].det_result = DetectionResult(now, world.detect())
                feeds[1].det_result = DetectionResult(now, world.detect(rear=True))
        for f in feeds:
            if f.demo:
                f.update(now, motion if world is None or st["control"] == "AUTO" else (0, 0, 0), dt)
        st["gui_fps"] = clock.get_fps()

        # ---- Layout ----
        screen = window.get_surface()
        W, H = screen.get_size()
        pixel_ratio = W / max(1, window.size[0])  # 2.0 on Retina; changes if the window moves screens
        zoom = max(0.7, min(2.5, window.size[0] / DESIGN_W, window.size[1] / DESIGN_H))
        set_scale(pixel_ratio * zoom * a.scale)
        st["res"] = f"{W}x{H} @{pixel_ratio:g}x"
        if bg_size != (W, H, U):
            background, bg_size = draw_background((W, H)), (W, H, U)
        screen.blit(background, (0, 0))
        m, gap, head_h = u(14), u(12), u(60)
        draw_header(screen, pygame.Rect(0, 0, W, head_h), st, now)
        top = head_h + gap
        body_h = H - top - m
        left_w = int(max(u(600), W * 0.43))
        rover_h = int(body_h * 0.58)
        lower_y = top + rover_h + gap
        lower_h = H - m - lower_y
        ctrl_w = int((left_w - gap) * 0.52)
        rx = m + left_w + gap
        right_w = W - rx - m
        cam_h = int(body_h * 0.62)
        bottom_y = top + cam_h + gap
        bottom_h = H - m - bottom_y
        auto_w = int((right_w - 2 * gap) * 0.40)
        hist_w = int((right_w - 2 * gap) * 0.31)
        log_x = rx + auto_w + hist_w + 2 * gap
        rects = {
            "rover": pygame.Rect(m, top, left_w, rover_h),
            "controller": pygame.Rect(m, lower_y, ctrl_w, lower_h),
            "telemetry": pygame.Rect(m + ctrl_w + gap, lower_y, left_w - ctrl_w - gap, lower_h),
            "cameras": pygame.Rect(rx, top, right_w, cam_h),
            "autonomy": pygame.Rect(rx, bottom_y, auto_w, bottom_h),
            "history": pygame.Rect(rx + auto_w + gap, bottom_y, hist_w, bottom_h),
            "log": pygame.Rect(log_x, bottom_y, W - m - log_x, bottom_h),
        }
        st["follower"] = follower
        painters = {
            "rover": lambda r: draw_rover(screen, r, st, now),
            "controller": lambda r: draw_controller(screen, r, st),
            "telemetry": lambda r: draw_telemetry(screen, r, st, feeds, now),
            "cameras": lambda r: draw_cameras(screen, r, feeds, now, st),
            "autonomy": lambda r: draw_autonomy(screen, r, st, follower, now),
            "history": lambda r: draw_history(screen, r, history),
            "log": lambda r: draw_log(screen, r),
        }
        full = pygame.Rect(m, top, W - 2 * m, body_h)
        mouse = pygame.mouse.get_pos()
        mouse = (mouse[0] * pixel_ratio, mouse[1] * pixel_ratio)
        hovering = False
        if expanded is None:
            for name, r in rects.items():
                result = painters[name](r)
                if name == "cameras":
                    tiles = result
            panel_rects = rects
            if pygame.mouse.get_focused():
                tile = next((r for _, r in tiles if r.collidepoint(mouse)), None)
                name = next((n for n, r in rects.items() if r.collidepoint(mouse)), None)
                if tile is not None:
                    hover_hint(screen, tile)
                elif name is not None:
                    hover_hint(screen, rects[name])
                hovering = tile is not None or name is not None
        else:
            # Draw the one panel over the whole body, scaled up so text and graphics grow with it.
            base = U
            kind, what = expanded
            source = rects["cameras"] if kind == "camera" else rects[what]
            set_scale(base * max(1.0, min(1.8, full.w / source.w, full.h / source.h)))
            if kind == "camera":
                draw_camera_tile(screen, full, what, now, True, st)
                tiles = []
            else:
                result = painters[what](full)
                tiles = result if what == "cameras" else []
                if what == "cameras" and pygame.mouse.get_focused():
                    tile = next((r for _, r in tiles if r.collidepoint(mouse)), None)
                    if tile is not None:
                        hover_hint(screen, tile)
                        hovering = True
            set_scale(base)
            back_hint(screen, full)
        if hovering != hand_cursor:
            hand_cursor = hovering
            try:
                pygame.mouse.set_cursor(pygame.SYSTEM_CURSOR_HAND if hovering else pygame.SYSTEM_CURSOR_ARROW)
            except pygame.error:
                pass  # no system cursors (e.g. headless)
        window.flip()
        if a.screenshot and now - started > 4.5:
            pygame.image.save(screen, a.screenshot)
            running = False

    # Leave the rover braked rather than relying on the Pi's failsafe alone.
    if SENDING:
        brake = Inputs()
        brake.a = 1
        for _ in range(5):
            try:
                sock.sendto(packet(brake).encode(), (a.ip, a.port))
            except OSError:
                break
            time.sleep(0.01)
    for f in feeds:
        f.stop()
    pygame.quit()


if __name__ == "__main__":
    main()
