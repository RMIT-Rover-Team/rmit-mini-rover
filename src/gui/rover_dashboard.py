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
hold Shift for full power. M (or Y on the controller) switches manual /
autonomous, N switches follow / explore, T picks what to follow, F picks the
autonomy camera, O shows the distance overlay on it. Click a panel to fill the
window, a camera to enlarge it.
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
import pygame.freetype  # noqa: E402
import pygame.gfxdraw  # noqa: E402

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / "src"))
from autonomy import (ACQUIRE, LOST, NO_VISION, SEARCH, TRACK, Detection, DetectionResult,  # noqa: E402
                      FollowConfig, PersonFollower, body_motion, mix_packet)
from autonomy.follower import with_overrides  # noqa: E402
from autonomy.rover import CPP_NAMES, FORWARD_STICK, WHEELS, physical  # noqa: E402
from pygame._sdl2 import controller as sdl_controller  # noqa: E402
from autonomy.sim import SimWorld  # noqa: E402
from autonomy.explorer import AVOID, CRUISE, Explorer  # noqa: E402
from autonomy.explorer import NO_VISION as EXPLORE_NO_VISION  # noqa: E402
try:
    import numpy as np  # noqa: E402  (for obstacle perception from real camera frames)
    from autonomy.perception import CameraGeometry, FloorFreeSpace  # noqa: E402
except ImportError:
    np = None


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
p.add_argument("--follow-latency", type=float,
               help="seconds from a camera frame being taken to its YOLO detections arriving (default 0.35)")
p.add_argument("--turn-rate", type=float,
               help="degrees/second the rover turns on the spot at full turn (default 300; too high is safer than too low)")
p.add_argument("--auto-mode", choices=["follow", "explore"], default="follow",
               help="autonomy mode to start in: follow a target, or explore and avoid obstacles")
p.add_argument("--target", default="person", help="what follow mode follows (any detector class, e.g. 'sports ball')")
p.add_argument("--auto-cam-height", type=float, default=0.20, help="autonomy camera's height above the floor (m)")
p.add_argument("--auto-horizon", type=float, default=0.5,
               help="where the horizon sits in the autonomy camera's image, as a fraction from the top "
                    "(0.5 = level camera; lower if it's tilted down)")
a = p.parse_args()

SENDING = bool(a.ip) and not a.no_send and not a.demo
DEADZONE = 0.15  # same as control_broadcaster_d.py
PI_FAILSAFE_MS = 200  # control_listener_d.cpp stops the motors after this long without a packet
CAM_W, CAM_H = a.cam_width, a.cam_height
CAM_FRAME_BYTES = CAM_W * CAM_H * 3
CAPS = "application/x-rtp,media=video,encoding-name=H264,payload=96,clock-rate=90000"
STALE_S, LOST_S = 1.0, 3.0
HISTORY = 600  # motor history samples (10 s at 60 Hz)
DEMO_DELAY = 0.3  # --demo: seconds from a simulated frame to its detections arriving
DESIGN_W, DESIGN_H = 1600, 940  # window size (points) the layout is drawn for at scale 1

# wiringPi pins from control_listener_d.cpp: (forward, backward)
# The real wheels and the pins that drive each one physically forward / backward. On this rover
# the C++ code's front is the real back, so each real wheel is a different C++ wheel (see rover.py).
MOTORS = [(code, name, pins) for code, name, _, pins in WHEELS]
MOTOR_CPP = [CPP_NAMES[k] for _, _, k, _ in WHEELS]  # the C++ name of each real wheel

# Things follow mode can follow (COCO classes the YOLO models know); T or the TARGET button cycles them.
TARGETS = ["person", "dog", "cat", "sports ball", "bottle", "cup", "chair", "backpack", "teddy bear"]
clickables = []  # (rect, action) of the buttons drawn this frame; clicks on them don't expand panels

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
            self._scaled = (key, fast(pygame.transform.smoothscale(surf, size), alpha=False))
        return self._scaled[1]

    def stop(self):
        if self.proc is not None and self.proc.poll() is None:
            self.proc.terminate()


class DemoFeed(CameraFeed):
    """A simulated camera: renders the simulated world (floor, walls, obstacles, person) from the
    simulated rover, through the same pinhole camera model the autonomy assumes."""

    demo = True
    OBSTACLE_COLOURS = [(210, 120, 60), (70, 130, 200), (190, 170, 70), (150, 90, 170), (90, 170, 120),
                        (200, 80, 90), (120, 140, 160)]

    def __init__(self, port, label, rear=False):
        super().__init__(port, receive=False)
        self.label, self.rear = label, rear
        self.canvas = pygame.Surface((CAM_W, CAM_H))
        self.person_box = None  # simulated person's box (fractions of the frame), drawn into the picture
        self.last = 0.0
        self.backdrop = None

    def update(self, now, world):
        if now - self.last < 1 / 30:
            return
        self.last = now
        c, wd, ht = self.canvas, CAM_W, CAM_H
        horizon = int(ht * 0.5)  # the simulated camera is level
        if self.backdrop is None:
            self.backdrop = pygame.Surface((wd, ht))
            for y in range(0, horizon, 4):  # sky / distant room
                t = y / horizon
                self.backdrop.fill((int(10 + 18 * t), int(16 + 30 * t), int(28 + 42 * t)), (0, y, wd, 4))
            for y in range(horizon, ht, 4):  # floor
                t = (y - horizon) / (ht - horizon)
                self.backdrop.fill((int(34 + 30 * t), int(36 + 26 * t), int(38 + 20 * t)), (0, y, wd, 4))
        c.blit(self.backdrop, (0, 0))
        # Floor grid, 1 m squares, projected from the world
        arena = 5
        for k in range(-arena, arena + 1):
            for line in (((k, -arena), (k, arena)), ((-arena, k), (arena, k))):
                (x0, y0), (x1, y1) = line
                prev = None
                for n in range(41):
                    t = n / 40
                    q = world.project_point(x0 + (x1 - x0) * t, y0 + (y1 - y0) * t, 0.0, self.rear)
                    pt = (q[0] * wd, q[1] * ht) if q else None
                    if pt and prev and abs(pt[0] - prev[0]) < wd * 2:
                        pygame.draw.aaline(c, (66, 128, 120), prev, pt)
                    prev = pt
        # Walls and obstacles, ray-cast per column
        cols = world.view(self.rear, columns=160)
        tan_v = world.tan_v
        col_w = wd / len(cols)
        for k, (depth, height, what) in enumerate(cols):
            if not math.isfinite(depth) or depth <= 0.05:
                continue
            top = (0.5 - (height - 0.2) / depth / (2 * tan_v)) * ht
            bottom = (0.5 + 0.2 / depth / (2 * tan_v)) * ht
            base = (78, 86, 104) if what == "wall" else self.OBSTACLE_COLOURS[what % len(self.OBSTACLE_COLOURS)]
            shade = max(0.35, min(1.0, 1.6 / (1 + depth * 0.5)))
            colour = tuple(int(v * shade) for v in base)
            c.fill(colour, (int(k * col_w), int(top), int(col_w) + 1, int(bottom - top) + 1))
            c.fill(tuple(int(v * 0.6) for v in colour), (int(k * col_w), int(bottom) - 2, int(col_w) + 1, 3))
        # The person, unless something nearer is in front of them
        if self.person_box:
            right, fwd = world.relative(self.rear)
            mid = int(max(0, min(len(cols) - 1, (self.person_box[0] + self.person_box[2]) / 2 * len(cols))))
            if fwd < cols[mid][0] + 0.2:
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
    aa_rect(c, leg, (x1 + w * 0.12, y1 + h * 0.52, w * 0.32, h * 0.48))
    aa_rect(c, leg, (x1 + w * 0.56, y1 + h * 0.52, w * 0.32, h * 0.48))
    aa_rect(c, (196, 84, 64), (x1 + w * 0.08, y1 + h * 0.17, w * 0.84, h * 0.38), border_radius=int(w * 0.15))
    aa_rect(c, (170, 70, 54), (x1 - w * 0.06, y1 + h * 0.19, w * 0.16, h * 0.32), border_radius=int(w * 0.08))
    aa_rect(c, (170, 70, 54), (x2 - w * 0.10, y1 + h * 0.19, w * 0.16, h * 0.32), border_radius=int(w * 0.08))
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

# Smooth (anti-aliased) shapes. pygame.draw's plain circles, slanted lines and polygons are
# stair-stepped; these use pygame-ce's anti-aliased primitives instead, including rounded
# rectangles whose corners are anti-aliased quarter circles.

def fast(surface, alpha=True):
    """Surface in the window's pixel format (blits are much faster); unchanged if there's no window yet."""
    try:
        return surface.convert_alpha() if alpha else surface.convert()
    except pygame.error:
        return surface


def aa_circle(surf, color, center, radius, width=0):
    radius = int(round(radius))
    if radius >= 1:
        pygame.draw.aacircle(surf, color, (round(center[0]), round(center[1])), radius, int(width))


def aa_line(surf, color, start, end, width=1):
    pygame.draw.aaline(surf, color, start, end, max(1, int(width)))


def aa_lines(surf, color, closed, points, width=1):
    pts = list(points)
    if len(pts) < 2:
        return
    if closed:
        pts.append(pts[0])
    width = max(1, int(width))
    for p0, p1 in zip(pts, pts[1:]):
        pygame.draw.aaline(surf, color, p0, p1, width)
    if width >= 3 and len(pts) <= 64:  # round the joints of thick, short polylines
        for pt in pts[1:-1]:
            aa_circle(surf, color, pt, width / 2)


def aa_polygon(surf, color, points, width=0):
    if width:
        aa_lines(surf, color, True, points, width)
        return
    pts = [(int(round(x)), int(round(y))) for x, y in points]
    pygame.gfxdraw.filled_polygon(surf, pts, color)
    pygame.gfxdraw.aapolygon(surf, pts, color)


def aa_rect(surf, color, rect, width=0, border_radius=0):
    rect = pygame.Rect(rect)
    r = int(min(border_radius, rect.w // 2, rect.h // 2))
    if r < 4 or (len(color) == 4 and color[3] < 255):  # corners this small look the same either way
        return pygame.draw.rect(surf, color, rect, int(width), border_radius=int(border_radius))
    width = int(width)
    centers = {"draw_top_left": (rect.x + r, rect.y + r), "draw_top_right": (rect.right - r - 1, rect.y + r),
               "draw_bottom_left": (rect.x + r, rect.bottom - r - 1),
               "draw_bottom_right": (rect.right - r - 1, rect.bottom - r - 1)}
    if width <= 0:
        pygame.draw.rect(surf, color, (rect.x + r, rect.y, rect.w - 2 * r, rect.h))
        pygame.draw.rect(surf, color, (rect.x, rect.y + r, rect.w, rect.h - 2 * r))
        for flag, c in centers.items():
            pygame.draw.aacircle(surf, color, c, r, 0, **{flag: True})
    else:
        pygame.draw.rect(surf, color, (rect.x + r, rect.y, rect.w - 2 * r, width))
        pygame.draw.rect(surf, color, (rect.x + r, rect.bottom - width, rect.w - 2 * r, width))
        pygame.draw.rect(surf, color, (rect.x, rect.y + r, width, rect.h - 2 * r))
        pygame.draw.rect(surf, color, (rect.right - width, rect.y + r, width, rect.h - 2 * r))
        for flag, c in centers.items():
            pygame.draw.aacircle(surf, color, c, r, width, **{flag: True})
    return rect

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


# Typefaces by role: ui for labels and text, num for big numbers and status words, mono where
# columns must line up. Each is (font file, face index in the collection); the first that exists
# is used, else the system-font names after it (other platforms).
SF, SF_MONO = "/System/Library/Fonts/SFNS.ttf", "/System/Library/Fonts/SFNSMono.ttf"
AVENIR = "/System/Library/Fonts/Avenir Next.ttc"
TYPEFACES = {
    "ui": ([(SF, 5 << 16), (AVENIR, 5)], "sfns,helveticaneue,segoeui,arial,dejavusans"),  # SF Pro Medium
    "ui_bold": ([(SF, 6 << 16), (AVENIR, 2)], "sfns,helveticaneue,segoeui,arial,dejavusans"),  # SF Pro Semibold
    "num": ([(SF, 43 << 16), ("/System/Library/Fonts/Supplemental/DIN Alternate Bold.ttf", 0)],  # SF Pro Condensed Bold
            "dinalternate,bahnschrift,arialnarrow,dejavusanscondensed"),
    "mono": ([(SF_MONO, 3 << 16), ("/System/Library/Fonts/Menlo.ttc", 0)],  # SF Mono Medium
             "menlo,consolas,dejavusansmono,monospace"),
    "mono_bold": ([(SF_MONO, 4 << 16), ("/System/Library/Fonts/Menlo.ttc", 1)],  # SF Mono Semibold
                  "menlo,consolas,dejavusansmono,monospace"),
}


class Face:
    """One typeface at one pixel size: pygame.freetype for the exact weight, else pygame's SysFont."""

    def __init__(self, role, px):
        files, fallback = TYPEFACES[role]
        self.ft = None
        for path, index in files:
            if os.path.exists(path):
                try:
                    self.ft = pygame.freetype.Font(path, px, font_index=index)
                except (OSError, pygame.error):
                    continue
                self.ft.pad = True  # full ascent/descent, so strings line up whatever letters they have
                self.ft.kerning = True
                break
        if self.ft is None:
            self.sys = pygame.font.SysFont(fallback, px, bold=role.endswith("_bold") or role == "num")

    def size(self, s):
        return self.ft.get_rect(s).size if self.ft else self.sys.size(s)

    def render(self, s, color):
        return self.ft.render(s, color)[0] if self.ft else self.sys.render(s, True, color)


UI_SIZE = 1.04  # the sans face reads a touch small next to the mono at the same size


def font(size, bold=False, face="ui"):
    role = face + "_bold" if bold and face in ("ui", "mono") else face
    key = (role, u(size * UI_SIZE) if face == "ui" else u(size))
    if key not in _fonts:
        if not pygame.freetype.get_init():
            pygame.freetype.init()
        _fonts[key] = Face(role, key[1])
    return _fonts[key]


def text(surf, s, pos, size=13, color=TEXT, bold=False, anchor="topleft", face="ui"):
    key = (s, u(size), color, bold, face)
    img = _text_cache.get(key)
    if img is None:
        if len(_text_cache) > 4000:
            _text_cache.clear()
        img = _text_cache[key] = fast(font(size, bold, face).render(s, color))
    r = img.get_rect(**{anchor: (int(pos[0]), int(pos[1]))})
    surf.blit(img, r)
    return r


def lerp(c1, c2, t):
    t = max(0.0, min(1.0, t))
    return tuple(int(x + (y - x) * t) for x, y in zip(c1, c2))


def speed_color(v):
    return GREEN if v > 0 else AMBER if v < 0 else MUTED


_glows = {}


def glow(surf, rect, color, strength, radius=10):
    """Soft halo around rect (cached at 10 brightness steps)."""
    level = min(10, int(strength * 10 + 0.5))
    if level <= 0:
        return
    pad = u(14)
    key = (rect.size, color, level, radius, pad)
    g = _glows.get(key)
    if g is None:
        g = pygame.Surface((rect.w + pad * 2, rect.h + pad * 2), pygame.SRCALPHA)
        for k in range(5, 0, -1):
            alpha = int(level / 10 * 26 * (6 - k))
            grow = k * 2.5 * U
            aa_rect(g, (*color, alpha), (pad - grow, pad - grow, rect.w + grow * 2, rect.h + grow * 2),
                    width=u(3), border_radius=u(radius + k * 2))
        if len(_glows) > 200:
            _glows.clear()
        g = _glows[key] = fast(g)
    surf.blit(g, (rect.x - pad, rect.y - pad))


def brackets(surf, rect, color, length=12, width=2):
    x0, y0, x1, y1 = rect.left, rect.top, rect.right - 1, rect.bottom - 1
    length, width = u(length), u(width)
    for (cx, cy, dx, dy) in ((x0, y0, 1, 1), (x1, y0, -1, 1), (x0, y1, 1, -1), (x1, y1, -1, -1)):
        aa_line(surf, color, (cx, cy), (cx + dx * length, cy), width)
        aa_line(surf, color, (cx, cy), (cx, cy + dy * length), width)


# Panel frames don't change from frame to frame, so they're drawn once into the cached
# background ("baked") and only redrawn when the layout, scale or a panel's look changes.
# panel() records each frame it's asked for; frames already in the background are skipped.
baked_frames = set()  # frames drawn into the current background
wanted_frames = set()  # frames asked for this frame


def panel_frame(surf, key):
    (x, y, w, h), title, accent, _ = key
    rect = pygame.Rect(x, y, w, h)
    aa_rect(surf, PANEL, rect, border_radius=u(6))
    aa_rect(surf, EDGE, rect, u(1), border_radius=u(6))
    brackets(surf, rect, accent)
    aa_rect(surf, accent, (rect.x + u(12), rect.y + u(11), u(3), u(13)))
    text(surf, title, (rect.x + u(22), rect.y + u(9)), 13, TEXT, bold=True)
    aa_line(surf, EDGE, (rect.x + u(10), rect.y + u(32)), (rect.right - u(10), rect.y + u(32)), u(1))


def panel(surf, rect, title, accent=CYAN, right=None, right_color=MUTED):
    """Framed HUD panel; returns the content rect."""
    rect = pygame.Rect(rect)
    key = (tuple(rect), title, accent, round(U, 4))
    wanted_frames.add(key)
    if key not in baked_frames:
        panel_frame(surf, key)
    if right:
        text(surf, right, (rect.right - u(14), rect.y + u(10)), 12, right_color, anchor="topright")
    return pygame.Rect(rect.x + u(12), rect.y + u(40), rect.w - u(24), rect.h - u(50))


def pill(surf, pos, label, value, color, anchor="topright"):
    """Header status chip: small LABEL then value, with a status dot."""
    w = font(11).size(label)[0] + font(13, True).size(value)[0] + u(44)
    r = pygame.Rect(0, 0, w, u(28))
    setattr(r, anchor, pos)
    aa_rect(surf, PANEL_HI, r, border_radius=u(14))
    aa_rect(surf, lerp(color, PANEL, 0.55), r, u(1), border_radius=u(14))
    aa_circle(surf, color, (r.x + u(14), r.centery), u(4))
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
    aa_line(surf, color, start, base, width)
    aa_polygon(surf, color, [(ex, ey), (base[0] - uy * head * 0.6, base[1] + ux * head * 0.6),
                                      (base[0] + uy * head * 0.6, base[1] - ux * head * 0.6)])


def triangle(surf, center, size, up, color):
    cx, cy = center
    size = u(size)
    s = size if up else -size
    aa_polygon(surf, color, [(cx, cy - s), (cx - size, cy + s * 0.7), (cx + size, cy + s * 0.7)])


def fmt_duration(s):
    s = int(s)
    return f"{s // 3600:02d}:{s // 60 % 60:02d}:{s % 60:02d}"


# ---- Panels ----

def draw_background(size):
    bg = pygame.Surface(size)
    bg.fill(BG)
    step = u(32)
    for x in range(0, size[0], step):
        aa_line(bg, GRID, (x, 0), (x, size[1]), u(1))
    for y in range(0, size[1], step):
        aa_line(bg, GRID, (0, y), (size[0], y), u(1))
    vignette = pygame.Surface(size, pygame.SRCALPHA)
    for k in range(40):
        aa_rect(vignette, (0, 0, 0, 5), (k * u(6), k * u(4), size[0] - k * u(12), size[1] - k * u(8)), u(8))
    bg.blit(vignette, (0, 0))
    return fast(bg, alpha=False)


def draw_header(surf, rect, st, now):
    aa_rect(surf, PANEL, rect)
    aa_line(surf, CYAN_DIM, rect.bottomleft, rect.bottomright, u(1))
    aa_line(surf, CYAN, (rect.x, rect.bottom), (rect.x + u(260), rect.bottom), u(2))
    # Logo mark
    cx, cy = rect.x + u(34), rect.centery
    aa_circle(surf, CYAN, (cx, cy), u(15), u(2))
    aa_circle(surf, CYAN, (cx, cy), u(5))
    angle = now * 2
    aa_line(surf, CYAN, (cx, cy), (cx + math.cos(angle) * u(15), cy + math.sin(angle) * u(15)), u(2))
    text(surf, "RMIT MINI ROVER", (rect.x + u(60), rect.y + u(9)), 20, TEXT, bold=True, face="num")
    text(surf, "GROUND STATION  //  DRIVE + VISION TELEMETRY", (rect.x + u(61), rect.y + u(34)), 11, MUTED)

    # Mode badge
    mode = st["mode"]
    color = MODE_COLORS.get(mode, TEXT)
    badge = pygame.Rect(0, 0, u(220), u(38))
    badge.center = (rect.centerx - u(40), rect.centery)
    pulse = 0.5 + 0.5 * math.sin(now * 6) if mode == "BRAKE" else 1.0
    aa_rect(surf, lerp(PANEL, color, 0.12 * pulse), badge, border_radius=u(6))
    aa_rect(surf, color, badge, u(2), border_radius=u(6))
    text(surf, "MODE", (badge.x + u(12), badge.centery), 11, MUTED, anchor="midleft")
    text(surf, mode, (badge.right - u(14), badge.centery), 18, color, bold=True, anchor="midright", face="num")
    if a.demo:
        text(surf, "SIMULATION", (badge.centerx, badge.bottom + u(1)), 10, AMBER, bold=True, anchor="midtop")

    # Control badge: manual / autonomous
    auto = st["control"] == "AUTO"
    ccol = VIOLET if auto else CYAN
    cb = pygame.Rect(0, 0, u(196), u(38))
    cb.midright = (badge.left - u(10), rect.centery)
    glow_t = 0.5 + 0.5 * math.sin(now * 3) if auto else 0.0
    aa_rect(surf, lerp(PANEL, ccol, 0.10 + 0.12 * glow_t), cb, border_radius=u(6))
    aa_rect(surf, ccol, cb, u(2), border_radius=u(6))
    text(surf, "CONTROL", (cb.x + u(12), cb.centery), 11, MUTED, anchor="midleft")
    text(surf, "AUTONOMOUS" if auto else "MANUAL", (cb.right - u(14), cb.centery), 16, ccol, bold=True,
         anchor="midright", face="num")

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


    # Chassis
    aa_rect(surf, (16, 30, 44), chassis, border_radius=u(14))
    aa_rect(surf, CYAN_DIM, chassis, u(2), border_radius=u(14))
    deck = chassis.inflate(-cw * 0.28, -ch * 0.22)
    aa_rect(surf, (12, 22, 33), deck, border_radius=u(8))
    aa_rect(surf, EDGE, deck, u(1), border_radius=u(8))
    for k in range(1, 4):  # vents
        y = deck.bottom - k * u(7)
        aa_line(surf, EDGE, (deck.x + u(10), y), (deck.right - u(10), y), u(1))
    # Front: camera mount + chevron
    cam = pygame.Rect(0, 0, cw * 0.34, u(12))
    cam.midtop = (cx, chassis.top + u(6))
    aa_rect(surf, (30, 50, 66), cam, border_radius=u(3))
    aa_circle(surf, CYAN, cam.center, u(4))
    text(surf, "FRONT", (cx, chassis.top - u(22)), 11, CYAN, bold=True, anchor="midbottom")
    triangle(surf, (cx, chassis.top - u(12)), 6, True, CYAN)
    # Pi board
    pi = pygame.Rect(0, 0, cw * 0.42, ch * 0.2)
    pi.center = (cx, cy - ch * 0.26)
    aa_rect(surf, (14, 48, 40), pi, border_radius=u(3))
    aa_rect(surf, (40, 120, 90), pi, u(1), border_radius=u(3))
    text(surf, "Pi 4", pi.center, 10, (90, 200, 150), bold=True, anchor="center")

    # Commanded motion vector and spin
    hub = (cx, cy + ch * 0.14)
    aa_circle(surf, EDGE, hub, int(cw * 0.32), u(1))
    k = cw * 0.32 / 100 * 1.6
    if math.hypot(vx, vy) > 1:
        arrow(surf, hub, (hub[0] + vx * k, hub[1] - vy * k), TEXT, 3, 9)
    if abs(w) > 1:
        r = cw * 0.36
        sweep_a = w / 100 * math.pi * 1.2
        start_a = math.pi / 2
        pts = [(hub[0] + math.cos(start_a - t * sweep_a / 24) * r, hub[1] - math.sin(start_a - t * sweep_a / 24) * r)
               for t in range(25)]
        aa_lines(surf, AMBER, False, pts, u(3))
        end_a = start_a - sweep_a
        ex, ey = pts[-1]
        d = 1 if w > 0 else -1  # clockwise tangent
        tx, ty = math.sin(end_a) * d, math.cos(end_a) * d
        h1, h2 = u(9), u(5)
        aa_polygon(surf, AMBER, [(ex + tx * h1, ey + ty * h1), (ex - ty * h2, ey + tx * h2),
                                          (ex + ty * h2, ey - tx * h2)])
    aa_circle(surf, CYAN, hub, u(4))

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
        text(surf, f"{v:+d}%", (bx, by + u(16)), 32, col if v else FAINT, bold=True, anchor=anchor, face="num")
        state = "FORWARD" if v > 0 else "REVERSE" if v < 0 else "STOPPED"
        sr = text(surf, state, (bx, by + u(54)), 11, col if v else MUTED, bold=True, anchor=anchor)
        cpp = f"C++ {MOTOR_CPP[idx]}"  # which wheel this is in control_listener_d.cpp
        if side < 0:
            text(surf, cpp, (sr.left - u(8), sr.centery), 10, FAINT, anchor="midright")
        else:
            text(surf, cpp, (sr.right + u(8), sr.centery), 10, FAINT, anchor="midleft")
        fwd_pwm, bwd_pwm = (abs(v), 0) if v > 0 else (0, abs(v))
        text(surf, f"PIN {pins[0]:>2} FWD  PWM {fwd_pwm:3d}", (bx, by + u(72)), 10,
             GREEN if fwd_pwm else MUTED, anchor=anchor, face="mono")
        text(surf, f"PIN {pins[1]:>2} BWD  PWM {bwd_pwm:3d}", (bx, by + u(87)), 10,
             AMBER if bwd_pwm else MUTED, anchor=anchor, face="mono")

    # Footer strip: motion summary
    fy = inner.bottom - u(18)
    effort = sum(abs(m) for m in motors) / 4
    items = [("FWD", f"{vy:+.0f}%"), ("STRAFE", f"{vx:+.0f}%"), ("SPIN", f"{w:+.0f}%"), ("EFFORT", f"{effort:.0f}%")]
    seg = inner.w / len(items)
    for n, (label, value) in enumerate(items):
        x = inner.x + seg * n + seg / 2
        r = text(surf, label, (x - u(4), fy), 11, MUTED, anchor="midright")
        text(surf, value, (r.right + u(8), fy), 14, TEXT, bold=True, anchor="midleft", face="num")
    bar = pygame.Rect(inner.x, fy + u(12), inner.w, u(3))
    aa_rect(surf, FAINT, bar)
    aa_rect(surf, lerp(CYAN, RED, effort / 100), (bar.x, bar.y, bar.w * effort / 100, bar.h))


def draw_wheel(surf, rect, v, phase, slant):
    aa_rect(surf, (14, 20, 28), rect, border_radius=u(7))
    clip = surf.get_clip()
    surf.set_clip(rect.inflate(-u(4), -u(4)))
    spacing = 9 * U
    offset = (-phase * U) % spacing
    color = lerp((40, 56, 70), speed_color(v), 0.25 + 0.75 * abs(v) / 100) if v else (40, 56, 70)
    dy = rect.w * 0.8 * slant
    for k in range(-int(rect.w / spacing) - 3, int(rect.h / spacing) + int(rect.w / spacing) + 3):
        y = rect.top + k * spacing + offset
        aa_line(surf, color, (rect.left, y), (rect.right, y + dy), u(3))
    surf.set_clip(clip)
    aa_rect(surf, speed_color(v) if v else EDGE, rect, u(2), border_radius=u(7))
    aa_line(surf, (60, 80, 96), (rect.centerx, rect.top + u(4)), (rect.centerx, rect.bottom - u(4)), u(1))


def draw_vgauge(surf, rect, v):
    rect = pygame.Rect(rect)
    aa_rect(surf, (8, 13, 20), rect, border_radius=u(3))
    aa_rect(surf, EDGE, rect, u(1), border_radius=u(3))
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
            aa_rect(surf, fill, seg, border_radius=u(1))
    aa_line(surf, TEXT, (rect.x - u(3), mid), (rect.right + u(2), mid), u(1))


def draw_controller(surf, rect, st):
    """The operator's controller (or keyboard) as it is right now, in both modes. In autonomous mode
    the autonomy's own stick command is shown too, in violet, so it's clear who is driving."""
    i = st["operator"]
    auto = st["control"] == "AUTO"
    cmd = st["auto_cmd"]  # (turn, forward) the autonomy is sending, or None
    inner = panel(surf, rect, "CONTROL INPUT", accent=VIOLET if auto else CYAN,
                  right=(st["controller_name"] or st["operator_source"].lower())[:28])
    r = int(min(inner.w * 0.14, inner.h * 0.2))
    top = inner.y + u(4)
    stick_y = top + u(50) + r
    lc = (inner.x + r + u(16), stick_y)
    rc = (inner.right - r - u(16), stick_y)

    for side, center, (sx, sy), label, sub, (trig, bump, tname, bname) in (
            ("L", lc, (i.lx, i.ly * FORWARD_STICK), "L-STICK", "drive / turn", (i.lt, i.lb, "LT", "LB  STRAFE L")),
            ("R", rc, (i.rx, i.ry), "R-STICK", "camera (reserved)", (i.rt, i.rb, "RT", "RB  STRAFE R"))):
        # trigger bar + bumper
        tb = pygame.Rect(0, 0, r * 2, u(6))
        tb.midtop = (center[0], top)
        aa_rect(surf, FAINT, tb, border_radius=u(3))
        fill = (trig + 1) / 2
        if fill > 0.01:
            aa_rect(surf, CYAN, (tb.x, tb.y, max(u(6), tb.w * fill), tb.h), border_radius=u(3))
        text(surf, tname, (tb.left - u(6), tb.centery), 10, MUTED, anchor="midright")
        bb = pygame.Rect(0, 0, max(r * 2, font(10, True).size(bname)[0] + u(18)), u(20))
        bb.midtop = (center[0], top + u(13))
        aa_rect(surf, VIOLET if bump else PANEL_HI, bb, border_radius=u(10))
        aa_rect(surf, VIOLET if bump else EDGE, bb, u(1), border_radius=u(10))
        text(surf, bname, bb.center, 10, BG if bump else MUTED, bold=True, anchor="center")
        # stick well
        aa_circle(surf, (8, 14, 22), center, r)
        aa_circle(surf, lerp(EDGE, VIOLET, 0.5) if auto and side == "L" else EDGE, center, r, u(1))
        aa_circle(surf, FAINT, center, int(r * DEADZONE), u(1))
        aa_line(surf, FAINT, (center[0] - r, center[1]), (center[0] + r, center[1]), u(1))
        aa_line(surf, FAINT, (center[0], center[1] - r), (center[0], center[1] + r), u(1))
        reach = r - u(8)
        # what the autonomy is commanding (left stick only): a violet ring
        if auto and side == "L" and cmd is not None:
            ak = (center[0] + cmd[0] * reach, center[1] - cmd[1] * reach)
            if cmd[0] or cmd[1]:
                aa_line(surf, lerp(PANEL, VIOLET, 0.7), center, ak, u(2))
            aa_circle(surf, VIOLET, ak, u(10), u(3))
        # where the operator's stick is
        knob = (center[0] + sx * reach, center[1] - sy * reach)  # sy: + = stick pushed up
        active = sx or sy
        if active:
            aa_line(surf, CYAN_DIM, center, knob, u(2))
        aa_circle(surf, CYAN if active else MUTED, knob, u(7))
        aa_circle(surf, BG, knob, u(3))
        text(surf, label, (center[0], center[1] + r + u(8)), 11, TEXT, bold=True, anchor="midtop")
        text(surf, f"X{sx:+.2f} UP{sy:+.2f}", (center[0], center[1] + r + u(23)), 10, MUTED, anchor="midtop",
             face="mono")
        if auto and side == "L" and cmd is not None:
            text(surf, f"AUTO T{cmd[0]:+.2f} F{cmd[1]:+.2f}", (center[0], center[1] + r + u(37)), 10, VIOLET,
                 bold=True, anchor="midtop", face="mono")
        else:
            text(surf, sub, (center[0], center[1] + r + u(38)), 10, FAINT, anchor="midtop")

    # Face buttons (always the operator's)
    bc = (inner.centerx, stick_y)
    s = r * 0.62
    br = max(u(9), int(r * 0.26))
    for label, (dx, dy), col, on in (("Y", (0, -1), (255, 210, 60), i.y), ("X", (-1, 0), (70, 140, 255), i.x),
                                     ("B", (1, 0), (255, 70, 80), i.b), ("A", (0, 1), (70, 220, 110), i.a)):
        c = (bc[0] + dx * s, bc[1] + dy * s)
        if on:
            aa_circle(surf, lerp(PANEL, col, 0.35), c, br + u(5))
        aa_circle(surf, col if on else PANEL_HI, c, br)
        aa_circle(surf, col, c, br, u(2))
        text(surf, label, c, 12, BG if on else col, bold=True, anchor="center")
    text(surf, "A brake · Y " + ("manual" if auto else "auto"), (bc[0], bc[1] + s + br + u(8)), 10, MUTED,
         anchor="midtop")

    if auto:
        banner = pygame.Rect(inner.x, inner.bottom - u(34), inner.w, u(34))
        aa_rect(surf, lerp(PANEL, VIOLET, 0.16), banner, border_radius=u(6))
        aa_rect(surf, VIOLET, banner, u(1), border_radius=u(6))
        text(surf, "AUTONOMY DRIVING", (banner.centerx, banner.y + u(4)), 11, VIOLET, bold=True, anchor="midtop")
        text(surf, "move a stick, press A or a drive key to take over", (banner.centerx, banner.bottom - u(4)),
             10, TEXT, anchor="midbottom")
    else:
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
            aa_rect(surf, PANEL_HI, (inner.x - u(4), y - u(2), inner.w + u(8), line_h), border_radius=u(3))
        text(surf, label.upper(), (inner.x + u(2), y + line_h / 2 - u(1)), 10, MUTED, anchor="midleft")
        text(surf, value, (inner.right - u(2), y + line_h / 2 - u(1)), 12, color, anchor="midright")
    # Last packet, as sent
    y = inner.bottom - u(26)
    text(surf, "LAST PACKET", (inner.x + u(2), y), 10, MUTED)
    pkt = st["packet"]
    max_chars = max(10, int(inner.w / font(10, face="mono").size("0")[0]))
    text(surf, pkt if len(pkt) <= max_chars else pkt[:max_chars - 1] + "…", (inner.x + u(2), y + u(13)), 10, CYAN_DIM,
         face="mono")


STATE_STYLE = {
    SEARCH: ("SEARCHING", AMBER), ACQUIRE: ("ACQUIRING", CYAN), TRACK: ("FOLLOWING", GREEN),
    LOST: ("TARGET LOST", AMBER), NO_VISION: ("NO VISION", RED),
    CRUISE: ("EXPLORING", GREEN), AVOID: ("AVOIDING", AMBER),
}


def chip(surf, label, colour, filled, action=None, size=10, anchor="topright", pos=None):
    """A small rounded button; registers a click action if given. Returns its rect."""
    w, h = font(size, True).size(label)
    r = pygame.Rect(0, 0, w + u(16), h + u(4))
    setattr(r, anchor, pos)
    aa_rect(surf, colour if filled else PANEL_HI, r, border_radius=r.h // 2)
    aa_rect(surf, colour, r, u(1), border_radius=r.h // 2)
    text(surf, label, r.center, size, BG if filled else colour, bold=True, anchor="center")
    if action is not None:
        clickables.append((r, action))
    return r


def radar_frame(surf, origin, radius, half):
    for frac in (1.0, 0.66, 0.33):
        r = radius * frac
        pts = [(origin[0] + math.sin(a_) * r, origin[1] - math.cos(a_) * r)
               for a_ in [-half + 2 * half * k / 24 for k in range(25)]]
        aa_lines(surf, EDGE if frac < 1 else CYAN_DIM, False, pts, u(1))
    for side in (-1, 1):
        aa_line(surf, CYAN_DIM, origin,
                (origin[0] + math.sin(side * half) * radius, origin[1] - math.cos(side * half) * radius), u(1))


def draw_autonomy(surf, rect, st, follower, now):
    auto = st["control"] == "AUTO"
    exploring = st["auto_mode"] == "EXPLORE"
    explorer = st["explorer"]
    active = explorer if exploring else follower
    accent = VIOLET if auto else CYAN
    inner = panel(surf, rect, "AUTONOMY  //  " + ("EXPLORE" if exploring else "FOLLOW"), accent=accent,
                  right="ACTIVE" if auto else "STANDBY", right_color=VIOLET if auto else MUTED)
    label, color = STATE_STYLE.get(active.state, (active.state, TEXT))
    if not auto:
        label, color = "MANUAL", MUTED
    pulse = 0.55 + 0.45 * math.sin(now * 5) if auto and active.state in (SEARCH, LOST, AVOID) else 1.0
    text(surf, label, (inner.x, inner.y), 20, lerp(PANEL, color, pulse), bold=True, face="num")
    # mode buttons
    r_ = chip(surf, "EXPLORE", accent, exploring, ("mode", "EXPLORE"), pos=(inner.right, inner.y + u(2)))
    chip(surf, "FOLLOW", accent, not exploring, ("mode", "FOLLOW"), pos=(r_.left - u(6), inner.y + u(2)))
    reason = active.reason if auto else f"would be: {label_of(active.state).lower()}  ·  {active.reason}"
    max_chars = max(10, int(inner.w / font(10).size("0")[0]))
    text(surf, reason if len(reason) <= max_chars else reason[:max_chars - 1] + "…",
         (inner.x, inner.y + u(28)), 10, TEXT if auto else MUTED)

    body = pygame.Rect(inner.x, inner.y + u(48), inner.w, inner.h - u(48) - u(16))
    radar_w = int(body.w * 0.46)
    radius = int(min(radar_w * 0.92, body.h * 0.95))
    origin = (body.x + radar_w // 2, body.bottom - u(4))
    half = math.radians(follower.cfg.hfov_deg / 2)
    cl = st["clearance"]
    if exploring:
        # Free space seen from above: how far the floor is clear in each direction
        radar_frame(surf, origin, radius, half)
        if cl is not None:
            pts = []
            for rng, b in zip(cl.ranges, cl.bearings()):
                rr = radius * min(1.0, rng / cl.max_range)
                pts.append((origin[0] + math.sin(math.radians(b)) * rr, origin[1] - math.cos(math.radians(b)) * rr))
            aa_polygon(surf, lerp(PANEL, GREEN, 0.16), [origin] + pts)
            ec = explorer.cfg
            for (p0, p1), rng in zip(zip(pts, pts[1:]), cl.ranges):
                col_ = RED if rng < ec.stop_dist else AMBER if rng < ec.slow_dist else GREEN
                aa_line(surf, col_, p0, p1, u(2))
            stop_r = radius * ec.stop_dist / cl.max_range
            aa_lines(surf, lerp(PANEL, RED, 0.5), False, [(origin[0] + math.sin(a_) * stop_r,
                                                          origin[1] - math.cos(a_) * stop_r)
                                                         for a_ in [-half + 2 * half * k / 16 for k in range(17)]], u(1))
            if explorer.best is not None and auto:
                ang = math.radians(explorer.best)
                arrow(surf, origin, (origin[0] + math.sin(ang) * radius * 0.8, origin[1] - math.cos(ang) * radius * 0.8),
                      TEXT, 2, 8)
        rows = [
            ("CAMERA", f"{st['follow_port']}", TEXT),
            ("OBSTACLES", (cl.source if cl else "none") , TEXT if cl else RED),
            ("CLEAR AHEAD", f"{explorer.ahead:.1f} m" if explorer.ahead is not None else "—",
             (RED if explorer.ahead < explorer.cfg.stop_dist else GREEN) if explorer.ahead is not None else MUTED),
            ("HEADING", f"{explorer.best:+.0f}°" if explorer.best is not None else "—", TEXT),
            ("STOPS AT", f"{explorer.cfg.stop_dist:.2f} m", MUTED),
            ("TURN", f"{explorer.cmd.turn:+.2f}" if auto else "—", AMBER if auto and explorer.cmd.turn else MUTED),
            ("DRIVE", f"{explorer.cmd.forward:+.2f}" if auto else "—",
             speed_color(explorer.cmd.forward) if auto and explorer.cmd.forward else MUTED),
        ]
    else:
        # Target radar: the follow camera's field of view, seen from above
        radar_frame(surf, origin, radius, half)
        db = math.radians(follower.cfg.aim_start_deg)  # "centred" band
        band = [origin] + [(origin[0] + math.sin(a_) * radius, origin[1] - math.cos(a_) * radius)
                           for a_ in (-db, -db / 2, 0, db / 2, db)]
        aa_polygon(surf, lerp(PANEL, GREEN, 0.12), band)
        if auto and follower.state == SEARCH:  # sweeping beam
            ang = math.sin(now * 2.2) * half
            aa_line(surf, AMBER, origin, (origin[0] + math.sin(ang) * radius, origin[1] - math.cos(ang) * radius), u(2))
        target = follower.target if follower.target_visible(now) else None
        goal = radius * (1.05 - 0.75)  # where the target should be: an arc across the field of view
        aa_lines(surf, FAINT, False, [(origin[0] + math.sin(a_) * goal, origin[1] - math.cos(a_) * goal)
                                      for a_ in [-half + 2 * half * k / 16 for k in range(17)]], u(1))
        if target is not None:
            ang = math.radians(follower.bearing_deg())
            closeness = min(1.0, target.h / max(0.05, follower.goal_size()))
            r = radius * (1.05 - 0.75 * closeness)  # bigger box = closer to the rover
            pos = (origin[0] + math.sin(ang) * r, origin[1] - math.cos(ang) * r)
            aa_line(surf, lerp(PANEL, GREEN, 0.6), origin, pos, u(1))
            aa_circle(surf, lerp(PANEL, GREEN, 0.35), pos, u(11))
            aa_circle(surf, GREEN, pos, u(6))
        rows = [
            ("CAMERA", f"{st['follow_port']}", TEXT),
            ("TARGET", None, None),  # a button, drawn below
            ("SEEN", f"{follower.people}", TEXT if follower.people else MUTED),
            ("CONFIDENCE", f"{target.conf:.0%}" if target else "—", GREEN if target else MUTED),
            ("BEARING", f"{follower.bearing_deg():+.0f}°" if target else "—", TEXT),
            ("SIZE", (f"{target.h:.2f} / " if target else "— / ") + f"{follower.goal_size():.2f}", TEXT),
            ("TURN", f"{follower.cmd.turn:+.2f}" if auto else "—", AMBER if auto and follower.cmd.turn else MUTED),
            ("DRIVE", f"{follower.cmd.forward:+.2f}" if auto else "—",
             speed_color(follower.cmd.forward) if auto and follower.cmd.forward else
             (RED if follower.blocked is not None else MUTED)),
        ]
    aa_polygon(surf, CYAN, [(origin[0], origin[1] - u(9)), (origin[0] - u(6), origin[1] + u(2)),
                            (origin[0] + u(6), origin[1] + u(2))])
    rx = body.x + radar_w + u(12)
    line_h = min(u(20), body.h / len(rows))
    for n, (k, v, c) in enumerate(rows):
        y = body.y + n * line_h + line_h / 2
        text(surf, k, (rx, y), 10, MUTED, anchor="midleft")
        if k == "TARGET":
            nxt = TARGETS[(TARGETS.index(follower.cfg.target_label) + 1) % len(TARGETS)] \
                if follower.cfg.target_label in TARGETS else TARGETS[0]
            chip(surf, f"{follower.cfg.target_label}  ▸", GREEN, False, ("target", nxt),
                 anchor="midright", pos=(inner.right, y))
        else:
            text(surf, v, (inner.right, y), 12, c, bold=True, anchor="midright")
    text(surf, "M auto · N mode · T target · F camera · O overlay", (inner.centerx, inner.bottom + u(2)),
         10, FAINT, anchor="midbottom")


def label_of(state):
    return STATE_STYLE.get(state, (state, TEXT))[0]


def draw_history(surf, rect, history):
    inner = panel(surf, rect, "MOTOR OUTPUT HISTORY" if rect.w > u(330) else "MOTOR HISTORY",
                  right="last 10 s" if rect.w > u(400) else "10 s")
    plot = pygame.Rect(inner.x + u(34), inner.y + u(4), inner.w - u(40), inner.h - u(26))
    for v in (100, 50, 0, -50, -100):
        y = plot.centery - v / 100 * plot.h / 2
        aa_line(surf, EDGE if v == 0 else GRID, (plot.x, y), (plot.right, y), u(1))
        text(surf, f"{v:+d}" if v else "0", (plot.x - u(6), y), 10, MUTED, anchor="midright")
    for s in range(1, 10):
        x = plot.right - plot.w * s / 10
        aa_line(surf, GRID, (x, plot.top), (x, plot.bottom), u(1))
    n = len(history)
    if n > 1:
        dx = plot.w / (HISTORY - 1)
        step = max(1, int(u(2) / dx))  # about one point every 2 points of width
        ks = list(range(n - 1, -1, -step))[::-1]
        for m in range(4):
            jitter = (m - 1.5) * 1.2 * U  # keep identical lines from hiding each other
            pts = [(plot.right - (n - 1 - k) * dx, plot.centery - history[k][m] / 100 * plot.h / 2 + jitter)
                   for k in ks]
            aa_lines(surf, MOTOR_COLORS[m], False, pts, u(2))
    x = inner.x + u(34)
    for m, (code, _, _) in enumerate(MOTORS):
        aa_rect(surf, MOTOR_COLORS[m], (x, inner.bottom - u(9), u(14), u(4)))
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
            text(surf, stamp, (inner.x + u(12), y), 10, FAINT, face="mono")
            y += line_h
        else:
            text(surf, stamp, (inner.x, y), 10, FAINT, face="mono")
        aa_circle(surf, colors.get(level, MUTED), (dot_x, y + u(7)), u(3))
        for ln in lines:
            text(surf, ln, (inner.x + (u(12) if narrow else indent), y), 11, TEXT if level != "info" else MUTED)
            y += line_h
        y += u(3)
        if y > inner.bottom:
            break
    surf.set_clip(clip)


NOISE = []
_noise_cache = {}


def scaled_noise(index, size):
    key = (index, size)
    if key not in _noise_cache:
        if len(_noise_cache) > 64:
            _noise_cache.clear()
        _noise_cache[key] = fast(pygame.transform.scale(NOISE[index], size), alpha=False)
    return _noise_cache[key]


def make_noise():
    for _ in range(8):
        s = pygame.Surface((96, 54))
        for y in range(54):
            for x in range(96):
                g = random.randint(0, 46)
                s.set_at((x, y), (g, g + 6, g + 10))
        NOISE.append(s)


def draw_cameras(surf, rect, feeds, now, st=None, focus=None):
    shown = [f for f in feeds if f.label or (f.age(now) is not None and f.age(now) < LOST_S)]
    live = sum(1 for f in shown if f.age(now) is not None and f.age(now) < STALE_S)
    inner = panel(surf, rect, "CAMERAS", right=f"{live} LIVE  //  UDP {a.base_port}-{a.base_port + len(feeds) - 1}"
                  + ("  //  YOLO" if a.detect else ""), right_color=GREEN if live else MUTED)
    if focus is not None:  # one camera enlarged to fill the panel
        tiles = [(focus, inner)]
    else:
        idle = [f for f in feeds if f not in shown]
        slots = shown + idle[:max(0, min(4, len(feeds)) - len(shown))]
        tiles = list(zip(slots, grid(len(slots), inner, u(10))))
    for feed, tile in tiles:
        draw_camera_tile(surf, tile, feed, now, focus is not None, st)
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
    aa_rect(surf, (4, 7, 11), tile, border_radius=u(4))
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
        if st and feed.port == st["follow_port"]:
            draw_follow_overlay(surf, fr, st, now)
    else:
        surf.blit(scaled_noise(int(now * 15) % len(NOISE), view.size), view)
        msg = "NO GSTREAMER" if not GST and not a.demo else "NO SIGNAL"
        text(surf, msg, (view.centerx, view.centery - u(8)), 18 if view.w > u(300) else 14, RED, bold=True,
             anchor="center", face="num")
        sub = "brew install gstreamer" if not GST and not a.demo else f"waiting for stream on UDP {feed.port}"
        text(surf, sub, (view.centerx, view.centery + u(14)), 11, MUTED, anchor="center")
    brackets(surf, tile, color if status == "LIVE" else EDGE, 16, 2)
    aa_rect(surf, EDGE, tile, u(1), border_radius=u(4))

    # Top bar
    top_y = tile.y + u(13)
    shade_bar(surf, pygame.Rect(tile.x + u(1), tile.y + u(1), tile.w - u(2), u(24)))
    blink = status == "LIVE" and int(now * 2) % 2 == 0
    aa_circle(surf, color if blink or status != "LIVE" else lerp(color, BG, 0.6), (tile.x + u(13), top_y), u(5))
    r = text(surf, status, (tile.x + u(23), top_y), 11, color, bold=True, anchor="midleft")
    label = f"CAM {feed.port - a.base_port + 1}  ·  {feed.port}" + (f"  ·  {feed.label}" if feed.label else "")
    max_chars = max(8, int((tile.right - r.right - u(90)) / font(11).size("0")[0]))
    if len(label) > max_chars:
        label = label[:max_chars - 1] + "…"
    text(surf, label, (r.right + u(10), top_y), 11, TEXT, anchor="midleft")
    if status != "NO SIGNAL":
        text(surf, f"{feed.meter.rate(now):2d} FPS", (tile.right - u(10), top_y), 11, CYAN, bold=True, anchor="midright")
    if st is not None:
        chip_pos = (tile.right - u(8), tile.y + u(30))
        if feed.port == st["follow_port"]:
            r_ = chip(surf, "AUTONOMY CAM", VIOLET, st["control"] == "AUTO", pos=chip_pos)
            chip(surf, "OVERLAY", CYAN, st["overlay"], ("overlay", None), pos=(r_.left - u(6), r_.top))
        elif tile.collidepoint(st["mouse"]):
            chip(surf, "USE FOR AUTONOMY", VIOLET, False, ("autocam", feed.port), pos=chip_pos)

    # Bottom bar
    if status != "NO SIGNAL" or feed.restarts:
        bot_y = tile.bottom - u(12)
        shade_bar(surf, pygame.Rect(tile.x + u(1), tile.bottom - u(23), tile.w - u(2), u(22)))
        info = f"{CAM_W}x{CAM_H}  age {age * 1000:.0f} ms  frames {feed.frames:,}" if age is not None else ""
        if feed.restarts and not feed.demo:
            info += f"  restarts {feed.restarts}"
        text(surf, info, (tile.x + u(10), bot_y), 10, MUTED, anchor="midleft", face="mono")
        if a.detect and feed.detections:
            text(surf, feed.detections[:40], (tile.right - u(10), bot_y), 11, VIOLET, bold=True, anchor="midright")


def draw_follow_overlay(surf, fr, st, now):
    """On the camera the autonomy steers by. Normally just the target's box and a thin distance strip
    along the bottom edge; with the overlay on (O or the OVERLAY button) also the free floor, the
    centring band and the heading."""
    f = st["follower"]
    if st["overlay"]:
        band = math.tan(math.radians(f.cfg.aim_start_deg)) / math.tan(math.radians(f.cfg.hfov_deg / 2)) * fr.w / 2
        for x in (fr.centerx - band, fr.centerx + band) if st["auto_mode"] == "FOLLOW" else ():
            for y in range(fr.top + u(30), fr.bottom - u(28), u(10)):
                aa_line(surf, lerp((0, 0, 0), GREEN, 0.5), (x, y), (x, y + u(4)), u(1))
        draw_free_space(surf, fr, st)
    else:
        draw_distance_strip(surf, fr, st)
    if st["auto_mode"] == "EXPLORE":
        return
    t = f.target if f.target_visible(now) else None
    if t is None:
        return
    box = pygame.Rect(fr.x + t.x1 * fr.w, fr.y + t.y1 * fr.h, t.w * fr.w, t.h * fr.h)
    col = GREEN if f.state == TRACK else CYAN
    clip = surf.get_clip()
    surf.set_clip(fr)  # keep the box and its label inside the picture
    aa_line(surf, lerp((0, 0, 0), col, 0.7), fr.center, box.center, u(1))
    aa_rect(surf, col, box, u(2))
    brackets(surf, box.inflate(u(8), u(8)), col, 14, 3)
    lbl = f"TARGET {t.conf:.0%}  {f.bearing_deg():+.0f}°"
    lw, lh = font(11, True).size(lbl)
    # Above the box, unless that would go under the camera's top bar: then just inside the box.
    label_bottom = box.y - u(4) if box.y - u(8) - lh > fr.top + u(26) else box.y + u(8) + lh
    label_bottom = max(label_bottom, fr.top + u(28) + lh)  # never under the camera's top bar
    lx = max(fr.x + u(6), min(box.x, fr.right - lw - u(10)))
    aa_rect(surf, col, pygame.Rect(lx - u(4), label_bottom - lh - u(1), lw + u(8), lh + u(2)))
    text(surf, lbl, (lx, label_bottom), 11, BG, bold=True, anchor="bottomleft")
    surf.set_clip(clip)


def draw_distance_strip(surf, fr, st):
    """Distance to obstacles as a thin strip along the picture's bottom edge: one segment per direction,
    red (close) / amber / green (clear), so the picture itself stays clean."""
    cl = st["clearance"]
    if cl is None:
        return
    ec = st["explorer"].cfg
    n = len(cl.ranges)
    h = max(3, u(4))
    y = fr.bottom - u(23) - h  # just above the camera's bottom info bar
    for k, rng in enumerate(cl.ranges):
        col_ = RED if rng < ec.stop_dist else AMBER if rng < ec.slow_dist else GREEN
        x0, x1 = fr.x + k * fr.w / n, fr.x + (k + 1) * fr.w / n
        surf.fill(lerp((0, 0, 0), col_, 0.85), (int(x0), y, int(x1 - x0) + 1, h))


_free_cache = {}


def draw_free_space(surf, fr, st):
    """Free floor the autonomy sees, drawn on the camera picture: shaded floor up to the first obstacle in
    each direction, its edge coloured by distance, and (exploring) the direction it's heading."""
    cl, geo = st["clearance"], st.get("geometry")
    if cl is None or geo is None:
        return
    exploring = st["auto_mode"] == "EXPLORE"
    ec = st["explorer"].cfg
    key = (cl.time, fr.size, exploring)
    img = _free_cache.get("img") if _free_cache.get("key") == key else None
    if img is None:
        img = pygame.Surface(fr.size, pygame.SRCALPHA)
        n = len(cl.ranges)
        pts = []
        for k, rng in enumerate(cl.ranges):
            y = min(1.0, max(geo.horizon, geo.distance_to_row(rng))) * fr.h
            pts += [(k / n * fr.w, y), ((k + 1) / n * fr.w, y)]
        if exploring:
            pygame.draw.polygon(img, (*GREEN, 40), [(0, fr.h)] + pts + [(fr.w, fr.h)])
        for k, rng in enumerate(cl.ranges):
            col_ = RED if rng < ec.stop_dist else AMBER if rng < ec.slow_dist else GREEN
            pygame.draw.line(img, (*col_, 230 if exploring else 150), pts[2 * k], pts[2 * k + 1], max(2, u(3)))
        _free_cache.update(key=key, img=img)
    surf.blit(img, fr.topleft)
    best = st["explorer"].best
    if exploring and best is not None and st["control"] == "AUTO":
        half = math.tan(math.radians(cl.hfov_deg / 2))
        x = fr.centerx + math.tan(math.radians(best)) / half * fr.w / 2
        arrow(surf, (fr.centerx, fr.bottom - u(30)), (x, fr.bottom - u(110)), TEXT, 4, 16)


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
    aa_rect(surf, lerp(EDGE, CYAN, 0.55), rect, u(2), border_radius=u(6))
    w, h = font(10, True).size(label)
    tag = pygame.Rect(0, 0, w + u(16), h + u(6))
    tag.bottomright = (rect.right - u(8), rect.bottom - u(8))
    aa_rect(surf, PANEL_HI, tag, border_radius=u(4))
    aa_rect(surf, CYAN_DIM, tag, u(1), border_radius=u(4))
    text(surf, label, tag.center, 10, CYAN, bold=True, anchor="center")


def back_hint(surf, rect):
    label = "CLICK ANYWHERE OR PRESS ESC TO GO BACK"
    w, h = font(11, True).size(label)
    tag = pygame.Rect(0, 0, w + u(28), h + u(10))
    tag.center = (rect.centerx, rect.top)  # a tab on the expanded frame's top edge, clear of the content
    aa_rect(surf, PANEL_HI, tag, border_radius=u(12))
    aa_rect(surf, CYAN, tag, u(1), border_radius=u(12))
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
        feeds = [DemoFeed(a.base_port, "pi imx708 (front)"), DemoFeed(a.base_port + 1, "usb 1.2 HD Webcam (rear)", rear=True)]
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
    background = grid_bg = grid_size = None
    history = deque(maxlen=HISTORY)
    pkt_meter = Meter()
    st = {"motors": (0, 0, 0, 0), "phases": [0.0] * 4, "mode": "IDLE", "source": "NONE", "inputs": Inputs(),
          "operator": Inputs(), "operator_source": "NONE", "auto_cmd": None,
          "controller_name": None, "pkt_total": 0, "pkt_rate": 0, "send_error": None, "packet": "",
          "gui_fps": 0.0, "res": "", "control": "MANUAL", "follow_port": None,
          "auto_mode": a.auto_mode.upper(), "auto_cam": a.follow_cam, "clearance": None, "mouse": (0, 0),
          "overlay": False}
    pixel_ratio = 1.0
    follower = PersonFollower(with_overrides(FollowConfig(), target_size=a.follow_size, hfov_deg=a.hfov,
                                             flip_x=True if a.flip_x else None, latency=a.follow_latency,
                                             turn_rate=a.turn_rate))
    follower.cfg.target_label = a.target
    explorer = Explorer()
    world = SimWorld(hfov_deg=follower.cfg.hfov_deg) if a.demo else None
    geometry = (CameraGeometry(hfov_deg=follower.cfg.hfov_deg, height=a.auto_cam_height, horizon=a.auto_horizon)
                if np is not None else None)
    perception = FloorFreeSpace(geometry) if np is not None else None
    next_sim_detect = next_sense = 0.0
    demo_pending = deque()  # simulated detections waiting out the camera delay
    clearance = None
    y_was_down = False
    toggle = a.auto
    last_follow_state = None

    def follow_feed():
        """The camera the autonomy steers by: the one picked in the UI (or --follow-cam), else the Pi camera."""
        if st["auto_cam"]:
            return next((f for f in feeds if f.port == st["auto_cam"]), feeds[0])
        return next((f for f in feeds if f.label and f.label.startswith("pi")), feeds[0])

    def describe_mode():
        if st["auto_mode"] == "EXPLORE":
            return "exploring and avoiding obstacles"
        t_ = follower.cfg.target_label
        return "following people" if t_ == "person" else f"following a {t_}"

    def set_control(mode, why=""):
        if mode == st["control"]:
            return
        st["control"] = mode
        if mode == "AUTO":
            (explorer if st["auto_mode"] == "EXPLORE" else follower).engage(now)
            if not a.demo and st["auto_mode"] == "FOLLOW":
                ensure_detector(feeds)  # following needs YOLO
            log(f"AUTONOMOUS mode: {describe_mode()} with camera {follow_feed().port}", "ok")
        else:
            log(f"MANUAL mode{': ' + why if why else ''}", "warn")

    def set_auto_mode(mode):
        if mode == st["auto_mode"]:
            return
        st["auto_mode"] = mode
        if st["control"] == "AUTO":
            (explorer if mode == "EXPLORE" else follower).engage(now)
            if not a.demo and mode == "FOLLOW":
                ensure_detector(feeds)
        log(f"autonomy mode: {describe_mode()}", "ok")

    def set_target(label):
        follower.set_target(label, now)
        if st["control"] == "AUTO" and st["auto_mode"] == "FOLLOW":
            follower.engage(now)
        log(f"follow target: {label}", "ok")

    def set_auto_cam(port):
        nonlocal perception, clearance
        if port == follow_feed().port:
            return
        st["auto_cam"] = port
        follower.reset(now)
        explorer.reset(now)
        perception = FloorFreeSpace(geometry) if np is not None else None  # new camera, new floor
        clearance = None
        if st["control"] == "AUTO":
            (explorer if st["auto_mode"] == "EXPLORE" else follower).engage(now)
        feed_ = follow_feed()
        log(f"autonomy camera: {feed_.port}" + (f" ({feed_.label})" if feed_.label else ""), "ok")

    def cycle_auto_cam():
        live = [f for f in feeds if f.age(now) is not None and f.age(now) < STALE_S] or feeds
        current = follow_feed()
        order = sorted(live, key=lambda f: f.port)
        later = [f for f in order if f.port > current.port]
        set_auto_cam((later or order)[0].port)

    def on_click(action):
        kind, value = action
        if kind == "mode":
            set_auto_mode(value)
        elif kind == "target":
            set_target(value)
        elif kind == "autocam":
            set_auto_cam(value)
        elif kind == "overlay":
            st["overlay"] = not st["overlay"]
    expanded = None  # None or ("panel", name): the panel filling the screen
    cam_focus = None  # camera enlarged to fill the camera panel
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
            if event.type == pygame.KEYDOWN and event.key == pygame.K_ESCAPE and (expanded or cam_focus):
                # Esc steps back: out of the full-screen panel, then out of the enlarged camera, then quits
                if expanded is not None:
                    expanded = None
                else:
                    cam_focus = None
            elif event.type in (pygame.QUIT, pygame.WINDOWCLOSE) or (
                    event.type == pygame.KEYDOWN and event.key == pygame.K_ESCAPE):
                running = False
            elif event.type == pygame.KEYDOWN and event.key == pygame.K_m:
                toggle = True
            elif event.type == pygame.KEYDOWN and event.key == pygame.K_n:  # next autonomy mode
                set_auto_mode("EXPLORE" if st["auto_mode"] == "FOLLOW" else "FOLLOW")
            elif event.type == pygame.KEYDOWN and event.key == pygame.K_t:  # next follow target
                k_ = TARGETS.index(follower.cfg.target_label) if follower.cfg.target_label in TARGETS else -1
                set_target(TARGETS[(k_ + 1) % len(TARGETS)])
            elif event.type == pygame.KEYDOWN and event.key == pygame.K_f:  # next autonomy camera
                cycle_auto_cam()
            elif event.type == pygame.KEYDOWN and event.key == pygame.K_o:  # distance overlay on the camera
                st["overlay"] = not st["overlay"]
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
                control = next((act for r, act in clickables if r.collidepoint(pos)), None)
                if control is not None:
                    on_click(control)  # a button (mode, target, autonomy camera): don't expand anything
                elif expanded is None or expanded == ("panel", "cameras"):
                    if camera is not None:
                        # A camera: enlarge it within the camera panel; click it again for all cameras.
                        cam_focus = None if cam_focus is not None else camera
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
        # Obstacles: free floor per direction, from the camera image (or the simulator in --demo)
        if now >= next_sense:
            next_sense = now + 1 / 15
            if world is not None:
                if feed.demo:
                    clearance = world.clearance(now, rear=feed.rear)
            elif perception is not None and feed.raw is not None and feed.age(now) < STALE_S:
                rgb = np.frombuffer(feed.raw, np.uint8).reshape(CAM_H, CAM_W, 3)[:, :, ::-1]  # BGR -> RGB
                dets = feed.det_result.detections if feed.det_result and now - feed.det_result.time < 0.5 else []
                if st["auto_mode"] == "FOLLOW":  # the thing being followed isn't an obstacle
                    dets = [d for d in dets if d.label != follower.cfg.target_label]
                clearance = perception.estimate(rgb, now, dets)
        st["clearance"] = clearance
        follow_cmd = follower.update(now, feed.det_result, clearance)
        explore_cmd = explorer.update(now, clearance)
        exploring = st["auto_mode"] == "EXPLORE"
        cmd = explore_cmd if exploring else follow_cmd
        active = explorer if exploring else follower
        no_vision = EXPLORE_NO_VISION if exploring else NO_VISION
        settling = active.state == no_vision and now - active.state_since < 1.0
        if st["control"] == "AUTO" and (st["auto_mode"], active.state) != last_follow_state and not settling:
            target_name = "people" if follower.cfg.target_label == "person" else f"a {follower.cfg.target_label}"
            messages = {SEARCH: (f"searching for {target_name}", "info"),
                        ACQUIRE: (f"{follower.cfg.target_label} spotted", "info"),
                        TRACK: (f"{follower.cfg.target_label} found, following", "ok"),
                        LOST: (f"lost the {follower.cfg.target_label}", "warn"),
                        NO_VISION: ("no detections, stopped", "error"),
                        CRUISE: ("exploring", "ok"), AVOID: ("obstacle ahead, turning away", "warn"),
                        EXPLORE_NO_VISION: ("no obstacle data, stopped", "error")}
            msg_text, level = messages[active.state]
            log(f"autonomy: {msg_text}", level)
            last_follow_state = (st["auto_mode"], active.state)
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
        # What the person is doing, shown even while the autonomy drives (so Y, A, sticks still light up).
        if keys is not None:
            st["operator"], st["operator_source"] = keys, "KEYBOARD"
        elif pad is not None:
            st["operator"], st["operator_source"] = pad, "CONTROLLER"
        elif a.demo and st["control"] != "AUTO":
            st["operator"], st["operator_source"] = inp, "SIMULATED"
        else:
            st["operator"], st["operator_source"] = Inputs(), "NONE"
        st["auto_cmd"] = (cmd.turn, cmd.forward) if st["control"] == "AUTO" else None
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
            world.step(motors, dt)
            feeds[0].person_box, feeds[1].person_box = world.project(), world.project(rear=True)
            if now >= next_sim_detect:  # a 12 Hz "detector" whose results arrive 0.3 s late, like the real thing
                next_sim_detect = now + 1 / 12
                demo_pending.append((now + DEMO_DELAY, world.detect(), world.detect(rear=True)))
            while demo_pending and demo_pending[0][0] <= now:
                ready, front_dets, rear_dets = demo_pending.popleft()
                feeds[0].det_result = DetectionResult(ready, front_dets)
                feeds[1].det_result = DetectionResult(ready, rear_dets)
        for f in feeds:
            if f.demo:
                f.update(now, world)
        st["gui_fps"] = clock.get_fps()

        # ---- Layout ----
        screen = window.get_surface()
        W, H = screen.get_size()
        pixel_ratio = W / max(1, window.size[0])  # 2.0 on Retina; changes if the window moves screens
        zoom = max(0.7, min(2.5, window.size[0] / DESIGN_W, window.size[1] / DESIGN_H))
        set_scale(pixel_ratio * zoom * a.scale)
        st["res"] = f"{W}x{H} @{pixel_ratio:g}x"
        if grid_size != (W, H, U):
            grid_bg, grid_size = draw_background((W, H)), (W, H, U)
            baked_frames.clear()
            background = None
        if background is None or wanted_frames != baked_frames:
            # (Re)build the background with the panel frames asked for last frame drawn into it.
            base = U
            background = grid_bg.copy()
            for key in sorted(wanted_frames, key=lambda k: k[3]):
                set_scale(key[3])
                panel_frame(background, key)
            set_scale(base)
            baked_frames.clear()
            baked_frames.update(wanted_frames)
        wanted_frames.clear()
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
            "cameras": lambda r: draw_cameras(screen, r, feeds, now, st, cam_focus),
            "autonomy": lambda r: draw_autonomy(screen, r, st, follower, now),
            "history": lambda r: draw_history(screen, r, history),
            "log": lambda r: draw_log(screen, r),
        }
        full = pygame.Rect(m, top, W - 2 * m, body_h)
        mouse = pygame.mouse.get_pos()
        mouse = (mouse[0] * pixel_ratio, mouse[1] * pixel_ratio)
        st["mouse"] = mouse if pygame.mouse.get_focused() else (-1, -1)
        st["explorer"] = explorer
        st["geometry"] = geometry
        clickables.clear()
        hovering = False
        if expanded is None:
            for name, r in rects.items():
                result = painters[name](r)
                if name == "cameras":
                    tiles = result
            panel_rects = rects
            if any(r.collidepoint(mouse) for r, _ in clickables):
                hovering = True  # over a button: hand cursor, no "expand" highlight
            elif pygame.mouse.get_focused():
                tile = next((r for _, r in tiles if r.collidepoint(mouse)), None)
                name = next((n for n, r in rects.items() if r.collidepoint(mouse)), None)
                if tile is not None:
                    hover_hint(screen, tile, "CLICK FOR ALL CAMERAS" if cam_focus else "CLICK TO ENLARGE")
                elif name is not None:
                    hover_hint(screen, rects[name])
                hovering = tile is not None or name is not None
        else:
            # Draw the one panel over the whole body, scaled up so text and graphics grow with it.
            base = U
            _, what = expanded
            source = rects[what]
            set_scale(base * max(1.0, min(1.8, full.w / source.w, full.h / source.h)))
            result = painters[what](full)
            tiles = result if what == "cameras" else []
            if any(r.collidepoint(mouse) for r, _ in clickables):
                hovering = True
            elif what == "cameras" and pygame.mouse.get_focused():
                tile = next((r for _, r in tiles if r.collidepoint(mouse)), None)
                if tile is not None:
                    hover_hint(screen, tile, "CLICK FOR ALL CAMERAS" if cam_focus else "CLICK TO ENLARGE")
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
