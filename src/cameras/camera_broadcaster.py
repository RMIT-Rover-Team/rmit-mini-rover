#!/usr/bin/env python3
"""Raspberry Pi 4 camera broadcaster.

Finds every Pi (CSI/libcamera) camera and every USB camera, and streams each
one over RTP/UDP on its own port, counting up from --base-port (Pi cameras
first, then USB cameras by USB port). Each camera runs in its own gst-launch
process, so one failing never takes the others down. Cameras that are plugged
in later are picked up automatically, and a camera that is unplugged and
plugged back in gets its old port back.

Everything goes over the network as H.264, to keep network bandwidth low:

  camera H.264 -> sent as is (best: the camera has already done the encoding)
  camera MJPEG -> decoded on the Pi's CPU, encoded by the Pi's hardware encoder
  raw only     -> encoded by the Pi's hardware encoder

Pi cameras have no encoder of their own, so they also use the Pi's encoder.
The Pi's encoder only has room for about two 720p30 streams in total, so with
several cameras that aren't H.264, lower --width/--height/--fps. If a camera's
format keeps failing, it moves on to the next format the camera offers.

The camera -> port list is also sent to the listener on --announce-port, so
the listener can label each window.

    python3 camera_broadcaster.py --host macbook.local
    python3 camera_broadcaster.py --host 192.168.1.50 --only usb
"""
import argparse
import array
import ctypes
import fcntl
import glob
import json
import os
import re
import shlex
import signal
import socket
import struct
import subprocess
import sys
import threading
import time
from collections import namedtuple

p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
p.add_argument("--host", required=True, help="laptop IP or hostname to send to")
p.add_argument("--width", type=int, default=1280, help="largest width to ask cameras for")
p.add_argument("--height", type=int, default=720, help="largest height to ask cameras for")
p.add_argument("--fps", type=int, default=30, help="highest frame rate to ask cameras for")
p.add_argument("--bitrate", type=int, default=3_000_000, help="bits/s per camera the Pi encodes (default 3 Mbit/s)")
p.add_argument("--base-port", type=int, default=5000, help="first camera's port; the rest count up from here")
p.add_argument("--announce-port", type=int, default=4999, help="port the camera list is sent to")
p.add_argument("--usb-device", action="append", default=[],
               help="use this USB camera device instead of auto-detecting (repeat for more)")
p.add_argument("--only", choices=["pi", "usb"], help="stream just one kind of camera")
p.add_argument("--usb-mode", choices=["h264", "mjpeg", "raw"],
               help="use this format for every USB camera instead of picking the best one")
a = p.parse_args()

PI_RESCAN_SECONDS = 15  # how often to look for a Pi camera until one is found
QUICK_FAIL_SECONDS = 10  # a pipeline that fails sooner than this counts as not working
QUICK_FAILS_BEFORE_FALLBACK = 2
# A camera another program has open fails in every format, so this isn't a reason to fall back.
BUSY = re.compile(r"busy|already in use", re.IGNORECASE)
# Roughly what the Pi 4's H.264 encoder can do in total: one 1080p30 stream.
PI_ENCODER_PIXELS_PER_SECOND = 1920 * 1080 * 30

# One way of streaming a camera. pi_encodes is True when it uses the Pi's H.264 encoder.
Mode = namedtuple("Mode", "description build size pi_encodes")


def udp(port):
    return f"udpsink host={a.host} port={port} sync=false"


def pi_encode_and_send(port):
    """Pi hardware H.264 encode -> RTP. One keyframe per second so a late listener syncs fast."""
    return (
        f'v4l2h264enc extra-controls="controls,video_bitrate={a.bitrate},'
        f'h264_i_frame_period={a.fps},repeat_sequence_header=1" '
        f"! video/x-h264,level=(string)4 ! h264parse "
        f"! rtph264pay pt=96 config-interval=1 ! " + udp(port)
    )


def send_h264(port):
    """Camera's own H.264 -> RTP. SPS/PPS go with every keyframe, since the camera picks the keyframe interval."""
    return "h264parse config-interval=-1 ! rtph264pay pt=96 config-interval=-1 ! " + udp(port)


# ---- Finding cameras and what they can do ----

# Linux V4L2 ioctls, for asking a USB camera which formats and sizes it supports
# without needing v4l2-ctl installed.
VIDIOC_ENUM_FMT = 0xC0405602  # struct v4l2_fmtdesc, 64 bytes
VIDIOC_ENUM_FRAMESIZES = 0xC02C564A  # struct v4l2_frmsizeenum, 44 bytes
V4L2_BUF_TYPE_VIDEO_CAPTURE = 1
V4L2_FRMSIZE_TYPE_DISCRETE = 1
FOURCCS = {"H264": "h264", "MJPG": "mjpeg", "JPEG": "mjpeg", "YUYV": "raw"}


def usb_formats(device):
    """Return {format: [(width, height), ...]} for the formats in FOURCCS this camera supports.

    An empty size list means any size (stepwise/continuous sizes)."""
    formats = {}
    try:
        fd = os.open(device, os.O_RDWR | os.O_NONBLOCK)
    except OSError:
        return formats
    try:
        for index in range(64):
            desc = bytearray(struct.pack("II", index, V4L2_BUF_TYPE_VIDEO_CAPTURE) + bytes(56))
            try:
                fcntl.ioctl(fd, VIDIOC_ENUM_FMT, desc)
            except OSError:
                break  # no more formats
            fourcc = bytes(desc[44:48]).decode("ascii", "replace")
            fmt = FOURCCS.get(fourcc)
            if fmt is None or fmt in formats:
                continue
            sizes = []
            for size_index in range(256):
                size = array.array("I", [size_index, struct.unpack("I", desc[44:48])[0]] + [0] * 9)
                try:
                    fcntl.ioctl(fd, VIDIOC_ENUM_FRAMESIZES, size)
                except OSError:
                    break  # no more sizes
                if size[2] != V4L2_FRMSIZE_TYPE_DISCRETE:
                    sizes = []
                    break
                sizes.append((size[3], size[4]))
            formats[fmt] = sizes
    finally:
        os.close(fd)
    return formats


def pick_size(sizes):
    """Largest size that fits in --width x --height, else the camera's smallest."""
    if not sizes:
        return a.width, a.height
    fitting = [s for s in sizes if s[0] <= a.width and s[1] <= a.height]
    return max(fitting, key=lambda s: s[0] * s[1]) if fitting else min(sizes, key=lambda s: s[0] * s[1])


def usb_nodes(device):
    """All of a USB camera's video devices, its main one first.

    Many H.264 webcams (e.g. Sonix SN9C292 "292A" ones) put MJPEG on one device
    and H.264 on a second device, such as /dev/video0 and /dev/video2."""
    m = re.match(r"(.*-usb-\d+:[\d.]+:)", device)
    if not m:
        return [device]  # given with --usb-device: use just that one
    return sorted(glob.glob(glob.escape(m.group(1)) + "*-video-index*")) or [device]


def usb_modes(device):
    """Ways to stream this USB camera, best first."""
    formats = {}  # format -> (video device that offers it, sizes)
    for node in usb_nodes(device):
        for fmt, sizes in usb_formats(node).items():
            formats.setdefault(fmt, (node, sizes))
    if not formats:
        # Couldn't ask the camera (e.g. not a V4L2 device we can open): try everything.
        formats = {fmt: (device, []) for fmt in ("h264", "mjpeg", "raw")}
    if a.usb_mode:
        formats = {a.usb_mode: formats.get(a.usb_mode, (device, []))}
    # Asking for a frame rate range lets the camera use its highest rate up to --fps.
    rate = f"framerate=[1/1,{a.fps}/1]"
    modes = []
    # Each builder takes its device and size as default arguments so it keeps its own format's ones.
    if "h264" in formats:
        node, sizes = formats["h264"]
        w, h = pick_size(sizes)
        modes.append(Mode(f"camera H.264 from {os.path.realpath(node)}, sent as is",
                          lambda port, dev=shlex.quote(node), w=w, h=h:
                              f"v4l2src device={dev} ! video/x-h264,width={w},height={h},{rate} ! " + send_h264(port),
                          (w, h), False))
    if "mjpeg" in formats:
        node, sizes = formats["mjpeg"]
        w, h = pick_size(sizes)
        # Decoded on the CPU: the Pi's hardware JPEG decoder shares memory with the encoder and the
        # Pi camera, and running out of it stops all of them.
        modes.append(Mode(f"camera MJPEG from {os.path.realpath(node)}, encoded by the Pi",
                          lambda port, dev=shlex.quote(node), w=w, h=h:
                              f"v4l2src device={dev} ! image/jpeg,width={w},height={h},{rate} "
                              f"! jpegdec ! videoconvert ! " + pi_encode_and_send(port),
                          (w, h), True))
    if "raw" in formats:
        node, sizes = formats["raw"]
        w, h = pick_size(sizes)
        modes.append(Mode(f"raw from {os.path.realpath(node)}, encoded by the Pi",
                          lambda port, dev=shlex.quote(node), w=w, h=h:
                              f"v4l2src device={dev} ! video/x-raw,format=YUY2,width={w},height={h},{rate} "
                              f"! videoconvert ! " + pi_encode_and_send(port),
                          (w, h), True))
    return modes


def pi_modes(camera_name):
    # Name the camera explicitly: without it libcamerasrc opens the first camera
    # libcamera finds, which can be a USB webcam.
    name = shlex.quote(camera_name)
    return [Mode("encoded by the Pi",
                 lambda port: f"libcamerasrc camera-name={name} "
                              f"! video/x-raw,width={a.width},height={a.height},framerate={a.fps}/1,format=NV12 ! "
                              + pi_encode_and_send(port),
                 (a.width, a.height), True)]


def find_pi_cameras():
    """Return {libcamera camera id: label} for CSI cameras (USB cameras are skipped)."""
    for cmd in (["rpicam-hello", "--list-cameras"], ["libcamera-hello", "--list-cameras"], ["cam", "-l"]):
        try:
            out = subprocess.run(cmd, capture_output=True, text=True, timeout=15)
        except (FileNotFoundError, subprocess.TimeoutExpired):
            continue
        cameras = {}
        # rpicam-hello: "0 : imx708 [4608x2592 ...] (/base/soc/i2c0mux/i2c@1/imx708@1a)"
        # cam -l:       "1: 'imx708' (/base/soc/i2c0mux/i2c@1/imx708@1a)"
        for line in (out.stdout + out.stderr).splitlines():
            m = re.match(r"\s*\d+\s*:\s*'?([\w-]+)'?.*\((/[^)]+)\)", line)
            if m and "usb" not in m.group(2):
                cameras[m.group(2)] = f"pi {m.group(1)}"
        return cameras
    return {}


def find_usb_cameras():
    """Return {device path: label} for USB cameras."""
    if a.usb_device:
        return {dev: f"usb {dev}" for dev in a.usb_device}
    cameras = {}
    seen_ports = set()
    # by-path names are unique per USB port (by-id names clash for two identical
    # webcams), and only real USB cameras have "-usb-" in them.
    for dev in sorted(glob.glob("/dev/v4l/by-path/*-usb-*-video-index0")):
        m = re.search(r"-usb-\d+:([\d.]+):", dev)
        usb_port = m.group(1) if m else "?"
        if m and m.group(0) in seen_ports:
            continue  # another device of a camera already listed (see usb_nodes)
        seen_ports.add(m.group(0) if m else dev)
        try:
            with open(f"/sys/class/video4linux/{os.path.basename(os.path.realpath(dev))}/name") as f:
                product = f.read().strip()
        except OSError:
            product = "camera"
        cameras[dev] = f"usb {usb_port} {product}"
    return cameras


# ---- Running the cameras ----

def die_with_parent():
    """Run in each gst-launch child: if this script dies, even with kill -9, the kernel stops the child
    too, so a crashed broadcaster never leaves cameras open and "busy" for the next run."""
    PR_SET_PDEATHSIG = 1
    try:
        ctypes.CDLL(None).prctl(PR_SET_PDEATHSIG, signal.SIGTERM)
    except (OSError, AttributeError):
        pass  # not Linux


def other_camera_users():
    """Return ["pid command", ...] for other programs that have a camera device open."""
    ours = {os.getpid()} | {c.proc.pid for c in cameras.values() if c.proc is not None}
    users = []
    for fd_dir in glob.glob("/proc/[0-9]*/fd"):
        pid = int(fd_dir.split("/")[2])
        if pid in ours:
            continue
        try:
            if not any(re.match(r"/dev/(video|media)\d+$", os.readlink(f"{fd_dir}/{fd}")) for fd in os.listdir(fd_dir)):
                continue
            with open(f"/proc/{pid}/cmdline", "rb") as f:
                command = f.read().replace(b"\0", b" ").decode(errors="replace").strip()
        except OSError:
            continue  # exited, or not ours to look at
        users.append(f"{pid} {command[:100]}")
    return users


def warn_about_other_camera_users():
    users = other_camera_users()
    if users:
        print("These programs already have cameras open, so those cameras will be busy:\n  "
              + "\n  ".join(users)
              + "\nIf it's an old broadcaster, stop it with: pkill -f camera_broadcaster; pkill gst-launch-1.0")
    return bool(users)


class Camera:
    """One camera's process, plus which of its modes it is on."""

    def __init__(self, key, label, modes, port):
        self.key, self.label, self.modes, self.port = key, label, modes, port
        self.mode = 0  # index into modes
        self.quick_fails = 0
        self.proc = None
        self.started = 0.0
        self.failed_at = None  # when the current run printed its first error or exited
        self.busy = False  # gst-launch said the camera is in use by another program

    def current(self):
        return self.modes[self.mode]

    def describe(self):
        w, h = self.current().size
        return f"{self.label} ({self.current().description}, {w}x{h})"

    def pi_encoder_load(self):
        """Pixels per second this camera puts through the Pi's H.264 encoder."""
        w, h = self.current().size
        return w * h * a.fps if self.current().pi_encodes else 0

    def running(self):
        return self.proc is not None and self.proc.poll() is None

    def start(self):
        if self.proc is not None and self.busy:
            print(f"[{self.port}] {self.label} is in use by another program, retrying")
        elif self.proc is not None:
            # Time it from start to its first error, not to when the main loop noticed: gst-launch
            # can take seconds to shut down after an error, and the loop only checks every few seconds.
            failed_at = self.failed_at if self.failed_at is not None else time.monotonic()
            if failed_at - self.started < QUICK_FAIL_SECONDS:
                self.quick_fails += 1
            else:
                self.quick_fails = 0  # it worked for a while, so this format is fine
            print(f"[{self.port}] {self.describe()} exited with code {self.proc.returncode}, restarting")
            if self.quick_fails >= QUICK_FAILS_BEFORE_FALLBACK and self.mode + 1 < len(self.modes):
                self.mode += 1
                self.quick_fails = 0
                print(f"[{self.port}] falling back to {self.current().description}")
        else:
            print(f"[{self.port}] {self.describe()} starting")
        self.started = time.monotonic()
        self.failed_at = None
        self.busy = False
        self.proc = subprocess.Popen(["gst-launch-1.0", "-q"] + shlex.split(self.current().build(self.port)),
                                     stderr=subprocess.PIPE, text=True, errors="replace",
                                     preexec_fn=die_with_parent)
        threading.Thread(target=self.watch_errors, args=(self.proc,), daemon=True).start()

    def watch_errors(self, proc):
        """Pass gst-launch's errors through to the terminal, noting when it failed and if the camera is busy."""
        for line in proc.stderr:
            sys.stderr.write(line)
            if proc is not self.proc:
                continue  # an old run's last lines; don't mark the new run
            if line.startswith("ERROR") and self.failed_at is None:
                self.failed_at = time.monotonic()
            if BUSY.search(line):
                self.busy = True
        if proc is self.proc and self.failed_at is None:
            self.failed_at = time.monotonic()  # exited without printing an error

    def stop(self):
        if self.proc is not None:
            self.proc.terminate()


ports = {}  # camera key -> port, kept for the whole run so a replugged camera gets its old port
cameras = {}  # camera key -> Camera, for cameras that are plugged in
announce = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)


def port_for(key):
    if key not in ports:
        used = set(ports.values())
        ports[key] = next(port for port in range(a.base_port, a.base_port + 1000) if port not in used)
    return ports[key]


def stop(*_):
    for camera in cameras.values():
        camera.stop()
    sys.exit(0)


signal.signal(signal.SIGINT, stop)
signal.signal(signal.SIGTERM, stop)
signal.signal(signal.SIGHUP, stop)  # SSH session closed

print(f"Streaming cameras to {a.host} from port {a.base_port} up (Ctrl-C to stop)")
warn_about_other_camera_users()
pi_cameras, last_pi_scan = {}, 0.0
unusable = set()  # cameras with no format we can stream, already reported
waiting = False
warned_busy = False
warned_overloaded = False
while True:
    # Pi cameras can't be plugged in while running, so stop looking once one is found.
    # (Listing them starts libcamera, which also complains while a Pi camera is streaming.)
    if a.only != "usb" and not pi_cameras and time.monotonic() - last_pi_scan > PI_RESCAN_SECONDS:
        pi_cameras, last_pi_scan = find_pi_cameras(), time.monotonic()
    usb_cameras = find_usb_cameras() if a.only != "pi" else {}
    found = {**{key: (label, pi_modes) for key, label in pi_cameras.items()},
             **{key: (label, usb_modes) for key, label in usb_cameras.items()}}

    unusable &= set(found)  # forget unplugged ones, so a different camera in that port is tried
    for key in list(cameras):
        if key not in found:
            print(f"[{ports[key]}] {cameras[key].label} unplugged, stopping")
            cameras.pop(key).stop()

    for key, (label, find_modes) in found.items():
        if key in unusable:
            continue
        if key not in cameras:
            # Only ask a camera what it supports when it first appears.
            modes = find_modes(key)
            if not modes:
                print(f"{label} has no format this script can stream, skipping")
                unusable.add(key)
                continue
            cameras[key] = Camera(key, label, modes, port_for(key))
        camera = cameras[key]
        if not camera.running():
            camera.start()

    # Say who has the cameras open the first time one turns out busy.
    if not warned_busy and any(c.busy for c in cameras.values()):
        warned_busy = warn_about_other_camera_users()

    load = sum(c.pi_encoder_load() for c in cameras.values())
    if load > PI_ENCODER_PIXELS_PER_SECOND and not warned_overloaded:
        print(f"Warning: the cameras the Pi encodes need about {load / PI_ENCODER_PIXELS_PER_SECOND:.1f}x "
              f"what its H.264 encoder can do. Lower --width/--height/--fps if streams stutter "
              f"(e.g. --width 640 --height 480).")
    warned_overloaded = load > PI_ENCODER_PIXELS_PER_SECOND

    if not cameras and not waiting:
        print("No cameras found, waiting for one to be plugged in")
    waiting = not cameras

    message = json.dumps({"cameras": {str(c.port): {"label": c.label} for c in cameras.values()}})
    try:
        announce.sendto(message.encode(), (a.host, a.announce_port))
    except OSError:
        pass  # host not reachable yet; the video udpsinks will retry too
    time.sleep(3)
