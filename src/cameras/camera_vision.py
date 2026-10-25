#!/usr/bin/env python3
"""Object detection on the camera streams (runs on the laptop).

Does the same job as camera_listener.py, but decodes every stream into
Python and runs a YOLO object detector on it, drawing the detected objects on
each camera's window. Use it instead of camera_listener.py (both can't listen
on the same ports at once). All the compute happens here; the Pi only streams.

Like the listener it works with any number of cameras: it listens on --cameras
ports from --base-port up and labels each window with the camera name the
broadcaster announces. Whenever the objects a camera sees change, they are
printed, e.g. "[5001] usb 1.2 HD Webcam: 2 person, cup".

    python3 camera_vision.py
    python3 camera_vision.py --model yolo26s.pt --conf 0.4 --classes person bottle

Needs: pip install -r requirements-vision.txt. The model weights are
downloaded the first time a model is used. Press q in a window to quit.
"""
import argparse
import json
import shlex
import signal
import socket
import subprocess
import sys
import threading
import time
from collections import Counter

import cv2
import numpy as np
import torch
from ultralytics import YOLO

p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
p.add_argument("--base-port", type=int, default=5000, help="must match the broadcaster's --base-port")
p.add_argument("--cameras", type=int, default=8, help="how many ports to listen on, from --base-port up")
p.add_argument("--announce-port", type=int, default=4999, help="must match the broadcaster's --announce-port")
p.add_argument("--latency", type=int, default=100, help="jitter buffer in ms; raise on flaky Wi-Fi")
p.add_argument("--width", type=int, default=1280, help="frames are scaled to this size before detection")
p.add_argument("--height", type=int, default=720)
p.add_argument("--model", default="yolo26n.pt", help="any Ultralytics model, e.g. yolo26s.pt (slower, more accurate)")
p.add_argument("--conf", type=float, default=0.35, help="minimum confidence to report an object")
p.add_argument("--classes", nargs="+", help="only detect these classes, e.g. person bottle")
p.add_argument("--device", help="mps, cuda or cpu (default: the fastest available)")
a = p.parse_args()

CAPS = "application/x-rtp,media=video,encoding-name=H264,payload=96,clock-rate=90000"
FRAME_BYTES = a.width * a.height * 3
STALE_SECONDS = 3  # close a camera's window when no frame has arrived for this long


def pipeline(port):
    # Decode, then hand fixed-size BGR frames to Python on stdout. Borders are
    # added rather than stretching cameras with a different aspect ratio.
    return (
        f'udpsrc port={port} caps="{CAPS}" '
        f"! rtpjitterbuffer latency={a.latency} drop-on-latency=true "
        f"! rtph264depay ! h264parse ! decodebin ! videoconvert ! videoscale add-borders=true "
        f"! video/x-raw,format=BGR,width={a.width},height={a.height},pixel-aspect-ratio=1/1 "
        f"! fdsink fd=1 sync=false"
    )


class Camera:
    """Receives one port's stream on a background thread and keeps only the newest frame."""

    def __init__(self, port):
        self.port = port
        self.label = None  # name the broadcaster announced, if any
        self.frame = None
        self.frame_time = 0.0
        self.fresh = False  # True when frame hasn't been run through the detector yet
        self.lock = threading.Lock()
        self.proc = None
        threading.Thread(target=self.receive, daemon=True).start()

    def receive(self):
        while running:
            self.proc = subprocess.Popen(["gst-launch-1.0", "-q"] + shlex.split(pipeline(self.port)),
                                         stdout=subprocess.PIPE)
            while running:
                data = self.proc.stdout.read(FRAME_BYTES)
                if len(data) < FRAME_BYTES:
                    break  # gst-launch exited
                frame = np.frombuffer(data, np.uint8).reshape(a.height, a.width, 3)
                with self.lock:
                    self.frame, self.frame_time, self.fresh = frame, time.monotonic(), True
            self.proc.wait()
            if running:
                print(f"[{self.port}] exited with code {self.proc.returncode}, restarting")
                time.sleep(2)

    def take_fresh_frame(self):
        with self.lock:
            if not self.fresh:
                return None
            self.fresh = False
            return self.frame

    def name(self):
        return f"{self.port}: {self.label}" if self.label else str(self.port)


def pick_device():
    if a.device:
        return a.device
    if torch.backends.mps.is_available():
        return "mps"  # Apple Silicon GPU
    if torch.cuda.is_available():
        return "cuda"
    return "cpu"


def listen_for_announcements():
    """Keep each camera's label up to date from the broadcaster's camera list."""
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(("", a.announce_port))
    while running:
        data, _ = sock.recvfrom(65536)
        try:
            # Older broadcasters sent just the label for each port; newer ones send {"label": ...}.
            announced = {int(port): info if isinstance(info, str) else info["label"]
                         for port, info in json.loads(data)["cameras"].items()}
        except (ValueError, KeyError, AttributeError, TypeError):
            print("Ignoring a malformed camera announcement")
            continue
        for camera in cameras:
            camera.label = announced.get(camera.port)


def describe(result):
    counts = Counter(result.names[int(c)] for c in result.boxes.cls)
    return ", ".join(f"{n} {name}" if n > 1 else name for name, n in sorted(counts.items())) or "nothing"


def stop(*_):
    global running
    running = False
    for camera in cameras:
        if camera.proc is not None:
            camera.proc.terminate()
    cv2.destroyAllWindows()
    sys.exit(0)


device = pick_device()
model = YOLO(a.model)
class_ids = None
if a.classes:
    by_name = {name: i for i, name in model.names.items()}
    unknown = [c for c in a.classes if c not in by_name]
    if unknown:
        sys.exit(f"Unknown classes {unknown}. This model knows: {', '.join(model.names.values())}")
    class_ids = [by_name[c] for c in a.classes]

running = True
cameras = [Camera(port) for port in range(a.base_port, a.base_port + a.cameras)]
threading.Thread(target=listen_for_announcements, daemon=True).start()
signal.signal(signal.SIGINT, stop)
signal.signal(signal.SIGTERM, stop)

print(f"Detecting with {a.model} on {device}, listening on UDP ports "
      f"{a.base_port}-{a.base_port + a.cameras - 1}. Press q in a window or Ctrl-C to quit.")
open_windows = {}  # camera -> window title shown
last_seen = {}  # camera -> last printed description
while True:
    batch = [(camera, frame) for camera in cameras if (frame := camera.take_fresh_frame()) is not None]
    if batch:
        # One batched call for every camera with a new frame keeps the GPU busy and the latency low.
        results = model([frame for _, frame in batch], device=device, conf=a.conf,
                        classes=class_ids, verbose=False)
        for (camera, _), result in zip(batch, results):
            cv2.imshow(str(camera.port), result.plot())
            if open_windows.get(camera) != camera.name():
                cv2.setWindowTitle(str(camera.port), camera.name())
                open_windows[camera] = camera.name()
            seen = describe(result)
            if last_seen.get(camera) != seen:
                print(f"[{camera.name()}] {seen}")
                last_seen[camera] = seen

    for camera in list(open_windows):
        if time.monotonic() - camera.frame_time > STALE_SECONDS:
            cv2.destroyWindow(str(camera.port))  # camera stopped or was unplugged
            del open_windows[camera]
            last_seen.pop(camera, None)

    if cv2.waitKey(1 if batch else 10) & 0xFF == ord("q"):
        stop()
