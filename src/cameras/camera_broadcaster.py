#!/usr/bin/env python3
"""Raspberry Pi 4 camera broadcaster.

Finds every Pi (CSI/libcamera) camera and every USB camera, and streams each
one as H.264 over RTP/UDP on its own port, counting up from --base-port
(Pi cameras first, then USB cameras by USB port). Each camera runs in its own
gst-launch process, so one failing never takes the others down. Cameras that
are plugged in later are picked up automatically, and a camera that is
unplugged and plugged back in gets its old port back.

The camera -> port list is also sent to the listener on --announce-port, so
the listener can label each window.

    python3 camera_broadcaster.py --host macbook.local
    python3 camera_broadcaster.py --host 192.168.1.50 --only usb
"""
import argparse
import glob
import json
import os
import re
import shlex
import signal
import socket
import subprocess
import sys
import time

p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
p.add_argument("--host", required=True, help="laptop IP or hostname to send to")
p.add_argument("--width", type=int, default=1280)
p.add_argument("--height", type=int, default=720)
p.add_argument("--fps", type=int, default=30)
p.add_argument("--bitrate", type=int, default=3_000_000, help="bits/s per camera (default 3 Mbit/s)")
p.add_argument("--base-port", type=int, default=5000, help="first camera's port; the rest count up from here")
p.add_argument("--announce-port", type=int, default=4999, help="port the camera list is sent to")
p.add_argument("--usb-device", action="append", default=[],
               help="use this USB camera device instead of auto-detecting (repeat for more)")
p.add_argument("--only", choices=["pi", "usb"], help="stream just one kind of camera")
a = p.parse_args()

PI_RESCAN_SECONDS = 15  # listing Pi cameras starts libcamera, so don't do it every loop


def encode_and_send(port):
    """Hardware H.264 encode -> RTP -> UDP. One keyframe per second so a late listener syncs fast."""
    return (
        f'v4l2h264enc extra-controls="controls,video_bitrate={a.bitrate},'
        f'h264_i_frame_period={a.fps},repeat_sequence_header=1" '
        f"! video/x-h264,level=(string)4 ! h264parse "
        f"! rtph264pay pt=96 config-interval=1 "
        f"! udpsink host={a.host} port={port} sync=false"
    )


def pi_pipeline(camera_name, port):
    # Name the camera explicitly: without it libcamerasrc opens the first camera
    # libcamera finds, which can be a USB webcam.
    return (
        f"libcamerasrc camera-name={shlex.quote(camera_name)} "
        f"! video/x-raw,width={a.width},height={a.height},framerate={a.fps}/1,format=NV12 ! "
        + encode_and_send(port)
    )


def usb_pipeline(device, port):
    # USB 2.0 can't carry raw 720p30, so ask the camera for MJPEG and decode it here.
    return (
        f"v4l2src device={shlex.quote(device)} ! image/jpeg,width={a.width},height={a.height},"
        f"framerate={a.fps}/1 ! jpegdec ! videoconvert ! video/x-raw,format=I420 ! "
        + encode_and_send(port)
    )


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
    # by-path names are unique per USB port (by-id names clash for two identical
    # webcams), and only real USB cameras have "-usb-" in them.
    for dev in sorted(glob.glob("/dev/v4l/by-path/*-usb-*-video-index0")):
        m = re.search(r"-usb-\d+:([\d.]+):", dev)
        usb_port = m.group(1) if m else "?"
        try:
            with open(f"/sys/class/video4linux/{os.path.basename(os.path.realpath(dev))}/name") as f:
                product = f.read().strip()
        except OSError:
            product = "camera"
        cameras[dev] = f"usb {usb_port} {product}"
    return cameras


ports = {}  # camera key -> port, kept for the whole run so a replugged camera gets its old port
procs = {}  # camera key -> gst-launch process
announce = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)


def port_for(key):
    if key not in ports:
        used = set(ports.values())
        ports[key] = next(port for port in range(a.base_port, a.base_port + 1000) if port not in used)
    return ports[key]


def stop(*_):
    for proc in procs.values():
        proc.terminate()
    sys.exit(0)


signal.signal(signal.SIGINT, stop)
signal.signal(signal.SIGTERM, stop)

print(f"Streaming cameras to {a.host} from port {a.base_port} up (Ctrl-C to stop)")
pi_cameras, last_pi_scan = {}, 0.0
waiting = False
while True:
    if a.only != "usb" and time.monotonic() - last_pi_scan > PI_RESCAN_SECONDS:
        pi_cameras, last_pi_scan = find_pi_cameras(), time.monotonic()
    usb_cameras = find_usb_cameras() if a.only != "pi" else {}

    cameras = {}  # key -> (label, pipeline builder)
    for key, label in pi_cameras.items():
        cameras[key] = (label, pi_pipeline)
    for key, label in usb_cameras.items():
        cameras[key] = (label, usb_pipeline)

    for key in list(procs):
        if key not in cameras:
            print(f"[{ports[key]}] camera unplugged, stopping")
            procs.pop(key).terminate()

    for key, (label, build) in cameras.items():
        port = port_for(key)
        proc = procs.get(key)
        if proc is not None and proc.poll() is None:
            continue  # still running
        if proc is not None:
            print(f"[{port}] {label} exited with code {proc.returncode}, restarting")
        else:
            print(f"[{port}] {label} starting")
        procs[key] = subprocess.Popen(["gst-launch-1.0", "-q"] + shlex.split(build(key, port)))

    if not cameras and not waiting:
        print("No cameras found, waiting for one to be plugged in")
    waiting = not cameras

    message = json.dumps({"cameras": {str(ports[key]): label for key, (label, _) in cameras.items()}})
    try:
        announce.sendto(message.encode(), (a.host, a.announce_port))
    except OSError:
        pass  # host not reachable yet; the video udpsinks will retry too
    time.sleep(3)
