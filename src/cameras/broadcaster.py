#!/usr/bin/env python3
"""Raspberry Pi 4 camera broadcaster.

Streams the Pi camera (libcamera) and a USB camera as H.264 over RTP/UDP.
Each camera runs in its own gst-launch process, so one failing never takes
the other down; a crashed or unplugged camera is retried automatically.

    python3 broadcaster.py --host macbook.local
    python3 broadcaster.py --host 192.168.1.50 --only usb
"""
import argparse
import glob
import shlex
import signal
import subprocess
import sys
import time

p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
p.add_argument("--host", required=True, help="laptop IP or hostname to send to")
p.add_argument("--width", type=int, default=1280)
p.add_argument("--height", type=int, default=720)
p.add_argument("--fps", type=int, default=30)
p.add_argument("--bitrate", type=int, default=3_000_000, help="bits/s per camera (default 3 Mbit/s)")
p.add_argument("--pi-port", type=int, default=5000)
p.add_argument("--usb-port", type=int, default=5001)
p.add_argument("--usb-device", help="USB camera device (default: auto-detect)")
p.add_argument("--only", choices=["pi", "usb"], help="stream just one camera")
a = p.parse_args()


def encode_and_send(port):
    """Hardware H.264 encode -> RTP -> UDP. One keyframe per second so a late listener syncs fast."""
    return (
        f'v4l2h264enc extra-controls="controls,video_bitrate={a.bitrate},'
        f'h264_i_frame_period={a.fps},repeat_sequence_header=1" '
        f"! video/x-h264,level=(string)4 ! h264parse "
        f"! rtph264pay pt=96 config-interval=1 "
        f"! udpsink host={a.host} port={port} sync=false"
    )


def pi_pipeline():
    return (
        f"libcamerasrc ! video/x-raw,width={a.width},height={a.height},"
        f"framerate={a.fps}/1,format=NV12 ! " + encode_and_send(a.pi_port)
    )


def usb_pipeline():
    # /dev/v4l/by-id/usb-* only matches real USB cameras (not the Pi's own camera nodes).
    dev = a.usb_device or next(iter(sorted(glob.glob("/dev/v4l/by-id/usb-*-video-index0"))), None)
    if dev is None:
        return None
    # USB 2.0 can't carry raw 720p30, so ask the camera for MJPEG and decode it here.
    return (
        f"v4l2src device={dev} ! image/jpeg,width={a.width},height={a.height},"
        f"framerate={a.fps}/1 ! jpegdec ! videoconvert ! video/x-raw,format=I420 ! "
        + encode_and_send(a.usb_port)
    )


cameras = {"pi": pi_pipeline, "usb": usb_pipeline}
if a.only:
    cameras = {a.only: cameras[a.only]}

procs = {}
waiting = set()


def stop(*_):
    for proc in procs.values():
        proc.terminate()
    sys.exit(0)


signal.signal(signal.SIGINT, stop)
signal.signal(signal.SIGTERM, stop)

print(f"Streaming {', '.join(cameras)} to {a.host} (Ctrl-C to stop)")
while True:
    for name, build in cameras.items():
        proc = procs.get(name)
        if proc is not None and proc.poll() is None:
            continue  # still running
        if proc is not None:
            print(f"[{name}] exited with code {proc.returncode}, restarting")
        pipeline = build()
        if pipeline is None:
            if name not in waiting:
                print(f"[{name}] camera not found, waiting for it to be plugged in")
                waiting.add(name)
            continue
        waiting.discard(name)
        print(f"[{name}] starting")
        procs[name] = subprocess.Popen(["gst-launch-1.0", "-q"] + shlex.split(pipeline))
    time.sleep(3)
