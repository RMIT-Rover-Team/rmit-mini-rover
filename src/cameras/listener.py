#!/usr/bin/env python3
"""Camera listener (MacBook / any laptop with GStreamer).

Receives the two RTP/H.264 streams from broadcaster.py and shows each in its
own window. Start it before or after the broadcaster; order doesn't matter.

    python3 listener.py
"""
import argparse
import shlex
import signal
import subprocess
import sys
import time

p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
p.add_argument("--pi-port", type=int, default=5000)
p.add_argument("--usb-port", type=int, default=5001)
p.add_argument("--latency", type=int, default=100, help="jitter buffer in ms; raise on flaky Wi-Fi")
a = p.parse_args()

CAPS = "application/x-rtp,media=video,encoding-name=H264,payload=96,clock-rate=90000"


def pipeline(port):
    return (
        f'udpsrc port={port} caps="{CAPS}" '
        f"! rtpjitterbuffer latency={a.latency} drop-on-latency=true "
        f"! rtph264depay ! h264parse ! decodebin ! videoconvert "
        f"! autovideosink sync=false"
    )


ports = {"pi": a.pi_port, "usb": a.usb_port}
procs = {}


def stop(*_):
    for proc in procs.values():
        proc.terminate()
    sys.exit(0)


signal.signal(signal.SIGINT, stop)
signal.signal(signal.SIGTERM, stop)

print(f"Listening on UDP ports {a.pi_port} (pi) and {a.usb_port} (usb). Ctrl-C to quit.")
while True:
    for name, port in ports.items():
        proc = procs.get(name)
        if proc is not None and proc.poll() is None:
            continue
        if proc is not None:
            print(f"[{name}] exited with code {proc.returncode}, restarting")
        procs[name] = subprocess.Popen(["gst-launch-1.0", "-q"] + shlex.split(pipeline(port)))
    time.sleep(2)
