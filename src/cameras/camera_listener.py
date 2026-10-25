#!/usr/bin/env python3
"""Camera listener (MacBook / any laptop with GStreamer).

Receives the RTP/H.264 streams from camera_broadcaster.py and shows each in
its own window. It listens on --cameras ports counting up from --base-port, so
it works with any number of cameras; a window opens when its camera starts
sending. The broadcaster also announces which camera is on which port, and
each window is labelled with that name. Start it before or after the
broadcaster; order doesn't matter.

    python3 camera_listener.py
    python3 camera_listener.py --cameras 3 --latency 200
"""
import argparse
import json
import shlex
import signal
import socket
import subprocess
import sys

p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
p.add_argument("--base-port", type=int, default=5000, help="must match the broadcaster's --base-port")
p.add_argument("--cameras", type=int, default=8, help="how many ports to listen on, from --base-port up")
p.add_argument("--announce-port", type=int, default=4999, help="must match the broadcaster's --announce-port")
p.add_argument("--latency", type=int, default=100, help="jitter buffer in ms; raise on flaky Wi-Fi")
a = p.parse_args()

CAPS = "application/x-rtp,media=video,encoding-name=H264,payload=96,clock-rate=90000"
CAN_LABEL = subprocess.run(["gst-inspect-1.0", "textoverlay"], capture_output=True).returncode == 0


def pipeline(port, label):
    overlay = ""
    if label and CAN_LABEL:
        overlay = (f"! textoverlay text={shlex.quote(f'{port}: {label}')} "
                   f'valignment=top halignment=left font-desc="Sans 16" ! videoconvert ')
    return (
        f'udpsrc port={port} caps="{CAPS}" '
        f"! rtpjitterbuffer latency={a.latency} drop-on-latency=true "
        f"! rtph264depay ! h264parse ! decodebin ! videoconvert "
        f"{overlay}! autovideosink sync=false"
    )


def parse_announcement(data):
    """Return {port: label} from a broadcaster announcement."""
    # Older broadcasters sent just the label for each port; newer ones send {"label": ...}.
    return {int(port): info if isinstance(info, str) else info["label"]
            for port, info in json.loads(data)["cameras"].items()}


ports = range(a.base_port, a.base_port + a.cameras)
labels = {port: None for port in ports}  # latest name the broadcaster announced for each port
procs = {}  # port -> (gst-launch process, label it was started with)
warned = set()  # announced ports outside the listened range, already reported


def stop(*_):
    for proc, _ in procs.values():
        proc.terminate()
    sys.exit(0)


signal.signal(signal.SIGINT, stop)
signal.signal(signal.SIGTERM, stop)

announcements = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
announcements.bind(("", a.announce_port))
announcements.settimeout(2)

print(f"Listening on UDP ports {ports.start}-{ports.stop - 1}. Ctrl-C to quit.")
if not CAN_LABEL:
    print("textoverlay not available, windows won't be labelled")
while True:
    try:
        data, _ = announcements.recvfrom(65536)
        announced = parse_announcement(data)
        for port in ports:
            labels[port] = announced.get(port)
        for port, label in announced.items():
            if port not in labels and port not in warned:
                print(f"[{port}] {label} is outside the listened ports, raise --cameras")
                warned.add(port)
    except socket.timeout:
        pass
    except (ValueError, KeyError, AttributeError, TypeError):
        print("Ignoring a malformed camera announcement")

    for port in ports:
        proc, label = procs.get(port, (None, None))
        if proc is not None and proc.poll() is None:
            if label == labels[port]:
                continue  # still running with the right label
            # Camera changed or was unplugged: restart so the window gets the new
            # label, or closes instead of freezing on the last frame.
            proc.terminate()
            proc.wait()
        elif proc is not None:
            print(f"[{port}] exited with code {proc.returncode}, restarting")
        if labels[port] != label:
            print(f"[{port}] {labels[port] or 'no camera'}")
        procs[port] = (subprocess.Popen(["gst-launch-1.0", "-q"] + shlex.split(pipeline(port, labels[port]))),
                       labels[port])
