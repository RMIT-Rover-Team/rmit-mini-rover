# Pi camera broadcaster / listener

Two scripts, no dependencies beyond GStreamer and Python 3. They work with any mix of cameras: one Pi camera and two USB cameras, USB only, and so on.

- `camera_broadcaster.py` runs on the Raspberry Pi 4. It finds every Pi (CSI) camera and every USB camera and streams each one as H.264 over RTP/UDP on its own port. Ports count up from 5000: Pi cameras first, then USB cameras in USB-port order. For one Pi camera and two USB cameras that's 5000, 5001 and 5002.
- `camera_listener.py` runs on the MacBook. It listens on ports 5000-5007 and opens a window for each camera that is sending. Each window is labelled with the camera's port and name, for example `5001: usb 1.2 HD Webcam`.

Cameras are checked every few seconds. A camera plugged in later starts streaming on the next free port. A camera that is unplugged and plugged back into the same USB port gets its old port back. The broadcaster sends the camera list to the listener on port 4999, which is how the windows get their names.

The Pi 4's hardware encoder (`v4l2h264enc`) does the video compression. Each camera is its own `gst-launch-1.0` process, and the scripts restart any process that dies (glitch, etc.).

## Setup

**Raspberry Pi (Raspberry Pi OS Bookworm or later):**

```bash
sudo apt update
sudo apt install -y gstreamer1.0-tools gstreamer1.0-libcamera \
    gstreamer1.0-plugins-base gstreamer1.0-plugins-good gstreamer1.0-plugins-bad
```

**MacBook:**

```bash
brew install gstreamer
```

## Run

Find the laptop's address (or use `<name>.local`):

```bash
ipconfig getifaddr en0          # Wi-Fi IP on the Mac
```

On the laptop:

```bash
python3 camera_listener.py
```

On the Pi:

```bash
python3 camera_broadcaster.py --host 192.168.1.50
```

macOS may ask whether `gst-launch-1.0` and `python3` can accept incoming connections the first time. Choose Allow for both (`python3` receives the camera names).

## Options

| Flag | Where | Default | Meaning |
|---|---|---|---|
| `--host` | Pi | required | laptop IP/hostname |
| `--width --height --fps` | Pi | 1280 720 30 | applies to every camera |
| `--bitrate` | Pi | 3000000 | bits/s per camera |
| `--only pi\|usb` | Pi | both | stream only Pi cameras or only USB cameras |
| `--usb-device` | Pi | auto | use this device instead of auto-detecting, e.g. `/dev/video8`; repeat for more |
| `--base-port` | both | 5000 | first camera's port; must match on both sides |
| `--announce-port` | both | 4999 | camera-name port; must match on both sides |
| `--cameras` | laptop | 8 | how many ports to listen on from `--base-port` |
| `--latency` | laptop | 100 | jitter buffer (ms) |

## Tips for stability

- The Pi 4's hardware encoder handles about one 1080p30 stream's worth of video in total, which is roughly two 720p30 cameras. For three cameras, lower the load, for example `--fps 20` or `--width 960 --height 540`. If streams stutter or keep restarting, this is the first thing to try.
- Use Ethernet on the Pi if you can. Each stream is only about 3 Mbit/s, but Wi-Fi jitter is the main cause of glitches. If you must use Wi-Fi, raise `--latency` to 200 or more.
- Each USB camera must support MJPEG at the chosen size. Check with `v4l2-ctl -d /dev/video8 --list-formats-ext` (install `v4l-utils`). If it doesn't, lower `--width/--height` (for example 640 480).
- See what the Pi finds: `rpicam-hello --list-cameras` (Pi cameras) and `ls /dev/v4l/by-path/` (USB cameras have `-usb-` in the name).
- Test each kind alone first: `python3 camera_broadcaster.py --host <ip> --only pi`, then `--only usb`.
- Check the Pi pieces exist: `gst-inspect-1.0 libcamerasrc v4l2h264enc`.

## Start on boot (optional, on the Pi)

Save as `/etc/systemd/system/broadcaster.service` (adjust the paths, user and host), then run `sudo systemctl enable --now broadcaster`:

```ini
[Unit]
Description=Camera broadcaster
After=network-online.target
Wants=network-online.target

[Service]
User=pi
ExecStart=/usr/bin/python3 /home/pi/camera_broadcaster.py --host macbook.local
Restart=always

[Install]
WantedBy=multi-user.target
```
