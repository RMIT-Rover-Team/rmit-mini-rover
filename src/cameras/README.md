# Pi camera broadcaster / listener

Two scripts, no dependencies beyond GStreamer and Python 3.

- `broadcaster.py` runs on the Raspberry Pi 4. It streams the Pi camera and a USB camera as H.264 over RTP/UDP (port 5000 = Pi camera, 5001 = USB camera).
- `listener.py` runs on the MacBook. It shows both streams, one window each.

The Pi 4's hardware encoder (`v4l2h264enc`) does the video compression, so two 720p30 streams use little CPU. Each camera is its own `gst-launch-1.0` process, and the scripts restart any process that dies (camera unplugged, glitch, etc.).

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
python3 listener.py
```

On the Pi:

```bash
python3 broadcaster.py --host 192.168.1.50
```

macOS may ask whether `gst-launch-1.0` can accept incoming connections the first time. Choose Allow.

## Options

| Flag | Where | Default | Meaning |
|---|---|---|---|
| `--host` | Pi | required | laptop IP/hostname |
| `--width --height --fps` | Pi | 1280 720 30 | applies to both cameras |
| `--bitrate` | Pi | 3000000 | bits/s per camera |
| `--only pi\|usb` | Pi | both | stream a single camera |
| `--usb-device` | Pi | auto | e.g. `/dev/video8` |
| `--pi-port --usb-port` | both | 5000 / 5001 | must match on both sides |
| `--latency` | laptop | 100 | jitter buffer (ms) |

## Tips for stability

- Use Ethernet on the Pi if you can. Two streams are only about 6 Mbit/s, but Wi-Fi jitter is the main cause of glitches. If you must use Wi-Fi, raise `--latency` to 200 or more.
- The USB camera must support MJPEG at the chosen size. Check with `v4l2-ctl -d /dev/video8 --list-formats-ext` (install `v4l-utils`). If it doesn't, lower `--width/--height` (for example 640 480).
- Test each camera alone first: `python3 broadcaster.py --host <ip> --only pi`, then `--only usb`.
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
ExecStart=/usr/bin/python3 /home/pi/broadcaster.py --host macbook.local
Restart=always

[Install]
WantedBy=multi-user.target
```
