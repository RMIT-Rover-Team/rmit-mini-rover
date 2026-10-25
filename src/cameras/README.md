# Pi camera broadcaster / listener

Two scripts, no dependencies beyond GStreamer and Python 3. They work with any mix of cameras: one Pi camera and two USB cameras, USB only, and so on.

- `camera_broadcaster.py` runs on the Raspberry Pi 4. It finds every Pi (CSI) camera and every USB camera and streams each one as H.264 over RTP/UDP on its own port. Ports count up from 5000: Pi cameras first, then USB cameras in USB-port order. For one Pi camera and two USB cameras that's 5000, 5001 and 5002.
- `camera_listener.py` runs on the MacBook. It listens on ports 5000-5007 and opens a window for each camera that is sending. Each window is labelled with the camera's port and name, for example `5001: usb 1.2 HD Webcam`.

Cameras are checked every few seconds. A camera plugged in later starts streaming on the next free port. A camera that is unplugged and plugged back into the same USB port gets its old port back. The broadcaster sends the camera list to the listener on port 4999, which is how the windows get their names.

Each camera is its own `gst-launch-1.0` process, and the scripts restart any process that dies (glitch, etc.).

### How each camera is sent

Network bandwidth is the tight resource, so every camera goes over the network as H.264, which is about 5-10x smaller than MJPEG. Any encoding happens on the Pi, never on the laptop:

| Camera gives | What the Pi does | Uses the Pi's encoder |
|---|---|---|
| H.264 | sends it as is (the camera already did the encoding) | no |
| MJPEG | decodes it on the CPU, then encodes it to H.264 in hardware | yes |
| raw only | encodes it to H.264 in hardware | yes |

H.264 is used when a camera has it, then MJPEG, then raw. Pi (CSI) cameras have no encoder of their own, so they also use the Pi's. Each H.264 stream is only about 2-4 Mbit/s at 720p30.

The Pi's hardware encoder only has room for about one 1080p30 stream's worth of video in total, roughly two 720p30 or six 640x480 cameras. With several cameras that aren't H.264, use a smaller size, e.g. `--width 640 --height 480`. If the cameras the Pi encodes add up to more than it can handle, a warning is printed. MJPEG is decoded on the CPU rather than the Pi's hardware JPEG decoder, because that decoder shares memory with the encoder and the Pi camera, and running out of it made all of them fail.

Each camera's line shows what it's doing, e.g. `[5002] usb 1.2 292A-AR0230: USB Camera (camera H.264 from /dev/video4, sent as is, 1280x720) starting`. If a camera keeps failing in one format, it moves on to the next format it offers.

Many H.264 webcams put H.264 on a second video device (e.g. MJPEG on `/dev/video0` and H.264 on `/dev/video2`), so the broadcaster checks every video device of each camera. Cameras that only offer H.264 through a vendor extension (such as newer Logitech C920s) don't list `H264` anywhere, so they're sent as MJPEG. Each camera's size is the largest it supports up to `--width x --height`, at its highest frame rate up to `--fps`.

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

## Object detection (on the laptop)

`camera_vision.py` is a drop-in replacement for `camera_listener.py` that also detects objects. It receives the same streams, runs a YOLO model on every camera's frames, and shows each camera in a window with boxes drawn around what it finds. When the objects a camera sees change, they're printed in the terminal, e.g. `[5001: usb 1.2 HD Webcam] 2 person, cup`. All the detection runs on the laptop; the Pi just streams.

Run one or the other, not both, since they listen on the same ports.

Setup, once. The ML packages (PyTorch) don't support Python 3.15 yet, so make the venv with 3.14:

```bash
python3.14 -m venv .venv
```

```bash
source .venv/bin/activate
```

```bash
pip install -r src/cameras/requirements-vision.txt
```

Run (the model weights are downloaded the first time):

```bash
python src/cameras/camera_vision.py
```

| Flag | Default | Meaning |
|---|---|---|
| `--model` | `yolo26n.pt` | any Ultralytics model; `yolo26s.pt` or `yolo26m.pt` are more accurate but slower |
| `--conf` | 0.35 | minimum confidence for a detection |
| `--classes` | all | only detect these, e.g. `--classes person bottle` |
| `--device` | auto | `mps` (Apple Silicon GPU), `cuda` or `cpu` |
| `--width --height` | 1280 720 | size frames are scaled to before detection |

It also takes `--base-port`, `--announce-port`, `--cameras` and `--latency`, the same as the listener. The default model knows the 80 everyday COCO classes (person, car, bottle, chair, ...). To detect your own objects, train a custom Ultralytics model and pass its `.pt` file to `--model`. Press `q` in a window to quit.

## Options

| Flag | Where | Default | Meaning |
|---|---|---|---|
| `--host` | Pi | required | laptop IP/hostname |
| `--width --height --fps` | Pi | 1280 720 30 | largest size and frame rate to ask cameras for |
| `--usb-mode h264\|mjpeg\|raw` | Pi | auto | use this format for every USB camera |
| `--bitrate` | Pi | 3000000 | bits/s per camera the Pi encodes (cameras sent as is pick their own) |
| `--only pi\|usb` | Pi | both | stream only Pi cameras or only USB cameras |
| `--usb-device` | Pi | auto | use this device instead of auto-detecting, e.g. `/dev/video8`; repeat for more |
| `--base-port` | both | 5000 | first camera's port; must match on both sides |
| `--announce-port` | both | 4999 | camera-name port; must match on both sides |
| `--cameras` | laptop | 8 | how many ports to listen on from `--base-port` |
| `--latency` | laptop | 100 | jitter buffer (ms) |

## Tips for stability

- The Pi 4's hardware encoder handles about one 1080p30 stream's worth of video in total, which is roughly two 720p30 cameras the Pi encodes. Only the Pi camera, MJPEG cameras and raw-only cameras use it; cameras with their own H.264 don't. If you get the overload warning, or streams stutter, lower the load, for example `--fps 20` or `--width 960 --height 540`.
- Use Ethernet on the Pi if you can. Each stream is only a few Mbit/s, but Wi-Fi jitter is the main cause of glitches. If you must use Wi-Fi, raise `--latency` to 200 or more.
- See what a USB camera supports with `v4l2-ctl -d /dev/video8 --list-formats-ext` (install `v4l-utils`). `H264` is best, then `MJPG`. Raw `YUYV` at 720p is too much for USB 2.0, so raw cameras pick a smaller size. Several raw cameras on one USB bus may fail with "No space left on device".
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
