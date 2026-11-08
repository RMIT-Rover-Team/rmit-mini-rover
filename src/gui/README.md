# Ground station dashboard

`rover_dashboard.py` runs on the laptop and puts everything in one window:

- **Drive system**: a top-down diagram of the rover. Each wheel lights up and its rollers spin with the motor's output, next to an LED bar gauge, the signed % output, the direction, and the PWM duty on each wiringPi pin. An arrow on the chassis shows the commanded motion (forward, strafe, spin).
- **Control input**: both sticks, the triggers, the bumpers and the A/B/X/Y buttons, live.
- **Telemetry**: Pi target, packets sent and send rate, mixer mode, commanded body motion, cameras live, when the camera broadcaster was last heard, detection status, and the last packet exactly as sent.
- **Cameras**: one box per camera, labelled with the name the broadcaster announces, with LIVE / STALE / NO SIGNAL, FPS, frame age and restart count. Click a camera to enlarge it.
- **Autonomy**: manual / autonomous, with two modes: follow a person (or any detected object), or explore and avoid obstacles. Shows the state, a radar of the target or free space, and its commands. See [../autonomy/README.md](../autonomy/README.md).
- **Motor output history** for the last 10 seconds, and an **event log** (controller plugged in, cameras appearing, mode changes, errors, detections).

It replaces `control_broadcaster_d.py` and `camera_listener.py` / `camera_vision.py`. It sends the same `DATA:` packets at 60 Hz, and it shows the motor outputs using the same mixer as `control_listener_d.cpp`. The motor numbers are what the Pi will do with the packet it's sent. They are not read back from the rover. Run only one of these programs at a time, because they use the same ports.

The window draws at your screen's full resolution (2x on a Retina MacBook), and the layout scales with the window, so it looks the same at any size, just sharper. Drag it to another monitor and it adapts.

## Setup

```bash
source .venv/bin/activate
```

```bash
pip install -r src/gui/requirements.txt
```

Use `pygame-ce`, not `pygame`: the original pygame's font module doesn't work on Python 3.14. Cameras also need GStreamer (`brew install gstreamer`). If another GStreamer comes earlier on your PATH without the network plugins (Anaconda's does this), the dashboard finds the Homebrew one by itself.

The Pi address comes from the same `.env` as the controller broadcaster (`IP=...`, `PORT=...`), or from `--ip` / `--port`.

## Run

```bash
python src/gui/rover_dashboard.py
```

Then start `camera_broadcaster.py --host <laptop ip>` and `control_listener` on the Pi as usual (or `src/scripts/run_robot.sh`).

| Flag | Meaning |
|---|---|
| `--demo` | simulated controller and cameras, sends nothing; good for checking the UI |
| `--no-send` | show everything but never send drive commands |
| `--detect` | YOLO object detection on the cameras (`--model`, `--conf`, `--device` as in `camera_vision.py`) |
| `--ip --port` | Pi address, instead of `.env` |
| `--cameras --base-port --announce-port --latency` | same as the camera listener |
| `--auto` | start in autonomous (person following) mode |
| `--auto-mode --target --follow-cam --follow-size --hfov --flip-x --auto-cam-height --auto-horizon --follow-latency --turn-rate` | autonomy settings, see the autonomy README |
| `--size 1920x1080` | starting window size in points (default: fits your screen; the window can be resized) |
| `--scale 1.25` | make all text and graphics bigger (or smaller, e.g. `0.9`) |
| `--cam-width --cam-height` | size camera frames are decoded at (default 1280x720, the broadcaster's default) |

## Controls

Click any panel to make it fill the window, and click again or press Esc to go back. Click a camera to enlarge it within the camera panel, and click it again for all the cameras. Esc steps back one level, and only quits when nothing is expanded.

The control panel always shows what you're doing on the controller or keyboard, even in autonomous mode. While the autonomy drives, its stick command appears as a violet ring on the left stick.

The controller is read through SDL's named controls (A, LB, left trigger and so on), so the buttons are right whatever order the system lists them in. Many Macs list an Xbox controller's axes and buttons differently from Windows. The old broadcaster's fixed numbers read LT as the right stick, the right stick's Y as LT, and View/Share as LB/RB. Controllers SDL doesn't know fall back to those raw numbers.

The rover diagram shows the **real** wheels. On this rover the end `control_listener_d.cpp` calls the front is physically the back. Each real wheel is the diagonally opposite C++ wheel turning the other way, and its readout names the C++ wheel and the pins that drive it. Pushing the stick up still sends `left_ud = +1`, the value the rover already drives forward with. This is set in one place, `FRONT_IS_CPP_REAR` in `src/autonomy/rover.py`. Change it if the motors are rewired or the C++ front is fixed.

Xbox controller: left stick drives and turns, LB / RB strafe, A brakes. These are the same as the existing broadcaster.

**M** (keyboard) or **Y** (controller) switches between manual and autonomous. **N** switches follow / explore, **T** changes what to follow, **F** changes the autonomy camera, and **O** shows or hides the distance overlay on it. You can also hover over any camera and click **USE FOR AUTONOMY**. In autonomous mode, any stick, drive key, bumper or A takes control back straight away.

Keyboard (window focused, and it takes over from the controller while a key is held): W/S drive, A/D turn, Q/E strafe, Space brake. Keys drive at 60%; hold Shift for 100%. Esc quits, and on quit the dashboard sends a few brake packets so the rover stops straight away.
