# Autonomy: person following

When it's on, the rover looks for a person, turns to face them, and follows them. It runs on the laptop, next to the YOLO detector, inside the ground station dashboard (`src/gui/rover_dashboard.py`). It drives the rover by sending the same `DATA:` packets as the controller, so **nothing changes on the Pi**. The Pi's 200 ms failsafe still stops the rover if the laptop or Wi-Fi drops out.

## Using it

```bash
python src/gui/rover_dashboard.py
```

| Do this | What happens |
|---|---|
| Press **M** (keyboard) or **Y** (controller) | switch between MANUAL and AUTONOMOUS |
| Move a stick, press a drive key, a bumper, or **A** while autonomous | back to MANUAL at once (A also brakes) |
| `--auto` | start in AUTONOMOUS mode |
| `--demo --auto` | try it with no rover: a simulated person walks around a simulated rover |

Switching to AUTONOMOUS starts YOLO if it isn't already running (`--detect`). Loading takes a few seconds, and the rover stays still until detections arrive.

The **AUTONOMY** panel shows the state, the reason for what it's doing, a top-down radar of the camera's view with the person on it, and the turn and drive commands it's sending. On the camera it steers by (marked **FOLLOW CAM**), the person being followed has a green TARGET box, and the dashed lines show the "centred" band.

## How it behaves

| State | What the rover does |
|---|---|
| SEARCHING | nobody seen: turns on the spot in short pulses, pausing between them so the camera gets sharp frames. It turns toward where a person was last seen |
| ACQUIRING | someone just appeared: stops until they've been seen twice in a row, so a one-frame false detection doesn't set it off |
| FOLLOWING | turns so the person is centred. Drives forward or back to keep their box at `target_size` of the frame height (a bigger box means closer). Only drives while they're roughly centred, and steers smoothly while moving |
| TARGET LOST | they left the frame: turns toward the side they left on for 2 s, then goes back to searching |
| NO VISION | no recent detections (camera or detector down): stops |

With several people in view, it keeps following the same person (the box that overlaps the one it was following) and doesn't jump to someone else. With no one to follow, it picks the biggest box, which is usually the closest person.

## Tuning on the real rover

The defaults in `FollowConfig` (`follower.py`) are starting points. They were checked in the simulator but not yet on the rover. The ones most likely to need changing:

- **Following distance**: `target_size`, or `--follow-size` on the dashboard. Stand where you want the rover to stop, read **SIZE** in the AUTONOMY panel, and use that number.
- **`min_turn` / `min_forward`**: the smallest command that actually moves the rover. If it twitches without moving, raise them. If it overshoots the person, lower `max_turn` or `kp_turn`.
- **Turns the wrong way**: the camera image is mirrored. Use `--flip-x`.
- **Field of view**: `--hfov`. It's 66 for the Pi Camera Module 3, and 102 for the wide version.
- **Which camera steers**: by default the first Pi camera, otherwise the first camera. Use `--follow-cam 5001` to pick another.

## Files

| File | What it is |
|---|---|
| `follower.py` | `PersonFollower`: detections in, turn/forward command out. The state machine and all the tuning (`FollowConfig`) |
| `rover.py` | the Pi's motor mixer in Python (copy of `control_listener_d.cpp`), shared with the dashboard. Also records how it maps onto the real rover (`FRONT_IS_CPP_REAR`: the C++ front is the real back), so "forward" and "turn right" are sent with the signs that move the real rover that way |
| `sim.py` | top-down simulation of the rover, a walking person and the camera, with motor dead zone, detector noise, misses and latency |
| `test_autonomy.py` | unit tests for each behaviour, plus closed-loop runs in the simulator |

```bash
python src/autonomy/test_autonomy.py
```

```bash
python src/autonomy/sim.py
```

The tests check that, in the simulator, the follower finds a person who starts behind the rover within 12 s, and stays facing them (median bearing under 8°). They also check it never gets closer than 0.8 m, doesn't fall behind, and doesn't flick the motors on and off. If `rover.py` drifts from the C++ mixer, the mixer test will catch obvious differences, but keep the two in step by hand.
