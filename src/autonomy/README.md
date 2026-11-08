# Autonomy

The rover can drive itself in two modes:

- **FOLLOW**: find a target (a person by default, or any object the detector knows: dog, sports ball, bottle, chair and so on), turn to face it, and follow it. An obstacle guard stops it driving into anything else on the way.
- **EXPLORE**: wander around on its own, steering toward open floor and turning away from obstacles.

It runs on the laptop, next to the YOLO detector, inside the ground station dashboard (`src/gui/rover_dashboard.py`). It drives the rover by sending the same `DATA:` packets as the controller, so **nothing changes on the Pi**. The Pi's 200 ms failsafe still stops the rover if the laptop or Wi-Fi drops out.

## Using it

```bash
python src/gui/rover_dashboard.py
```

| Do this | What happens |
|---|---|
| **M** (keyboard) or **Y** (controller) | switch between MANUAL and AUTONOMOUS |
| **N**, or the FOLLOW / EXPLORE buttons in the AUTONOMY panel | switch between follow and explore |
| **T**, or the TARGET button in the AUTONOMY panel | change what follow mode follows (person, dog, cat, sports ball, bottle, cup, chair, backpack, teddy bear) |
| **F**, or hover over a camera and click **USE FOR AUTONOMY** | change which camera the autonomy steers by (the **AUTONOMY CAM**) |
| **O**, or the **OVERLAY** button on the autonomy camera | show or hide the free-floor overlay on its picture |
| Move a stick, press a drive key, a bumper, or **A** while autonomous | back to MANUAL at once (A also brakes) |
| `--auto`, `--auto-mode explore`, `--target "sports ball"`, `--follow-cam 5001` | start that way |
| `--follow-latency 0.4`, `--turn-rate 250` | tune the camera-delay compensation (see below) |
| `--demo --auto` | try it with no rover, in a simulated room with obstacles and a person walking around |

Follow mode starts YOLO if it isn't already running (`--detect`). Loading takes a few seconds, and the rover stays still until detections arrive. Explore mode doesn't need YOLO, but it uses YOLO's boxes as extra obstacles when YOLO is running.

The **AUTONOMY** panel shows the mode, the state, the reason for what it's doing, and a top-down radar of the camera's view. In follow mode the radar shows the target. In explore mode it shows the free floor in each direction and where the rover is heading. On the autonomy camera, the target has a green TARGET box, and a thin strip along the bottom edge shows how close obstacles are in each direction (red close, amber, green clear). Press **O**, or click **OVERLAY** on that camera, to also shade the free floor in the picture and show the heading. It's off by default so the picture stays clean.

## How it behaves

| State | What the rover does |
|---|---|
| SEARCHING | nobody seen: turns on the spot in short pulses, pausing between them so the camera gets sharp frames. It turns toward where a person was last seen |
| ACQUIRING | someone just appeared: stops until they've been seen twice in a row, so a one-frame false detection doesn't set it off |
| FOLLOWING | turns so the person is centred. Drives forward or back to keep their box at `target_size` of the frame height (a bigger box means closer). Only drives while they're roughly centred, and steers smoothly while moving |
| TARGET LOST | they left the frame: turns toward the side they left on for 2 s, then goes back to searching |
| NO VISION | no recent detections (camera or detector down): stops |

In explore mode:

| State | What the rover does |
|---|---|
| EXPLORING | drives toward the most open direction the rover fits through, slowing down as obstacles get closer. A slow drift in its preferred side makes it wander instead of going back and forth |
| AVOIDING | something is within 0.75 m straight ahead: stops and turns on the spot toward the more open side until there's 1.1 m of room |
| NO VISION | no recent obstacle data: stops |

It never reverses, because the camera can't see behind. The camera only sees 66°, so an obstacle it's passing drops out of view while it's still beside the rover. Anything close at the edge of the view is remembered for 1.5 s, and the rover won't steer toward that side until it's past.

## Camera delay

By the time a frame has been streamed from the Pi and run through YOLO, it's about 0.3–0.4 s old. If the follower acted on frames as if they were live, it would turn, keep seeing the person on the same side (in frames taken before the turn), overshoot, then do the same the other way, and end up swinging left and right. So it:

- **Keeps track of its own turning:** it records how far it has turned (dead reckoning from the commands it sent). Each detection is placed where the person is *now*, and the estimate keeps updating between frames, so it stops turning when it's actually pointing at the person.
- **Follows people who are moving:** it tracks the person's direction in a fixed frame, so it knows how fast they're moving across and leads them a little.
- **Waits after small turns:** after a small turn on the spot, it waits for a frame taken after it stopped before correcting again, so a wrong guess of the delay can't build up into swinging. Big jumps, like a person walking out of view, still get an immediate response.

In the simulator, with 0.12–0.5 s of delay and the rover turning anywhere from 115 to 260°/s, this cut left-right swings from 20–77 a minute to about 1–6. The person stays within about 2–5° of centre.

Two settings matter on the real rover:

- `--follow-latency` (default 0.35 s): the camera-to-detection delay.
- `--turn-rate` (default 300°/s): how fast the rover turns on the spot at full turn. To measure it, turn on the spot at a known stick value for a few seconds and divide degrees per second by that value. Guessing too high only makes it stop a little short and correct again. Guessing too low makes it overshoot, so err on the high side.

When following someone walking slowly across in front of it without driving, the rover turns in short bursts. That's because it can't turn on the spot slower than its minimum turn without the motors stalling. When it's driving, it steers smoothly instead.

## How it sees obstacles

The rover has no distance sensors, so `perception.py` judges distance from the camera image, the way you would with one eye. The floor just in front of the rover is assumed to be clear, and anything that doesn't look like that floor is an obstacle. For each direction it looks up the image from the bottom until the floor stops, then turns that point into a distance using the camera's height and field of view. Objects YOLO recognises are added too, using the bottom edge of each box.

- It works on plain floors (carpet, lino, concrete). Busy patterned floors look like obstacles, so it gets over-cautious there, which is the safe way to fail.
- It can't see the floor closer than about 0.5 m, so anything nearer reads as 0.5 m.
- It needs to know how the camera is mounted: `--auto-cam-height` (metres above the floor, default 0.2) and `--auto-horizon` (where the horizon is in the picture as a fraction from the top: 0.5 for a level camera, more if it's tilted up, less if tilted down). To check, turn the overlay on (**O**), put something 1 m in front of the rover, and see whether its coloured edge in the camera view sits at the bottom of it.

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
| `explorer.py` | `Explorer`: free space in, turn/forward command out. Explore mode and its tuning (`ExploreConfig`) |
| `perception.py` | `FloorFreeSpace`: camera frame (and YOLO boxes) in, `Clearance` out: free distance per direction |
| `rover.py` | the Pi's motor mixer in Python (copy of `control_listener_d.cpp`), shared with the dashboard. Also records how it maps onto the real rover (`FRONT_IS_CPP_REAR`: the C++ front is the real back), so "forward" and "turn right" are sent with the signs that move the real rover that way |
| `sim.py` | top-down simulation of the rover, a walking person, obstacles and walls, and the camera, with motor dead zone, collisions, detector noise, misses and latency. The dashboard's `--demo` cameras are drawn from it |
| `test_autonomy.py` | unit tests for each behaviour, plus closed-loop runs in the simulator |

```bash
python src/autonomy/test_autonomy.py
```

```bash
python src/autonomy/sim.py
```

```bash
python src/autonomy/sim.py explore
```

The tests check that explore mode never touches an obstacle in 90 s runs from four starting points, while still covering the room. They also check that perception finds obstacles at the right distance in synthetic camera frames, and that, in the simulator, the follower finds a person who starts behind the rover within 12 s, and stays facing them (median bearing under 8°). They also check it never gets closer than 0.8 m, doesn't fall behind, and doesn't flick the motors on and off. If `rover.py` drifts from the C++ mixer, the mixer test will catch obvious differences, but keep the two in step by hand.
