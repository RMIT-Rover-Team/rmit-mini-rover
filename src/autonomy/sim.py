"""A small top-down simulation of the rover and a person walking around it.

Used by the tests and by the dashboard's --demo mode, so the autonomy can be
tried without the rover. The rover is driven through the same mixer as the
Pi (rover.mix), with a motor dead zone so small commands don't move it, and
the person is seen through a pinhole camera model of the front camera, with
some noise, missed detections and detector latency.

World frame: x to the right, y forward (metres). Heading is clockwise from +y.

    python src/autonomy/sim.py          # run the follower for a minute and print what it did
"""
import math
import random
from collections import deque

if __package__ in (None, ""):  # run as a script
    import sys
    from pathlib import Path
    sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
    from autonomy.follower import Detection, DetectionResult, FollowConfig, PersonFollower
    from autonomy.rover import body_motion, mix, physical
else:
    from .follower import Detection, DetectionResult, FollowConfig, PersonFollower
    from .rover import body_motion, mix, physical

MAX_SPEED = 0.8  # m/s at 100% forward
MAX_SPIN = 3.0  # rad/s at 100% spin
MOTOR_DEADBAND = 15  # % output below which a wheel doesn't turn
PERSON_HEIGHT, PERSON_WIDTH = 1.7, 0.45
CAMERA_HEIGHT = 0.2
PATH = [(0.0, -3.0), (2.5, -3.0), (3.5, 1.0), (0.5, 4.0), (-3.0, 2.5), (-2.5, -1.5)]


class SimWorld:
    def __init__(self, hfov_deg=66.0, seed=1, walk_speed=0.45, pause=3.0):
        self.rng = random.Random(seed)
        self.tan_h = math.tan(math.radians(hfov_deg / 2))
        self.tan_v = self.tan_h * 9 / 16  # 16:9 frame
        self.x = self.y = self.heading = 0.0
        self.px, self.py = PATH[0]
        self.waypoint = 1
        self.walk_speed, self.pause = walk_speed, pause
        self.paused = pause
        self.time = 0.0

    def step(self, motors, dt):
        """Move the rover by its real wheel outputs (rover.physical) and the person along their path."""
        self.time += dt
        motors = [0 if abs(m) < MOTOR_DEADBAND else m for m in motors]
        strafe, forward, spin = body_motion(motors)
        v, s = forward / 100 * MAX_SPEED, strafe / 100 * MAX_SPEED * 0.6
        self.heading += spin / 100 * MAX_SPIN * dt
        sin, cos = math.sin(self.heading), math.cos(self.heading)
        self.x += (sin * v + cos * s) * dt
        self.y += (cos * v - sin * s) * dt
        if self.paused > 0:
            self.paused -= dt
            return
        tx, ty = PATH[self.waypoint]
        dx, dy = tx - self.px, ty - self.py
        dist = math.hypot(dx, dy)
        stepped = self.walk_speed * dt
        if dist <= stepped:
            self.px, self.py = tx, ty
            self.waypoint = (self.waypoint + 1) % len(PATH)
            self.paused = self.pause
        else:
            self.px += dx / dist * stepped
            self.py += dy / dist * stepped

    def relative(self, rear=False):
        """Person position in the camera's frame: (right, forward) metres."""
        dx, dy = self.px - self.x, self.py - self.y
        sin, cos = math.sin(self.heading), math.cos(self.heading)
        right, fwd = dx * cos - dy * sin, dx * sin + dy * cos
        return (-right, -fwd) if rear else (right, fwd)

    def distance(self):
        return math.hypot(self.px - self.x, self.py - self.y)

    def bearing_deg(self):
        right, fwd = self.relative()
        return math.degrees(math.atan2(right, fwd))

    def project(self, rear=False):
        """The person's unclipped box in the image (fractions of the frame), or None if behind the camera."""
        right, fwd = self.relative(rear)
        if fwd < 0.3:
            return None
        cx = 0.5 + right / fwd / (2 * self.tan_h)
        half_w = PERSON_WIDTH / 2 / fwd / (2 * self.tan_h)
        top = 0.5 - (PERSON_HEIGHT - CAMERA_HEIGHT) / fwd / (2 * self.tan_v)
        bottom = 0.5 + CAMERA_HEIGHT / fwd / (2 * self.tan_v)
        return cx - half_w, top, cx + half_w, bottom

    def detect(self, rear=False, miss_rate=0.05, noise=0.006):
        """What a person detector would report for this frame."""
        box = self.project(rear)
        if box is None or self.rng.random() < miss_rate:
            return []
        x1, y1, x2, y2 = (v + self.rng.gauss(0, noise) for v in box)
        visible = (min(x2, 1) - max(x1, 0)) / max(1e-6, x2 - x1)
        if visible < 0.4 or (y2 - y1) < 0.03:  # mostly out of frame, or too far to detect
            return []
        clip = lambda v: max(0.0, min(1.0, v))  # noqa: E731
        return [Detection(clip(x1), clip(y1), clip(x2), clip(y2), conf=self.rng.uniform(0.6, 0.92))]


def run(seconds=60.0, config=None, seed=1, latency=0.12, detect_hz=15.0, dt=1 / 60, log=None):
    """Closed loop: simulated camera -> follower -> mixer -> simulated rover. Returns a list of samples."""
    world = SimWorld(hfov_deg=(config or FollowConfig()).hfov_deg, seed=seed)
    follower = PersonFollower(config)
    pending = deque()  # (ready time, detections): the detector's latency
    latest = None
    next_detect = 0.0
    samples = []
    t = 0.0
    last_state = None
    while t < seconds:
        if t >= next_detect:
            pending.append((t + latency, world.detect()))
            next_detect += 1 / detect_hz
        while pending and pending[0][0] <= t:
            ready, detections = pending.popleft()
            latest = DetectionResult(ready, detections)  # stamped when available, like the dashboard
        cmd = follower.update(t, latest)
        lx, ly = cmd.sticks()
        motors, _ = mix(lx, ly)
        world.step(physical(motors), dt)
        samples.append((t, follower.state, world.distance(), world.bearing_deg(), cmd.turn, cmd.forward))
        if log and follower.state != last_state:
            log(f"{t:5.1f}s  {follower.state:<9} dist {world.distance():4.1f} m  "
                f"bearing {world.bearing_deg():+6.1f} deg  {follower.reason}")
        last_state = follower.state
        t += dt
    return samples


if __name__ == "__main__":
    s = run(60, log=print)
    tracked = [x for x in s if x[1] == "TRACK"]
    print(f"\ntracking {len(tracked) / len(s):.0%} of the time, "
          f"closest {min(x[2] for x in s):.2f} m, "
          f"median distance while tracking {sorted(x[2] for x in tracked)[len(tracked) // 2]:.2f} m, "
          f"median |bearing| {sorted(abs(x[3]) for x in tracked)[len(tracked) // 2]:.1f} deg")
