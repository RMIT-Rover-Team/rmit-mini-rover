"""A small top-down simulation of the rover, a person walking around, and obstacles.

Used by the tests and by the dashboard's --demo mode, so the autonomy can be
tried without the rover. The rover is driven through the same mixer as the
Pi (rover.mix), with a motor dead zone so small commands don't move it, and
it can't drive through obstacles or the arena walls. The person is seen
through a pinhole camera model of the front camera, with some noise, missed
detections and detector latency; obstacles are seen as a Clearance (free
distance per direction), like perception.FloorFreeSpace reports.

World frame: x to the right, y forward (metres). Heading is clockwise from +y.

    python src/autonomy/sim.py          # run the follower for a minute and print what it did
    python src/autonomy/sim.py explore  # run the explorer for two minutes
"""
import math
import random
from collections import deque

import sys

if __package__ in (None, ""):  # run as a script
    from pathlib import Path
    sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
    from autonomy.explorer import Explorer
    from autonomy.follower import Detection, DetectionResult, FollowConfig, PersonFollower
    from autonomy.perception import Clearance
    from autonomy.rover import body_motion, mix, physical
else:
    from .explorer import Explorer
    from .follower import Detection, DetectionResult, FollowConfig, PersonFollower
    from .perception import Clearance
    from .rover import body_motion, mix, physical

MAX_SPEED = 0.8  # m/s at 100% forward
MAX_SPIN = 3.0  # rad/s at 100% spin
MOTOR_DEADBAND = 15  # % output below which a wheel doesn't turn
PERSON_HEIGHT, PERSON_WIDTH = 1.7, 0.45
CAMERA_HEIGHT = 0.2
PATH = [(0.0, -3.0), (2.5, -3.0), (3.5, 1.0), (0.5, 4.0), (-3.0, 2.5), (-2.5, -1.5)]
ROVER_RADIUS = 0.17
ARENA = 5.5  # walls at x, y = +-ARENA
# (x, y, radius, height): placed clear of the person's path
OBSTACLES = [(1.2, 1.0, 0.35, 0.6), (-1.5, 0.5, 0.3, 0.9), (2.0, -1.2, 0.3, 0.5), (-0.5, 2.0, 0.25, 0.7),
             (-3.8, -3.6, 0.45, 0.8), (3.9, 3.9, 0.4, 0.6), (0.0, -4.6, 0.3, 0.5)]
WALL_HEIGHT = 0.5


class SimWorld:
    def __init__(self, hfov_deg=66.0, seed=1, walk_speed=0.45, pause=3.0, obstacles=OBSTACLES, max_spin=MAX_SPIN,
                 motor_lag=0.12):
        self.max_spin = max_spin  # rad/s at 100% spin (how fast this rover turns)
        self.motor_lag = motor_lag  # seconds for the wheels to get most of the way to a new speed
        self.wheels = [0.0, 0.0, 0.0, 0.0]
        self.obstacles = list(obstacles)
        self.hfov_deg = hfov_deg
        self.bumps = 0  # times the rover tried to drive into something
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
        k = 1.0 if self.motor_lag <= 0 else min(1.0, dt / self.motor_lag)
        self.wheels = [w + (m - w) * k for w, m in zip(self.wheels, motors)]  # wheels take time to spin up/down
        motors = [0 if abs(m) < MOTOR_DEADBAND else m for m in self.wheels]
        strafe, forward, spin = body_motion(motors)
        v, s = forward / 100 * MAX_SPEED, strafe / 100 * MAX_SPEED * 0.6
        self.heading += spin / 100 * self.max_spin * dt
        sin, cos = math.sin(self.heading), math.cos(self.heading)
        nx, ny = self.x + (sin * v + cos * s) * dt, self.y + (cos * v - sin * s) * dt
        gap_now, gap_next = self.clearance_at(self.x, self.y), self.clearance_at(nx, ny)
        if gap_next > 0 or gap_next > gap_now:  # free, or at least moving away from what it touches
            self.x, self.y = nx, ny
        elif v or s:
            self.bumps += 1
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

    # ---- obstacles ----

    def clearance_at(self, x, y):
        """Gap (m) between a rover at (x, y) and the nearest obstacle or wall; <= 0 means touching."""
        gap = ARENA - max(abs(x), abs(y)) - ROVER_RADIUS
        for ox, oy, r, _ in self.obstacles:
            gap = min(gap, math.hypot(x - ox, y - oy) - r - ROVER_RADIUS)
        return gap

    def cast(self, angle):
        """First thing a ray from the rover hits at world angle (clockwise from +y): (distance, height, what)."""
        ux, uy = math.sin(angle), math.cos(angle)
        best = (math.inf, WALL_HEIGHT, "wall")
        for t in ((ARENA - self.x) / ux if ux > 1e-9 else math.inf, (-ARENA - self.x) / ux if ux < -1e-9 else math.inf,
                  (ARENA - self.y) / uy if uy > 1e-9 else math.inf, (-ARENA - self.y) / uy if uy < -1e-9 else math.inf):
            if 0 <= t < best[0]:
                best = (t, WALL_HEIGHT, "wall")
        for k, (ox, oy, r, h) in enumerate(self.obstacles):
            dx, dy = self.x - ox, self.y - oy
            b = dx * ux + dy * uy
            disc = b * b - (dx * dx + dy * dy - r * r)
            if disc >= 0:
                t = -b - math.sqrt(disc)
                if t < 0:
                    t = 0.0 if -b + math.sqrt(disc) > 0 else math.inf
                if t < best[0]:
                    best = (t, h, k)
        return best

    def clearance(self, now, rear=False, bins=32, max_range=3.0, blind=0.45, noise=0.03):
        """What perception would report: free distance per direction across the camera's view."""
        half = math.tan(math.radians(self.hfov_deg / 2))
        base = self.heading + (math.pi if rear else 0.0)
        ranges = []
        for k in range(bins):
            bearing = math.atan((2 * (k + 0.5) / bins - 1) * half)
            d = self.cast(base + bearing)[0] * (1 + self.rng.gauss(0, noise))
            ranges.append(min(max_range, max(blind, d)))
        return Clearance(now, ranges, self.hfov_deg, blind, max_range, source="sim")

    def project_point(self, wx, wy, wz, rear=False):
        """Image position (fractions) of a world point, or None if it's behind the camera."""
        dx, dy = wx - self.x, wy - self.y
        sin, cos = math.sin(self.heading), math.cos(self.heading)
        right, fwd = dx * cos - dy * sin, dx * sin + dy * cos
        if rear:
            right, fwd = -right, -fwd
        if fwd < 0.15:
            return None
        return (0.5 + right / fwd / (2 * self.tan_h), 0.5 - (wz - CAMERA_HEIGHT) / fwd / (2 * self.tan_v))

    def view(self, rear=False, columns=160):
        """For drawing the camera: per image column, (distance along the ray, height, what) of the first hit."""
        half = self.tan_h
        base = self.heading + (math.pi if rear else 0.0)
        out = []
        for k in range(columns):
            bearing = math.atan((2 * (k + 0.5) / columns - 1) * half)
            d, h, what = self.cast(base + bearing)
            out.append((d * math.cos(bearing), h, what))  # depth along the camera axis, for the projection
        return out

    # ---- the person ----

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


def run(seconds=60.0, config=None, seed=1, latency=0.35, detect_hz=12.0, dt=1 / 60, log=None, obstacles=(),
        max_spin=MAX_SPIN, motor_lag=0.12, follower=None):
    """Closed loop: simulated camera -> follower -> mixer -> simulated rover. Returns a list of samples.

    latency: seconds from a frame being captured to its detections arriving (video stream + YOLO)."""
    world = SimWorld(hfov_deg=(config or FollowConfig()).hfov_deg, seed=seed, obstacles=obstacles,
                     max_spin=max_spin, motor_lag=motor_lag)
    follower = follower or PersonFollower(config)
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


def run_explore(seconds=120.0, config=None, seed=1, latency=0.12, sense_hz=15.0, dt=1 / 60, log=None,
                start=(0.0, 0.0, 0.0)):
    """Closed loop for the explorer: simulated clearance -> explorer -> mixer -> simulated rover.

    Returns (samples, world); each sample is (t, state, x, y, gap to nearest obstacle)."""
    world = SimWorld(seed=seed)
    world.x, world.y, world.heading = start
    explorer = Explorer(config)
    pending = deque()
    latest = None
    next_sense = 0.0
    samples = []
    t = 0.0
    last_state = None
    while t < seconds:
        if t >= next_sense:
            c = world.clearance(t)
            pending.append((t + latency, c))
            next_sense += 1 / sense_hz
        while pending and pending[0][0] <= t:
            ready, c = pending.popleft()
            c.time = ready
            latest = c
        cmd = explorer.update(t, latest)
        motors, _ = mix(*cmd.sticks())
        world.step(physical(motors), dt)
        samples.append((t, explorer.state, world.x, world.y, world.clearance_at(world.x, world.y)))
        if log and explorer.state != last_state:
            log(f"{t:5.1f}s  {explorer.state:<9} at ({world.x:+.1f}, {world.y:+.1f})  {explorer.reason}")
        last_state = explorer.state
        t += dt
    return samples, world


if __name__ == "__main__":
    if len(sys.argv) > 1 and sys.argv[1] == "explore":
        samples, world = run_explore(120, log=print)
        cells = {(int(x // 1), int(y // 1)) for _, _, x, y, _ in samples}
        travelled = sum(math.hypot(b[2] - a[2], b[3] - a[3]) for a, b in zip(samples, samples[1:]))
        print(f"\ntravelled {travelled:.1f} m, visited {len(cells)} of {int(2 * ARENA) ** 2} square metres, "
              f"closest gap {min(s[4] for s in samples):.2f} m, bumps {world.bumps}")
        raise SystemExit
    s = run(60, log=print)
    tracked = [x for x in s if x[1] == "TRACK"]
    print(f"\ntracking {len(tracked) / len(s):.0%} of the time, "
          f"closest {min(x[2] for x in s):.2f} m, "
          f"median distance while tracking {sorted(x[2] for x in tracked)[len(tracked) // 2]:.2f} m, "
          f"median |bearing| {sorted(abs(x[3]) for x in tracked)[len(tracked) // 2]:.1f} deg")
