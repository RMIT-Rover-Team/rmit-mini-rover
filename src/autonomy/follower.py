"""Find a person, turn to face them, and follow them.

PersonFollower takes the person detections from one camera (the front one)
and returns a drive command in the same terms as the controller's left stick:
turn (-1 left .. +1 right) and forward (-1 reverse .. +1 forward). The caller
puts that into a DATA packet, so the Pi needs no changes and its 200 ms
failsafe still stops the rover if the laptop goes quiet.

States:

  SEARCH     nobody seen: turn on the spot in short pulses, pausing between
             them so frames are sharp enough for the detector
  ACQUIRE    someone was just seen: hold still until they've been seen in
             confirm_frames results in a row (filters one-off false positives)
  TRACK      turn so the person is centred, and drive so their box stays at
             target_size of the frame height (closer = bigger box)
  LOST       the person left the frame: turn toward the side they were last
             seen on for lost_turn_time, then go back to SEARCH
  NO_VISION  no fresh detections (camera or detector down): stop

Camera delay: by the time a frame has been streamed from the Pi and run
through YOLO (~0.3-0.4 s), the rover has already turned since it was taken.
Acting on it directly makes the rover overshoot, see the target on the other
side, and swing back and forth. So the follower keeps track of how far it has
turned itself (dead reckoning from the commands it sent) and:

  - places each detection where the target is *now*, not where it was when
    the frame was taken, and keeps that estimate up to date between frames,
    so it stops turning at the right moment instead of waiting for a frame;
  - tracks the target's direction in a fixed frame, so it knows how fast the
    person is moving across and leads them a little;
  - after a small turn on the spot, waits for a frame taken after it stopped
    before correcting again, so a wrong guess of the delay can't build up
    into swinging.

Everything is in normalised image coordinates (0..1), so it doesn't depend on
the camera's resolution. The numbers in FollowConfig are starting points:
min_turn / min_forward especially depend on how much PWM the motors need
before they move.
"""
import math
from collections import deque
from dataclasses import dataclass, field, replace

from .rover import sticks as rover_sticks

SEARCH, ACQUIRE, TRACK, LOST, NO_VISION = "SEARCH", "ACQUIRE", "TRACK", "LOST", "NO_VISION"


@dataclass(frozen=True)
class Detection:
    """One detected object; box corners are fractions of the frame (0..1)."""
    x1: float
    y1: float
    x2: float
    y2: float
    conf: float = 1.0
    label: str = "person"

    @property
    def cx(self):
        return (self.x1 + self.x2) / 2

    @property
    def cy(self):
        return (self.y1 + self.y2) / 2

    @property
    def w(self):
        return self.x2 - self.x1

    @property
    def h(self):
        return self.y2 - self.y1

    @property
    def area(self):
        return self.w * self.h


@dataclass
class DetectionResult:
    """Everything the detector found in one frame, and when."""
    time: float
    detections: list = field(default_factory=list)


@dataclass
class Command:
    turn: float = 0.0  # -1 left .. +1 right (the left stick's X)
    forward: float = 0.0  # -1 reverse .. +1 forward (minus the left stick's Y)

    def sticks(self):
        """(leftX, leftY) for a DATA packet that makes the real rover do this (see rover.sticks)."""
        return rover_sticks(self.turn, self.forward)


@dataclass
class FollowConfig:
    hfov_deg: float = 66.0  # camera's horizontal field of view (Pi Camera Module 3: 66, wide: 102)
    flip_x: bool = False  # set if the camera image is mirrored (turns would go the wrong way)
    # What to follow: any class the detector knows (COCO: person, dog, sports ball, bottle, chair...)
    target_label: str = "person"
    # Which detections count
    min_conf: float = 0.5
    min_height: float = 0.08  # ignore people smaller than this fraction of the frame height
    confirm_frames: int = 2
    same_person_iou: float = 0.2  # overlap needed to treat a box as the person already followed
    smoothing: float = 0.5  # weight of each new box in the running average (1 = no smoothing)
    # Camera delay compensation
    latency: float = 0.35  # seconds from a frame being captured to its detections arriving (stream + YOLO)
    # deg/s the rover turns on the spot at turn = 1.0. Deliberately on the high side: too high only makes it
    # stop a little short and correct again; too low makes it overshoot and swing back and forth. To measure
    # it, turn on the spot at a known stick value for a few seconds, and divide degrees/second by that value.
    turn_rate: float = 300.0
    stall_turn: float = 0.15  # turning on the spot slower than this doesn't move the rover
    lead: float = 0.5  # follow a moving target's predicted direction at most this far ahead (s)
    # Facing the target
    aim_start_deg: float = 4.0  # turn on the spot once the target is (predicted) this far off centre...
    aim_stop_deg: float = 1.5  # ...until it's within this
    aim_gain: float = 2.5  # turn rate wanted per degree off centre, turning on the spot (deg/s per deg)
    settle: float = 0.1  # after a turn on the spot, wait for a frame taken this long after it stopped before
    #                      making another small correction (big ones, over 3x aim_start_deg, go straight away)
    steer_gain: float = 2.0  # the same while driving
    min_turn: float = 0.28  # smallest turn on the spot that actually moves the rover
    max_turn: float = 0.6
    # Following distance, judged by box height as a fraction of the frame height
    target_size: float = 0.65  # for people; other classes use target_sizes below
    target_sizes: dict = field(default_factory=lambda: {
        "dog": 0.35, "cat": 0.3, "sports ball": 0.15, "bottle": 0.3, "cup": 0.2, "chair": 0.55,
        "backpack": 0.35, "teddy bear": 0.35})
    # Obstacle guard: with a Clearance, don't drive forward into anything (other than the target) this close
    guard_dist: float = 0.6
    rover_width: float = 0.30
    size_deadband: float = 0.06  # start closing in when the box is this much too small...
    size_settle: float = 0.4  # ...and keep going until within this fraction of that
    reverse_band: float = 0.12  # back off only when the box is this much too big (so it doesn't rock back and forth)
    kp_forward: float = 2.0
    min_forward: float = 0.32
    max_forward: float = 0.75
    allow_reverse: bool = True  # back away if the person comes too close
    max_reverse: float = 0.35
    align_deg: float = 16.0  # only drive forward/back while the target is within this many degrees of centre
    # Losing and finding people
    lost_grace: float = 0.5  # seconds without the person before they count as lost
    lost_turn_time: float = 2.0
    lost_turn: float = 0.45
    search_turn: float = 0.42
    search_on: float = 0.6  # seconds turning per search pulse
    search_off: float = 0.5  # seconds still between pulses
    vision_timeout: float = 0.7  # detections older than this mean the camera/detector is down
    slew: float = 3.0  # fastest change in turn/forward per second when speeding up


def now_fresh(clearance, now, timeout):
    return now - clearance.time <= timeout


def iou(a, b):
    ix = max(0.0, min(a.x2, b.x2) - max(a.x1, b.x1))
    iy = max(0.0, min(a.y2, b.y2) - max(a.y1, b.y1))
    inter = ix * iy
    union = a.area + b.area - inter
    return inter / union if union > 0 else 0.0


def blend(old, new, k):
    return Detection(*(o + (n - o) * k for o, n in zip((old.x1, old.y1, old.x2, old.y2),
                                                        (new.x1, new.y1, new.x2, new.y2))),
                     conf=new.conf, label=new.label)


class PersonFollower:
    def __init__(self, config=None):
        self.cfg = config or FollowConfig()
        self.reset(0.0)

    def reset(self, now):
        self.state = SEARCH
        self.state_since = now
        self.target = None  # smoothed box of the person being followed
        self.last_seen = None  # result time the target was last in
        self.last_side = 1  # +1 right / -1 left: where to look first
        self.streak = 0  # consecutive results with the target in
        self.people = 0  # people in the latest result
        self._last_result = None
        self._last_now = now
        self.cmd = Command()
        self.reason = "starting"
        self._turning = self._driving = False
        self._reversing = False
        self._pivot_end = -1e9  # when the last turn on the spot stopped
        self.blocked = None  # distance of an obstacle the guard stopped for, this update
        self.clearance = None
        # Delay compensation
        self.heading = 0.0  # how far the rover has turned (deg, + = right), dead-reckoned from its commands
        self._headings = deque([(now, 0.0)])  # (time, heading), to look up where it was pointing earlier
        self.rate = self.cfg.turn_rate  # deg/s at turn = 1.0 (used for dead reckoning)
        self._world = None  # target direction in the dead-reckoned frame (deg), filtered
        self._world_v = 0.0  # ...and how fast it's moving across (deg/s)
        self._world_t = None  # capture time of the last measurement
        self._prev_meas = None  # (measured bearing, heading then, capture time) of the last measurement
        self.bearing_est = None  # predicted bearing of the target right now (deg)

    def engage(self, now):
        """Call when switching to autonomous: keep who we're looking at, but start from a standstill."""
        self.cmd = Command()
        self._last_now = now
        self._turning = self._driving = self._reversing = False
        self.blocked = None
        recent = self.last_seen is not None and now - self.last_seen <= self.cfg.lost_grace
        self._set(TRACK if recent and self.streak >= self.cfg.confirm_frames else SEARCH, now)

    # ---- helpers the dashboard uses ----

    def goal_size(self):
        """Box height (fraction of the frame) to keep the target at."""
        c = self.cfg
        return c.target_size if c.target_label == "person" else c.target_sizes.get(c.target_label, 0.35)

    def set_target(self, label, now):
        """Follow a different kind of object from now on."""
        if label != self.cfg.target_label:
            self.cfg.target_label = label
            self.reset(now)

    def bearing_deg(self, cx=None):
        """Angle to the target from straight ahead, + = right: the delay-compensated estimate for now
        (or, given an image x = cx, the angle of that point in the picture)."""
        if cx is None:
            if self.bearing_est is not None:
                return self.bearing_est
            if self.target is None:
                return None
            cx = self.target.cx
        offset = (cx - 0.5) * 2 * (-1 if self.cfg.flip_x else 1)
        return math.degrees(math.atan(offset * math.tan(math.radians(self.cfg.hfov_deg / 2))))

    # ---- delay compensation ----

    def _omega(self, cmd):
        """Turn rate (deg/s) a command gives. Turning on the spot below stall_turn doesn't move it."""
        if cmd.forward == 0 and abs(cmd.turn) < self.cfg.stall_turn:
            return 0.0
        return self.rate * cmd.turn

    def _heading_at(self, t):
        """Dead-reckoned heading at an earlier time t (interpolated)."""
        h = self._headings
        if t <= h[0][0]:
            return h[0][1]
        for (t0, h0), (t1, h1) in zip(reversed(list(h)[:-1]), reversed(list(h))):
            if t0 <= t:
                return h0 + (h1 - h0) * ((t - t0) / (t1 - t0) if t1 > t0 else 1.0)
        return h[-1][1]

    def _measure(self, pick, result_time, same):
        """Fold one detection into the target's direction estimate."""
        c = self.cfg
        tc = result_time - c.latency  # when the frame was captured
        b = self.bearing_deg(pick.cx)
        h = self._heading_at(tc)
        world = b + h
        if not same or self._world is None or self._world_t is None or tc - self._world_t > 1.0:
            self._world, self._world_v = world, 0.0
        else:
            gap = max(1e-3, tc - self._world_t)
            predicted = self._world + self._world_v * gap
            err = world - predicted
            self._world = predicted + 0.5 * err
            self._world_v = max(-60.0, min(60.0, self._world_v + 0.15 * err / gap))
        self._world_t = tc
        self._prev_meas = (b, h, tc)

    def _predict(self, now):
        """Where the target is now, relative to the rover (deg, + = right)."""
        if self._world is None:
            return None
        ahead = min(self.cfg.lead, max(0.0, now - self._world_t))
        return (self._world + self._world_v * ahead - self.heading + 180) % 360 - 180

    def target_visible(self, now):
        return self.last_seen is not None and now - self.last_seen <= self.cfg.lost_grace

    # ---- main loop ----

    def update(self, now, result, clearance=None):
        """New command for this instant. result is the latest DetectionResult (or None).

        clearance (optional, perception.Clearance): turns on the obstacle guard."""
        self.clearance = clearance
        dt = max(0.0, min(0.1, now - self._last_now))
        self._last_now = now
        # How far the rover turned since the last update, from what it was told to do
        self.heading += self._omega(self.cmd) * dt
        self._headings.append((now, self.heading))
        while len(self._headings) > 2 and now - self._headings[0][0] > 3.0:
            self._headings.popleft()
        if result is None or now - result.time > self.cfg.vision_timeout:
            self._set(NO_VISION, now)
            self.reason = "waiting for detections" if result is None else "detections stopped arriving"
            self.cmd = Command()  # stop straight away, no ramp
            return self.cmd
        if self.state == NO_VISION:
            self._set(SEARCH, now)
        self.blocked = None
        if result is not self._last_result:
            self._last_result = result
            self._observe(result)
        self.bearing_est = self._predict(now) if self.target_visible(now) else None
        self.cmd = self._ramp(self._decide(now), dt)
        return self.cmd

    def _set(self, state, now):
        if state != self.state:
            self.state, self.state_since = state, now

    def _observe(self, result):
        c = self.cfg
        people = [d for d in result.detections
                  if d.label == c.target_label and d.conf >= c.min_conf and d.h >= c.min_height]
        self.people = len(people)
        if not people:
            self.streak = 0
            return
        pick, same = None, False
        if self.target is not None:
            best = max(people, key=lambda d: iou(d, self.target))
            if iou(best, self.target) >= c.same_person_iou:
                pick, same = best, True
        if pick is None:
            # Nobody overlapping the one we had: take the biggest (usually the closest).
            pick = max(people, key=lambda d: d.area)
        self.target = blend(self.target, pick, c.smoothing) if same else pick
        self.streak = self.streak + 1 if same else 1
        self._measure(pick, result.time, same)
        self.last_seen = result.time
        offset = pick.cx - 0.5
        if abs(offset) > 0.05:
            self.last_side = (1 if offset > 0 else -1) * (-1 if c.flip_x else 1)

    def _decide(self, now):
        c = self.cfg
        visible = self.target_visible(now)
        if visible and (self.state == TRACK or self.streak >= c.confirm_frames):
            self._set(TRACK, now)
            return self._track()
        if self.state == TRACK:  # had them, now gone
            self._set(LOST, now)
        if visible and self.streak > 0:  # someone new: stop and make sure
            self._set(ACQUIRE, now)
            self.reason = f"{c.target_label} spotted, confirming ({self.streak}/{c.confirm_frames})"
            return Command()
        if self.state == ACQUIRE:
            self._set(SEARCH, now)
        if self.state == LOST:
            if now - self.state_since < c.lost_turn_time:
                self.reason = f"lost them, turning {'right' if self.last_side > 0 else 'left'} to where they went"
                return Command(turn=self.last_side * c.lost_turn)
            self._set(SEARCH, now)
            self.target = None
        # SEARCH: pulse the turn so the camera gets sharp frames between moves
        phase = (now - self.state_since) % (c.search_on + c.search_off)
        moving = phase < c.search_on
        what = "people" if c.target_label == "person" else f"a {c.target_label}"
        self.reason = f"searching for {what}, " + ("turning" if moving else "looking")
        return Command(turn=self.last_side * c.search_turn if moving else 0.0)

    def _track(self):
        c, t = self.cfg, self.target
        e = self.bearing_est if self.bearing_est is not None else self.bearing_deg(t.cx)  # deg, + = right
        err = self.goal_size() - t.h  # > 0: too far away
        forward = 0.0
        # Distance, with separate bands for closing in and backing off so it doesn't rock back and forth.
        self._driving = err > (c.size_deadband * c.size_settle if self._driving else c.size_deadband)
        self._reversing = c.allow_reverse and err < (-0.05 if self._reversing else -c.reverse_band)
        if abs(e) <= c.align_deg:
            if self._driving:
                forward = min(c.max_forward, c.min_forward + c.kp_forward * max(0.0, err - c.size_deadband))
            elif self._reversing:
                forward = -min(c.max_reverse, c.min_forward + c.kp_forward * max(0.0, -err - c.reverse_band))
        # Obstacle guard: don't drive forward into something that isn't the target.
        cl = getattr(self, "clearance", None)
        if forward > 0 and cl is not None and now_fresh(cl, self._last_now, c.vision_timeout):
            # The rover's path at guard distance (half its width + margin either side), minus the target.
            target_bins = set(range(cl.bin_of_x(t.x1), cl.bin_of_x(t.x2) + 1))
            path_deg = math.degrees(math.atan((c.rover_width / 2 + 0.1) / c.guard_dist))
            ahead = min([r for k, (r, b) in enumerate(zip(cl.ranges, cl.bearings()))
                         if abs(b) < path_deg and k not in target_bins] or [cl.max_range])
            if ahead < c.guard_dist:
                forward = 0.0
                self.blocked = ahead
        if forward:
            # Driving: the wheels are already turning, so steer smoothly with no minimum.
            self._turning = False
            turn = max(-c.max_turn, min(c.max_turn, c.steer_gain * e / self.rate))
        else:
            # Turning on the spot: aim at where the target is predicted to be, so the turn stops when the
            # rover is pointing at it, not a camera delay later. Needs at least min_turn to move at all.
            was_turning = self._turning
            settling = self._last_now - self._pivot_end < c.latency + c.settle  # no fresh frame since stopping
            start = c.aim_start_deg * (3 if settling else 1)
            self._turning = abs(e) > (c.aim_stop_deg if self._turning else start)
            if was_turning and not self._turning:
                self._pivot_end = self._last_now
            turn = 0.0
            if self._turning:
                want = c.aim_gain * e / self.rate
                turn = math.copysign(max(c.min_turn, min(c.max_turn, abs(want))), e)
        what = []
        if turn:
            what.append(f"turning {'right' if turn > 0 else 'left'}")
        if forward > 0:
            what.append("closing in")
        elif forward < 0:
            what.append("backing off")
        if self.blocked is not None:
            what.append(f"obstacle {self.blocked:.1f} m ahead, holding")
        name = c.target_label
        self.reason = "following: " + (", ".join(what) if what else f"holding, {name} centred")
        return Command(turn, forward)

    def _ramp(self, want, dt):
        """Speed up gradually, slow down immediately."""
        def axis(cur, target):
            if target == 0 or cur * target < 0:  # stopping or reversing: drop to zero at once
                cur = 0.0
            if abs(target) <= abs(cur):
                return target
            step = self.cfg.slew * dt
            return cur + max(-step, min(step, target - cur))
        return Command(axis(self.cmd.turn, want.turn), axis(self.cmd.forward, want.forward))


def with_overrides(config, **changes):
    """FollowConfig with some fields changed, ignoring ones left as None."""
    return replace(config, **{k: v for k, v in changes.items() if v is not None})
