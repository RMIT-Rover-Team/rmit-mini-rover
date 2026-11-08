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

Everything is in normalised image coordinates (0..1), so it doesn't depend on
the camera's resolution. The numbers in FollowConfig are starting points:
min_turn / min_forward especially depend on how much PWM the motors need
before they move.
"""
import math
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
    # Which detections count
    min_conf: float = 0.5
    min_height: float = 0.08  # ignore people smaller than this fraction of the frame height
    confirm_frames: int = 2
    same_person_iou: float = 0.2  # overlap needed to treat a box as the person already followed
    smoothing: float = 0.5  # weight of each new box in the running average (1 = no smoothing)
    # Facing the person
    turn_deadband: float = 0.10  # start turning when the person is further off-centre than this (fraction of half width)
    turn_settle: float = 0.4  # ...and keep turning until they're within this much of the deadband (hysteresis)
    kp_turn: float = 0.8  # turning on the spot
    kp_steer: float = 0.6  # steering while driving
    min_turn: float = 0.28  # smallest turn that actually moves the rover
    max_turn: float = 0.55
    # Following distance, judged by box height as a fraction of the frame height
    target_size: float = 0.65
    size_deadband: float = 0.06
    size_settle: float = 0.4  # once moving, keep going until within this much of the deadband
    kp_forward: float = 1.6
    min_forward: float = 0.30
    max_forward: float = 0.60
    allow_reverse: bool = True  # back away if the person comes too close
    max_reverse: float = 0.35
    align_window: float = 0.45  # only drive forward/back while the person is this well centred
    # Losing and finding people
    lost_grace: float = 0.5  # seconds without the person before they count as lost
    lost_turn_time: float = 2.0
    lost_turn: float = 0.45
    search_turn: float = 0.42
    search_on: float = 0.6  # seconds turning per search pulse
    search_off: float = 0.5  # seconds still between pulses
    vision_timeout: float = 0.7  # detections older than this mean the camera/detector is down
    slew: float = 3.0  # fastest change in turn/forward per second when speeding up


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

    def engage(self, now):
        """Call when switching to autonomous: keep who we're looking at, but start from a standstill."""
        self.cmd = Command()
        self._last_now = now
        self._turning = self._driving = False
        recent = self.last_seen is not None and now - self.last_seen <= self.cfg.lost_grace
        self._set(TRACK if recent and self.streak >= self.cfg.confirm_frames else SEARCH, now)

    # ---- helpers the dashboard uses ----

    def bearing_deg(self, cx=None):
        """Angle to the target (or to image x = cx) from straight ahead, + = right."""
        if cx is None:
            if self.target is None:
                return None
            cx = self.target.cx
        offset = (cx - 0.5) * 2 * (-1 if self.cfg.flip_x else 1)
        return math.degrees(math.atan(offset * math.tan(math.radians(self.cfg.hfov_deg / 2))))

    def target_visible(self, now):
        return self.last_seen is not None and now - self.last_seen <= self.cfg.lost_grace

    # ---- main loop ----

    def update(self, now, result):
        """New command for this instant. result is the latest DetectionResult (or None)."""
        dt = max(0.0, min(0.1, now - self._last_now))
        self._last_now = now
        if result is None or now - result.time > self.cfg.vision_timeout:
            self._set(NO_VISION, now)
            self.reason = "waiting for detections" if result is None else "detections stopped arriving"
            self.cmd = Command()  # stop straight away, no ramp
            return self.cmd
        if self.state == NO_VISION:
            self._set(SEARCH, now)
        if result is not self._last_result:
            self._last_result = result
            self._observe(result)
        self.cmd = self._ramp(self._decide(now), dt)
        return self.cmd

    def _set(self, state, now):
        if state != self.state:
            self.state, self.state_since = state, now

    def _observe(self, result):
        c = self.cfg
        people = [d for d in result.detections
                  if d.label == "person" and d.conf >= c.min_conf and d.h >= c.min_height]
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
            self.reason = f"person spotted, confirming ({self.streak}/{c.confirm_frames})"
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
        self.reason = "searching for people, " + ("turning" if moving else "looking")
        return Command(turn=self.last_side * c.search_turn if moving else 0.0)

    def _track(self):
        c, t = self.cfg, self.target
        ex = (t.cx - 0.5) * 2 * (-1 if c.flip_x else 1)  # -1 left edge .. +1 right edge
        mag = abs(ex)
        err = c.target_size - t.h  # > 0: too far away
        forward = 0.0
        # Same hysteresis for distance: start moving outside the deadband, stop well inside it.
        self._driving = abs(err) > (c.size_deadband * c.size_settle if self._driving else c.size_deadband)
        if mag <= c.align_window and self._driving:
            push = c.min_forward + c.kp_forward * max(0.0, abs(err) - c.size_deadband)
            if err > 0:
                forward = min(c.max_forward, push)
            elif c.allow_reverse:
                forward = -min(c.max_reverse, push)
        if forward:
            # Driving: the wheels are already turning, so steer smoothly with no minimum.
            self._turning = False
            turn = max(-c.max_turn, min(c.max_turn, c.kp_steer * ex))
        else:
            # Turning on the spot needs at least min_turn to move. Hysteresis stops the turn
            # flicking on and off while the person sits on the edge of the deadband.
            self._turning = mag > (c.turn_deadband * c.turn_settle if self._turning else c.turn_deadband)
            turn = 0.0
            if self._turning:
                turn = math.copysign(min(c.max_turn, c.min_turn + c.kp_turn * max(0.0, mag - c.turn_deadband)), ex)
        what = []
        if turn:
            what.append(f"turning {'right' if turn > 0 else 'left'}")
        if forward > 0:
            what.append("closing in")
        elif forward < 0:
            what.append("backing off")
        self.reason = "following: " + (", ".join(what) if what else "holding, person centred")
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
