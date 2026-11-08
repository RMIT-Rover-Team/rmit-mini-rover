"""Explore: drive around on its own and steer clear of obstacles.

Explorer takes a Clearance (free distance in each direction, see
perception.py) and returns a drive command, like PersonFollower does.

  CRUISE     drive forward toward the most open direction a rover-sized body
             fits through, slowing down as things get closer. A slowly
             drifting bias makes it wander instead of oscillating in a corridor.
  AVOID      something closer than stop_dist straight ahead: stop and turn on
             the spot toward the more open side, and keep turning that way
             until there's resume_dist of room ahead
  NO_VISION  no fresh clearance (camera down): stop

It never reverses: the camera only looks forward, so it can't see what's
behind. Turning on the spot doesn't move the rover into anything.

The camera's view is narrow, so an obstacle the rover is passing drops out of
sight while it's still beside it. Anything close at the edge of the view is
remembered for side_memory seconds, and the rover won't steer toward that side
(or speed up) until it's past.
"""
import math
from dataclasses import dataclass

from .follower import Command

CRUISE, AVOID, NO_VISION = "CRUISE", "AVOID", "NO_VISION"


@dataclass
class ExploreConfig:
    stop_dist: float = 0.75  # closer than this straight ahead: stop and turn
    resume_dist: float = 1.1  # turn until there's this much room ahead (hysteresis)
    slow_dist: float = 1.8  # start slowing down from here
    rover_width: float = 0.30  # metres; gaps narrower than this (plus margin) don't count
    margin: float = 0.12
    min_forward: float = 0.30
    max_forward: float = 0.50
    kp_steer: float = 0.9
    max_turn: float = 0.45
    avoid_turn: float = 0.42  # turning on the spot while avoiding
    min_turn_time: float = 0.4  # turn at least this long once avoiding
    wander: float = 0.25  # strength of the drifting preference for one side (0 = none)
    side_dist: float = 1.0  # something this close at the edge of the view...
    side_memory: float = 1.5  # ...stops turns toward that side for this long
    edge_deg: float = 22.0  # bearings beyond this count as the edge of the view
    vision_timeout: float = 0.7
    slew: float = 3.0


class Explorer:
    def __init__(self, config=None):
        self.cfg = config or ExploreConfig()
        self.reset(0.0)

    def reset(self, now):
        self.state = CRUISE
        self.state_since = now
        self.turn_dir = 1
        self.heading = 0.0  # bearing (deg) it is steering toward
        self.ahead = None  # clearance straight ahead (m)
        self.best = None  # most open direction (deg)
        self.cmd = Command()
        self.reason = "starting"
        self._last_now = now
        self.side_until = {-1: -1.0, 1: -1.0}  # side (-1 left, +1 right) -> keep clear of it until this time

    def engage(self, now):
        self.cmd = Command()
        self._last_now = now
        self._set(CRUISE, now)

    def _set(self, state, now):
        if state != self.state:
            self.state, self.state_since = state, now

    def gap_ranges(self, clearance):
        """How far the rover could drive in each direction: the nearest thing seen within half a rover
        width (+ margin) of that line, measured along it (a corridor check)."""
        r = clearance.ranges
        rad = [math.radians(b) for b in clearance.bearings()]
        half = self.cfg.rover_width / 2 + self.cfg.margin
        out = []
        for i in range(len(r)):
            e = r[i]
            for j in range(len(r)):
                d = abs(rad[j] - rad[i])
                if r[j] * math.sin(d) < half:
                    e = min(e, r[j] * math.cos(d))
            out.append(e)
        return out

    def update(self, now, clearance):
        c = self.cfg
        dt = max(0.0, min(0.1, now - self._last_now))
        self._last_now = now
        if clearance is None or now - clearance.time > c.vision_timeout:
            self._set(NO_VISION, now)
            self.reason = "no obstacle data from the camera, stopped"
            self.cmd = Command()
            return self.cmd
        if self.state == NO_VISION:
            self._set(CRUISE, now)
        gaps = self.gap_ranges(clearance)
        bearings = clearance.bearings()
        half_fov = clearance.hfov_deg / 2
        mid = len(gaps) // 2
        self.ahead = min(gaps[mid - 1:mid + 1])
        left, right = sum(gaps[:mid]) / mid, sum(gaps[mid:]) / (len(gaps) - mid)
        for side in (-1, 1):
            edge = [r for r, b in zip(clearance.ranges, bearings) if b * side > c.edge_deg]
            if edge and min(edge) < c.side_dist:
                self.side_until[side] = now + c.side_memory
        close_side = {side for side in (-1, 1) if now < self.side_until[side]}

        if self.state == CRUISE and self.ahead < c.stop_dist:
            self._set(AVOID, now)
            self.turn_dir = 1 if right >= left else -1
            if self.turn_dir in close_side and -self.turn_dir not in close_side:
                self.turn_dir = -self.turn_dir  # don't swing toward something just beside us
        if self.state == AVOID:
            if self.ahead >= c.resume_dist and now - self.state_since >= c.min_turn_time:
                self._set(CRUISE, now)
            else:
                self.best = None
                self.reason = (f"blocked {self.ahead:.1f} m ahead, turning "
                               f"{'right' if self.turn_dir > 0 else 'left'} to find a way")
                want = Command(turn=self.turn_dir * c.avoid_turn)
                self.cmd = self._ramp(want, dt)
                return self.cmd

        # CRUISE: score each direction by how open it is, preferring straight on and the wander side.
        bias = c.wander * math.sin(now * 0.13) * math.sin(now * 0.051 + 1.0)  # slow, irregular drift
        best_i, best_score = mid, -1e9
        for i, (g, b) in enumerate(zip(gaps, bearings)):
            score = (min(g, clearance.max_range) / clearance.max_range
                     - 0.35 * abs(b) / half_fov
                     - 0.15 * abs(b - self.heading) / half_fov
                     + bias * b / half_fov)
            if any(b * side > 3 for side in close_side):
                continue  # recently passed something on that side: don't turn into it
            if g >= c.stop_dist and score > best_score:
                best_i, best_score = i, score
        self.best = bearings[best_i]
        self.heading = self.best
        turn = 0.0 if abs(self.best) < 3 else max(-c.max_turn, min(c.max_turn, c.kp_steer * self.best / half_fov))
        for side in close_side:  # never steer toward something just beside us
            turn = min(turn, 0.0) if side > 0 else max(turn, 0.0)
        room = (self.ahead - c.stop_dist) / max(1e-3, c.slow_dist - c.stop_dist)
        forward = c.min_forward + (c.max_forward - c.min_forward) * max(0.0, min(1.0, room))
        if abs(self.best) > half_fov * 0.6 or close_side:
            forward = c.min_forward  # sharp turn coming, or passing something: go slowly
        self.reason = (f"exploring, {self.ahead:.1f} m clear ahead"
                       + (f", heading {'right' if self.best > 0 else 'left'} {abs(self.best):.0f}°"
                          if abs(self.best) > 3 else ""))
        self.cmd = self._ramp(Command(turn, forward), dt)
        return self.cmd

    def _ramp(self, want, dt):
        def axis(cur, target):
            if target == 0 or cur * target < 0:
                cur = 0.0
            if abs(target) <= abs(cur):
                return target
            step = self.cfg.slew * dt
            return cur + max(-step, min(step, target - cur))
        return Command(axis(self.cmd.turn, want.turn), axis(self.cmd.forward, want.forward))
