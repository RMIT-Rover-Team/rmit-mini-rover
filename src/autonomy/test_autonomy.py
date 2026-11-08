"""Tests for the autonomy package. Run with either:

    python src/autonomy/test_autonomy.py
    python -m pytest src/autonomy
"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from autonomy import sim  # noqa: E402
from autonomy.follower import (ACQUIRE, LOST, NO_VISION, SEARCH, TRACK, Detection,  # noqa: E402
                               DetectionResult, FollowConfig, PersonFollower)
from autonomy.rover import body_motion, mix, mix_packet  # noqa: E402


def person(cx=0.5, h=0.65, w=0.2, conf=0.8):  # noqa: D103
    return Detection(cx - w / 2, 1 - h, cx + w / 2, 1.0, conf=conf)


def settle(follower, boxes, t0=0.0, frames=6, step=1 / 15):
    """Feed the same detections for a few frames; returns the last command and time."""
    t = t0
    cmd = None
    for _ in range(frames):
        result = DetectionResult(t, list(boxes))
        for k in range(4):  # several control ticks per detection, like the 60 Hz dashboard
            cmd = follower.update(t + k * step / 4, result)
        t += step
    return cmd, t


# ---- the mixer copy matches control_listener_d.cpp ----

def test_mixer():
    assert mix(0, 0) == ((0, 0, 0, 0), "IDLE")
    assert mix(0, -1) == ((100, 100, 100, 100), "DRIVE")
    assert mix(1, 0) == ((100, 100, -100, -100), "PIVOT")
    # forward 100 + turn 50 -> left 150, right 50, scaled by the peak (150) with C++ truncation
    assert mix(0.5, -1) == ((100, 100, 33, 33), "DRIVE")
    assert mix(-0.33, 0.5)[0] == (-83, -83, -17, -17)
    assert mix(0.5, -1, brake=1) == ((0, 0, 0, 0), "BRAKE")
    assert mix(0, 0, strafe_right=1)[0] == (-50, 50, -50, 50)
    assert mix_packet("DATA:0.50:0.00:0.00:0:0:0:0:0:0:-1.00:-1.00:-1.00") == mix(0.5, -1)
    assert body_motion((50, 50, -50, -50)) == (0, 0, 50)


# ---- the real rover (measured on the robot, see rover.py) ----

def test_real_rover_directions():
    from autonomy.rover import physical, sticks
    # Measured: stick up arrives as left_ud = +1, and the rover drives forward.
    motors, _ = mix(0, 1.0)
    assert all(m < 0 for m in motors), "the Pi mixer makes negative values for left_ud = +1"
    assert all(m > 0 for m in physical(motors)), "...which is the real rover going forward"
    # Stick right (turn +1) turns the real rover right (clockwise).
    assert body_motion(physical(mix(1.0, 0)[0]))[2] > 0
    # The autonomy's commands come out the right way round.
    lx, ly = sticks(0, 0.5)
    assert body_motion(physical(mix(lx, ly)[0]))[1] > 0, "forward command drives forward"
    lx, ly = sticks(0.5, 0)
    assert body_motion(physical(mix(lx, ly)[0]))[2] > 0, "right command turns right"
    lx, ly = sticks(-0.5, 0)
    assert body_motion(physical(mix(lx, ly)[0]))[2] < 0, "left command turns left"


# ---- follower behaviours ----

def test_centred_person_at_distance_holds_still():
    f = PersonFollower()
    cmd, _ = settle(f, [person(0.5, 0.65)])
    assert f.state == TRACK
    assert cmd.turn == 0 and cmd.forward == 0


def test_turns_toward_person():
    f = PersonFollower()
    cmd, _ = settle(f, [person(0.85)])
    assert cmd.turn > 0, "person on the right -> turn right"
    f = PersonFollower()
    cmd, _ = settle(f, [person(0.15)])
    assert cmd.turn < 0, "person on the left -> turn left"


def test_drives_to_keep_distance():
    f = PersonFollower()
    cmd, _ = settle(f, [person(0.5, 0.3)])
    assert cmd.forward > 0, "small box (far away) -> drive forward"
    f = PersonFollower()
    cmd, _ = settle(f, [person(0.5, 0.95)])
    assert cmd.forward < 0, "huge box (too close) -> back off"
    f = PersonFollower(FollowConfig(allow_reverse=False))
    cmd, _ = settle(f, [person(0.5, 0.95)])
    assert cmd.forward == 0


def test_does_not_drive_forward_until_facing():
    f = PersonFollower()
    cmd, _ = settle(f, [person(0.97, 0.3)], frames=2)  # just confirmed: far off to the right
    assert cmd.turn > 0 and cmd.forward == 0


def test_one_detection_is_not_enough():
    f = PersonFollower()
    f.update(0.0, DetectionResult(0.0, []))
    cmd = f.update(0.1, DetectionResult(0.1, [person(0.8)]))
    assert f.state == ACQUIRE and cmd.turn == 0 and cmd.forward == 0


def test_ignores_low_confidence_and_tiny_boxes():
    f = PersonFollower()
    settle(f, [person(0.8, conf=0.2), person(0.2, h=0.03), Detection(0.4, 0.4, 0.6, 0.9, label="chair")])
    assert f.state == SEARCH


def test_follows_the_same_person_not_a_bigger_newcomer():
    f = PersonFollower()
    settle(f, [person(0.3, 0.5, w=0.15)])
    first = f.target.cx
    settle(f, [person(0.32, 0.5, w=0.15), person(0.8, 0.9, w=0.3)], t0=1.0)
    assert abs(f.target.cx - first) < 0.05


def test_search_pulses_then_finds():
    f = PersonFollower()
    turns = []
    for k in range(120):
        t = k / 60
        turns.append(f.update(t, DetectionResult(t, [])).turn)
    assert f.state == SEARCH
    assert any(v > 0 for v in turns) and any(v == 0 for v in turns[10:]), "turns in pulses"


def test_lost_turns_toward_last_side_then_searches():
    f = PersonFollower()
    _, t = settle(f, [person(0.9)])
    cmd = None
    for k in range(int(1.5 * 60)):
        now = t + k / 60
        cmd = f.update(now, DetectionResult(now, []))
    assert f.state == LOST and cmd.turn > 0
    for k in range(int(3 * 60)):
        now = t + 1.5 + k / 60
        f.update(now, DetectionResult(now, []))
    assert f.state == SEARCH and f.target is None


def test_stops_without_vision():
    f = PersonFollower()
    _, t = settle(f, [person(0.5, 0.3)])
    assert f.cmd.forward > 0
    cmd = f.update(t + 0.1, None)
    assert f.state == NO_VISION and cmd.turn == 0 and cmd.forward == 0
    f2 = PersonFollower()
    _, t = settle(f2, [person(0.5, 0.3)])
    cmd = f2.update(t + 2.0, DetectionResult(t, [person(0.5, 0.3)]))  # stale result
    assert f2.state == NO_VISION and cmd.forward == 0


def test_flip_x_reverses_turns():
    f = PersonFollower(FollowConfig(flip_x=True))
    cmd, _ = settle(f, [person(0.85)])
    assert cmd.turn < 0


def test_speeds_up_gradually_stops_at_once():
    f = PersonFollower()
    f.update(0.0, DetectionResult(0.0, [person(0.5, 0.2)]))
    f.update(0.05, DetectionResult(0.05, [person(0.5, 0.2)]))
    first = f.update(0.07, DetectionResult(0.07, [person(0.5, 0.2)])).forward
    assert 0 < first < f.cfg.max_forward
    stopped = f.update(0.08, None)
    assert stopped.forward == 0


# ---- closed loop in the simulator ----

def test_closed_loop_finds_faces_and_follows():
    for seed in (1, 2, 3):
        samples = sim.run(60, seed=seed)
        first_track = next(t for t, state, *_ in samples if state == TRACK)
        tracking = [s for s in samples if s[1] == TRACK]
        bearings = sorted(abs(s[3]) for s in tracking)
        distances = sorted(s[2] for s in tracking)
        assert first_track < 12, f"seed {seed}: took {first_track:.1f}s to find the person"
        assert len(tracking) / len(samples) > 0.75, f"seed {seed}: tracked only {len(tracking) / len(samples):.0%}"
        assert bearings[len(bearings) // 2] < 8, f"seed {seed}: not facing the person"
        assert min(s[2] for s in samples) > 0.8, f"seed {seed}: got too close"
        assert distances[int(len(distances) * 0.95)] < 5.0, f"seed {seed}: fell behind"
        moving = [(s[4] != 0, s[5] != 0) for s in tracking]
        start_stops = sum(1 for p, q in zip(moving, moving[1:]) if p != q)
        assert start_stops / (len(tracking) / 60) < 1.5, f"seed {seed}: motors keep flicking on and off"


def test_no_back_and_forth_with_camera_delay():
    """With 0.35-0.5 s of camera/YOLO delay (and the rover turning faster or slower than the follower
    assumes), it shouldn't swing left and right across the person."""
    for latency in (0.35, 0.5):
        for spin in (2.0, 4.5):
            samples = sim.run(45, seed=1, latency=latency, max_spin=spin)
            tracking = [s for s in samples if s[1] == TRACK]
            swings, side = 0, 0
            for s in tracking:
                if abs(s[3]) > 6:
                    now_side = 1 if s[3] > 0 else -1
                    swings += side != 0 and now_side != side
                    side = now_side
            per_min = swings / (len(tracking) / 60) * 60
            bearings = sorted(abs(s[3]) for s in tracking)
            assert per_min < 12, f"latency {latency}, spin {spin}: {per_min:.0f} swings a minute"
            assert bearings[len(bearings) // 2] < 8, f"latency {latency}, spin {spin}: not facing the person"
            assert len(tracking) / len(samples) > 0.8


# ---- perception: free floor from a camera frame ----

def synthetic_frame(boxes=(), shadow=False, seed=0):
    """1280x720 RGB: beige floor below a level horizon with a lighting gradient and noise, plus boxes
    (x1, x2, y_top, y_bottom as fractions, colour) standing on the floor."""
    import numpy as np
    rng = np.random.default_rng(seed)
    h, w = 720, 1280
    img = np.zeros((h, w, 3), np.float32)
    img[:] = (70, 75, 85)
    grad = 0.8 + 0.4 * (np.arange(h) / h)
    img[h // 2:] = np.array([120, 110, 95], np.float32) * grad[h // 2:, None, None]
    img += rng.normal(0, 4, img.shape)
    if shadow:
        img[int(h * 0.62):int(h * 0.75), 150:420] *= 0.8
    for x1, x2, top, bottom, colour in boxes:
        img[int(h * top):int(h * bottom), int(w * x1):int(w * x2)] = colour
    return np.clip(img, 0, 255).astype(np.uint8)


def test_perception_finds_obstacle_and_ignores_shadow():
    from autonomy.perception import CameraGeometry, FloorFreeSpace
    ff = FloorFreeSpace(CameraGeometry(height=0.2, horizon=0.5))
    c = ff.estimate(synthetic_frame([(0.70, 0.90, 0.55, 0.80, (200, 90, 40))], shadow=True), 0.0)
    expected = ff.geo.row_to_distance(0.80, 3.0)
    box_bins = range(c.bin_of_x(0.72), c.bin_of_x(0.88) + 1)
    assert all(abs(c.ranges[k] - expected) < 0.15 for k in box_bins), "box read at the right distance"
    assert all(c.ranges[k] == c.max_range for k in range(0, 20)), "open floor and the shadow read as clear"


def test_perception_closer_obstacle_reads_closer():
    from autonomy.perception import FloorFreeSpace
    ff = FloorFreeSpace()
    ff.estimate(synthetic_frame(), 0.0)  # it has seen clear floor first, as it would while driving
    near = ff.estimate(synthetic_frame([(0.4, 0.6, 0.6, 0.83, (40, 60, 160))]), 0.1)
    far = ff.estimate(synthetic_frame([(0.4, 0.6, 0.52, 0.62, (40, 60, 160))]), 0.2)
    assert abs(near.ahead() - ff.geo.row_to_distance(0.83, 3.0)) < 0.15
    assert abs(far.ahead() - ff.geo.row_to_distance(0.62, 3.0)) < 0.3
    assert near.ahead() < far.ahead() < near.max_range


def test_perception_adds_detections():
    from autonomy.perception import FloorFreeSpace
    ff = FloorFreeSpace()
    chair = Detection(0.1, 0.4, 0.25, 0.7, conf=0.8, label="chair")
    c = ff.estimate(synthetic_frame(), 0.0, detections=[chair])
    assert c.ranges[c.bin_of_x(0.15)] < c.max_range, "a detected object counts as an obstacle"
    c2 = ff.estimate(synthetic_frame(), 0.0, detections=[chair], ignore=chair)
    assert c2.ranges[c2.bin_of_x(0.15)] == c2.max_range, "...unless it's the one being followed"


def test_perception_something_right_in_front_blocks():
    from autonomy.perception import FloorFreeSpace
    ff = FloorFreeSpace()
    ff.estimate(synthetic_frame(), 0.0)  # learn the floor
    c = ff.estimate(synthetic_frame([(0.2, 0.8, 0.5, 1.0, (30, 30, 30))]), 0.1)
    assert c.ahead() <= c.blind + 1e-6


# ---- explore ----

def clear(ranges, t=0.0):
    from autonomy.perception import Clearance
    return Clearance(t, list(ranges))


def test_explore_cruises_when_clear_and_stops_when_blocked():
    from autonomy.explorer import AVOID, CRUISE, Explorer
    ex = Explorer()
    cmd = None
    for k in range(30):
        cmd = ex.update(k / 30, clear([3.0] * 32, k / 30))
    assert ex.state == CRUISE and cmd.forward > 0
    ranges = [3.0] * 32
    ranges[12:20] = [0.5] * 8  # wall straight ahead
    cmd = ex.update(1.05, clear(ranges, 1.05))
    assert ex.state == AVOID and cmd.forward == 0 and cmd.turn != 0


def test_explore_turns_toward_open_side():
    from autonomy.explorer import Explorer
    ex = Explorer()
    ranges = [3.0] * 16 + [0.5] * 16  # right half blocked
    for k in range(6):  # a few frames: it speeds up gradually
        cmd = ex.update(k / 30, clear(ranges, k / 30))
    assert cmd.turn < 0, "turns left, away from the blocked side"


def test_explore_steers_around_obstacle():
    from autonomy.explorer import Explorer
    ex = Explorer()
    ranges = [3.0] * 32
    ranges[14:19] = [1.4] * 5  # something ahead, slightly right, still far enough to steer round
    for k in range(10):
        cmd = ex.update(k / 15, clear(ranges, k / 15))
    assert cmd.forward > 0 and cmd.turn < 0


def test_explore_stops_without_vision():
    from autonomy.explorer import NO_VISION, Explorer
    ex = Explorer()
    ex.update(0.0, clear([3.0] * 32))
    cmd = ex.update(2.0, clear([3.0] * 32, 0.0))
    assert ex.state == NO_VISION and cmd.forward == 0 and cmd.turn == 0


def test_explore_closed_loop_never_hits_anything():
    import math
    for seed, start in ((1, (0, 0, 0)), (2, (0, 0, 2.0)), (3, (-2.5, 3.5, 3.9)), (4, (3.0, -3.0, -0.8))):
        samples, world = sim.run_explore(90, seed=seed, start=start)
        travelled = sum(math.hypot(b[2] - a[2], b[3] - a[3]) for a, b in zip(samples, samples[1:]))
        cells = {(int(x // 1), int(y // 1)) for _, _, x, y, _ in samples}
        assert world.bumps == 0, f"seed {seed}: drove into something"
        assert min(s[4] for s in samples) > 0.02, f"seed {seed}: too close"
        assert travelled > 15, f"seed {seed}: only travelled {travelled:.1f} m"
        assert len(cells) > 15, f"seed {seed}: stayed in {len(cells)} square metres"


# ---- follower: other targets, obstacle guard ----

def test_follower_follows_other_classes():
    f = PersonFollower(FollowConfig(target_label="sports ball"))
    ball = Detection(0.75, 0.6, 0.85, 0.72, conf=0.8, label="sports ball")
    cmd, _ = settle(f, [person(0.2), ball], frames=2)
    assert f.state == TRACK and f.target.label == "sports ball" and cmd.turn > 0


def test_follower_set_target_resets():
    f = PersonFollower()
    settle(f, [person(0.5)])
    f.set_target("dog", 1.0)
    assert f.state == SEARCH and f.target is None and f.cfg.target_label == "dog"


def test_obstacle_guard_holds_forward():
    from autonomy.perception import Clearance
    f = PersonFollower()
    boxes = [person(0.5, 0.3)]  # far away: wants to drive forward
    cmd, t = settle(f, boxes)
    assert cmd.forward > 0
    ranges = [3.0] * 32
    for k in (10, 11):  # obstacle in the rover's path, just beside the person (who is in bins 12-19)
        ranges[k] = 0.45
    cmd = f.update(t, DetectionResult(t, boxes), Clearance(t, ranges))
    assert cmd.forward == 0 and f.blocked is not None
    ranges = [3.0] * 32
    ranges[15:17] = [0.45, 0.45]  # only the person's own columns are "close": that's the person, not an obstacle
    cmd = f.update(t + 0.05, DetectionResult(t + 0.05, boxes), Clearance(t + 0.05, ranges))
    assert cmd.forward > 0


if __name__ == "__main__":
    tests = [(name, fn) for name, fn in globals().items() if name.startswith("test_")]
    for name, fn in tests:
        fn()
        print(f"ok  {name}")
    print(f"\n{len(tests)} tests passed")
