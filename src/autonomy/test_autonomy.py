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


def person(cx=0.5, h=0.65, w=0.2, conf=0.8):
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
    cmd, _ = settle(f, [person(0.97, 0.3)])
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


if __name__ == "__main__":
    tests = [(name, fn) for name, fn in globals().items() if name.startswith("test_")]
    for name, fn in tests:
        fn()
        print(f"ok  {name}")
    print(f"\n{len(tests)} tests passed")
