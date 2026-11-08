"""What the rover does with a drive command.

A Python copy of the mixer in src/controllers/daniel/control_listener_d.cpp,
so the laptop side (the dashboard, the simulator, the tests) can work out each
wheel's output from the same stick values the Pi receives. Keep it in step with
the C++ if the mixer there changes.

Packet values are what control_listener_d.cpp reads: turn_stick -1 .. +1 and
left_ud -1 .. +1. physical() and sticks() below translate between those and
what the real rover does.
"""

# The end of the rover the C++ code calls the front is physically the BACK.
# Measured: pushing the stick up sends left_ud = +1 (the Mac reports the Xbox stick's Y axis
# as up = +1), the mixer turns that into negative wheel values, and the rover drives
# physically forward; and stick right (turn +1) turns it physically right. Both only fit if
# every real wheel is the diagonally opposite C++ wheel turning the other way.
# If the motors are rewired or the C++ front is fixed, set this to False.
FRONT_IS_CPP_REAR = True

# Packet left_ud sign that drives physically forward (follows from the above).
FORWARD_STICK = 1 if FRONT_IS_CPP_REAR else -1

# Real wheels: (code, name, C++ wheel index, (pin that drives it physically forward, pin for backward))
_CPP_PINS = [(23, 26), (24, 27), (1, 0), (16, 15)]  # LF, LR, RF, RR in control_listener_d.cpp: (FWD, BWD)
if FRONT_IS_CPP_REAR:
    _MAP = [3, 2, 1, 0]  # real LF = C++ RR, real LR = C++ RF, real RF = C++ LR, real RR = C++ LF
    WHEELS = [(code, name, k, (_CPP_PINS[k][1], _CPP_PINS[k][0]))
              for (code, name), k in zip((("LF", "LEFT FRONT"), ("LR", "LEFT REAR"),
                                          ("RF", "RIGHT FRONT"), ("RR", "RIGHT REAR")), _MAP)]
else:
    WHEELS = [(code, name, k, _CPP_PINS[k])
              for k, (code, name) in enumerate((("LF", "LEFT FRONT"), ("LR", "LEFT REAR"),
                                                ("RF", "RIGHT FRONT"), ("RR", "RIGHT REAR")))]
CPP_NAMES = ["LF", "LR", "RF", "RR"]


def physical(motors):
    """C++ wheel outputs (LF, LR, RF, RR) -> what the real wheels do, + = physically forward."""
    if FRONT_IS_CPP_REAR:
        lf, lr, rf, rr = motors
        return -rr, -rf, -lr, -lf
    return tuple(motors)


def sticks(turn, forward):
    """Physical command (turn + = right, forward + = forward, each -1..1) -> packet (leftX, leftY)."""
    return round(turn, 2), round(forward * FORWARD_STICK, 2)


def mix(turn_stick, left_ud, brake=0, strafe_left=0, strafe_right=0):
    """((lf, lr, rf, rr), mode) for one packet's values, each wheel -100..100."""
    if brake:
        return (0, 0, 0, 0), "BRAKE"
    if strafe_right:
        return (-50, 50, -50, 50), "STRAFE R"
    if strafe_left:
        return (50, -50, 50, -50), "STRAFE L"
    forward, turn = int(-left_ud * 100), int(turn_stick * 100)  # int() truncates like static_cast
    if forward == 0 and turn == 0:
        return (0, 0, 0, 0), "IDLE"
    left, right = forward + turn, forward - turn
    peak = max(abs(left), abs(right), 100)
    left, right = int(left * 100 / peak), int(right * 100 / peak)  # C++ integer division truncates
    left, right = max(-100, min(100, left)), max(-100, min(100, right))
    return (left, left, right, right), "PIVOT" if forward == 0 else "DRIVE"


def mix_packet(message):
    """mix() for a DATA packet, DATA:leftX:rightX:rightY:A:B:X:Y:LB:RB:LT:RT:leftY.

    Parsed from the packet text so it sees the same rounded values the Pi does."""
    f = message.split(":")
    return mix(float(f[1]), float(f[12]), brake=int(f[4]), strafe_left=int(f[8]), strafe_right=int(f[9]))


def body_motion(motors):
    """Chassis motion from four real wheel outputs (see physical()): (strafe, forward, clockwise), each %."""
    lf, lr, rf, rr = motors
    return (-lf + lr - rf + rr) / 4, (lf + lr + rf + rr) / 4, (lf + lr - rf - rr) / 4
