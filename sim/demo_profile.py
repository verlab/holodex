"""Command profile shared by the MuJoCo, Genesis and Gazebo demos, so the three simulators
can be compared on exactly the same cmd_vel sequence (body frame, firmware units)."""
import math

# (duration s, label, function t -> (vx m/s, vy m/s, wz rad/s))
SEGMENTS = [
    (1.0, "idle", lambda t: (0, 0, 0)),
    (3.0, "forward 0.4 m/s", lambda t: (0.4, 0, 0)),
    (3.0, "strafe left 0.3 m/s", lambda t: (0, 0.3, 0)),
    (3.0, "diagonal", lambda t: (-0.3, -0.3, 0)),
    (3.0, "spin 1 rad/s", lambda t: (0, 0, 1.0)),
    (2.5, "strafe right", lambda t: (0, -0.3, 0)),
    (8.0, "figure-8 (holonomic)", lambda t: (0.35 * math.cos(2 * math.pi * t / 8), 0.35 * math.sin(4 * math.pi * t / 8), 0)),
    (1.0, "stop", lambda t: (0, 0, 0)),
]
DURATION = sum(s[0] for s in SEGMENTS)


def command(t):
    """Return ((vx, vy, wz), label) at time t [s]."""
    t0 = 0.0
    for dur, label, fn in SEGMENTS:
        if t < t0 + dur:
            return fn(t - t0), label
        t0 += dur
    return (0, 0, 0), "done"
