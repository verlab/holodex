"""Bridge to the simulator's code (sim/genesis/rl) without Genesis.

The runtime reuses the training code itself (train_student.Odom/Hist/Student, classical.Strong) instead of a port.
Those modules import holodex_env, which imports Genesis; on the robot that module is replaced by this stub, which
carries only the constants they need. replay_check.py compares them with the simulator's (recorded by record_sim.py).
"""
import os
import sys
import types

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, "..", ".."))
RL = os.path.join(REPO, "sim", "genesis", "rl")

# sim/genesis/demo.py (from description/holodex_description/config/holodex.yaml)
R_WHEEL, K_LEVER = 0.0625, 0.192 + 0.215      # wheel radius, lx + ly
MAX_W, MAX_DW = 25.0, 50.0                    # simulated firmware limits [rad/s], [rad/s^2]
# holodex_env.IK: wheel_w (FL, FR, RL, RR; + = rolls forward) = IK @ (vx, vy, wz)
IK = [[c / R_WHEEL for c in row] for row in ((1, -1, -K_LEVER), (1, 1, K_LEVER), (1, 1, -K_LEVER), (1, -1, K_LEVER))]
PRIV = dict(friction=slice(0, 4), payload_kg=slice(4, 5), com_offset=slice(5, 8), torque=slice(8, 12),
            heading_err=slice(12, 13), twist=slice(13, 16), rolling=slice(16, 17), pos_err=slice(17, 19))


def install():
    """Make sim/genesis/rl importable; stub holodex_env/genesis unless the real ones load (simulator machines)."""
    if RL not in sys.path:
        sys.path.insert(0, RL)
    try:
        import genesis  # noqa: F401
        return False                          # real simulator present: use the real holodex_env
    except ImportError:
        pass
    m = types.ModuleType("holodex_env")
    m.PRIV, m.IK, m.DELAY_MAX, m.EnvCfg, m.HolodexEnv = PRIV, IK, 4, object, type("HolodexEnv", (), dict(num_obs=21))
    sys.modules.setdefault("holodex_env", m)
    return True
