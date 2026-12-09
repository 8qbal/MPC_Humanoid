"""Run: uv run python testing/stage4/test_budget.py  (module loaded by path, no Isaac)"""

import importlib.util
import math
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
spec = importlib.util.spec_from_file_location("budget", ROOT / "source/MPC_Humanoid/MPC_Humanoid/mpc/budget.py")
B = importlib.util.module_from_spec(spec)
spec.loader.exec_module(B)


def test_geometric_reach():
    assert abs(B.geo_reach(0.2) - 0.079) < 1e-3
    assert abs(B.geo_reach(0.4) - 0.156) < 1e-3
    assert abs(B.geo_reach(0.5) - 0.192) < 1e-3


def test_reach_within_servo_target_range():
    assert abs(B.reach_limit(0.2, math.radians(20)) - 0.077) < 1e-3


def test_required_reach():
    assert abs(B.required_reach(0.5, 0.3, 0.2) - 0.175) < 1e-12


def test_stage3_speed_limit_is_the_geometric_limit():
    # at crouch 0.2, T_ss 0.3, T_ds 0.2 the leg is stretched between 0.2 and 0.25 m/s
    assert B.required_reach(0.2, 0.3, 0.2) < B.geo_reach(0.2) < B.required_reach(0.25, 0.3, 0.2)


if __name__ == "__main__":
    for name, fn in list(globals().items()):
        if name.startswith("test_"):
            fn()
            print("PASS", name)
