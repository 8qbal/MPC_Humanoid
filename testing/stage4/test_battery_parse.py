"""Run: uv run python testing/stage4/test_battery_parse.py"""

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "scripts"))

from run_battery import parse_result  # noqa: E402

PUSH_RUN = """
RESULT stepping 10 steps, clearance 20 mm push x+1.75 at plan t=3.85 (mid_ss, modes flat/air): ok at t=15.00 s, steps completed 9 (lift-offs 9), max foot displacement L/R [11.6 36.7] mm, targets held 5.96 s
controller tick (estimation + NMPC) mean/p95/max 3.48/6.10/15.59 ms; NMPC solve mean/max 3.13/9.88 ms, QP failures 0, QP iteration limit 0, NaN resets 0
"""

WALK_RUN = """
RESULT stepping 20 steps, clearance 20 mm: ok at t=15.66 s, steps completed 20 (lift-offs 20), max foot displacement L/R [7.6 6.9] mm, targets held 0.00 s
walking: base x 7 mm in 9.71 s (0.001 m/s, command 0.000), y -60 mm (-0.006 m/s, command 0.000), max slip per contact L/R [2.4 1.9] mm
controller tick (estimation + NMPC) mean/p95/max 4.87/5.88/15.52 ms; NMPC solve mean/max 2.62/6.89 ms, QP failures 0, QP iteration limit 0, NaN resets 0
"""

FALL_RUN = """
RESULT stepping 10 steps, clearance 20 mm: FALL at t=7.50 s, steps completed 3 (lift-offs 3), max foot displacement L/R [45.0 60.1] mm, targets held 0.00 s
controller tick (estimation + NMPC) mean/p95/max 4.10/5.00/9.00 ms; NMPC solve mean/max 2.00/6.00 ms, QP failures 2, QP iteration limit 0, NaN resets 1
"""


def test_push_run():
    r = parse_result(PUSH_RUN)
    assert r.result == "ok"
    assert r.steps_completed == 9 and r.steps_planned == 10
    assert r.hold_s == 5.96
    assert r.tick_mean_ms == 3.48
    assert r.qp_failures == 0 and r.nan_resets == 0
    assert r.slip_mm is None and r.speed_mps is None


def test_walking_run():
    r = parse_result(WALK_RUN)
    assert r.speed_mps == 0.001
    assert r.slip_mm == 2.4
    assert r.steps_planned == 20 and r.steps_completed == 20


def test_fall_run():
    r = parse_result(FALL_RUN)
    assert r.result == "FALL"
    assert r.qp_failures == 2 and r.nan_resets == 1


if __name__ == "__main__":
    for name, fn in list(globals().items()):
        if name.startswith("test_"):
            fn()
            print("PASS", name)
