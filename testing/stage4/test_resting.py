"""Run: uv run python testing/stage4/test_resting.py  (module loaded by path, no Isaac)"""

import importlib.util
import math
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
spec = importlib.util.spec_from_file_location("resting", ROOT / "source/MPC_Humanoid/MPC_Humanoid/mpc/resting.py")
R = importlib.util.module_from_spec(spec)
spec.loader.exec_module(R)

DT = 0.005


def run(rolls, on_edge=True, **kw):
    r = R.RestingRoll(hold=0.5, span=math.radians(0.3), limit=math.radians(1.0), **kw)
    out = [r.update(k * DT, roll, on_edge) for k, roll in enumerate(rolls)]
    return out


def test_still_small_roll_is_absorbed_after_the_hold():
    out = run([math.radians(0.45)] * 140)
    assert not any(out[:99]) and out[-1]


def test_moving_sole_is_not_absorbed():
    out = run([math.radians(0.3 + 0.8 * (k % 2)) for k in range(300)])
    assert not any(out)


def test_large_tilt_is_not_absorbed():
    assert not any(run([math.radians(1.5)] * 300))


def test_off_edge_clears_the_history():
    r = R.RestingRoll(hold=0.5, span=math.radians(0.3), limit=math.radians(1.0))
    for k in range(90):
        r.update(k * DT, math.radians(0.45), True)
    r.update(90 * DT, math.radians(0.45), False)
    assert not r.update(91 * DT, math.radians(0.45), True)


def test_roll_drifting_slowly_beyond_span_is_not_absorbed():
    out = run([math.radians(0.2 + 0.7 * k / 140) for k in range(140)])
    assert not out[-1]


if __name__ == "__main__":
    for name, fn in list(globals().items()):
        if name.startswith("test_"):
            fn()
            print("PASS", name)
