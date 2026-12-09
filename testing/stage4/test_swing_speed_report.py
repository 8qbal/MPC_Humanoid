"""Run: uv run python testing/stage4/test_swing_speed_report.py"""

import subprocess
import sys
import tempfile
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "scripts"))

from swing_speed_report import BUDGET, peak_speeds  # noqa: E402

NAMES = ["left_front_thigh_pitch_joint", "right_front_thigh_pitch_joint", "left_ankle_pitch_joint", "left_hip_roll_joint"]


def make_npz(tmp: str) -> str:
    qd = np.zeros((100, 4))
    qd[10, 0], qd[20, 1], qd[30, 2], qd[40, 3] = -3.0, 2.0, 6.0, 9.0
    path = str(Path(tmp) / "run.npz")
    np.savez(path, act_names=np.array(NAMES), qd_act=qd, step_dt=0.005)
    return path


def test_peak_speeds_only_thigh_and_ankle():
    with tempfile.TemporaryDirectory() as tmp:
        peaks = peak_speeds(make_npz(tmp))
    assert peaks == {
        "left_front_thigh_pitch_joint": 3.0,
        "right_front_thigh_pitch_joint": 2.0,
        "left_ankle_pitch_joint": 6.0,
    }


def test_cli_prints_ratio_to_budget():
    assert abs(BUDGET - 4.01) < 1e-9
    with tempfile.TemporaryDirectory() as tmp:
        out = subprocess.run(
            [sys.executable, str(ROOT / "scripts/swing_speed_report.py"), make_npz(tmp)],
            capture_output=True, text=True, check=True,
        ).stdout
    assert "left_ankle_pitch_joint" in out and f"{6.0 / BUDGET:.2f}" in out


if __name__ == "__main__":
    for name, fn in list(globals().items()):
        if name.startswith("test_"):
            fn()
            print("PASS", name)
