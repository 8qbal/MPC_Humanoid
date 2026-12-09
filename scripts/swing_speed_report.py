"""
Peak joint speeds of the leg pitch joints in a run recorded with `run_stepping.py --record run.npz`, against the
servo speed budget of docs/superpowers/specs/2026-12-09-fast-walking-design.md (80% of the 5.09 rad/s BAM xh540
speed at 1 N.m load).

    uv run python scripts/swing_speed_report.py run.npz
"""

import sys

import numpy as np

BUDGET = 4.01  # rad/s
LEG_PITCH = ("front_thigh_pitch_joint", "ankle_pitch_joint")


def peak_speeds(path: str) -> dict[str, float]:
    """Max |joint speed| [rad/s] of every front-thigh and ankle-pitch joint in the recording."""
    rec = np.load(path)
    names, qd = [str(n) for n in rec["act_names"]], rec["qd_act"]
    return {n: float(np.abs(qd[:, i]).max()) for i, n in enumerate(names) if n.endswith(LEG_PITCH)}


def main() -> int:
    peaks = peak_speeds(sys.argv[1])
    print(f"{'joint':<34} {'peak rad/s':>10} {'/ budget ' + format(BUDGET, '.2f'):>14}")
    for name, w in peaks.items():
        print(f"{name:<34} {w:10.2f} {w / BUDGET:14.2f}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
