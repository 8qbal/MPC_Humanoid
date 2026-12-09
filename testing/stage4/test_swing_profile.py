"""Run: uv run python testing/stage4/test_swing_profile.py"""

import numpy as np

from MPC_Humanoid.mpc.gait import XY_DONE, GaitParams, swing_xy

A, B = np.array([0.0, 0.1]), np.array([0.25, -0.05])
S = np.linspace(0.0, 1.0, 1701)


def path(profile, accel=0.2):
    return np.array([swing_xy(A, B, s, profile, accel) for s in S])


def speed(profile, accel=0.2):
    d = np.linalg.norm(np.gradient(path(profile, accel), S, axis=0), axis=1)
    return d


def test_params_defaults():
    p = GaitParams()
    assert p.swing_profile == "minjerk" and p.swing_accel == 0.2


def test_endpoints_both_profiles():
    for prof in ("minjerk", "trapezoid"):
        assert np.allclose(swing_xy(A, B, 0.0, prof, 0.2), A)
        assert np.allclose(swing_xy(A, B, XY_DONE, prof, 0.2), B)
        assert np.allclose(swing_xy(A, B, 1.0, prof, 0.2), B)


def test_monotone_along_the_step():
    along = (B - A) / np.linalg.norm(B - A)
    for prof in ("minjerk", "trapezoid"):
        proj = (path(prof) - A) @ along
        assert np.all(np.diff(proj) >= -1e-12)


def test_zero_speed_at_lift_off_and_ramp_up():
    peak = speed("trapezoid").max()
    assert speed("minjerk")[0] < 1e-3 * speed("minjerk").max()
    assert speed("trapezoid")[0] < 1e-2 * peak  # one-sided difference at s = 0 reads half a step of the ramp
    assert speed("trapezoid")[int(0.02 * len(S))] < 0.2 * peak  # still accelerating shortly after lift-off


def test_trapezoid_peak_is_two_thirds_of_minjerk():
    ratio = speed("trapezoid").max() / speed("minjerk").max()
    assert abs(ratio - (1 / 0.8) / 1.875) < 0.02 * ((1 / 0.8) / 1.875), ratio


def test_default_is_the_old_minjerk():
    s = 0.3
    r = s / XY_DONE
    assert np.allclose(swing_xy(A, B, s), A + (B - A) * r**3 * (10 - 15 * r + 6 * r * r))


if __name__ == "__main__":
    for name, fn in list(globals().items()):
        if name.startswith("test_"):
            fn()
            print("PASS", name)
