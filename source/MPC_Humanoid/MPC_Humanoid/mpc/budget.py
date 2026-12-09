"""Reach budget of the two-parallelogram leg (no Isaac imports).

Both stages are 0.2 m bars and the sole stays parallel to the pelvis, so with bar angles a (front thigh) and
b (front shin = -ankle) the foot is at x = L (sin a + sin b), z = -L (cos a + cos b) from the hip axis. At a constant
pelvis height h = 2 L cos(crouch) the leg is fully stretched at |x| = sqrt((2 L)^2 - h^2).
"""

from __future__ import annotations

import math

BAR = 0.2  # m, length of every leg bar


def geo_reach(crouch: float) -> float:
    """Foot offset from the hip axis at which the leg is fully stretched, at the pelvis height of `crouch` [rad]."""
    h = 2 * BAR * math.cos(crouch)
    return math.sqrt((2 * BAR) ** 2 - h * h)


def _joint_dev(d: float, crouch: float) -> tuple[float, float]:
    """Excursion of the front-thigh and ankle targets from the crouched pose at foot offset d, constant height."""
    h = 2 * BAR * math.cos(crouch)
    phi = math.atan2(d, h)
    beta = math.acos(min(1.0, math.hypot(d, h) / (2 * BAR)))
    a, b = phi - beta, phi + beta
    return a + crouch, -b + crouch


def reach_limit(crouch: float, rng_rad: float) -> float:
    """Largest foot offset with both joint targets within +-rng_rad of the crouched pose (bisection)."""
    lo, hi = 0.0, 2 * BAR
    for _ in range(60):
        mid = (lo + hi) / 2
        dev = max(abs(x) for d in (mid, -mid) for x in _joint_dev(d, crouch))
        lo, hi = (mid, hi) if dev <= rng_rad else (lo, mid)
    return lo


def required_reach(v: float, t_ss: float, t_ds: float) -> float:
    """Reach per foot for speed v: a foot is planted for t_ss + 2 t_ds, the pelvis moves v times that."""
    return v * (t_ss + 2 * t_ds) / 2
