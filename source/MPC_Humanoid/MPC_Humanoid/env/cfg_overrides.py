"""Run-time overrides of the robot's BAM actuator groups, for ablations and robustness runs (no Isaac imports)."""

from __future__ import annotations

import json

import numpy as np

PERTURBED = ("kt", "R", "armature", "friction_base", "command_delay")


def _groups(cfg):
    """The BAM groups; the unpowered back bars are implicit actuators without BAM fields."""
    return [g for g in cfg.scene.robot.actuators.values() if hasattr(g, "params_json")]


def apply_bam_overrides(cfg, *, friction_scale: float | None = None, external_torque_mode: str | None = None) -> None:
    """Set the friction scale and/or the external-torque mode of every actuator group."""
    for g in _groups(cfg):
        if friction_scale is not None:
            g.friction_scale = friction_scale
        if external_torque_mode is not None:
            g.external_torque_mode = external_torque_mode


def perturb_servos(cfg, *, rel: float, seed: int) -> dict[str, float]:
    """Move the plant's servo parameters (not the controller's model): kt, R, armature, friction_base and
    command_delay of every group are multiplied by 1 + s rel, with one sign s in {-1, +1} per parameter drawn from
    the seed and shared by all groups. Returns the multipliers."""
    signs = np.random.default_rng(seed).choice([-1.0, 1.0], size=len(PERTURBED))
    mult = {k: 1.0 + float(s) * rel for k, s in zip(PERTURBED, signs)}
    for g in _groups(cfg):
        if g.params_json is not None:
            with open(g.params_json) as f:
                p = json.load(f)
        else:
            p = dict(g.params)
        for k, m in mult.items():
            p[k] = p[k] * m
        g.params, g.params_json = p, None
        g.armature = g.parallel_count * p["armature"]  # BamMotorCfg seeded it from the nominal file
    return mult
