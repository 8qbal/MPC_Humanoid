"""Run: uv run python testing/stage4/test_cfg_overrides.py  (no Isaac: the module is loaded by path, groups are namespaces)"""

import importlib.util
import json
from pathlib import Path
from types import SimpleNamespace

ROOT = Path(__file__).resolve().parents[2]
spec = importlib.util.spec_from_file_location(
    "cfg_overrides", ROOT / "source/MPC_Humanoid/MPC_Humanoid/env/cfg_overrides.py"
)
mod = importlib.util.module_from_spec(spec)
spec.loader.exec_module(mod)

KEYS = ("kt", "R", "armature", "friction_base", "command_delay")


def make_cfg():
    def group(name, n):
        path = str(ROOT / f"assets/servos/{name}_m6.json")
        armature = n * json.load(open(path))["armature"]
        return SimpleNamespace(
            params_json=path,
            params=None,
            parallel_count=n,
            armature=armature,
            friction_scale=1.0,
            external_torque_mode="projected",
        )

    groups = {"xh540_x2": group("xh540", 2), "xm430_x1": group("xm430", 1)}
    groups["back_bars"] = SimpleNamespace(stiffness=0.0)  # an ImplicitActuatorCfg-like group without BAM fields
    return SimpleNamespace(scene=SimpleNamespace(robot=SimpleNamespace(actuators=groups)))


def test_bam_overrides():
    cfg = make_cfg()
    mod.apply_bam_overrides(cfg, friction_scale=0.0, external_torque_mode="motor_only")
    for name, g in cfg.scene.robot.actuators.items():
        if name != "back_bars":
            assert g.friction_scale == 0.0 and g.external_torque_mode == "motor_only"


def test_bam_overrides_none_leaves_values():
    cfg = make_cfg()
    mod.apply_bam_overrides(cfg)
    for name, g in cfg.scene.robot.actuators.items():
        if name != "back_bars":
            assert g.friction_scale == 1.0 and g.external_torque_mode == "projected"


def test_perturb_scales_params_and_armature():
    cfg = make_cfg()
    mult = mod.perturb_servos(cfg, rel=0.15, seed=3)
    assert set(mult) == set(KEYS)
    assert all(abs(m - 0.85) < 1e-12 or abs(m - 1.15) < 1e-12 for m in mult.values())
    for name, g in cfg.scene.robot.actuators.items():
        if name != "back_bars":
            assert g.params_json is None, "params_json must be cleared"
    assert vars(cfg.scene.robot.actuators["back_bars"]) == {"stiffness": 0.0}
    xh = cfg.scene.robot.actuators["xh540_x2"]
    nom = json.load(open(ROOT / "assets/servos/xh540_m6.json"))
    assert abs(xh.params["kt"] - nom["kt"] * mult["kt"]) < 1e-12
    assert abs(xh.armature - 2 * xh.params["armature"]) < 1e-12
    assert xh.params["friction_stribeck"] == nom["friction_stribeck"]  # only the five are scaled


def test_perturb_is_seeded_and_rel_zero_is_identity():
    a, b = make_cfg(), make_cfg()
    assert mod.perturb_servos(a, rel=0.15, seed=7) == mod.perturb_servos(b, rel=0.15, seed=7)
    c = make_cfg()
    mod.perturb_servos(c, rel=0.0, seed=1)
    nom = json.load(open(ROOT / "assets/servos/xm430_m6.json"))
    assert c.scene.robot.actuators["xm430_x1"].params["kt"] == nom["kt"]


if __name__ == "__main__":
    for name, fn in list(globals().items()):
        if name.startswith("test_"):
            fn()
            print("PASS", name)
