"""
Battery runner for the stage-4 walking work: one Isaac process per (case, seed), run in sequence under the shared
laptop lock, results collected in a table and a CSV.

    uv run python scripts/run_battery.py --label gate_0p25 --vx 0.25 --seeds 0,1,2
    uv run python scripts/run_battery.py --label abl --vx 0 --pushes x-1.0 --no_walk_case --extra "--bam_friction_scale 0"

The parser reads the lines scripts/run_stepping.py prints (RESULT, walking, controller tick). Plain Python, no Isaac
import, so it runs outside the simulator.
"""

from __future__ import annotations

import argparse
import csv
import os
import re
import subprocess
import sys
from dataclasses import asdict, dataclass
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
LOCK = "/tmp/laptop_heavy.lock"
# the fifth case is an assumption: the stage-3 five-case push set is not named in the docs
PUSH_CASES = ("x+1.75", "x-1.0", "y+1.0", "y-0.5", "x-1.75")


@dataclass
class CaseResult:
    result: str  # "ok", "FALL", "NO STEPS", or "NO RESULT" when the run printed nothing parsable
    steps_planned: int
    steps_completed: int
    hold_s: float | None
    slip_mm: float | None  # larger of the two feet, only when walking
    speed_mps: float | None  # measured, only when walking
    tick_mean_ms: float
    qp_failures: int
    nan_resets: int
    log: str = ""


def _float(pattern: str, text: str) -> float | None:
    m = re.search(pattern, text)
    return float(m.group(1)) if m else None


def parse_result(text: str) -> CaseResult:
    m = re.search(
        r"RESULT stepping (\d+) steps.*?: (ok|FALL|NO STEPS) at t=[\d.]+ s, steps completed (\d+)"
        r".*?targets held ([\d.]+) s",
        text,
    )
    if m is None:
        return CaseResult("NO RESULT", 0, 0, None, None, None, float("nan"), 0, 0)
    slip = re.search(r"max slip per contact L/R \[\s*([\d.]+)\s+([\d.]+)\s*\]", text)
    qp = _float(r"QP failures (\d+)", text)
    nan = _float(r"NaN resets (\d+)", text)
    tick = _float(r"controller tick \(estimation \+ NMPC\) mean/p95/max ([\d.]+)/", text)
    return CaseResult(
        result=m.group(2),
        steps_planned=int(m.group(1)),
        steps_completed=int(m.group(3)),
        hold_s=float(m.group(4)),
        slip_mm=max(float(slip.group(1)), float(slip.group(2))) if slip else None,
        speed_mps=_float(r"walking: base x [-\d]+ mm in [\d.]+ s \(([-\d.]+) m/s, command", text),
        tick_mean_ms=float("nan") if tick is None else tick,
        qp_failures=0 if qp is None else int(qp),
        nan_resets=0 if nan is None else int(nan),
    )


def run_case(extra_args: list[str], seed: int, log_dir: Path, name: str = "case") -> CaseResult:
    """One run_stepping.py process under the laptop lock; its stdout goes to log_dir/<name>_s<seed>.log."""
    log_dir.mkdir(parents=True, exist_ok=True)
    env = dict(os.environ)
    env.setdefault("ACADOS_SOURCE_DIR", str(Path.home() / "acados"))
    env["LD_LIBRARY_PATH"] = f"{Path.home() / 'acados' / 'lib'}:{env.get('LD_LIBRARY_PATH', '')}"
    cmd = ["flock", LOCK, "uv", "run", "python", "scripts/run_stepping.py", *extra_args, "--seed", str(seed)]
    proc = subprocess.run(cmd, cwd=ROOT, env=env, capture_output=True, text=True)
    log = log_dir / f"{name}_s{seed}.log"
    log.write_text(proc.stdout + "\n--- stderr ---\n" + proc.stderr[-4000:])
    result = parse_result(proc.stdout)
    result.log = str(log)
    return result


def summarize(rows: list[tuple[str, int, CaseResult]]) -> str:
    head = f"{'case':<28} {'seed':>4} {'result':<8} {'steps':>7} {'hold s':>7} {'slip mm':>8} {'v m/s':>7} {'tick ms':>8} {'QP/NaN':>7}"
    lines = [head]
    for name, seed, r in rows:
        fmt = lambda v, f: "-" if v is None else format(v, f)  # noqa: E731
        lines.append(
            f"{name:<28} {seed:>4} {r.result:<8} {r.steps_completed:>3}/{r.steps_planned:<3} {fmt(r.hold_s, '7.2f'):>7} "
            f"{fmt(r.slip_mm, '8.1f'):>8} {fmt(r.speed_mps, '7.3f'):>7} {r.tick_mean_ms:8.2f} "
            f"{r.qp_failures:>3}/{r.nan_resets:<3}"
        )
    return "\n".join(lines)


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--label", required=True, help="name of the battery; results go to outputs/stage4/<label>.csv")
    ap.add_argument("--vx", type=float, default=0.0)
    ap.add_argument("--pushes", default=",".join(PUSH_CASES), help="comma list of --push values, empty for none")
    ap.add_argument("--no_walk_case", action="store_true", help="skip the no-push case")
    ap.add_argument("--seeds", default="0,1,2")
    ap.add_argument("--steps", type=int, default=10)
    ap.add_argument("--extra", default="", help="extra run_stepping.py arguments, one string")
    a = ap.parse_args()

    out = ROOT / "outputs" / "stage4"
    out.mkdir(parents=True, exist_ok=True)
    cases = [] if a.no_walk_case else [("nopush", [])]
    cases += [(f"push_{p}", ["--push", p]) for p in a.pushes.split(",") if p]
    base = ["--steps", str(a.steps), "--vx", str(a.vx), *a.extra.split()]

    rows, csv_path = [], out / f"{a.label}.csv"
    for name, extra in cases:
        for seed in (int(s) for s in a.seeds.split(",")):
            r = run_case(base + extra, seed, out / "logs" / a.label, name)
            rows.append((name, seed, r))
            print(summarize([rows[-1]]).splitlines()[-1], flush=True)
    with open(csv_path, "a", newline="") as f:
        w = csv.writer(f)
        for name, seed, r in rows:
            w.writerow([a.label, name, seed, a.vx, a.extra, *asdict(r).values()])
    print("\n" + summarize(rows))
    return 0


if __name__ == "__main__":
    sys.exit(main())
