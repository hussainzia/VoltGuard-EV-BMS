"""Monte Carlo evaluation: VoltGuard vs a conventional threshold BMS.

Three populations, all running the real firmware in the loop:

* healthy packs (false alarms per pack-day)
* progressive internal shorts that end in a thermal event
  (warning lead time before the event, localisation)
* constant soft shorts (detection delay, leak-estimate accuracy)

Usage:
    python sim/scenarios/evaluate.py --quick          # ~2 min, for CI
    python sim/scenarios/evaluate.py                  # full study (~10 min on 2 cores)

Writes results/evaluation.json and results/evaluation.md.
"""

from __future__ import annotations

import argparse
import json
import math
import os
import sys
import time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from voltguard_sim import IscFault, Simulation  # noqa: E402

OUT = Path(__file__).resolve().parents[2] / "results"


def run_case(case: dict) -> dict:
    fault = None
    if case["kind"] != "healthy":
        fault = IscFault(cell=case["cell"], t_onset_s=case["onset_s"], r_start_ohm=case["r_start"],
                         r_end_ohm=case["r_end"], progression_s=case["prog_s"])
    sim = Simulation(seed=case["seed"], fault=fault, record=False)
    r = sim.run(days=case["days"])
    on = case.get("onset_s", 0.0)

    def rel(t):
        return None if t is None else (t - on) / 3600.0

    out = {**case, "days_run": r.days, "km": r.driven_km, "soc_rmse": r.soc_rmse,
           "t_level_h": {str(k): rel(v) for k, v in r.t_isc_level.items()},
           "suspect": {str(k): v for k, v in r.suspect_at_level.items()},
           "t_conventional_h": rel(r.t_conventional), "conventional_reason": r.conventional_reason,
           "t_conventional_on_cell_h": rel(r.t_conventional_on_cell),
           "t_thermal_h": rel(r.t_thermal_event), "max_level": r.max_isc_level,
           "leak_est_a": r.final_leak_faulty_cell_a}
    if fault is not None and fault.r_start_ohm == fault.r_end_ohm:
        out["true_leak_a"] = 3.7 / fault.r_end_ohm
    return out


def build_cases(quick: bool) -> list[dict]:
    rng = np.random.default_rng(2026)
    cases = []
    n_healthy, n_prog, soft_r, soft_seeds = (4, 6, [30, 100, 300], 1) if quick else (20, 30, [10, 30, 100, 300, 1000], 4)
    for k in range(n_healthy):
        cases.append({"kind": "healthy", "seed": 100 + k, "days": 7})
    for k in range(n_prog):
        prog_days = float(rng.uniform(2, 10))
        onset = 86400 * float(rng.uniform(1.0, 2.0))
        cases.append({"kind": "progressive", "seed": 200 + k, "cell": int(rng.integers(96)), "onset_s": onset,
                      "r_start": float(10 ** rng.uniform(math.log10(300), math.log10(3000))), "r_end": 0.05,
                      "prog_s": prog_days * 86400, "days": onset / 86400 + prog_days + 2})
    for r in soft_r:
        for k in range(soft_seeds):
            cases.append({"kind": "soft", "seed": 300 + 10 * k + int(r), "cell": int(rng.integers(96)),
                          "onset_s": 86400.0, "r_start": float(r), "r_end": float(r), "prog_s": 0.0, "days": 6})
    return cases


def summarise(results: list[dict]) -> dict:
    s: dict = {}
    healthy = [r for r in results if r["kind"] == "healthy"]
    pack_days = sum(r["days_run"] for r in healthy)
    s["healthy"] = {
        "packs": len(healthy), "pack_days": round(pack_days, 1),
        "km": round(sum(r["km"] for r in healthy)),
        "voltguard_false_alarms": {lvl: sum(1 for r in healthy if lvl in r["t_level_h"]) for lvl in ("1", "2", "3")},
        "conventional_false_alarms": sum(1 for r in healthy if r["t_conventional_h"] is not None),
        "median_cell_soc_rmse_pct": round(100 * float(np.median([r["soc_rmse"] for r in healthy])), 2),
    }
    prog = [r for r in results if r["kind"] == "progressive"]
    if prog:
        def lead(r, key):
            t = r["t_thermal_h"]
            d = {"conv": r["t_conventional_h"], "conv_cell": r["t_conventional_on_cell_h"]}.get(key, r["t_level_h"].get(key))
            return None if (t is None or d is None or d > t) else t - d

        def stats(vals):
            v = [x for x in vals if x is not None]
            return {"n": len(v), "median_h": round(float(np.median(v)), 1) if v else None,
                    "min_h": round(float(np.min(v)), 1) if v else None}

        events = [r for r in prog if r["t_thermal_h"] is not None]
        s["progressive"] = {
            "runs": len(prog), "thermal_events": len(events),
            "warned_before_event": {
                "voltguard_any": sum(1 for r in events if lead(r, "1") is not None),
                "voltguard_warning": sum(1 for r in events if lead(r, "2") is not None),
                "voltguard_critical": sum(1 for r in events if lead(r, "3") is not None),
                "conventional": sum(1 for r in events if lead(r, "conv") is not None),
                "conventional_on_cell": sum(1 for r in events if lead(r, "conv_cell") is not None),
            },
            "lead_time_before_thermal_event": {
                "voltguard_first_alert": stats([lead(r, "1") for r in events]),
                "voltguard_warning": stats([lead(r, "2") for r in events]),
                "voltguard_critical": stats([lead(r, "3") for r in events]),
                "conventional_first_alarm": stats([lead(r, "conv") for r in events]),
                "conventional_on_faulty_cell": stats([lead(r, "conv_cell") for r in events]),
            },
            "correct_cell_identified": sum(1 for r in prog if r["suspect"].get("1") == r["cell"]),
        }
    soft = [r for r in results if r["kind"] == "soft"]
    if soft:
        by_r = {}
        for r in soft:
            g = by_r.setdefault(str(int(r["r_end"])), [])
            g.append(r)
        s["soft"] = {}
        for k, g in sorted(by_r.items(), key=lambda kv: float(kv[0])):
            det = [r["t_level_h"].get("1") for r in g]
            est = [r["leak_est_a"] for r in g]
            s["soft"][k] = {
                "runs": len(g), "true_leak_ma": round(1000 * 3.7 / float(k), 1),
                "detected": sum(1 for d in det if d is not None),
                "median_detection_h": round(float(np.median([d for d in det if d is not None])), 1)
                if any(d is not None for d in det) else None,
                "median_leak_estimate_ma": round(1000 * float(np.median(est)), 1),
                "correct_cell": sum(1 for r in g if r["suspect"].get("1") == r["cell"]),
                "conventional_detected": sum(1 for r in g if r["t_conventional_h"] is not None),
                "conventional_on_cell": sum(1 for r in g if r["t_conventional_on_cell_h"] is not None),
                "conventional_median_h": round(float(np.median([r["t_conventional_on_cell_h"] for r in g
                                                                if r["t_conventional_on_cell_h"] is not None])), 1)
                if any(r["t_conventional_on_cell_h"] is not None for r in g) else None,
            }
    return s


def to_markdown(s: dict, wall_s: float) -> str:
    h = s["healthy"]
    lines = ["# VoltGuard evaluation (simulation)", "",
             f"Generated by `sim/scenarios/evaluate.py` ({wall_s / 60:.1f} min on 2 CPU cores). "
             "Simulation results only: they show the method works against the pack model, not that it "
             "works on real cells.", "",
             "## Healthy packs", "",
             f"{h['packs']} packs, {h['pack_days']} pack-days, {h['km']} km.", "",
             "| | false alarms (packs affected) |", "|---|---|",
             f"| VoltGuard advisory | {h['voltguard_false_alarms']['1']} |",
             f"| VoltGuard warning | {h['voltguard_false_alarms']['2']} |",
             f"| VoltGuard critical | {h['voltguard_false_alarms']['3']} |",
             f"| Conventional BMS (any alarm) | {h['conventional_false_alarms']} |", "",
             f"Median per-cell SOC error (RMS): {h['median_cell_soc_rmse_pct']} %", ""]
    if "progressive" in s:
        p = s["progressive"]
        lt = p["lead_time_before_thermal_event"]
        w = p["warned_before_event"]
        n = p["thermal_events"]
        lines += ["## Progressive internal shorts ending in a thermal event", "",
                  f"{p['runs']} runs, {n} reached a thermal event. Correct cell identified in "
                  f"{p['correct_cell_identified']}/{p['runs']}.", "",
                  "| Alert | warned before event | median lead time | shortest lead time |", "|---|---|---|---|"]
        for label, key, wk in (("VoltGuard first alert", "voltguard_first_alert", "voltguard_any"),
                               ("VoltGuard warning", "voltguard_warning", "voltguard_warning"),
                               ("VoltGuard critical (contactors open)", "voltguard_critical", "voltguard_critical"),
                               ("Conventional BMS, first alarm of any kind", "conventional_first_alarm", "conventional"),
                               ("Conventional BMS, first alarm pointing at the faulty cell", "conventional_on_faulty_cell",
                                "conventional_on_cell")):
            st = lt[key]
            lines.append(f"| {label} | {w[wk]}/{n} | {st['median_h']} h | {st['min_h']} h |")
        lines.append("")
    if "soft" in s:
        lines += ["## Constant soft shorts", "",
                  "| R_isc | true leak | VoltGuard detected | VoltGuard median time | median leak estimate (faulty cell) | right cell | conventional alarm on the faulty cell | conventional median time |",
                  "|---|---|---|---|---|---|---|---|"]
        for k, g in s["soft"].items():
            lines.append(f"| {k} ohm | {g['true_leak_ma']} mA | {g['detected']}/{g['runs']} | "
                         f"{(str(g['median_detection_h']) + ' h') if g['median_detection_h'] is not None else 'not flagged (below 15 mA threshold)'} | {g['median_leak_estimate_ma']} mA | {g['correct_cell']}/{g['runs']} | "
                         f"{g['conventional_on_cell']}/{g['runs']} | {(str(g['conventional_median_h']) + ' h') if g['conventional_median_h'] is not None else '-'} |")
    return "\n".join(lines) + "\n"


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--quick", action="store_true")
    ap.add_argument("--workers", type=int, default=os.cpu_count() or 1)
    ap.add_argument("--resummarise", action="store_true", help="rebuild the report from the saved JSON")
    args = ap.parse_args()
    name = "evaluation_quick" if args.quick else "evaluation"
    if args.resummarise:
        saved = json.loads((OUT / f"{name}.json").read_text())
        results, wall = saved["runs"], saved.get("wall_s", 0.0)
    else:
        cases = build_cases(args.quick)
        t0 = time.time()
        with ProcessPoolExecutor(max_workers=args.workers) as ex:
            results = list(ex.map(run_case, cases))
        wall = time.time() - t0
    summary = summarise(results)
    OUT.mkdir(exist_ok=True)
    (OUT / f"{name}.json").write_text(json.dumps({"summary": summary, "wall_s": wall, "runs": results}, indent=2))
    md = to_markdown(summary, wall)
    (OUT / f"{name}.md").write_text(md)
    print(md)


if __name__ == "__main__":
    main()
