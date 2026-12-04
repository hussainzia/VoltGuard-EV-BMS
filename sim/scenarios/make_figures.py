"""Figures for the README, from real simulation output.

1. docs/images/isc_timeline.png  - one progressive internal short, end to end
2. docs/images/lead_time.png      - warning lead time per run (results/evaluation.json)

Run after `python sim/scenarios/evaluate.py`.
"""

from __future__ import annotations

import json
import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "sim"))
from voltguard_sim import IscFault, Simulation  # noqa: E402

IMG = ROOT / "docs" / "images"
# Validated categorical slots (dataviz reference palette, light mode) + text inks.
VG = "#257de0"        # VoltGuard
CONV = "#f47230"      # conventional BMS
INK = "#191919"
INK2 = "#666666"
GRID = "#e6e6e6"
SURFACE = "#ffffff"

plt.rcParams.update({
    "font.family": "DejaVu Sans", "font.size": 10, "axes.edgecolor": GRID, "axes.labelcolor": INK2,
    "xtick.color": INK2, "ytick.color": INK2, "axes.titlecolor": INK, "text.color": INK,
    "axes.grid": True, "grid.color": GRID, "grid.linewidth": 0.8, "axes.spines.top": False,
    "axes.spines.right": False, "figure.facecolor": SURFACE, "axes.facecolor": SURFACE,
    "legend.frameon": False, "savefig.dpi": 160,
})


def timeline() -> dict:
    onset = 86400.0
    fault = IscFault(cell=40, t_onset_s=onset, r_start_ohm=1000.0, r_end_ohm=0.05, progression_s=7 * 86400)
    sim = Simulation(seed=3, fault=fault, record=True, record_period_s=300)
    r = sim.run(days=10)
    tr = r.trace
    t_d = tr["t_h"] / 24.0
    true_leak = np.where(tr["t_h"] * 3600 >= onset, tr["true_leak_a"], np.nan)
    # Estimates are drawn from hour 6: before that the estimator is still
    # converging and, by design, may not issue any leak-based verdict.
    ready = tr["t_h"] >= 6.0
    est = np.where(ready, np.clip(tr["leak_faulty"], 1e-4, None), np.nan)
    healthy = np.where(ready, np.clip(tr["leak_max_healthy"], 1e-4, None), np.nan)

    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(9.5, 6.2), sharex=True,
                                   gridspec_kw={"height_ratios": [2.2, 1.0], "hspace": 0.12})
    ax1.set_yscale("log")
    ax1.plot(t_d, true_leak, color=INK, lw=2.0, label="True leakage current (simulation ground truth)")
    ax1.plot(t_d, est, color=VG, lw=2.0, label="VoltGuard estimate for the faulty cell (shown from hour 6, when verdicts may start)")
    ax1.plot(t_d, healthy, color=INK2, lw=1.0, ls=(0, (2, 2)),
             label="Largest estimate among the 95 healthy cells")
    ax1.set_ylim(1e-4, 50)
    ax1.set_ylabel("Leakage current (A)")
    ax1.axhline(0.015, color=GRID, lw=0)

    marks = [
        (onset, "short begins", INK2),
        (r.t_isc_level.get(1), "VoltGuard advisory", VG),
        (r.t_isc_level.get(2), "VoltGuard warning", VG),
        (r.t_isc_level.get(3), "VoltGuard critical:\ncontactors open", VG),
        (r.t_conventional, "conventional BMS\nfirst alarm", CONV),
        (r.t_thermal_event, "thermal event", INK),
    ]
    for t, label, col in marks:
        if t is None:
            continue
        for ax in (ax1, ax2):
            ax.axvline(t / 86400, color=col, lw=1.2, ls="-" if col != INK2 else ":")
        ax1.text(t / 86400 - 0.04, 1.3e-4, label.replace("\n", " "), color=INK, fontsize=8.2, rotation=90,
                 ha="right", va="bottom")

    ax2.plot(t_d, tr["temp_faulty"], color=INK, lw=2.0)
    ax2.set_ylabel("Faulty cell (°C)")
    ax2.set_xlabel("Time (days)")
    ax2.set_ylim(15, max(90, float(np.nanmax(tr["temp_faulty"])) + 5))
    ax1.legend(loc="upper left", fontsize=8.5, frameon=True, facecolor=SURFACE, edgecolor=SURFACE, framealpha=1.0)
    lead_w = (r.t_thermal_event - r.t_isc_level[2]) / 3600
    lead_c = (r.t_thermal_event - r.t_conventional) / 3600 if r.t_conventional else None
    ax1.set_title(f"A developing internal short in cell 40 of 96 (1000 Ω → 0.05 Ω over 7 days)\n"
                  f"VoltGuard warned {lead_w:.0f} h before the thermal event; the conventional BMS "
                  f"{'' if lead_c is None else f'{lead_c:.0f} h'} before", loc="left", fontsize=10.5)
    IMG.mkdir(parents=True, exist_ok=True)
    fig.savefig(IMG / "isc_timeline.png", bbox_inches="tight")
    plt.close(fig)
    return {"lead_warning_h": lead_w, "lead_conventional_h": lead_c, "suspect": r.suspect_at_level.get(1)}


def lead_times() -> dict:
    data = json.loads((ROOT / "results" / "evaluation.json").read_text())
    runs = [r for r in data["runs"] if r["kind"] == "progressive" and r["t_thermal_h"] is not None]
    rows = []
    for r in runs:
        vg = r["t_level_h"].get("2")
        cv = r["t_conventional_h"]
        rows.append((r["t_thermal_h"] - vg if vg is not None else 0.0,
                     r["t_thermal_h"] - cv if cv is not None else 0.0))
    rows.sort(key=lambda x: x[0])
    vg = np.array([a for a, _ in rows])
    cv = np.array([b for _, b in rows])
    y = np.arange(len(rows))
    fig, ax = plt.subplots(figsize=(8.5, 6.0))
    for i in range(len(rows)):
        ax.plot([cv[i], vg[i]], [y[i], y[i]], color=GRID, lw=2.0, zorder=1)
    ax.scatter(cv, y, s=46, color=CONV, edgecolor=SURFACE, linewidth=1.5, zorder=2, label="Conventional BMS, first alarm")
    ax.scatter(vg, y, s=46, color=VG, edgecolor=SURFACE, linewidth=1.5, zorder=3, label="VoltGuard warning")
    ax.set_yticks([])
    ax.grid(axis="y", visible=False)
    ax.set_xlabel("Warning time before the thermal event (hours)")
    ax.set_xlim(0, max(vg.max(), cv.max()) * 1.08)
    med_v, med_c = float(np.median(vg)), float(np.median(cv))
    ax.axvline(med_v, color=VG, lw=1.0, ls=":")
    ax.axvline(med_c, color=CONV, lw=1.0, ls=":")
    ax.text(med_v, len(rows) - 0.2, f" VoltGuard median {med_v:.0f} h", color=INK, fontsize=9, va="bottom")
    ax.text(med_c, len(rows) + 1.2, f" conventional median {med_c:.0f} h", color=INK, fontsize=9, va="bottom")
    ax.set_ylim(-1, len(rows) + 3)
    ax.legend(loc="lower right", fontsize=9)
    ax.set_title(f"{len(rows)} simulated packs with a progressive internal short, one row per pack",
                 loc="left", fontsize=10.5)
    fig.savefig(IMG / "lead_time.png", bbox_inches="tight")
    plt.close(fig)
    return {"median_voltguard_h": med_v, "median_conventional_h": med_c,
            "earlier_in_runs": int(np.sum(vg > cv)), "runs": len(rows)}


if __name__ == "__main__":
    print(timeline())
    print(lead_times())
