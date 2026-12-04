"""Longitudinal EV model and synthetic usage (driving, parking, charging).

The drive cycles here are *synthetic* (seeded random speed traces with urban,
suburban and highway character). They are not WLTP/EPA cycles. Official cycle
data can be loaded with :func:`load_cycle_csv` (columns: time_s, speed_kmh).
"""

from __future__ import annotations

import csv
from dataclasses import dataclass

import numpy as np


@dataclass
class VehicleParams:
    mass_kg: float = 1850.0
    cda_m2: float = 0.58
    crr: float = 0.009
    rho_air: float = 1.2
    drive_eff: float = 0.90      # battery -> wheel
    regen_eff: float = 0.75      # wheel -> battery
    regen_max_w: float = 60_000.0
    aux_w: float = 600.0


def wheel_power(v_ms: np.ndarray, a_ms2: np.ndarray, p: VehicleParams) -> np.ndarray:
    """Tractive power at the wheels (W), positive when propelling."""
    f = p.mass_kg * a_ms2 + 0.5 * p.rho_air * p.cda_m2 * v_ms ** 2 + p.crr * p.mass_kg * 9.81 * (v_ms > 0.1)
    return f * v_ms


def battery_power(p_wheel: float, p: VehicleParams, regen_limit_w: float) -> float:
    if p_wheel >= 0:
        return p_wheel / p.drive_eff + p.aux_w
    regen = min(-p_wheel * p.regen_eff, p.regen_max_w, max(regen_limit_w, 0.0))
    return -regen + p.aux_w


def synthetic_cycle(minutes: float, kind: str, rng: np.random.Generator, dt: float = 1.0) -> np.ndarray:
    """Speed trace in m/s. kind: 'urban' | 'mixed' | 'highway'."""
    n = int(minutes * 60 / dt)
    v = np.zeros(n)
    targets = {"urban": (30, 55), "mixed": (50, 90), "highway": (95, 125)}[kind]
    stop_prob = {"urban": 0.012, "mixed": 0.004, "highway": 0.0004}[kind]
    target = rng.uniform(*targets) / 3.6
    stopped = 0.0
    for k in range(1, n):
        if stopped > 0:
            stopped -= dt
            target_now = 0.0
        else:
            target_now = target
            if rng.random() < stop_prob * dt:
                stopped = rng.uniform(10, 45)
            if rng.random() < 0.01 * dt:
                target = rng.uniform(*targets) / 3.6
        accel = np.clip((target_now - v[k - 1]) * 0.25, -2.5, 1.8)
        v[k] = max(0.0, v[k - 1] + accel * dt)
    v[-min(20, n):] = np.linspace(v[-min(20, n)], 0, min(20, n))  # come to a stop
    return v


def load_cycle_csv(path: str, dt: float = 1.0) -> np.ndarray:
    with open(path, newline="") as f:
        rows = [(float(r["time_s"]), float(r["speed_kmh"])) for r in csv.DictReader(f)]
    t, v = np.array(rows).T
    grid = np.arange(0, t[-1], dt)
    return np.interp(grid, t, v) / 3.6


@dataclass
class Segment:
    kind: str            # 'drive' | 'park' | 'charge'
    duration_s: float
    speed: np.ndarray | None = None    # drive
    charge_power_w: float = 0.0        # charge
    target_soc: float = 0.9            # charge


def daily_schedule(day: int, rng: np.random.Generator) -> list[Segment]:
    """One day of plausible private-car use, varied by seed and weekday.

    The day starts at midnight with the car plugged in (overnight AC charging,
    occasionally a DC fast charge instead); charging stops at the target SOC and
    the car then sits until the first trip.
    """
    weekend = day % 7 in (5, 6)
    dc = rng.random() < 0.1
    first_trip_h = rng.uniform(9, 11) if weekend else rng.uniform(7.0, 8.0)
    segs: list[Segment] = [Segment("charge", first_trip_h * 3600, charge_power_w=50_000.0 if dc else 7_400.0,
                                   target_soc=0.9)]
    if weekend:
        m = rng.uniform(40, 120)
        segs.append(Segment("drive", m * 60, synthetic_cycle(m, str(rng.choice(["mixed", "highway"])), rng)))
        segs.append(Segment("park", rng.uniform(2, 5) * 3600))
        m = rng.uniform(20, 60)
        segs.append(Segment("drive", m * 60, synthetic_cycle(m, "mixed", rng)))
    else:
        m = rng.uniform(25, 45)
        segs.append(Segment("drive", m * 60, synthetic_cycle(m, str(rng.choice(["urban", "mixed"])), rng)))
        segs.append(Segment("park", rng.uniform(8.5, 9.5) * 3600))
        m = rng.uniform(25, 50)
        segs.append(Segment("drive", m * 60, synthetic_cycle(m, str(rng.choice(["urban", "mixed", "highway"])), rng)))
    used = sum(s.duration_s for s in segs)
    segs.append(Segment("park", max(0.0, 24 * 3600 - used)))
    return segs
