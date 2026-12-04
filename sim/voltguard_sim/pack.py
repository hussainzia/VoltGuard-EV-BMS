"""Truth model of a 96S1P NMC pack: electrical, thermal, sensors and faults.

This is the "plant" the firmware never sees directly. It is deliberately
*richer* than the firmware's own model, so the estimator is tested against
model mismatch:

* 2-RC equivalent circuit per cell (firmware assumes 1-RC)
* per-cell spread in capacity, resistance and RC parameters
* per-cell natural self-discharge (0.5 to 3 mA)
* temperature-dependent resistance
* lumped thermal model per cell with conduction to neighbours and the cooling plate
* sensor noise, ADC quantisation, current-sensor gain and offset error
* an optional internal short circuit: a resistance R_isc(t) across one cell,
  draining V/R_isc and dissipating V^2/R_isc as heat inside the cell
"""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

N_CELLS = 96
CELLS_PER_MODULE = 12
N_TEMPS = 16
CELLS_PER_TEMP = N_CELLS // N_TEMPS

# Same nominal table as the firmware (firmware/core/src/ocv.c).
OCV_SOC = np.linspace(0.0, 1.0, 21)
OCV_V = np.array([3.000, 3.450, 3.550, 3.600, 3.630, 3.660, 3.680, 3.700, 3.720, 3.740, 3.760,
                  3.790, 3.820, 3.860, 3.900, 3.940, 3.980, 4.030, 4.080, 4.130, 4.200])


def ocv(soc: np.ndarray) -> np.ndarray:
    return np.interp(np.clip(soc, 0.0, 1.0), OCV_SOC, OCV_V)


@dataclass
class IscFault:
    """Internal short in one cell. Resistance falls log-linearly from r_start to
    r_end between t_onset and t_onset + progression_s (a developing defect such
    as a burr or folded separator); constant if r_start == r_end."""

    cell: int
    t_onset_s: float
    r_start_ohm: float
    r_end_ohm: float
    progression_s: float

    def resistance(self, t: float) -> float:
        if t < self.t_onset_s:
            return np.inf
        if self.progression_s <= 0 or self.r_start_ohm == self.r_end_ohm:
            return self.r_end_ohm
        x = min(1.0, (t - self.t_onset_s) / self.progression_s)
        return float(self.r_start_ohm * (self.r_end_ohm / self.r_start_ohm) ** x)


@dataclass
class PackParams:
    capacity_ah: float = 100.0
    capacity_spread: float = 0.015       # 1-sigma relative
    r0_ohm: float = 0.0010
    r0_spread: float = 0.05
    r1_ohm: float = 0.0006
    tau1_s: float = 30.0
    r2_ohm: float = 0.0008
    tau2_s: float = 400.0
    rc_spread: float = 0.05
    soc_spread: float = 0.004
    self_discharge_a: tuple[float, float] = (0.0005, 0.003)
    balance_res_ohm: float = 33.0
    # thermal
    heat_capacity_j_per_k: float = 2000.0   # ~2 kg prismatic cell
    g_neighbour_w_per_k: float = 1.0
    g_plate_cooled_w_per_k: float = 0.5     # liquid cooling active (driving / charging)
    g_plate_idle_w_per_k: float = 0.08      # parked, pump off
    # sensors
    v_noise_v: float = 0.0008
    v_lsb_v: float = 0.0001                 # 100 uV AFE resolution
    i_gain_err: float = 0.003
    i_offset_a: float = 0.05
    i_noise_a: float = 0.1
    t_noise_c: float = 0.1


@dataclass
class Pack:
    params: PackParams = field(default_factory=PackParams)
    seed: int = 0
    soc0: float = 0.9
    ambient_c: float = 25.0
    fault: IscFault | None = None

    def __post_init__(self):
        p = self.params
        rng = np.random.default_rng(self.seed)
        self.rng = rng
        n = N_CELLS
        self.q_as = p.capacity_ah * 3600.0 * (1.0 + p.capacity_spread * rng.standard_normal(n))
        self.r0 = p.r0_ohm * (1.0 + p.r0_spread * rng.standard_normal(n))
        self.r1 = p.r1_ohm * (1.0 + p.rc_spread * rng.standard_normal(n))
        self.r2 = p.r2_ohm * (1.0 + p.rc_spread * rng.standard_normal(n))
        self.tau1 = p.tau1_s * (1.0 + p.rc_spread * rng.standard_normal(n))
        self.tau2 = p.tau2_s * (1.0 + p.rc_spread * rng.standard_normal(n))
        self.i_sd = rng.uniform(*p.self_discharge_a, n)
        self.soc = np.clip(self.soc0 + p.soc_spread * rng.standard_normal(n), 0.0, 1.0)
        self.v1 = np.zeros(n)
        self.v2 = np.zeros(n)
        self.temp = np.full(n, self.ambient_c, dtype=float)
        self.coolant_c = self.ambient_c
        self.i_gain = 1.0 + p.i_gain_err * rng.choice([-1.0, 1.0])
        self.i_offset = p.i_offset_a * rng.uniform(-1.0, 1.0)
        self.t = 0.0
        self.i_isc = np.zeros(n)
        self.v_term = ocv(self.soc)
        self.heat_isc_w = 0.0
        # NTC placement: weights over the 6 cells of each sensor, peaked at the centre
        self._tw = np.array([0.05, 0.15, 0.3, 0.3, 0.15, 0.05])

    # ------------------------------------------------------------------ helpers
    def r0_at(self, temp: np.ndarray) -> np.ndarray:
        return self.r0 * np.exp(0.03 * (25.0 - np.clip(temp, -30, 80)))

    def isc_resistance(self) -> float:
        return np.inf if self.fault is None else self.fault.resistance(self.t)

    # --------------------------------------------------------------------- step
    def step(self, pack_current_a: float, dt: float, balance_mask: np.ndarray | None = None,
             cooling: bool = False) -> None:
        """Advance the plant by dt seconds with the given terminal current
        (positive = discharge) and balancing resistors."""
        p = self.params
        n = N_CELLS
        i_cell = np.full(n, float(pack_current_a))
        r0 = self.r0_at(self.temp)

        # Internal current paths: balancing bleed, self-discharge, internal short.
        i_bal = np.zeros(n)
        if balance_mask is not None:
            i_bal = np.where(balance_mask, self.v_term / p.balance_res_ohm, 0.0)
        r_isc = self.isc_resistance()
        self.i_isc[:] = 0.0
        if np.isfinite(r_isc) and self.fault is not None:
            self.i_isc[self.fault.cell] = max(self.v_term[self.fault.cell], 0.0) / r_isc
        i_total = i_cell + i_bal + self.i_sd + self.i_isc

        # Electrical: exact discretisation of the two RC branches.
        a1 = np.exp(-dt / self.tau1)
        a2 = np.exp(-dt / self.tau2)
        self.v1 = a1 * self.v1 + self.r1 * (1 - a1) * i_total
        self.v2 = a2 * self.v2 + self.r2 * (1 - a2) * i_total
        self.soc = self.soc - i_total * dt / self.q_as
        # Terminal voltage as seen by the AFE (the short and the bleed path are
        # inside / across the cell, so they load it like any other current).
        self.v_term = ocv(self.soc) - self.v1 - self.v2 - r0 * i_total

        # Thermal: Joule + polarisation heat + heat in the short.
        q = r0 * i_total ** 2 + self.v1 * i_total + self.v2 * i_total
        q = q + np.where(self.i_isc > 0, self.i_isc ** 2 * (r_isc if np.isfinite(r_isc) else 0.0), 0.0)
        self.heat_isc_w = float(np.sum(self.i_isc ** 2) * (r_isc if np.isfinite(r_isc) else 0.0))
        g_plate = p.g_plate_cooled_w_per_k if cooling else p.g_plate_idle_w_per_k
        sink = self.coolant_c if cooling else self.ambient_c
        g = p.g_neighbour_w_per_k
        t = self.temp
        # explicit Euler, sub-stepped for stability when dt is large
        sub = max(1, int(np.ceil(dt / 120.0)))
        h = dt / sub
        for _ in range(sub):
            tm = t.reshape(-1, CELLS_PER_MODULE)
            cond = np.zeros_like(tm)
            cond[:, 1:] += g * (tm[:, :-1] - tm[:, 1:])
            cond[:, :-1] += g * (tm[:, 1:] - tm[:, :-1])
            t = t + h * (q + cond.reshape(-1) + g_plate * (sink - t)) / p.heat_capacity_j_per_k
        self.temp = t
        self.t += dt

    # ------------------------------------------------------------------ sensors
    def measure_cells(self) -> np.ndarray:
        p = self.params
        v = self.v_term + p.v_noise_v * self.rng.standard_normal(N_CELLS)
        return np.round(v / p.v_lsb_v) * p.v_lsb_v

    def measure_temps(self) -> np.ndarray:
        g = self.temp.reshape(N_TEMPS, CELLS_PER_TEMP) @ self._tw
        g = g + self.params.t_noise_c * self.rng.standard_normal(N_TEMPS)
        return np.round(g, 1)

    def measure_current(self, true_current: float) -> float:
        return float(true_current * self.i_gain + self.i_offset + self.params.i_noise_a * self.rng.standard_normal())

    @property
    def pack_voltage(self) -> float:
        return float(np.sum(self.v_term))

    @property
    def max_temp(self) -> float:
        return float(np.max(self.temp))
