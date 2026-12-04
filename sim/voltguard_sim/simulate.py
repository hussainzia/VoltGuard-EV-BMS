"""Closed-loop simulation: usage schedule -> vehicle -> pack <-> firmware.

The firmware is in charge, as it would be in the car: it decides the contactor
sequence, current limits (the vehicle and charger obey them), balancing, and
when to stop the car. The simulation records what the BMS reported and what was
physically true, so detection can be scored against ground truth.
"""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

from .pack import Pack, IscFault, PackParams
from .sil import (CONT_NEG, CONT_POS, CONT_PRE, FAULT_CONVENTIONAL, REQ_CHARGE, REQ_DRIVE, REQ_NONE,
                  WARN_IMBALANCE, WARN_OT, Firmware)
from .vehicle import VehicleParams, battery_power, daily_schedule, wheel_power

THERMAL_EVENT_C = 70.0   # lumped cell temperature treated as "thermal event onset"
LINK_TAU_S = 0.05        # DC-link capacitor through the precharge resistor


@dataclass
class RunResult:
    seed: int
    days: float
    fault: IscFault | None
    t_isc_level: dict = field(default_factory=dict)       # level -> first time (s)
    suspect_at_level: dict = field(default_factory=dict)   # level -> suspect cell
    t_conventional: float | None = None
    conventional_reason: str = ""
    conventional_cell: int = -1           # lowest-voltage cell when it fired
    t_conventional_on_cell: float | None = None   # first conventional alarm pointing at the faulty cell
    t_thermal_event: float | None = None
    t_contactors_opened_by_isc: float | None = None
    max_isc_level: int = 0
    final_leak_estimate_a: float = 0.0
    final_leak_faulty_cell_a: float = 0.0
    dtcs: list = field(default_factory=list)
    trace: dict = field(default_factory=dict)
    soc_rmse: float = 0.0
    driven_km: float = 0.0
    energy_kwh: float = 0.0
    missed_drive_s: float = 0.0


class Simulation:
    def __init__(self, seed: int = 0, fault: IscFault | None = None, soc0: float = 0.85,
                 pack_params: PackParams | None = None, vehicle: VehicleParams | None = None,
                 record: bool = False, record_period_s: float = 300.0):
        self.seed = seed
        self.rng = np.random.default_rng(seed + 10_000)
        self.pack = Pack(params=pack_params or PackParams(), seed=seed, soc0=soc0, fault=fault)
        self.fw = Firmware()
        self.veh = vehicle or VehicleParams()
        self.fault = fault
        self.link_v = 0.0
        self.record = record
        self.record_period_s = record_period_s
        self._last_rec = -1e9
        self.trace: dict[str, list] = {k: [] for k in (
            "t_h", "soc_true", "soc_est", "soc_cell_err_max", "v_min", "v_max", "t_max", "current", "state",
            "isc_risk", "isc_leak_a", "leak_faulty", "leak_max_healthy", "r_isc", "true_leak_a",
            "temp_faulty", "rest_z_max")}
        self.res = RunResult(seed=seed, days=0.0, fault=fault)
        self._soc_err2 = 0.0
        self._soc_n = 0
        self._soc_cnt = 0
        self.balance = np.zeros(self.pack.soc.size, dtype=bool)
        self.fw_out = None
        # first firmware step at rest initialises SOC from OCV
        self._fw_step(0.1, REQ_NONE, 0.0, cooling=False, charger=False)

    # ------------------------------------------------------------------ core
    def _fw_step(self, dt: float, request: int, current: float, cooling: bool, charger: bool):
        pk = self.pack
        out = self.fw.out
        cmd = out.contactor_cmd
        pk.step(current, dt, self.balance, cooling)
        # DC link: follows the pack through the main contactor, charges through
        # the precharge resistor, otherwise slowly discharges.
        if (cmd & CONT_NEG) and (cmd & CONT_POS):
            self.link_v = pk.pack_voltage
        elif (cmd & CONT_NEG) and (cmd & CONT_PRE):
            self.link_v += (pk.pack_voltage - self.link_v) * (1.0 - np.exp(-dt / LINK_TAU_S))
        else:
            self.link_v *= np.exp(-dt / 5.0)
        self.fw.vcu(request)
        out = self.fw.step(dt, pk.measure_cells(), pk.measure_temps(), pk.measure_current(current),
                           pk.pack_voltage, self.link_v, cmd, charger)
        self.balance = self.fw.balance_mask()
        self._observe(out)
        return out

    def _observe(self, out) -> None:
        pk, res = self.pack, self.res
        t = pk.t
        lvl = int(out.isc_risk)
        for k in range(1, lvl + 1):
            if k not in res.t_isc_level:
                res.t_isc_level[k] = t
                res.suspect_at_level[k] = int(out.isc_cell)
        res.max_isc_level = max(res.max_isc_level, lvl)
        if res.t_conventional is None:
            reason = ""
            if out.faults & FAULT_CONVENTIONAL:
                reason = f"fault 0x{out.faults & FAULT_CONVENTIONAL:x}"
            elif out.warnings & WARN_IMBALANCE:
                reason = "imbalance warning"
            elif out.warnings & WARN_OT:
                reason = "over-temperature warning"
            if reason:
                res.t_conventional = t
                res.conventional_reason = reason
                res.conventional_cell = int(out.v_min_idx)
        if (res.t_conventional_on_cell is None and self.fault is not None and int(out.v_min_idx) == self.fault.cell
                and ((out.faults & FAULT_CONVENTIONAL) or (out.warnings & (WARN_IMBALANCE | WARN_OT)))):
            res.t_conventional_on_cell = t
        if res.t_thermal_event is None and pk.max_temp >= THERMAL_EVENT_C:
            res.t_thermal_event = t
        if res.t_contactors_opened_by_isc is None and (out.faults & (1 << 16)):
            res.t_contactors_opened_by_isc = t
        true_soc = float(np.mean(pk.soc))
        # per-cell estimation error (the user-facing pack SOC is intentionally
        # not the mean, so cells are compared one by one)
        if self._soc_n % 10 == 0:
            err = np.asarray(out.soc_cell[:]) - pk.soc
            self._soc_err2 += float(np.mean(err ** 2))
            self._soc_cnt += 1
        self._soc_n += 1
        if self.record and (t - self._last_rec >= self.record_period_s):
            self._last_rec = t
            tr = self.trace
            est = np.array(out.soc_cell[:])
            leak = np.array(out.isc_leak_cell[:])
            fc = self.fault.cell if self.fault else -1
            healthy = np.delete(leak, fc) if fc >= 0 else leak
            tr["t_h"].append(t / 3600)
            tr["soc_true"].append(true_soc)
            tr["soc_est"].append(float(out.soc_pack))
            tr["soc_cell_err_max"].append(float(np.max(np.abs(est - pk.soc))))
            tr["v_min"].append(float(out.v_cell_min))
            tr["v_max"].append(float(out.v_cell_max))
            tr["t_max"].append(float(out.t_max_c))
            tr["current"].append(float(self._last_current))
            tr["state"].append(int(out.state))
            tr["isc_risk"].append(lvl)
            tr["isc_leak_a"].append(float(out.isc_leak_a))
            tr["leak_faulty"].append(float(leak[fc]) if fc >= 0 else 0.0)
            tr["leak_max_healthy"].append(float(np.max(healthy)))
            tr["r_isc"].append(float(pk.isc_resistance()))
            tr["true_leak_a"].append(float(pk.i_isc.max()))
            tr["temp_faulty"].append(float(pk.temp[fc]) if fc >= 0 else float(pk.max_temp))
            tr["rest_z_max"].append(float(out.isc_rest_z_max))

    _last_current = 0.0

    def _bring_up(self, request: int, charger: bool) -> bool:
        """Run the precharge sequence with fine time steps."""
        for _ in range(400):
            out = self._fw_step(0.01, request, 0.0, cooling=True, charger=charger)
            if out.state in (3, 4):
                return True
            if out.state == 5:
                return False
        return False

    # -------------------------------------------------------------- segments
    def drive(self, speed: np.ndarray, dt: float = 1.0) -> None:
        ok = self._bring_up(REQ_DRIVE, False)
        v = speed
        a = np.gradient(v, dt)
        p_wheel = wheel_power(v, a, self.veh)
        for k in range(len(v)):
            out = self.fw.out
            if not ok or out.state != 3:
                self.res.missed_drive_s += dt
                self._last_current = 0.0
                self._fw_step(dt, REQ_DRIVE if ok else REQ_NONE, 0.0, cooling=False, charger=False)
                continue
            vp = max(self.pack.pack_voltage, 1.0)
            p_bat = battery_power(float(p_wheel[k]), self.veh, out.i_chg_limit_a * vp)
            i = p_bat / vp
            i = min(i, out.i_dis_limit_a) if i > 0 else max(i, -out.i_chg_limit_a)
            self._last_current = i
            self.res.energy_kwh += i * vp * dt / 3.6e6
            self.res.driven_km += v[k] * dt / 1000
            self._fw_step(dt, REQ_DRIVE, i, cooling=True, charger=False)
        self._last_current = 0.0
        self._fw_step(0.5, REQ_NONE, 0.0, cooling=False, charger=False)

    def charge(self, duration_s: float, power_w: float, target_soc: float, dt: float = 10.0) -> None:
        t_end = self.pack.t + duration_s
        ok = self._bring_up(REQ_CHARGE, True)
        while ok and self.pack.t < t_end:
            out = self.fw.out
            if out.state != 4 or out.soc_pack >= target_soc:
                break
            vp = max(self.pack.pack_voltage, 1.0)
            i = -min(power_w / vp, out.i_chg_limit_a)
            self._last_current = i
            self._fw_step(dt, REQ_CHARGE, i, cooling=True, charger=True)
        self._last_current = 0.0
        remaining = t_end - self.pack.t
        if remaining > 0:
            self.park(remaining)

    def park(self, duration_s: float, dt: float = 60.0) -> None:
        t_end = self.pack.t + duration_s
        self._fw_step(0.5, REQ_NONE, 0.0, cooling=False, charger=False)
        while self.pack.t < t_end:
            self._fw_step(min(dt, max(t_end - self.pack.t, 0.1)), REQ_NONE, 0.0, cooling=False, charger=False)

    # ------------------------------------------------------------------- run
    def run(self, days: float, stop_after_thermal_s: float = 3600.0) -> RunResult:
        day = 0
        t_stop = days * 86400.0
        while self.pack.t < t_stop:
            for seg in daily_schedule(day, self.rng):
                if self.pack.t >= t_stop:
                    break
                if self.res.t_thermal_event is not None and self.pack.t > self.res.t_thermal_event + stop_after_thermal_s:
                    t_stop = self.pack.t
                    break
                if seg.kind == "drive":
                    self.drive(seg.speed)
                elif seg.kind == "charge":
                    self.charge(seg.duration_s, seg.charge_power_w, seg.target_soc)
                else:
                    self.park(seg.duration_s)
            day += 1
        r = self.res
        r.days = self.pack.t / 86400.0
        r.dtcs = self.fw.dtcs()
        r.final_leak_estimate_a = float(self.fw.out.isc_leak_a)
        if self.fault is not None:
            r.final_leak_faulty_cell_a = float(self.fw.out.isc_leak_cell[self.fault.cell])
        r.soc_rmse = float(np.sqrt(self._soc_err2 / max(self._soc_cnt, 1)))
        r.trace = {k: np.array(v) for k, v in self.trace.items()} if self.record else {}
        return r
