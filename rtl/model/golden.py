"""Bit-exact golden model of vg_safety_monitor and stimulus generator.

Generates `rtl/tb/vectors/<name>.memh` for tb_safety_monitor.v. Each line is a
48-bit command: [47:40] opcode, [39:32] address, [31:0] data.

    0x00  AFE byte (data[7:0])            0x01  scan_start pulse
    0x02  current sample (data[15:0])     0x03  APB write  (addr, data)
    0x04  APB read and compare (addr, expected data)
    0x05  idle data cycles                0xFF  end

Scenarios use the Python pack model from sim/ so the hardware sees realistic,
noisy, quantised voltages.
"""

from __future__ import annotations

import sys
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "sim"))

N = 96
RECIP = (2 ** 24 + N // 2) // N
VEC_DIR = ROOT / "rtl" / "tb" / "vectors"

OP_BYTE, OP_SCAN, OP_CURR, OP_WR, OP_RD, OP_IDLE, OP_END = 0, 1, 2, 3, 4, 5, 0xFF
REG = {"ID": 0x00, "CTRL": 0x04, "STATUS": 0x08, "CLEAR": 0x0C, "OV_TH": 0x10, "UV_TH": 0x14, "DEB_N": 0x18,
       "OC": 0x1C, "DEV_K": 0x20, "DEV_H": 0x24, "RELAX": 0x28, "I_REST": 0x2C, "ALARM_CELL": 0x30,
       "MEAN": 0x34, "PEC_ERR": 0x38, "WDT_KICK": 0x3C, "WDT_TIMEOUT": 0x40, "WDT_WINMIN": 0x44,
       "FAULT_EN": 0x48, "S_MAX": 0x4C, "COMM_LIMIT": 0x50}


def pec15(data: bytes | list[int]) -> int:
    rem = 16
    for byte in data:
        for b in range(7, -1, -1):
            fb = ((byte >> b) & 1) ^ ((rem >> 14) & 1)
            rem = (rem << 1) & 0x7FFF
            if fb:
                rem ^= 0x4599
    return (rem << 1) & 0xFFFF


def scan_bytes(codes: np.ndarray, corrupt_group: int | None = None) -> list[int]:
    out = []
    for g in range(N // 3):
        d = []
        for c in codes[3 * g:3 * g + 3]:
            d += [int(c) & 0xFF, (int(c) >> 8) & 0xFF]
        p = pec15(d)
        if g == corrupt_group:
            p ^= 0x0100
        out += d + [(p >> 8) & 0xFF, p & 0xFF]
    return out


def s16(x: int) -> int:
    return x & 0xFFFF


@dataclass
class Model:
    """Scan-level model of the monitor (same arithmetic as the RTL)."""

    ov_th: int = 42500
    uv_th: int = 28000
    deb_n: int = 3
    oc_th: int = 6000
    oc_n: int = 10
    k: int = 30
    h: int = 2000
    relax: int = 180
    i_rest: int = 20
    comm_limit: int = 5
    en: bool = True
    bal_active: bool = False
    # state
    ov_cnt: list = field(default_factory=lambda: [0] * N)
    uv_cnt: list = field(default_factory=lambda: [0] * N)
    ov: bool = False
    uv: bool = False
    first_cell: int = 0
    first_valid: bool = False
    oc: bool = False
    oc_cnt: int = 0
    scan_rest: bool = True
    mean_prev: int = 0
    have_mean: bool = False
    phase: int = 0
    rest_cnt: int = 0
    base_cnt: int = 0
    first_in_phase: bool = True
    bacc: list = field(default_factory=lambda: [0] * N)
    s: list = field(default_factory=lambda: [0] * N)
    alarm: bool = False
    alarm_cell: int = 0
    s_max: int = 0
    pec_err: int = 0
    bad_scans: int = 0
    comm_fault: bool = False

    def current(self, raw: int) -> None:
        v = raw - 0x10000 if raw & 0x8000 else raw
        mag = (-v) & 0xFFFF if v < 0 else v
        if not self.en:
            return
        if mag > self.oc_th:
            self.oc_cnt = min(self.oc_cnt + 1, 255)
            if self.oc_cnt >= self.oc_n:
                self.oc = True
        else:
            self.oc_cnt = 0
        if mag > self.i_rest:
            self.scan_rest = False

    def scan_start(self) -> None:
        self.scan_rest = True

    def scan(self, codes: np.ndarray, corrupt_group: int | None) -> None:
        good = [g != corrupt_group for g in range(N // 3)]
        scan_ok = all(good)
        if corrupt_group is not None:
            self.pec_err = min(self.pec_err + 1, 0xFFFF)
        total = 0
        s_run = 0
        for i in range(N):
            if not good[i // 3]:
                continue
            code = int(codes[i])
            total += code
            # window comparators
            if self.en:
                oc_ = self.ov_cnt[i]
                uc_ = self.uv_cnt[i]
                ovn, uvn = code > self.ov_th, code < self.uv_th
                self.ov_cnt[i] = (7 if oc_ == 7 else oc_ + 1) if ovn else 0
                self.uv_cnt[i] = (7 if uc_ == 7 else uc_ + 1) if uvn else 0
                if ovn and oc_ + 1 >= self.deb_n:
                    self.ov = True
                    if not self.first_valid:
                        self.first_cell, self.first_valid = i, True
                if uvn and uc_ + 1 >= self.deb_n:
                    self.uv = True
                    if not self.first_valid:
                        self.first_cell, self.first_valid = i, True
            # deviation CUSUM
            if self.en and self.have_mean:
                dev = code - self.mean_prev
                if self.phase == 1:
                    acc = (0 if self.first_in_phase else self.bacc[i]) + dev
                    self.bacc[i] = (acc >> 3) if self.base_cnt == 7 else acc
                elif self.phase == 2:
                    drop = self.bacc[i] - dev
                    t = (0 if self.first_in_phase else self.s[i]) + drop - self.k
                    sn = 0 if t < 0 else min(t, 0xFFFFFF)
                    self.s[i] = sn
                    s_run = max(s_run, sn)
                    if sn > self.h and not self.alarm:
                        self.alarm, self.alarm_cell = True, i
        # end of scan
        if scan_ok:
            self.mean_prev = ((total * RECIP) >> 24) & 0xFFFF
        if self.phase == 2:
            self.s_max = s_run
        if not self.en or not scan_ok or not self.scan_rest or self.bal_active or not self.have_mean:
            self.phase, self.rest_cnt, self.first_in_phase = 0, 0, True
        elif self.phase == 0:
            if self.rest_cnt + 1 >= self.relax:
                self.phase, self.base_cnt, self.first_in_phase = 1, 0, True
            self.rest_cnt += 1
        elif self.phase == 1:
            self.first_in_phase = False
            if self.base_cnt == 7:
                self.phase, self.first_in_phase = 2, True
            self.base_cnt += 1
        else:
            self.first_in_phase = False
        if scan_ok:
            self.have_mean = True
        if self.en:
            if not scan_ok:
                self.bad_scans = min(self.bad_scans + 1, 255)
                if self.bad_scans >= self.comm_limit:
                    self.comm_fault = True
            else:
                self.bad_scans = 0

    def status(self) -> int:
        return ((self.phase & 3) << 8) | (int(self.comm_fault) << 5) | (int(self.alarm) << 3) | \
               (int(self.oc) << 2) | (int(self.uv) << 1) | int(self.ov)

    def alarm_cell_reg(self) -> int:
        return (int(self.first_valid) << 16) | (self.alarm_cell << 8) | self.first_cell


class Stim:
    def __init__(self):
        self.lines: list[str] = []

    def cmd(self, op: int, addr: int = 0, data: int = 0) -> None:
        self.lines.append(f"{op:02X}{addr:02X}{data & 0xFFFFFFFF:08X}")

    def wr(self, name: str, data: int) -> None:
        self.cmd(OP_WR, REG[name], data)

    def rd(self, name: str, expect: int) -> None:
        self.cmd(OP_RD, REG[name], expect)

    def save(self, name: str) -> Path:
        VEC_DIR.mkdir(parents=True, exist_ok=True)
        self.cmd(OP_END)
        p = VEC_DIR / f"{name}.memh"
        p.write_text("\n".join(self.lines) + "\n")
        return p


def configure(st: Stim, m: Model) -> None:
    st.wr("OV_TH", m.ov_th)
    st.wr("UV_TH", m.uv_th)
    st.wr("DEB_N", m.deb_n)
    st.wr("OC", (m.oc_n << 16) | m.oc_th)
    st.wr("DEV_K", m.k)
    st.wr("DEV_H", m.h)
    st.wr("RELAX", m.relax)
    st.wr("I_REST", m.i_rest)
    st.wr("COMM_LIMIT", m.comm_limit)
    st.wr("CTRL", int(m.en) | (int(m.bal_active) << 1))
    st.rd("ID", 0x5647534D)


def emit_scan(st: Stim, m: Model, codes: np.ndarray, currents: list[int], corrupt: int | None, check: bool) -> None:
    st.cmd(OP_SCAN)
    m.scan_start()
    for c in currents:
        st.cmd(OP_CURR, 0, s16(c))
        m.current(s16(c))
    for b in scan_bytes(codes, corrupt):
        st.cmd(OP_BYTE, 0, b)
    m.scan(codes, corrupt)
    st.cmd(OP_IDLE, 0, 8)
    if check:
        st.rd("STATUS", m.status())
        st.rd("ALARM_CELL", m.alarm_cell_reg())
        st.rd("MEAN", m.mean_prev)
        st.rd("S_MAX", m.s_max)


def pack_scans(hours: float, scan_s: float, fault_cell: int | None, r_isc: float, seed: int):
    """Rest-period cell codes from the Python pack model (100 uV/LSB)."""
    from voltguard_sim.pack import IscFault, Pack
    fault = IscFault(cell=fault_cell, t_onset_s=0.0, r_start_ohm=r_isc, r_end_ohm=r_isc, progression_s=0) \
        if fault_cell is not None else None
    pack = Pack(seed=seed, soc0=0.6, fault=fault)
    n = int(hours * 3600 / scan_s)
    for _ in range(n):
        pack.step(0.0, scan_s, None, cooling=False)
        v = pack.measure_cells()
        yield np.clip(np.round(v / 1e-4), 0, 65535).astype(int)


def scenario_isc(name: str, fault_cell: int | None, r_isc: float, hours: float, seed: int) -> dict:
    st, m = Stim(), Model(relax=30)            # 5 min relaxation at 10 s scans keeps the run short
    configure(st, m)
    rng = np.random.default_rng(seed)
    alarm_scan = None
    for k, codes in enumerate(pack_scans(hours, 10.0, fault_cell, r_isc, seed)):
        corrupt = 5 if k == 40 else None      # one corrupted frame: that scan must be ignored
        currents = [int(x) for x in rng.integers(-3, 4, size=2)]
        emit_scan(st, m, codes, currents, corrupt, check=True)
        if m.alarm and alarm_scan is None:
            alarm_scan = k
    path = st.save(name)
    return {"name": name, "vectors": str(path.relative_to(ROOT)), "lines": len(st.lines),
            "alarm": m.alarm, "alarm_cell": m.alarm_cell if m.alarm else None, "pec_errors": m.pec_err,
            "alarm_after_min": None if alarm_scan is None else round((alarm_scan + 1) * 10.0 / 60.0, 1),
            "leak_a": None if fault_cell is None else round(3.6 / r_isc, 2)}


def scenario_protection(name: str = "protection") -> dict:
    """OV debounce, UV, hardware over-current, comm fault, clear, watchdog window."""
    st, m = Stim(), Model(relax=1000)
    configure(st, m)
    base = np.full(N, 37000)
    # 2 scans of OV on cell 17 (below debounce), then back: no flag
    for k in range(4):
        codes = base.copy()
        if k < 2:
            codes[17] = 43000
        emit_scan(st, m, codes, [0], None, check=True)
    # 3 consecutive scans of OV on cell 63: flag, first cell 63
    for _ in range(3):
        codes = base.copy()
        codes[63] = 43000
        emit_scan(st, m, codes, [0], None, check=True)
    # clear the window comparator
    st.wr("CLEAR", 0x1)
    m.ov = m.uv = m.first_valid = False
    m.first_cell = 0
    m.ov_cnt = [0] * N
    m.uv_cnt = [0] * N
    emit_scan(st, m, base, [0], None, check=True)
    # UV on cell 2
    for _ in range(3):
        codes = base.copy()
        codes[2] = 27000
        emit_scan(st, m, codes, [0], None, check=True)
    # over-current: 9 samples above threshold (no trip), then 10 (trip); negative too
    emit_scan(st, m, base, [7000] * 9 + [0], None, check=True)
    emit_scan(st, m, base, [-7000] * 10, None, check=True)
    # comm fault: 5 consecutive bad scans
    for k in range(5):
        emit_scan(st, m, base, [0], k % 32, check=True)
    st.rd("PEC_ERR", m.pec_err)
    # watchdog: enable, kick inside the window, then let it expire
    st.wr("WDT_WINMIN", 2)
    st.wr("WDT_TIMEOUT", 5)
    st.wr("CTRL", 0x5)
    st.cmd(OP_IDLE, 0, 3 * 1024)
    st.wr("WDT_KICK", 0xA5)
    st.rd("STATUS", m.status())
    st.cmd(OP_IDLE, 0, 7 * 1024)
    st.rd("STATUS", m.status() | (1 << 4))
    path = st.save(name)
    return {"name": name, "vectors": str(path.relative_to(ROOT)), "lines": len(st.lines)}


def main() -> None:
    results = [
        scenario_isc("isc_hard_short", fault_cell=41, r_isc=2.0, hours=2.5, seed=11),
        scenario_isc("healthy_rest", fault_cell=None, r_isc=np.inf, hours=2.5, seed=12),
        scenario_protection(),
    ]
    for r in results:
        print(r)


if __name__ == "__main__":
    main()
