# VoltGuard hardware safety monitor (RTL)

`rtl/src/` holds a synthesizable Verilog-2005 block, `vg_safety_monitor`, which
runs beside the BMS microcontroller. It sees the same cell-monitor data stream
and current samples, and drives an active-low `fault_n` line straight to the
contactor driver. If the MCU hangs, loses its clock, or runs faulty software,
this block can still open the pack.

```mermaid
flowchart LR
    AFE["Cell monitor chain<br/>(isoSPI bytes)"] --> RX["vg_afe_rx<br/>PEC-15 check, frame → samples"]
    RX --> WIN["vg_window_cmp<br/>OV / UV, debounced"]
    RX --> DEV["vg_dev_cusum<br/>rest-period deviation CUSUM"]
    I["Current samples"] --> OC["vg_oc_monitor<br/>over-current, rest detect"]
    OC -- scan_rest --> DEV
    MCU["MCU (APB3)"] --> REGS["registers, CLEAR, FAULT_EN"]
    MCU -- kick --> WDT["vg_watchdog<br/>windowed"]
    WIN & DEV & OC & WDT & RX --> OR(("OR"))
    OR --> F["fault_n → contactor driver"]
```

## Blocks

| Module | Function |
|---|---|
| `vg_pec15` | Byte-serial CRC-15 (poly 0x4599, seed 0x0010) of the LTC681x protocol. Checked against the datasheet values PEC(0x0001) = 0x3D6E and PEC(0x0004) = 0x07C2. |
| `vg_afe_rx` | Assembles 8-byte register groups (3 cell codes + PEC). Drops bad frames and marks the scan invalid, so statistics are never computed on a partial scan. |
| `vg_window_cmp` | Per-cell OV/UV with a debounce counter per cell (`deb_n` consecutive scans). Sticky flags and the first faulty cell index. |
| `vg_oc_monitor` | Signed current samples (0.1 A/LSB). Trips after `oc_n` consecutive samples above the threshold, in either direction. Also reports whether a scan was "at rest". |
| `vg_dev_cusum` | Rest-period cell-deviation CUSUM: IDLE → (relaxation) → BASE (8-scan baseline) → MON. The mean uses a multiply-by-reciprocal instead of a divider. |
| `vg_watchdog` | Windowed: kicking too early or too late both expire it. |
| `vg_safety_monitor` | APB3 register file, comm-loss supervision, fault aggregation with per-source enables. |

### Deviation CUSUM arithmetic (bit-exact with `rtl/model/golden.py`)

```
dev_i  = code_i − mean_prev                        17-bit signed
mean   = (Σ code_i · round(2^24 / N)) >> 24         one multiplier, no divider
BASE:  base_i = (Σ_8 scans dev_i) >>> 3
MON:   S_i = max(0, S_i + (base_i − dev_i) − k)     24-bit, saturating
alarm when S_i > h (sticky, first cell recorded)
```

State is reset lazily with a `first_in_phase` flag, so there is no 96-cycle
clear loop.

## Register map

| Addr | Name | Access | Description |
|---|---|---|---|
| 0x00 | ID | RO | 0x5647534D ("VGSM") |
| 0x04 | CTRL | RW | [0] enable, [1] balancing active (pauses CUSUM), [2] watchdog enable |
| 0x08 | STATUS | RO | [0] OV [1] UV [2] OC [3] deviation alarm [4] WDT expired [5] comm fault [6] early kick [9:8] CUSUM phase |
| 0x0C | CLEAR | WO | write 1 to clear: [0] window comparators [1] OC [2] CUSUM [3] WDT [4] comm |
| 0x10 / 0x14 | OV_TH / UV_TH | RW | cell code thresholds (100 µV/LSB); reset 4.25 V / 2.80 V |
| 0x18 | DEB_N | RW | debounce scans (reset 3) |
| 0x1C | OC | RW | [15:0] threshold (0.1 A/LSB, reset 600 A), [23:16] samples (reset 10) |
| 0x20 / 0x24 | DEV_K / DEV_H | RW | CUSUM drift allowance / threshold (reset 3 mV, 200 mV·scans) |
| 0x28 | RELAX | RW | rest scans before baselining (reset 180 = 30 min at 10 s scans) |
| 0x2C | I_REST | RW | rest current threshold (reset 2 A) |
| 0x30 | ALARM_CELL | RO | [7:0] first OV/UV cell, [15:8] CUSUM cell, [16] OV/UV valid |
| 0x34 | MEAN | RO | mean cell code of the last valid scan |
| 0x38 | PEC_ERR | RO | PEC error count |
| 0x3C | WDT_KICK | WO | write 0xA5 |
| 0x40 / 0x44 | WDT_TIMEOUT / WDT_WINMIN | RW | in ticks of clk / 2^10 |
| 0x48 | FAULT_EN | RW | which flags drive `fault_n` (reset: all) |
| 0x4C | S_MAX | RO | largest CUSUM statistic in the last monitoring scan |
| 0x50 | COMM_LIMIT | RW | consecutive bad scans before comm fault (reset 5) |

## Verification

The Python golden model replicates the RTL arithmetic exactly and generates
command files for one self-checking testbench (`tb/tb_safety_monitor.v`). The
testbench drives APB writes, AFE bytes and current samples, and compares every
APB read with the model's prediction.

| Scenario | Stimulus | Checks | Result |
|---|---|---|---|
| `protection` | OV below/at debounce, clear, UV, OC both directions, 5 bad-PEC scans, watchdog window | 76 register reads | pass |
| `isc_hard_short` | 2.5 h parked pack from the physics model, 10 s scans, 2 Ω short in cell 41, one corrupted frame | 3,601 reads (STATUS, ALARM_CELL, MEAN, S_MAX each scan) | pass; alarm on cell 41 after 46.8 min |
| `healthy_rest` | same, no short | 3,601 reads | pass; no alarm |

`make lint` (Verilator `-Wall`) is clean.

## Synthesis

`synth/run_synth.sh` runs Yosys twice: generic, then mapped to the SkyWater
SKY130 high-density standard cells (typical corner, 25 °C, 1.8 V). The cell
library is fetched from OpenROAD-flow-scripts at a pinned commit;
power-management, probe and filler cells are excluded as don't-use.

| Metric | Value |
|---|---|
| Standard cells | 19,616 |
| Flip-flops | 5,298 |
| Cell area | 0.217 mm² |

Most flip-flops hold per-cell state (96 × (20-bit baseline + 24-bit CUSUM +
2 × 3-bit debounce counters)). A production version would keep that state in
a small SRAM macro and process cells sequentially, which would shrink the area
considerably. Static timing analysis (OpenSTA) and place-and-route (OpenROAD)
are on the roadmap and have not been run.
