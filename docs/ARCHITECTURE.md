# Architecture

## System

```mermaid
flowchart TB
    subgraph Pack["96S1P pack · 8 modules × 12 cells"]
        CELLS["NMC cells, 100 Ah"] --- NTC["2 NTCs per module"]
    end
    Pack -- "isoSPI (PEC-15)" --> AFE["8 × LTC6811-1<br/>cell monitors"]
    AFE -- SPI --> MCU
    AFE -- "same byte stream" --> HW
    subgraph MCU["STM32F446 · firmware/core"]
        EKF["96 × SOC EKF"] --> ISC["ISC detector"]
        PROT["protection"] --> SM["state machine"]
        ISC --> SM
        SOP["power limits"] --> SM
        BAL["balancing"]
        SM --> CONT["contactor sequencer"]
    end
    subgraph HW["vg_safety_monitor · rtl/ (ASIC / FPGA)"]
        CUSUM["deviation CUSUM"]
        WIN["OV / UV / OC"]
        WDT["watchdog"]
    end
    CONT --> DRV["contactor drivers<br/>NEG · POS · PRE"]
    HW -- "fault_n (independent path)" --> DRV
    MCU <-- "CAN 500 kbit/s · E2E" --> VCU["VCU / charger"]
```

## Firmware layering

| Layer | Files | Rules |
|---|---|---|
| Portable core | `firmware/core/` | C11, no dynamic memory, no recursion, single-precision only (`-Wdouble-promotion`), `-Wconversion -Werror`, pure function of inputs and `dt` |
| Target port | `firmware/port/stm32f446/` | Register-level drivers on CMSIS headers only (no HAL); 100 ms task |
| Host port | `firmware/CMakeLists.txt` | Same core built as unit tests and as `libvoltguard_sil.so` for the simulation |

Because `bms_step()` has no hidden state outside `bms_t` and takes `dt` as an
input, the identical object code is unit-tested, run in the closed-loop
simulation, and cross-compiled for the MCU.

Measured on the STM32 build: 18.8 KB flash, 13.5 KB RAM (the 96 Kalman
filters and the ISC statistics are 11.9 KB of that).

## Data flow per 100 ms step

1. VCU command: E2E check (CRC-8, alive counter), timeout supervision.
2. Cell statistics, then 96 EKF updates (cell current = pack current + that
   cell's bleed current).
3. ISC detector on balancing-corrected SOC (internally sampled once a minute).
4. Power limits, then protection (judged against the limits published in the
   previous step: what the inverter actually obeyed).
5. Fault latching, DTCs with freeze frames.
6. State machine (INIT → STANDBY → PRECHARGE → DRIVE / CHARGE, FAULT).
7. Contactor sequencing.
8. Balancing decision (only at rest or while charging, never with a suspect cell).
9. Outputs and CAN frames 0x200–0x204.

## Simulation (software-in-the-loop)

```mermaid
flowchart LR
    SCHED["daily usage<br/>drive · park · charge"] --> VEH["vehicle dynamics"]
    VEH -- "power request" --> LIM{"obey BMS limits"}
    LIM -- current --> PACK["pack truth model<br/>96 × 2-RC, thermal,<br/>spreads, ISC"]
    PACK -- "noisy, quantised sensors" --> FW["firmware<br/>(libvoltguard_sil.so via ctypes)"]
    FW -- "contactors, balancing,<br/>limits, CAN" --> LIM
    FW --> SCORE["scoring vs ground truth"]
    PACK --> SCORE
```

The plant is deliberately richer than the firmware's own model: 2-RC vs
1-RC, per-cell capacity, resistance and time-constant spread, natural
self-discharge, temperature-dependent resistance, current-sensor gain and
offset error, ADC quantisation. The firmware never sees ground truth.
