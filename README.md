# VoltGuard

**Catching EV battery fires days before they start.**

VoltGuard is an electric-vehicle battery management system (BMS) built to
detect **internal short circuits** in individual cells while they are still
small. It spans the full stack an automotive battery team works across:

| | |
|---|---|
| **Embedded** | C11 BMS firmware for an STM32F446 (Cortex-M4F): 96 per-cell Kalman filters, protection, contactor sequencing, balancing, state of power, CAN with E2E protection, and the internal-short detector |
| **Semiconductor / VLSI** | A Verilog safety-monitor block that watches the same cell data independently of the microcontroller and can open the contactors on its own. Verified bit-exact against a golden model and synthesised to SkyWater 130 nm |
| **Automotive EV** | A 96-cell pack and vehicle model with daily driving, parking and charging. The real compiled firmware runs in the loop, and faults are injected to measure detection against ground truth |

![A developing internal short, detected by VoltGuard 84 hours before the thermal event](docs/images/isc_timeline.png)

---

## The problem

Every lithium-ion cell is made from foils thinner than kitchen aluminium foil,
stacked and folded at high speed. Rarely, a cell leaves the factory with a
defect that lets its electrodes touch through a small area: a burr, a
particle, a torn tab, a folded separator. That **internal short** drains the
cell slowly at first. Over days or weeks it can grow until the cell heats
itself into thermal runaway.

This is not hypothetical. GM recalled every Chevrolet Bolt EV and EUV built
since 2017 after fires traced to two rare manufacturing defects in the same
cell, a **torn anode tab and a folded separator**. GM put the recall at
about **$2 billion**, most of it reimbursed by the cell supplier
([GM](https://experience.gm.com/recalls/bolt-ev),
[Consumer Reports](https://www.consumerreports.org/cars/car-recalls-defects/chevrolet-bolt-recalled-again-due-to-fire-concerns-a3566085147)).
Reviews of battery accidents name internal short circuits as a leading cause
of thermal runaway ([Xiong et al., *iScience* 2020](https://pmc.ncbi.nlm.nih.gov/articles/PMC7150528)).

A conventional BMS watches fixed limits: over-voltage, under-voltage,
over-temperature, and a 100 mV imbalance alarm. A developing short stays
inside those limits until it is already severe. But the short is *leaking
charge* the whole time, and that leak is measurable.

## The approach

VoltGuard estimates the hidden leakage current of every cell and asks a
statistical question: **is one cell losing charge over time, faster than its
95 neighbours, in a way that usage cannot explain?**

1. **Leakage estimator.** Each cell's SOC relative to the pack is regressed on
   pack SOC (which absorbs capacity differences) and on time (a leak). The
   time slope × capacity *is* the leakage current. A verdict needs the leak to
   be large, statistically significant against its own error, and an outlier
   against the other 95 cells.
2. **Rest-period test.** While parked, no charge flows, so a cell sagging
   relative to the others can only be leaking.
3. **Thermal corroboration** from the two sensors in each module.
4. **Independent hardware net.** A Verilog CUSUM monitor with its own path to
   the contactors, for hard shorts even if the microcontroller has failed.

The response is graduated: **advisory** (schedule service) → **warning**
(cap charging at 80 %, stop balancing) → **critical** (open the contactors).
The suspect cell, its estimated leak current and its short resistance go out
on CAN. Details and math: **[docs/ISC_DETECTION.md](docs/ISC_DETECTION.md)**.

## Results

> **These are simulation results.** The pack model is deliberately richer than
> the firmware's model (2-RC vs 1-RC cells, per-cell spreads, sensor noise and
> offsets), but it is still a model. VoltGuard has **not** been tested on real
> cells. The numbers show the method works against a realistic plant; field
> validation is the next step.

All numbers come from [`sim/scenarios/evaluate.py`](sim/scenarios/evaluate.py),
which runs the compiled firmware in closed loop with the pack model
([full report](results/evaluation.md)).

**Healthy packs: false alarms.** 20 packs, 140 pack-days, 13,186 km of
simulated driving, charging and parking.

| | packs with a false alarm |
|---|---|
| VoltGuard (any level) | **0 / 20** |
| Conventional BMS (any alarm) | 5 / 20 |

**Progressive shorts.** 30 packs, each with one cell whose short resistance
falls from 300–3,000 Ω to 0.05 Ω over 2–10 days, ending in a thermal event.

![Warning lead time per pack](docs/images/lead_time.png)

| Alert | warned before the thermal event | median lead time | shortest |
|---|---|---|---|
| VoltGuard warning | 30 / 30 | **63.8 h** | 23.8 h |
| VoltGuard critical (contactors open) | 30 / 30 | 23.5 h | 1.3 h |
| Conventional BMS, first alarm | 30 / 30 | 31.7 h | 8.2 h |

VoltGuard warned earlier than the conventional BMS in **all 30 packs**, and
named the correct cell (of 96) in **30 / 30**.

**Constant soft shorts.** These never become a thermal event, but they are
exactly the cells a manufacturer wants back.

| Short | leak | VoltGuard: detected / time | conventional: detected / time | leak estimate |
|---|---|---|---|---|
| 10 Ω | 370 mA | 4/4 in **1.9 h** | 4/4 in 30.4 h | 329 mA |
| 30 Ω | 123 mA | 4/4 in **3.1 h** | 4/4 in 97.1 h | 116 mA |
| 100 Ω | 37 mA | 4/4 in **13.2 h** | 1/4 in 110.4 h | 38 mA |
| 300 Ω | 12 mA | not flagged (below the 15 mA threshold) | 0/4 | 12.8 mA |
| 1000 Ω | 3.7 mA | not flagged | 0/4 | 3.7 mA |

Shorts below 15 mA overlap natural self-discharge, so VoltGuard deliberately
does not alarm on them. It still *measures* them accurately, which fleet
analytics could use.

Other measurements:

* Median per-cell SOC error (RMS) on healthy packs: **0.5 %**.
* The hardware monitor caught a 2 Ω (1.8 A) short in a parked pack after
  **47 min**, including relaxation and baseline time, with no help from the
  microcontroller. It raised no alarm on a healthy pack under the same noise.

## What's in the repository

```
firmware/
  core/          portable C11 BMS (the same code runs on target, in unit tests and in the simulation)
    src/isc_detect.c    internal-short detector        src/soc_ekf.c      per-cell EKF
    src/protection.c    thresholds + plausibility      src/power_limits.c state of power
    src/contactor.c     precharge / weld supervision   src/balancing.c    SOC-based passive balancing
    src/can_msgs.c      CAN packing, CRC-8 E2E         src/pec15.c        AFE packet error code
    src/bms.c           state machine, DTCs, data flow
  tests/         464 unit-test checks (also run under ASan/UBSan)
  port/stm32f446/       startup, clocks, LTC6811 isoSPI driver, bxCAN, ADC, IWDG, linker script
rtl/
  src/           vg_safety_monitor: PEC-15 receiver, OV/UV/OC, deviation CUSUM, watchdog, APB3 registers
  model/         bit-exact Python golden model + stimulus generator
  tb/            self-checking testbench
  synth/         Yosys flow (generic + SKY130)
sim/
  voltguard_sim/ pack truth model, vehicle model, usage schedule, ctypes firmware bridge
  scenarios/     Monte Carlo evaluation, figures
  tests/         SIL tests, DBC cross-check, physics checks
can/voltguard.dbc   CAN database (VCU command, BMS status, limits, cell stats, faults, ISC report)
docs/               ISC_DETECTION · ARCHITECTURE · HARDWARE · SAFETY
```

## Build and run

Requirements on Ubuntu 24.04:

```bash
sudo apt install cmake gcc gcc-arm-none-eabi libnewlib-arm-none-eabi iverilog verilator yosys cppcheck
pip install -r sim/requirements.txt
```

```bash
make              # firmware unit tests, STM32 build, RTL lint + simulation, Python SIL tests
make evaluate     # full Monte Carlo study (~2.5 min on 2 cores) -> results/
make figures      # regenerate docs/images
make synth        # Yosys synthesis; fetches the SKY130 cell library once (~13 MB)
```

Individual parts:

```bash
cmake -S firmware -B firmware/build && cmake --build firmware/build && (cd firmware/build && ctest)
make -C firmware/port/stm32f446          # -> build/voltguard_f446.elf / .bin
make -C rtl lint sim synth
cd sim && python -m pytest -q
```

## Verification summary

| Layer | How | Result |
|---|---|---|
| Firmware core | 464 unit-test checks; `-Wall -Wextra -Wconversion -Wdouble-promotion -Werror`; ASan + UBSan; cppcheck | all pass, clean |
| STM32 target | `arm-none-eabi-gcc` cross-build with the same warnings | 18.8 KB flash, 13.5 KB RAM |
| CAN | firmware frames decoded with `cantools` against `can/voltguard.dbc`; independently built VCU frames accepted | pass |
| RTL | Verilator `-Wall` lint; 3 Icarus testbenches; 7,278 register reads compared with the golden model | clean; all pass |
| Synthesis | Yosys → SKY130 HD (tt, 25 °C, 1.8 V) | 19,616 cells, 5,298 flip-flops, 0.217 mm² |
| System | 13 pytest SIL / model tests; Monte Carlo study above | all pass |

GitHub Actions runs all of this on every push (the synthesis and a quick
Monte Carlo study included).

## Honest limitations

* **No hardware-in-the-loop yet.** The STM32 drivers (LTC6811 over isoSPI,
  bxCAN, ADC) compile but have not run on a board, and the LTC6811 driver was
  written from the datasheet command set. The PEC-15 implementation is checked
  against the datasheet's example values.
* **Simulation only.** See the note above Results. Real cells add hysteresis,
  ageing and temperature gradients that the model does not include.
* **Fast-growing shorts:** the leak *estimate* lags the true current (it has a
  24 h memory); detection comes from the trend crossing thresholds.
* **Out of scope:** shorts that develop in minutes (crash, nail penetration).
  Hard voltage, temperature and current limits still cover those.
* **RTL:** no static timing analysis or place-and-route yet. Per-cell state
  lives in flip-flops; a production design would use an SRAM macro.
* **The safety document** follows ISO 26262 structure for illustration; it is
  not a certified safety case.

## Roadmap

- [ ] Run the firmware on a Nucleo-F446RE with a real LTC6811 board (hardware in the loop)
- [ ] Validate on cells with an induced soft short (e.g. an external resistor on one cell of a module)
- [ ] OpenSTA timing and an OpenLane place-and-route of the safety monitor; per-cell state in SRAM
- [ ] Cell-level hysteresis and ageing in the plant model; temperature-dependent OCV
- [ ] Fleet view: aggregate per-cell leak estimates from many vehicles over the cloud
- [ ] AUTOSAR-style module split (Com, E2E, Dem) and MISRA C checking

## License

[MIT](LICENSE). Vendored CMSIS headers in `firmware/port/stm32f446/vendor/` are
Apache-2.0 by ARM and STMicroelectronics.
