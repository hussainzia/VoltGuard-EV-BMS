# How VoltGuard detects an internal short

## The physics

A defect inside a cell, such as a burr, a torn tab, a folded separator or a
metal particle, can let the electrodes touch through a small area. Electrically,
that is a resistance R_isc in parallel with the cell:

```
        ┌──────────────── cell ────────────────┐
  (+) ──┤  OCV(SOC) ── R0 ── R1‖C1 ── R2‖C2    ├── (−)
        │        └──────────── R_isc ──────────┘   ← the short
        └──────────────────────────────────────┘
```

* The cell discharges itself through the short: I_leak = V / R_isc.
* The short dissipates heat inside the cell: P = V² / R_isc.

Early on, R_isc is large. At 1 kΩ the leak is about 4 mA and the heat is a few
milliwatts, which is invisible. If the defect grows, R_isc falls, the heat rises
with 1/R, and below roughly 0.1 Ω the cell can reach temperatures where
exothermic side reactions take over (thermal runaway).

A conventional BMS compares cell voltages and temperatures with fixed limits:
under-voltage, over-temperature, and a 100 mV imbalance alarm. Those limits
are only crossed when the short is already severe. The early leak is there to
be measured, though. **VoltGuard looks for the leak, not for its
consequences.**

## Why it is hard

| Difficulty | Why it matters | How VoltGuard handles it |
|---|---|---|
| The signal is tiny | 15 mA in a 100 Ah cell is 0.015 % SOC per hour | Long regression windows (24 h) and a per-cell Kalman filter |
| Cells differ anyway | ±1.5 % capacity spread moves SOC with every Ah | A capacity term in the regression separates "per Ah" drift from "per hour" drift |
| The OCV curve is flat in the middle | 20–50 % SOC: ~4 mV per % | Work in the SOC domain, not raw volts |
| …and steep at the ends | 0–5 % SOC: ~90 mV per % | Robust statistics *across cells*: conditions that affect every cell raise everyone's noise floor |
| Balancing hides leaks | The BMS bleeds the healthy cells down to match the leaker | The firmware knows exactly what it bled; it adds that charge back before analysis |
| Estimator transients | After a charge or drive, Kalman states settle for hours | Required history scales with the claimed severity |
| False alarms are expensive | A spurious "battery fault" costs trust and service visits | Every level needs two independent statistical tests to agree, confirmed over 10 samples |

## Detector 1: leakage estimator (slow, sensitive)

The per-cell extended Kalman filter (`soc_ekf.c`) estimates SOC for all 96
cells. The cell's model current includes its own balancing bleed, and the
bleed is added back before analysis (`soc_unbal`). Every 60 s, each cell's
SOC relative to the pack mean is regressed on two explanatory variables:

```
r_i(t) = soc_i(t) − mean(soc(t)) = a_i + c_i · (mean_soc(t) − 0.5) + b_i · t
```

* `c_i` absorbs **capacity mismatch**: a smaller cell moves further with each Ah,
  so its relative SOC tracks the pack's average SOC.
* `b_i` is drift with **time**, independent of usage. That is what a leak
  produces: `I_leak,i = −b_i · Q`.

The fit is recursive least squares in information form, with exponential
forgetting (24 h memory). It is solved by a 3×3 Cholesky decomposition per
cell per minute, which is cheap on a Cortex-M4F. The time origin is re-based
daily so single-precision floats stay accurate.

A cell is flagged only if **all** of these hold:

1. `I_leak ≥ threshold` (15 mA advisory, 100 mA warning, 500 mA critical);
2. `z_self = I_leak / se(I_leak) ≥ 6`, where the standard error comes from the
   RLS covariance, inflated by the AR(1) factor (1+ρ)/(1−ρ) because SOC residuals
   are autocorrelated;
3. `z_cross = (I_leak − median) / (1.4826 · MAD) ≥ 6` across all 96 cells. A
   real short is an outlier among its neighbours; estimator errors in hard
   conditions affect every cell;
4. enough history for the claim: 3 h for critical, 6 h for warning, 24 h for
   advisory;
5. the level persists for 10 consecutive samples.

On healthy simulated packs, the largest estimate among 95 healthy cells settles
to about 1–2 mA after a day. True natural self-discharge in the model is
0.5–3 mA.

## Detector 2: rest-period test (faster, for harder shorts)

While the car is parked no charge flows through the pack, so capacity and
resistance mismatch cannot move one cell relative to the others. Each rest
period:

1. wait 30 min for relaxation;
2. convert every rest voltage (corrected for bleed) to SOC through the inverse
   OCV curve, relative to the pack mean;
3. average the first 10 samples into a baseline (one noisy reading must not
   bias the test);
4. afterwards, compute each cell's SOC drop since the baseline and score it
   against the other cells with a robust z-score (median / MAD);
5. alarm if z ≥ 6 **and** the implied leak (drop × Q / rest time) ≥ 100 mA
   after at least 1 h of rest.

## Detector 3: thermal corroboration

Each module has two NTCs. A sensor that runs more than 3 K above its learned
offset to its module mate flags local heating. On its own that is only an
advisory, because it could be a sensor fault. Combined with a warning-level
leak it escalates to **critical**.

## Fused response

| Level | Meaning | BMS action |
|---|---|---|
| 0 | none | none |
| 1 advisory | elevated self-discharge (≥15 mA) | DTC, CAN report; schedule inspection |
| 2 warning | developing short (≥100 mA or rest-test alarm) | charging capped at 80 % SOC, balancing off, DTC |
| 3 critical | large leak, or leak plus local heating | contactors open, DTC with freeze frame |

Findings latch until a service tool sends `VCU_IscReset`. The suspect cell,
estimated leak current and estimated short resistance (V / I_leak) are
broadcast on CAN 0x204.

## Independent hardware net

`rtl/src/vg_dev_cusum.v` runs a simpler voltage-domain CUSUM at rest in
dedicated logic, with its own path to the contactor driver (`fault_n`). It is
deliberately coarse. It exists so that a hard short is still caught if the
microcontroller, its clock or its software has failed: diverse redundancy for
the most severe case. See [HARDWARE.md](HARDWARE.md).

## Design history: what testing changed

These problems were found by the simulation and evaluation tools, not
anticipated in the design:

1. **Balancing looked like leaks.** The first rest test saw bled cells "sag"
   and raised false warnings. Fix: add the known bleed charge back.
2. **Single-sample baselines.** With 0.8 mV sensor noise, one of 96 cells
   always had an unlucky baseline, which the test then accumulated. Fix:
   average 10 samples.
3. **Steep OCV after deep discharge.** At low SOC, normal self-discharge
   differences become visible as voltage. A fixed millivolt threshold raised
   false warnings after long highway days. Fix: work in SOC and score cells
   against each other with robust statistics (this replaced the original
   voltage CUSUM in firmware; a voltage CUSUM survives in the hardware net,
   with a much larger threshold).
4. **Early verdicts.** At 2 h the estimator's healthy-cell noise reached 100 mA.
   Fix: required history scales with severity.

## Limitations

* All numbers come from simulation (see the README). The pack model is
  richer than the firmware's model (2-RC vs 1-RC, per-cell spreads, sensor
  errors), but it is still a model. Real cells add hysteresis, ageing,
  temperature gradients and measurement artefacts that it does not capture.
* For a short that is growing quickly, the leak *estimate* lags the true
  current, because of the 24 h memory. Detection relies on the trend crossing
  thresholds, not on estimating the final current.
* Shorts below about 15 mA (R > ~250 Ω in a 3.7 V cell) are deliberately not
  flagged. They overlap the natural self-discharge spread. The estimator still
  reports them (12.8 mA estimated for a 12.3 mA leak), so fleet analytics
  could track them.
* A short that develops within minutes (e.g. a crash, or nail penetration) is
  outside the scope of leak detection. That is the job of temperature, voltage
  and current hard limits, which VoltGuard keeps.
