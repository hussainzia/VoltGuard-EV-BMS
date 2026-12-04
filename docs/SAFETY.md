# Safety concept (ISO 26262-inspired, educational)

> This document follows the structure of an ISO 26262 functional safety
> concept to show how VoltGuard's mechanisms map to hazards. It is **not** a
> certified safety case. The hazard ratings are illustrative and have not been
> reviewed by a safety assessor.

## Item and hazards

**Item:** the high-voltage battery pack and its BMS in a passenger EV.

| ID | Hazard | Situation | S / E / C | ASIL (illustrative) |
|---|---|---|---|---|
| H1 | Battery fire / thermal runaway | Parked, unattended (often in a garage overnight) | S3 / E4 / C3 | D |
| H2 | Thermal runaway while driving | Any driving | S3 / E4 / C2 | C |
| H3 | Unintended loss of propulsion (contactors open) | Highway, overtaking | S2 / E3 / C2 | A |
| H4 | Lithium plating from charging when cold → later internal short | Winter charging | S3 / E2 / C3 | B |

H1 and H3 pull in opposite directions: opening the contactors too eagerly is
itself a hazard. That is why VoltGuard escalates gradually (advisory →
warning → critical) and needs two independent statistical tests to agree.

## Safety goals

| ID | Safety goal | From |
|---|---|---|
| SG1 | Detect a developing internal short and bring the pack to a safe state before thermal runaway | H1, H2 |
| SG2 | Keep cells within voltage, current and temperature limits | H1, H2, H4 |
| SG3 | Avoid unnecessary loss of propulsion | H3 |

## Safety mechanisms

| Mechanism | Where | Covers |
|---|---|---|
| Statistical ISC detector (leak RLS, rest test, thermal) | `isc_detect.c` | SG1: early detection, days ahead |
| Graduated response: charge cap at 80 % on warning, contactors open on critical | `bms.c` | SG1 / SG3 trade-off |
| Threshold protection with debounce | `protection.c` | SG2 |
| No charging below 0 °C | `protection.c`, `power_limits.c` | SG2 / H4 |
| State-of-power limits that the inverter and charger must obey | `power_limits.c` | SG2, SG3 (derate before tripping) |
| Independent hardware monitor (OV/UV, OC, CUSUM) with its own `fault_n` path | `rtl/` | SG1, SG2: diverse redundancy against MCU / software failure |
| Windowed watchdog (hardware) + IWDG (MCU) | `vg_watchdog.v`, `periph.c` | latent MCU faults |
| PEC-15 on every AFE frame; comm-loss fault after 1 s (firmware) / 5 scans (hardware) | `ltc6811.c`, `vg_afe_rx.v` | corrupted measurements |
| Sensor plausibility (open wire, sum of cells vs pack voltage) | `protection.c` | measurement faults masking real faults |
| E2E protection (CRC-8 + alive counter) on safety-relevant CAN frames; VCU timeout | `can_msgs.c` | communication faults |
| Precharge supervision (timeout, too-fast precharge), weld detection | `contactor.c` | contactor faults |
| Balancing switch auto-timeout in the AFE (DCTO) | `ltc6811.c` | hung MCU leaving bleed resistors on |
| Contactor drivers default open (pull-downs); fault handlers spin, so the watchdogs fire | board, `startup.c` | safe state on reset or crash |

## FMEA excerpt

| Failure | Effect without mitigation | Detection | Reaction |
|---|---|---|---|
| Soft internal short (100 Ω – 10 Ω) | Silent self-discharge, then heating | Leak RLS (hours) | Advisory / warning, charge cap |
| Hard internal short (< 2 Ω) | Rapid heating | Rest test, thermal, hardware CUSUM | Critical: contactors open |
| Cell sense wire open | Reads ~0 V; could be read as UV | Plausibility (< 0.5 V) | Sensor fault instead of UV |
| AFE frame corrupted | Wrong voltages | PEC-15 | Frame dropped; comm fault if persistent |
| MCU firmware hangs | No protection | IWDG reset; hardware watchdog expires | `fault_n` opens contactors |
| Contactor welded | Cannot isolate the pack | Aux feedback mismatch | Weld fault, DTC |
| DC-link short | High inrush at close | Precharge timeout | Precharge fault, contactors stay open |
| VCU messages corrupted or stale | Wrong drive/charge requests | E2E CRC / alive / timeout | Fault while active |

## Requirements traceability

| Req | Requirement | Verified by |
|---|---|---|
| R-ISC-1 | Detect a ≥ 30 Ω soft short within 12 h and identify the cell | `sim/tests/test_sil.py::test_soft_short_detected_and_localised`; evaluation table |
| R-ISC-2 | Warn ≥ 12 h before a thermal event for progressive shorts; open contactors before it | `test_progressive_short_opens_contactors_before_thermal_event`; evaluation (30/30) |
| R-ISC-3 | No ISC alarm on healthy packs | `test_healthy_pack_three_days_no_isc_alarm_and_accurate_soc`; evaluation (0 in 140 pack-days) |
| R-ISC-4 | Capacity mismatch must not be reported as a leak | `firmware/tests/test_isc.c::test_capacity_mismatch_is_not_a_leak` |
| R-PROT-1 | Cell OV opens contactors and logs a DTC | `test_bms.c::test_overvoltage_opens_contactors_and_logs_dtc` |
| R-PROT-2 | Open sense wire is a sensor fault, not UV | `test_bms.c::test_open_sense_wire_is_sensor_fault_not_uv` |
| R-COM-1 | VCU timeout / E2E errors while active → fault | `test_bms.c::test_vcu_timeout_while_driving`; `test_can_dbc.py::test_corrupted_vcu_frames_fault_while_driving` |
| R-CON-1 | Precharge timeout, too-fast precharge and weld are detected | `test_can_contactor.c` |
| R-HW-1 | Hardware monitor flags a hard short at rest without the MCU | `rtl` `isc_hard_short` vectors |
| R-HW-2 | Hardware monitor raises no alarm on a healthy resting pack | `rtl` `healthy_rest` vectors |
| R-HW-3 | Corrupted AFE frames are rejected and counted | `rtl` `protection`, `isc_hard_short` vectors |
| R-CAN-1 | Frames match the published DBC | `test_can_dbc.py` |
