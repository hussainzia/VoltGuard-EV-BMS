"""Closed-loop software-in-the-loop checks with the compiled firmware."""
import numpy as np
import pytest

from voltguard_sim import IscFault, Simulation

pytestmark = pytest.mark.sil


def test_healthy_pack_three_days_no_isc_alarm_and_accurate_soc():
    r = Simulation(seed=21).run(days=3)
    assert r.max_isc_level == 0
    assert r.soc_rmse < 0.02
    assert r.missed_drive_s == 0
    assert r.driven_km > 50


def test_soft_short_detected_and_localised():
    f = IscFault(cell=33, t_onset_s=86400, r_start_ohm=30, r_end_ohm=30, progression_s=0)
    r = Simulation(seed=22, fault=f).run(days=3.5)
    assert r.max_isc_level >= 2
    assert r.suspect_at_level[1] == 33
    assert (r.t_isc_level[1] - f.t_onset_s) < 12 * 3600
    # the 24 h-memory estimator needs about a day after onset to converge
    assert r.final_leak_faulty_cell_a == pytest.approx(3.7 / 30, rel=0.3)


def test_progressive_short_opens_contactors_before_thermal_event():
    f = IscFault(cell=70, t_onset_s=6 * 3600, r_start_ohm=500, r_end_ohm=0.05, progression_s=2 * 86400)
    r = Simulation(seed=23, fault=f).run(days=4)
    assert r.t_isc_level.get(3) is not None
    assert r.t_thermal_event is not None
    assert r.t_isc_level[2] < r.t_thermal_event - 12 * 3600
    assert r.t_contactors_opened_by_isc < r.t_thermal_event


def test_precharge_and_drive_states():
    sim = Simulation(seed=24)
    assert sim._bring_up(1, False)
    assert sim.fw.out.state == 3 and sim.fw.out.contactor_cmd == 0b011
    sim.drive(np.full(120, 15.0))
    assert sim.res.driven_km > 1.5
