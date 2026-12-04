"""Physics sanity checks of the plant models (no firmware needed)."""
import numpy as np

from voltguard_sim.pack import IscFault, Pack, ocv
from voltguard_sim.vehicle import VehicleParams, battery_power, synthetic_cycle, wheel_power


def test_coulomb_conservation():
    p = Pack(seed=1, soc0=0.8)
    p.i_sd[:] = 0.0
    soc0 = p.soc.copy()
    for _ in range(3600):
        p.step(50.0, 1.0)
    dsoc = soc0 - p.soc
    np.testing.assert_allclose(dsoc * p.q_as / 3600.0, 50.0, rtol=1e-9)


def test_rested_terminal_voltage_equals_ocv():
    p = Pack(seed=2, soc0=0.5)
    p.step(0.0, 1.0)
    # only the 0.5-3 mA natural self-discharge flows: microvolts of IR drop
    np.testing.assert_allclose(p.v_term, ocv(p.soc), atol=1e-5)


def test_isc_drains_only_the_faulty_cell_and_heats_it():
    f = IscFault(cell=10, t_onset_s=0, r_start_ohm=10.0, r_end_ohm=10.0, progression_s=0)
    p = Pack(seed=3, soc0=0.6, fault=f)
    soc0 = p.soc.copy()
    for _ in range(60):
        p.step(0.0, 60.0)
    drop = soc0 - p.soc
    assert drop[10] > 50 * np.median(drop)
    assert np.argmax(p.temp) == 10
    assert abs(p.i_isc[10] - p.v_term[10] / 10.0) < 1e-3


def test_isc_resistance_progression():
    f = IscFault(cell=0, t_onset_s=100, r_start_ohm=1000, r_end_ohm=0.1, progression_s=1000)
    assert np.isinf(f.resistance(50))
    assert f.resistance(100) == 1000
    assert abs(f.resistance(600) - 10.0) < 1e-6
    assert f.resistance(5000) == 0.1


def test_vehicle_energy_plausible():
    rng = np.random.default_rng(0)
    v = synthetic_cycle(30, "mixed", rng)
    a = np.gradient(v)
    p = VehicleParams()
    e = sum(battery_power(pw, p, 60e3) for pw in wheel_power(v, a, p)) / 3.6e6
    km = v.sum() / 1000
    assert 0.10 < e / km < 0.25     # kWh/km for a mid-size EV
