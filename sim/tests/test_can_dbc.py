"""The firmware's CAN frames must decode correctly with the published DBC."""
from pathlib import Path

import cantools
import numpy as np
import pytest

from voltguard_sim import Simulation
from voltguard_sim.sil import Firmware

pytestmark = pytest.mark.sil
DBC = cantools.database.load_file(str(Path(__file__).resolve().parents[2] / "can" / "voltguard.dbc"))


def crc8_j1850(data: bytes) -> int:
    crc = 0xFF
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1D) & 0xFF if crc & 0x80 else (crc << 1) & 0xFF
    return crc ^ 0xFF


def e2e_ok(can_id: int, data: bytes) -> bool:
    return crc8_j1850(bytes([can_id & 0xFF, can_id >> 8]) + data[:7]) == data[7]


def test_crc_check_value():
    assert crc8_j1850(b"123456789") == 0x4B


def _frames_after_drive():
    sim = Simulation(seed=5)
    assert sim._bring_up(1, False)        # precharge and close the contactors
    for _ in range(10):                   # 1 s of driving at 150 A
        out = sim._fw_step(0.1, 1, 150.0, cooling=True, charger=False)
    return sim, out, {f.id: bytes(f.data) for f in out.can_tx[:out.n_can_tx]}


def test_status_and_limits_decode():
    sim, out, frames = _frames_after_drive()
    assert set(frames) == {0x200, 0x201, 0x202, 0x203, 0x204}
    st = DBC.decode_message(0x200, frames[0x200], decode_choices=False)
    assert st["BMS_State"] == 3 and st["BMS_ContactorState"] == 4
    assert st["BMS_PackVoltage"] == pytest.approx(sim.pack.pack_voltage, abs=0.06)
    assert st["BMS_SOC"] == pytest.approx(out.soc_pack * 100, abs=0.26)
    lim = DBC.decode_message(0x201, frames[0x201])
    assert lim["BMS_DisCurrentLimit"] == pytest.approx(out.i_dis_limit_a, abs=0.06)
    assert lim["BMS_DisPowerLimit"] == pytest.approx(out.p_dis_limit_w / 1000, abs=0.06)
    cs = DBC.decode_message(0x202, frames[0x202])
    assert cs["BMS_MaxCellVoltage"] == pytest.approx(out.v_cell_max, abs=0.0006)
    assert cs["BMS_MinCellIndex"] == out.v_min_idx
    for cid in (0x200, 0x201, 0x203, 0x204):
        assert e2e_ok(cid, frames[cid]), hex(cid)


def test_vcu_command_built_from_dbc_is_accepted():
    """A frame encoded independently with cantools + Python CRC drives the firmware."""
    fw = Firmware()
    v = np.full(96, 3.7)
    t = np.full(16, 25.0)
    fw.step(0.1, v, t, 0.0, 355.2, 0.0, 0)
    for alive in range(1, 4):
        payload = bytearray(DBC.encode_message(0x100, {"VCU_Request": 1, "VCU_FaultReset": 0, "VCU_IscReset": 0,
                                                        "VCU_Alive": alive, "VCU_CRC": 0}))
        payload[7] = crc8_j1850(bytes([0x00, 0x01]) + bytes(payload[:7]))
        fw.inp.vcu_frame[:] = list(payload)
        fw.inp.vcu_frame_valid = 1
        out = fw.step(0.01, v, t, 0.0, 355.2, 0.0, out_cmd(fw))
    assert out.state == 2   # PRECHARGE: the request was accepted


def out_cmd(fw):
    return fw.out.contactor_cmd


def test_corrupted_vcu_frames_fault_while_driving():
    sim = Simulation(seed=6)
    assert sim._bring_up(1, False)
    for _ in range(5):
        sim.fw.vcu(1, corrupt=True)
        sim.fw.step(0.1, sim.pack.measure_cells(), sim.pack.measure_temps(), 0.0, sim.pack.pack_voltage,
                    sim.link_v, sim.fw.out.contactor_cmd)
    assert sim.fw.out.faults & (1 << 14)        # FAULT_VCU_E2E
    assert sim.fw.out.state == 5
