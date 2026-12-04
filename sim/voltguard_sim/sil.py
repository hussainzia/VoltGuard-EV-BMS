"""Software-in-the-loop: the real C firmware (libvoltguard_sil.so) driving the
pack and vehicle models.

The ctypes structures mirror firmware/core/include/bms_types.h. Their sizes are
checked against the library at load time, so a layout mismatch fails loudly.
"""

from __future__ import annotations

import ctypes as C
import os
from pathlib import Path

import numpy as np

from .pack import N_CELLS, N_TEMPS

REPO = Path(__file__).resolve().parents[2]
DEFAULT_LIB = REPO / "firmware" / "build" / "libvoltguard_sil.so"
BAL_WORDS = (N_CELLS + 31) // 32

# Enumerations (bms_types.h)
STATE_NAMES = ["INIT", "STANDBY", "PRECHARGE", "DRIVE", "CHARGE", "FAULT"]
REQ_NONE, REQ_DRIVE, REQ_CHARGE = 0, 1, 2
CONT_NEG, CONT_POS, CONT_PRE = 1, 2, 4
FAULT_BITS = ["CELL_OV", "CELL_UV", "OT_DISCHARGE", "OT_CHARGE", "UT_CHARGE", "UT_DISCHARGE", "OC_DISCHARGE",
              "OC_CHARGE", "CELL_SENSOR", "TEMP_SENSOR", "PACK_V_PLAUS", "PRECHARGE", "CONTACTOR_WELD",
              "VCU_TIMEOUT", "VCU_E2E", "AFE_COMM", "ISC_CRITICAL", "HW_MONITOR"]
WARN_BITS = ["CELL_OV", "CELL_UV", "OT", "IMBALANCE", "ISC_ADVISORY", "ISC_WARNING", "LOW_SOC"]
WARN_CELL_UV, WARN_OT, WARN_IMBALANCE = 1 << 1, 1 << 2, 1 << 3
FAULT_CONVENTIONAL = sum(1 << i for i in range(0, 8))   # OV/UV/OT/UT/OC faults


class CanFrame(C.Structure):
    _fields_ = [("id", C.c_uint32), ("dlc", C.c_uint8), ("data", C.c_uint8 * 8)]


class BmsInputs(C.Structure):
    _fields_ = [
        ("dt_s", C.c_float),
        ("cell_v", C.c_float * N_CELLS),
        ("temp_c", C.c_float * N_TEMPS),
        ("pack_current_a", C.c_float),
        ("pack_voltage_v", C.c_float),
        ("link_voltage_v", C.c_float),
        ("afe_ok", C.c_uint8),
        ("charger_connected", C.c_uint8),
        ("contactor_fb", C.c_uint8),
        ("hw_monitor_alarm", C.c_uint8),
        ("vcu_frame_valid", C.c_uint8),
        ("vcu_frame", C.c_uint8 * 8),
    ]


class BmsOutputs(C.Structure):
    _fields_ = [
        ("state", C.c_uint8),
        ("contactor_state", C.c_uint8),
        ("contactor_cmd", C.c_uint8),
        ("isc_risk", C.c_uint8),
        ("faults", C.c_uint32),
        ("warnings", C.c_uint32),
        ("balance_mask", C.c_uint32 * BAL_WORDS),
        ("soc_pack", C.c_float),
        ("soc_cell", C.c_float * N_CELLS),
        ("soc_min", C.c_float),
        ("soc_max", C.c_float),
        ("i_dis_limit_a", C.c_float),
        ("i_chg_limit_a", C.c_float),
        ("p_dis_limit_w", C.c_float),
        ("p_chg_limit_w", C.c_float),
        ("v_cell_min", C.c_float),
        ("v_cell_max", C.c_float),
        ("v_min_idx", C.c_uint16),
        ("v_max_idx", C.c_uint16),
        ("t_max_c", C.c_float),
        ("t_min_c", C.c_float),
        ("isc_cell", C.c_int16),
        ("isc_leak_a", C.c_float),
        ("isc_leak_z", C.c_float),
        ("isc_r_ohm", C.c_float),
        ("isc_leak_cell", C.c_float * N_CELLS),
        ("isc_rest_z_max", C.c_float),
        ("isc_detector", C.c_uint8),
        ("n_dtc", C.c_uint8),
        ("n_can_tx", C.c_uint8),
        ("can_tx", CanFrame * 6),
    ]


class VcuCommand(C.Structure):
    _fields_ = [("request", C.c_uint8), ("fault_reset", C.c_uint8), ("isc_reset", C.c_uint8),
                ("alive", C.c_uint8), ("crc", C.c_uint8)]


_LIB = None


def load_library(path: str | os.PathLike | None = None) -> C.CDLL:
    global _LIB
    if _LIB is not None and path is None:
        return _LIB
    lib = C.CDLL(str(path or os.environ.get("VOLTGUARD_LIB", DEFAULT_LIB)))
    for fn in ("bms_context_size", "bms_abi_version", "bms_inputs_size", "bms_outputs_size"):
        getattr(lib, fn).restype = C.c_uint32
    lib.bms_init.argtypes = [C.c_void_p]
    lib.bms_step.argtypes = [C.c_void_p, C.POINTER(BmsInputs), C.POINTER(BmsOutputs)]
    lib.bms_dtc_count.argtypes = [C.c_void_p]
    lib.bms_dtc_count.restype = C.c_uint32
    lib.bms_dtc_code.argtypes = [C.c_void_p, C.c_uint32]
    lib.bms_dtc_code.restype = C.c_uint32
    lib.vcu_command_pack.argtypes = [C.POINTER(VcuCommand), C.POINTER(C.c_uint8 * 8)]
    lib.crc8_sae_j1850.argtypes = [C.POINTER(C.c_uint8), C.c_uint32]
    lib.crc8_sae_j1850.restype = C.c_uint8
    if lib.bms_inputs_size() != C.sizeof(BmsInputs) or lib.bms_outputs_size() != C.sizeof(BmsOutputs):
        raise RuntimeError(f"ABI mismatch: C inputs/outputs {lib.bms_inputs_size()}/{lib.bms_outputs_size()} "
                           f"vs Python {C.sizeof(BmsInputs)}/{C.sizeof(BmsOutputs)}")
    if path is None:
        _LIB = lib
    return lib


class Firmware:
    """One BMS instance running inside the shared library."""

    def __init__(self, lib: C.CDLL | None = None):
        self.lib = lib or load_library()
        self.ctx = C.create_string_buffer(self.lib.bms_context_size())
        self.lib.bms_init(self.ctx)
        self.inp = BmsInputs()
        self.out = BmsOutputs()
        self._alive = 0
        self.inp.afe_ok = 1

    def vcu(self, request: int, fault_reset: bool = False, isc_reset: bool = False, corrupt: bool = False):
        cmd = VcuCommand(request, int(fault_reset), int(isc_reset), self._alive & 0xF, 0)
        self._alive = (self._alive + 1) & 0xF
        buf = (C.c_uint8 * 8)()
        self.lib.vcu_command_pack(C.byref(cmd), C.byref(buf))
        if corrupt:
            buf[0] ^= 0x01
        self.inp.vcu_frame[:] = list(buf)
        self.inp.vcu_frame_valid = 1

    def step(self, dt: float, cell_v: np.ndarray, temps: np.ndarray, current: float, pack_v: float,
             link_v: float, contactor_fb: int, charger: bool = False) -> BmsOutputs:
        i = self.inp
        i.dt_s = dt
        i.cell_v[:] = cell_v.astype(np.float32).tolist()
        i.temp_c[:] = temps.astype(np.float32).tolist()
        i.pack_current_a = current
        i.pack_voltage_v = pack_v
        i.link_voltage_v = link_v
        i.contactor_fb = contactor_fb
        i.charger_connected = int(charger)
        self.lib.bms_step(self.ctx, C.byref(i), C.byref(self.out))
        i.vcu_frame_valid = 0
        return self.out

    def balance_mask(self) -> np.ndarray:
        words = np.array(self.out.balance_mask[:], dtype=np.uint32)
        bits = ((words[:, None] >> np.arange(32, dtype=np.uint32)) & 1).astype(bool).reshape(-1)
        return bits[:N_CELLS]

    def dtcs(self) -> list[int]:
        return [self.lib.bms_dtc_code(self.ctx, k) for k in range(self.lib.bms_dtc_count(self.ctx))]
