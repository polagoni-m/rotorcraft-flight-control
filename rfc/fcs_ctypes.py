"""ctypes binding to the C flight control software (build/libfcs.so)."""
from __future__ import annotations

import ctypes as ct
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
LIB = ROOT / "build" / "libfcs.so"

NL = 3

ENG = {0: "OFF", 1: "BIT", 2: "STANDBY", 3: "ENGAGED", 4: "DISENGAGED"}
MODE = {0: "DIRECT", 1: "SAS", 2: "ACAH", 3: "HOVER", 4: "VEL"}
MODE_ID = {v: k for k, v in MODE.items()}
AXIS = {0: "HOLD", 1: "OVERRIDE", 2: "CAPTURE"}
WARN = {
    0x0001: "AHRS_LANE_ISO", 0x0002: "ADC_LANE_ISO", 0x0004: "AHRS_FAIL", 0x0008: "ADC_FAIL",
    0x0010: "NAV_INVALID", 0x0020: "DOWNMODE", 0x0040: "BIT_FAIL", 0x0080: "AUTO_DISENGAGE",
    0x0100: "SATURATION", 0x0200: "DUPLEX_MISCMP",
}


class FcsIn(ct.Structure):
    _fields_ = [
        ("gyro", (ct.c_float * 3) * NL),
        ("att", (ct.c_float * 3) * NL),
        ("ahrs_valid", ct.c_uint8 * NL),
        ("ias", ct.c_float * NL),
        ("alt", ct.c_float * NL),
        ("hdot", ct.c_float * NL),
        ("adc_valid", ct.c_uint8 * NL),
        ("vel_n", ct.c_float), ("vel_e", ct.c_float),
        ("pos_n", ct.c_float), ("pos_e", ct.c_float),
        ("nav_valid", ct.c_uint8),
        ("stick", ct.c_float * 4),
        ("engage_req", ct.c_uint8), ("disengage_req", ct.c_uint8),
        ("reset_req", ct.c_uint8), ("bit_ok", ct.c_uint8), ("mode_req", ct.c_uint8),
    ]


class FcsOut(ct.Structure):
    _fields_ = [
        ("act_cmd", ct.c_float * 4),
        ("voted_rate", ct.c_float * 3),
        ("voted_att", ct.c_float * 3),
        ("voted_ias", ct.c_float), ("voted_alt", ct.c_float), ("voted_hdot", ct.c_float),
        ("att_cmd", ct.c_float * 3),
        ("sched", ct.c_float),
        ("warn", ct.c_uint16),
        ("eng_state", ct.c_uint8), ("mode", ct.c_uint8),
        ("ahrs_lanes", ct.c_uint8), ("adc_lanes", ct.c_uint8),
        ("ahrs_mask", ct.c_uint8), ("adc_mask", ct.c_uint8),
        ("axis_state", ct.c_uint8 * 4),
    ]


def load(path: Path = LIB) -> ct.CDLL:
    lib = ct.CDLL(str(path))
    lib.fcs_sizeof_state.restype = ct.c_uint32
    lib.fcs_sizeof_in.restype = ct.c_uint32
    lib.fcs_sizeof_out.restype = ct.c_uint32
    lib.fcs_init.argtypes = [ct.c_void_p]
    lib.fcs_step.argtypes = [ct.c_void_p, ct.POINTER(FcsIn), ct.POINTER(FcsOut)]
    if lib.fcs_sizeof_in() != ct.sizeof(FcsIn) or lib.fcs_sizeof_out() != ct.sizeof(FcsOut):
        raise RuntimeError("fcs_in_t / fcs_out_t layout mismatch between C and Python")
    return lib


class FCS:
    """One FCS instance (caller-owned state buffer, as in the C API)."""

    def __init__(self, lib: ct.CDLL | None = None):
        self.lib = lib or load()
        self.state = ct.create_string_buffer(self.lib.fcs_sizeof_state())
        self.inp = FcsIn()
        self.out = FcsOut()
        self.lib.fcs_init(self.state)

    def step(self) -> FcsOut:
        self.lib.fcs_step(self.state, ct.byref(self.inp), ct.byref(self.out))
        return self.out


def warn_names(w: int) -> list[str]:
    return [n for b, n in WARN.items() if w & b]
