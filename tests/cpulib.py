# SPDX-License-Identifier: MIT
# Copyright (c) the ap30emu contributors
"""ctypes wrapper around build/libcputest.so ($AP30EMU_CPUTEST for another build): one Cortex-M3 core on 128 KiB of
RAM at address 0."""
import ctypes
import os

_LIB = os.environ.get("AP30EMU_CPUTEST") or os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "build",
                                                          "libcputest.so")


class Core:
    def __init__(self):
        self.lib = ctypes.CDLL(_LIB)
        L = self.lib
        L.ct_new.restype = ctypes.c_void_p
        for name, args, res in [
            ("ct_free", [ctypes.c_void_p], None),
            ("ct_write", [ctypes.c_void_p, ctypes.c_uint32, ctypes.c_char_p, ctypes.c_uint32], None),
            ("ct_read", [ctypes.c_void_p, ctypes.c_uint32, ctypes.c_char_p, ctypes.c_uint32], None),
            ("ct_set_reg", [ctypes.c_void_p, ctypes.c_uint, ctypes.c_uint32], None),
            ("ct_get_reg", [ctypes.c_void_p, ctypes.c_uint], ctypes.c_uint32),
            ("ct_set_apsr", [ctypes.c_void_p, ctypes.c_uint32], None),
            ("ct_get_apsr", [ctypes.c_void_p], ctypes.c_uint32),
            ("ct_set_itstate", [ctypes.c_void_p, ctypes.c_uint32], None),
            ("ct_get_itstate", [ctypes.c_void_p], ctypes.c_uint32),
            ("ct_get_ipsr", [ctypes.c_void_p], ctypes.c_uint32),
            ("ct_get_cfsr", [ctypes.c_void_p], ctypes.c_uint32),
            ("ct_set_vtor", [ctypes.c_void_p, ctypes.c_uint32], None),
            ("ct_step", [ctypes.c_void_p], ctypes.c_int),
            ("ct_run_seq", [ctypes.c_void_p, ctypes.c_uint64], ctypes.c_uint64),
            ("ct_set_jit", [ctypes.c_void_p, ctypes.c_int], None),
            ("ct_set_wait", [ctypes.c_void_p, ctypes.c_uint], None),
            ("ct_jit_blocks", [], ctypes.c_int64),
            ("ct_cycles", [ctypes.c_void_p], ctypes.c_uint64),
        ]:
            f = getattr(L, name)
            f.argtypes = args
            f.restype = res
        self.h = L.ct_new()

    def close(self):
        if self.h:
            self.lib.ct_free(self.h)
            self.h = None

    __del__ = close                              # the JIT serves a limited number of RAMs at a time

    def write(self, addr, data):
        self.lib.ct_write(self.h, addr, bytes(data), len(data))

    def read(self, addr, n):
        buf = ctypes.create_string_buffer(n)
        self.lib.ct_read(self.h, addr, buf, n)
        return buf.raw

    def reg(self, i, v=None):
        if v is None:
            return self.lib.ct_get_reg(self.h, i)
        self.lib.ct_set_reg(self.h, i, v & 0xFFFFFFFF)

    def apsr(self, v=None):
        if v is None:
            return self.lib.ct_get_apsr(self.h)
        self.lib.ct_set_apsr(self.h, v)

    def itstate(self, v=None):
        if v is None:
            return self.lib.ct_get_itstate(self.h)
        self.lib.ct_set_itstate(self.h, v)

    def ipsr(self):
        return self.lib.ct_get_ipsr(self.h)

    def cfsr(self):
        return self.lib.ct_get_cfsr(self.h)

    def vtor(self, v):
        self.lib.ct_set_vtor(self.h, v)

    def step(self):
        return self.lib.ct_step(self.h)

    def cycles(self):
        return self.lib.ct_cycles(self.h)

    def jit(self, on):
        self.lib.ct_set_jit(self.h, 1 if on else 0)

    def jit_blocks(self):
        return self.lib.ct_jit_blocks()

    def wait(self, states):
        self.lib.ct_set_wait(self.h, states)

    def run_seq(self, n):
        return self.lib.ct_run_seq(self.h, n)


def _bind_extra(core):
    L = core.lib
    for name, args, res in [
        ("ct_boot", [ctypes.c_void_p, ctypes.c_uint32], ctypes.c_uint32),
        ("ct_run", [ctypes.c_void_p, ctypes.c_uint64], ctypes.c_uint64),
        ("ct_state", [ctypes.c_void_p], ctypes.c_int),
        ("ct_cycles", [ctypes.c_void_p], ctypes.c_uint64),
        ("ct_insns", [ctypes.c_void_p], ctypes.c_uint64),
        ("ct_get_xreg", [ctypes.c_void_p, ctypes.c_uint], ctypes.c_uint32),
        ("ct_irq", [ctypes.c_void_p, ctypes.c_uint, ctypes.c_int], None),
    ]:
        f = getattr(L, name)
        f.argtypes = args
        f.restype = res


STATES = ["run", "sleep", "held", "lockup", "stall"]


class Machine(Core):
    """A core running whole programs from a vector table at address 0."""

    def __init__(self):
        super().__init__()
        _bind_extra(self)

    def boot(self, image, vtor=0):
        self.write(vtor, image)
        return self.lib.ct_boot(self.h, vtor)

    def run(self, max_steps=100000):
        n = self.lib.ct_run(self.h, max_steps)
        return n, STATES[self.lib.ct_state(self.h)]

    def xreg(self, name):
        return self.lib.ct_get_xreg(self.h, ["msp", "psp", "control", "primask", "basepri", "hfsr"].index(name))

    def irq(self, line, level=True):
        self.lib.ct_irq(self.h, line, 1 if level else 0)
