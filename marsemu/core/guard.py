"""Runs the CPU with the checks that Unicorn leaves out (see _guard.c).

:class:`Guard` replaces the instruction counter of :mod:`marsemu.core.ucount`
where the C extension was built.  It stops the CPU *before* an instruction that
a Cortex-M4 would refuse; the machine then raises the fault."""
from __future__ import annotations

import ctypes
from typing import Callable

from unicorn import UC_HOOK_CODE, UcError
from unicorn import arm_const as A
from unicorn.unicorn_py3.unicorn import uclib as _uclib

try:
    from ._guard import ON_INSN, PREPARE
except ImportError:                             # no C compiler at install time
    ON_INSN = PREPARE = None

# as in _guard.c
MULTI, SINGLE, DIVIDE, FP, CONTROL, EXCLUSIVE, WATCH = 1, 2, 4, 8, 16, 32, 64
FP_OFF, LAZY, TRAP = 0x100, 0x200, 0x400

NO_LIMIT = (1 << 64) - 1

_Visit = ctypes.CFUNCTYPE(None, ctypes.c_uint32)


class _Region(ctypes.Structure):
    _fields_ = [("base", ctypes.c_uint32), ("size", ctypes.c_uint32), ("host", ctypes.c_void_p)]


class _State(ctypes.Structure):
    _fields_ = [("done", ctypes.c_uint64), ("limit", ctypes.c_uint64),
                ("armed", ctypes.c_uint32), ("hit", ctypes.c_uint32), ("addr", ctypes.c_uint32),
                ("skip", ctypes.c_uint32), ("mem", _Region * 3),
                ("watch", ctypes.c_uint32 * 16), ("watches", ctypes.c_uint32), ("visit", _Visit),
                ("stop", ctypes.c_void_p), ("reg_read", ctypes.c_void_p),
                ("r0", ctypes.c_int32), ("sp", ctypes.c_int32), ("lr", ctypes.c_int32), ("xpsr", ctypes.c_int32),
                ("kind", ctypes.c_uint8 * 0x10000)]


class Guard:
    """Counts instructions, and stops before those that the checks in ``armed`` find.

    ``regions``: (base, size, ctypes buffer) of the memory that code runs from;
    code elsewhere is counted but not checked."""

    ok = True

    def __init__(self, uc, regions):
        self.uc = uc
        self.state = s = _State(limit=NO_LIMIT, skip=1, armed=WATCH)
        for i, (base, size, buf) in enumerate(regions):
            s.mem[i] = _Region(base, size, ctypes.addressof(buf))
        s.stop = ctypes.cast(_uclib.uc_emu_stop, ctypes.c_void_p).value
        s.reg_read = ctypes.cast(_uclib.uc_reg_read, ctypes.c_void_p).value
        s.r0, s.sp, s.lr, s.xpsr = A.UC_ARM_REG_R0, A.UC_ARM_REG_SP, A.UC_ARM_REG_LR, A.UC_ARM_REG_XPSR
        ctypes.CFUNCTYPE(None, ctypes.c_void_p)(PREPARE)(ctypes.addressof(s))
        self._watched: dict = {}
        s.visit = self._visit = _Visit(lambda pc: self._watched[pc]())
        handle = ctypes.c_size_t()
        err = _uclib.uc_hook_add(uc._uch, ctypes.byref(handle), UC_HOOK_CODE, ctypes.c_void_p(ON_INSN),
                                 ctypes.byref(s), ctypes.c_uint64(1), ctypes.c_uint64(0))
        if err:
            raise UcError(err)

    def start(self, pc: int, until: int, count: int) -> None:
        s = self.state
        s.done, s.limit = 0, count
        try:
            self.uc.emu_start(pc, until)
        finally:
            s.limit = NO_LIMIT          # for whoever calls Unicorn's own emu_start

    def value(self) -> int:
        return self.state.done

    def arm(self, checks: int, on: bool = True) -> None:
        if on:
            self.state.armed |= checks
        else:
            self.state.armed &= ~checks

    def armed(self, check: int) -> bool:
        return bool(self.state.armed & check)

    def watch(self, addr: int, fn: Callable[[], None]) -> bool:
        """Call ``fn()`` before each instruction at ``addr`` (in the first region, whose
        code there must be loaded); False if there is no room for it."""
        s = self.state
        r = s.mem[0]
        if s.watches == len(s.watch) or not 0 <= addr - r.base < r.size - 1:
            return False
        s.kind[int.from_bytes(ctypes.string_at(r.host + addr - r.base, 2), "little")] |= WATCH
        self._watched[addr] = fn
        s.watch[s.watches] = addr
        s.watches += 1
        return True
