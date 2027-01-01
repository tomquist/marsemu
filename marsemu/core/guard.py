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
    from ._guard import ON_INSN, ON_REFUSED, PREPARE
except ImportError:                             # no C compiler at install time
    ON_INSN = ON_REFUSED = PREPARE = None

# as in _guard.c
MULTI, SINGLE, DIVIDE, FP, CONTROL, EXCLUSIVE, WATCH, IT = 1, 2, 4, 8, 16, 32, 64, 128
FP_OFF, LAZY, TRAP, REFUSED = 0x100, 0x200, 0x400, 0x800
#: what MSR writes, by its SYSm
SPECIAL = {8: A.UC_ARM_REG_MSP, 9: A.UC_ARM_REG_PSP, 16: A.UC_ARM_REG_PRIMASK, 17: A.UC_ARM_REG_BASEPRI,
           18: A.UC_ARM_REG_BASEPRI, 19: A.UC_ARM_REG_FAULTMASK, 20: A.UC_ARM_REG_CONTROL}

NO_LIMIT = (1 << 64) - 1

_Visit = ctypes.CFUNCTYPE(None, ctypes.c_uint32)
_Privilege = ctypes.CFUNCTYPE(None)


class _Region(ctypes.Structure):
    _fields_ = [("base", ctypes.c_uint32), ("size", ctypes.c_uint32), ("host", ctypes.c_void_p)]


class _State(ctypes.Structure):
    _fields_ = [("done", ctypes.c_uint64), ("limit", ctypes.c_uint64),
                ("armed", ctypes.c_uint32), ("hit", ctypes.c_uint32), ("addr", ctypes.c_uint32),
                ("skip", ctypes.c_uint32), ("mem", _Region * 3),
                ("watch", ctypes.c_uint32 * 16), ("watches", ctypes.c_uint32),
                ("pc", ctypes.c_uint32), ("saved", ctypes.c_uint32), ("regs", ctypes.c_uint32 * 16),
                ("fp", ctypes.c_uint32 * 34), ("it_at", ctypes.c_uint32), ("it_state", ctypes.c_uint32),
                ("visit", _Visit), ("privilege", _Privilege),
                ("stop", ctypes.c_void_p), ("reg_read", ctypes.c_void_p), ("reg_write", ctypes.c_void_p),
                ("r0", ctypes.c_int32), ("sp", ctypes.c_int32), ("lr", ctypes.c_int32), ("xpsr", ctypes.c_int32),
                ("s0", ctypes.c_int32), ("fpscr", ctypes.c_int32), ("control", ctypes.c_int32),
                ("special", ctypes.c_int32 * 21),
                ("kind", ctypes.c_uint8 * 0x10000)]


class Guard:
    """Counts instructions, and stops before those that the checks in ``armed`` find.

    ``regions``: (base, size, ctypes buffer) of the memory that code runs from;
    code elsewhere is counted but not checked."""

    ok = True

    def __init__(self, uc, regions, privilege: Callable[[], None] = lambda: None):
        """``privilege()`` is called before the instruction that gives up the privilege (check CONTROL)."""
        self.uc = uc
        self.state = s = _State(limit=NO_LIMIT, skip=1, armed=WATCH)
        for i, (base, size, buf) in enumerate(regions):
            self.move(i, base, size, buf)
        s.stop = ctypes.cast(_uclib.uc_emu_stop, ctypes.c_void_p).value
        s.reg_read = ctypes.cast(_uclib.uc_reg_read, ctypes.c_void_p).value
        s.reg_write = ctypes.cast(_uclib.uc_reg_write, ctypes.c_void_p).value
        s.s0, s.fpscr, s.control = A.UC_ARM_REG_S0, A.UC_ARM_REG_FPSCR, A.UC_ARM_REG_CONTROL
        for sysm, r in SPECIAL.items():
            s.special[sysm] = r
        s.r0, s.sp, s.lr, s.xpsr = A.UC_ARM_REG_R0, A.UC_ARM_REG_SP, A.UC_ARM_REG_LR, A.UC_ARM_REG_XPSR
        ctypes.CFUNCTYPE(None, ctypes.c_void_p)(PREPARE)(ctypes.addressof(s))
        self._watched: dict = {}
        self._raised = None
        s.visit = self._visit = _Visit(self._visited)
        s.privilege = self._privilege = _Privilege(lambda: self._call(privilege))
        self._on_refused = ctypes.CFUNCTYPE(None, ctypes.c_void_p, ctypes.c_void_p, ctypes.c_uint32)(ON_REFUSED)
        handle = ctypes.c_size_t()
        err = _uclib.uc_hook_add(uc._uch, ctypes.byref(handle), UC_HOOK_CODE, ctypes.c_void_p(ON_INSN),
                                 ctypes.byref(s), ctypes.c_uint64(1), ctypes.c_uint64(0))
        if err:
            raise UcError(err)

    def move(self, i: int, base: int, size: int, buf) -> None:
        """Other memory takes the place of region ``i``."""
        self.state.mem[i] = _Region(base, size, ctypes.addressof(buf))

    def start(self, pc: int, until: int, count: int) -> None:
        s = self.state
        s.done, s.limit = 0, count
        try:
            self.uc.emu_start(pc, until)
        finally:
            s.limit = NO_LIMIT          # for whoever calls Unicorn's own emu_start
        if self._raised:
            e, self._raised = self._raised, None
            raise e

    def _visited(self, pc: int) -> None:
        self._call(self._watched[pc])

    def _call(self, fn: Callable[[], None]) -> None:
        try:
            fn()
        except BaseException as e:      # a Ctrl-C too: ctypes would only print it
            self._raised = e
            self.uc.emu_stop()

    def refuse(self, pc: int) -> None:
        """From a peripheral: the access of the instruction at ``pc`` is a fault, and stops the CPU."""
        self._on_refused(self.uc._uch, ctypes.addressof(self.state), pc)

    def take_hit(self) -> tuple:
        """The check that stopped the CPU (0: none), the address of its data and that of the instruction.
        The registers are as before the instruction."""
        s = self.state
        hit, s.hit = s.hit, 0
        if s.saved:
            s.saved = 0
            for i, v in enumerate(s.regs):
                self.uc.reg_write(s.r0 + i if i < 13 else (s.sp, s.lr, s.xpsr)[i - 13], v)
            for i, v in enumerate(s.fp):        # CONTROL: an FPU instruction sets FPCA
                self.uc.reg_write(s.s0 + i if i < 32 else (s.fpscr, s.control)[i - 32], v)
            self.uc.reg_write(A.UC_ARM_REG_PC, s.pc | 1)
        return hit, s.addr, s.pc

    def resume_block(self, pc: int, xpsr: int) -> None:
        """The CPU goes on at ``pc``, inside the IT block that ``xpsr`` tells of."""
        self.state.it_at, self.state.it_state = pc & ~1, xpsr >> 8 & 0xFC | xpsr >> 25 & 3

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
        code there must be loaded, or be before :meth:`rewatch`); False if there is no room for it."""
        s = self.state
        r = s.mem[0]
        if s.watches == len(s.watch) or not 0 <= addr - r.base < r.size - 1:
            return False
        self._watched[addr] = fn
        self.rewatch()
        s.watch[s.watches] = addr
        s.watches += 1
        return True

    def unwatch(self, addr: int) -> None:
        """Undo :meth:`watch`; an address that is not watched is ignored."""
        self._watched.pop(addr, None)
        s = self.state
        s.watches = len(self._watched)
        for i, a in enumerate(self._watched):
            s.watch[i] = a

    def rewatch(self) -> None:
        """The code may have changed: find the watched addresses by what is there now."""
        s = self.state
        r = s.mem[0]
        for addr in self._watched:
            s.kind[int.from_bytes(ctypes.string_at(r.host + addr - r.base, 2), "little")] |= WATCH
