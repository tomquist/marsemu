"""Runs the CPU with the times and the checks that Unicorn leaves out (see _guard.c).

:class:`Guard` counts the cycles that each instruction takes, and stops the CPU
*before* an instruction that a Cortex-M4 would refuse; the machine then raises
the fault.  Where the C extension was not built, :class:`Average` counts
instructions with :mod:`marsemu.core.ucount` and takes them all for equally long."""
from __future__ import annotations

import ctypes
import logging
from typing import Callable

from unicorn import UC_HOOK_CODE, UcError
from unicorn import arm_const as A
from unicorn.unicorn_py3.unicorn import uclib as _uclib

from .ucount import Counter

try:
    from ._guard import FLUSH, INSN_SIZE, NOTHING, ON_INSN, ON_REFUSED, REGISTERS, STATE_SIZE
except ImportError:                             # no C compiler at install time
    ON_INSN = STATE_SIZE = INSN_SIZE = None

log = logging.getLogger("emu.guard")

# as in _guard.c
MULTI, SINGLE, DIVIDE, FP, CONTROL, EXCLUSIVE, WATCH = 1, 2, 4, 8, 16, 32, 64
FP_OFF, LAZY, TRAP, REFUSED = 0x100, 0x200, 0x400, 0x800
#: what MSR writes, by its SYSm
SPECIAL = {8: A.UC_ARM_REG_MSP, 9: A.UC_ARM_REG_PSP, 16: A.UC_ARM_REG_PRIMASK, 17: A.UC_ARM_REG_BASEPRI,
           18: A.UC_ARM_REG_BASEPRI, 19: A.UC_ARM_REG_FAULTMASK, 20: A.UC_ARM_REG_CONTROL}

NO_LIMIT = (1 << 64) - 1

#: what memory that code runs from costs
FLASH, SYSTEM_BUS, NO_WAIT = 0, 1, 2

_Visit = ctypes.CFUNCTYPE(ctypes.c_int, ctypes.c_uint32)
_Privilege = ctypes.CFUNCTYPE(None)


class _Region(ctypes.Structure):
    _fields_ = [("base", ctypes.c_uint32), ("size", ctypes.c_uint32), ("host", ctypes.c_void_p),
                ("insns", ctypes.c_void_p), ("speed", ctypes.c_uint32)]


class _Cache(ctypes.Structure):
    _fields_ = [(n, ctypes.c_uint32) for n in ("on", "lines", "ways", "shift", "part", "tick")] + [
        ("used", ctypes.c_uint32 * 512), ("tag", ctypes.c_uint32 * 512), ("valid", ctypes.c_uint8 * 512),
        ("where", ctypes.c_uint16 * 0x8000)]


class _State(ctypes.Structure):
    _fields_ = [("now", ctypes.c_uint64), ("limit", ctypes.c_uint64), ("insns", ctypes.c_uint64),
                ("from_", ctypes.c_uint64), ("bus_free", ctypes.c_uint64), ("next", ctypes.c_uint32), ("armed", ctypes.c_uint32),
                ("last", ctypes.c_void_p), ("env", ctypes.c_void_p),
                ("hit", ctypes.c_uint32), ("addr", ctypes.c_uint32), ("skip", ctypes.c_uint32), ("mem", _Region * 4),
                ("watch", ctypes.c_uint32 * 16), ("watches", ctypes.c_uint32),
                ("pc", ctypes.c_uint32), ("saved", ctypes.c_uint32), ("regs", ctypes.c_uint32 * 16),
                ("fp", ctypes.c_uint32 * 34), ("it_at", ctypes.c_uint32), ("it_state", ctypes.c_uint32),
                ("visit", _Visit), ("privilege", _Privilege),
                ("stop", ctypes.c_void_p), ("reg_read", ctypes.c_void_p), ("reg_write", ctypes.c_void_p),
                ("r0", ctypes.c_int32), ("sp", ctypes.c_int32), ("lr", ctypes.c_int32), ("xpsr", ctypes.c_int32),
                ("s0", ctypes.c_int32), ("fpscr", ctypes.c_int32), ("control", ctypes.c_int32),
                ("special", ctypes.c_int32 * 21),
                ("expired", ctypes.c_uint32), ("m0", ctypes.c_uint32), ("fleeting", ctypes.c_uint8 * (INSN_SIZE or 0) * 2),
                ("wait", ctypes.c_uint32), ("unit", ctypes.c_uint32), ("prefetch", ctypes.c_uint32),
                ("ahead", ctypes.c_uint32), ("data_buffer", ctypes.c_uint32), ("data_unit", ctypes.c_uint32),
                ("pre_unit", ctypes.c_uint32), ("pre_ready", ctypes.c_uint64), ("apb", ctypes.c_uint32 * 2),
                ("bridge", ctypes.c_uint32),
                ("fp_free", ctypes.c_uint64), ("fp_insn", ctypes.c_uint64), ("fp_result", ctypes.c_uint32),
                ("lazy", ctypes.c_uint32), ("icache", _Cache), ("dcache", _Cache)]


if STATE_SIZE not in (None, ctypes.sizeof(_State)):     # built from another version of _guard.c
    log.warning("marsemu's C extension _guard does not fit this version: install marsemu again")
    ON_INSN = None


class Guard:
    """Counts cycles, and stops before the instructions that the checks in ``armed`` find.

    ``regions``: (base, size, ctypes buffer, speed) of the memory that code runs from, the flash
    first; code elsewhere is not checked and counts two cycles per instruction."""

    ok = True

    def __init__(self, uc, regions, privilege: Callable[[], None] = lambda: None):
        """``privilege()`` is called before the instruction that gives up the privilege (check CONTROL)."""
        self.uc = uc
        self.state = s = _State(limit=NO_LIMIT, skip=1, armed=WATCH, unit=4, ahead=1, apb=(1, 1), bridge=1, last=NOTHING,
                                fp_result=0xFF)
        #: what _guard.c knows of each instruction in the flash
        self._insns = ctypes.create_string_buffer((regions[0][1] // 2 + 2) * INSN_SIZE)
        for i, region in enumerate(regions):
            self.move(i, *region)
        for c in (s.icache, s.dcache):
            c.lines = c.ways = 1
        s.stop = ctypes.cast(_uclib.uc_emu_stop, ctypes.c_void_p).value
        s.reg_read = ctypes.cast(_uclib.uc_reg_read, ctypes.c_void_p).value
        s.reg_write = ctypes.cast(_uclib.uc_reg_write, ctypes.c_void_p).value
        s.s0, s.fpscr, s.control = A.UC_ARM_REG_S0, A.UC_ARM_REG_FPSCR, A.UC_ARM_REG_CONTROL
        for sysm, r in SPECIAL.items():
            s.special[sysm] = r
        s.r0, s.sp, s.lr, s.xpsr = A.UC_ARM_REG_R0, A.UC_ARM_REG_SP, A.UC_ARM_REG_LR, A.UC_ARM_REG_XPSR
        self._find_registers()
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

    def _find_registers(self) -> None:
        """See ``registers`` in _guard.c; without them the C side asks Unicorn for each."""
        s, uc = self.state, self.uc
        try:
            own = ctypes.cast(_uclib.reg_read_arm, ctypes.c_void_p).value
        except AttributeError:
            return
        words = (ctypes.c_size_t * 0x200).from_address(uc._uch.value)
        slots = [i for i, v in enumerate(words) if v == own]
        if len(slots) != 1:
            return
        env = ctypes.CFUNCTYPE(ctypes.c_void_p, ctypes.c_void_p, ctypes.c_void_p, ctypes.c_void_p, ctypes.c_int)(
            REGISTERS)(uc._uch, ctypes.addressof(words) + slots[0] * ctypes.sizeof(ctypes.c_size_t), s.reg_read, s.r0)
        if not env:
            return
        regs = [*range(s.r0, s.r0 + 13), s.sp, s.lr]
        was = [uc.reg_read(r) for r in regs]
        for k in (0x01010100, 0x20406080):
            for i, r in enumerate(regs):
                uc.reg_write(r, k + 4 * i)
            if list((ctypes.c_uint32 * 15).from_address(env)) != [k + 4 * i for i in range(15)]:
                break
        else:
            s.env = env
        for r, v in zip(regs, was):
            uc.reg_write(r, v)

    def cortex_m0(self, m0: bool) -> None:
        """Whether the instructions take the times of a Cortex-M0 instead of a Cortex-M4."""
        self.state.m0 = m0
        self.state.mem[1].speed = NO_WAIT if m0 else SYSTEM_BUS         # it has one bus
        self.forget()

    def reset(self) -> None:
        """A system reset: nothing is under way any more.  The caches are taken for empty."""
        s = self.state
        s.bus_free = s.fp_free = s.pre_ready = s.pre_unit = s.data_unit = s.lazy = s.it_at = s.it_state = 0
        s.fp_result = 0xFF
        self.flush(True, True)
        self.forget()

    def forget(self) -> None:
        """Anything in the flash may have changed."""
        self._keep_last(0, len(self._insns))
        ctypes.memset(self._insns, 0, len(self._insns))

    def _keep_last(self, first: int, end: int) -> None:
        """What is known about the last instruction, which the next one depends on, outlives its entry."""
        s, base = self.state, ctypes.addressof(self._insns)
        if first <= (s.last or 0) - base < end:
            ctypes.memmove(s.fleeting, s.last, INSN_SIZE)
            s.last = ctypes.addressof(s.fleeting)

    def changed(self, off: int, size: int) -> None:
        """The flash's content changed there: also the time of an instruction that starts before or comes next."""
        # the last halfword that changed may begin a wide instruction: + 2
        first, end = max(0, off // 2 - 1), min((off + size + 1) // 2 + 2, len(self._insns) // INSN_SIZE)
        self._keep_last(first * INSN_SIZE, end * INSN_SIZE)
        ctypes.memset(ctypes.addressof(self._insns) + first * INSN_SIZE, 0, (end - first) * INSN_SIZE)

    def move(self, i: int, base: int, size: int, buf, speed: int = NO_WAIT, offset: int = 0) -> None:
        """Other memory, from ``offset`` of ``buf`` on, takes the place of region ``i``."""
        self.state.mem[i] = _Region(base, size, ctypes.addressof(buf) + offset,
                                    ctypes.addressof(self._insns) if speed == FLASH else None, speed)

    # ------------------------------------------------------------- time
    def flash(self, *, wait: int, prefetch: bool, unit: int, ahead: int = 1, data_buffer: bool = False,
              icache: tuple = (), dcache: tuple = ()) -> None:
        """How the flash is read: ``wait`` states, units of ``unit`` bytes, of which the prefetch reads
        ``ahead`` in advance; ``data_buffer``: the unit last read for data is kept.  A cache: whether it is
        on, its lines, ways and the bytes of a line."""
        s = self.state
        shift = unit.bit_length() - 1
        if s.unit != shift:
            self.forget()
        s.wait, s.prefetch, s.unit, s.ahead, s.data_buffer = wait, prefetch, shift, ahead, data_buffer
        for c, what in ((s.icache, icache), (s.dcache, dcache)):
            if what:
                c.on, c.lines, c.ways, size = what
                c.shift, c.part = size.bit_length() - 1, shift

    def flush(self, icache: bool, dcache: bool) -> None:
        """Empties the caches."""
        ctypes.CFUNCTYPE(None, ctypes.c_void_p, ctypes.c_uint32)(FLUSH)(ctypes.addressof(self.state), icache | dcache << 1)

    def apb(self, div1: int, div2: int, bridge: int = 1) -> None:
        """HCLK over the clocks of APB1 and APB2, and the HCLK cycles that the bridge to a slower one adds (ST's
        AN2548, 5.1.2: one)."""
        self.state.apb = (max(1, div1), max(1, div2))
        self.state.bridge = bridge

    def total(self) -> int:
        """The CPU's cycles since ever, also while it runs."""
        return self.state.now

    @property
    def insns(self) -> int:
        return self.state.insns

    def add(self, cycles: int) -> None:
        """It spent these outside of an instruction."""
        self.state.now += cycles

    def add_emulated(self, pc: int, size: int, cycles: int) -> None:
        """The instruction at ``pc`` was done outside of Unicorn."""
        s = self.state
        s.now += cycles
        s.insns += 1
        s.next, s.last = pc + size, NOTHING

    def jumped(self, pc: int) -> None:
        """The PC was changed; what that took is counted elsewhere."""
        s = self.state
        s.next, s.last = pc & ~1, NOTHING

    @property
    def expired(self) -> bool:
        """Whether the last :meth:`start` ended because the time was up."""
        return bool(self.state.expired)

    def start(self, pc: int, until: int, cycles: int) -> None:
        """Runs the CPU for at least one instruction; the last one can start up to ``cycles`` from now."""
        s = self.state
        s.expired, s.limit, s.from_ = 0, s.now + cycles, s.insns
        try:
            self.uc.emu_start(pc, until)
        finally:
            s.limit = NO_LIMIT          # for whoever calls Unicorn's own emu_start
        if self._raised:
            e, self._raised = self._raised, None
            raise e

    def _visited(self, pc: int) -> int:
        return bool(self._call(self._watched[pc]))

    def _call(self, fn: Callable[[], object]) -> object:
        try:
            return fn()
        except BaseException as e:      # a Ctrl-C too: ctypes would only print it
            self._raised = e
            self.uc.emu_stop()
            return True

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

    def arm(self, checks: int, on: bool = True) -> None:
        if on:
            self.state.armed |= checks
        else:
            self.state.armed &= ~checks

    def armed(self, check: int) -> bool:
        return bool(self.state.armed & check)

    def watch(self, addr: int, fn: Callable[[], object]) -> bool:
        """Call ``fn()`` before each instruction at ``addr`` (in the first region); False if there is no room for it.
        If it returns true, it has stopped the CPU, and the instruction is not done yet."""
        s = self.state
        r = s.mem[0]
        if s.watches == len(s.watch) or not 0 <= addr - r.base < r.size - 1:
            return False
        self._watched[addr] = fn
        s.watch[s.watches] = addr
        s.watches += 1
        self.changed(addr - r.base, 2)
        return True

    def unwatch(self, addr: int) -> None:
        """Undo :meth:`watch`; an address that is not watched is ignored."""
        self._watched.pop(addr, None)
        s = self.state
        s.watches = len(self._watched)
        for i, a in enumerate(self._watched):
            s.watch[i] = a


class Average:
    """Stands in for :class:`Guard` without the C extension: every instruction takes ``cpi`` cycles."""

    EARLY = 128

    def __init__(self, uc, cpi: float):
        self.counter, self.cpi = Counter(uc), cpi
        self.ok = self.counter.ok
        self._cycles = 0                        # outside of instructions
        self._insns = 0                         # up to the last start
        self._limit = 0                         # of the last start; Unicorn's counter ends one higher
        self._count = 0                         # instructions of the last start, if Unicorn's counter was not found
        self.expired = False

    def _done(self) -> int:
        """Instructions of the last start, or the running one."""
        return min(self.counter.value(), self._limit) if self.ok else self._count

    def total(self) -> int:
        return self._cycles + int(self.insns * self.cpi)

    @property
    def insns(self) -> int:
        return self._insns + self._done()

    def _take_over(self) -> None:
        self._insns = self.insns
        self._count = 0
        if self.ok:
            self.counter.clear()

    def add(self, cycles: int) -> None:
        self._cycles += cycles

    def add_emulated(self, pc: int, size: int, cycles: int) -> None:
        self._insns += 1

    def jumped(self, pc: int) -> None:
        pass

    def stopped_early(self) -> None:
        """A peripheral ended the last start before its time.  Without a count of instructions: an estimate."""
        if not self.ok:
            self._count = min(self._count, max(1, int(self.EARLY / self.cpi)))

    def start(self, pc: int, until: int, cycles: int) -> None:
        self._take_over()
        self._limit = count = max(1, int(cycles / self.cpi))
        try:
            self.counter.start(pc, until, count)
        finally:
            self._count = count
            self.expired = self._done() >= count
