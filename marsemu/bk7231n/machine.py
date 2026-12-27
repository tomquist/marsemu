"""An ARM968E-S (ARMv5TE) microcontroller: CPU, exceptions, run loop.

The counterpart of :class:`marsemu.core.machine.Machine` for the BK7231N in the
FC41D module.  Unicorn runs the instructions (its ARM946 model: same
architecture version, no MMU); this class adds what a bare core does on an
interrupt: bank the mode registers and branch to the vector.  Peripherals sit
on the same :class:`~marsemu.core.bus.Bus` and :class:`~marsemu.core.clock.Clock`
as the Cortex-M machines'.
"""
from __future__ import annotations

import ctypes
import logging
import struct
from typing import Callable, List, Optional

from unicorn import (UC_ARCH_ARM, UC_HOOK_BLOCK, UC_HOOK_CODE, UC_HOOK_INTR, UC_HOOK_MEM_INVALID,
                     UC_MEM_FETCH_PROT, UC_MEM_FETCH_UNMAPPED, UC_MEM_WRITE_PROT, UC_MODE_ARM, UC_PROT_ALL,
                     UC_PROT_EXEC, UC_PROT_READ, Uc, UcError)
from unicorn import arm_const as A
from unicorn.unicorn_py3.unicorn import uclib as _uclib

from ..core.bus import Bus
from ..core.clock import Clock
from ..core.ucount import Counter

try:
    from ._blocks import ON_BLOCK
except ImportError:                             # no C compiler at install time
    ON_BLOCK = None

log = logging.getLogger("fc41d.cpu")

MODE_FIQ, MODE_IRQ, MODE_SVC, MODE_ABT, MODE_UND = 0x11, 0x12, 0x13, 0x17, 0x1B
CPSR_T, CPSR_F, CPSR_I = 0x20, 0x40, 0x80
VEC_UNDEF, VEC_SWI, VEC_PABT, VEC_DABT, VEC_IRQ, VEC_FIQ = 0x04, 0x08, 0x0C, 0x10, 0x18, 0x1C
EXCP_UDEF, EXCP_SWI = 1, 2
PC, CPSR = A.UC_ARM_REG_PC, A.UC_ARM_REG_CPSR


class _Budget(ctypes.Structure):
    _fields_ = [("done", ctypes.c_uint64), ("limit", ctypes.c_uint64), ("stop", ctypes.c_void_p),
                ("reg_read", ctypes.c_void_p), ("cpsr", ctypes.c_int32), ("masked", ctypes.c_uint32)]


class BlockCounter:
    """What ran and when to stop, kept by a C callback for every basic block.
    Stops fall between blocks; a word of Thumb code counts like one ARM instruction."""

    def __init__(self, uc):
        self.budget = b = _Budget(0, 0, ctypes.cast(_uclib.uc_emu_stop, ctypes.c_void_p).value,
                                  ctypes.cast(_uclib.uc_reg_read, ctypes.c_void_p).value, CPSR, 0)
        handle = ctypes.c_size_t()
        err = _uclib.uc_hook_add(uc._uch, ctypes.byref(handle), UC_HOOK_BLOCK, ctypes.c_void_p(ON_BLOCK),
                                 ctypes.byref(b), ctypes.c_uint64(1), ctypes.c_uint64(0))
        if err:
            raise UcError(err)
        self.uc = uc

    def start(self, pc: int, n: int, masked: int) -> None:
        """Run ``n`` instructions, or until one of the CPSR bits ``masked`` is clear."""
        self.budget.done, self.budget.limit, self.budget.masked = 0, n, masked
        self.uc.emu_start(pc, 0xFFFFFFF0)

    def value(self) -> int:
        return self.budget.done

    def limit(self, n: int) -> None:
        if n < self.budget.limit:
            self.budget.limit = n


class InstructionCounter:
    """The same with Unicorn's own count, which stops at every instruction and takes twice the time."""
    #: instructions between two looks at the CPSR while an interrupt is pending but masked
    MASKED_SLICE = 8

    def __init__(self, uc):
        self.counter = Counter(uc)
        if not self.counter.ok:
            raise RuntimeError("the FC41D emulation needs unicorn's instruction counter, which was not found "
                               "in this unicorn build (supported: 2.0.1 to 2.1.x)")
        # the requested count sits right after the executed count or right before it
        at = ctypes.addressof(self.counter._v)
        uc.mem_map(0, 0x1000)
        uc.mem_write(0, struct.pack("<I", 0xEAFFFFFE))   # b .
        uc.emu_start(0, 4, count=7919)
        found = [v for v in (ctypes.c_uint64.from_address(at + d) for d in (-8, 8)) if v.value == 7919]
        uc.mem_unmap(0, 0x1000)
        if not found:
            raise RuntimeError("unicorn's instruction limit was not found")
        self._limit = found[-1]
        self.uc = uc

    def start(self, pc: int, n: int, masked: int) -> None:
        self.uc.emu_start(pc, 0xFFFFFFF0, count=max(2, min(n, self.MASKED_SLICE) if masked else n))

    def value(self) -> int:
        return self.counter.value() or 0

    def limit(self, n: int) -> None:
        if n < self._limit.value:
            self._limit.value = n


class Arm9Machine:
    #: the bus asks; strict mode (core.strict) knows the N32G45x only
    strict = False

    def __init__(self, *, hz: int, flash_size: int, ram: List[tuple], windows: List[tuple], cpi: float = 2,
                 slice_cycles: int = 60_000):
        self.uc = uc = Uc(UC_ARCH_ARM, UC_MODE_ARM)
        uc.ctl_set_cpu_model(A.UC_CPU_ARM_946)
        self._uch = uc._uch
        self._u32 = ctypes.c_uint32()
        self._u32p = ctypes.byref(self._u32)
        self.clock = Clock(hz)
        self.cpi = cpi
        self.slice_cycles = slice_cycles
        self.counter = BlockCounter(uc) if ON_BLOCK else InstructionCounter(uc)

        self.flash_size = flash_size
        self.flash = ctypes.create_string_buffer(b"\xff" * flash_size, flash_size)
        #: what the CPU sees at 0 (the flash controller strips the CRC bytes, so
        #: this is not the raw flash; see soc.FlashController)
        self.code = ctypes.create_string_buffer(b"\xff" * flash_size, flash_size)
        uc.mem_map_ptr(0, flash_size, UC_PROT_READ | UC_PROT_EXEC, ctypes.addressof(self.code))
        for base, size in ram:
            uc.mem_map(base, size)
        self.ram = ram
        self.bus = Bus(self)
        for base, size in windows:
            self.bus.map_window(base, size)

        #: set by the interrupt controller: levels of the two CPU inputs
        self.irq_line = False
        self.fiq_line = False
        self.exc_count = 0
        self.irq_entries = 0
        self.fiq_entries = 0
        self.sleeping = False
        self.idle_sleeps = 0
        self.running = False
        self._idle_stop = False
        self._poll_stop = False
        self._stop = False
        self._reset_req: Optional[str] = None
        self.stop_reason: Optional[str] = None
        self.fault: Optional[str] = None
        self.last_reset: Optional[str] = None
        self.reset_count = 0
        self.reset_hooks: List[Callable[[], None]] = []
        self.insns = 0
        self._slice_start = 0
        self._undo: Optional[bytes] = None
        self._idle_hook = None
        self._holes: List[int] = []
        self.entry = 0x10000
        self.clock.on_earlier = self._on_earlier

        uc.hook_add(UC_HOOK_INTR, self._on_intr)
        uc.hook_add(UC_HOOK_MEM_INVALID, self._on_invalid)

    # ------------------------------------------------------------- registers
    def rr(self, regid: int) -> int:
        _uclib.uc_reg_read(self._uch, regid, self._u32p)
        return self._u32.value

    def rw(self, regid: int, value: int) -> None:
        self._u32.value = value & 0xFFFFFFFF
        _uclib.uc_reg_write(self._uch, regid, self._u32p)

    @property
    def pc(self) -> int:
        return self.rr(PC)

    def reg(self, name: str) -> int:
        return self.rr(getattr(A, "UC_ARM_REG_" + name.upper()))

    def set_reg(self, name: str, value: int) -> None:
        self.rw(getattr(A, "UC_ARM_REG_" + name.upper()), value)

    # ---------------------------------------------------------------- memory
    def read(self, addr: int, n: int) -> bytes:
        return bytes(self.uc.mem_read(addr, n))

    def write(self, addr: int, data: bytes) -> None:
        self.uc.mem_write(addr, bytes(data))

    def r32(self, addr: int) -> int:
        return int.from_bytes(self.uc.mem_read(addr, 4), "little")

    def w32(self, addr: int, v: int) -> None:
        self.uc.mem_write(addr, (v & 0xFFFFFFFF).to_bytes(4, "little"))

    def cstr(self, addr: int, maxlen: int = 256) -> str:
        return self.read(addr, maxlen).split(b"\0")[0].decode("latin1")

    # --------------------------------------------------------------- control
    @property
    def now(self) -> int:
        """Cycles, including the part of the running slice already executed."""
        if self.running:
            return self.clock.cycles + int(self.counter.value() * self.cpi)
        return self.clock.cycles

    @property
    def seconds(self) -> float:
        return self.now / self.clock.hz

    def attention(self) -> None:
        """Something needs the run loop (an interrupt line rose, an event is due
        earlier): end the slice at the next instruction boundary."""
        if self.running:
            self.counter.limit(0)
        self.sleeping = False

    def _on_earlier(self, when: int) -> None:
        if self.running:
            left = max(1, int((when - self.now) / self.cpi))
            self.counter.limit(self.counter.value() + left)

    def stop(self, reason: str = "stopped") -> None:
        self.stop_reason = reason
        self._stop = True
        self.attention()

    def request_reset(self, why: str) -> None:
        self._reset_req = why
        self.attention()

    def sleep(self) -> None:
        """The core waits for an interrupt (wait mode)."""
        self._idle_stop = True
        if self.running:
            self.counter.limit(0)

    def poll(self) -> None:
        """The running code read "not ready yet" from a status that only a timed
        event changes: go straight to that event instead of polling until then."""
        self._poll_stop = True
        if self.running:
            self.counter.limit(0)

    def add_code_hook(self, addr: int, fn: Callable[["Arm9Machine"], None], end: Optional[int] = None):
        addr &= ~1
        h = self.uc.hook_add(UC_HOOK_CODE, lambda uc, a, s, ud: fn(self), begin=addr, end=end or addr)
        self.uc.ctl_flush_tb()
        return h

    def set_idle_loop(self, addr: Optional[int]) -> None:
        """Treat a whole pass of the loop at ``addr`` (instead of an earlier one)
        without an exception like a wait for interrupt."""
        if self._idle_hook is not None:
            self.uc.hook_del(self._idle_hook)
            self._idle_hook = None
        self.uc.ctl_flush_tb()
        if addr is None:
            return
        mark = [-1]

        def hit(m):
            if mark[0] == m.exc_count and not m.irq_line and not m.fiq_line:
                m.sleep()
            else:
                mark[0] = m.exc_count
        self._idle_hook = self.add_code_hook(addr, hit)

    # ------------------------------------------------------------ exceptions
    def reset(self) -> None:
        self.reset_count += 1
        for p in self.bus.peripherals.values():
            p.reset()
        self.irq_line = self.fiq_line = False
        self.rw(CPSR, CPSR_I | CPSR_F | MODE_SVC)
        for r in range(13):
            self.rw(A.UC_ARM_REG_R0 + r, 0)
        self.rw(A.UC_ARM_REG_LR, 0)
        self.rw(PC, self.entry)
        self.sleeping = False
        for h in self.reset_hooks:
            h()

    def _exception(self, mode: int, vector: int, lr: int, mask: int) -> None:
        cpsr = self.rr(CPSR)
        self.exc_count += 1
        self.rw(CPSR, (cpsr & ~(0x1F | CPSR_T)) | mode | mask)
        self.rw(A.UC_ARM_REG_SPSR, cpsr)
        self.rw(A.UC_ARM_REG_LR, lr)
        self.rw(PC, vector)
        self.sleeping = False

    def _take_interrupts(self) -> bool:
        if not (self.fiq_line or self.irq_line):
            return False
        cpsr = self.rr(CPSR)
        if self.fiq_line and not cpsr & CPSR_F:
            self.fiq_entries += 1
            self._exception(MODE_FIQ, VEC_FIQ, self.pc + 4, CPSR_I | CPSR_F)
            return True
        if self.irq_line and not cpsr & CPSR_I:
            self.irq_entries += 1
            self._exception(MODE_IRQ, VEC_IRQ, self.pc + 4, CPSR_I)
            return True
        return False

    def _on_intr(self, uc, intno, _ud):
        if intno == EXCP_SWI:
            self._exception(MODE_SVC, VEC_SWI, self.pc, CPSR_I)
        else:
            pc = self.pc
            self.fault = f"CPU exception {intno} at pc=0x{pc:08x} lr=0x{self.reg('LR'):08x}"
            log.error("%s", self.fault)
            if intno == EXCP_UDEF:
                self._exception(MODE_UND, VEC_UNDEF, pc + (2 if self.rr(CPSR) & CPSR_T else 4), CPSR_I)
            else:
                self.stop("fault: " + self.fault)

    def _on_invalid(self, uc, access, addr, size, value, _ud):
        # The bus has no aborts for the CPU: reads of nothing give 0, writes to
        # nothing or to the flash are lost.  Firmware in the field relies on it (an
        # FC41D build stops a timer through a null handle after every HTTP answer).
        if access == UC_MEM_WRITE_PROT:
            # let the block with the write finish, then take back all it changed
            self._undo = self.code.raw
            uc.mem_protect(0, self.flash_size, UC_PROT_ALL)
            self.attention()
            return True
        if access not in (UC_MEM_FETCH_UNMAPPED, UC_MEM_FETCH_PROT):
            page = addr & ~0xFFF
            if len(self._holes) < 256:
                if not self._holes:
                    log.info("access to unmapped 0x%08x at pc=0x%08x ignored", addr, self.pc)
                self._holes.append(page)
                uc.mmio_map(page, 0x1000, lambda uc, off, n, ud: 0, None, lambda uc, off, n, v, ud: None, None)
                return True
        self.fault = (f"access to unmapped 0x{addr:08x} (type {access}, size {size}) at pc=0x{self.pc:08x} "
                      f"lr=0x{self.reg('LR'):08x}")
        return False

    def _restore(self) -> None:
        ctypes.memmove(self.code, self._undo, self.flash_size)
        self._undo = None
        self.uc.mem_protect(0, self.flash_size, UC_PROT_READ | UC_PROT_EXEC)

    def _skip(self, end: Optional[int]) -> None:
        if self.irq_line or self.fiq_line:
            cpsr = self.rr(CPSR)
            if (self.irq_line and not cpsr & CPSR_I) or (self.fiq_line and not cpsr & CPSR_F):
                return
        nd = self.clock.next_deadline()
        if nd is not None:
            self.clock.cycles = max(self.clock.cycles, nd if end is None else min(nd, end))

    # -------------------------------------------------------------- run loop
    def run(self, seconds: Optional[float] = None, cycles: Optional[int] = None,
            until: Optional[Callable[[], bool]] = None) -> str:
        clock = self.clock
        end = None
        if seconds is not None:
            end = clock.cycles + int(seconds * clock.hz)
        if cycles is not None:
            end = clock.cycles + cycles
        self._stop = False
        self.stop_reason = None
        uc, cpi = self.uc, self.cpi
        while not self._stop:
            if self._reset_req:
                why, self._reset_req = self._reset_req, None
                self.last_reset = why
                log.info("reset (%s) at t=%.3fs", why, clock.seconds)
                self.reset()
            clock.run_due()
            if until is not None and until():
                self.stop_reason = "condition"
                break
            if end is not None and clock.cycles >= end:
                self.stop_reason = "time"
                break
            self._take_interrupts()
            nd = clock.next_deadline()
            if self.sleeping:
                # (an interrupt that the CPSR masks still wakes the core)
                if self.irq_line or self.fiq_line:
                    self.sleeping = False
                else:
                    target = nd if nd is not None else end
                    if target is None:
                        self.stop_reason = "deadlock (asleep with nothing scheduled)"
                        break
                    if end is not None:
                        target = min(target, end)
                    clock.cycles = max(clock.cycles + 1, target)
                    continue
            budget = self.slice_cycles
            if nd is not None:
                budget = min(budget, nd - clock.cycles)
            if end is not None:
                budget = min(budget, end - clock.cycles)
            insns = max(1, int(budget / cpi))
            masked = (CPSR_F if self.fiq_line else 0) | (CPSR_I if self.irq_line else 0)
            pc = self.pc
            if self.rr(CPSR) & CPSR_T:
                pc |= 1
            clock.horizon = clock.cycles + int(insns * cpi)
            self._idle_stop = False
            self.running = True
            try:
                self.counter.start(pc, insns, masked)
            except UcError as e:
                self.running = False
                self.fault = self.fault or f"{e} at pc=0x{self.pc:08x}"
                log.error("%s", self.fault)
                self.stop_reason = "error: " + self.fault
                break
            finally:
                self.running = False
                clock.horizon = -1
                done = max(1, self.counter.value())
                self.insns += done
                clock.cycles += int(done * cpi)
                if self._undo:
                    self._restore()
            if self._poll_stop:
                self._poll_stop = False
                self._skip(end)
            if self._idle_stop:
                self._idle_stop = False
                self.sleeping = True
                self.idle_sleeps += 1
        return self.stop_reason or "stopped"
