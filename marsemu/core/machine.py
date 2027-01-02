"""The emulated microcontroller: CPU, memory map, exception model, run loop."""
from __future__ import annotations

import ctypes
from collections import deque
import logging
import math
import re
import struct
from typing import Callable, Dict, List, NamedTuple, Optional

from unicorn import (UC_ARCH_ARM, UC_ERR_INSN_INVALID, UC_HOOK_INTR, UC_HOOK_MEM_FETCH_UNMAPPED,
                     UC_HOOK_MEM_READ, UC_HOOK_MEM_READ_UNMAPPED, UC_HOOK_MEM_WRITE, UC_HOOK_MEM_WRITE_PROT,
                     UC_HOOK_MEM_WRITE_UNMAPPED, UC_HOOK_CODE, UC_MEM_WRITE, UC_MODE_MCLASS, UC_MODE_THUMB,
                     UC_PROT_ALL, UC_PROT_EXEC, UC_PROT_READ, Uc, UcError)
from unicorn import arm_const as A

from unicorn.unicorn_py3.unicorn import uclib as _uclib

from .bus import Bus
from .clock import Clock
from . import guard as G
from .nvic import BUSFAULT, HARDFAULT, MEMMANAGE, NMI, SVCALL, USAGEFAULT, Nvic

log = logging.getLogger("emu.cpu")

EXCP_UDEF, EXCP_SWI, EXCP_PREFETCH_ABORT, EXCP_DATA_ABORT, EXCP_BKPT, EXCP_EXCEPTION_EXIT = 1, 2, 3, 4, 7, 8
EXCP_NOCP, EXCP_INVSTATE, EXCP_UNALIGNED = 17, 18, 22
# bits of the CFSR
IACCVIOL, IBUSERR, PRECISERR, UNSTKERR, STKERR, BFARVALID = 1 << 0, 1 << 8, 1 << 9, 1 << 11, 1 << 12, 1 << 15
UNDEFINSTR, INVSTATE, INVPC, NOCP, UNALIGNED, DIVBYZERO = 1 << 16, 1 << 17, 1 << 18, 1 << 19, 1 << 24, 1 << 25
VECTTBL, FORCED, DEBUGEVT = 1 << 1, 1 << 30, 1 << 31      # and of the HFSR
XPSR_T = 1 << 24

FRAME_REGS = (A.UC_ARM_REG_R0, A.UC_ARM_REG_R1, A.UC_ARM_REG_R2, A.UC_ARM_REG_R3, A.UC_ARM_REG_R12, A.UC_ARM_REG_LR)
FP_REGS = tuple(getattr(A, f"UC_ARM_REG_S{i}") for i in range(16))
FP_FRAME_REGS = FP_REGS + (A.UC_ARM_REG_FPSCR,)
ALL_REGS = tuple(getattr(A, f"UC_ARM_REG_R{i}") for i in range(13)) + (A.UC_ARM_REG_SP, A.UC_ARM_REG_LR,
                                                                         A.UC_ARM_REG_PC)
ENTRY_REGS = (A.UC_ARM_REG_IPSR, A.UC_ARM_REG_CONTROL, A.UC_ARM_REG_SP) + FRAME_REGS + (A.UC_ARM_REG_XPSR,)
#: ICI/IT in the xPSR
IT_BITS = 0x0600FC00
#: cpsie i, or msr primask|basepri|basepri_max|faultmask, rn
UNMASK = re.compile(rb"(?=(\x62\xb6|[\x80-\x8f]\xf3[\x10-\x13]\x88))")
IPSR_LR = (A.UC_ARM_REG_IPSR, A.UC_ARM_REG_LR)
PRIVILEGE_REGS = (A.UC_ARM_REG_IPSR, A.UC_ARM_REG_CONTROL)
MASK_REGS = (A.UC_ARM_REG_PRIMASK, A.UC_ARM_REG_BASEPRI, A.UC_ARM_REG_FAULTMASK)
PRIORITY_REGS = MASK_REGS + PRIVILEGE_REGS


#: Machine.run() results that mean the CPU cannot go on; anything else is the
#: time budget, a condition, or a deliberate stop() (gdb, "quit")
HALTS = ("fault", "bkpt", "stack fault", "deadlock", "error")


def is_halt(reason: Optional[str]) -> bool:
    return bool(reason) and reason.startswith(HALTS)


class EmulationStopped(Exception):
    pass


class MemAccess(NamedTuple):
    """One access seen by :meth:`Machine.add_mem_hook`."""
    kind: str       #: "r" or "w"
    pc: int
    addr: int
    size: int       #: bytes
    old: int        #: value before; the value read, for a read
    new: int        #: value after
    t: float        #: virtual seconds


class MemHook:
    """Handle of :meth:`Machine.add_mem_hook`."""

    def __init__(self, uc, handle):
        self._uc, self._handle = uc, handle

    def remove(self) -> None:
        if self._handle is not None:
            self._uc.hook_del(self._handle)
            self._handle = None


class Machine:
    """A Cortex-M4 microcontroller emulated with Unicorn.

    The machine owns memory, the clock and the NVIC.  An SoC module
    (e.g. :mod:`marsemu.periph.n32g45x`) attaches the peripherals.
    """

    def __init__(self, *, flash_base=0x08000000, flash_size=512 * 1024, sram_base=0x20000000,
                 sram_size=256 * 1024, hz=144_000_000, slice_cycles=8000, cpi: float = 2):
        """``cpi``: cycles per instruction on average, used only where the C extension that knows them is missing."""
        self.uc = Uc(UC_ARCH_ARM, UC_MODE_THUMB | UC_MODE_MCLASS)
        self.uc.ctl_set_cpu_model(A.UC_CPU_ARM_CORTEX_M4)
        self.clock = Clock(hz)
        self.slice_cycles = slice_cycles
        #: how fast the CPU works, in percent of what core._guard counts (timers and buses keep their speed)
        self.cpu_speed: float = 100
        #: cycles in which the CPU was not asleep
        self.busy_cycles = 0
        self._slice_from = 0            # the CPU's cycles at the start of the slice
        self._load_from = (0, 0, 0, 0)
        self._u32 = ctypes.c_uint32()
        self._u32p = ctypes.byref(self._u32)
        self._uch = self.uc._uch
        self._batches: dict = {}
        self.unmask_table: Dict[int, tuple] = {}
        self._unmask_image = (0, b"")  # (base, code) the table was built from
        self._exits_on = False
        self.unmask_hits = 0
        self.exit_toggles = 0
        self._exits_busy = 0
        self._exits_hold = hz // 20  # 50 ms
        self._exits_sticky = False
        #: keep the unmask exits on for good: for firmware that unmasks so
        #: often that switching them costs more than stopping at each one
        #: (every switch flushes the translation cache)
        self.keep_exits = False
        self._exits_off_at = -(1 << 62)
        self._exits_enables: deque = deque()
        self._exits_on_at = (0, 0)
        self._exit_hit_rate = 0.0
        self.flash_base, self.flash_size = flash_base, flash_size
        self._vectors: dict = {}
        self.sram_base, self.sram_size = sram_base, sram_size
        self.idcode = 0x10036414
        #: frequency of the low-speed oscillator that the independent watchdog runs from
        self.lsi_hz = 40_000
        self.consoles: List[Callable[[str, str], None]] = []
        self.reset_hooks: List[Callable[[], None]] = []
        #: what caused the last system reset ("SYSRESETREQ", "IWDG", ...), None before one
        self.last_reset: Optional[str] = None
        self.slice_hooks: List[Callable[[], None]] = []
        self.stop_reason: Optional[str] = None
        self._stop = False
        self._reset_req: Optional[str] = None
        self._sleeping = False
        self.exc_count = 0           # exceptions taken (for the idle-loop check)
        #: heads of wait loops that reload the IWDG every iteration (see set_idle_loop)
        self.watchdog_waits: set = set()
        #: idle and wait loops slept through: address -> hook (None: the guard watches it)
        self._idle_hooks: Dict[int, Optional[int]] = {}
        self._idle_stop = False
        self.idle_sleeps = 0
        self.reset_count = 0
        self.fault: Optional[str] = None
        self.fault_policy = "hardfault"  # or "stop"
        #: a debugger is attached: BKPT stops the CPU instead of faulting
        self.debugger = False
        #: refuse what the chip refuses (see core.strict)
        self.strict = False
        #: which pins carry which signals (core.pins.attach); None: everything is connected
        self.pins = None
        self._violations: Dict[tuple, dict] = {}
        self._bus_error: Optional[int] = None       # address of an access that found nothing
        self._fetch_error: Optional[int] = None     # and of an instruction fetch
        #: RAM besides the SRAM: (base, size), or None
        self.ext_ram: Optional[tuple] = None
        #: second address of a part of the SRAM: (base, size), or None
        self.sram_alias: Optional[tuple] = None
        #: whether the DMA reaches the SRAM there, too
        self.alias_dma = True
        #: strict mode: called with address, size and value of a store to system memory; True lets it through,
        #: None if that is done or refused already
        self.option_store: Callable[[int, int, int], Optional[bool]] = lambda addr, size, value: False
        #: address of the last store to the flash or system memory
        self.store_addr = 0
        #: resets, faults, lock-ups, halts and first accesses to unmapped memory,
        #: oldest first: dicts with t, kind, reason, pc, lr, sp and, for a fault, cfsr and regs
        self.events: deque = deque(maxlen=200)
        #: called with each new entry of :attr:`events`
        self.event_hooks: List[Callable[[dict], None]] = []
        self._locked: Optional[str] = None
        self.reset_hooks.append(self._unlock)
        self.exc_trace = False
        #: vector table used at reset (a bootloader would have set VTOR)
        self.boot_vtor = 0
        self.level_sources: Dict[int, list] = {}
        self.running = False
        self.stepping = False       # a debugger executes one instruction
        self._early = False
        self.early_stops = 0
        self._early_pc = None
        self._stall_req = False
        self._stalled = False
        self._stall_until = 0
        self._stall_sp = 0
        self._stall_resume = False
        #: until when (cycles) which offsets of the flash cannot be read (see flash_busy)
        self._flash_until = self._held_until = 0
        self._flash_range = (0, 0)
        self._skip: Optional[tuple] = None
        self._stall_ev = None

        # --- memory -------------------------------------------------------
        self.flash = ctypes.create_string_buffer(b"\xff" * flash_size, flash_size)
        self.uc.mem_map_ptr(flash_base, flash_size, UC_PROT_ALL, ctypes.addressof(self.flash))
        # boot alias at 0x00000000 (BOOT0=0 maps main flash there)
        self.uc.mem_map_ptr(0, flash_size, UC_PROT_ALL, ctypes.addressof(self.flash))
        self.sram = ctypes.create_string_buffer(sram_size)
        self.uc.mem_map_ptr(sram_base, sram_size, UC_PROT_ALL, ctypes.addressof(self.sram))
        #: whether the SRAM is to be at address 0 in place of the flash, and is there
        self._zero_sram = self._at_zero_sram = False
        #: counts the cycles of each instruction and checks it for what Unicorn lets pass; None without the
        #: C extension
        self.guard: Optional[G.Guard] = None
        if G.ON_INSN:
            self.guard = G.Guard(self.uc, [(flash_base, flash_size, self.flash, G.FLASH),
                                           (sram_base, sram_size, self.sram, G.SYSTEM_BUS),
                                           (0, flash_size, self.flash, G.FLASH)],
                                 lambda: self.nvic.guard_privilege())
        else:
            log.warning("the C extension core._guard is not built (no C compiler at install time?): every instruction "
                        "takes %g cycles, which is right on average only", cpi)
        self.counter = self.guard or G.Average(self.uc, cpi)
        #: pages of unmapped memory the firmware touched -> entry of Bus.unmodelled()
        self.auto_pages: Dict[int, dict] = {}

        self.bus = Bus(self)
        self.nvic = self.bus.attach(Nvic(self))
        self.bus.map_window(0xE0000000, 0x100000)

        self.uc.hook_add(UC_HOOK_INTR, self._on_intr)
        self.uc.hook_add(UC_HOOK_MEM_READ_UNMAPPED | UC_HOOK_MEM_WRITE_UNMAPPED, self._on_unmapped)
        self.uc.hook_add(UC_HOOK_MEM_FETCH_UNMAPPED, self._on_fetch_unmapped)

    # ------------------------------------------------------------- utilities
    def violation(self, kind: str, key: str, text: str, note: bool = False, pc: Optional[int] = None) -> None:
        """Strict mode: the firmware did something that does not work on the chip;
        ``note``: shipped firmware does it too, with no harm; ``pc``: where, if not at the PC."""
        v = self._violations.get((kind, key))
        if v is not None and (note or not v["note"]):
            v["count"] += 1
            return
        # (a violation takes the place of a note)
        pc = self.pc if pc is None else pc
        self._violations[kind, key] = {"kind": kind, "text": text, "note": note, "count": 1, "pc": pc,
                                       "t": round(self.clock.seconds, 6)}
        log.log(logging.INFO if note else logging.WARNING, "strict: %s (pc=0x%08x)", text, pc)

    def is_ram(self, addr: int, size: int, dma: bool = False) -> bool:
        """Whether ``size`` bytes from ``addr`` are RAM that the board has (``dma``: and the DMA reaches)."""
        alias = self.sram_alias if self.alias_dma or not dma else None
        zero = self.sram_size if self._at_zero_sram else 0
        return any(b <= addr and addr + size <= b + n for b, n in (
            (self.sram_base, self.sram_size), self.ext_ram or (0, 0), alias or (0, 0), (0, zero)))

    def violations(self) -> List[dict]:
        """What strict mode found (see :mod:`marsemu.core.strict`), oldest first: dicts with
        ``kind``, ``text``, ``note``, ``count``, and the ``t`` and ``pc`` of the first time."""
        return sorted(self._violations.values(), key=lambda v: v["t"])

    def map_ram(self, base: int, size: int) -> None:
        self.uc.mem_map(base, size)

    def map_sram_alias(self, base: int, size: int, offset: int = 0) -> None:
        self.uc.mem_map_ptr(base, size, UC_PROT_ALL, ctypes.addressof(self.sram) + offset)
        self.sram_alias = base, size
        if self.guard:                  # at an address where the CPU fetches without wait states
            self.guard.move(3, base, size, self.sram, G.NO_WAIT, offset)

    def map_at_zero(self, sram: bool) -> None:
        """Have the SRAM at address 0, and the vectors in it, or the flash again.  The running code sees it
        after its store."""
        self._zero_sram = sram
        if self.running:
            self._stop_after_store()
        else:
            self._remap_zero()

    def _remap_zero(self) -> None:
        sram, was = self._zero_sram, self._at_zero_sram
        if sram == was:
            return
        self._at_zero_sram = sram
        self.uc.mem_unmap(0, self.sram_size if was else self.flash_size)
        if sram:
            self.uc.mem_map_ptr(0, self.sram_size, UC_PROT_ALL, ctypes.addressof(self.sram))
            self.nvic.vtor = self.sram_base         # the same bytes, where the CPU could write to them, too
        else:
            self.uc.mem_map_ptr(0, self.flash_size, UC_PROT_READ | UC_PROT_EXEC, ctypes.addressof(self.flash))
            self.nvic.vtor = self.boot_vtor
        if self.guard:
            self.guard.move(2, *((0, self.sram_size, self.sram, G.NO_WAIT) if sram
                                 else (0, self.flash_size, self.flash, G.FLASH)))

    def load_flash(self, image: bytes, offset: int = 0) -> None:
        self._vectors.clear()
        ctypes.memmove(ctypes.addressof(self.flash) + offset, image, len(image))
        self.flash_changed(offset, len(image))

    def flash_changed(self, off: int, size: int) -> None:
        """What is known about the code there is no longer true."""
        for base in (self.flash_base,) if self._at_zero_sram else (self.flash_base, 0):
            self.uc.ctl_remove_cache(base + off, base + off + size)
        if self.guard:
            self.guard.changed(off, size)

    def flash_bytes(self) -> bytes:
        return self.flash.raw

    def rr(self, regid: int) -> int:
        """Fast 32-bit register read (bypasses unicorn's slow Python wrapper)."""
        _uclib.uc_reg_read(self._uch, regid, self._u32p)
        return self._u32.value

    def rw(self, regid: int, value: int) -> None:
        self._u32.value = value & 0xFFFFFFFF
        _uclib.uc_reg_write(self._uch, regid, self._u32p)

    def _batch(self, regs: tuple):
        b = self._batches.get(regs)
        if b is None:
            n = len(regs)
            ids = (ctypes.c_int * n)(*regs)
            buf = (ctypes.c_uint64 * n)()
            ptrs = (ctypes.c_void_p * n)(*[ctypes.addressof(buf) + 8 * i for i in range(n)])
            b = self._batches[regs] = (ids, buf, ptrs, n)
        return b

    def rr_many(self, regs: tuple) -> list:
        """Read several 32-bit registers in one call (``regs`` must be a tuple)."""
        ids, buf, ptrs, n = self._batch(regs)
        _uclib.uc_reg_read_batch(self._uch, ids, ptrs, n)
        return [v & 0xFFFFFFFF for v in buf]

    def rw_many(self, regs: tuple, values) -> None:
        ids, buf, ptrs, n = self._batch(regs)
        for i, v in enumerate(values):
            buf[i] = v & 0xFFFFFFFF
        _uclib.uc_reg_write_batch(self._uch, ids, ptrs, n)

    @property
    def pc(self) -> int:
        return self.rr(A.UC_ARM_REG_PC)

    def reg(self, name: str) -> int:
        return self.rr(getattr(A, "UC_ARM_REG_" + name.upper()))

    def set_reg(self, name: str, value: int) -> None:
        self.rw(getattr(A, "UC_ARM_REG_" + name.upper()), value)

    def read(self, addr: int, n: int) -> bytes:
        return bytes(self.uc.mem_read(addr, n))

    def write(self, addr: int, data: bytes) -> None:
        self.uc.mem_write(addr, bytes(data))
        off = addr - self.flash_base if addr >= self.flash_base else addr
        if off < self.flash_size and not (off == addr and self._at_zero_sram):
            self.flash_changed(off, len(data))

    def r32(self, addr: int) -> int:
        return struct.unpack("<I", self.read(addr, 4))[0]

    def w32(self, addr: int, v: int) -> None:
        self.write(addr, struct.pack("<I", v & 0xFFFFFFFF))

    def cstr(self, addr: int, maxlen: int = 256) -> str:
        out = bytearray()
        for i in range(maxlen):
            b = self.read(addr + i, 1)[0]
            if b == 0:
                break
            out.append(b)
        return out.decode("latin1")

    def console(self, channel: str, line: str) -> None:
        for c in self.consoles:
            c(channel, line)

    def wake(self) -> None:
        self._sleeping = False

    def stop(self, reason: str = "stopped") -> None:
        self.stop_reason = reason
        self._stop = True
        self.uc.emu_stop()

    def request_reset(self, why: str) -> None:
        self._reset_req = why
        self.uc.emu_stop()

    def advance(self, seconds: float) -> None:
        """Advance virtual time running only timed events (no CPU)."""
        end = self.clock.cycles + int(seconds * self.clock.hz)
        while True:
            for h in self.slice_hooks:
                h()
            nd = self.clock.next_deadline()
            if nd is None or nd > end:
                break
            self.clock.cycles = max(self.clock.cycles, nd)
            self.clock.run_due()
        self.clock.cycles = end

    def add_code_hook(self, addr: int, fn: Callable[["Machine"], None], end: Optional[int] = None):
        """Call ``fn(machine)`` whenever execution reaches ``addr`` (or the range)."""
        addr &= ~1
        end = end if end is not None else addr
        h = self.uc.hook_add(UC_HOOK_CODE, lambda uc, a, s, ud: fn(self), begin=addr, end=end)
        # code that was already translated would not see the new hook
        self.uc.ctl_flush_tb()
        return h

    def watch_flash_writes(self, fn: Callable[[int, int, int], None]) -> None:
        """Call ``fn(offset, size, value)`` before each store of the CPU to the
        main flash (at its own address or at the alias at 0); in strict mode
        the store is dropped if it returns True, and is a bus error if it
        returns None.  The flash is
        mapped read-only for this, so reading and running it costs nothing."""
        for base in (self.flash_base, 0):
            self.uc.mem_protect(base, self.flash_size, UC_PROT_READ | UC_PROT_EXEC)

        def store(uc, _access, addr, size, value, _ud):
            self.store_addr = addr
            off = addr - self.flash_base if addr >= self.flash_base else addr
            value &= (1 << 8 * size) - 1
            if off >= self.flash_size:
                took = self.option_store(addr, size, value)
                if took:
                    self.write(addr, value.to_bytes(size, "little"))
                elif took is not None:
                    self.violation("memory", f"rom {addr:x}", f"write to read-only memory at 0x{addr:08x}")
                return True
            refused = fn(off, size, value)
            if refused is None and self.strict:
                self._bus_error = addr
                return False
            if refused and self.strict:
                return True
            ctypes.memmove(ctypes.addressof(self.flash) + off, value.to_bytes(size, "little"), size)
            self.flash_changed(off, size)
            return True                     # already stored: go on after it
        self.uc.hook_add(UC_HOOK_MEM_WRITE_PROT, store)

    def add_mem_hook(self, addr: int, fn: Callable[[MemAccess], None], size: int = 4, on: str = "w") -> MemHook:
        """Call ``fn(access)`` for each CPU access to the ``size`` bytes at
        ``addr``: writes (``on="w"``), reads (``"r"``) or both (``"rw"``).
        ``access`` describes the whole access, which may start before ``addr``.
        Returns a handle with ``remove()``.

        Only what instructions do is seen: not DMA transfers, exception frames
        or :meth:`write`.  Peripheral registers work too, with their stored
        values: what a model makes of a write, or answers a read from a status
        register with instead, is not shown."""
        if on not in ("r", "w", "rw") or size < 1:
            raise ValueError("on must be 'r', 'w' or 'rw', and size at least 1")

        def stored(a: int, n: int) -> int:
            if any(base <= a < base + length for base, length, *_ in self.bus.windows):
                p, off = self.bus.route(a)              # no side effects
                word = p.peek(off & ~3)
                return word >> 8 * (off & 3) & ((1 << 8 * n) - 1)
            try:
                return int.from_bytes(self.read(a, n), "little")
            except UcError:         # nothing mapped there (yet)
                return 0

        def hit(_uc, access, a, n, value, _ud):         # runs before the access
            if a < addr + size and a + n > addr:
                old = stored(a, n)
                write = access == UC_MEM_WRITE
                fn(MemAccess("w" if write else "r", self.pc, a, n, old,
                             value & ((1 << 8 * n) - 1) if write else old, self.clock.seconds))
        # an access of up to 8 bytes can start before addr
        lo, hi = max(0, addr - 7), addr + size - 1
        kinds = (UC_HOOK_MEM_READ if "r" in on else 0) | (UC_HOOK_MEM_WRITE if "w" in on else 0)
        handle = self.uc.hook_add(kinds, hit, begin=lo, end=hi)
        # code that was already translated would not see the first memory hook
        self.uc.ctl_flush_tb()
        return MemHook(self.uc, handle)

    def set_idle_loop(self, addr: int, feeds_watchdog: bool = False) -> None:
        """Treat reaching ``addr`` (the head of an idle or wait loop) like WFI.

        The first arrival after an exception lets one iteration run; arriving
        again with no exception in between means the iteration neither
        yielded nor was interrupted, so the CPU sleeps until the next event.
        Each loop keeps its own mark, so leaving one loop for another never
        skips the other's first iteration.

        ``feeds_watchdog``: the loop reloads the IWDG on every iteration, so a
        watchdog that expires while the CPU sleeps there counts as reloaded
        (see :attr:`watchdog_waits`)."""
        mark = [-1]

        def hit(m):
            if mark[0] == m.exc_count and not m.nvic.pend_set:
                m._idle_stop = True
                m.uc.emu_stop()
                return True
            mark[0] = m.exc_count
            return False
        if feeds_watchdog:
            self.watchdog_waits.add(addr)
        self._idle_hooks[addr] = (None if self.guard and self.guard.watch(addr, lambda: hit(self))
                                  else self.add_code_hook(addr, hit))

    def remove_idle_loop(self, addr: int) -> None:
        """Undo :meth:`set_idle_loop`, e.g. because other code is there now."""
        if addr not in self._idle_hooks:
            return
        hook = self._idle_hooks.pop(addr)
        self.watchdog_waits.discard(addr)
        if hook is None:
            self.guard.unwatch(addr)
        else:
            self.uc.hook_del(hook)
            self.uc.ctl_flush_tb()

    def feeding_watchdog(self) -> bool:
        """Asleep in a loop that reloads the watchdog on every iteration."""
        return (self._sleeping and not self._locked and bool(self.watchdog_waits)
                and self.pc in self.watchdog_waits)

    # ------------------------------------------------------- what went wrong
    def _event(self, kind: str, reason: str, **extra) -> None:
        """Record an event; an immediate repeat (a halted CPU that is run
        again, a fault handler that returns to the fault) only counts up."""
        if kind != "reset":
            for e in reversed(list(self.events)[-2:]):
                if e["kind"] == "reset":
                    break
                if e["kind"] == kind and e["reason"] == reason:
                    e["count"] = e.get("count", 1) + 1
                    return
        ev = {"t": round(self.clock.seconds, 6), "kind": kind, "reason": reason, "pc": self.pc,
              "lr": self.reg("LR"), "sp": self.reg("SP"), **extra}
        self.events.append(ev)
        for h in self.event_hooks:
            h(ev)

    def _watchdog_running(self) -> bool:
        return any(w is not None and w.started and w.enabled
                   for w in map(self.bus.peripherals.get, ("IWDG", "WWDG")))

    def _lockup(self, reason: str) -> None:
        """The CPU cannot even enter its fault handler.  From memory (ARMv7-M):
        the core locks up, executing nothing and taking no interrupts, until a
        reset.  With the watchdog running, time goes on until it resets the
        chip; without it nothing ever will, so the run ends here."""
        if self.fault_policy != "stop" and not self.debugger and self._watchdog_running():
            log.error("CPU locked up (%s); the watchdog will reset it", reason)
            self._event("lockup", reason)
            self._locked = reason
            self.uc.emu_stop()
        else:
            log.error("fatal: %s", reason)
            if self.fault_policy != "stop" and not self.debugger:
                self._locked = reason
            self.stop(reason)

    def _unlock(self) -> None:
        self._locked = None

    # ---------------------------------------------------------------- reset
    def reset(self, why: Optional[str] = None) -> None:
        """A system reset with its cause ``why``, or without one the reset values
        of every block.  That is not a power cycle: the N32's and F0's RCC keep
        their reset flags.  For a power-on make a new machine."""
        self.reset_count += 1
        self._rescan_unmask_exits()
        if self.guard:
            self.guard.reset()
        self._vectors.clear()
        for p in self.bus.peripherals.values():
            p.system_reset(why) if why else p.reset()
        self.nvic.vtor = vt = self.boot_vtor
        sp = self.r32(vt) & ~3
        entry = self.r32(vt + 4)
        for r in range(13):
            self.uc.reg_write(A.UC_ARM_REG_R0 + r, 0)
        self.uc.reg_write(A.UC_ARM_REG_IPSR, 0)
        self.uc.reg_write(A.UC_ARM_REG_CONTROL, 0)
        self.uc.reg_write(A.UC_ARM_REG_PRIMASK, 0)
        self.uc.reg_write(A.UC_ARM_REG_BASEPRI, 0)
        self.uc.reg_write(A.UC_ARM_REG_FAULTMASK, 0)
        self.uc.reg_write(A.UC_ARM_REG_MSP, sp)
        self.uc.reg_write(A.UC_ARM_REG_SP, sp)
        self.uc.reg_write(A.UC_ARM_REG_LR, 0xFFFFFFFF)
        self.uc.reg_write(A.UC_ARM_REG_PC, entry | 1)
        self._sleeping = False
        self.counter.jumped(entry)
        self._stall_until = 0
        self._stalled = False
        self._flash_until = self._held_until = 0
        self._skip = None                   # a wait ends here, its counter is gone
        if self._stall_ev:
            self._stall_ev.cancel()
            self._stall_ev = None
        for h in self.reset_hooks:
            h()
        log.info("reset #%d: SP=0x%08x PC=0x%08x", self.reset_count, sp, entry)
        if not entry & 1:
            self._fault(f"no Thumb bit in the reset vector 0x{entry:08x}", USAGEFAULT, INVSTATE, thumb=False)

    # ----------------------------------------------------- exception model
    def _exec_priority(self) -> int:
        primask, basepri, faultmask, ipsr, control = self.rr_many(PRIORITY_REGS)
        if control & 1 and not ipsr:
            # Unicorn hides the masks from unprivileged code, and from us with it
            self.rw(A.UC_ARM_REG_IPSR, HARDFAULT)
            primask, basepri, faultmask = self.rr_many(MASK_REGS)
            self.rw(A.UC_ARM_REG_IPSR, 0)
        return self.nvic.exec_priority(primask, basepri, faultmask)

    def unprivileged(self) -> bool:
        ipsr, control = self.rr_many(PRIVILEGE_REGS)
        return ipsr == 0 and bool(control & 1)

    def _take(self, exc: int, return_pc: int, thumb: bool = True, chained: bool = False) -> None:
        """Exception entry: stack a frame and branch to the vector.  ``chained``: behind the return from
        another one, which leaves the frame where it is."""
        self.exc_count += 1
        if self._skip:                      # it interrupts a wait
            self._end_skip()
            self._stall_ev.cancel()         # else it ends the next one early
        uc = self.uc
        nv = self.nvic
        r = self.rr_many(ENTRY_REGS)
        ipsr, control, sp = r[0], r[1], r[2]
        thread = ipsr == 0
        use_psp = thread and bool(control & 2)
        aspen = nv.fpccr & 1 << 31
        fpca = bool(control & 4 and aspen)
        vals = r[3:9] + [return_pc & ~1, r[9] | XPSR_T if thumb else r[9] & ~XPSR_T]
        frame_size = 0x68 if fpca else 0x20
        sp -= frame_size
        realign = bool(sp & 4) and (fpca or bool(nv.ccr & 1 << 9))          # CCR.STKALIGN
        if realign:
            sp -= 4
        if realign:
            vals[7] |= 1 << 9
        else:
            vals[7] &= ~(1 << 9)
        data = struct.pack("<8I", *vals)
        if fpca:
            fp = self.rr_many(FP_FRAME_REGS) + [0]
            data += struct.pack("<18I", *fp)
        stored = not self.strict or self.is_ram(sp, len(data))
        if stored:
            try:
                uc.mem_write(sp, data)
            except UcError:
                stored = False
        else:
            self.violation("memory", "stack", f"the stack pointer 0x{sp:08x} is outside the RAM while entering "
                           f"{nv.name_of(exc)}")
        if not stored:
            exc = self._stacking_failed(exc, sp)
            if exc is None:
                return
        elif fpca:
            nv.fp_stacked(sp + 0x20, thread, bool(control & 1))
        self.charge(nv.TAIL_CHAIN if chained else nv.ENTRY_FP if fpca and not nv.fpccr & 1 << 30 else nv.ENTRY)
        self.rw(A.UC_ARM_REG_SP, sp)
        if r[9] & IT_BITS:                  # the handler does not start inside the IT block it interrupted
            self.rw(A.UC_ARM_REG_XPSR, r[9] & ~IT_BITS | 1 << 24)
        # handler mode always uses MSP; clear FPCA/SPSEL like the hardware does.  Without
        # automatic FP stacking FPCA stays set, or Unicorn would clear the FPSCR for the handler
        left = control & ~(6 if aspen else 2)
        user = thread and control & 1
        if user:
            # Unicorn lets only privileged code write CONTROL, and SPSEL only in thread mode
            self.rw(A.UC_ARM_REG_IPSR, exc)
            self.rw(A.UC_ARM_REG_CONTROL, control & ~1)
            self.rw(A.UC_ARM_REG_IPSR, 0)
            self.rw(A.UC_ARM_REG_CONTROL, left & ~1)
            self.rw(A.UC_ARM_REG_IPSR, exc)
            self.rw(A.UC_ARM_REG_CONTROL, left)
        elif control & 6:
            self.rw(A.UC_ARM_REG_CONTROL, left)
        exc_return = 0xFFFFFFE1 if fpca else 0xFFFFFFF1
        if thread:
            exc_return |= 0x8
            if use_psp:
                exc_return |= 0x4
        self._enter(exc, exc_return)

    def _stacking_failed(self, exc: int, sp: int) -> Optional[int]:
        """There is no RAM for the frame of ``exc``: a bus fault, whose handler runs in its place, or
        after it if it is not more urgent (ARMv7-M, "Derived exceptions on exception entry").  Returns
        the exception to take now, None if the CPU locked up."""
        nv = self.nvic
        msg = f"stack fault: no RAM at sp=0x{sp:08x} while entering {nv.name_of(exc)}"
        self.fault = msg
        log.warning("%s", msg)
        nv.cfsr |= STKERR
        self._event("fault", msg, cfsr=nv.cfsr)
        prio = self._exec_priority()
        if self.fault_policy == "stop" or prio < 0:
            self._lockup(msg)
            return None
        derived = BUSFAULT
        if not nv.enabled[BUSFAULT] or nv.group_prio(nv.prio[BUSFAULT]) >= prio:
            derived = HARDFAULT
            nv.hfsr |= FORCED
        urgent = nv.group_prio(nv.prio[derived]) < nv.group_prio(nv.prio[exc])
        first, then = (derived, exc) if urgent else (exc, derived)
        if then != first:
            nv.pending[then] = True
        return first

    def _enter(self, exc: int, exc_return: int) -> None:
        """Start the handler of ``exc``; the frame is on the stack already."""
        nv = self.nvic
        self.rw_many(IPSR_LR, (exc, exc_return))
        nv.entered(exc)
        self._sleeping = False
        self._stalled = False
        try:
            vector = self._vector(nv.vtor, exc)
        except UcError:
            self._fault(f"no vector table at 0x{nv.vtor:08x}", hfsr=VECTTBL)
            return
        if self.exc_trace:
            log.debug("-> %s vector 0x%08x", nv.name_of(exc), vector)
        if exc == HARDFAULT and (not vector & 1 or vector == 0xFFFFFFFF):
            # a handler without the Thumb bit (an empty vector) faults again at once
            self._lockup(f"fault: no HardFault handler (vector 0x{vector:08x}) after {self.fault}")
            return
        self.rw(A.UC_ARM_REG_PC, vector | 1)
        self.counter.jumped(vector)
        if not vector & 1:
            self._fault(f"no Thumb bit in the vector 0x{vector:08x} of {nv.name_of(exc)}", USAGEFAULT, INVSTATE,
                        thumb=False)

    def _vector(self, vtor: int, exc: int) -> int:
        """Handler address from the vector table; cached for tables in flash,
        which only change across a reset (an update)."""
        key = (vtor, exc)
        v = self._vectors.get(key)
        if v is None:
            v = self.r32(vtor + 4 * exc)
            if self.flash_base <= vtor < self.flash_base + self.flash_size or vtor < self.flash_size:
                self._vectors[key] = v
        return v

    def _exception_return(self, exc_return: int) -> None:
        nv = self.nvic
        done = self.rr(A.UC_ARM_REG_IPSR)
        if not done:                        # in thread mode it is an address like any other
            self._execute_never(exc_return & ~1)
            return
        nested = len(nv.active)
        known = done in nv.active
        if known:
            nv.left(done)
        if done != NMI and self.rr(A.UC_ARM_REG_FAULTMASK):
            self.rw(A.UC_ARM_REG_FAULTMASK, 0)
        for src in self.level_sources.get(done, ()):
            if src():
                nv.pending[done] = True
                break
        to_thread = bool(exc_return & 8)
        use_psp = bool(exc_return & 4)
        extended = not (exc_return & 0x10)
        # integrity checks (ARMv7-M, "Exception return behavior")
        wrong = None
        if not known:
            wrong = f"{nv.name_of(done)} is not active"
        elif exc_return & 0xF not in (0x1, 0x9, 0xD):
            wrong = "reserved value"
        elif to_thread and nested != 1 and not nv.ccr & 1:          # CCR.NONBASETHRDENA
            wrong = "to thread mode while another exception is active"
        if wrong:
            self._fault(f"bad exception return 0x{exc_return:08x} ({wrong})", USAGEFAULT, INVPC, lr=exc_return)
            return
        sp = self.rr(A.UC_ARM_REG_PSP if use_psp else A.UC_ARM_REG_MSP)
        try:
            if self.strict and not self.is_ram(sp, 0x20):
                raise UcError(0)
            raw = self.read(sp, 0x68 if extended else 0x20)
        except UcError:
            if self.strict:
                self.violation("memory", "unstack", f"the stack pointer 0x{sp:08x} is outside the RAM while returning "
                               f"from {nv.name_of(done)}")
            self._fault(f"no RAM at sp=0x{sp:08x} for the return from {nv.name_of(done)}", BUSFAULT, UNSTKERR,
                        lr=exc_return)
            return
        vals = struct.unpack_from("<8I", raw)
        xpsr = vals[7]
        if to_thread is bool(xpsr & 0x1FF):
            self._fault(f"bad exception return 0x{exc_return:08x} (xPSR 0x{xpsr:08x} in the frame)", USAGEFAULT,
                        INVPC, lr=exc_return)
            return
        if to_thread:
            control = self.rr(A.UC_ARM_REG_CONTROL)
            if control & 1:                 # see _take
                self.rw(A.UC_ARM_REG_CONTROL, control & ~1)
            self.rw(A.UC_ARM_REG_IPSR, 0)
            if use_psp:
                control |= 2
            else:
                control &= ~2
            if extended:
                control |= 4
            self.rw(A.UC_ARM_REG_CONTROL, control)
        self.rw_many(FRAME_REGS, vals[:6])
        cycles = nv.RETURN
        if extended and nv.fp_loaded():
            cycles = nv.RETURN_FP
        if extended and not nv.fp_unstacked():
            self.rw_many(FP_FRAME_REGS, struct.unpack_from("<17I", raw, 0x20))
        sp += 0x68 if extended else 0x20
        if xpsr & (1 << 9) and (extended or nv.ccr & 1 << 9):
            sp |= 4
        self.rw(A.UC_ARM_REG_SP, sp)
        if not to_thread:
            self.rw(A.UC_ARM_REG_IPSR, xpsr & 0x1FF)
            # the hardware sets CONTROL.FPCA = !EXC_RETURN[4] on every return; left
            # clear, the handler's next FP instruction makes the core open a new FP
            # context with FPSCR = FPDSCR, losing its condition flags
            control = self.rr(A.UC_ARM_REG_CONTROL)
            want = (control | 4) if extended or not nv.fpccr & 1 << 31 else (control & ~4)
            if want != control:
                self.rw(A.UC_ARM_REG_CONTROL, want)
        self.rw(A.UC_ARM_REG_XPSR, (xpsr & ~0x1FF & ~(1 << 9)) | (1 << 24) | (0 if to_thread else (xpsr & 0x1FF)))
        self.rw(A.UC_ARM_REG_PC, vals[6] | 1)
        self.counter.jumped(vals[6])
        if xpsr & IT_BITS and self.guard:
            self.guard.resume_block(vals[6], xpsr)
        if self.exc_trace:
            log.debug("<- %s to 0x%08x", nv.name_of(done), vals[6])
        # tail-chain anything that became pending meanwhile
        nxt = nv.best_pending(self._exec_priority())
        if nxt is not None:
            self._take(nxt, vals[6], thumb=bool(xpsr & XPSR_T), chained=True)
            if cycles == nv.RETURN_FP and self.guard:
                self.guard.state.lazy = 0           # they are in the frame already
            return
        self.charge(cycles)
        if not xpsr & XPSR_T:
            self._fault("no Thumb state (T clear in the frame of an exception return)", USAGEFAULT, INVSTATE,
                        thumb=False)
        elif self._stall_until and sp == self._stall_sp and self.clock.cycles < self._stall_until:
            # back in code that is still waiting for a peripheral
            self._stall_resume = True
            self.uc.emu_stop()

    def _fault(self, kind: str, exc: int = HARDFAULT, cfsr: int = 0, hfsr: int = FORCED, thumb: bool = True,
               lr: Optional[int] = None) -> None:
        """A fault at the PC.  ``thumb``: False if the CPU had left Thumb state.
        ``lr``: one of an exception return with this value; its handler gets the frame that is there."""
        pc = self.pc
        msg = f"{kind} at pc=0x{pc:08x} lr=0x{self.reg('LR'):08x} sp=0x{self.reg('SP'):08x}"
        self.fault = msg
        if self.strict and exc != BUSFAULT:         # bus errors are listed where they happen
            self.violation("fault", f"{kind} {pc:x}", f"{kind} at 0x{pc:08x}")
        nv = self.nvic
        nv.cfsr |= cfsr
        self._event("fault", msg, cfsr=nv.cfsr, regs={
            n: self.reg(n) for n in ("r0", "r1", "r2", "r3", "r12", "xpsr")})
        prio = self._exec_priority()
        if self.fault_policy == "stop" or prio < 0:     # in HardFault or NMI, or with FAULTMASK set
            self._lockup("fault: " + msg)
            return
        if exc != HARDFAULT and nv.enabled[exc] and nv.group_prio(nv.prio[exc]) < prio:
            hfsr = 0
        else:                               # not enabled, or cannot preempt what runs: escalates
            exc = HARDFAULT
        log.warning("fault: %s -> %s", msg, nv.name_of(exc))
        nv.hfsr |= hfsr
        if lr is None:
            self._take(exc, pc, thumb)
        else:
            self._enter(exc, lr)

    def _on_intr(self, uc, intno, _ud):
        if self.guard and self.guard.state.saved:       # a fault comes before this instruction
            uc.emu_stop()
            return
        if intno == EXCP_EXCEPTION_EXIT:
            self._exception_return(self.pc | 1)
        elif intno == EXCP_SWI:
            nv = self.nvic
            if nv.group_prio(nv.prio[SVCALL]) < self._exec_priority():
                self._take(SVCALL, self.pc)
            else:
                self._fault("SVC where its handler cannot preempt")
        elif intno == EXCP_BKPT:
            if self.debugger or self.fault_policy == "stop":
                pc = self.pc
                log.warning("BKPT at 0x%08x", pc)
                self.stop(f"bkpt at 0x{pc:08x}")
            else:
                # without a debugger BKPT escalates to HardFault (DebugMonitor is not modelled)
                self._fault("bkpt", hfsr=DEBUGEVT)
        elif intno == EXCP_NOCP:
            self._fault("NOCP (coprocessor)", USAGEFAULT, NOCP)
        elif intno in (EXCP_UDEF, EXCP_INVSTATE):
            self._undefined()
        elif intno in (EXCP_DATA_ABORT, EXCP_UNALIGNED):        # of LDREX: Unicorn has no other use for them here
            self._fault("unaligned access", USAGEFAULT, UNALIGNED)
        elif intno == EXCP_PREFETCH_ABORT:
            self._execute_never(self.pc)
        else:
            self._fault(f"cpu exception {intno}")

    def _undefined(self) -> None:
        if self.rr(A.UC_ARM_REG_XPSR) & XPSR_T:
            self._fault("undefined instruction", USAGEFAULT, UNDEFINSTR)
        else:
            self._fault("no Thumb state (a jump to an even address)", USAGEFAULT, INVSTATE, thumb=False)

    def _execute_never(self, addr: int) -> None:
        self._fault(f"instruction fetch from 0x{addr:08x}, which is never executable", MEMMANAGE, IACCVIOL)

    def refuse_access(self, addr: int) -> None:
        """The access of the running instruction to a peripheral at ``addr`` is a bus error."""
        self._bus_error = addr
        self.guard.refuse(self.pc)

    def _checked(self) -> bool:
        """After a stop of the CPU: raise the fault it stopped for, if any."""
        g = self.guard
        if g is None or not g.state.hit:
            return False
        hit, addr, pc = g.take_hit()
        if hit == G.REFUSED:
            self._access_fault()
        elif hit == G.FP:
            self._fault("floating-point instruction with the FPU off (CPACR)", USAGEFAULT, NOCP)
        elif hit == G.DIVIDE:
            self._fault("division by zero", USAGEFAULT, DIVBYZERO)
        elif hit != G.SINGLE or g.armed(G.TRAP):
            self._fault(f"unaligned access to 0x{addr:08x}", USAGEFAULT, UNALIGNED)
        else:
            self.violation("memory", f"unaligned {pc:x}", f"unaligned access to a peripheral at "
                           f"0x{addr:08x}: what it does is not defined", pc=pc)
            if self.pc == pc:               # else it was done, in an IT block
                g.state.skip = pc
        return True

    def _cpu_error(self, e: UcError) -> None:
        """Unicorn cannot execute what is at the PC: raise the fault that it is."""
        if self.guard and self.guard.state.saved:       # made to fail by the guard, or after a refused access
            self._checked()
            return
        self.fault = f"{e} at pc=0x{self.pc:08x}"
        log.error("emulation error: %s", self.fault)
        if self.fault_policy == "stop":
            self.stop_reason = "error: " + self.fault
            self._stop = True
        elif e.errno == UC_ERR_INSN_INVALID:
            self._undefined()
        elif self._fetch_error is not None:
            addr, self._fetch_error = self._fetch_error, None
            self._fault(f"instruction fetch from unmapped 0x{addr:08x}", BUSFAULT, IBUSERR)
        elif self._bus_error is not None:
            self._access_fault()
        else:
            self._fault(str(e))

    def _access_fault(self) -> None:
        # a store that goes through the write buffer is reported late on the chip, without an address
        nv = self.nvic
        nv.bfar, self._bus_error = self._bus_error, None
        self._fault(f"bus error at 0x{nv.bfar:08x}", BUSFAULT, BFARVALID | PRECISERR)

    def _on_unmapped(self, uc, access, addr, size, value, _ud):
        if self.guard and self.guard.state.saved:       # see _cpu_error
            return False
        page = addr & ~0xFFF
        if self.strict:
            self._bus_error = addr
            what = "write to" if access == 20 else "read of"
            self.violation("memory", f"{what} {addr:x}", f"{what} 0x{addr:08x}, where there is no memory")
            return False
        if page in self.auto_pages:
            return True
        if not (0x20000000 <= addr < 0x40000000 or 0x60000000 <= addr < 0xA0000000 or addr < 0x20000000):
            log.warning("bus error: %s 0x%08x at pc=0x%08x", "write" if access == 20 else "read", addr, self.pc)
        else:
            log.warning("access to unmapped 0x%08x at pc=0x%08x -> mapping zero page", addr, self.pc)
        try:
            uc.mem_map(page, 0x1000)
            self.auto_pages[page] = {
                "kind": "memory", "address": addr, "access": "write" if access == 20 else "read",
                "value": value & 0xFFFFFFFF if access == 20 else 0, "pc": self.pc,
                "t": round(self.clock.seconds, 6)}
            self._event("unmapped", f"{'write to' if access == 20 else 'read of'} unmapped 0x{addr:08x}")
        except UcError:
            return False
        return True

    def _on_fetch_unmapped(self, uc, access, addr, size, value, _ud):
        if self.guard and self.guard.state.saved:       # see _cpu_error
            return False
        if addr >= 0xFFFFFF00:
            # bx lr with EXC_RETURN while unicorn did not see handler mode
            self._exception_return(addr | 1)
            return True
        if self.strict:
            self.violation("memory", f"fetch {addr:x}", f"instruction fetch from 0x{addr:08x}, where there is no "
                           f"memory (lr=0x{self.reg('LR'):08x})")
        self._fetch_error = addr
        return False

    # -------------------------------------------------------------- run loop
    def preempt_check(self, exc: Optional[int]) -> None:
        """Called while emulating when something became pending: if it can
        preempt the running code, stop at the next instruction boundary so
        it is taken right away (RTOS yields rely on this)."""
        if self._early:
            return
        # stop both when the exception can preempt now and when it is masked:
        # in the latter case the run loop steps to the instruction that
        # unmasks it
        # We are inside an MMIO callback.  Unicorn stops with PC still on the
        # accessing instruction even though the access already happened, so
        # only stop on stores (and step over them afterwards); a load would
        # have to be re-executed, which repeats its side effects.
        pc = self.rr(A.UC_ARM_REG_PC)
        size = self._store_size(pc)
        if size:
            self._early = True
            self._early_pc = (pc, size)
            self.uc.emu_stop()

    def _time(self, cpu: int) -> int:
        """The clock's cycles in which the CPU does this many of its own."""
        return cpu if self.cpu_speed == 100 else int(cpu * 100 / self.cpu_speed)

    def now(self) -> int:
        """The clock's cycles, from inside a peripheral access including those
        of the running slice, which :attr:`clock` gets at its end."""
        if not (self.running or self.stepping):
            return self.clock.cycles
        return self.clock.cycles + self._time(self.counter.total()) - self._time(self._slice_from)

    def begin_slice(self) -> None:
        """The CPU is about to run: :meth:`end_slice` takes the time over."""
        self._slice_from, self._insns_from = self.counter.total(), self.counter.insns

    def end_slice(self) -> None:
        if self._early and not self.guard:
            self.counter.stopped_early()
        took = self._time(self.counter.total()) - self._time(self._slice_from)
        if self.counter.insns == self._insns_from:      # nothing ran: time must go on all the same
            took = max(1, took)
        self.clock.advance(took)
        self.busy_cycles += took

    def charge(self, cycles: int) -> None:
        """The CPU spends ``cycles`` of its own on something else than an instruction."""
        if self.running or self.stepping:       # the slice has them
            self.counter.add(cycles)
            return
        t = self._time(self.counter.total())
        self.counter.add(cycles)
        took = self._time(self.counter.total()) - t
        self.clock.advance(took)
        self.busy_cycles += took

    def cpu_load(self) -> dict:
        """How busy the CPU was since the last :meth:`reset_cpu_load` or the start: ``load``, the share of
        time in which it was not asleep (WFI, WFE, or an idle or wait loop that marsemu knows; a loop that it
        doesn't know counts as work), ``seconds``, ``cycles_per_instruction``, and ``interrupts`` by name:
        ``count``, ``load`` (the share spent in the handler itself, without others that interrupted it),
        ``longest_run_us`` (from its entry to its return, with those others) and ``longest_wait_us`` (from
        when it was pending and enabled to its entry)."""
        t0, busy0, cpu0, insns0 = self._load_from
        t, us = max(1, self.clock.cycles - t0), 1e6 / self.clock.hz
        nv, insns = self.nvic, self.counter.insns - insns0
        nv.count_own()
        return {"load": (self.busy_cycles - busy0) / t, "seconds": t / self.clock.hz,
                "cycles_per_instruction": (self.counter.total() - cpu0) / insns if insns else 0.0,
                "interrupts": {nv.name_of(e): {
                    "count": u.count, "load": u.own / t, "longest_run_us": u.run * us, "longest_wait_us": u.wait * us}
                    for e, u in sorted(nv.usage.items())}}

    def reset_cpu_load(self) -> None:
        """:meth:`cpu_load` starts anew, e.g. once the firmware has started up."""
        self._load_from = self.clock.cycles, self.busy_cycles, self.counter.total(), self.counter.insns
        self.nvic.reset_usage()

    def flash_busy(self, cycles: int, lo: int, hi: int) -> int:
        """The flash from offset ``lo`` to ``hi`` cannot be read for ``cycles``
        from now, so the CPU stands still while it runs from there: it takes no
        interrupt either, everything else goes on.  Returns when that ends."""
        start = max(self.now(), self._flash_until)
        self._flash_until, self._flash_range = start + cycles, (lo, hi)
        self._stop_after_store()
        return self._flash_until

    def _stop_after_store(self) -> None:
        if self.running and not self._early:
            pc = self.rr(A.UC_ARM_REG_PC)
            self._early, self._early_pc = True, (pc, self._store_size(pc))
            self.uc.emu_stop()

    def due_at(self, when: int) -> None:
        """The running code's store has brought an event forward to ``when``: the slice may not run past it."""
        if when < self.clock.cycles + self.slice_cycles:
            self._stop_after_store()

    def power_cut(self, seed: int = 0) -> bool:
        """The supply goes now.  A flash operation under way stays half done
        (which bits had changed is random).  Returns whether there was one;
        go on with a new machine, or emulator, on this one's flash."""
        self.stop("power cut")
        return self.bus.get("FLASH").tear(seed)

    def flash_held(self, cycles: int) -> bool:
        """Whether a flash operation held the CPU within the last ``cycles``."""
        return 0 < self._held_until and self.clock.cycles - self._held_until < cycles

    def _held_by_flash(self) -> bool:
        if self.clock.cycles >= self._flash_until:
            return False
        off, (lo, hi) = self.pc, self._flash_range
        in_sram = self._at_zero_sram and off < self.flash_base
        off -= self.flash_base if off >= self.flash_base else 0
        if in_sram or not lo <= off < hi:
            return False
        self._held_until = self._flash_until
        return True

    def clock_period(self, cpu: int) -> float:
        """The clock's cycles that ``cpu`` of the CPU's (see :attr:`cpu_speed`) take, not rounded."""
        return cpu if self.cpu_speed == 100 else cpu * 100 / self.cpu_speed

    def skip_loop(self, period: float, turns: int, counter=None, words: tuple = ()) -> None:
        """The running code, at the load of a register without read side
        effects, would do nothing for ``turns`` turns of ``period`` cycles but
        count down register number ``counter`` (of :data:`ALL_REGS`; or several, a
        tuple), if any, and the ``words`` of RAM at these addresses: the CPU
        sleeps instead, and the counters get what the turns take off.  An interrupt
        that is masked, or not urgent enough for the running handler, doesn't end that."""
        if turns > 0 and self.running and not self._early:
            self.stall(math.ceil(turns * period), load=True)
            regs = counter if isinstance(counter, tuple) else () if counter is None else (counter,)
            self._skip = (self.now(), period, turns, regs, words)

    def _end_skip(self) -> None:
        (start, period, turns, regs, words), self._skip = self._skip, None
        turns = int(min(turns, max(0, self.clock.cycles - start) // period))
        if turns:
            for i in regs:
                self.rw(ALL_REGS[i], self.rr(ALL_REGS[i]) - turns & 0xFFFFFFFF)
            for a in words:
                self.w32(a, self.r32(a) - turns & 0xFFFFFFFF)

    def stall(self, cycles: int, load: bool = False) -> None:
        """The running code waits ``cycles`` for a peripheral (a polled bus
        transfer that the model completes at once).  Called from an MMIO store:
        the CPU sleeps until then, an interrupt wakes it early, so polling
        loops cost neither wall time nor a distorted poll rate.  ``load``:
        from the load of a register without read side effects instead, which
        is executed again after the wait; an interrupt ends that wait for good."""
        if not self.running or self._early or cycles <= 0:
            return
        pc = self.rr(A.UC_ARM_REG_PC)
        size = 0 if load else self._store_size(pc)
        if not size and not load:
            return
        self._early = True
        self._early_pc = (pc, size)
        self._stall_req = True
        # interrupts run during the wait; returning to this context waits on
        self._stall_until = 0 if load else self.now() + cycles
        self._stall_sp = self.rr(A.UC_ARM_REG_SP)
        self._stall_ev = self.clock.at(self.now() + cycles, self._stall_end, "stall")
        self.uc.emu_stop()

    def _stall_end(self) -> None:
        self._stall_until = 0
        if self._skip:
            self._end_skip()
            self._sleeping = False
        if self._stalled:
            self._stalled = False
            self._sleeping = False

    def _store_size(self, pc: int) -> int:
        """Size of the store instruction at ``pc`` (0 if it is not a store)."""
        try:
            hw = struct.unpack("<H", self.read(pc, 2))[0]
        except UcError:
            return 0
        if (hw >> 11) in (0x1D, 0x1E, 0x1F):  # 32-bit Thumb-2
            # STR{B,H} (imm/reg): 1111 1000 xxx0 ; STM/STMDB/PUSH.W: 1110 100x x0x0
            if (hw & 0xFE10) == 0xF800:
                return 4
            if (hw & 0xFE50) == 0xE800 and (hw & 0x0010) == 0:
                return 4
            if (hw & 0xFE50) == 0xE840 and (hw & 0x0010) == 0:  # STRD/STREX
                return 4
            return 0
        top5 = hw >> 11
        if top5 in (0x0C, 0x0E, 0x10, 0x12):  # STR/STRB/STRH/STR(sp) imm
            return 2
        if (hw >> 9) in (0x28, 0x29, 0x2A):  # STR/STRH/STRB reg
            return 2
        if (hw >> 11) == 0x18 or (hw & 0xFE00) == 0xB400:  # STMIA / PUSH
            return 2
        return 0

    def _step_over_store(self, pc: int, size: int) -> None:
        """Continue after a store that already reached its peripheral.  A
        store-exclusive also reports success (0) in its status register, which
        the stopped instruction did not get to write; without it, the
        LDREX/STREX loops of HAL's atomic register updates store a second time
        after the interrupt, e.g. re-enable a UART's transmit interrupt that
        the handler has just turned off."""
        if size == 4:
            hw, hw2 = struct.unpack("<HH", self.read(pc, 4))
            rd = None
            if hw & 0xFFF0 == 0xE840:                              # STREX Rd, Rt, [Rn, #imm]
                rd = hw2 >> 8 & 0xF
            elif hw & 0xFFF0 == 0xE8C0 and hw2 & 0x0FE0 == 0x0F40:   # STREXB/STREXH Rd, Rt, [Rn]
                rd = hw2 & 0xF
            if rd is not None and rd < 13:
                self.rw(A.UC_ARM_REG_R0 + rd, 0)
        self.rw(A.UC_ARM_REG_PC, (pc + size) | 1)

    def install_unmask_exits(self, image: bytes, base: int) -> int:
        """Stop right *before* every ``cpsie i`` / ``msr primask|basepri|faultmask``.

        These instructions can unmask an interrupt that is already pending
        (e.g. a FreeRTOS yield requested inside a critical section) which the
        hardware takes immediately afterwards.  They are emulated in Python
        (see :meth:`_emulate_unmask`) and the interrupt is taken on the spot.
        Unicorn "exits" cost nothing until they are hit, unlike code hooks.
        """
        table = {}
        for hit in UNMASK.finditer(image, 0, len(image) & ~1):
            off = hit.start()
            if off & 1:
                continue
            if hit[1] == b"\x62\xb6":      # cpsie i
                table[base + off] = ("cpsie", 0, 2)
            else:                           # msr primask|basepri|basepri_max|faultmask, rn
                table[base + off] = (("primask", "basepri", "basepri_max", "faultmask")[hit[1][2] - 0x10],
                                     hit[1][0] & 0xF, 4)
        if not self.counter.ok:
            return 0
        self._unmask_image = (base, bytes(image))
        if not table and not self.unmask_table:
            return 0
        self.unmask_table = table
        self.uc.ctl_exits_enabled(True)
        self.uc.ctl_set_exits(sorted(table))
        self.uc.ctl_exits_enabled(False)
        self.uc.ctl_flush_tb()
        self._exits_on = False
        log.debug("%d unmask exits", len(table))
        return len(table)

    def _rescan_unmask_exits(self) -> None:
        """A bootloader may have replaced the program: exits found in the old
        one would skip instructions of the new one."""
        base, old = self._unmask_image
        if old:
            room = self.flash_base + self.flash_size - base
            # to the end of the flash: the new program can be longer
            code = bytes(self.uc.mem_read(base, room if 0 < room <= self.flash_size else len(old)))
            if code[:len(old)] != old or code[len(old):].strip(b"\xff"):
                self.install_unmask_exits(code, base)

    def _set_exits(self, on: bool) -> None:
        """Exits are checked when code is translated, so switching them on or
        off needs a translation-cache flush; it only happens around long
        critical sections."""
        if on != self._exits_on and self.unmask_table:
            self.uc.ctl_exits_enabled(on)
            self.uc.ctl_flush_tb()
            self._exits_on = on
            self.exit_toggles += 1
            if not on:
                self._exits_off_at = self.clock.cycles
                t0, h0 = self._exits_on_at
                dt = self.clock.cycles - t0
                if dt > 0:
                    # unmask hits per virtual second while exits were on
                    self._exit_hit_rate = (self.unmask_hits - h0) * self.clock.hz / dt

    def _masked_pending(self) -> bool:
        return bool(self.nvic.pend_set) and self.nvic.best_pending(self._exec_priority()) is None

    def _step_until_unmasked(self, max_steps: int = 48) -> bool:
        """Single-step while an interrupt is pending but masked, taking it the
        instruction after it becomes unmasked.  Returns False if the critical
        section is longer than ``max_steps`` (caller then uses exits)."""
        PC = A.UC_ARM_REG_PC
        for _ in range(max_steps):
            pc = self.rr(PC)
            if pc in self.unmask_table:
                self._emulate_unmask(pc)
            else:
                self._early = False
                self.begin_slice()
                self.running = True
                try:
                    self.counter.start(pc | 1, 0 if self._exits_on else 1, 1)
                except UcError as e:
                    self.running = False
                    self.end_slice()
                    self._cpu_error(e)
                    return True
                self.running = False
                self.end_slice()
                if self._checked():
                    return True
                if self._early and self._early_pc and self.rr(PC) == self._early_pc[0]:
                    self._step_over_store(*self._early_pc)
                self._early_pc = None
                self._remap_zero()
                if self._stop or self._reset_req or self._sleeping or self._locked:
                    return True
                if self._skip:
                    self._stall_req = False
                    return True
            nxt = self.nvic.best_pending(self._exec_priority()) if self.nvic.pend_set else None
            if nxt is not None:
                self._take(nxt, self.rr(PC))
                return True
            if not self.nvic.pend_set:
                return True
        return False

    def _emulate_unmask(self, pc: int) -> None:
        kind, rn, size = self.unmask_table[pc]
        self.begin_slice()
        self.counter.add_emulated(pc, size, self.nvic.CPS if kind == "cpsie" else self.nvic.MSR)
        self.end_slice()
        if self.rr(A.UC_ARM_REG_XPSR) & 0x0600FC00:
            # inside an IT block: rare; the condition is ignored
            log.debug("msr/cpsie inside IT block at 0x%08x", pc)
        if kind == "cpsie":                 # (Unicorn drops these writes for unprivileged code, as the chip)
            self.rw(A.UC_ARM_REG_PRIMASK, 0)
        else:
            v = self.rr(A.UC_ARM_REG_R0 + rn) if rn < 13 else (self.rr(A.UC_ARM_REG_SP) if rn == 13 else self.rr(A.UC_ARM_REG_LR))
            if kind == "primask":
                self.rw(A.UC_ARM_REG_PRIMASK, v & 1)
            elif kind == "faultmask":
                self.rw(A.UC_ARM_REG_FAULTMASK, v & 1)
            elif kind == "basepri":
                self.rw(A.UC_ARM_REG_BASEPRI, v & 0xFF)
            else:  # basepri_max only raises
                cur = self.rr(A.UC_ARM_REG_BASEPRI)
                if v & 0xFF and (cur == 0 or (v & 0xFF) < cur):
                    self.rw(A.UC_ARM_REG_BASEPRI, v & 0xFF)
        self.rw(A.UC_ARM_REG_PC, (pc + size) | 1)
        self.unmask_hits += 1

    def _check_interrupts(self) -> None:
        if not self.nvic.pend_set:
            return
        nxt = self.nvic.best_pending(self._exec_priority())
        if nxt is not None:
            self._take(nxt, self.pc)

    def run(self, seconds: Optional[float] = None, cycles: Optional[int] = None,
            until: Optional[Callable[[], bool]] = None) -> str:
        """Run until the time budget is used up, ``until()`` is true or stop()."""
        end = None
        if seconds is not None:
            end = self.clock.cycles + int(seconds * self.clock.hz)
        if cycles is not None:
            end = self.clock.cycles + cycles
        self._stop = False
        self.stop_reason = None
        clock = self.clock
        uc = self.uc
        counter = self.counter
        PC = A.UC_ARM_REG_PC
        while not self._stop:
            if self._reset_req:
                why, self._reset_req = self._reset_req, None
                log.warning("system reset (%s) at t=%.3fs", why, clock.seconds)
                self.last_reset = why
                self._event("reset", why)
                self.reset(why)
            clock.run_due()
            for h in self.slice_hooks:
                h()
            if until is not None and until():
                self.stop_reason = "condition"
                break
            if end is not None and clock.cycles >= end:
                self.stop_reason = "time"
                break
            if self._locked:
                # locked up: only time passes, until the watchdog resets the chip
                if self._reset_req:
                    continue
                target = clock.next_deadline()
                if target is None or not self._watchdog_running():
                    self.stop_reason = self._locked
                    break
                if end is not None:
                    target = min(target, end)
                clock.cycles = max(clock.cycles + 1, target)
                continue
            held = self._flash_until and self._held_by_flash()
            if not held:
                self._check_interrupts()
                if self._stop:
                    break
                if self._locked:
                    continue
                held = self._flash_until and self._held_by_flash()
            nd = clock.next_deadline()
            if held:
                target = min(self._flash_until, nd if nd is not None else self._flash_until)
                t, clock.cycles = clock.cycles, max(clock.cycles + 1, target if end is None else min(target, end))
                self.busy_cycles += clock.cycles - t
                continue
            if self._skip:
                self._sleeping = True       # also with an interrupt pending that can't be taken now
                self._stall_req = False
            if self._sleeping:
                # WFI: jump to the next timed event (or end of budget)
                target = nd if nd is not None else end
                if target is None:
                    self.stop_reason = "deadlock (WFI with nothing scheduled)"
                    break
                if end is not None:
                    target = min(target, end)
                t, clock.cycles = clock.cycles, max(clock.cycles + 1, target)
                if self._skip or self._stalled:         # the chip's CPU runs on, in its polling loop
                    self.busy_cycles += clock.cycles - t
                continue
            budget = self.slice_cycles
            if nd is not None:
                budget = min(budget, max(1, nd - clock.cycles))
            if end is not None:
                budget = min(budget, max(1, end - clock.cycles))
            pc = self.rr(PC)
            table = self.unmask_table       # a reset may have replaced it
            if pc in table:
                self._emulate_unmask(pc)
                continue
            if table:
                if self.keep_exits and not self._exits_on:
                    self._set_exits(True)
                masked = self._masked_pending()
                if masked:
                    if not self._exits_on:
                        if self._step_until_unmasked():
                            continue
                        # long critical section; if this keeps happening, keep
                        # exits on for a while instead of flushing every time
                        en = self._exits_enables
                        en.append(clock.cycles)
                        while en and clock.cycles - en[0] > 2 * self._exits_hold:
                            en.popleft()
                        # sticky only pays off when the firmware rarely hits an
                        # unmask instruction (each hit costs a restart)
                        self._exits_sticky = len(en) >= 10 and self._exit_hit_rate < 2000
                        self._exits_on_at = (clock.cycles, self.unmask_hits)
                        self._set_exits(True)
                        pc = self.rr(PC)
                        if pc in table:
                            continue
                    # exits on: run normally, the unmask instruction stops us
                    self._exits_busy = clock.cycles
                if self._exits_on and self._exits_sticky and clock.cycles - self._exits_on_at[0] > self._exits_hold:
                    # re-measure while sticky: when the firmware hits unmask
                    # instructions often, stopping at each costs more than
                    # the occasional flush
                    t0, h0 = self._exits_on_at
                    self._exit_hit_rate = (self.unmask_hits - h0) * clock.hz / (clock.cycles - t0)
                    self._exits_on_at = (clock.cycles, self.unmask_hits)
                    if self._exit_hit_rate >= 2000:
                        self._exits_sticky = False
                if self._exits_on and not masked and not self.keep_exits and clock.cycles - self._exits_busy > (
                        self._exits_hold if self._exits_sticky else 0):
                    # firmware with frequent long critical sections would make
                    # us flush the translation cache constantly: switch off
                    # only after a quiet period
                    self._set_exits(False)
            # inner loop: keep emulating through unmask exits while nothing
            # else needs attention (no events due, nothing pending)
            stop_at = clock.cycles + budget
            while True:
                self._early = False
                self._idle_stop = False
                self.begin_slice()
                self.running = True
                try:
                    counter.start(pc | 1, 0 if self._exits_on else 1,
                                  budget if self.cpu_speed == 100 else max(1, int(budget * self.cpu_speed / 100)))
                except UcError as e:
                    self.running = False
                    self.end_slice()
                    self._cpu_error(e)
                    break
                self.running = False
                self.end_slice()
                if self._checked():
                    break
                if self._locked or counter.expired and not self._early:     # early: a store may have to be stepped over
                    break
                # stopped early: find out why
                npc = self.rr(PC)
                if self._early:
                    self.early_stops += 1
                    if self._early_pc and npc == self._early_pc[0]:
                        # the store already happened: step over it
                        self._step_over_store(*self._early_pc)
                    self._early_pc = None
                    self._remap_zero()
                    if self._stall_req:
                        self._stall_req = False
                        if not self.nvic.pend_set and not self._stop and not self._reset_req and not self._skip:
                            self._sleeping = self._stalled = True
                    break
                if npc in table:
                    self._emulate_unmask(npc)
                    budget = stop_at - clock.cycles
                    if budget <= 0 or self._stop or self._reset_req or self.nvic.pend_set:
                        break
                    pc = self.rr(PC)
                    continue
                if self._stall_resume:
                    self._stall_resume = False
                    if self._stall_until and not self.nvic.pend_set and not self._stop and not self._reset_req:
                        self._sleeping = self._stalled = True
                    break
                if self._idle_stop:
                    self._idle_stop = False
                    if not self.nvic.pend_set and not self._stop and not self._reset_req:
                        self._sleeping = True
                        self.idle_sleeps += 1
                    break
                if not self._stop and not self._reset_req:
                    # WFI/WFE stop emulation with PC after the instruction
                    try:
                        prev = struct.unpack("<H", self.read(npc - 2, 2))[0]
                    except UcError:
                        prev = 0
                    if prev in (0xBF30, 0xBF20):
                        if self.nvic.scr & 4:
                            stop = getattr(self.bus.peripherals.get("PWR"), "deep_sleep", None)
                            if not (stop and stop()) and self.strict:
                                self.violation("power", "deep sleep", "WFI or WFE with SLEEPDEEP set: marsemu knows no "
                                               + ("STANDBY" if stop else "STOP or STANDBY") + " mode here and only sleeps")
                        if not self.nvic.pend_set:
                            self._sleeping = True
                break
        if is_halt(self.stop_reason):
            self._event("halt", self.stop_reason)
        return self.stop_reason or "stopped"
