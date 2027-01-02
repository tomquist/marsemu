"""Cortex-M4 private peripheral bus: NVIC, SCB, SysTick, DWT, ITM, FPU, DBGMCU.

Unicorn ships the Cortex-M CPU core of QEMU but none of its system devices,
so the whole exception controller lives here.  The actual stacking and
unstacking of exception frames is done by :mod:`marsemu.core.machine`.
"""
from __future__ import annotations

import logging

from . import guard as G
from .bus import Peripheral

log = logging.getLogger("emu.nvic")

# exception numbers
NMI, HARDFAULT, MEMMANAGE, BUSFAULT, USAGEFAULT = 2, 3, 4, 5, 6
SVCALL, DEBUGMON, PENDSV, SYSTICK = 11, 12, 14, 15
EXC_NAMES = {1: "Reset", 2: "NMI", 3: "HardFault", 4: "MemManage", 5: "BusFault", 6: "UsageFault",
             11: "SVCall", 12: "DebugMon", 14: "PendSV", 15: "SysTick"}

NUM_EXC = 16 + 128


class Nvic(Peripheral):
    size = 0x100000  # 0xE0000000 .. 0xE00FFFFF

    def __init__(self, machine, base=0xE0000000):
        #: exception -> how long its handler ran and waited (see :meth:`Machine.cpu_load`)
        self.usage: dict[int, Usage] = {}
        super().__init__(machine, "PPB", base)
        self.irq_names: dict[int, str] = {}
        #: SYST_CALIB, if the chip's is known
        self.st_calib: int | None = None
        #: MPU_TYPE: 8 regions, as on a Cortex-M4 that has the MPU
        self.mpu_type = 0x800
        self.reset()

    # ------------------------------------------------------------------ state
    def reset(self):
        for e in reversed(getattr(self, "active", [])[:]):
            self.left(e)                # the reset ends its run
        super().reset()
        self.enabled = [False] * NUM_EXC
        for e in (NMI, HARDFAULT, SVCALL, PENDSV, SYSTICK, DEBUGMON):
            self.enabled[e] = True
        self.pending = _Pending(self)
        self.active: list[int] = []  # stack of active exception numbers
        self.prio = [0] * NUM_EXC
        self.prio[1], self.prio[2], self.prio[3] = -3, -2, -1
        self.prigroup = 0
        self.vtor = 0
        self.shcsr = 0
        self.ccr = 0x200
        self.cpacr = 0
        self.fpccr = 0xC0000000                 # ASPEN, LSPEN
        self.cfsr = 0
        self.bfar = 0
        self.cyc_0 = 0
        self.hfsr = 0
        self.scr = 0
        # SysTick
        if getattr(self, "st_event", None):
            self.st_event.cancel()  # else the old tick chain runs on after a reset
        self.st_ctrl = 0
        self.st_load = 0
        self.st_top = 0           # what it last started from
        self.st_held = 0          # the count while it is off
        self.st_event = None
        self.st_countflag = False
        self.dwt_ctrl = 0x40000000
        self.demcr = 0
        self.itm_buf = bytearray()
        self.irq_count = [0] * NUM_EXC
        self._began: list[int] = []             # when the active ones were entered
        self._mark = 0                          # up to when Usage.own is counted
        self.arm_guard()

    #: bits of a priority that the core has
    PRIO_BITS = 0xF0
    cpuid = 0x410FC241
    #: a Cortex-M0: no unaligned access, no FPU, no VTOR, four priorities (ARMv6-M manual)
    m0 = False

    # -- cycles that are not an instruction's: Cortex-M4 TRM, 3.9.2; without wait states
    ENTRY, RETURN, TAIL_CHAIN = 12, 10, 6
    #: with FP registers in the frame that are stored or loaded
    ENTRY_FP, RETURN_FP = 29, 27
    #: CPSIE and MSR, which the run loop does: 1 or 2 (table 3-1)
    CPS, MSR = 1, 2

    def be_cortex_m0(self) -> None:
        self.m0, self.cpuid, self.PRIO_BITS = True, 0x410CC200, 0xC0
        # the entry is ARM's figure for the core; its TRM has none for the others, see docs/internals.md
        self.ENTRY, self.RETURN, self.TAIL_CHAIN, self.CPS, self.MSR = 16, 12, 6, 1, 4
        if self.m.guard:
            self.m.guard.cortex_m0(True)
        self.arm_guard()

    # ------------------------------------------- checks of the instructions
    def arm_guard(self) -> None:
        """Have the instructions checked for the traps that the CCR turns on, and in strict mode
        for what always faults."""
        g = self.m.guard
        if g is None:
            return
        strict = self.m.strict
        trap = bool(self.ccr & 8) or strict and self.m0         # CCR.UNALIGN_TRP
        fpu_off = strict and not self.cpacr >> 20 & 3
        g.arm(G.DIVIDE, bool(self.ccr & 16))                    # CCR.DIV_0_TRP
        g.arm(G.TRAP, trap)
        g.arm(G.SINGLE | G.EXCLUSIVE, strict or trap)
        g.arm(G.MULTI, strict)
        g.arm(G.CONTROL, strict and not isinstance(self.m.bus.pages.get(self.base), _Privileged))
        g.arm(G.LAZY, bool(self.fpccr & 1) and g.armed(G.LAZY))
        g.arm(G.FP_OFF, fpu_off)
        g.arm(G.FP, fpu_off or g.armed(G.LAZY))

    def guard_privilege(self) -> None:
        """The firmware uses unprivileged code: from now on its accesses to system registers are bus errors."""
        gate = _Privileged(self)
        for a, p in self.m.bus.pages.items():
            if p is self:
                self.m.bus.pages[a] = gate
        self.m.bus.forget_routes()
        self.arm_guard()

    def fp_stacked(self, addr: int, thread: bool, user: bool) -> None:
        """Exception entry reserved the room for the FP registers at ``addr``.  They are stored there at
        once; with lazy stacking (strict mode only) FPCCR.LSPACT stays set until the first FP instruction."""
        g = self.m.guard
        if not self.fpccr & 1 << 30 or g is None:
            return
        g.state.lazy = 1                        # when they are stored it takes its time
        if not self.m.strict:
            return
        prio = self.m._exec_priority()
        above = [self.enabled[e] and prio > self.group_prio(self.prio[e]) for e in (BUSFAULT, MEMMANAGE)]
        self.fpccr = (self.fpccr & 0xC0000000 | above[0] << 6 | above[1] << 5 | (prio > -1) << 4 | thread << 3 |
                      user << 1 | 1)
        self.regs[0xE000EF38 - self.base] = addr & ~7
        g.arm(G.LAZY | G.FP)

    def fp_loaded(self) -> bool:
        """Whether a return loads the FP registers from the frame, which takes time: not if they were never stored."""
        g = self.m.guard
        if g is None or not g.state.lazy:
            return True
        g.state.lazy = 0
        return False

    def fp_unstacked(self) -> bool:
        """Whether the FP registers are to be left alone at a return with an extended frame: no
        instruction touched them since the entry, so the core does not load them.  A context switch that
        forgets them shows here."""
        g = self.m.guard
        lazy = g is not None and g.armed(G.LAZY)
        self.fpccr &= ~1
        if lazy:
            self.arm_guard()
        return lazy

    def name_of(self, exc: int) -> str:
        if exc < 16:
            return EXC_NAMES.get(exc, f"EXC{exc}")
        return self.irq_names.get(exc - 16, f"IRQ{exc - 16}")

    # ------------------------------------------------------------ how long handlers run
    def count_own(self) -> int:
        """The running handler gets its time up to now."""
        now = self.m.now()
        if self.active and self.active[-1] in self.usage:
            self.usage[self.active[-1]].own += now - self._mark
        self._mark = now
        return now

    def reset_usage(self) -> None:
        self.count_own()
        self.usage = {e: Usage() for e in self.active}

    def entered(self, exc: int) -> None:
        now = self.count_own()
        u = self.usage.get(exc) or self.usage.setdefault(exc, Usage())
        u.count += 1
        u.wait = max(u.wait, now - self.pending.since.pop(exc, now))
        self.pending[exc] = False
        self.active.append(exc)
        self._began.append(now)
        self.irq_count[exc] += 1

    def left(self, exc: int) -> None:
        now = self.count_own()
        i = self.active.index(exc)
        del self.active[i]
        u = self.usage.get(exc)
        if i < len(self._began):
            began = self._began.pop(i)
            if u is not None:
                u.run = max(u.run, now - began)

    # ------------------------------------------------------------ priorities
    def group_prio(self, p: int) -> int:
        if p < 0:
            return p
        mask = (~((1 << (self.prigroup + 1)) - 1)) & 0xFF
        return p & mask

    def exec_priority(self, primask: int, basepri: int, faultmask: int) -> int:
        prio = 256
        for e in self.active:
            prio = min(prio, self.group_prio(self.prio[e]))
        if basepri & 0xFF:
            prio = min(prio, self.group_prio(basepri & 0xFF))
        if primask & 1:
            prio = min(prio, 0)
        if faultmask & 1:
            prio = min(prio, -1)
        return prio

    def set_pending(self, exc: int) -> None:
        self.pending[exc] = True
        self.m.wake()
        if self.m.running and self.enabled[exc]:
            self.m.preempt_check(exc)

    def clear_pending(self, exc: int) -> None:
        self.pending[exc] = False

    @property
    def pend_set(self):
        """Set of exceptions that are pending *and* enabled."""
        return [e for e in self.pending.s if self.enabled[e]] if self.pending.s else ()

    def best_pending(self, exec_prio: int):
        best = None
        bp = 1 << 30
        for e in self.pending.s:
            if self.enabled[e]:
                p = self.prio[e]
                if p < bp or (p == bp and e < best):
                    best, bp = e, p
        if best is None:
            return None
        if self.group_prio(bp) < exec_prio:
            return best
        return None

    def any_pending(self) -> bool:
        return bool(self.pend_set)

    # --------------------------------------------------------------- SysTick
    def _st_div(self) -> int:
        return 1 if self.st_ctrl & 4 else 8     # external reference clock = HCLK/8

    def _st_restart(self, count: int = 0) -> None:
        """Go on from ``count`` (0: from LOAD, at the next tick), or hold it if the counter is
        off.  LOAD is taken over at the tick after 0 only, and reaching 0 raises the
        interrupt (ARMv7-M manual, SysTick operation; from memory)."""
        if self.st_event:
            self.st_event.cancel()
            self.st_event = None
        self.st_held = count
        if self.st_ctrl & 1 and (self.st_load or count):
            self.st_top = count or self.st_load
            self.st_event = self.m.clock.at(self.m.now() + (count or self.st_load + 1) * self._st_div(), self._st_fire,
                                            "systick")
            self.m.due_at(self.st_event.when)

    def _st_fire(self) -> None:
        ev = self.st_event
        if ev is None or ev.when > self.m.clock.cycles or not self.st_ctrl & 1:
            return      # scheduled before a reset or a restart: not the running counter's event
        self.st_countflag = True
        if self.st_ctrl & 2:
            self.set_pending(SYSTICK)
        self.st_top = self.st_load
        self.st_event = self.m.clock.at(ev.when + (self.st_load + 1) * self._st_div(), self._st_fire,
                                        "systick") if self.st_load else None

    def _st_left(self) -> int:
        """Ticks until the running counter reaches 0; more than ``st_top`` while it is at 0, before the reload."""
        return -((self.m.now() - self.st_event.when) // self._st_div())

    def _st_val(self) -> int:
        if self.st_event is None:
            return self.st_held if not self.st_ctrl & 1 else 0
        left = self._st_left()
        return left if 0 < left <= self.st_top else 0       # one more: at 0, before the reload

    # -------------------------------------------------------------- registers
    def read32(self, off: int) -> int:
        a = self.base + off
        if a == 0xE000E010:
            v = self.st_ctrl | (0x10000 if self.st_countflag else 0)
            self.st_countflag = False
            return v
        if a == 0xE000E014:
            return self.st_load
        if a == 0xE000E018:
            return self._st_val()
        if a == 0xE000E01C:
            return self.st_calib if self.st_calib is not None else 0x40000000 | (self.m.clock.hz // 8 // 100)
        if 0xE000E100 <= a < 0xE000E180 or 0xE000E180 <= a < 0xE000E200:
            idx = ((a - 0xE000E100) % 0x80) // 4
            return self._bits(self.enabled, idx)
        if 0xE000E200 <= a < 0xE000E300:
            idx = ((a - 0xE000E200) % 0x80) // 4
            return self._bits(self.pending, idx)
        if 0xE000E300 <= a < 0xE000E380:
            idx = (a - 0xE000E300) // 4
            act = [False] * NUM_EXC
            for e in self.active:
                act[e] = True
            return self._bits(act, idx)
        if 0xE000E400 <= a < 0xE000E500:
            n = 16 + (a - 0xE000E400)
            return sum((self.prio[n + i] & 0xFF) << (8 * i) for i in range(4) if n + i < NUM_EXC)
        if a == 0xE000ED00:
            return self.cpuid
        if a == 0xE000ED04:
            return self._icsr()
        if a == 0xE000ED08:
            return self.vtor
        if a == 0xE000ED0C:
            return 0xFA050000 | (self.prigroup << 8)
        if a == 0xE000ED10:
            return self.scr
        if a == 0xE000ED14:
            return self.ccr
        if 0xE000ED18 <= a < 0xE000ED24:
            n = 4 + (a - 0xE000ED18)
            return sum((self.prio[n + i] & 0xFF) << (8 * i) for i in range(4))
        if a == 0xE000ED24:
            v = self.shcsr & 0x70000
            for e in self.active:
                v |= {4: 1, 5: 2, 6: 8, 11: 0x80, 12: 0x100, 14: 0x400, 15: 0x800}.get(e, 0)
            return v
        if a == 0xE000ED38:
            return self.bfar
        if a == 0xE000ED28:
            return self.cfsr
        if a == 0xE000ED2C:
            return self.hfsr
        if a == 0xE000ED88:
            return self.cpacr
        if a == 0xE000ED90:
            return self.mpu_type
        if a == 0xE000EF34:
            g = self.m.guard
            return self.fpccr if g is not None and g.armed(G.LAZY) else self.fpccr & ~1
        if a == 0xE000EDFC:
            return self.demcr
        if a == 0xE0001000:
            return self.dwt_ctrl
        if a == 0xE0001004:                         # DWT_CYCCNT; counts always
            return self.m.now() - self.cyc_0 & 0xFFFFFFFF
        if 0xE0000000 <= a < 0xE0000080:  # ITM stimulus ports: always ready
            return 1
        if a == 0xE0042000:  # DBGMCU IDCODE
            return self.m.idcode
        return self.regs.get(off, 0)

    def write32(self, off: int, v: int) -> None:
        a = self.base + off
        if a == 0xE000E010:
            if (v ^ self.st_ctrl) & 5:
                count = self._st_val()
                self.st_ctrl = v & 7
                self._st_restart(count)
            self.st_ctrl = v & 7
        elif a == 0xE000E014:
            at_0 = self.st_event is not None and self._st_left() > self.st_top
            self.st_load = v & 0xFFFFFF
            if at_0:                                # the coming tick takes the new value
                reload = self.st_event.when - self.st_top * self._st_div()
                self.st_event.cancel()
                self.st_top = self.st_load
                self.st_event = self.m.clock.at(reload + self.st_top * self._st_div(), self._st_fire,
                                                "systick") if self.st_load else None
                if self.st_event:
                    self.m.due_at(self.st_event.when)
            elif self.st_ctrl & 1 and self.st_event is None:
                self._st_restart()
        elif a == 0xE000E018:
            self.st_countflag = False
            self._st_restart()
        elif 0xE000E100 <= a < 0xE000E180:
            self._setbits(self.enabled, (a - 0xE000E100) // 4, v, True)
            for e in self.pending.s:
                if self.enabled[e]:
                    self.pending.since.setdefault(e, self.m.now())
            self.m.wake()
            if self.m.running and self.pending.s:
                self.m.preempt_check(None)
        elif 0xE000E180 <= a < 0xE000E200:
            self._setbits(self.enabled, (a - 0xE000E180) // 4, v, False)
            for e in self.pending.s:
                if not self.enabled[e]:
                    self.pending.since.pop(e, None)
        elif 0xE000E200 <= a < 0xE000E280:
            self._setbits(self.pending, (a - 0xE000E200) // 4, v, True)
            self.m.wake()
            if self.m.running and self.pend_set:
                self.m.preempt_check(None)
        elif 0xE000E280 <= a < 0xE000E300:
            self._setbits(self.pending, (a - 0xE000E280) // 4, v, False)
        elif 0xE000E400 <= a < 0xE000E500:
            n = 16 + (a - 0xE000E400)
            for i in range(4):
                if n + i < NUM_EXC:
                    self.prio[n + i] = (v >> (8 * i)) & self.PRIO_BITS
        elif a == 0xE000ED04:
            if v & (1 << 28):
                self.set_pending(PENDSV)
            if v & (1 << 27):
                self.pending[PENDSV] = False
            if v & (1 << 26):
                self.set_pending(SYSTICK)
            if v & (1 << 25):
                self.pending[SYSTICK] = False
            if v & (1 << 31):
                self.set_pending(NMI)
        elif a == 0xE000ED08:
            if self.m0:
                return
            self.vtor = v & 0xFFFFFF80
            log.info("VTOR = 0x%08x", self.vtor)
        elif a == 0xE000ED0C:
            if (v >> 16) == 0x05FA:
                self.prigroup = (v >> 8) & 7
                if v & 4:
                    log.warning("SYSRESETREQ from pc=0x%08x", self.m.pc)
                    self.m.request_reset("SYSRESETREQ")
        elif a == 0xE000ED10:
            self.scr = v
        elif a == 0xE000ED14:
            self.ccr = v & 0x31B
            self.arm_guard()
        elif 0xE000ED18 <= a < 0xE000ED24:
            n = 4 + (a - 0xE000ED18)
            for i in range(4):
                self.prio[n + i] = (v >> (8 * i)) & self.PRIO_BITS
        elif a == 0xE000ED24:
            self.shcsr = v
            for bit, e in ((16, 4), (17, 5), (18, 6)):
                self.enabled[e] = bool(v & (1 << bit))
        elif a == 0xE000ED28:
            self.cfsr &= ~v
        elif a == 0xE000ED2C:
            self.hfsr &= ~v
        elif a == 0xE000ED38:
            self.bfar = v
        elif a == 0xE000ED88:
            if self.m0:
                return
            self.cpacr = v & 0x00F00000                 # CP10 and CP11: the FPU
            self.arm_guard()
        elif a == 0xE000EF34:
            self.fpccr = v & 0xC000017B
            self.arm_guard()
        elif a == 0xE000EDFC:
            self.demcr = v
        elif a == 0xE000EF00:  # STIR
            self.set_pending(16 + (v & 0x1FF))
        elif a == 0xE0001000:
            self.dwt_ctrl = v
        elif a == 0xE0001004:
            self.cyc_0 = self.m.now() - v
        elif 0xE0000000 <= a < 0xE0000080:
            self._itm(v & 0xFF)
        else:
            if a == 0xE000ED94 and v & 1 and self.m.strict:
                self.m.violation("unmodelled", "MPU", "the MPU is turned on: marsemu checks no access against it")
            self.regs[off] = v

    def write(self, off: int, size: int, value: int) -> None:
        a = self.base + off
        # byte-addressed priority registers
        if size == 1 and (0xE000E400 <= a < 0xE000E500 or 0xE000ED18 <= a < 0xE000ED24):
            n = 16 + (a - 0xE000E400) if a < 0xE000E500 else 4 + (a - 0xE000ED18)
            if n < NUM_EXC:
                self.prio[n] = value & self.PRIO_BITS
            return
        if 0xE0000000 <= a < 0xE0000080:
            self._itm(value & 0xFF)
            return
        if size < 4 and (0xE000E400 <= a < 0xE000E500 or 0xE000ED10 <= a < 0xE000ED28 or
                         a & ~3 == 0xE000ED38):
            # priorities, SCR, CCR, SHCSR, BFAR: the rest of the word stays
            shift, mask = (off & 3) * 8, (1 << size * 8) - 1
            self.write32(off & ~3, self.read32(off & ~3) & ~(mask << shift) | (value & mask) << shift)
            return
        super().write(off, size, value)

    def peek(self, off: int) -> int:
        if self.base + off == 0xE000E010:           # reading SYST_CSR clears COUNTFLAG
            return self.st_ctrl | (0x10000 if self.st_countflag else 0)
        return self.read32(off)

    def snapshot(self) -> dict:
        """The core registers firmware uses, and the exceptions by name."""
        regs = {"SYST_CSR": self.st_ctrl | (0x10000 if self.st_countflag else 0), "SYST_RVR": self.st_load,
                "SYST_CVR": self._st_val(), "ICSR": self._icsr(), "VTOR": self.vtor,
                "AIRCR": 0xFA050000 | (self.prigroup << 8), "SCR": self.scr, "CCR": self.ccr,
                "SHCSR": self.peek(0xE000ED24 - self.base),
                "CFSR": self.cfsr, "HFSR": self.hfsr, "CPACR": self.cpacr, "DEMCR": self.demcr}
        return {"base": self.base, "regs": regs, "raw": [],
                "enabled": [self.name_of(e) for e in range(NUM_EXC) if self.enabled[e]],
                "pending": [self.name_of(e) for e in sorted(self.pending.s)],
                "active": [self.name_of(e) for e in self.active],
                "counts": {self.name_of(e): n for e, n in enumerate(self.irq_count) if n}}

    def _itm(self, ch: int) -> None:
        if ch == 10:
            self.m.console("itm", self.itm_buf.decode("latin1"))
            self.itm_buf.clear()
        elif ch != 13:
            self.itm_buf.append(ch)

    def _icsr(self) -> int:
        cur = self.active[-1] if self.active else 0
        v = cur & 0x1FF
        best = None
        for e in sorted(self.pending.s):
            if self.enabled[e]:
                if best is None or self.prio[e] < self.prio[best]:
                    best = e
        if best is not None:
            v |= (best & 0x1FF) << 12
            if best >= 16:
                v |= 1 << 22
        if len(self.active) <= 1:
            v |= 1 << 11
        if self.pending[PENDSV]:
            v |= 1 << 28
        if self.pending[SYSTICK]:
            v |= 1 << 26
        return v

    @staticmethod
    def _bits(arr, idx):
        base = 16 + idx * 32
        v = 0
        for i in range(32):
            if base + i < NUM_EXC and arr[base + i]:
                v |= 1 << i
        return v

    @staticmethod
    def _setbits(arr, idx, v, state):
        base = 16 + idx * 32
        for i in range(32):
            if v & (1 << i) and base + i < NUM_EXC:
                arr[base + i] = state


class _Privileged(Peripheral):
    """Stands in front of the system registers once the firmware runs unprivileged code."""

    def __init__(self, nvic: Nvic):
        super().__init__(nvic.m, nvic.name, nvic.base)
        self.nvic = nvic

    def _refused(self, off: int) -> bool:
        m, a = self.m, self.base + off
        if not (m.running or m.stepping) or not m.unprivileged() or (a & ~3 == 0xE000EF00 and self.nvic.ccr & 2):    # USERSETMPEND
            return False
        if m.guard.state.saved:                 # the next word of a refused LDM or STM
            return True
        m.violation("memory", f"unprivileged {a:x}", f"unprivileged access to the system register at 0x{a:08x}")
        m.refuse_access(a)
        return True

    def read(self, off, size):
        return 0 if self._refused(off) else self.nvic.read(off, size)

    def write(self, off, size, value):
        if not self._refused(off):
            self.nvic.write(off, size, value)

    def read32(self, off):
        return 0 if self._refused(off) else self.nvic.read32(off)

    def write32(self, off, value):
        if not self._refused(off):
            self.nvic.write32(off, value)

    def peek(self, off):
        return self.nvic.peek(off)


class Usage:
    """Cycles of an exception's handler: in itself, and its longest run and wait."""

    __slots__ = ("count", "own", "run", "wait")

    def __init__(self):
        self.count = self.own = self.run = self.wait = 0


class _Pending:
    """Pending flags with list-like indexing, backed by a set for speed."""

    __slots__ = ("s", "nv", "since")

    def __init__(self, nv):
        self.s: set = set()
        self.nv = nv
        #: since when they are pending and enabled
        self.since: dict = {}

    def __getitem__(self, e: int) -> bool:
        return e in self.s

    def __setitem__(self, e: int, v: bool) -> None:
        if not v:
            self.s.discard(e)
            self.since.pop(e, None)
        elif e not in self.s:
            self.s.add(e)
            if self.nv.enabled[e]:
                self.since[e] = self.nv.m.now()

    def __iter__(self):
        return (e in self.s for e in range(NUM_EXC))
