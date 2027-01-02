"""Peripheral models for the Nations N32G45x (Cortex-M4F) used by Marstek.

The register layout is close to an STM32F10x with renamed registers.  Models
are behavioural: they implement what the firmware observes (flags, interrupts,
data movement), not cycle-exact hardware.  Everything not modelled here falls
back to :class:`~marsemu.core.bus.UnknownPeripheral` (a register file).
"""
from __future__ import annotations

import struct
import ctypes
import datetime as _dt
import json
import logging
import random
import os
from collections import deque
from functools import lru_cache
from typing import Callable, Dict, List, Optional, Sequence, Tuple

from unicorn import UC_ERR_READ_UNMAPPED, UcError

from ..core.bus import Peripheral, UnknownPeripheral
from ..core.machine import ALL_REGS
from ..core.strict import CLOCK_MAPS

log = logging.getLogger("emu.periph")

_DB = json.load(open(os.path.join(os.path.dirname(__file__), "..", "data", "n32g45x.json")))["peripherals"]


def regnames(name: str) -> Dict[int, str]:
    return {int(k): v for k, v in _DB.get(name, {}).get("regs", {}).items()}


# --------------------------------------------------------------------------- base
class Base(Peripheral):
    """Peripheral with SVD register names and level-sensitive interrupts."""

    def __init__(self, machine, name, base, irqs=None):
        db = getattr(machine, "periph_db", None) or _DB
        if irqs is None:
            irqs = dict(db.get(name, {}).get("irqs", {}))
        super().__init__(machine, name, base, irqs)
        self.reg_names = {int(k): v for k, v in db.get(name, {}).get("regs", {}).items()}
        for irq_name, n in self.irqs.items():
            machine.nvic.irq_names[n] = irq_name
        self.reset()

    def level(self) -> Dict[str, bool]:
        """Return {irq-name: asserted}.  Override for level interrupts."""
        return {}

    # Plain register file for blocks without a dedicated model; busy-wait
    # loops on them are resolved (see PollResolver).
    def read32(self, off):
        if type(self) is Base:
            pr = self.__dict__.get("_poll")
            if pr is None:
                from ..core.bus import PollResolver
                pr = self._poll = PollResolver()
            self.m.bus.note(self, off, "read", self.regs.get(off, 0))
            return pr.read(self, off, self.regs.get(off, 0))
        return self.regs.get(off, 0)

    def write32(self, off, value):
        if type(self) is Base:
            self.m.bus.note(self, off, "write", value)
            if "_poll" in self.__dict__:
                self._poll.note_write()
        self.regs[off] = value

    def update_irq(self) -> None:
        for name, on in self.level().items():
            if on:
                n = self.irqs.get(name)
                if n is not None and not self.m.nvic.pending[16 + n]:
                    self.m.nvic.set_pending(16 + n)

    def register_levels(self) -> None:
        for name in self.level().keys():
            n = self.irqs.get(name)
            if n is not None:
                self.m.level_sources.setdefault(16 + n, []).append(self._level_of(name))

    def _level_of(self, name):
        return lambda: self.level().get(name, False)


# --------------------------------------------------------------------------- RCC
class Rcc(Base):
    """Reset and clock control.  The machine's time base is fixed (``Machine(hz=)``): the
    clock tree set here decides about the APB prescalers only, and in strict mode it is
    checked against the time base and the chip's limits."""

    #: which :data:`marsemu.core.strict.CLOCK_MAPS` it has
    PART = "n32g45x"
    CFG_RESET = 0x20000000
    #: offset of the register that chooses the system clock, and what its values stand for
    CFG, SYSCLK = 0x04, ("HSI", "HSE", "PLL", "")
    #: how the vendor calls the registers that the backup domain hangs on
    BDCR_NAME, BACKUP_LOCK = "BDCTRL", "PWR_CTRL.DBKP"
    #: HCLK cycles that a transfer over the bridge to a slower APB takes besides the APB's own: not documented, and
    #: with less a shipped I2C driver would time out on each byte (docs/internals.md, "Instruction times")
    APB_BRIDGE = 2
    #: frequency of the board's crystal
    hse_hz = 8_000_000
    #: oscillator -> register, its enable and ready bits there, and the bit of its ready flag in CLKINT
    SOURCES = {"HSI": (0x00, 0, 1, 2), "HSE": (0x00, 16, 17, 3), "PLL": (0x00, 24, 25, 4), "LSE": (0x20, 0, 1, 1),
               "LSI": (0x24, 0, 1, 0)}
    #: strict mode: start-up times, us (datasheet, tables 4-15 ff.: HSE and LSI typical, PLL the longest)
    START_US = {"HSE": 3000, "PLL": 150, "LSI": 60}
    #: strict mode: how long the clocks may differ from the time base (the firmware is still setting them up)
    SETTLE_MS = 250

    def __init__(self, machine, name, base, **kw):
        #: called with (offset, old, new) on each write, with offset None on a reset
        self.watchers: List[Callable[[Optional[int], int, int], None]] = []
        #: registers that a bootloader, which is not in the image, has changed before the application starts
        self.left_on: Dict[int, int] = {}
        self._starting: Dict[str, object] = {}
        self._late = None
        super().__init__(machine, name, base, **kw)
        self.register_levels()

    def reset(self):
        # the reset flags in CTRLSTS survive a system reset until RMRSTF removes them; power-on sets PIN and POR
        before = getattr(self, "regs", {}).get(self.CSR)
        flags = 0x0C000000 if before is None else before & 0xFFF80000
        super().reset()
        self.regs.update({**self._reset_values(flags), **self.left_on})
        for ev in (*self._starting.values(), self._late):
            if ev:
                ev.cancel()
        self._starting, self._late = {}, None
        self._set_apb()
        for w in self.watchers:
            w(None, 0, 0)
        if self.m.strict:
            self._check_clocks()

    def _reset_values(self, flags: int) -> Dict[int, int]:
        return {0x00: 0x83, 0x04: self.CFG_RESET, 0x14: 0x14, 0x24: flags | 3, 0x2C: 0x3800, 0x30: 0x3840}

    def level(self):
        return {"RCC": bool(self.regs.get(0x08, 0) & 0x1F)}

    def write32(self, off, v):
        old = self.regs.get(off, 0)
        if self.m.strict:
            v = self._refuse(off, old, v)
        if off in (0x00, 0x20, 0x24):
            if off == 0x20 and v & (1 << 16):  # BDSFTRST
                v = 0
                self.reset_backup_domain()
            elif off == 0x24:  # RMRSTF clears the reset flags
                v = v & 1 | (0 if v & (1 << 24) else old & 0xFFF80000)
            v = self._ready_flags(off, old, v)
        elif off == 0x04:  # CFG: switch status follows switch
            v = v & ~0xC | (old & 0xC if self.m.strict else (v & 3) << 2)
        elif off == 0x08:  # CLKINT: enable bits, flags and the bits that clear them
            v = v & 0x1F00 | old & 0xFF & ~(v >> 16)
        self._store(off, old, v)

    def _set_apb(self) -> None:
        """Accesses to peripherals wait for the clock of their APB."""
        if self.m.guard:
            self.m.guard.apb(*(1 if p < 4 else 2 << p - 4 for p in self._ppre()), bridge=self.APB_BRIDGE)

    def _ppre(self) -> Tuple[int, int]:
        cfg = self.regs.get(self.CFG, 0)
        return cfg >> 8 & 7, cfg >> 11 & 7

    def _store(self, off: int, old: int, v: int) -> None:
        self.regs[off] = v
        if off == self.CFG:
            self._set_apb()
        for w in self.watchers:
            w(off, old, v)
        for name, (reg, _, ready, _) in self.SOURCES.items():
            if reg == off and v & ~old & 1 << ready:
                self._interrupt(name)
        if off in (0x00, self.CFG) and self.m.strict:
            if off == self.CFG:
                self._switch(asked=True)
            self._check_clocks()

    # -- oscillators
    def _on(self, name: str, ready: bool = True) -> bool:
        reg, enable, flag, _ = self.SOURCES[name]
        return bool(self.regs.get(reg, 0) >> (flag if ready else enable) & 1)

    def _ready_flags(self, off: int, old: int, v: int) -> int:
        """The ready flags follow the enable bits, in strict mode after the start-up time."""
        for name, (reg, enable, flag, _) in self.SOURCES.items():
            if reg != off:
                continue
            v &= ~(1 << flag)
            if not v >> enable & 1:
                ev = self._starting.pop(name, None)
                if ev:
                    ev.cancel()
            elif self.m.strict and name == "PLL" and not (self._pll_source() and
                                                          v >> self.SOURCES[self._pll_source()][2] & 1):
                # without its input it does not lock, or loses the lock
                ev = self._starting.pop(name, None)
                if ev:
                    ev.cancel()
                if not self._pll_source():
                    self._report("PLL turned on without a source")
                elif not (v >> self.SOURCES[self._pll_source()][1] | old >> enable) & 1:
                    self._report(f"PLL turned on while its source, the {self._pll_source()}, is off")
            elif old >> flag & 1 or not self.m.strict or name not in self.START_US:
                v |= 1 << flag
            else:
                self._start(name)
        return v

    def _start(self, name: str) -> None:
        if name not in self._starting:
            # the firmware waits at the clock that it has set, not at the machine's
            cycles = int(self.START_US[name] * self.clocks()[1] / 1e6)
            self._starting[name] = self.m.clock.after(cycles, lambda: self._started(name), "rcc-" + name)

    def _started(self, name: str) -> None:
        del self._starting[name]
        reg, _, flag, _ = self.SOURCES[name]
        old = self.regs.get(reg, 0)
        self.regs[reg] = old | 1 << flag
        for w in self.watchers:
            w(reg, old, self.regs[reg])
        self._interrupt(name)
        if name == self._pll_source() and self._on("PLL", ready=False) and not self._on("PLL"):
            self._start("PLL")
        self._switch()
        self._check_clocks()

    def _interrupt(self, name: str) -> None:
        bit = self.SOURCES[name][3]
        if self.regs.get(0x08, 0) >> 8 + bit & 1:
            self.regs[0x08] |= 1 << bit
            self.update_irq()

    # -- strict mode: the clock tree
    def _report(self, text: str, note: bool = False) -> None:
        self.m.violation("clock", text, text, note=note)

    def _pll_source(self) -> str:
        return "HSE" if self.regs.get(0x04, 0) >> 16 & 1 else "HSI"

    def clocks(self) -> Tuple[float, float, float, float]:
        """SYSCLK, HCLK, PCLK1 and PCLK2 in Hz, as set in the registers."""
        cfg = self.regs.get(0x04, 0)
        source = cfg >> 2 & 3
        sys = (8e6, self.hse_hz, self._pll_hz(), 0)[source]
        ahb = cfg >> 4 & 0xF
        hclk = sys / (1 if ahb < 8 else (2, 4, 8, 16, 64, 128, 256, 512)[ahb - 8])
        return (sys, hclk, *(hclk / (1 if p < 4 else 2 << p - 4) for p in (cfg >> 8 & 7, cfg >> 11 & 7)))

    def _pll_hz(self) -> float:
        cfg = self.regs.get(0x04, 0)
        f = cfg >> 18 & 0xF | (cfg >> 27 & 1) << 4
        source = (self.hse_hz / (2 if cfg >> 17 & 1 else 1)) if cfg >> 16 & 1 else 4e6
        return source * (f + 2 if f < 15 else f + 1)

    def _switch(self, asked: bool = False) -> None:
        """The system clock changes over once the source it is to come from is ready."""
        cfg = self.regs.get(self.CFG, 0)
        want = cfg & 3
        if want == cfg >> 2 & 3:
            return
        name = self.SYSCLK[want]
        if name and self._on(name):
            self.regs[self.CFG] = cfg & ~0xC | want << 2
        elif asked and name and self._on(name, ready=False):
            self._report(f"system clock switched to the {name} before it is ready: the chip does it later", note=True)
        elif asked:
            self._report(f"system clock switched to the {name}, which is off" if name else
                         f"{self.SW_NAME} set to {want}")

    #: the manual's name of the clock selection in CFG
    SW_NAME = "SCLKSW"

    def _refuse(self, off: int, old: int, v: int) -> int:
        """What the chip makes of a write of ``v``: bits in use keep their value."""
        if off == 0x00:
            v = self._keep_used(v)
            if old & v & 1 << 16 and (old ^ v) & 1 << 18:
                self._report("HSE bypass changed while the HSE is on")
                v ^= 1 << 18
        elif off == 0x04:
            if self._on("PLL", ready=False) and (old ^ v) & 0x083F0000:
                self._report("PLL factor or source changed while the PLL is on")
                v = v & ~0x083F0000 | old & 0x083F0000
        elif off == 0x20:
            v = self._refuse_backup(old, v, 0x8305)
        elif off == 0x24 and self.m.bus.get("IWDG").started:
            v |= 1                              # the watchdog keeps the LSI on
        return v

    def _keep_used(self, v: int) -> int:
        """A write of ``v`` to the control register: what the system clock comes from stays on."""
        name = self.SYSCLK[self.regs.get(self.CFG, 0) >> 2 & 3]
        for name in (name, self._pll_source() if name == "PLL" else ""):
            if name and self.SOURCES[name][0] == 0x00 and not v & 1 << self.SOURCES[name][1]:
                self._report(f"{name} turned off while the system clock comes from it")
                v |= 1 << self.SOURCES[name][1]
        return v

    def _refuse_backup(self, old: int, v: int, bits: int) -> int:
        """A write of ``v`` to the backup domain control register, whose ``bits`` are protected."""
        keep, name = 0, "RCC " + self.BDCR_NAME
        if (old ^ v) & bits and not self.m.bus.get("PWR").backup_open():
            self._report(f"{name} written while the backup domain is protected ({self.BACKUP_LOCK})")
            keep = bits
        elif old & 0x300 and (old ^ v) & 0x300 and not v & 1 << 16:
            if v & 0x300:
                self._report("RTC clock source changed without a reset of the backup domain")
            else:                               # the vendor's library clears it before it sets it, often to the same
                self.m.violation("clock", "rtcsel-cleared", f"{name}: the RTC's clock source can't be cleared "
                                 "without a reset of the backup domain: it stays", note=True)
            keep = 0x300
        return v & ~keep | old & keep

    def _check_clocks(self) -> None:
        sys, hclk, pclk1, pclk2 = self.clocks()
        for name, hz, most in (("HCLK", hclk, 144), ("PCLK1", pclk1, 36), ("PCLK2", pclk2, 72)):
            if hz > most * 1e6:
                self._report(f"{name} is {hz / 1e6:g} MHz, above its limit of {most} MHz")
        if self.regs.get(0x04, 0) >> 2 & 3 == 2 and sys < 32e6:
            self._report(f"the PLL makes {sys / 1e6:g} MHz: it can make 32 to 144 MHz")
        self._judge_rate()

    def _judge_rate(self) -> None:
        """Compare the clock with the time base, now or once the firmware had time to set it up."""
        if self._in_time():
            if self._late:
                self._late.cancel()
            self._late = None
        elif self._late is None:
            self._late = self.m.clock.after_ms(self.SETTLE_MS, self._settled, "rcc-check")

    def _in_time(self) -> bool:
        return abs(self.clocks()[1] / self.m.clock.hz - 1) < 0.001

    def _settled(self) -> None:
        self._late = None
        if not self._in_time():
            self._report(f"HCLK is {self.clocks()[1] / 1e6:g} MHz, but marsemu runs at {self.m.clock.hz / 1e6:g} MHz: "
                         "delays, timers and baud rates are wrong")

    #: control/status register with the reset-cause flags: they stay until the firmware
    #: removes them, and a reset from inside the chip also pulls the reset pin (PINRSTF).
    CSR = 0x24
    #: backup domain control register: LSE and RTC clock, kept over a system reset
    BDCR = 0x20
    RESET_FLAGS = {"SYSRESETREQ": 1 << 28, "IWDG": 1 << 29, "WWDG": 1 << 30}

    def note_reset(self, why: str) -> None:
        self.regs[self.CSR] = self.regs.get(self.CSR, 0) | self.RESET_FLAGS.get(why, 0)

    def system_reset(self, why):
        before = self.regs.get(self.CSR, 0) & 0xFE000000
        bdcr = self.regs.get(self.BDCR, 0)
        self.reset()
        self.regs[self.BDCR] = bdcr
        self.regs[self.CSR] = (self.regs[self.CSR] & 0x01FFFFFF) | before | 1 << 26
        self.note_reset(why)
        for w in getattr(self, "watchers", ()):
            w(self.BDCR, 0, bdcr)

    def reset_backup_domain(self) -> None:
        for name in ("RTC", "BKP", "TAMP"):
            p = self.m.bus.peripherals.get(name)
            if p is not None:
                p.backup_reset()


# --------------------------------------------------------------------------- FLASH controller
class FlashChecks(Base):
    """Warns, once each, about flash operations that the chip refuses but the
    models carry out: a store or an erase while locked, a store without the
    program bit, of the wrong size or without an erase.  A store or an erase
    of the running CPU takes its time (:meth:`Machine.flash_busy`)."""

    #: control register and its program bit(s)
    CR, PG = 0x10, 1
    #: what the chip programs at once (bytes), and the sizes of the stores it takes
    UNIT, STORES = 4, (4,)
    #: whether 0 can be written over something else than an erased location
    ZERO_OVER = False
    #: datasheet (N32G452, table 4-21), ms: typical and maximum (after 10 000 erases), per unit and per erase
    TIMES = {"program": (0.112, 0.225), "erase": (2.0, 20.0)}
    BSY = 1
    #: the high-speed oscillator has to run
    NEEDS_HSI = True

    def __init__(self, machine, name, base, **kw):
        #: cleared only by the key sequence, whatever is written to the control register
        self.locked = True
        #: a wrong key locks the flash until the next reset
        self.dead = False
        #: times are the datasheet's maximum instead of the typical ones
        self.worn = False
        #: the operation under way: (event, offset, content before, content after)
        self.op: Optional[tuple] = None
        #: erases by page offset, and how long programs and erases took in all (cycles)
        self.wear: Dict[int, int] = {}
        self.busy_cycles = 0
        self._warned: set = set()
        super().__init__(machine, name, base, **kw)
        machine.watch_flash_writes(self._check_store)

    def reset(self):
        super().reset()
        self.locked = True
        self.dead = False
        if getattr(self, "op", None):       # a reset does not cut the operation short: as if it ended now
            self.op[0].cancel()
            self.op = None

    def _start(self, kind: str, off: int, before: bytes, after: bytes) -> None:
        """The operation starts; its result is in the flash already, where nobody can look yet."""
        if not self.m.running:
            self._done()
            return
        if self.NEEDS_HSI and not self.m.bus.get("RCC").regs.get(0, 0) & 1:
            self._refused("programmed or erased with the internal oscillator (HSI) off", off)
        cycles = self.m.clock.ms_to_cycles(self.TIMES[kind][self.worn])
        until = self.m.flash_busy(cycles, *self._bank(off))
        self.busy_cycles += cycles
        if self.op:                         # queued behind the one before (a store of several words)
            self.op[0].cancel()
            off0, before0, after0 = self.op[1:]
            if off == off0 + len(before0):
                off, before, after = off0, before0 + before, after0 + after
        self.op = self.m.clock.at(until, self._done, "flash"), off, before, after

    def _bank(self, off: int) -> Tuple[int, int]:
        """The part of the flash that cannot be read during an operation at ``off``."""
        return 0, self.m.flash_size

    def _done(self) -> None:
        self.op = None
        self.regs[self.SR] = self.regs.get(self.SR, 0) | self.EOP

    def tear(self, seed: int = 0) -> bool:
        """The power goes now: the operation under way stays half done.  Which
        bits had changed by then is random (a guess).  False if there was none."""
        if not self.op:
            return False
        ev, off, before, after = self.op
        ev.cancel()
        self.op, rnd = None, random.Random(seed)
        torn = bytes(b & m | a & ~m & 0xFF for b, a, m in zip(before, after, rnd.randbytes(len(before))))
        self._put(off, torn)
        return True

    def _put(self, off: int, data: bytes) -> None:
        """Change the flash's content at ``off``."""
        ctypes.memmove(ctypes.addressof(self.m.flash) + off, data, len(data))
        self.m.flash_changed(off, len(data))

    #: status register and its programming and write protection error flags (vendor's n32g45x.h)
    SR, PGERR, WRPERR, EOP = 0x0C, 0x04, 0x10, 0x20

    def _refused(self, what: str, off: int) -> None:
        if self.m.strict:
            self.m.violation("flash", what, f"flash 0x{self.m.flash_base + off:08x} {what}")
            return
        if what not in self._warned:
            self._warned.add(what)
            log.warning("flash 0x%08x %s at pc=0x%08x: the chip would refuse this (logged once)",
                        self.m.flash_base + off, what, self.m.pc)

    def _check_store(self, off: int, size: int, value: int) -> Optional[bool]:
        """Whether the chip refuses the store (None: with a bus error)."""
        refused, flag = True, self.PGERR
        old = self.m.flash[off:off + size]
        if self.locked:
            self._refused("written while locked", off)
            flag = self.WRPERR
        elif not self.regs.get(self.CR, 0) & self.PG:
            self._refused("written without the program bit", off)
        elif size not in self.STORES:
            self._refused(f"written with a store of {size} bytes", off)
            refused = None
        else:
            refused = False
        if not self._writable(off, old, value):
            self._refused("written without an erase", off)
            refused = refused is not None or None
        if refused and self.m.strict:
            self.regs[self.SR] = self.regs.get(self.SR, 0) | flag
        if refused is False or refused and not self.m.strict:
            if (off + size) % self.UNIT == 0:
                start = off + size - self.UNIT
                self._start("program", start, self.m.flash[start:off] + old,
                            self.m.flash[start:off] + value.to_bytes(size, "little"))
        return refused

    def takes_option(self, addr: int, size: int, value: int) -> Optional[bool]:
        """Strict mode: whether a store to ``addr``, in system memory, programs an option byte
        (see :attr:`Machine.option_store`)."""
        return False

    def _writable(self, off: int, old: bytes, value: int) -> bool:
        """Manual, FLASH_STS.PGERR and FLASH_CTRL.SMPSEL: only an erased location
        can be written, or with SMPSEL the same value again."""
        if old.count(0xFF) == len(old) or self.ZERO_OVER and not value:
            return True
        return bool(self.SMPSEL and self.regs.get(self.CR, 0) & self.SMPSEL and
                    value == int.from_bytes(old, "little"))

    SMPSEL = 0

    def _key(self, v: int, stage: int) -> int:
        """A write to the key register, at stage 0 or 1; returns the next stage."""
        if self.dead:
            return 0
        if v == (0x45670123, 0xCDEF89AB)[stage]:
            self.locked = self.locked and not stage
            return 1 - stage
        self.locked = self.dead = True
        self._refused("unlocked with a wrong key: it stays locked until the next reset", 0)
        return 0

    def _check_erase(self, off: int) -> bool:
        if self.locked:
            self._refused("erased while locked", off)
        return self.locked


class FlashCtl(FlashChecks):
    PAGE = 0x800
    SMPSEL = 1 << 8

    def takes_option(self, addr: int, size: int, value: int) -> Optional[bool]:
        """With OPTPG and OPTWRE set (vendor's n32g45x.h)."""
        return 0x1FFFF800 <= addr < 0x1FFFF820 and self.regs.get(0x10, 0) & 0x210 == 0x210

    def reset(self):
        super().reset()
        self.regs.update({0x00: 0x30, 0x10: 0x80, 0x1C: 0x03FFFFFC, 0x20: 0xFFFFFFFF})
        self.key_stage = 0
        self.erases = 0
        self._set_speed(self.regs[0x00])

    def _set_speed(self, ac: int) -> None:
        """FLASH_AC: wait states, prefetch buffer of 16 bytes and instruction cache of 8 KB in four ways (manual,
        3.2.1 and 3.2.2).  Lines of 16 bytes and the least recently used one replaced: assumed.  Data come
        straight from the flash, as no buffer for them is described.  Not modelled: locked ways (FLASH_CAHR)."""
        g = self.m.guard
        self.regs[0x00] = ac & ~0x40                            # ICAHRST reads as 0
        if g:
            g.flash(wait=ac & 7, prefetch=bool(ac & 0x10), unit=16, icache=(ac >> 7 & 1, 512, 4, 16))
            if ac & 0x40:
                g.flush(True, False)

    def read32(self, off):
        if off == self.SR and self.op:
            return self.regs.get(off, 0) | self.BSY
        return self.regs.get(off, 0)

    def write32(self, off, v):
        if self.op and self.m.strict:       # manual: "when BUSY is 1, you cannot write to any register"
            self._refused("controller written while busy", 0)
            return
        if off == 0x04:  # KEY
            self.key_stage = self._key(v, self.key_stage)
            self.regs[0x10] = self.regs.get(0x10, 0) & ~0x80 | (0x80 if self.locked else 0)
            return
        if off == 0x0C:  # STS: write-1-to-clear
            self.regs[0x0C] = self.regs.get(0x0C, 0) & ~v
            return
        if off == 0x00:
            self.regs[0x00] = v
            self._set_speed(v)
            return
        if off == 0x10:  # CTRL
            if self.locked and self.m.strict and not v & 0x40:
                return                      # ignored until the keys unlock it
            if v & 0x40:  # START
                if v & 0x4:
                    self._erase(self.m.flash_base, self.m.flash_size)
                elif v & 0x2:
                    a = self.regs.get(0x14, 0)
                    a = (a & ~(self.PAGE - 1))
                    if a < self.m.flash_base:
                        a += self.m.flash_base
                    self._erase(a, self.PAGE)
                v &= ~0x40
                if self.locked and self.m.strict:
                    self.regs[0x0C] = self.regs.get(0x0C, 0) | self.WRPERR
                    return
            self.regs[0x10] = v
            self.locked = self.locked or bool(v & 0x80)
            return
        self.regs[off] = v

    def _erase(self, addr: int, size: int) -> None:
        off = addr - self.m.flash_base
        if not (0 <= off < self.m.flash_size):
            log.warning("flash erase outside flash: 0x%08x", addr)
            return
        size = min(size, self.m.flash_size - off)
        if self._check_erase(off) and self.m.strict:
            return
        self._start("erase", off, self.m.flash[off:off + size], b"\xff" * size)
        self.wear[off] = self.wear.get(off, 0) + 1
        ctypes.memset(ctypes.addressof(self.m.flash) + off, 0xFF, size)
        self.m.flash_changed(off, size)
        self.erases += 1
        log.debug("flash erase 0x%08x +0x%x (pc=0x%08x)", addr, size, self.m.pc)


# --------------------------------------------------------------------------- GPIO
@lru_cache(4096)
def _output_pins(pl: int, ph: int) -> int:
    """The pins that the data register drives: an output mode (bits 1:0), and no alternate function (bit 3)."""
    cfg = pl | ph << 32
    return sum(1 << n for n in range(16) if cfg >> 4 * n & 3 and not cfg >> 4 * n & 8)


class Gpio(Base):
    pure_reads = (0x08,)
    #: input and output data register
    IDR, ODR = 0x08, 0x0C
    #: registers that say what a pin is -> how many bits for one and the first pin
    CONFIG = {0x00: (4, 0), 0x04: (4, 8)}
    #: reset values that are not 0 (the JTAG pins' pulls, all other pins are analog)
    RESET = {"A": {0x04: 0x88800000, 0x0C: 0xA000}, "B": {0x00: 0x00080800, 0x0C: 0x0010}}
    #: pins that the debug port keeps, by AFIO_RMP_CFG.SW_JTAG_CFG
    JTAG = {0: {"A": 0xE000, "B": 0x18}, 1: {"A": 0xE000, "B": 0x08}, 2: {"A": 0x6000}}

    def __init__(self, machine, name, base, port: str):
        self.port = port
        #: nibbles of PL_CFG and PH_CFG that the lock register has frozen, and the steps of its sequence so far
        self._frozen = (0, 0)
        self._lock_steps: Tuple[int, ...] = ()
        self._jtag_check = None
        self.inputs: Dict[int, int] = {}  # pin -> forced input level
        #: level read on floating inputs; boards mostly use external pull-ups
        #: (buttons, open-drain status lines), so idle-high is the safe default
        self.float_level = 1
        #: ``fn(pin, level)`` when the level on a pin changes, as the board sees it (see :attr:`outputs`)
        self.watchers: List[Callable[[int, int], None]] = []
        #: pins whose level comes from the data register.  In strict mode those set up as general outputs; the board
        #: holds the others high, or low if in :attr:`board_low`.  With ``--lenient`` all: the modes are not looked at
        self.outputs, self._idle = 0xFFFF, 0
        #: pins that the board reads (enables, relays), and those of them that it holds low itself
        self.board_pins = self.board_low = 0
        self._board_off = 0
        #: pins that were written but are no outputs, and when to look again
        self._board_check, self._board_ev = 0, None
        #: strict mode: pins that the debug port keeps
        self.kept = 0
        #: (pin, fn): ``fn(level)`` whenever what the MCU drives on ``pin``
        #: changes: 0 or 1 as an output, None when released (an input), e.g.
        #: on a reset; unlike :attr:`watchers` this sees mode changes too
        self.drive_watchers: List[Tuple[int, Callable[[Optional[int]], None]]] = []
        super().__init__(machine, name, base)

    def reset(self):
        before = self._drives()
        super().reset()
        strength = {"F": 0xF03F, "G": 0x023F}.get(self.port, 0xFFFF)
        self.regs.update({0x00: 0, 0x04: 0, 0x0C: 0, 0x20: strength, 0x24: strength, **self.RESET.get(self.port, {})})
        self._frozen, self._lock_steps = (0, 0), ()
        self._board_check = 0
        self._notify_drives(before)
        self._reconfigured(0xFFFF)

    def mode(self, pin: int) -> int:
        cfg = self.regs.get(0x00 if pin < 8 else 0x04, 0)
        return (cfg >> (4 * (pin & 7))) & 0xF

    def pin_out(self, pin: int) -> int:
        return (self.regs.get(0x0C, 0) >> pin) & 1

    def driven(self, pin: int) -> Optional[int]:
        """The level the port drives on ``pin``, or None if it is an input, or belongs to a peripheral
        or the debug port."""
        mode = self.mode(pin)
        return self.pin_out(pin) if mode & 3 and not mode & 8 and not self.kept >> pin & 1 else None

    def board(self, pin: int, low: bool = True) -> None:
        """The board reads ``pin``, and holds it low (else high) while the chip does not drive it."""
        self.board_pins |= 1 << pin
        self.board_low = self.board_low | 1 << pin if low else self.board_low & ~(1 << pin)
        self.find_outputs()

    def levels(self) -> int:
        """The levels on all pins as the board sees them (see :attr:`outputs`)."""
        return self.regs.get(self.ODR, 0) & self.outputs | self._idle

    def level_on(self, pin: int) -> int:
        """:meth:`levels` of one pin."""
        return (self.regs.get(self.ODR, 0) & self.outputs | self._idle) >> pin & 1

    def _find_outputs(self) -> int:
        return _output_pins(self.regs.get(0x00, 0), self.regs.get(0x04, 0))

    def find_outputs(self) -> None:
        """The pins' modes changed: who drives them now?"""
        if not self.m.strict or self.m.pins is None:
            return
        before = self.levels()
        self.outputs = self._find_outputs() & ~self.kept
        self._idle = 0xFFFF & ~self.outputs & ~self.board_low
        self._board_off = self.board_pins & ~self.outputs
        self._moved(before ^ self.levels())

    def _moved(self, pins: int) -> None:
        if pins and self.watchers:
            new = self.levels()
            for pin in range(16):
                if pins >> pin & 1:
                    for w in self.watchers:
                        w(pin, new >> pin & 1)

    def _reconfigured(self, pins: int) -> None:
        self.find_outputs()
        if self.m.pins is not None:
            self.m.pins.changed(self.port, pins)

    def keep(self, pins: int) -> None:
        """Strict mode: the debug port keeps ``pins`` (AFIO_RMP_CFG.SW_JTAG_CFG)."""
        if pins != self.kept:
            before = self._drives()
            self.kept = pins
            self._notify_drives(before)
            self.find_outputs()

    def _check_board(self, pins: int) -> None:
        """Strict mode: pins that the board reads are written, but are no outputs (they may become some soon)."""
        if not self._board_check:
            if self._board_ev is not None:          # from before a reset
                self._board_ev.cancel()
            self._board_ev = self.m.clock.after_ms(100, self._board_checked, "gpio-check")
        self._board_check |= pins

    def _board_checked(self) -> None:
        pins, self._board_check, self._board_ev = self._board_check & self._board_off, 0, None
        for pin in range(16):
            if pins >> pin & 1 and self.pin_out(pin) != self._idle >> pin & 1:
                self.m.violation("pins", f"P{self.port}{pin}", f"P{self.port}{pin} is {'set' if self.pin_out(pin) else 'cleared'}"
                                 f", but is no output ({self.name}): the board does not see it")

    def _drives(self):
        return [self.driven(pin) for pin, _ in getattr(self, "drive_watchers", ())]

    def _notify_drives(self, before) -> None:
        for (pin, fn), old in zip(self.drive_watchers, before):
            new = self.driven(pin)
            if new != old:
                fn(new)

    def _pid(self) -> int:
        odr = self.regs.get(0x0C, 0)
        v = 0
        for pin in range(16):
            md = self.mode(pin)
            if md == 0:  # analog: 0 whatever the level
                continue
            if pin in self.inputs:
                bit = self.inputs[pin]
            else:
                if md & 3:  # output: reads back the driven level
                    bit = (odr >> pin) & 1
                elif (md >> 2) == 2:  # input with pull-up/down
                    bit = (odr >> pin) & 1
                else:
                    bit = self.float_level
            v |= (bit & 1) << pin
        return v

    def read32(self, off):
        if off == 0x08:
            return self._pid()
        if off == 0x18 and len(self._lock_steps) == 3:      # the read that ends the lock sequence
            mask, self._lock_steps = self._lock_steps[0] & 0xFFFF, ()
            self._frozen = tuple(sum(0xF << 4 * i for i in range(8) if half >> i & 1) for half in (mask & 0xFF, mask >> 8))
            self.regs[0x18] = 1 << 16 | mask
            return mask
        return self.regs.get(off, 0)

    def _lock(self, v: int) -> None:
        """PLOCK_CFG: written with bit 16 set, clear and set again, the same pins each time, then read."""
        if self.regs.get(0x18, 0) >> 16:
            return
        self.regs[0x18] = mask = v & 0xFFFF
        key = 1 << 16 | mask
        steps = (*self._lock_steps, v & 0x1FFFF)
        self._lock_steps = steps if mask and steps == (key, mask, key)[:len(steps)] else \
            (key,) if mask and v >> 16 & 1 else ()

    def _config(self, off: int, v: int) -> int:
        """What a write to PL_CFG or PH_CFG leaves there."""
        old, frozen = self.regs.get(off, 0), self._frozen[off >> 2]
        if (old ^ v) & frozen:
            if self.m.strict:
                self.m.violation("gpio", f"lock {self.name}", f"{self.name}: a locked pin is configured again")
            v = v & ~frozen | old & frozen
        if self.m.strict and self.port in "AB" and v & 0x33333333 and self._jtag_check is None:
            self._jtag_check = self.m.clock.after_ms(100, self._check_jtag, "gpio-check")
        return v

    def _check_jtag(self) -> None:
        """Outputs on pins of the debug port that the firmware has not released (it may do so after setting them up)."""
        self._jtag_check = None
        kept = self.JTAG.get(self.m.bus.get("AFIO").swj, {}).get(self.port, 0)
        for pin in range(16):
            if kept >> pin & 1 and self.mode(pin) & 3:
                self.m.violation("gpio", f"jtag {self.name}{pin}", f"P{self.port}{pin} is an output, but still belongs "
                                 "to the debug port (AFIO_RMP_CFG.SW_JTAG_CFG)")

    def write32(self, off, v):
        if off <= 0x04:
            v = self._config(off, v)
        elif off == 0x18:
            self._lock(v)
            return
        old = self.regs.get(0x0C, 0)
        drives = self._drives() if self.drive_watchers else None
        if off == 0x10:  # PBSC: set/reset; a bit in both halves is set
            new = old & ~(v >> 16) | v & 0xFFFF
            self.regs[0x0C] = new
        elif off == 0x14:  # PBC
            self.regs[0x0C] = old & ~(v & 0xFFFF)
        else:
            self._write(off, v)
        self._written(old, drives)

    def _write(self, off: int, v: int) -> None:
        was = self.regs.get(off, 0)
        self.regs[off] = v
        if off in self.CONFIG and v != was:
            bits, first = self.CONFIG[off]
            self._reconfigured(sum(1 << first + i for i in range(32 // bits) if (v ^ was) >> bits * i & (1 << bits) - 1))

    def _written(self, old: int, drives) -> None:
        """After a write: tell who watches what changed (``old``: the output data register before)."""
        moved = old ^ self.regs.get(self.ODR, 0)
        if moved:
            if self.watchers:
                self._moved(moved & self.outputs)
            if moved & self._board_off:
                self._check_board(moved & self._board_off)
        if drives is not None:
            self._notify_drives(drives)

    def set_input(self, pin: int, level: int) -> None:
        if self.inputs.get(pin) == level & 1:
            return
        before = self.read32(self.IDR) >> pin & 1
        self.inputs[pin] = level & 1
        if self.read32(self.IDR) >> pin & 1 != before:
            self.m.bus.get("EXTI").gpio_edge(self.port, pin, level)


class Dbg(Base):
    """A register file with the chip's identification."""

    def read32(self, off):
        if off == 0x00:
            return self.m.idcode
        self.m.bus.note(self, off, "read", self.regs.get(off, 0))
        return self.regs.get(off, 0)

    def write32(self, off, v):
        self.m.bus.note(self, off, "write", v)
        self.regs[off] = v


class Afio(Base):
    """A register file but for the debug port's pins."""

    #: SW_JTAG_CFG; the vendor's library writes 7 there to leave it as it is, when it remaps another pin
    swj = 0

    def reset(self):
        super().reset()
        self.swj = 0
        self.settle()

    def settle(self) -> None:
        """The pins' functions follow the registers."""
        if self.m.pins is None:
            return
        for port, pins in {"A": 0, "B": 0, **(Gpio.JTAG.get(self.swj, {}) if self.m.strict else {})}.items():
            self.m.bus.get("GPIO" + port).keep(pins)
        self.m.pins.changed()

    def read32(self, off):
        self.m.bus.note(self, off, "read", self.regs.get(off, 0))
        return self.regs.get(off, 0)

    def write32(self, off, v):
        self.m.bus.note(self, off, "write", v)
        if off == 0x04 and v >> 24 & 7 in (0, 1, 2, 4):
            self.swj = v >> 24 & 7
        changed = v != self.regs.get(off, 0)
        self.regs[off] = v
        if changed and off in (0x04, 0x20):
            self.settle()


# --------------------------------------------------------------------------- EXTI
class Exti(Base):
    LINE_IRQ = {0: 6, 1: 7, 2: 8, 3: 9, 4: 10, **{i: 23 for i in range(5, 10)},
                **{i: 40 for i in range(10, 16)}, 16: 1, 17: 41, 18: 42, 20: 3}
    #: a request stays until the firmware clears it in PEND
    LEVEL = True
    #: lines that software can trigger (SWIE)
    SW_LINES: Sequence[int] = range(21)

    def __init__(self, machine, name, base):
        super().__init__(machine, name, base, irqs={})
        #: interrupt -> its lines
        self._lines: Dict[int, int] = {}
        for line, irq in self.LINE_IRQ.items():
            self._lines[irq] = self._lines.get(irq, 0) | 1 << line
        if self.LEVEL:
            for irq, mask in self._lines.items():
                machine.level_sources.setdefault(16 + irq, []).append(lambda mask=mask: bool(self._requests() & mask))

    def _requests(self) -> int:
        return self.regs.get(0x14, 0) & self.regs.get(0x00, 0)

    def _raise(self, before: int) -> None:
        """Pend the interrupts whose first request came, ``before`` it was those."""
        now = self._requests()
        for irq, mask in self._lines.items():
            if now & mask and not before & mask:
                self.m.nvic.set_pending(16 + irq)

    def write32(self, off, v):
        if off == 0x14:  # PEND: write-1-to-clear, clears SWIE too
            for reg in (0x10, 0x14):
                self.regs[reg] = self.regs.get(reg, 0) & ~v
            return
        old, before = self.regs.get(off, 0), self._requests()
        self.regs[off] = v
        if off == 0x10:  # SWIE
            for line in self.SW_LINES:
                if v & ~old & (1 << line):
                    self.trigger(line)
        elif self.LEVEL and off == 0x00:
            self._raise(before)
        elif self.LEVEL and off in (0x08, 0x0C):     # another polarity clears the request
            self.regs[0x14] = self.regs.get(0x14, 0) & ~(old ^ v)

    def trigger(self, line: int) -> None:
        before = self._requests()
        self.regs[0x14] = self.regs.get(0x14, 0) | (1 << line)
        if self.LEVEL:
            self._raise(before)
        elif self.regs.get(0x00, 0) & (1 << line):
            irq = self.LINE_IRQ.get(line)
            if irq is not None:
                self.m.nvic.set_pending(16 + irq)

    def edge(self, line: int, level: int) -> None:
        """The signal of ``line`` changed to ``level``."""
        if self.regs.get(0x08 if level else 0x0C, 0) & (1 << line):
            self.trigger(line)

    SELECTOR = "AFIO"  # STM32: SYSCFG (EXTICR at the same offsets)
    EXTICR = range(0x08, 0x18, 4)

    def gpio_edge(self, port: str, pin: int, level: int) -> None:
        afio = self.m.bus.peripherals.get(self.SELECTOR)
        if afio is None:
            return
        cfg = afio.regs.get(0x08 + 4 * (pin // 4), 0)
        sel = (cfg >> (4 * (pin % 4))) & 0xF
        if sel != "ABCDEFG".index(port):
            return
        self.edge(pin, level)


# --------------------------------------------------------------------------- USART
class UartDevice:
    """Something on the other end of a UART (FC41D, BMS, a console, ...)."""

    def attach(self, uart: "Usart") -> None:
        self.uart = uart

    def on_tx(self, data: bytes) -> None:  # bytes sent by the MCU
        raise NotImplementedError


PE, FE, NE = 1, 2, 4


def receive(line: List[int], step: float, bits: int, parity: Optional[int] = None, one_sample: bool = False) -> List[int]:
    """What a UART makes of ``line``, the levels of a serial line for half a bit each, idle behind them; a bit
    of the receiver lasts ``step`` of the sender's.  Characters of ``bits`` bits, with a parity (even 0, odd 1) as the
    last one; PE, FE and NE are bits 9 to 11.  As the manuals have it (N32G45x, 23.4.3; RM0440, 40.5.6): a start bit
    from a falling edge, each bit the majority of samples 8 to 10 of 16, and noise if those differ."""
    def level(t):
        i = int(t * 2)
        return line[i] if i < len(line) else 1

    def sample(t0, n):
        got = [level(t0 + (n + (k - 0.5) / 16) * step) for k in ((9,) if one_sample else (8, 9, 10))]
        return int(sum(got) * 2 > len(got)), len(set(got)) > 1
    out, i = [], 0
    while True:
        while i < len(line) and (line[i] or i and not line[i - 1]):
            i += 1
        if i >= len(line):
            return out
        t0 = i / 2
        start, noise = sample(t0, 0)
        if start:                               # a spike
            i += 1
            continue
        v = 0
        for n in range(bits):
            b, bad = sample(t0, n + 1)
            v, noise = v | b << n, noise or bad
        stop, bad = sample(t0, bits + 1)
        err = (0 if stop else FE) | (NE if noise or bad else 0)
        if parity is not None and bin(v).count("1") & 1 != parity:
            err |= PE
        out.append(v | err << 9)
        i = int((t0 + (bits + 1.5) * step) * 2) + 1      # the next start: an edge after the stop bit's samples


class Usart(Base):
    """USART with an STM32F1-style register file (N32G45x).  Subclasses
    change the offsets/bits for the newer STM32 USART (ISR/ICR/RDR/TDR)."""

    O_STS, O_RDR, O_TDR, O_BRR, O_CR1, O_CR2, O_CR3 = 0x00, 0x04, 0x04, 0x08, 0x0C, 0x10, 0x14
    CR1_UE, CR1_RE = 1 << 13, 1 << 2
    STS_RESET = 0xC0
    DMA_REG = 0x04          # the data register: the one DMA transfers are modelled for
    TXE, TC, RXNE, IDLE, ORE = 0x80, 0x40, 0x20, 0x10, 0x08
    CR3_DMAR = 0x40

    def __init__(self, machine, name, base):
        self.device: Optional[UartDevice] = None
        #: what comes over the line: bytes, with PE, FE and NE in bits 9 to 11
        self.rx: deque = deque()
        #: characters received behind the one in the data register (a receive FIFO)
        self._fifo: deque = deque()
        self.rx_event = None
        self.idle_event = None
        self.tx_listeners: List[Callable[[bytes], None]] = []
        self.dma_rx = None
        self.tx_total = 0
        self.rx_total = 0
        #: lose a byte that arrives while the previous one is unread and set ORE, as
        #: the hardware does; off, such bytes wait on the line
        self.strict_rx = False
        #: bytes that found the previous one unread (held, or lost with strict_rx)
        self.rx_overruns = 0
        self._held = False
        #: strict mode: baud rate of what is on the other end of the line, if known
        self.line_baud: Optional[int] = None
        #: transmit side: the event that ends the frame on the line, the bytes behind it, a DMA block
        self._tx_ev = None
        self._tx_hold: deque = deque()
        self._tx_first = 0          # how many of them go before the DMA block
        self._tx_dma = None
        self._tx_prev: list = []    # the blocks before it that have not left yet; the last item: held bytes behind each
        #: the channel that sends, and whether the byte on the line is lost (the transmitter went off)
        self.dma_tx = None
        self._cut = False
        self._break_ev = None       # the end of a requested break
        #: status flags the CPU has seen set: a data access after that clears some of them
        self._seen = 0
        #: a loop that polls the status register: when, registers, status, (cycles, counter) of a turn, equal turns
        self._polled = (0, None, 0, None, 0)
        #: fallback peripheral-clock divider when the RCC is not the N32 model (see pclk)
        self.pclk_div = 1 if name in self.APB2_UARTS else 2
        super().__init__(machine, name, base)
        self.register_levels()

    def reset(self):
        super().reset()
        self.regs[self.O_STS] = self.STS_RESET
        for ev in (self.rx_event, self.idle_event, self._tx_ev, self._tx_dma and self._tx_dma[0],
                   self._break_ev, *(rec[0] for rec in self._tx_prev)):
            if ev:
                ev.cancel()
        self.rx_event = self.idle_event = None
        self._tx_ev = self._tx_dma = self.dma_tx = self._break_ev = None
        self._tx_prev, self._tx_first = [], 0
        self._cut, self._seen = False, 0
        self._tx_hold.clear()
        self._polled = (0, None, 0, None, 0)
        self.rx.clear()
        self._fifo.clear()
        self.dma_rx = None

    @property
    def addr_dat(self) -> int:
        return self.base + self.O_TDR

    #: UARTs on APB2 (the rest are on APB1)
    APB2_UARTS = ("USART1", "UART6", "UART7")

    def pclk(self) -> int:
        """The UART's APB clock, from the RCC prescalers (CFG PPRE1/PPRE2), e.g.
        36 MHz on APB1 with HCLK 144 MHz and APB1 = HCLK/4."""
        rcc = self.m.bus.peripherals.get("RCC")
        if type(rcc) is not Rcc:        # the STM32 builds reuse this class on their own clock tree
            return self.m.clock.hz // (rcc.apb_div(self.name) if isinstance(rcc, Rcc) else self.pclk_div)
        ppre = (rcc.regs.get(0x04, 0) >> (11 if self.name in self.APB2_UARTS else 8)) & 7
        return self.m.clock.hz // (1 if ppre < 4 else 2 << (ppre - 4))

    def baud(self) -> int:
        brr = self.regs.get(self.O_BRR, 0)
        if not brr:
            return 115200
        return max(1, int(self.pclk() / brr))

    #: length of the stop bits by CTRL2.STPB
    STOP_BITS = (1, 0.5, 2, 1.5)

    def frame_bits(self) -> float:
        """Bits per frame: start, 8 or 9 data bits (one of them the parity, if on), stop."""
        return (10 if self.regs.get(self.O_CR1, 0) & 0x1000 else 9) + self.STOP_BITS[self.regs.get(0x10, 0) >> 12 & 3]

    def byte_cycles(self) -> int:
        b = min(self.baud(), 2_000_000)
        return self.m.clock.us_to_cycles(self.frame_bits() * 1_000_000 / b)

    def level(self):
        sts = self.regs.get(self.O_STS, 0)
        c1 = self.regs.get(self.O_CR1, 0)
        on = bool((sts & 0x80 and c1 & 0x80) or (sts & 0x40 and c1 & 0x40) or
                  (sts & 0x20 and c1 & 0x20) or (sts & 0x10 and c1 & 0x10) or (sts & 0x08 and c1 & 0x20) or
                  (sts & PE and c1 & 0x100) or
                  (sts & 0x0E and self.regs.get(self.O_CR3, 0) & 0x41 == 0x41))      # ERRIEN with DMARXEN
        return {self.name: on}

    def _set(self, bits):
        self.regs[self.O_STS] = self.regs.get(self.O_STS, 0) | bits

    def _clr(self, bits):
        self.regs[self.O_STS] = self.regs.get(self.O_STS, 0) & ~bits

    def read32(self, off):
        if off == self.O_RDR:
            v = self.regs.get(self.O_RDR, 0)
            # reading the data register clears RXNE; the error flags and IDLE only after a
            # read of the status register that showed them (F1-style parts)
            self._clr(self.RXNE | self._seen & 0x1F)
            self._seen &= ~0x1F
            if self._fifo:
                self._to_data(self._fifo.popleft())
            self._schedule_rx()
            return v
        if off == self.O_STS:
            self._seen = sts = self.regs.get(off, 0)
            self._wait_polled(sts)
            return self.regs.get(off, 0)
        return self.regs.get(off, 0)

    def _wait_polled(self, sts: int) -> None:
        """A loop that does nothing but wait for the byte the CPU wrote to leave need
        not run (see :meth:`Machine.skip_loop`).  It reads the same status at
        the same distance, a few instructions apart, and changes no register
        but one that counts down to a time-out, the way the vendors' code
        waits.  Handlers always run: what they wait for may be another flag."""
        m = self.m
        if self._tx_ev is None or not m.running or m.nvic.active:
            return
        now, regs = m.counter.total(), m.rr_many(ALL_REGS)      # the CPU's time: steady at any cpu_speed
        t0, regs0, sts0, step0, n = self._polled
        step = None
        if sts == sts0 and now - t0 < 200 and regs0:
            diff = [i for i, r in enumerate(regs) if r != regs0[i]]
            if not diff:
                step = now - t0, None
            elif len(diff) == 1 and regs0[diff[0]] - regs[diff[0]] == 1:
                step = now - t0, diff[0]
        n = n + 1 if step and step == step0 else 0
        if n >= 2:
            period, counter = step
            period = m.clock_period(period)
            turns = int((self._tx_ev.when - m.now()) // period)
            if counter is not None:
                turns = min(turns, regs[counter] - 2)       # the time-out itself is the loop's business
            m.skip_loop(period, turns, counter)
            step, n = None, 0
        self._polled = now, regs, sts, step, n

    def write32(self, off, v):
        if off == self.O_TDR:
            self._tx_byte(v & 0xFF)
            return
        if off == self.O_STS:
            # F1-style: writing 0 clears TXC/RXDNE (rc_w0)
            self.regs[self.O_STS] = (self.regs.get(self.O_STS, 0) & (v | ~0x360)) & 0x3FF
            self._seen &= self.regs[self.O_STS]
            return
        old = self.regs.get(off, 0)
        if off == self.O_CR1 and self.O_TDR == self.O_RDR and v & ~old & 1:             # SDBRK
            self._send_break(lambda: self.regs.__setitem__(off, self.regs.get(off, 0) & ~1))
        if off == self.O_BRR and v != old and self.m.strict and self.regs.get(self.O_CR1, 0) & self.CR1_UE:
            self.m.violation("uart", self.name + " brcf", f"{self.name}: baud rate changed while it is enabled; the "
                             "manual contradicts itself on whether that takes effect", note=True)
        self.regs[off] = v
        if off in (self.O_CR1, self.O_CR3):
            if off == self.O_CR1:
                if self.m.strict and old & ~v & (8 | self.CR1_UE):
                    self._switched_off(old & ~v & 8)
            else:
                if v & ~old & 0x80 and self.dma_tx is not None:
                    self.dma_tx.request()
                if v & ~old & self.CR3_DMAR:
                    self._dma_unread()
            self.update_irq()
            self._schedule_rx()

    def _switched_off(self, txen: int) -> None:
        """Strict mode: the transmitter went off.  Without TXEN the frame on the line
        is garbled, without UEN it still ends; what waits behind it is lost."""
        lost = len(self._tx_hold)
        if self._tx_dma is not None:
            n = len(self._tx_dma[2])
            self.dma_tx.stop()                      # its flags do not come any more
            lost += n - len(self._tx_dma[2])
        elif self._tx_ev is None:
            return
        self._tx_hold.clear()
        self._tx_first = 0
        for rec in self._tx_prev:
            rec[4] = 0
        self._cut = bool(txen)
        if txen or lost:
            self.m.violation("uart", self.name + " cut", f"{self.name} is switched off while it still sends")

    def _garble_last(self, data: bytes) -> bytes:
        if self._cut and data:
            data = data[:-1] + bytes((data[-1] ^ 0xA5,))
        self._cut = False
        return data

    def _format(self):
        """Data bits of a character with its parity bit, and the parity (see :func:`receive`)."""
        c1 = self.regs.get(self.O_CR1, 0)
        return int(self.frame_bits() - self.STOP_BITS[self.regs.get(self.O_CR2, 0) >> 12 & 3]) - 1, \
            c1 >> 9 & 1 if c1 & 0x400 else None

    def tolerance(self) -> float:
        """How far the other end's baud rate may be off, by the manual, if noise counts as an error."""
        return 0.0333 if self.regs.get(self.O_BRR, 0) & 15 else 0.0375

    def _one_sample(self) -> bool:
        return False

    def _same_line(self) -> bool:
        """Whether both ends of the line have the same baud rate and format, as far as known."""
        brr = self.regs.get(self.O_BRR, 0)
        baud = self.baud() if brr >= 16 else 0      # the smallest divider is 1
        if baud:
            if not self.line_baud:
                return True
            if abs(baud / self.line_baud - 1) < self.tolerance():
                if self._format() == (8, None):
                    return True
                self.m.violation("uart", self.name + " format", f"{self.name} uses 9 data bits or a parity bit, what is "
                                 "connected to it 8 data bits without parity")
                return False
        self.m.violation("uart", self.name + " baud", f"{self.name} runs at {baud} baud, what is connected to it at "
                         f"{self.line_baud}" if baud else f"{self.name} is used without a baud rate")
        return False

    def _bit_ratio(self) -> float:
        """How long a bit here is, in bits of the other end."""
        return (self.line_baud or 115200) / self.baud()

    def _hear(self, data: bytes) -> List[int]:
        """Strict mode: ``data`` of the other end (8 data bits, 1 stop bit) as it is received here."""
        if self._same_line():
            return list(data)
        if self.regs.get(self.O_BRR, 0) < 16:
            return []                               # no clock for the receiver
        line: List[int] = []
        for b in data:
            line += [0, 0] + [b >> n // 2 & 1 for n in range(16)] + [1, 1]
        return receive(line, self._bit_ratio(), *self._format(), self._one_sample())

    def _line(self, data: bytes) -> bytes:
        """Strict mode: ``data`` sent here as the other end receives it.  What that one does with a
        character without a stop bit is not known: here it drops it."""
        if self._same_line():
            return data
        if self.regs.get(self.O_BRR, 0) < 16:
            return b""
        bits, parity = self._format()
        mask = (1 << bits - (parity is not None)) - 1
        stop = [1] * int(2 * self.STOP_BITS[self.regs.get(self.O_CR2, 0) >> 12 & 3])
        line = []
        for b in data:
            b &= mask
            if parity is not None:
                b |= (bin(b).count("1") + parity & 1) << bits - 1
            line += [0, 0] + [b >> n // 2 & 1 for n in range(2 * bits)] + stop
        return bytes(c & 0xFF for c in receive(line, 1 / self._bit_ratio(), 8) if not c >> 9 & FE)

    def _send_break(self, done) -> None:
        """A break is requested: ``done`` when it is over.  Who is on the other end does not see it."""
        if self._break_ev is not None:
            self._break_ev.cancel()
        self._break_ev = self.m.clock.at(self.m.now() + self.byte_cycles(), done, self.name + "-break")
        if self.m.strict:
            self.m.violation("unmodelled", self.name + " break", f"{self.name}: a break is not passed on to the other end",
                             note=True)

    def _tx_off(self) -> bool:
        """Strict mode: the firmware sends while its transmitter is off."""
        if not self.m.strict or self.regs.get(self.O_CR1, 0) & self.CR1_UE and self.regs.get(self.O_CR1, 0) & 8:
            return False
        # the firmware may rely on the bootloader for more than the clock: nobody knows how that leaves the port
        rcc = self.m.bus.peripherals.get("RCC")
        left = False
        if getattr(rcc, "left_on", None) and self.O_CR1 not in self.regs:
            reg, bit = CLOCK_MAPS[rcc.PART].clocks[self.name]
            left = bool(rcc.left_on.get(reg, 0) >> bit & 1)
        self.m.violation("uart", self.name + " tx", f"{self.name} sends " + (
            "without having set it up: that is up to the bootloader" if left else "with its transmitter off"), note=left)
        return True

    def tx_depth(self) -> int:
        """Bytes the data register holds behind the one on the line."""
        return 1

    def _clear_tc(self) -> None:
        """Data was written: with one data register that clears TC only after a
        read of the status register that showed it."""
        if self.O_RDR != self.O_TDR or self._seen & self.TC:
            self._clr(self.TC)
            self._seen &= ~self.TC

    def _tx_byte(self, b: int) -> None:
        """The CPU wrote ``b``: on the line at once if it is free, else it waits
        with TXE clear while the data register is full."""
        if self._tx_off():
            return
        self._clear_tc()
        if self._tx_ev is None and self._tx_dma is None:
            self._tx_frame(b, self.m.now())
        elif len(self._tx_hold) < self.tx_depth():
            self._tx_hold.append(b)
        else:
            self._tx_hold[-1] = b                   # overwritten before it was sent
        if len(self._tx_hold) >= self.tx_depth():
            self._clr(self.TXE)
        else:
            self.update_irq()

    def _tx_frame(self, b: int, start: int) -> None:
        def end():
            self._tx_ev = None
            if self._tx_first or self._tx_hold and not self._tx_dma:
                self._tx_first = max(0, self._tx_first - 1)
                self._tx_frame(self._tx_hold.popleft(), self.m.clock.cycles)
                self._set(self.TXE)
            elif not self._tx_dma:
                self._set(self.TXE | self.TC)
            elif len(self._tx_hold) < self.tx_depth():      # else a byte waits behind the block
                self._set(self.TXE)
            self._tx(self._garble_last(bytes((b,))) if self._cut else bytes((b,)))
            self.update_irq()
        self._tx_ev = self.m.clock.at(start + self.byte_cycles(), end, self.name + "-tx")

    def _tx(self, data: bytes) -> None:
        if self.m.strict:
            data = self._line(data)
        if not data:
            return
        self.tx_total += len(data)
        pins = self.m.pins
        if pins is not None and not pins.out(self.signal("TX")):
            return
        if self.device:
            self.device.on_tx(data)
        for l in self.tx_listeners:
            l(data)

    # -- receive side ----------------------------------------------------
    def inject(self, data: bytes) -> None:
        """Queue bytes to be received by the MCU at line speed."""
        if self.m.strict and not self._listening():
            return                          # nobody hears them
        if not self.rx:
            self._held = False
        self.rx.extend(self._hear(data) if self.m.strict else data)
        self._schedule_rx()

    def inject_break(self) -> None:
        """The other end holds the line low for more than a frame: a zero with a framing error."""
        if not self.m.strict or self._listening():
            self.rx.append(FE << 9)
            self._schedule_rx()

    def _listening(self) -> bool:
        gate = self.m.bus.gate
        pins = self.m.pins
        return self.rx_enabled() and (gate is None or gate.enabled(self.name)) and \
            (pins is None or pins.into(self.signal("RX")))

    def signal(self, what: str) -> str:
        """The pin function of ``RX`` or ``TX``: half duplex (HDMEN, HDSEL) has both on the TX pin."""
        return f"{self.name}_{'TX' if self.regs.get(self.O_CR3, 0) & 8 else what}"

    def rx_enabled(self) -> bool:
        c1 = self.regs.get(self.O_CR1, 0)
        return bool(c1 & self.CR1_UE) and bool(c1 & self.CR1_RE)

    def rx_depth(self) -> int:
        """Characters that wait to be read before one is lost: more than one only with the FIFO of newer USARTs."""
        return 1

    def _schedule_rx(self) -> None:
        if self.rx and self.rx_event is None and self.rx_enabled():
            self.rx_event = self.m.clock.after(self.byte_cycles(), self._rx_byte, self.name + "-rx")

    def _rx_byte(self) -> None:
        self.rx_event = None
        if self.m.strict and not self._listening():
            self.rx.clear()
        if not self.rx or not self.rx_enabled():
            return
        dma = self.dma_rx if (self.regs.get(self.O_CR3, 0) & self.CR3_DMAR) else None
        if dma is not None and dma.active() and (dma.ndtx or self.O_RDR != self.O_TDR):
            b = self.rx.popleft()
            self._set(b >> 9)                   # before the DMA: who it tells may look
            dma.push(b & 0xFF)
            self.rx_total += 1
        else:
            unread = self.regs.get(self.O_STS, 0) & self.RXNE and len(self._fifo) + 1 >= self.rx_depth()
            if unread and not self._held:
                self.rx_overruns += 1
                if self.m.strict:
                    # the CPU stood still for a flash operation: shipped firmware loses bytes that way too
                    excuse = ", during a flash operation" if self.m.flash_held(self.byte_cycles()) else self._loss_excuse()
                    self.m.violation("uart", f"{self.name} overrun{excuse}", f"{self.name} lost received bytes that "
                                     "were not read in time" + excuse, note=bool(excuse))
            if unread and not self.strict_rx:
                # previous byte not consumed: hold the line (flow control)
                self._held = True
                self.rx_event = self.m.clock.after(self.byte_cycles(), self._rx_byte, self.name + "-rx")
                return
            self._held = False
            b = self.rx.popleft()
            if unread:
                self._overrun(b)
            else:
                self.rx_total += 1
                if self.regs.get(self.O_STS, 0) & self.RXNE:
                    self._fifo.append(b)
                else:
                    self._to_data(b)
        if self.rx:
            self.rx_event = self.m.clock.after(self.byte_cycles(), self._rx_byte, self.name + "-rx")
        else:
            if self.idle_event:
                self.idle_event.cancel()
            self.idle_event = self.m.clock.after(self.byte_cycles(), self._idle, self.name + "-idle")
        self.update_irq()

    def _to_data(self, b: int) -> None:
        """A received character moves to the data register, and its errors to the status."""
        self.regs[self.O_RDR] = b & 0x1FF
        self._set(self.RXNE | b >> 9)

    def _overrun(self, b: int) -> None:
        """``b`` is received while there is no room: lost."""
        self._set(self.ORE)

    def _loss_excuse(self) -> str:
        """Strict mode: why the loss of a byte is only a note, if it is."""
        return ""

    def _idle(self) -> None:
        self.idle_event = None
        if not self.rx:
            self._set(self.IDLE)
            self.update_irq()

    def dma_ahead(self) -> int:
        """How long before the end of a block the DMA has written its last byte: that one
        waits in the data register while the one before it is on the line."""
        return 2 * self.byte_cycles()

    def dma_from_memory(self, ch, data: bytes) -> Optional[int]:
        self.dma_tx = ch
        if self.m.strict and not self.regs.get(self.O_CR3, 0) & 0x80:       # DMATXEN off: no requests yet
            return None
        clock, bc, start = self.m.clock, self.byte_cycles(), self.m.now()
        if self._tx_dma is not None:                # what is left of the block before goes first
            prev = self._tx_dma                     # and the bytes the CPU wrote since
            prev[4] = len(self._tx_hold) - self._tx_first - sum(r[4] for r in self._tx_prev)
            self._tx_prev.append(prev)
            start = max(start, prev[0].when + bc * prev[4])
        elif self._tx_ev is not None:               # behind the bytes the CPU wrote
            self._tx_first = len(self._tx_hold)
            start = self._tx_ev.when + bc * self._tx_first
        self._clear_tc()
        if self._tx_off():
            data = b""

        def done():
            block = self._garble_last(rec[2])
            if self._tx_dma is not rec:             # another block follows without a gap
                self._tx_prev.remove(rec)
                if rec[4]:                          # but these bytes go before it
                    self._tx_first = rec[4] - 1
                    self._tx_frame(self._tx_hold.popleft(), clock.cycles)
                    self._set(self.TXE)
                    self.update_irq()
                self._tx(block)                     # last: who gets it may reset the USART
                return
            self._tx_dma = None
            # a circular channel goes on without a gap: no TC between its passes
            more = self._tx_hold or ch.active() and ch.cfg() & 0x20
            self._set(self.TXE if more else self.TXE | self.TC)
            if self._tx_hold and self._tx_ev is None:
                self._tx_frame(self._tx_hold.popleft(), clock.cycles)
            self._tx(block)                         # after that: who gets it may write as well
            self.update_irq()
        end = start + bc * len(data)
        self._tx_dma = rec = [clock.at(end, done, self.name + "-txc"), done, data, start, 0]
        return end - clock.cycles

    def dma_stopped(self) -> None:
        """The channel was disabled: the byte on the line still leaves, the rest does not."""
        if self._tx_dma is None:
            return
        ev, done, data, start, _ = self._tx_dma
        now, bc = self.m.now(), self.byte_cycles()
        n = min(len(data), max(0, -((start - now) // bc)))
        if n < len(data):
            ev.cancel()
            self._tx_dma[0] = self.m.clock.at(start + n * bc, done, self.name + "-txc")
            self._tx_dma[2] = data[:n]

    def dma_to_memory(self, ch) -> None:
        self.dma_rx = ch
        self._dma_unread()
        self._schedule_rx()

    def _dma_unread(self) -> None:
        """The receive DMA goes on: what waits in the data register, and in the FIFO behind it, is the first it takes."""
        ch = self.dma_rx
        while ch is not None and self.regs.get(self.O_STS, 0) & self.RXNE and \
                self.regs.get(self.O_CR3, 0) & self.CR3_DMAR and ch.active() and ch.ndtx:
            self._clr(self.RXNE)
            b = self.regs.get(self.O_RDR, 0)
            if self._fifo:
                self._to_data(self._fifo.popleft())
            ch.push(b & 0xFF)


# --------------------------------------------------------------------------- DMA
_PACK = {1: "<%dB", 2: "<%dH", 4: "<%dI"}

#: the requests of each DMA by their number in CHSELx (used once CHMAPEN is set), one line per
#: channel: without the remap a channel answers those of its line
DMA_REQUESTS = {
    "DMA1": ("ADC1 UART5_TX I2C3_TX TIM2_CH3 TIM4_CH1",
             "USART3_TX I2C3_RX TIM1_CH1 TIM2_UP TIM3_CH3 SPI1_RX",
             "USART3_RX TIM1_CH2 TIM3_CH4 TIM3_UP SPI1_TX",
             "USART1_TX TIM1_CH4 TIM1_TRIG TIM1_COM TIM4_CH2 SPI2_RX I2C2_TX",
             "USART1_RX TIM1_UP SPI2_TX TIM2_CH1 TIM4_CH3 I2C2_RX",
             "USART2_RX TIM1_CH3 TIM3_CH1 TIM3_TRIG I2C1_TX",
             "USART2_TX TIM2_CH2 TIM2_CH4 TIM4_UP I2C1_RX",
             "ADC2 UART5_RX"),
    "DMA2": ("TIM5_CH4 TIM5_TRIG TIM8_CH3 TIM8_UP SPI3_RX UART6_RX",
             "TIM8_CH4 TIM8_TRIG TIM8_COM TIM5_CH3 TIM5_UP SPI3_TX UART6_TX",
             "TIM8_CH1 UART4_RX TIM6_UP DAC1",
             "TIM5_CH2 SDIO TIM7_UP DAC2",
             "ADC3 TIM8_CH2 TIM5_CH1 UART4_TX",
             "QSPI_RX I2C4_TX UART7_RX",
             "QSPI_TX I2C4_RX UART7_TX",
             "ADC4 DVP"),
}
_ALL_REQUESTS = {q for lines in DMA_REQUESTS.values() for line in lines for q in line.split()}


class DmaChannel:
    def __init__(self, dma: "Dma", idx: int):
        self.dma = dma
        self.idx = idx  # 1-based
        self.off = 0x08 + (idx - 1) * 0x14
        self.pos = 0
        self.total = 0
        #: raise the half-transfer flag (a board model may switch it off when the
        #: firmware does nothing on it, to save an interrupt per transfer)
        self.half_transfer = True
        #: counts the starts and stops: an event of an earlier transfer finds it changed
        self.gen = 0
        self._sink = None
        self._waiting = False
        self._first = 0             # item a waiting transfer goes on from
        #: how often it was disabled (a transfer that ends disables it without counting here)
        self.stops = 0
        self.ended = False          # disabled by the end of its transfer, not by the firmware
        #: the peripheral whose own requests the channel answers
        self.owner = None
        #: lists a channel that nobody asks for an item, once that is certain
        self._judge = None

    def cfg(self) -> int:
        return self.dma.regs.get(self.off, 0)

    def active(self) -> bool:
        return bool(self.cfg() & 1)

    @property
    def ndtx(self) -> int:
        return self.dma.regs.get(self.off + 4, 0) & 0xFFFF

    @property
    def paddr(self) -> int:
        return self.dma.regs.get(self.off + 8, 0) & -min(self.psize(), 4)       # the low bits are ignored

    @property
    def maddr(self) -> int:
        return self.dma.regs.get(self.off + 12, 0) & -min(self.msize(), 4)

    def msize(self) -> int:
        return 1 << ((self.cfg() >> 10) & 3)

    def psize(self) -> int:
        return 1 << ((self.cfg() >> 8) & 3)

    def flag(self, bits: int) -> None:
        sh = 4 * (self.idx - 1)
        regs = self.dma.regs
        regs[0x00] = regs.get(0x00, 0) | ((bits | 1) << sh)
        if regs.get(self.off, 0) & 0xE:     # only an enabled flag can raise the interrupt
            self.dma.update_irq(self.idx)

    def _bad_memory(self, addr: int) -> bool:
        """An access to memory that is not there; whether that ends the transfer (strict mode, transfer error)."""
        m = self.dma.m
        if not m.strict:
            log.warning("%s ch%d bad memory address 0x%08x", self.dma.name, self.idx, addr)
            return False
        m.violation("memory", f"{self.dma.name}.{self.idx}", f"{self.dma.name} channel {self.idx} uses 0x{addr:08x}, "
                    "where there is no memory it can use")
        self.dma.regs[self.off] = self.cfg() & ~1
        self.stop()
        self.flag(0x8)
        return True

    def _write(self, addr: int, data: bytes) -> bool:
        """Store ``data``; False if the transfer ends here."""
        try:
            if self.dma.m.strict and not self.dma.m.is_ram(addr, len(data), dma=True):
                raise ValueError(addr)
            self.dma.m.write(addr, data)
        except Exception:                                       # noqa: BLE001 - UcError, or ours
            return not self._bad_memory(addr)
        return True

    def _read(self, addr: int, n: int) -> bytes:
        """``n`` bytes of memory; UcError where the DMA reaches none."""
        m = self.dma.m
        if m.strict and m.is_ram(addr, n) and not m.is_ram(addr, n, dma=True):
            raise UcError(UC_ERR_READ_UNMAPPED)
        return m.read(addr, n)

    def _complete(self) -> None:
        """All items are transferred (not circular): on the N32 that also disables the channel."""
        self._waiting = False
        if self.dma.N32:
            self.dma.regs[self.off] = self.cfg() & ~1
            self.ended = True
        self.flag(0x2)

    def push(self, value: int) -> None:
        """Peripheral -> memory transfer of one item (USART RX, ADC, ...)."""
        if not self.active():
            return
        n = self.ndtx
        if n == 0:
            return
        size = self.msize()
        step = size if self.cfg() & 0x80 else 0
        addr = self.maddr + self.pos * step
        mask = (1 << 8 * min(size, self.psize())) - 1          # read with PSIZE, stored with MSIZE
        if not self._write(addr, (value & mask).to_bytes(size, "little")):
            return
        self.pos += 1
        n -= 1
        self.dma.regs[self.off + 4] = n
        if n == self.total // 2 and self.half_transfer:
            self.flag(0x4)
        if n == 0:
            if self.cfg() & 0x20:  # circular
                self.flag(0x2)
                self.dma.regs[self.off + 4] = self.total
                self.pos = 0
            else:
                self._complete()

    def request_item(self, paddr: int) -> None:
        """One request of a peripheral that is not the transfer's own end (a timer):
        move one item between memory and ``paddr``."""
        cfg, bus = self.cfg(), self.dma.m.bus
        if not cfg & 1 or cfg & 0x4000 or not self.ndtx:
            return
        self._judge = None
        if not cfg & 0x10:
            self.push(bus.read(paddr, self.psize()))
            return
        value = self.pull()
        if value is not None:
            bus.write(paddr, value & (1 << 8 * self.psize()) - 1, self.psize())

    def pull(self) -> Optional[int]:
        """Memory -> peripheral transfer of one item, for a peripheral that asks for
        each (its ``dma_from_memory`` answered None); None if there is none left."""
        n = self.ndtx
        if not self.active() or n == 0:
            return None
        size, step = self.msize(), self.msize() if self.cfg() & 0x80 else 0
        addr = self.maddr + self.pos * step
        try:
            v = int.from_bytes(self._read(addr, size), "little")
        except UcError:
            if self._bad_memory(addr):
                return None
            raise
        self._waiting = False
        self.pos += 1
        n -= 1
        self.dma.regs[self.off + 4] = n
        if n == self.total // 2 and self.half_transfer:
            self.flag(0x4)
        if n == 0:
            if self.cfg() & 0x20:  # circular
                self.flag(0x2)
                self.dma.regs[self.off + 4] = self.total
                self.pos = 0
            else:
                self._complete()
        return v

    def push_many(self, values) -> None:
        """Peripheral -> memory transfer of several items (an ADC sequence):
        the same as :meth:`push` for each, with one memory write per run of
        items that doesn't wrap."""
        cfg = self.cfg()
        if not cfg & 1:
            return
        size = 1 << ((cfg >> 10) & 3)
        if not cfg & 0x80 or len(values) == 1:   # no memory increment: item by item
            for v in values:
                self.push(v)
            return
        regs = self.dma.regs
        mask = (1 << 8 * min(size, self.psize())) - 1
        i = 0
        while i < len(values):
            n = regs.get(self.off + 4, 0) & 0xFFFF
            if n == 0:
                return
            k = min(n, len(values) - i)
            half = self.total // 2
            if self.half_transfer and n > half > n - k:
                k = n - half                     # stop at the half-transfer point
            chunk = values if k == len(values) else values[i:i + k]
            addr = self.maddr + self.pos * size
            data = struct.pack(_PACK[size] % len(chunk), *[v & mask for v in chunk])
            if not self._write(addr, data):
                return
            self.pos += k
            n -= k
            i += k
            regs[self.off + 4] = n
            if n == self.total // 2 and self.half_transfer:
                self.flag(0x4)
            if n == 0:
                if cfg & 0x20:  # circular
                    self.flag(0x2)
                    regs[self.off + 4] = self.total
                    self.pos = 0
                else:
                    self._complete()

    def start(self) -> None:
        self.gen += 1
        self._waiting = False
        self.pos = 0
        self.total = self.ndtx
        cfg = self.cfg()
        owner = self.dma.m.bus.owner(self.paddr) if self.paddr else None
        if owner is not None and hasattr(owner, "_find"):  # page shared by several blocks
            owner = owner._find(self.paddr - owner.base) or owner
        self._sink = self.owner = self._judge = None
        if cfg & 0x4000:  # mem2mem
            if self.total:
                self._copy()
            return
        if owner is None or not (self._served(owner) if self.dma.N32 else self.dma.reaches(self, owner)):
            return
        self.owner = owner
        if cfg & 0x10:  # memory -> peripheral
            self._sink = getattr(owner, "dma_from_memory", None)
            if self._sink is not None and self.total:
                self._send()
        else:  # peripheral -> memory
            src = getattr(owner, "dma_to_memory", None)
            if src is not None:
                src(self)

    def _served(self, owner) -> bool:
        """Whether the requests of the peripheral at PADDR itself reach this channel (N32G45x)."""
        cfg, m, me = self.cfg(), self.dma.m, f"{self.dma.name} channel {self.idx}"
        off, own = self.paddr - owner.base, getattr(owner, "DMA_REG", None)
        if off == own:
            if m.strict and cfg & 0x40 and self.total > 1:
                m.violation("dma", me + " pinc", f"{me} increments the address of {owner.name}'s data register")
            req = owner.name if isinstance(owner, Adc) else owner.name + ("_TX" if cfg & 0x10 else "_RX")
            if req not in _ALL_REQUESTS or req in self._requests():
                return True
            if self._timers_ask():
                return False                    # a timer sets the pace (see request_item)
            text = f"{me} is set up for {req}, whose requests do not reach it"
            if not m.strict:
                log.warning(text)
                return True

            def judge():
                m.violation("dma", f"{me} {req}", text)
        else:
            if self._timers_ask():
                return False

            def judge():
                m.bus.note(owner, off, "DMA", 0)
                if m.strict:
                    m.violation("unmodelled", f"{self.dma.name}.{self.idx}", f"{me} is set up for {owner.name} "
                                f"{owner.reg_name(off)}: marsemu does not model such transfers", note=True)
        if off != own and own is not None or not any(
                q.startswith("TIM") and not q.endswith(("_TRIG", "_COM")) for q in self._requests()):
            judge()
            return False
        # the firmware may turn a timer's requests on only after the channel
        self._judge, gen = judge, self.gen

        def check():
            if gen == self.gen and self._judge is not None and not self._timers_ask():
                self._judge()
                self._judge = None
        m.clock.after_ms(100, check, self.dma.name + "-check")
        return False

    def _requests(self) -> List[str]:
        """The requests that reach this channel: those of its line, or the selected one (N32G45x)."""
        lines, regs = DMA_REQUESTS[self.dma.name], self.dma.regs
        if regs.get(0xA8, 0) & 1:
            return " ".join(lines).split()[regs.get(self.off + 0x10, 0) & 0x3F:][:1]
        return lines[self.idx - 1].split()

    def _timers_ask(self) -> bool:
        """Whether a timer's requests that reach this channel are on."""
        return any(p.asks_dma(self) for p in self.dma.m.bus.peripherals.values() if isinstance(p, N32Timer))

    #: bus time per item of a memory-to-memory transfer, in cycles (assumed)
    COPY_CYCLES = 4

    def _copy(self) -> None:
        """Memory to memory: at once, its flags after the bus time (N32G45x)."""
        cfg, n, m, clock = self.cfg(), self.total, self.dma.m, self.dma.m.clock
        mem = self.maddr, min(self.msize(), 4), cfg & 0x80
        per = self.paddr, min(self.psize(), 4), cfg & 0x40
        (src, size, inc), (dst, dsize, dinc) = (mem, per) if cfg & 0x10 else (per, mem)
        if self._register(src):
            items = [self._access(src + (i * size if inc else 0), size) for i in range(n)]
        else:
            k = n if inc else 1
            try:
                items = struct.unpack(_PACK[size] % k, self._read(src, k * size))
            except UcError:
                if self._bad_memory(src):
                    return
                raise
            items = items if inc else items * n
        mask = (1 << 8 * dsize) - 1
        if self._register(dst):
            for i, v in enumerate(items):
                self._access(dst + (i * dsize if dinc else 0), dsize, v & mask)
        else:
            items = items if dinc else items[-1:]
            if not self._write(dst, struct.pack(_PACK[dsize] % len(items), *[v & mask for v in items])):
                return
        self.dma.regs[self.off + 4] = 0
        if not self.dma.N32:
            self.flag(0x2)
            return
        gen = self.gen

        def half():
            if gen == self.gen:
                self.flag(0x4)

        def done():
            if gen == self.gen:
                self._complete()
        start = m.now()
        clock.at(start + self.COPY_CYCLES * (n // 2), half, f"{self.dma.name}-ch{self.idx}-half")
        clock.at(start + self.COPY_CYCLES * n, done, f"{self.dma.name}-ch{self.idx}")

    def _register(self, addr: int) -> bool:
        """Whether ``addr`` belongs to a peripheral marsemu knows."""
        if not 0x40000000 <= addr < 0x60000000:
            return False
        p = self.dma.m.bus.owner(addr)
        return not isinstance(p, UnknownPeripheral)

    def _access(self, addr: int, size: int, value: Optional[int] = None) -> int:
        """Read, or write ``value`` to, a register the way the CPU does."""
        off = addr & 3
        p, reg = self.dma.m.bus.route(addr - off)
        if value is None:
            return p.read(reg + off, size)
        p.write(reg + off, size, value)
        return value

    def stop(self) -> None:
        """The channel was disabled: nothing of its transfer happens any more."""
        if self._judge is not None and not self._timers_ask():
            self._judge()
        self._judge = None
        self.gen += 1
        self.stops += 1
        self._waiting = False
        stopped = getattr(getattr(self._sink, "__self__", None), "dma_stopped", None)
        if stopped is not None:
            stopped()

    def request(self) -> None:
        """The peripheral turned its transmit requests on: go on with a transfer that waits for them."""
        if self._waiting:
            self._send(self._first)

    #: bus time per item of a circular transfer to a peripheral model that reports none (assumed)
    PACE_US = 10

    def _send(self, first: int = 0) -> None:
        """Hand the items from ``first`` on to the peripheral: all of them, or
        half the buffer at a time in circular mode, so that firmware can refill
        the other half.  The peripheral answers with the cycles they take, or
        None while it makes no requests (it calls :meth:`request` later)."""
        cfg, n, size, clock = self.cfg(), self.total, self.msize(), self.dma.m.clock
        circular = cfg & 0x20
        end = n - n // 2 if circular and first == 0 else n
        step = size if cfg & 0x80 else 0
        try:
            if step == 1:
                data = self._read(self.maddr + first, end - first)
            else:
                data = bytes(self._read(self.maddr + i * step, 1)[0] for i in range(first, end))
        except UcError:
            if self._bad_memory(self.maddr):
                return
            raise
        self._first = first
        delay = self._sink(self, data)
        self._waiting = delay is None
        gen = self.gen
        if delay is None:
            if self.dma.m.strict:
                def check():
                    owner = self._sink.__self__
                    if gen == self.gen and self._waiting and self.active() and getattr(owner, "dma_off", lambda: True)():
                        name = owner.name
                        self.dma.m.violation("dma", f"{self.dma.name}.{self.idx} {name}", f"{self.dma.name} channel "
                                             f"{self.idx} waits for {name}, which or whose transmit DMA is not enabled")
                clock.after_ms(100, check, self.dma.name + "-check")
            return
        # the last item is written before the peripheral has sent it (N32G45x)
        ahead = getattr(self._sink.__self__, "dma_ahead", None) if self.dma.N32 and not circular else None
        ahead = ahead() if ahead else 0
        self.dma.regs[self.off + 4] = n - first if circular else 0

        def half():
            if gen == self.gen:
                self.flag(0x4)

        def done():
            if gen != self.gen:
                return
            if circular and first == 0 and self.half_transfer:
                self.flag(0x4)
            if not circular:
                self._complete()
                return
            if end == n:
                self.flag(0x2)
            self._send(end % n)
        if circular:
            delay = delay or clock.us_to_cycles(self.PACE_US * (end - first))
        elif self.half_transfer:
            if delay > 1:
                clock.after(delay // 2 - ahead, half, f"{self.dma.name}-ch{self.idx}-half")
            else:
                half()
        if delay:
            clock.after(delay - ahead, done, f"{self.dma.name}-ch{self.idx}")
        else:
            done()


def reset_peripheral(p) -> None:
    """Reset ``p`` alone, by its bit in the RCC or its own: the DMA goes on, and its
    channels serve the next requests of ``p``."""
    p.reset()
    for name in ("DMA1", "DMA2"):
        dma = p.m.bus.peripherals.get(name)
        for ch in dma.ch[1:] if isinstance(dma, Dma) else ():
            if ch.owner is p and ch.active() and ch.ndtx:       # none left: all of it was handed over
                setattr(p, "dma_tx" if ch.cfg() & 0x10 else "dma_rx", ch)


class Dma(Base):
    #: the N32G45x's rules: fixed or selected requests per channel, registers that are locked
    #: while the channel is on, a channel that is off after its last item, flags on the bus' time
    N32 = True

    def __init__(self, machine, name, base):
        self.ch = [None] + [DmaChannel(self, i) for i in range(1, 9)]
        super().__init__(machine, name, base)
        self.register_levels()

    def reset(self):
        super().reset()
        for ch in self.ch[1:]:
            if not ch.ended:            # else all its items are out already
                ch.stop()
            ch.ended = False

    def ch_level(self, i: int) -> bool:
        f = (self.regs.get(0x00, 0) >> (4 * (i - 1))) & 0xF
        return bool((f >> 1) & (self.regs.get(0x08 + (i - 1) * 0x14, 0) >> 1) & 0x7)

    def level(self):
        return {self._irq_for(i): self.ch_level(i) for i in range(1, 9)}

    def update_irq(self, idx: Optional[int] = None) -> None:
        """Pend the interrupt of channel ``idx`` (all channels if None) if its flags are up."""
        for i in ((idx,) if idx else range(1, 9)):
            if self.ch_level(i):
                n = self.irqs.get(self._irq_for(i))
                if n is not None and not self.m.nvic.pending[16 + n]:
                    self.m.nvic.set_pending(16 + n)

    def _level_of(self, name):
        for i in range(1, 9):
            if self._irq_for(i) == name:
                return lambda i=i: self.ch_level(i)
        return lambda: False

    def _irq_for(self, i: int) -> str:
        cache = self.__dict__.setdefault("_irq_cache", {})
        name = cache.get(i)
        if name is None:
            name = cache[i] = self._irq_name(i)
        return name

    def _irq_name(self, i: int) -> str:
        for name in self.irqs:
            if name.endswith((f"Channel{i}", f"CH{i}", f"_Ch{i}")) and name.startswith(self.name):
                return name
        return f"{self.name}_Channel{i}"

    def write32(self, off, v):
        if off == 0x04:  # INTCLR
            # a channel's global bit clears its other flags too, and the global flag
            # follows them (RM0440, 13.6.2, same INTCLR layout; the N32's
            # manual says of the global bit only that it clears the global flag)
            if self.m.strict and self.N32:
                g = v & 0x11111111
                if self.regs.get(0x00, 0) & 0xEEEEEEEE & g * 0xF & ~v:
                    self.m.violation("dma", self.name + " global clear", f"{self.name}: flags cleared with the global bit "
                                     "alone; by the manual that clears only the global flag", note=True)
            f = self.regs.get(0x00, 0) & ~(v | (v & 0x11111111) * 0xF) & 0xEEEEEEEE
            self.regs[0x00] = f | (f >> 1 | f >> 2 | f >> 3) & 0x11111111
            return
        if off == 0x00:
            return
        old = self.regs.get(off, 0)
        if self.N32:
            v = self._locked(off, old, v)
        self.regs[off] = v
        if off >= 0x08 and off < 0xA8 and (off - 0x08) % 0x14 == 0:
            ch = self.ch[(off - 0x08) // 0x14 + 1]
            if ch.ended:
                ch.ended = False
                if v & 1 and self.m.strict:
                    self.m.violation("dma", f"{self.name}.{ch.idx} rearm", f"{self.name} channel {ch.idx} is enabled again "
                                     "without a disable: relies on the end of a transfer to disable it", note=True)
            if v & 1 and not old & 1:
                ch.start()
            elif old & 1 and not v & 1:
                ch.stop()
            self.update_irq()

    def _locked(self, off: int, old: int, v: int) -> int:
        """What a write of ``v`` leaves in a register (N32G45x)."""
        if off >= 0xA8:
            if off == 0xA8 and v & ~old & 1:        # the selections start from their defaults
                for i in range(8):
                    self.regs[0x18 + 0x14 * i] = 0
            return v
        i, reg = divmod(off - 0x08, 0x14)
        if reg == 0x10:                             # CHSELx: only with the remap on
            if self.regs.get(0xA8, 0) & 1:
                return v
            if v and self.m.strict:
                self.m.violation("dma", self.name + " chsel", f"{self.name}: request selected while CHMAPEN is off")
            return old
        if not self.regs.get(0x08 + 0x14 * i, 0) & 1:
            return v
        if reg == 0:
            if not v & 1:
                return v
            new = old & ~0xE | v & 0xE              # the interrupt enables: the manual locks them too, once
        else:
            new = old
        if self.m.strict and (v != old):
            self.m.violation("dma", f"{self.name}.{i + 1} locked {reg if new != v else ''}", f"{self.name} channel {i + 1}: "
                             f"{self.reg_name(off)} written while the channel is on", note=new == v)
        return new


# --------------------------------------------------------------------------- Timers
class Timer(Base):
    """General-purpose timer, computed rather than stepped.

    A running timer keeps the cycle its counter was 0 at (``t0``).  Flags are
    raised when somebody looks; a clock event is only scheduled for an update
    or compare match that an interrupt or DMA request listens to.  The slave
    modes are ignored.

    A channel in output mode raises its flag when the counter reaches the compare
    value, whether the channel is enabled or not.  The prescaler, and reload and
    compare values with their preload bit set, take effect at the next update.

    The count is kept as a position in a *leg*: the ticks from one overflow or
    underflow to the next, all of them in one direction.  The STM32 builds share
    this class; there it counts up in every mode, and values written to a stopped
    timer take effect at once (see :attr:`MANUAL` and :class:`N32Timer`)."""

    #: follow the N32G45x manual in what was only compared with that one: the
    #: repetition counter, UPDIS, the direction, a reload value of 0, values that
    #: wait for an update in a stopped timer, too, and compare values beyond the reload
    MANUAL = False

    #: compare channels, where not 4
    CHANNELS = {"TIM6": 0, "TIM7": 0, "TIM14": 1, "TIM15": 2, "TIM16": 1, "TIM17": 1}

    CEN, UDIS, URS, OPM, ARPE = 1, 2, 4, 8, 0x80

    def __init__(self, machine, name, base):
        self.ev = None
        self.t0 = 0
        self.overflows = 0
        #: values still in effect until the next update, where they differ from the register
        self.held: Dict[int, int] = {}
        self._start_over()
        super().__init__(machine, name, base)
        self.register_levels()

    def _start_over(self) -> None:
        #: overflows to go before the one that makes an update event
        self.rep = 0
        #: the count is past the reload value: on to the end of the counter
        self.past = False
        #: counting down; centre-aligned
        self.down = self.centre = False
        #: DMA requests (bits as in STS) not sent yet
        self.requests = 0

    def reset(self):
        super().reset()
        self.regs[0x2C] = 0xFFFF
        if getattr(self, "ev", None):
            self.ev.cancel()
        self.ev = None
        self.held = {}
        self._start_over()

    def _irqname(self, kind: str) -> str:
        if self.name in ("TIM1", "TIM8"):
            return f"{self.name}_{'UP' if kind == 'up' else 'CC'}"
        return self.name

    def level(self):
        sts = self.regs.get(0x10, 0)
        en = self.regs.get(0x0C, 0)
        up = bool(sts & en & 1)
        cc = bool(sts & en & 0x1E)
        if len(self.irqs) <= 1:
            on = bool(sts & en & 0xFF)
            return {n: on for n in self.irqs} or {self.name: on}
        out = {}
        for n in self.irqs:
            if "_UP" in n:
                out[n] = up
            elif "_CC" in n:
                out[n] = cc
            else:
                out[n] = bool(sts & en & (0x80 if "_BRK" in n else 0x60))
        return out

    #: the counter's width
    COUNT_MASK = 0xFFFF

    #: timers on APB2 (the rest are on APB1)
    APB2_TIMERS = ("TIM1", "TIM8")

    def core_cycles_per_tick(self) -> int:
        """Core clocks per timer clock: a timer runs at its APB clock, doubled
        when that APB is divided (RCC CFG PPRE1/PPRE2), e.g. 72 MHz for TIM2-7
        with HCLK 144 MHz and APB1 = HCLK/4."""
        rcc = self.m.bus.peripherals.get("RCC")
        if type(rcc) is not Rcc:        # the STM32 builds reuse these timers on their own clock tree
            return rcc.timer_div(self.name) if isinstance(rcc, Rcc) else 1
        cfg = rcc.regs.get(0x04, 0)
        if self.name in self.APB2_TIMERS and rcc.regs.get(0x2C, 0) & 1 << 29:      # TIMCLKSEL: from SYSCLK
            return 1
        ppre = (cfg >> (11 if self.name in self.APB2_TIMERS else 8)) & 7
        apb_div = 1 if ppre < 4 else 2 << (ppre - 4)
        return 1 if apb_div == 1 else apb_div // 2

    def _active(self, off: int, default: int = 0) -> int:
        """The value of a register that is in effect."""
        return self.held.get(off, self.regs.get(off, default))

    def _tick(self) -> int:
        """Core clocks per count."""
        return ((self._active(0x28) & 0xFFFF) + 1) * self.core_cycles_per_tick()

    def _top(self) -> int:
        """The count the counter wraps after."""
        return self.COUNT_MASK if self.past else self._active(0x2C, 0xFFFF) & self.COUNT_MASK

    def _blocked(self) -> bool:
        """Manual: "When the AR value is null, the counter does not work"."""
        return self.MANUAL and not self._top()

    def _leg(self) -> int:
        """Counts from one overflow or underflow to the next (centre-aligned: up to AR, or back to 0)."""
        return self._top() + (not self.centre)

    def period(self) -> int:
        """Core clocks from one overflow or underflow to the next."""
        return self._tick() * self._leg()

    def _pos(self, count: int) -> int:
        """Where in its leg the counter is at ``count``, and the count at a position."""
        return self._top() - count if self.down else count

    def _set_count(self, count: int) -> None:
        """Continue from ``count`` (in a running timer)."""
        self._check_top(count)
        self.t0 = self.m.clock.cycles - self._pos(count) * self._tick()

    def _check_top(self, count: int) -> None:
        self.past = False
        self.past = count > self._top() and not self.down and not self._blocked()

    def _update_event(self) -> None:
        """The preloaded values take effect."""
        self.held.clear()

    def _advance(self) -> None:
        """Bring the count and the flags up to now."""
        regs = self.regs
        ctrl = regs.get(0x00, 0)
        if not ctrl & self.CEN:
            return
        leg = self._leg()
        if leg <= 1 and self._blocked():
            return
        elapsed = self.m.clock.cycles - self.t0
        tick, last, flags = self._tick(), self._pos(regs.get(0x24, 0)), 0
        updis = self.MANUAL and ctrl & self.UDIS
        while elapsed >= (length := tick * leg):
            n = elapsed // length
            if self.past:
                n = 1
            elif not updis and (self.held or ctrl & self.OPM):      # the update may change what follows
                n = min(n, self.rep + 1)
            flags |= self._matches(last + 1, leg)
            if n > 1:
                flags |= self._matches(0, leg, self.centre)
                if self.centre and n > 2:
                    flags |= self._matches(0, leg)
            self.overflows += n
            self.t0 += n * length
            elapsed -= n * length
            last = -1
            self.past = False
            if self.centre and n & 1:
                self._turn(not self.down)
            update = n > self.rep
            if not update:
                self.rep -= n
            else:
                n -= self.rep + 1
                if not updis:
                    flags |= 0 if ctrl & self.UDIS else 1
                    self._update_event()
                    if ctrl & self.OPM:
                        regs[0x00] &= ~self.CEN
                        elapsed = 0
                        break
                if self.MANUAL:
                    every = self._repeat() + 1
                    self.rep = every - 1 - n % every
            tick, leg = self._tick(), self._leg()
            if self._blocked():
                self.t0, elapsed = self.m.clock.cycles, 0
                break
        pos = elapsed // tick
        if pos > last:
            flags |= self._matches(last + 1, pos)
            regs[0x24] = self._pos(pos)
        if flags:
            regs[0x10] = regs.get(0x10, 0) | flags
            if self.MANUAL and regs.get(0x0C, 0) & 0x1F00:
                self._request(flags)

    def _catch_up(self) -> None:
        """Before an access: an event that is due but has not run yet comes first."""
        if self.ev and self.ev.when <= self.m.clock.cycles:
            self.ev.cancel()
            self._event()
        else:
            self._advance()

    def _event(self) -> None:
        self.ev = None
        if self.m.clock.cycles - self.t0 >= self.period():
            self._update()
        else:
            self._advance()
            self._schedule()
            self.update_irq()

    def _schedule(self) -> None:
        """(Re)schedule the clock event for whatever is listened to next; the count stays."""
        when = None
        # only schedule real events when someone listens (IRQ or DMA);
        # otherwise the update flag is derived lazily from elapsed time
        if self.regs.get(0x00, 0) & self.CEN and not self._blocked():
            wrap = self._leg()
            waiting = self.held or self.past
            on = self.regs.get(0x0C, 0)
            on = (on | on >> 8) & 0x1E
            # a held value may bring a compare channel into range at the next update
            counts = [wrap] if on and waiting else []
            if self._listened():
                counts.append(wrap if self.past else wrap * (self.rep + 1))
            if on:
                now, top = self._pos(self.regs.get(0x24, 0)), self._top()
                for flag, ccr in self._compares():
                    if on & flag:
                        at = self._position(ccr, top, self.down)
                        if at is not None and at > now:
                            counts.append(at)
                        elif at is not None or self.centre:
                            # past it: next leg, which is only known when nothing waits for the update
                            counts.append(wrap if waiting or self.centre else wrap + at)
            if counts:
                when = self.t0 + min(counts) * self._tick()
        if self.ev:
            if self.ev.when == when and not self.ev.cancelled:
                return
            self.ev.cancel()
            self.ev = None
        if when is not None:
            self.ev = self.m.clock.at(when, self._event, self.name)

    def _listened(self) -> bool:
        """Whether an update needs a clock event: an interrupt or DMA request is enabled."""
        return bool(self.regs.get(0x0C, 0) & 0x101)

    def _update(self) -> None:
        """The counter overflows (at once, if that is not due yet)."""
        self.ev = None
        self.t0 = min(self.t0, self.m.clock.cycles - self.period())
        self._advance()
        self._schedule()
        self.update_irq()

    def _compares(self) -> List[Tuple[int, int]]:
        """(flag, compare value) of the channels in output mode, without those a
        board model drives (see capture())."""
        external = self.__dict__.get("external_cc", 0)
        out = []
        for i in range(self.CHANNELS.get(self.name, 4)):
            flag = 2 << i
            if not external & flag and not self.regs.get(0x18 + (i >> 1) * 4, 0) >> (i & 1) * 8 & 3:
                out.append((flag, self._active(0x34 + 4 * i) & self.COUNT_MASK))
        return out

    def _position(self, ccr: int, top: int, down: bool) -> Optional[int]:
        """Where in a leg to or from ``top`` a compare value raises its flag, or None."""
        if not self.centre:
            if ccr > top:                   # at the overflow, says the manual
                return top + 1 if self.MANUAL else None
            return top - ccr if down else ccr
        # centre-aligned (manual, figure 11-22): CAMSEL selects the direction that raises the flag, and
        # a turning point belongs to the leg that starts there; what is beyond AR always does at AR
        if ccr > top:
            return 0 if down else None
        if ccr == (0 if down else top):
            return None
        return (top - ccr if down else ccr) if self.regs.get(0x00, 0) >> (5 if down else 6) & 1 else None

    def _matches(self, first: int, last: int, other: bool = False) -> int:
        """Flags of the compare values passed between two positions of this leg (or of the ``other`` direction's)."""
        flags = 0
        if first <= last:
            top = self._top()
            if not self.centre and not self.down and last <= top:       # the usual case, fast
                for flag, ccr in self._compares():
                    if first <= ccr <= last:
                        flags |= flag
                return flags
            for flag, ccr in self._compares():
                at = self._position(ccr, top, self.down != other)
                if at is not None and first <= at <= last:
                    flags |= flag
        return flags

    def _preloaded(self, off: int) -> bool:
        """Whether a write to ``off`` waits for the next update."""
        if off == 0x2C:
            return bool(self.regs.get(0x00, 0) & self.ARPE)
        if 0x34 <= off <= 0x40:  # CCxPE
            i = (off - 0x34) >> 2
            return bool(self.regs.get(0x18 + (i >> 1) * 4, 0) >> (i & 1) * 8 & 8)
        return off == 0x28

    def capture(self, ch: int) -> None:
        """An edge on input capture channel ``ch`` (1-4): latch the counter into
        CCRch and raise the capture flag.  Marks the channel as driven by a
        model, so it has no compare matches of its own."""
        self.external_cc = self.__dict__.get("external_cc", 0) | (1 << ch)
        self.regs[0x34 + 4 * (ch - 1)] = self.read32(0x24)
        self.regs[0x10] = self.regs.get(0x10, 0) | (1 << ch)
        self.update_irq()

    def snapshot(self) -> dict:
        return self._as_of_now(super().snapshot)

    def peek(self, off):
        return self._as_of_now(lambda: self.regs.get(off, 0))

    def _as_of_now(self, fn):
        """``fn()`` with the registers brought up to now; the timer itself is left as it was."""
        saved = dict(self.regs), dict(self.held), self.t0, self.overflows, self.rep, self.past, self.down, self.requests
        try:
            self._advance()
            return fn()
        finally:
            regs, held, self.t0, self.overflows, self.rep, self.past, self.down, self.requests = saved
            for d, old in ((self.regs, regs), (self.held, held)):
                d.clear()
                d.update(old)

    def read32(self, off):
        if off in (0x00, 0x10, 0x24):
            self._catch_up()
        return self.regs.get(off, 0)

    def write(self, off, size, value):
        self._catch_up()                    # a part of CNT is merged into the live count
        super().write(off, size, value)

    def write32(self, off, v):
        self._catch_up()
        if off == 0x10:  # STS rc_w0
            self.regs[0x10] = self.regs.get(0x10, 0) & v
            return
        old = self.regs.get(off, 0)
        running = self.regs.get(0x00, 0) & self.CEN
        if off == 0x14:  # EVTGEN
            if v & 1:  # UG: a new period, from 0
                ctrl = self.regs.get(0x00, 0)
                if not (self.MANUAL and ctrl & self.UDIS):
                    self._update_event()
                    self.rep = self._repeat()
                self.past = False
                if self.centre:
                    self._turn(False)
                self.regs[0x24] = self._pos(0)
                self._set_count(self.regs[0x24])
                if not ctrl & (self.UDIS | self.URS):
                    self.regs[0x10] = self.regs.get(0x10, 0) | 1
                    self._request(1)
        elif off == 0x24:  # CNT
            self.regs[0x24] = v & self.COUNT_MASK
            if running:
                if not self.MANUAL:
                    self.held.pop(0x2C, None)
                self._set_count(self.regs[0x24])
        elif (running or self.MANUAL) and self._preloaded(off):
            self.held.setdefault(off, old)
            self.regs[off] = v
        else:
            pos = self._pos(self.regs.get(0x24, 0)) if self.down else 0
            blocked = self._blocked()
            self.regs[off] = v
            if off == 0x00:
                if self.MANUAL:
                    self._new_mode(old, v)
                if (old ^ v) & self.CEN:
                    if not self.MANUAL:
                        self.held.clear()
                    if v & self.CEN:
                        self._set_count(self.regs.get(0x24, 0))
            elif off == 0x2C:
                if running or self.MANUAL:
                    self.held.pop(0x2C, None)
                if running:
                    count = self.regs.get(0x24, 0)
                    self._check_top(count)
                    if blocked:
                        self._set_count(count)
                    else:                   # counting down, the leg now starts elsewhere
                        self.t0 -= (self._pos(count) - pos) * self._tick() if self.down else 0
            elif self.MANUAL and self.held:
                self.held.pop(off, None)
                self._drop_held()
        self._schedule()
        if off in (0x0C, 0x14):
            self.update_irq()

    # what only the N32's timers do, see N32Timer
    def _repeat(self) -> int:
        return 0

    def _request(self, flags: int) -> None:
        pass

    def _turn(self, down: bool) -> None:
        pass

    def _new_mode(self, old: int, new: int) -> None:
        pass

    def _drop_held(self) -> None:
        pass


class N32Timer(Timer):
    """TIM1-TIM8 as in the N32G45x user manual (chapters 11 to 13): on top of
    :class:`Timer` the direction and centre-aligned counting, the repetition
    counter, DMA requests, events by software and the lock bits (strict mode).

    Inputs do not exist: no input capture (unless a board model calls
    :meth:`capture`), no slave mode, no break input."""

    MANUAL = True

    #: where update and compare 1-4 ask for DMA: (controller, ((channel, CHSEL number), ...)).  The channel
    #: is the one without DMA_CHMAPEN (manual, tables 8-4 and 8-5; numbers from DMA_CHSELx)
    DMA_REQUESTS = {
        "TIM1": ("DMA1", ((5, 24), (2, 7), (3, 12), (6, 30), (4, 17))),
        "TIM2": ("DMA1", ((2, 8), (5, 26), (7, 35), (1, 3), (7, 36))),
        "TIM3": ("DMA1", ((3, 14), (6, 31), None, (2, 9), (3, 13))),
        "TIM4": ("DMA1", ((7, 37), (1, 4), (4, 20), (5, 27), None)),
        "TIM5": ("DMA2", ((2, 10), (5, 23), (4, 17), (2, 9), (1, 0))),
        "TIM6": ("DMA2", ((3, 15),)),
        "TIM7": ("DMA2", ((4, 19),)),
        "TIM8": ("DMA2", ((1, 3), (3, 13), (5, 22), (1, 2), (2, 6))),
    }

    def reset(self):
        super().reset()
        self.bkdt_written = False

    def _repeat(self) -> int:
        return self.regs.get(0x30, 0) & 0xFF if self.name in self.APB2_TIMERS else 0

    def _update_event(self) -> None:
        super()._update_event()
        if self.regs.get(0x44, 0) & 0x4000 and self.name in self.APB2_TIMERS:   # AOEN sets MOEN
            self.regs[0x44] |= 0x8000

    def _turn(self, down: bool) -> None:
        self.down = down
        self.regs[0x00] = self.regs.get(0x00, 0) & ~0x10 | down << 4            # DIR shows it

    def _new_mode(self, old: int, new: int) -> None:
        top = self._top()
        self._drop_held()
        if old & new & self.CEN and new & 0x60 and not old & 0x60 and self.m.strict:
            self.m.violation("timer", f"{self.name}+camsel", f"{self.name}: switched to centre-aligned counting while "
                             "it runs, which the manual does not allow")
        turned = (old ^ new) & 0x70 and self.CHANNELS.get(self.name, 4)
        if turned:
            self.centre = bool(new & 0x60)
            self._turn(self.down if self.centre and old & 0x60 else bool(new & 0x10) and not self.centre)
        if old & new & self.CEN and (turned or self._top() != top):
            self._set_count(self.regs.get(0x24, 0))

    def _drop_held(self) -> None:
        """Without its preload bit a value does not wait any more."""
        for off in [o for o in self.held if not self._preloaded(o)]:
            del self.held[off]

    def _listened(self) -> bool:
        if self.regs.get(0x00, 0) & self.UDIS:
            return False
        return super()._listened() or bool(self.regs.get(0x04, 0) & 8 and self.regs.get(0x0C, 0) & 0x1E00)

    def cycles_to(self, ch: int) -> Optional[int]:
        """Core clocks to the next update event (``ch`` 0) or match of a compare channel, None if there is none."""
        self._catch_up()
        regs, ctrl = self.regs, self.regs.get(0x00, 0)
        if not ctrl & self.CEN or self._blocked():
            return None
        now, tick, leg = self.m.clock.cycles - self.t0, self._tick(), self._leg()
        left = leg * tick - now
        if not ch:
            if ctrl & self.UDIS:
                return None
            return left + self.rep * tick * ((self._active(0x2C, 0xFFFF) & self.COUNT_MASK) + (not self.centre))
        if regs.get(0x18 if ch < 3 else 0x1C, 0) >> (0 if ch & 1 else 8) & 3:       # input capture
            return None
        cc, down = 0x30 + 4 * ch, self.down
        ccr, top = self._active(cc) & 0xFFFF, self._top()
        at = self._position(ccr, top, down)
        # beyond the reload value the output has no edge
        if at is not None and ccr <= top and at * tick > now:
            return at * tick - now
        # in a later leg, from the next update on with the values that wait for it
        get = self._active
        for i in range(self.rep + 3):
            if i == self.rep and not ctrl & self.UDIS:
                get = regs.get
            down = down != self.centre
            top, ccr = get(0x2C, 0xFFFF) & 0xFFFF, get(cc, 0) & 0xFFFF
            if not top:
                return None
            tick = ((get(0x28, 0) & 0xFFFF) + 1) * self.core_cycles_per_tick()
            at = self._position(ccr, top, down) if ccr <= top else None
            stops = i == self.rep and ctrl & self.OPM and not ctrl & self.UDIS
            if at is not None and not (stops and at):
                return left + at * tick
            if stops:
                return None
            left += (top + (not self.centre)) * tick
        return None         # a later update may still bring it into range, but only after a write, which arms again

    def pwm_duty(self, ch: int) -> float:
        """The share of the time (0-1) that the pin of output channel ``ch`` (1-4) is high while the
        counter runs and the output is on, from the values in effect: mode, polarity, compare
        value, reload value, direction."""
        pins = self.m.pins
        if pins is not None and self.regs.get(0x20, 0) >> 4 * ch - 4 & 1 and not pins.pwm(f"{self.name}_CH{ch}"):
            return 0.0
        self._catch_up()
        mode = self.regs.get(0x18 if ch < 3 else 0x1C, 0) >> (4 if ch & 1 else 12) & 7
        if mode < 6:
            duty = float(mode == 5)         # forced high; the others do not raise OCxREF by themselves
        else:
            ccr, top = self._active(0x30 + 4 * ch) & 0xFFFF, self._active(0x2C, 0xFFFF) & 0xFFFF
            if self.centre:
                duty = ccr / top if ccr < top else 1.0
            else:
                duty = min(1.0, (ccr + self.down) / (top + 1))
            if mode == 7:
                duty = 1.0 - duty
        return 1.0 - duty if self.regs.get(0x20, 0) >> 4 * ch - 3 & 1 else duty      # CCxP

    # -- DMA
    def _request(self, flags: int) -> None:
        on = self.regs.get(0x0C, 0) >> 8 & 0x1F
        if self.regs.get(0x04, 0) & 8:      # CCDSEL: the channels ask at the update
            flags = 0x1F if flags & 1 else 0
        self.requests |= flags & on

    def update_irq(self) -> None:
        super().update_irq()
        if self.requests:
            requests, self.requests = self.requests, 0
            for i in range(5):
                if requests >> i & 1:
                    self._dma(i)

    def _dma_channels(self, i: int) -> List[DmaChannel]:
        """The channels that request ``i`` (update, compare 1-4) reaches."""
        name, routes = self.DMA_REQUESTS.get(self.name, ("", ()))
        dma = self.m.bus.peripherals.get(name)
        if dma is None or i >= len(routes) or routes[i] is None:
            return []
        default, number = routes[i]
        if dma.regs.get(0xA8, 0) & 1:
            return [c for c in dma.ch[1:] if dma.regs.get(c.off + 0x10, 0) & 0x3F == number]
        return [dma.ch[default]]

    def asks_dma(self, channel: DmaChannel) -> bool:
        """Whether a request that is on (DINTEN) reaches ``channel``."""
        on = self.regs.get(0x0C, 0) >> 8 & 0x1F
        return bool(on) and any(on >> i & 1 and channel in self._dma_channels(i) for i in range(5))

    def _dma(self, i: int) -> None:
        """Serve one request: an item, or a burst through DADDR."""
        for c in self._dma_channels(i):
            if not c.active():
                continue
            if c.paddr == self.base + 0x4C:
                dctrl = self.regs.get(0x48, 0)
                for k in range((dctrl >> 8 & 0x1F) + 1):
                    c.request_item(self.base + 4 * ((dctrl & 0x1F) + k))
            elif c.owner is None:           # else it answers the block's own requests
                c.request_item(c.paddr + (c.pos * c.psize() if c.cfg() & 0x40 else 0))

    # -- registers
    def capture(self, ch: int) -> None:
        if self.regs.get(0x10, 0) >> ch & 1:
            self.regs[0x10] |= 0x100 << ch                  # CCxOCF
        super().capture(ch)

    def read32(self, off):
        if off == 0x44:                                     # an update may have set MOEN
            self._catch_up()
        elif 0x34 <= off <= 0x40:
            i = off - 0x34 >> 2
            if self.regs.get(0x18 + (i >> 1) * 4, 0) >> (i & 1) * 8 & 3:        # an input: reading clears CCxITF
                self.regs[0x10] = self.regs.get(0x10, 0) & ~(2 << i)
        return super().read32(off)

    def write32(self, off, v):
        if off in (0x04, 0x18, 0x1C, 0x20, 0x44) and self.m.strict:
            v = self._accepted(off, v)
        super().write32(off, v)
        if off == 0x14 and v & 0xFE:
            self._generate(v)
        elif off in (0x08, 0x18, 0x1C, 0x20, 0x44):
            self._check_inputs(off, v)

    def _generate(self, v: int) -> None:
        """EVTGEN's events other than the update: compare, COM, trigger, break."""
        if not self.CHANNELS.get(self.name, 4):             # TIM6 and TIM7 have none
            return
        flags = v & 0x1E
        for ch in range(1, 5):
            if v >> ch & 1 and self.regs.get(0x18 if ch < 3 else 0x1C, 0) >> (0 if ch & 1 else 8) & 3:
                self.regs[0x34 + 4 * (ch - 1)] = Timer.read32(self, 0x24)
                if self.regs.get(0x10, 0) >> ch & 1:
                    flags |= 0x100 << ch
        flags |= v & 0x40
        if self.name in self.APB2_TIMERS:
            flags |= v & 0x80 | (v & 0x20 if self.regs.get(0x04, 0) & 1 else 0)
            if v & 0x80:
                self.regs[0x44] = self.regs.get(0x44, 0) & ~0x8000
        self.regs[0x10] = self.regs.get(0x10, 0) | flags
        self._request(flags & 0x1E)
        self.update_irq()

    def _accepted(self, off: int, v: int) -> int:
        """What the chip takes of a write to a register with protected bits (strict mode)."""
        old = self.regs.get(off, 0)
        lock = self.regs.get(0x44, 0) >> 8 & 3 if self.name in self.APB2_TIMERS else 0
        keep, why = 0, "locked by BKDT.LCKCFG"
        if off == 0x44:
            keep = 0x7CFF if lock > 1 else 0x70FF if lock else 0
            if self.bkdt_written:                           # LCKCFG: once per reset
                keep |= 0x300
            self.bkdt_written = True
        elif off == 0x04:
            keep = 0x7F00 if lock else 0                    # OIx, OIxN
        elif off == 0x20:
            for i in range(4 if lock > 1 else 0):           # CCxP, CCxNP of the outputs
                if not self.regs.get(0x18 + (i >> 1) * 4, 0) >> (i & 1) * 8 & 3:
                    keep |= 0xA << 4 * i
        else:
            for i in (0, 1):
                n = i + (2 if off == 0x1C else 0)
                if lock > 2 and not old >> 8 * i & 3:
                    keep |= 0x78 << 8 * i                   # OCxMD, OCxPEN
                if self.regs.get(0x20, 0) >> 4 * n & 1:     # CCxSEL: only while the channel is off
                    keep |= 3 << 8 * i
                    if (old ^ v) >> 8 * i & 3:
                        why = f"channel {n + 1} is on"
        if (old ^ v) & keep:
            self.m.violation("timer", f"{self.name}+{off:x}", f"{self.name}: the chip keeps bits 0x{(old ^ v) & keep:x} "
                             f"of {self.reg_name(off)} ({why})")
        return v & ~keep | old & keep

    def _check_inputs(self, off: int, v: int) -> None:
        """Say once what waits for a signal that is not modelled."""
        what = None
        if off == 0x08:
            what = "slave mode" if v & 0x4007 else None
        elif off == 0x44:
            what = "break input" if v & 0x1000 and self.name in self.APB2_TIMERS else None
        elif self.regs.get(0x20, 0) & 0x1111:
            on, external = self.regs.get(0x20, 0), self.__dict__.get("external_cc", 0)
            for i in range(4):
                if on >> 4 * i & 1 and self.regs.get(0x18 + (i >> 1) * 4, 0) >> (i & 1) * 8 & 3 and not external >> i + 1 & 1:
                    what = "input capture"
        if what and what not in self.__dict__.setdefault("_said", set()):
            self._said.add(what)
            log.warning("%s: the %s is not modelled", self.name, what)
            if self.m.strict:
                self.m.violation("unmodelled", f"{self.name} {what}", f"{self.name}: the {what} is not modelled", note=True)


class AdcTimer(N32Timer):
    """A timer that tells the ADCs it triggers when its count or period changes."""

    def __init__(self, machine, name, base):
        self.adcs: List["Adc"] = []
        super().__init__(machine, name, base)

    def write32(self, off, v):
        super().write32(off, v)
        # CTRL1, CTRL2, EVTGEN, CCMODx, CNT, PSC, AR, CCDATx
        if self.adcs and off not in (0x08, 0x0C, 0x10, 0x20):
            for adc in list(self.adcs):
                adc._arm()


# --------------------------------------------------------------------------- ADC
class Adc(Base):
    """ADC with software and timer triggers, the analog watchdog and its
    interrupts (shared by ADC1/2 and ADC3/4).  A sequence samples at its start
    and delivers all its results when the last conversion is over."""

    #: external triggers by EXTRSEL (regular) and EXTJSEL (injected) as (timer, channel),
    #: channel 0 for TRGO; from the vendor's n32g45x_adc.h.  6 is an EXTI line or, remapped,
    #: a timer event (not modelled), 7 none
    TRIGGERS = {
        ("ADC1", "ADC2"): ((("TIM1", 1), ("TIM1", 2), ("TIM1", 3), ("TIM2", 2), ("TIM3", 0), ("TIM4", 4)),
                           (("TIM1", 0), ("TIM1", 4), ("TIM2", 0), ("TIM2", 1), ("TIM3", 4), ("TIM4", 0))),
        ("ADC3", "ADC4"): ((("TIM3", 1), ("TIM2", 3), ("TIM1", 3), ("TIM8", 1), ("TIM8", 0), ("TIM5", 1)),
                           (("TIM1", 0), ("TIM1", 4), ("TIM4", 3), ("TIM8", 2), ("TIM8", 4), ("TIM5", 0))),
    }

    #: sampling time in ADC clocks by SAMPx, for SAMPSEL 0 and 1, and the conversion that follows by
    #: CTRL3.RES (12.5 from the manual, the others from the sampling rates it gives)
    SAMPLING = ((1.5, 7.5, 13.5, 28.5, 41.5, 55.5, 71.5, 239.5), (1.5, 2.5, 4.5, 7.5, 19.5, 61.5, 181.5, 601.5))
    CONVERSION = (6.5, 8.5, 10.5, 12.5)
    #: dividers of HCLK and of the PLL clock by RCC_CFG2 (ADCHPRES, the low bits of ADCPLLPRES)
    HCLK_DIV = (1, 2, 4, 6, 8, 10, 12, 16, 32)
    PLL_DIV = (1, 2, 4, 6, 8, 10, 12, 16, 32, 64, 128, 256)
    #: power-up (tSTAB, datasheet: 6 to 20 us) and the ADC clocks of a calibration
    STAB_US, CAL_CLOCKS = 10, 82
    #: a continuous sequence shorter than this (in strict mode, and else) is delivered several at a
    #: time (DMA), or at its own pace as soon as somebody reads the results: saves interrupts
    BATCH_US = 100, 1000

    pure_reads = (0x58,)
    DMA_REG = 0x4C

    def __init__(self, machine, name, base):
        self.values: Dict[int, int] = {}
        self.dma = None
        self.default = 2048
        self.provider: Optional[Callable[[str, int], Optional[int]]] = None
        #: ends of the running conversions of the regular and the injected group
        self._conv = [None, None]
        #: (channels, cycles) of each group's sequence, for the RCC_CFG2 it was made with
        self._plan, self._plan_cfg2 = None, None
        self._cal = None
        self._ready = 0             # when the power-up is over
        self._due = 0               # when a slowed-down continuous sequence would have been over
        self._triggers = next(t for names, t in self.TRIGGERS.items() if name in names)
        #: pending events of the regular and the injected group's timer trigger
        self._trig_ev = [None, None]
        super().__init__(machine, name, base)
        self.register_levels()

    def reset(self):
        super().reset()
        self.regs[0x24] = 0xFFF  # WDGHIGH
        self.regs[0x58] = 0x43  # CTRL3: PDRDY, 12 bits
        self._plan = None
        self._stop()
        for i, ev in enumerate(self._trig_ev):
            if ev is not None:
                ev.cancel()
                self._trig_ev[i] = None

    def _stop(self) -> None:
        """Switched off: conversions and a calibration end."""
        for ev in (*self._conv, self._cal):
            if ev is not None:
                ev.cancel()
        self._conv, self._cal, self._ready, self._due = [None, None], None, 0, 0

    def level(self):
        sts, c1, c3 = (self.regs.get(o, 0) for o in (0x00, 0x04, 0x58))
        on = bool((sts & 2 and c1 & 0x20) or (sts & 1 and c1 & 0x40) or (sts & 4 and c1 & 0x80) or
                  (sts & 0x20 and c3 & 0x100) or (sts & 0x40 and c3 & 0x200))
        return {n: on for n in self.irqs}

    def sample(self, ch: int) -> int:
        if self.provider:
            v = self.provider(self.name, ch)
            if v is not None:
                return v & 0xFFF
        if ch < 16:
            return self.values.get(ch, self.default)
        # inside the chip: temperature sensor (1.32 V at 30 degC, -4.1 mV/degC: 25 degC here), VBAT/2 (both
        # only ADC1), 1.2 V reference
        inside = {16: 1663, 17: 2048, 18: 1490} if self.name == "ADC1" else {18: 1490}
        if ch in inside and self.m.strict and not (self.regs.get(0x58, 0) >> 11 if ch == 17 else
                                                   self.regs.get(0x08, 0) >> 23) & 1:
            self.m.violation("adc", f"{self.name} ch{ch}", f"{self.name} converts channel {ch} without "
                             + ("CTRL3.VBATMEN" if ch == 17 else "CTRL2.TEMPEN"))
            return 0
        return self.values.get(ch, inside.get(ch, self.default))

    def _samples(self, chans: List[int]) -> List[int]:
        vals, pins = [self.sample(ch) for ch in chans], self.m.pins
        held = pins.analog(self, chans) if pins is not None else None
        return [held.get(ch, v) for ch, v in zip(chans, vals)] if held else vals

    def sequence(self) -> List[int]:
        """The channels of the regular group; without scan mode only the first (the manual
        says only that the sequence is not scanned; VNSA-0 BMS 110 and 115 leave a length of 4, set
        the first channel and read one result)."""
        n = ((self.regs.get(0x2C, 0) >> 20) & 0xF) + 1 if self.regs.get(0x04, 0) & 0x100 else 1
        seq = []
        for i in range(n):
            reg = 0x34 if i < 6 else (0x30 if i < 12 else 0x2C)
            seq.append((self.regs.get(reg, 0) >> (5 * (i % 6))) & 0x1F)
        return seq

    def _injected(self) -> List[int]:
        reg = self.regs.get(0x38, 0)
        jl = ((reg >> 20) & 3) + 1
        return [reg >> (5 * (4 - jl + i)) & 0x1F for i in range(jl if self.regs.get(0x04, 0) & 0x100 else 1)]

    def _divider(self, cfg2: int) -> int:
        """HCLK cycles per ADC clock; 0 without one."""
        if not self.regs.get(0x58, 0) & 0x10:       # CKMOD
            return self.HCLK_DIV[min(cfg2 & 0xF, 8)]
        if not cfg2 & 0x100:
            return 0
        ahb = self.m.bus.get("RCC").regs.get(0x04, 0) >> 4 & 0xF        # HCLK = PLL clock / AHBPRES
        shift = 0 if ahb < 8 else ahb - 7 if ahb < 12 else ahb - 6
        return max(1, self.PLL_DIV[min(cfg2 >> 4 & 0xF, 11)] >> shift)

    def _sequences(self):
        """(channels, cycles) of the regular and the injected group."""
        cfg2 = self.m.bus.get("RCC").regs.get(0x2C, 0)
        if self._plan is None or cfg2 != self._plan_cfg2:
            get = self.regs.get
            sampling = self.SAMPLING[get(0x5C, 0) >> 3 & 1]
            conv = self.CONVERSION[get(0x58, 0) & 3]
            div = self._divider(cfg2)

            def clocks(ch):
                reg, i = (0x10, ch) if ch < 10 else (0x0C, ch - 10) if ch < 18 else (0x5C, 0)
                return sampling[get(reg, 0) >> 3 * i & 7] + conv
            self._plan = [(seq, int(sum(map(clocks, seq)) * (div or 1))) for seq in (self.sequence(), self._injected())]
            self._plan_cfg2 = cfg2
            if self.m.strict:
                self._check_clock(cfg2, div)
            elif not div:
                log.warning("%s runs on the PLL's ADC clock, which is off", self.name)
        return self._plan

    def _check_clock(self, cfg2: int, div: int) -> None:
        """Strict mode: the clocks an ADC needs."""
        mhz = self.m.clock.hz / 1e6 / div if div else 0
        if not mhz:
            self.m.violation("adc", self.name + " clock", f"{self.name} runs on the PLL's ADC clock, which is off")
        elif mhz > 72:                  # the manual says 80 MHz in some places, 72 in others
            self.m.violation("adc", f"{self.name} clock {mhz > 80}", f"{self.name} runs at {mhz:g} MHz, more than "
                             + ("80" if mhz > 80 else "72"), note=mhz <= 80)
        hse, ctrl = cfg2 >> 10 & 1, self.m.bus.get("RCC").regs.get(0x00, 0)
        timing = 8 / ((cfg2 >> 11 & 0x1F) + 1) if ctrl & (0x10000 if hse else 1) else 0
        if timing != 1:                 # what crystal the board has is not known: 8 MHz assumed
            self.m.violation("adc", f"ADC 1 MHz {hse}", f"the ADC's timing clock is {timing:g} MHz instead of 1 MHz",
                             note=bool(hse and timing))

    def read32(self, off):
        if off == 0x4C:
            self.regs[0x00] = self.regs.get(0x00, 0) & ~2
            if self._due:
                self._hurry()
            return self.regs.get(0x4C, 0)
        if off == 0x58:
            v = self.regs.get(0x58, 0) & ~0x60
            if not self.regs.get(0x08, 0) & 1:
                return v | 0x40                                     # PDRDY
            return v | 0x20 if self.m.now() >= self._ready else v   # RDY
        return self.regs.get(off, 0)

    def write32(self, off, v):
        if off == 0x00:
            self.regs[0x00] = self.regs.get(0x00, 0) & v
            if self._due and not v & 2:
                self._hurry()
            return
        if off == 0x08:
            self._control(v)
            return
        self.regs[off] = v
        self._plan = None
        if off in (0x04, 0x58):
            if off == 0x04 and v & 0xF1C00:
                self.m.bus.note(self, off, "mode", v)
                if self.m.strict:
                    self.m.violation("unmodelled", self.name + " mode", f"{self.name}: marsemu does not model "
                                     "discontinuous, automatic injected and dual mode", note=True)
            self.update_irq()

    def _control(self, v: int) -> None:
        """A write to CTRL2."""
        old = self.regs.get(0x08, 0)
        v &= ~(1 << 3)
        start = v & ((1 << 22) | (1 << 21)) if v & 1 else 0
        v &= ~((1 << 22) | (1 << 21))
        # ON written again with nothing else changed starts the regular group
        again = v & 1 and v == old and not v & 4 and not start
        self.regs[0x08] = v & ~4 | (4 if self._cal else 0)
        if not v & 1:
            if old & 1:
                self._stop()
                self.regs[0x08] &= ~4
        elif not old & 1:
            self._ready = self.m.now() + self.m.clock.us_to_cycles(self.STAB_US)
        if v & 4 and not self._cal:
            self._calibrate()
        if (old | v) & 0x108000:
            self._arm()
        if again:
            self._convert()
        for injected, bit, on, sel in ((1, 21, 15, 12), (0, 22, 20, 17)):
            if start >> bit & 1:
                if not (v >> on & 1 and v >> sel & 7 == 7):
                    text = (f"{self.name}: software start of the {'injected' if injected else 'regular'} group, "
                            "which is not its selected and enabled trigger")
                    if self.m.strict:
                        self.m.violation("adc", f"{self.name} start {injected}", text)
                        continue
                    log.warning(text)
                self._convert(injected)

    def _calibrate(self) -> None:
        """ENCAL was set: it stays so until the calibration is over."""
        m = self.m
        self.regs[0x08] |= 4
        if m.strict:
            if self._conv[0] is not None and self.regs[0x08] & 2:
                m.violation("adc", self.name + " calibration", f"{self.name}: calibration during a continuous conversion "
                            "never ends")
                return
            if not self.regs[0x08] & 1 or m.now() < self._ready:
                m.violation("adc", self.name + " calibration early", f"{self.name}: calibration before the ADC is ready",
                            note=True)

        def done():
            self._cal = None
            self.regs[0x08] = self.regs.get(0x08, 0) & ~4
            d = self.regs.get(0x58, 0) & 4                          # CALDIF: the factor for differential inputs
            self.regs[0x54] = self.regs.get(0x54, 0) & ~(0x7F0000 if d else 0x7F) | (0x400000 if d else 0x40)
        cycles = self.CAL_CLOCKS * (self._divider(m.bus.get("RCC").regs.get(0x2C, 0)) or 1)
        self._cal = m.clock.at(max(m.now(), self._ready) + cycles, done, self.name + "-cal")

    # -- external triggers
    def _source(self, injected: int):
        """What triggers this group: (timer, channel), None if software only,
        or () for a trigger that is not modelled."""
        c2 = self.regs.get(0x08, 0)
        sel, on = ((c2 >> 12) & 7, c2 & (1 << 15)) if injected else ((c2 >> 17) & 7, c2 & (1 << 20))
        if not on or sel == 7:
            return None
        return self._triggers[injected][sel] if sel < 6 else ()

    def _arm(self) -> None:
        """Schedule each group's next timer trigger, after a change here or in the timer."""
        used = set()
        for injected in (0, 1):
            src = self._source(injected) if self.regs.get(0x08, 0) & 1 else None
            if src:
                used.add(src[0])
            elif src == () and not self.__dict__.get("_warned"):
                self._warned = True
                log.warning("%s: EXTI/remapped trigger is not modelled", self.name)
            self._schedule_trigger(injected, src)
        for n in {t for group in self._triggers for t, _ in group}:
            tim = self.m.bus.peripherals.get(n)
            if tim is not None and (n in used) != (self in tim.adcs):
                (tim.adcs.append if n in used else tim.adcs.remove)(self)

    def _schedule_trigger(self, injected: int, src) -> None:
        ev = self._trig_ev[injected]
        if ev is not None and src and ev.when <= self.m.clock.cycles:
            return                      # due now, only not run yet: it schedules the next one
        delay = self._next_trigger(*src) if src else None
        ev = self._trig_ev[injected]    # may be a new one: the timer's DMA writes the timer
        if ev is not None:
            ev.cancel()
            self._trig_ev[injected] = None
        if delay is not None:
            self._trig_ev[injected] = self.m.clock.after(delay, lambda: self._triggered(injected), self.name + "-trg")

    def _next_trigger(self, timer: str, ch: int) -> Optional[int]:
        """Cycles to the timer's next update (its TRGO in mode "update") or, for
        a compare channel, the next match (from memory), or None."""
        tim = self.m.bus.peripherals[timer]
        if not ch and (tim.regs.get(0x04, 0) >> 4) & 7 != 2:
            return None
        return tim.cycles_to(ch)

    def _triggered(self, injected: int) -> None:
        self._trig_ev[injected] = None
        src = self._source(injected)
        # a stopped timer cancels this event, except a one-pulse one that stops itself with this update
        if not self.regs.get(0x08, 0) & 1 or not src:
            return
        self._convert(injected)
        self._schedule_trigger(injected, src)

    def _watch(self, ch: int, val: int, enable: int) -> bool:
        """Analog watchdog: compare a converted value if ``enable`` (CTRL1) is on for its group."""
        c1 = self.regs.get(0x04, 0)
        if c1 & enable and not (c1 & 0x200 and c1 & 0x1F != ch) and \
                not self.regs.get(0x28, 0) & 0xFFF <= val <= self.regs.get(0x24, 0) & 0xFFF:
            self.regs[0x00] = self.regs.get(0x00, 0) | 1
            return True
        return False

    def _convert(self, injected: int = 0) -> None:
        """A start of a group: its samples now, its results when the conversions are over."""
        m, now = self.m, self.m.now()
        if self._conv[injected] is not None:
            # assumed: the manual does not say what a trigger does during a conversion
            if m.strict and (injected or not self.regs.get(0x08, 0) & 2):
                m.violation("adc", f"{self.name} busy {injected}", f"{self.name} is started again before its conversion is "
                            "over: taken as lost", note=True)
            return
        chans, cycles = self._sequences()[injected]
        if m.strict:
            if self.regs.get(0x58, 0) & 0x10 and not self._divider(self._plan_cfg2):
                return                                              # no clock
            if now < self._ready:
                m.violation("adc", self.name + " start early", f"{self.name} is started before it is ready", note=True)
            if not self.regs.get(0x04, 0) & 0x100 and self.regs.get(0x38 if injected else 0x2C, 0) & \
                    (0x300000 if injected else 0xF00000):
                m.violation("adc", f"{self.name} scan {injected}", f"{self.name} has a sequence of several channels, but scan "
                            "mode is off: taken as one conversion", note=True)
        start, other = max(now, self._ready, self._cal.when if self._cal else 0), self._conv[1 - injected]
        if other is not None:
            if injected:                                            # the regular group waits meanwhile
                other.cancel()
                self._conv[0] = m.clock.at(other.when + cycles, other.fn, other.name)
                self._due += cycles if self._due else 0
            else:
                start = max(start, other.when)
        vals = self._samples(chans)
        self.regs[0x00] = self.regs.get(0x00, 0) | (8 if injected else 0x10)
        end = (lambda: self._injected_end(chans, vals)) if injected else (lambda: self._regular_end(chans, vals))
        self._conv[injected] = m.clock.at(start + cycles, end, self.name)

    def _injected_end(self, chans, vals) -> None:
        self._conv[1] = None
        regs, drop = self.regs, 6 - 2 * (self.regs.get(0x58, 0) & 3)
        left = regs.get(0x08, 0) & 0x800
        for i, (ch, val) in enumerate(zip(chans, vals)):
            val >>= drop
            self._watch(ch, val, 1 << 22)
            val -= regs.get(0x14 + 4 * i, 0) & 0xFFF
            regs[0x3C + 4 * i] = (val << 3 + drop if left else val) & 0xFFFF    # bits 15 (14) up: the sign
        # ENDC comes with either group; that ENDCA does too is what its description says, another table does not
        regs[0x00] = regs.get(0x00, 0) | 0x66
        self.update_irq()

    def _regular_end(self, chans=None, vals=None, times: int = 1) -> None:
        """The regular group is converted (``times``: so often since the last call)."""
        when = self._conv[0].when
        self._conv[0], self._due = None, 0
        regs = self.regs
        c1, c2, res = regs.get(0x04, 0), regs.get(0x08, 0), regs.get(0x58, 0) & 3
        if vals is None:                                            # continuous
            chans = self._sequences()[0][0]
            vals = self._samples(chans)
        if res != 3:
            vals = [v >> 6 - 2 * res for v in vals]
        aborted = False
        if c1 & (1 << 23):
            for i, ch in enumerate(chans):
                if self._watch(ch, vals[i], 1 << 23) and c1 & 0x140 == 0x140:
                    # scan mode with the watchdog's interrupt on: the scan ends here (that ENDC does not
                    # come, and that the next start begins with the first channel, is assumed)
                    vals, aborted = vals[:i + 1], True
                    if self.m.strict:
                        self.m.violation("adc", self.name + " abort", f"{self.name}: the analog watchdog's interrupt ends "
                                         "the scan; what follows is not documented", note=True)
                    break
        if c2 & 0x800:                                              # left-aligned (below 12 bits: assumed)
            vals = [v << 10 - 2 * res for v in vals]
        regs[0x4C] = vals[-1]
        dma, taken = self.dma if c2 & 0x100 else None, False
        if dma is not None and dma.active() and dma.ndtx:
            if times > 1:
                if times > 2 * dma.total:                           # the same, short of some full turns of the buffer
                    times = dma.total + times % dma.total
                vals = vals * times
            # the DMA's read of DAT clears ENDC, like the CPU's
            taken = bool(dma.cfg() & 0x20) or dma.ndtx >= len(vals)
            dma.push_many(vals)
        regs[0x00] = regs.get(0x00, 0) & ~2 | (0x20 if taken or aborted else 0x22) | (0x10 if c2 & 3 == 3 else 0)
        if c1 & 0xE0 or regs.get(0x58, 0) & 0x300:
            self.update_irq()
        if c2 & 3 == 3:
            cycles = self._sequences()[0][1]
            floor = self.m.clock.us_to_cycles(self.BATCH_US[not self.m.strict])
            n = 1
            if cycles < floor:
                n = -(-floor // cycles)
                if dma is None:
                    self._due = when + cycles
            self._conv[0] = self.m.clock.at(when + n * cycles, lambda: self._regular_end(times=n), self.name)

    def _hurry(self) -> None:
        """A result of a slowed-down continuous conversion was fetched: the next one comes at its own time."""
        ev, now, cycles = self._conv[0], self.m.now(), self._sequences()[0][1]
        when, self._due = self._due, 0
        if when <= now:
            when += ((now - when) // cycles + 1) * cycles
        if ev is not None and when < ev.when:
            ev.cancel()
            self._conv[0] = self.m.clock.at(when, self._regular_end, self.name)

    def dma_to_memory(self, ch) -> None:
        self.dma = ch


# --------------------------------------------------------------------------- DAC
class Dac(Base):
    """DAC: what is written to a holding register reaches the output (DATOx) at
    once, or with the trigger on (CTRL.TxEN) when that comes.  Of the triggers only
    the software's is modelled.  Noise and triangle wave (WxEN) are not: the
    B2500 leaves the noise on with its amplitude of one count."""

    #: holding registers: offset -> (channel, position, bits missing below 12) of the values in it
    HOLD = {0x08: ((0, 0, 0),), 0x0C: ((0, 4, 0),), 0x10: ((0, 0, 4),),
            0x14: ((1, 0, 0),), 0x18: ((1, 4, 0),), 0x1C: ((1, 0, 4),),
            0x20: ((0, 0, 0), (1, 16, 0)), 0x24: ((0, 4, 0), (1, 20, 0)), 0x28: ((0, 0, 4), (1, 8, 4))}

    def reset(self):
        super().reset()
        self.hold = [0, 0]

    def write32(self, off, v):
        if off in (0x2C, 0x30):                     # outputs: read-only
            return
        fields = self.HOLD.get(off)
        if off == 0x04:                             # SOTTR: cleared by the hardware
            for k in (0, 1):
                c = self.regs.get(0x00, 0) >> 16 * k
                if v >> k & 1 and c & 4:
                    if c & 0x38 == 0x38:
                        self.regs[0x2C + 4 * k] = self.hold[k]
                    elif self.m.strict:
                        self.m.violation("dac", f"DAC{k + 1} trigger", f"DAC{k + 1}: software trigger, but another one is "
                                         "selected")
            return
        self.regs[off] = v
        if fields:
            for k, pos, low in fields:
                self.hold[k] = (v >> pos & 0xFFF >> low) << low
        elif off != 0x00:
            return
        for k in (0, 1):
            c = self.regs.get(0x00, 0) >> 16 * k
            if off == 0x00 and c & 1 and self.m.pins is not None:
                self.m.pins.check_analog(("PA4", "PA5")[k], f"DAC_OUT{k + 1}")
            hardware = c & 5 == 5 and c & 0x38 != 0x38
            if hardware:
                self.m.bus.note(self, 0x00, "trigger", v)
                if self.m.strict:
                    self.m.violation("unmodelled", f"DAC{k + 1}", f"DAC{k + 1}: marsemu does not model its hardware "
                                     "triggers and updates the output at once", note=True)
            if hardware or not c & 4:
                self.regs[0x2C + 4 * k] = self.hold[k]


# --------------------------------------------------------------------------- I2C
class I2cDevice:
    """Slave on an I2C bus.  Override what you need."""
    address = 0

    def start(self, read: bool) -> bool:  # return False to NACK
        return True

    def write(self, b: int) -> bool:
        return True

    def read(self) -> int:
        return 0xFF

    def stop(self) -> None:
        pass

    def clocked(self, hz: float) -> None:
        """Strict mode: addressed with this SCL frequency."""


class RegI2cDevice(I2cDevice):
    """Typical register-addressed device: first byte written selects a register."""

    def __init__(self, address: int, regs: Optional[Dict[int, int]] = None, size: int = 256):
        self.address = address
        self.mem = bytearray(size)
        for k, v in (regs or {}).items():
            self.mem[k] = v
        self.ptr = 0
        self.first = True

    def start(self, read):
        if not read:
            self.first = True
        return True

    def write(self, b):
        if self.first:
            self.ptr = b
            self.first = False
        else:
            self.mem[self.ptr % len(self.mem)] = b
            self.ptr += 1
        return True

    def read(self):
        v = self.mem[self.ptr % len(self.mem)]
        self.ptr += 1
        return v


class I2cEeprom(I2cDevice):
    """24Cxx serial EEPROM: address bytes then data, sequential read/write.

    Blank cells read 0xFF.  Writes wrap inside a page like the real part.  With a
    ``clock`` the part programs its cells after the stop and answers nobody
    until it is done (``write_ms``: a guess between what such parts take and the
    5 ms their datasheets allow, which is also what the known firmwares wait)."""

    def __init__(self, address: int = 0x50, size: int = 32768, addr_bytes: int = 2, page: int = 64,
                 path: Optional[str] = None, clock=None, write_ms: float = 4.0):
        self.address = address
        self.size = size
        self.addr_bytes = addr_bytes
        self.page = page
        self.path = path
        self.mem = bytearray(b"\xff" * size)
        if path:
            try:
                data = open(path, "rb").read()
                self.mem[:len(data)] = data[:size]
            except OSError:
                pass
        self.ptr = 0
        self.naddr = 0
        self.dirty = False
        self.clock, self.write_ms = clock, write_ms
        self._written = False
        self.busy_until = 0.0               # s
        #: starts it did not answer because it was programming
        self.refused = 0

    def start(self, read: bool) -> bool:
        if self.clock is not None and self.clock.seconds < self.busy_until:
            self.refused += 1
            return False
        if not read:
            self.naddr = 0
        return True

    def write(self, b: int) -> bool:
        if self.naddr < self.addr_bytes:
            self.ptr = ((self.ptr << 8) | b) if self.naddr else b
            self.naddr += 1
            if self.naddr == self.addr_bytes:
                self.ptr %= self.size
            return True
        self.mem[self.ptr] = b
        self.dirty = self._written = True
        base = self.ptr - self.ptr % self.page
        self.ptr = base + (self.ptr + 1) % self.page
        return True

    def read(self) -> int:
        v = self.mem[self.ptr]
        self.ptr = (self.ptr + 1) % self.size
        return v

    def stop(self) -> None:
        if self._written and self.clock is not None:
            self.busy_until = self.clock.seconds + self.write_ms / 1000.0
        self._written = False

    def save(self) -> None:
        if self.path and self.dirty:
            open(self.path, "wb").write(self.mem)
            self.dirty = False


class BusPoll:
    """Loops that poll an I2C block while something is on its bus (:attr:`_ev`)."""

    def _forget_loops(self) -> None:
        self._polled: dict = {}     # polling loops: as in _loops -> what the last turn looked like
        self._tries = 0
        self._loops: dict = {}      # recognised ones: (register, status, SP, LR, PC) -> (cycles, counters)

    def _wait_polled(self, off: int) -> None:
        """A loop that does nothing but wait for the bus need not run (see
        :meth:`Usart._wait_polled`): three turns a few instructions apart that find
        the same status, in a handler too.  Its time-out counts down in registers or
        in RAM near an address that a register holds, the way the vendors' code does
        it; one that cannot be seen does not run out."""
        m = self.m
        if not m.running:
            return
        # what a loop may look at, whichever register it reads now
        s = tuple([self.regs.get(o, 0) for o in self.POLLED])
        now, regs = m.counter.total(), m.rr_many(ALL_REGS)      # the CPU's time: steady at any cpu_speed
        call = (off, s, *regs[13:])                     # with SP, LR and PC
        loop, last = self._loops.get(call), self._polled.get(call)
        if loop is None:
            if self._tries > 40:
                return
            self._tries += 1
        step = now - last[0] if last is not None else 0
        if step > 200:
            step = 0
        if loop is not None:                            # seen before: it waits with this status
            ram = {a: m.r32(a) for a in loop[2]}
        else:
            ram = self._ram_near(regs) if step else {}
        self._polled[call] = now, regs, step, ram
        if not step:
            return
        if loop is None or step < loop[0]:      # (an interrupt may have been in the first turns)
            if step != last[2]:
                return
            if len(self._loops) > 100:
                self._loops.clear()
            self._loops[call] = loop = (
                step, tuple(i for i in range(13) if last[1][i] - regs[i] == 1),
                tuple(a for a, w in ram.items() if last[3].get(a, w) - w == 1))
        # The place alone doesn't tell: a shared function may wait for a flag that is there
        # already, or for a caller that counts elsewhere.  So the turn before has to fit.
        known, counters, words = loop
        if step != known or any(last[1][i] - regs[i] != 1 for i in counters) \
                or any(last[3].get(a, 0) - ram[a] != 1 for a in words):
            return
        period = m.clock_period(step)
        turns = -int(-(self._ev.when - m.now()) // period)
        if turns > 2:
            left = min([regs[i] for i in counters] + [ram[a] for a in words], default=1 << 32)
            m.skip_loop(period, min(turns, left - 2), counters, words)

    def _ram_near(self, regs) -> Dict[int, int]:
        """The words of RAM that a loop may keep its counter in: behind the registers' addresses."""
        ram = {}
        for i, r in enumerate(regs[:14]):
            n = 32 if i == 13 else 8
            if not r & 3 and self.m.is_ram(r, 4 * n):
                ram.update(zip(range(r, r + 4 * n, 4), struct.unpack(f"<{n}I", self.m.read(r, 4 * n))))
        return ram


class I2c(BusPoll, Base):
    """I2C master, 7-bit addresses.  Each start, stop and byte takes its time on
    the bus and raises its flags at the end; an access from outside the running CPU
    (a debugger, a test) finds them at once, and one received byte at a time."""

    #: I2Cs on APB2 (the rest are on APB1)
    APB2_I2CS = ("I2C3", "I2C4")
    CTRL1, CTRL2, DAT, STS1, STS2, CLKCTRL, TMRISE = 0x00, 0x04, 0x10, 0x14, 0x18, 0x1C, 0x20
    EN, START, STOP, ACKEN, ACKPOS, SWRESET = 1, 1 << 8, 1 << 9, 1 << 10, 1 << 11, 1 << 15
    DMAEN, DMALAST = 1 << 11, 1 << 12
    STARTBF, ADDRF, BSF, RXDATNE, TXDATE, ACKFAIL = 0x01, 0x02, 0x04, 0x40, 0x80, 0x400
    DMA_REG, POLLED = DAT, (STS1, STS2, CTRL1)

    def __init__(self, machine, name, base):
        self.devices: Dict[int, I2cDevice] = {}
        self.default_ack = True
        self.unknown_seen: set = set()
        self._ev = None
        self.cur: Optional[I2cDevice] = None
        super().__init__(machine, name, base)
        self.register_levels()

    def reset(self):
        super().reset()
        self.regs[self.TMRISE] = 2
        self.dma_rx = self.dma_tx = None
        self._idle()

    def _idle(self) -> None:
        """The block gives up the bus and forgets what it was doing."""
        if self._ev is not None:
            self._ev.cancel()
        if self.cur is not None:
            self.cur.stop()
        self.cur = None             # the addressed slave
        self.reading = False
        self._ev = None             # end of what is on the bus
        self._now = None            # the same without time (see _bus)
        self._firing = False
        self._hold: Optional[int] = None    # byte to send, in DAT behind the one on the bus
        self._shift: Optional[int] = None   # received byte that waits for DAT
        self._nak = False           # the slave or the master ended the transfer
        self._acked = False         # the last received byte was acknowledged
        self._ack_next = False      # ACKEN when the byte on the bus began, for ACKPOS
        self._acks = False          # ACKEN was set since the block is on
        self._seen = 0              # STS1 when it was last read
        self._forget_loops()

    def pclk(self) -> int:
        """The block's APB clock, from the RCC prescalers."""
        ppre = (self.m.bus.get("RCC").regs.get(0x04, 0) >> (11 if self.name in self.APB2_I2CS else 8)) & 7
        return self.m.clock.hz // (1 if ppre < 4 else 2 << (ppre - 4))

    def bit_seconds(self) -> float:
        """SCL period from the clock control register and the APB clock."""
        cc = self.regs.get(self.CLKCTRL, 0)
        ccr = cc & 0xFFF
        if not ccr:
            return 10e-6
        k = (25 if cc & 0x4000 else 3) if cc & 0x8000 else 2
        return k * ccr / self.pclk()

    def level(self):
        s1 = self.regs.get(self.STS1, 0)
        c2 = self.regs.get(self.CTRL2, 0)
        ev = bool(c2 & 0x200 and s1 & 0x1F) or bool(c2 & 0x600 == 0x600 and s1 & 0xC0)
        er = bool(c2 & 0x100 and s1 & 0xDF00)
        evn, ern = f"{self.name}_EV", f"{self.name}_ER"
        return {evn: ev, ern: er}

    # -- registers -------------------------------------------------------
    def read32(self, off):
        if off == self.DAT:
            return self._read_dat()
        if self._ev is not None and off in (self.STS1, self.STS2, self.CTRL1):
            self._wait_polled(off)
        v = self.regs.get(off, 0)
        if off == self.STS1:
            self._seen = v
        elif off == self.STS2:
            s1 = self.regs.get(self.STS1, 0)
            if s1 & self._seen & self.ADDRF:    # not one that came in after the read of STS1
                self.regs[self.STS1] = s1 & ~self.ADDRF
                self._go()
        return v

    def _read_dat(self) -> int:
        v = self.regs.get(self.DAT, 0)
        s1 = self.regs.get(self.STS1, 0)
        if self._shift is not None:
            self.regs[self.DAT], self._shift = self._shift, None
            self.regs[self.STS1] = s1 & ~self.BSF
        elif s1 & self.RXDATNE:
            self.regs[self.STS1] = s1 & ~self.RXDATNE
        self._go()
        return v

    def write32(self, off, v):
        if off == self.CTRL1:
            self._write_ctrl1(v)
        elif self.regs.get(self.CTRL1, 0) & self.SWRESET:
            pass                                    # held in reset
        elif off == self.DAT:
            self._write_dat(v & 0xFF)
        elif off == self.STS1:                      # the error flags are cleared by writing 0
            self.regs[off] = self.regs.get(off, 0) & (v | 0xFF)
        elif off == self.STS2:
            pass
        else:
            if off in (self.CLKCTRL, self.TMRISE) and self.m.strict and self.regs.get(self.CTRL1, 0) & self.EN \
                    and v != self.regs.get(off, 0):
                self._refuse(f"{self.reg_name(off)} enabled", f"writes {self.reg_name(off)} while the block is enabled")
                return
            self.regs[off] = v
            if off == self.CTRL2:
                self.update_irq()
                self._go()

    def _refuse(self, key: str, text: str, note: bool = False) -> None:
        self.m.violation("i2c", f"{self.name} {key}", f"{self.name}: the firmware {text}", note=note)

    def _write_ctrl1(self, v: int) -> None:
        if v & self.SWRESET:                        # in reset until the bit is written 0
            reset_peripheral(self)
            self.regs[self.CTRL1] = self.SWRESET
            return
        if not v & self.EN:
            # gives up the bus, drops its flags and forgets ACKEN, ACKPOS, PEC and SMBALERT.
            # That BUSY falls too is not clear from the manual (it follows the bus, but "all
            # bits will be cleared"): HMJ-2 116 recovers from a silent front end this way and
            # then waits for it
            self._idle()
            self.regs[self.STS1] = self.regs[self.STS2] = 0
            v &= ~0x3C00
            if self.m.strict:
                if v & (self.START | self.STOP):
                    self._refuse("off", "sets START or STOP while the block is disabled")
                v &= ~(self.START | self.STOP)
        self._acks |= bool(v & self.ACKEN)
        if v & self.START and self.m.strict and not self.regs.get(self.CTRL1, 0) & self.START:
            self._check_clock()
        self.regs[self.CTRL1] = v
        if v & (self.START | self.STOP):
            self._go()
        self.update_irq()

    def _check_clock(self) -> None:
        """Strict mode, at a start: is the clock set up?"""
        mhz, cc = self.regs.get(self.CTRL2, 0) & 0x3F, self.regs.get(self.CLKCTRL, 0)
        if not self._clocked():
            self._refuse("clock", f"starts with CTRL2.CLKFREQ {mhz} (2 to 36) and CLKCTRL 0x{cc:x} (at least 4, 1 "
                         "in fast mode)")
        elif self.pclk() <= 36_000_000 and abs(self.pclk() - mhz * 1_000_000) >= 1_000_000:
            self._refuse("CLKFREQ", f"sets CTRL2.CLKFREQ to {mhz} MHz, the APB clock is {self.pclk() / 1e6:g} MHz", True)

    def _clocked(self) -> bool:
        cc = self.regs.get(self.CLKCTRL, 0)
        return 2 <= self.regs.get(self.CTRL2, 0) & 0x3F <= 36 and cc & 0xFFF >= (1 if cc & 0x8000 else 4)

    def _write_dat(self, b: int, dma: bool = False) -> None:
        regs, strict = self.regs, self.m.strict
        s1 = regs.get(self.STS1, 0)
        if strict and not regs.get(self.CTRL1, 0) & self.EN:
            self._refuse("off", "writes DAT while the block is disabled")
            return
        if s1 & self.STARTBF:
            if strict and not self._seen & self.STARTBF:
                self._refuse("STARTBF", "writes the address without having read STS1, which leaves STARTBF set")
                return
            regs[self.STS1] = s1 & ~(self.STARTBF | self.RXDATNE | self.BSF)
            regs[self.DAT] = b
            self.cur = self._shift = None
            self._bus(9, lambda: self._addressed(b))
            self._go()
            return
        regs[self.DAT] = b
        if self.cur is None or self.reading or self._nak:
            return                                  # nobody to send it to
        if s1 & self.ADDRF:
            if strict and self._hold is not None:
                self._stretched()
            if not strict and not dma:
                s1 &= ~self.ADDRF
        self._hold = b
        regs[self.STS1] = s1 & ~(self.TXDATE | self.BSF)
        if not dma:
            self._go()

    def _stretched(self) -> None:
        self._refuse("ADDRF", "goes on without reading STS1 and STS2 after the address: with ADDRF set the bus stands "
                     "still and nothing is sent")

    # -- what is on the bus -----------------------------------------------
    def _bus(self, bits: int, end: Callable[[], None]) -> None:
        """Something takes ``bits`` clocks, then ``end`` is called."""
        if not self.m.running and not self._firing:
            self._now = end
            return

        def done():
            self._ev, self._firing = None, True
            end()
            self._go()
            self._firing = False
        self._polled.clear()
        self._tries = 0
        self._ev = self.m.clock.at(self.m.now() + max(1, int(bits * self.bit_seconds() * self.m.clock.hz)), done,
                                   self.name)

    def _go(self) -> None:
        while True:
            if self.regs.get(self.CTRL2, 0) & self.DMAEN:
                self._dma()
            if self._ev is None and self._now is None:
                self._next()
            if self._now is None:
                return
            end, self._now = self._now, None
            end()

    def _next(self) -> None:
        """The bus is free (or held): begin what is due."""
        regs = self.regs
        s1, c1 = regs.get(self.STS1, 0), regs.get(self.CTRL1, 0)
        if self._hold is not None and not s1 & self.ADDRF:
            b, self._hold = self._hold, None
            regs[self.STS1] = s1 & ~self.BSF | self.TXDATE
            self._bus(9, lambda: self._sent(b))
            self.update_irq()
            if regs.get(self.CTRL2, 0) & self.DMAEN:
                self._dma()
        elif c1 & self.STOP and regs.get(self.STS2, 0) & 1:
            self._bus(1, self._stopped)
        elif c1 & self.START:
            regs[self.CTRL1] = c1 & ~self.STOP
            pins = self.m.pins
            if (not self.m.strict or self._clocked()) and (
                    pins is None or pins.bus(self.name + "_SCL", self.name + "_SDA")):
                self._bus(1, self._started)
        elif c1 & self.STOP:
            regs[self.CTRL1] = c1 & ~self.STOP      # not the master: nothing to stop
        elif self.reading and self._shift is None and not s1 & (self.ADDRF | self.STARTBF) \
                and not (s1 & self.RXDATNE and not self.m.running and not self._firing):
            self._bus(9, self._received)

    def _started(self) -> None:
        self._end_read()
        self.regs[self.CTRL1] &= ~self.START
        self.regs[self.STS1] = self.regs.get(self.STS1, 0) & ~(self.TXDATE | (0 if self.reading else self.BSF)) \
            | self.STARTBF
        self.regs[self.STS2] = 3
        self._seen = 0
        self.reading = False
        self.update_irq()

    def _stopped(self) -> None:
        self._end_read()
        self.regs[self.CTRL1] &= ~self.STOP
        # received bytes stay readable
        self.regs[self.STS1] = self.regs.get(self.STS1, 0) & (
            ~(self.STARTBF | self.ADDRF | self.TXDATE | (0 if self.reading else self.BSF)))
        self.regs[self.STS2] = 0
        if self.cur is not None:
            self.cur.stop()
        self.cur = None
        self.reading = False

    def _end_read(self) -> None:
        """A stop or a repeated start."""
        if self.m.strict:
            if self._acked:
                self._refuse("NACK", "ends a read whose last byte was acknowledged (ACKEN not cleared in time): the "
                             "slave goes on and can hold SDA")
            if self._hold is not None:
                self._stretched()
        self._hold = None
        self._acked = False

    def _addressed(self, v: int) -> None:
        addr7, rd = v >> 1, bool(v & 1)
        dev = self.devices.get(addr7)
        if dev is None and self.default_ack:
            if addr7 not in self.unknown_seen:
                self.unknown_seen.add(addr7)
                log.info("%s: transaction with unmodelled device 0x%02x (pc=0x%08x)", self.name, addr7, self.m.pc)
            if self.m.strict:
                self._refuse(f"0x{addr7:02x}", f"addresses 0x{addr7:02x}, where marsemu knows no device: not acknowledged",
                             True)
            else:
                dev = self.devices.setdefault(addr7, RegI2cDevice(addr7))
        self._nak = self._acked = False
        self._seen = 0
        self._ack_next = bool(self.regs.get(self.CTRL1, 0) & self.ACKEN)
        if dev is not None and self.m.strict:
            dev.clocked(1 / self.bit_seconds())
        if dev is not None and dev.start(rd):
            self.cur, self.reading = dev, rd
            self.regs[self.STS1] |= self.ADDRF if rd else self.ADDRF | self.TXDATE
            self.regs[self.STS2] = 3 if rd else 7
        else:
            self.regs[self.STS1] |= self.ACKFAIL
        self.update_irq()

    def _sent(self, b: int) -> None:
        if not self.cur.write(b):
            self._nak = True
            self._hold = None
            self.regs[self.STS1] = self.regs[self.STS1] & ~(self.TXDATE | self.BSF) | self.ACKFAIL
        elif self._hold is None:
            self.regs[self.STS1] |= self.TXDATE | self.BSF
        self.update_irq()

    def _received(self) -> None:
        c1, c2, ch = self.regs[self.CTRL1], self.regs.get(self.CTRL2, 0), self.dma_rx
        b = 0xFF if self._nak else self.cur.read() & 0xFF
        ack = self._ack_next if c1 & self.ACKPOS else bool(c1 & self.ACKEN)
        self._ack_next = bool(c1 & self.ACKEN)
        if c2 & self.DMALAST and c2 & self.DMAEN and ch is not None and ch.active() and ch.ndtx == 1:
            ack = False
        if not ack and (self._acks or self.m.strict):       # without any ACKEN: only strict mode minds
            self._nak = True
        # without time ACKEN is not known yet
        self._acked = ack and not self._nak and self._firing
        if self.regs[self.STS1] & self.RXDATNE:
            self._shift = b
            self.regs[self.STS1] |= self.BSF
        else:
            self.regs[self.DAT] = b
            self.regs[self.STS1] |= self.RXDATNE
        self.update_irq()

    # -- DMA: one item per TXDATE or RXDATNE while DMAEN is set ------------
    def _dma(self) -> None:
        tx, rx = self.dma_tx, self.dma_rx
        if tx is not None and self.regs.get(self.STS1, 0) & self.TXDATE and self._hold is None:
            b = tx.pull()
            if b is not None:
                self._write_dat(b & 0xFF, dma=True)
        while rx is not None and rx.active() and rx.ndtx and self.regs.get(self.STS1, 0) & self.RXDATNE:
            v, more = self.regs[self.DAT], self._shift
            self.regs[self.STS1] &= ~(self.BSF if more is not None else self.RXDATNE)
            if more is not None:
                self.regs[self.DAT], self._shift = more, None
            rx.push(v)

    def dma_off(self) -> bool:
        """Whether no DMA requests can come."""
        return not (self.regs.get(self.CTRL1, 0) & self.EN and self.regs.get(self.CTRL2, 0) & self.DMAEN)

    def dma_from_memory(self, ch, data: bytes) -> None:
        if ch.paddr == self.base + self.DAT:
            self.dma_tx = ch
            self._go()

    def dma_stopped(self) -> None:
        if self.dma_tx is not None and not self.dma_tx.active():
            self.dma_tx = None

    def dma_to_memory(self, ch) -> None:
        if ch.paddr == self.base + self.DAT:
            self.dma_rx = ch
            self._go()


# --------------------------------------------------------------------------- SPI
class SpiDevice:
    def select(self, active: bool) -> None:
        pass

    def xfer(self, b: int) -> int:
        return 0xFF


class Spi(Base):
    """SPI master.  With DMA the device sees a whole pass at its start; the
    received data reach memory (or DAT) when it ends.  A frame the CPU writes
    takes no time, unless the answer to the one before is still unread."""

    #: SPIs on APB2 (the rest are on APB1)
    APB2_SPIS = ("SPI1",)
    #: the register file of the STM32F1: 16-bit frames with CTRL1.DATFF, one received
    #: frame in DAT (OVER), mode faults, ERRINTEN, SPIEN and MSEL needed in strict mode
    F1_RULES = True

    raw_reads = (0x08,)
    DMA_REG = 0x0C

    def __init__(self, machine, name, base):
        self.device: Optional[SpiDevice] = None
        self.dma_rx = self.dma_tx = None
        #: when the DMA's last frame ends (N32G45x: BUSY until then), 0 if none is on the line
        self._busy = 0
        self._resets = 0
        #: what :attr:`_way`, a byte's way through the pins, was worked out for
        self._routed: Optional[tuple] = None
        self._way: Optional[Callable[[int], int]] = None
        super().__init__(machine, name, base)
        self.register_levels()

    def reset(self):
        super().reset()
        self._resets += 1                   # what is on the line is lost
        self.regs[0x08] = 0x02
        self.dma_rx = self.dma_tx = None
        self._on = self._wide = False       # SPIEN and MSEL; 16-bit frames
        self._late: deque = deque()         # frames that end while DAT is unread: (when, data)
        self._over_read = False             # DAT was read since OVER
        self._busy = 0

    def frame_cycles(self) -> int:
        """Core cycles per frame, from CTRL1.BR and the N32's APB prescaler."""
        rcc = self.m.bus.peripherals.get("RCC")
        div = 2 << ((self.regs.get(0x00, 0) >> 3) & 7)
        if type(rcc) is Rcc:
            ppre = (rcc.regs.get(0x04, 0) >> (11 if self.name in self.APB2_SPIS else 8)) & 7
            div *= 1 if ppre < 4 else 2 << (ppre - 4)
        elif isinstance(rcc, Rcc):      # the STM32 builds
            div *= rcc.apb_div(self.name)
        return (16 if self._wide else 8) * div

    def level(self):
        sts = self.regs.get(0x08, 0)
        c2 = self.regs.get(0x04, 0)
        return {self.name: bool((c2 & 0x80 and sts & 2) or (c2 & 0x40 and sts & 1) or
                                (c2 & 0x20 and sts & 0x70 and self.F1_RULES))}

    def read32(self, off):
        if off == 0x0C:
            if self._late:
                self._arrive()
            v, sts = self.regs.get(0x0C, 0), self.regs.get(0x08, 0)
            self.regs[0x08] = sts & ~1
            if sts & 0x40:
                self._over_read = True
            if self._late:              # the frame behind it comes in
                self._received((self._late.popleft()[1],))
            return v
        if off == 0x08:
            if self._late:
                self._arrive()
            v = self.regs.get(0x08, 0) | (0x82 if self._busy else 2)
            if v & 0x40 and self._over_read:
                self.regs[0x08] = v & ~0x40
                self._over_read = False
            if self._late:
                return (v if len(self._late) < 2 else v & ~2) | 0x80        # BUSY
            return v
        return self.regs.get(off, 0)

    def write32(self, off, v):
        if off == 0x0C:
            if not self._on and self.m.strict and self.F1_RULES:
                self._off()
                return
            data = self._frame(v)
            if self.regs[0x08] & 1 and self.F1_RULES and not self.regs.get(0x04, 0) & 1:
                if self._late:
                    self._arrive()
                t = self._late[-1][0] if self._late else self.m.now()
                if self.m.running:
                    t += self.frame_cycles()
                self._late.append((t, data))
                if self.regs.get(0x04, 0) & 0x20:
                    self.m.clock.at(t, self._arrive, self.name + "-rx")
                return
            self._received((data,))
            return
        if off == 0x00 and self.F1_RULES:
            v = self._configure(v)
        old = self.regs.get(off, 0)
        self.regs[off] = v
        if off == 0x04 and v & ~old & 1:
            self._fetch_unread()
        if off == 0x04 and v & ~old & 2 and self.dma_tx is not None:
            self.dma_tx.request()
        if off == 0x04:
            self.update_irq()               # a flag that is up already

    def _off(self) -> None:
        self.m.violation("spi", self.name + " off", f"{self.name} sends without SPIEN and MSEL set (CTRL1 = "
                         f"0x{self.regs.get(0x00, 0):x})")

    def _configure(self, v: int) -> int:
        """CTRL1 is written: a master with software NSS needs SSEL, else it is
        a mode fault (a low NSS pin, the other cause, is not modelled)."""
        self.regs[0x08] &= ~0x20
        if self.m.strict and v & 0x344 == 0x244:
            self.regs[0x08] |= 0x20
            v &= ~0x44
            self.m.violation("spi", self.name + " fault", f"{self.name} is enabled as a master with SSMEN but without "
                             "SSEL: a mode fault turns it off")
            self.update_irq()
        elif self.m.strict and v & 0x40 and self.regs.get(0x00, 0) & 0x40 and (v ^ self.regs[0x00]) & 0x800:
            self.m.violation("spi", self.name + " DATFF", f"{self.name}: the firmware changes the frame size (DATFF) "
                             "while the block is enabled")
        was, self._on, self._wide = self._on, v & 0x44 == 0x44, bool(v & 0x800)
        if self._on and not was and self.m.strict and self.dma_tx is not None:
            self.regs[0x00] = v
            self.dma_tx.request()
        return v

    def _frame(self, v: int) -> int:
        """Exchange one frame with the device."""
        xfer = self.device.xfer if self.device else lambda b: 0xFF
        pins = self.m.pins
        if pins is not None:
            key = pins.version, self.device, self.regs.get(0x00, 0) & 0xC400
            if self._routed != key:
                self._routed, self._way = key, self._route(pins)
            if self._way is not None:
                xfer = self._way
        if not self._wide:
            return xfer(v & 0xFF)
        if self.regs.get(0x00, 0) & 0x80:       # LSBFF: the low byte first
            return xfer(v & 0xFF) | xfer(v >> 8 & 0xFF) << 8
        return xfer(v >> 8 & 0xFF) << 8 | xfer(v & 0xFF)

    def _route(self, pins) -> Optional[Callable[[int], int]]:
        """How a byte gets to the device and back with the pins as they are; None if nothing is in its way.
        Assumed: the board holds an open MOSI high; an open MISO reads 0, as an analog pin does.  With one data
        line (BIDIRMODE, BIDIROEN) that is MOSI both ways; RONLY leaves MOSI alone.  A missing MISO is only a
        note: a master that just sends needs none (21.3.2, "send-only mode"), and its registers do not say so."""
        device, c1 = self.device, self.regs.get(0x00, 0)
        one, sends = c1 & 0x8000, c1 & 0x4000 if c1 & 0x8000 else not c1 & 0x400
        sck, mosi = pins.out(self.name + "_SCK"), not sends or pins.out(self.name + "_MOSI")
        miso = device is None or (one and sends) or pins.into(self.name + ("_MOSI" if one else "_MISO"), harmless=not one)
        if sck and mosi and miso:
            return None
        if not sck or device is None:           # the device sees no clock
            return lambda b: 0xFF if miso else 0
        return lambda b: device.xfer(b if mosi else 0xFF) if miso else device.xfer(b if mosi else 0xFF) & 0

    def _arrive(self) -> None:
        """Frames whose time has come find DAT unread: they are lost."""
        while self._late and self._late[0][0] <= self.m.now():
            self._received((self._late.popleft()[1],))

    def _received(self, data) -> None:
        """Frames came in: to the receive DMA channel if one is on, else to DAT."""
        ch = self.dma_rx if self.regs.get(0x04, 0) & 1 else None
        rest = data
        if ch is not None and ch.active() and ch.paddr == self.base + 0x0C:
            if ch.ndtx or not self.F1_RULES:
                self.regs[0x0C] = data[-1]
            self.regs[0x08] = self.regs.get(0x08, 0) | 2
            # what a finished channel does not fetch any more stays in DAT (N32G45x)
            rest = data[ch.ndtx:] if self.F1_RULES and not ch.cfg() & 0x20 else ()
            ch.push_many(data)
        if not rest:
            pass
        elif self.F1_RULES:                     # DAT keeps what is unread
            data = rest
            sts = self.regs[0x08]
            if not sts & 1:
                self.regs[0x0C] = data[0]
            if sts & 1 or len(data) > 1:
                sts |= 0x40
                self._over_read = False
            self.regs[0x08] = sts | 3
        else:
            self.regs[0x0C] = data[-1]
            self.regs[0x08] = self.regs.get(0x08, 0) | 3
        self.update_irq()

    def dma_ahead(self) -> int:
        """See :meth:`Usart.dma_ahead`."""
        return 2 * self.frame_cycles()

    def dma_from_memory(self, ch, data: bytes) -> Optional[int]:
        self.dma_tx = ch
        if not self.regs.get(0x04, 0) & 2:      # TDMAEN off: no requests yet
            return None
        if not self._on and self.m.strict and self.F1_RULES:
            return None
        if self._wide:
            size, step = min(ch.msize(), 2), ch.msize() if ch.cfg() & 0x80 else 0
            at = ch.maddr + ch._first * step
            data = [int.from_bytes(self.m.read(at + i * step, size), "little") for i in range(len(data))]
        out = [self._frame(b) for b in data]
        stops, resets, clock = ch.stops, self._resets, self.m.clock
        delay = self.frame_cycles() * len(data)
        if ch.dma.N32:
            delay += max(0, self._busy - clock.cycles)
            self._busy = until = clock.cycles + delay

        def end():
            if self._resets != resets:
                return
            if ch.dma.N32 and self._busy == until:
                self._busy = 0
            if ch.stops == stops:
                self._received(out)
        self.m.clock.after(delay, end, self.name + "-dma")
        return delay

    def dma_to_memory(self, ch) -> None:
        self.dma_rx = ch        # filled by what the transmit side clocks in
        self._fetch_unread()

    def _fetch_unread(self) -> None:
        """A frame that nobody read is the first that the receive DMA channel fetches."""
        ch = self.dma_rx
        if self.regs[0x08] & 1 and self.regs.get(0x04, 0) & 1 and self.F1_RULES and ch is not None and ch.active() \
                and ch.ndtx and ch.paddr == self.base + 0x0C:
            self.regs[0x08] &= ~1
            self._over_read = True
            ch.push(self.regs.get(0x0C, 0))


# --------------------------------------------------------------------------- IWDG
class Iwdg(Base):
    pure_reads = (0x0C,)

    def __init__(self, machine, name, base):
        self.ev = None
        self.enabled = True  # can be disabled from the CLI
        self.started = False
        self.fired = 0
        self.last_kick = 0
        super().__init__(machine, name, base, irqs={})

    def reset(self):
        super().reset()
        self.regs.update({0x08: 0xFFF})
        if getattr(self, "ev", None):
            self.ev.cancel()
        self.ev = None
        self.started = False
        #: PREDIV and RELV can be written (after the key 0x5555)
        self.unlocked = False
        #: watchdog ticks from last_kick to the reset, and the same in core cycles
        self.count = 0x1000
        self._timeout = self.timeout_cycles()
        #: PREDIV/RELV -> until when a write to it is being taken over (PVU, CRVU)
        self._busy = {0x04: 0, 0x08: 0}

    def _tick(self) -> float:
        """Core cycles per tick."""
        return (4 << min(self.regs.get(0x04, 0) & 7, 6)) * self.m.clock.hz / self.m.lsi_hz

    def timeout_cycles(self) -> int:
        return int(self.count * self._tick())

    def _arm(self) -> None:
        if self.ev:
            self.ev.cancel()
        self._timeout = self.timeout_cycles()
        self.ev = self.m.clock.at(self.last_kick + self._timeout, self._expire, "iwdg") if self.started else None

    def _kick(self) -> None:
        # cheap: just remember the time; the pending event re-arms itself lazily
        self.last_kick = self.m.clock.cycles
        count = (self.regs.get(0x08, 0xFFF) & 0xFFF) + 1
        if self.ev is None or count != self.count:
            self.count = count
            self._arm()

    def _expire(self) -> None:
        self.ev = None
        if self.m.feeding_watchdog():
            # asleep in a loop that reloads the watchdog on every iteration
            self.last_kick = self.m.clock.cycles
        due = self.last_kick + self._timeout
        if due > self.m.clock.cycles:
            self.ev = self.m.clock.at(due, self._expire, "iwdg")
            return
        self.fired += 1
        pwr = self.m.bus.peripherals.get("PWR")
        if type(pwr) is Pwr and not pwr.regs.get(0x08, 0) & 1 << 10:
            log.info("IWDG expired, but PWR_CTRL2.IWDGRSTEN is off: no reset")
            if self.m.strict:
                self.m.violation("watchdog", "IWDGRSTEN", "the watchdog expired without a reset, as PWR_CTRL2.IWDGRSTEN "
                                 "is off", note=True)
        elif self.enabled:
            log.warning("IWDG expired (pc=0x%08x) -> reset", self.m.pc)
            self.m.request_reset("IWDG")
        else:
            log.info("IWDG expired (ignored)")

    def read32(self, off):
        if off == 0x0C:
            now = self.m.now()
            return (now < self._busy[0x04]) | (now < self._busy[0x08]) << 1
        return self.regs.get(off, 0)

    def write32(self, off, v):
        if off == 0x00:
            k = v & 0xFFFF
            self.unlocked = k == 0x5555
            if k == 0xAAAA:
                self._kick()                    # before the start it only loads the counter
            elif k == 0xCCCC and not self.started:
                self.started = True
                self.last_kick = self.m.clock.cycles
                self._arm()
            return
        if off in self._busy:
            if self.m.strict and not self._accepts(off, v):
                return
            # how long it takes is not in the manual: some periods of the LSI
            self._busy[off] = self.m.now() + 5 * self.m.clock.hz // self.m.lsi_hz
            if off == 0x04 and self.started:    # the rest of the count goes on at the new rate
                now = self.m.clock.cycles
                self.count = max(1.0, self.count - (now - self.last_kick) / self._tick())
                self.last_kick = now
                self.regs[off] = v
                self._arm()
        self.regs[off] = v

    def _accepts(self, off: int, v: int) -> bool:
        if not self.unlocked:
            why = "while protected: the key 0x5555 has to come first"
        elif v == self.regs.get(off, 0) or self.m.now() >= self._busy[off]:
            return True
        else:
            why = "while the value before is still being taken over (IWDG_STS)"
        self.m.violation("watchdog", f"{off} {why}", f"IWDG {self.reg_name(off)} written {why}")
        return False


# --------------------------------------------------------------------------- RTC (calendar)
def _bcd(n: int) -> int:
    return ((n // 10) << 4) | (n % 10)


def _unbcd(b: int) -> int:
    return (b >> 4) * 10 + (b & 0xF)


class Rtc(Base):
    """Calendar RTC.  Runs on virtual time starting at a configurable epoch.

    TSH and DATE are held in the registers only in init mode; leaving it sets
    the calendar if one of them was written.  From memory of the STM32 manuals,
    whose register map this RTC shares: init mode, the alarm mask bits, alarms on
    EXTI line 17.  Not modelled: 12-hour format, sub-second alarms, calibration."""

    #: (alarm register, flag) of alarms A and B; flag register; their bits in CTRL
    ALARMS = ((0x1C, 0x100), (0x20, 0x200))
    FLAGS, CTRL = 0x0C, 0x08

    pure_reads = (0x00, 0x04, 0x0C, 0x28)
    #: seconds of the calendar per second
    rate = 1.0

    def __init__(self, machine, name, base):
        self.epoch = self._started = _dt.datetime.now().replace(microsecond=0)
        self.offset = 0.0
        self.wkup_ev = None
        self.alarm_evs = [None, None]
        self.cal_written = False
        super().__init__(machine, name, base)
        self.register_levels()

    def reset(self):
        super().reset()
        self.regs.update({0x0C: 0x07 | 0x20 | 0x10, 0x10: 0x007F00FF, 0x14: 0xFFFF})
        for ev in (self.wkup_ev, *self.alarm_evs):
            if ev:
                ev.cancel()
        self.wkup_ev = None
        self.alarm_evs = [None, None]
        self.cal_written = False

    def system_reset(self, why):
        """The RTC is in the backup domain (from memory of the STM32 manuals):
        only init mode ends."""
        self._init_mode(False)
        self.regs[0x0C] = self.regs.get(0x0C, 0) & ~0xC0

    def backup_reset(self) -> None:
        # the calendar runs on: the emulated device's RTC is set from the start
        self.reset()
        if self.m.strict:
            self.power_on()

    def power_on(self) -> None:
        """Strict mode: a calendar that has never been set."""
        self.epoch, self.offset = _dt.datetime(2000, 1, 1), -self.m.clock.seconds

    def now(self) -> _dt.datetime:
        return self.epoch + _dt.timedelta(seconds=self.m.clock.seconds + self.offset)

    def world_time(self) -> _dt.datetime:
        """What the servers on the network take for the time."""
        if not self.m.strict:
            return self.now()
        return self._started + _dt.timedelta(seconds=self.m.clock.seconds)

    def _to_exti(self, line: int) -> None:
        self.m.bus.get("EXTI").trigger(line)

    def level(self):
        sts = self.regs.get(0x0C, 0)
        ctrl = self.regs.get(0x08, 0)
        wkup = bool(sts & 0x400 and ctrl & 0x4000)
        alarm = bool(sts & 0x100 and ctrl & 0x1000 or sts & 0x200 and ctrl & 0x2000)
        if "RTCAlarm" not in self.irqs:             # STM32F0: one interrupt for all
            return {"RTC": wkup or alarm}
        return {"RTC": wkup, "RTCAlarm": alarm}

    def _calendar(self, off: int) -> int:
        t = self.now()
        if off == 0x00:
            return _bcd(t.second) | (_bcd(t.minute) << 8) | (_bcd(t.hour) << 16)
        return _bcd(t.day) | (_bcd(t.month) << 8) | ((t.isoweekday()) << 13) | (_bcd(t.year % 100) << 16)

    def read32(self, off):
        if off in (0x00, 0x04):
            return self.regs.get(off, 0) if self.regs.get(0x0C, 0) & 0x80 else self._calendar(off)
        if off == 0x0C:
            return self.regs.get(0x0C, 0) | 0x20 | 0x04 | 0x10
        if off == 0x28:
            return 0xFF - int((self.m.clock.seconds % 1) * 256)
        return self.regs.get(off, 0)

    def write32(self, off, v):
        if off == 0x0C:
            self._init_mode(bool(v & 0x80))
            cur = self.regs.get(0x0C, 0)
            if v & 0x80:
                cur |= 0xC0
            else:
                cur &= ~0xC0
            cur &= ~(~v & 0x1F00)  # clear event flags written as 0
            self.regs[0x0C] = cur
            return
        if off in (0x00, 0x04):
            self._write_calendar(off, v)
            return
        turned_on = v & ~self.regs.get(off, 0)
        self.regs[off] = v
        if off in (0x08, 0x14):
            self._wkup()
        if off in (0x08, 0x1C, 0x20):
            self._arm_alarms()
        if off == 0x08 and turned_on & 0x7000:      # an interrupt turned on, maybe for a flag that is up
            self.update_irq()

    def _init_mode(self, on: bool) -> None:
        """INIT is about to change to ``on``: take the calendar into the registers, or set it."""
        if on and not self.regs.get(0x0C, 0) & 0x80:
            self.regs[0x00], self.regs[0x04] = self._calendar(0x00), self._calendar(0x04)
            self.cal_written = False
        elif not on and self.cal_written:
            self._set_calendar(self.regs[0x00], self.regs[0x04])

    def _write_calendar(self, off: int, v: int) -> None:
        self.regs[off] = v
        if self.regs.get(0x0C, 0) & 0x80:
            self.cal_written = True
        else:                                       # outside init mode: the other half runs on
            self._set_calendar(v if off == 0x00 else self._calendar(0x00), v if off == 0x04 else self._calendar(0x04))

    def _set_calendar(self, tsh: int, date: int) -> None:
        self.cal_written = False
        try:
            newt = _dt.datetime(2000 + _unbcd((date >> 16) & 0xFF), max(1, _unbcd((date >> 8) & 0x1F)),
                                max(1, _unbcd(date & 0x3F)), _unbcd((tsh >> 16) & 0x3F),
                                _unbcd((tsh >> 8) & 0x7F), _unbcd(tsh & 0x7F))
        except ValueError:
            return
        self.offset += (newt - self.now()).total_seconds()
        self._arm_alarms()

    # -- alarms ------------------------------------------------------------
    def _next_match(self, reg: int, after: _dt.datetime) -> Optional[_dt.datetime]:
        """The first full second after ``after`` that matches an alarm register."""
        start = after.replace(microsecond=0) + _dt.timedelta(seconds=1)

        def field(masked, value, n):
            return range(n) if reg & masked else ((value,) if value < n else ())
        seconds = field(1 << 7, _unbcd(reg & 0x7F), 60)
        minutes = field(1 << 15, _unbcd(reg >> 8 & 0x7F), 60)
        hours = field(1 << 23, _unbcd(reg >> 16 & 0x3F), 24)
        for days in range(63):                      # the 31st comes at least this often
            day = start.date() + _dt.timedelta(days=days)
            if not reg & 1 << 31 and (day.isoweekday() != (reg >> 24 & 0xF) if reg & 1 << 30
                                      else day.day != _unbcd(reg >> 24 & 0x3F)):
                continue
            first = (start.hour, start.minute, start.second) if not days else (0, 0, 0)
            for h in hours:
                if h < first[0]:
                    continue
                for mi in minutes:
                    if (h, mi) < first[:2]:
                        continue
                    for sec in seconds:
                        if (h, mi, sec) >= first:
                            return _dt.datetime(day.year, day.month, day.day, h, mi, sec)
        return None

    def _arm_alarms(self) -> None:
        for i in (0, 1):
            self._arm_alarm(i, self.now())

    def _arm_alarm(self, i: int, after: _dt.datetime) -> None:
        ev, self.alarm_evs[i] = self.alarm_evs[i], None
        if ev:
            ev.cancel()
        off, flag = self.ALARMS[i]
        if not self.regs.get(self.CTRL, 0) & 0x100 << i or not self.rate:
            return
        due = self._next_match(self.regs.get(off, 0), after)
        if due is None:
            return

        def fire():
            self.regs[self.FLAGS] = self.regs.get(self.FLAGS, 0) | flag
            self._to_exti(17)
            self.update_irq()
            self._arm_alarm(i, due)
        # now() counts whole microseconds: one more, so that the calendar shows the alarm's second
        us = (due - self.now()) // _dt.timedelta(microseconds=1) + 1
        self.alarm_evs[i] = self.m.clock.after_us(us / self.rate, fire, "rtc-alarm")

    def _wkup_seconds(self, ctrl: int) -> float:
        """The period of the wake-up timer (0: it stands still)."""
        sel = ctrl & 7
        n = (self.regs.get(0x14, 0) & 0xFFFF) + 1
        return max(n if sel & 4 else n * (16 >> sel) / 32768.0, 0.001)

    def _wkup(self) -> None:
        if self.wkup_ev:
            self.wkup_ev.cancel()
            self.wkup_ev = None
        ctrl = self.regs.get(0x08, 0)
        secs = self._wkup_seconds(ctrl) if ctrl & 0x400 else 0
        if secs:
            def fire():
                self.regs[0x0C] = self.regs.get(0x0C, 0) | 0x400
                self._to_exti(20)
                self.update_irq()
                self._wkup()
            self.wkup_ev = self.m.clock.after(int(secs * self.m.clock.hz), fire, "rtc-wkup")


class RtcN32(Rtc):
    """The N32G45x's RTC: runs at the rate that RCC_BDCTRL.RTCSEL and the prescaler
    give, by default also without a clock (then at 1 Hz) and from today's date on.
    In strict mode it starts at 2000-01-01, stands still without a clock, is write
    protected (DBKP, the keys in WRP, init mode) and interrupts through EXTI only."""

    TSH, DATE, CTRL_, INITSTS, PRE, WKUPT, ALARMA, ALARMB, WRP, SUBS = 0x00, 0x04, 0x08, 0x0C, 0x10, 0x14, 0x1C, 0x20, 0x24, 0x28
    #: registers behind the keys (the manual does not list them: as on the STM32, which leaves out OPT)
    PROTECTED = (TSH, DATE, CTRL_, PRE, WKUPT, ALARMA, ALARMB, 0x2C, 0x3C, 0x44, 0x48)
    LINES = (("RTC", 20), ("RTCAlarm", 17))

    def reset(self):
        self._set_rate(0.0 if self.m.strict else 1.0)
        #: RTCCLK in Hz, 0 without one
        self.hz = 0 if self.m.strict else 32768
        self._unlocked, self._last_key = False, 0
        self._raised: Dict[str, bool] = {}
        #: when the calendar is in the shadow registers again (RSYF)
        self._synced = 0
        self._wrong_rate = ""
        #: strict mode: the calendar was read without a clock or at a wrong rate; checked again a little later
        self._doubt = None
        #: whether it runs from a clock that the firmware chose, and that clock's nominal frequency
        self._clock = False, 32768
        super().reset()

    def power_on(self) -> None:
        """A calendar that has never been set."""
        self.epoch, self.offset, self._t0 = _dt.datetime(2000, 1, 1), 0.0, self.m.clock.seconds

    def system_reset(self, why):
        super().system_reset(why)
        self._resync()

    # -- clock
    #: the calendar counts from here (seconds of the machine's clock)
    _t0 = 0.0

    def now(self) -> _dt.datetime:
        return self.epoch + _dt.timedelta(seconds=(self.m.clock.seconds - self._t0) * self.rate + self.offset)

    def _set_rate(self, rate: float) -> None:
        t = self.m.clock.seconds
        self.offset += (t - self._t0) * self.rate
        self._t0, self.rate = t, rate

    def _divs(self) -> int:
        return self.regs.get(self.PRE, 0) & 0x7FFF

    def clock_changed(self, off: Optional[int], _old: int, _new: int) -> None:
        """The RCC was written: which clock does the RTC run from, and how fast?"""
        if off not in (0x00, 0x20, 0x24):
            return
        rcc = self.m.bus.get("RCC")
        sel = rcc.regs.get(0x20, 0) >> 8 & 3
        on = sel and rcc.regs[0x20] & 1 << 15 and (rcc._on(("", "LSE", "LSI", "HSE")[sel]) or not self.m.strict)
        hz = (0, 32768, self.m.lsi_hz, rcc.hse_hz / 128)[sel] if on else 0 if self.m.strict else 32768
        self._prescale(hz, bool(on), 40_000 if sel == 2 else hz)

    def _prescale(self, hz: float, on: bool, nominal: float) -> None:
        div = ((self.regs.get(self.PRE, 0) >> 16 & 0x7F) + 1) * (self._divs() + 1)
        rate = hz / div if on or self.m.strict else 1.0
        self._clock = on, nominal
        self._wrong_rate = f"the RTC's second takes {div / nominal:.3g} s: wrong prescaler for its clock" \
            if on and abs(nominal / div - 1) > 0.03 else ""
        if (hz, rate) == (self.hz, self.rate):
            return
        self.hz = hz
        self._set_rate(rate)
        self._resync()
        self._arm_alarms()
        self._wkup()

    def _resync(self) -> None:
        self._synced = self.m.now() + int(2 * self.m.clock.hz / (self.hz or 32768))

    #: a register is written that leaves the running wake-up timer alone
    _keep_wkup = False

    def _wkup(self) -> None:
        if not self._keep_wkup:
            super()._wkup()

    def _wkup_seconds(self, ctrl: int) -> float:
        if not self.hz or not self.rate:
            return 0
        n = (self.regs.get(self.WKUPT, 0) & 0xFFFF) + 1
        return n / self.rate if ctrl & 4 else n * (16 >> (ctrl & 3)) / self.hz

    # -- interrupts: from the EXTI's lines 20 and 17 (by default also without them)
    def _to_exti(self, line: int) -> None:
        if not self.m.strict:
            super()._to_exti(line)

    def _level_of(self, name):
        return lambda: not self.m.strict and self.level()[name]

    def update_irq(self) -> None:
        if not self.m.strict:
            super().update_irq()
            return
        exti = self.m.bus.get("EXTI")
        for name, line in self.LINES:
            on = self.level()[name]
            if on != self._raised.get(name, False):
                self._raised[name] = on
                if on and not exti.regs.get(0x00, 0) & exti.regs.get(0x08, 0) & 1 << line:
                    self._report(f"{name} interrupt without the rising edge and the mask of EXTI line {line}: it never comes")
                exti.edge(line, on)

    # -- registers
    def _report(self, text: str) -> None:
        self.m.violation("rtc", text, text)

    def read32(self, off):
        if off == self.INITSTS:
            sts, ctrl = self.regs.get(off, 0), self.regs.get(self.CTRL_, 0)
            return sts & ~0x37 | (0x20 if self.hz and not (sts & 0x40 or ctrl & 0x20) and self.m.now() >= self._synced else 0) \
                | (0x10 if self.now().year % 100 else 0) | (0 if ctrl & 0x400 else 4) | ~ctrl >> 8 & 3
        if off == self.SUBS:
            return self._divs() - int(self.now().microsecond * (self._divs() + 1) // 1_000_000)
        if off == self.WRP:
            return 0
        if off in (self.TSH, self.DATE) and self.m.strict and self.m.running and self._doubt is None \
                and (not self.hz or self._wrong_rate):
            self._doubt = self.m.clock.after_ms(250, self._check_rate, "rtc-check")
        return super().read32(off)

    def _check_rate(self) -> None:
        """The calendar was read some time ago; a firmware may look at it before it sets the RTC up."""
        self._doubt = None
        if not self.hz:
            self._report("the RTC's calendar is read, but it stands still: no clock (RCC_BDCTRL)")
        elif self._wrong_rate:
            self._report(self._wrong_rate)

    def write32(self, off, v):
        if self.m.strict and not self.m.bus.get("PWR").backup_open():
            self._report("RTC written while the backup domain is protected (PWR_CTRL.DBKP)")
            return
        if off == self.WRP:
            self._unlocked = (self._last_key, v & 0xFF) == (0xCA, 0x53)
            self._last_key = v & 0xFF
            return
        sts = self.regs.get(self.INITSTS, 0)
        if self.m.strict:
            if not self._unlocked and off == self.INITSTS and (v ^ sts) & 0x80:
                self._report("the RTC's init mode is changed without the keys in RTC_WRP")
                v = v & ~0x80 | sts & 0x80              # the event flags need no key
            elif not self._unlocked and off in self.PROTECTED:
                self._report(f"RTC {self.reg_name(off)} written without the keys in RTC_WRP")
                return
            if off in (self.TSH, self.DATE, self.PRE) and not sts & 0x40:
                self._report(f"RTC {self.reg_name(off)} written outside init mode")
                return
            if off in (self.ALARMA, self.ALARMB) and self.regs.get(self.CTRL_, 0) & (0x100 if off == self.ALARMA else 0x200):
                self._report(f"RTC {self.reg_name(off)} written while the alarm is on")
                return
            if off == self.INITSTS and v & 0x80 and not self.hz:
                self._report("the RTC is set up without a clock (RCC_BDCTRL)")
        if off in (self.CTRL_, self.WKUPT):
            old = self.regs.get(off, 0)
            if self.regs.get(self.CTRL_, 0) & (v if off == self.CTRL_ else 0x400) & 0x400:
                # the wake-up timer runs on: a new period counts from the next wake-up
                if off == self.CTRL_ and (old ^ v) & 7 and self.m.strict:
                    self._report("RTC WKUPSEL changed while the wake-up timer is on")
                    v = v & ~7 | old & 7
                self._keep_wkup = True
        super().write32(off, v)
        self._keep_wkup = False
        if off == self.PRE:
            on, nominal = self._clock
            self._prescale(self.hz, on, nominal)
        elif off == self.INITSTS:
            if sts & 0x40 and not v & 0x80 or not v & 0x20:
                self._resync()
            if self.m.strict:
                self.update_irq()                       # a flag cleared
        elif off == self.CTRL_ and self.m.strict:
            self.update_irq()


# --------------------------------------------------------------------------- CRC
class Crc(Base):
    """CRC32, and CRC16 with the LRC (XOR) of the same bytes."""

    CRC16DAT, CRC16D, LRC = 0x10, 0x14, 0x18

    def reset(self):
        super().reset()
        self.crc = 0xFFFFFFFF

    pure_reads = (0x00,)

    def read32(self, off):
        if off == 0x00:
            return self.crc
        return self.regs.get(off, 0)

    def write32(self, off, v):
        if off == 0x00:
            # STM32-style CRC32 (poly 0x04C11DB7, MSB first, 32-bit words)
            crc = self.crc ^ v
            for _ in range(32):
                crc = ((crc << 1) ^ 0x04C11DB7) if crc & 0x80000000 else (crc << 1)
                crc &= 0xFFFFFFFF
            self.crc = crc
            return
        if off == 0x08 and v & 1:
            self.crc = 0xFFFFFFFF
            return
        if off == 0x0C:  # CRC16CTRL: CLR
            if v & 4:
                self.regs[self.CRC16D] = 0
            v &= ~4
        elif off == self.CRC16DAT:  # one byte at a time
            ctrl = self.regs.get(0x0C, 0)
            crc = self.regs.get(self.CRC16D, 0)
            v &= 0xFF
            # least significant bit first; whether the chip also reflects the result then
            # is not in the manual (this is the CRC16 of Modbus)
            if ctrl & 2:
                crc ^= v
                for _ in range(8):
                    crc = (crc >> 1) ^ 0xA001 if crc & 1 else crc >> 1
            else:
                crc ^= v << 8
                for _ in range(8):
                    crc = ((crc << 1) ^ 0x8005) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
            self.regs[self.CRC16D] = crc
            self.regs[self.LRC] = self.regs.get(self.LRC, 0) ^ v
        elif off == self.CRC16D:
            v &= 0xFFFF
        elif off in (0x04, self.LRC):
            v &= 0xFF
        self.regs[off] = v


# --------------------------------------------------------------------------- CAN (bxCAN compatible)
class Can(Base):
    def __init__(self, machine, name, base):
        self.tx_listeners: List[Callable[[int, bytes, bool], None]] = []
        self.rx: deque = deque()
        super().__init__(machine, name, base)
        self.register_levels()

    def reset(self):
        super().reset()
        self.regs.update({0x00: 0x10002, 0x04: 0xC02, 0x08: 0x1C000000})
        if hasattr(self, "rx"):
            self.rx.clear()

    def level(self):
        ie = self.regs.get(0x14, 0)
        rf0 = self.regs.get(0x0C, 0)
        tsts = self.regs.get(0x08, 0)
        return {f"{self.name}_RX0": bool(ie & 2 and rf0 & 3),
                f"{self.name}_TX": bool(ie & 1 and tsts & 0x10101)}

    def write32(self, off, v):
        if off == 0x00:  # MCTRL: INRQ/SLEEP handshake
            self.regs[0x00] = v
            msts = self.regs.get(0x04, 0) & ~3
            if v & 1:
                msts |= 1
            elif v & 2:
                msts |= 2
            self.regs[0x04] = msts
            return
        if off == 0x08:  # TSTS: rc_w1
            self.regs[0x08] = self.regs.get(0x08, 0) & ~(v & 0x00838383)
            for mb in range(3):             # ABRQ: a frame that still waits for the pins is given up (20.4.6)
                if v >> 8 * mb & 0x80 and self.regs.get(0x180 + 0x10 * mb, 0) & 1:
                    self.regs[0x180 + 0x10 * mb] &= ~1
                    self.regs[0x08] = self.regs[0x08] & ~(0xF << 8 * mb) | 1 << 8 * mb | 1 << 26 + mb
                    self.update_irq()
            return
        if off == 0x0C:  # RFF0: release mailbox
            if v & 0x20 and self.rx:
                self.rx.popleft()
                self._load_rx()
            return
        self.regs[off] = v
        if off in (0x180, 0x190, 0x1A0) and v & 1:
            self._send(off)
        elif off == 0x14:
            self.update_irq()

    def _send(self, off: int) -> None:
        """The mailbox at ``off`` goes out, as soon as the block is on its pins."""
        tmi, mb = self.regs.get(off, 0), (off - 0x180) // 0x10
        if not tmi & 1:                     # a reset since
            return
        pins = self.m.pins
        if pins is not None and not pins.can(self.name + "_"):
            self.regs[0x08] = self.regs.get(0x08, 0) & ~(0xF << 8 * mb | 1 << 26 + mb)
            self.m.clock.after_ms(1, lambda: self._send(off), self.name + "-tx")
            return
        ide = bool(tmi & 4)
        ident = (tmi >> 3) if ide else (tmi >> 21)
        dlc = self.regs.get(off + 4, 0) & 0xF
        data = (self.regs.get(off + 8, 0).to_bytes(4, "little") + self.regs.get(off + 12, 0).to_bytes(4, "little"))[:dlc]
        self.regs[off] = tmi & ~1
        self.regs[0x08] = self.regs.get(0x08, 0) | (3 << (8 * mb)) | (1 << (26 + mb))
        for l in self.tx_listeners:
            l(ident, data, ide)
        self.update_irq()

    def inject(self, ident: int, data: bytes, ide: bool = False) -> bool:
        pins = self.m.pins
        if pins is not None and (self.m.strict and pins.active(self.name + "_RX") is None or not pins.into(self.name + "_RX")):
            return False                    # it is off the bus: no clock, INIRQ or SLPRQ
        if len(self.rx) >= 3:  # FIFO 0 is three messages deep: overrun
            self.regs[0x0C] = self.regs.get(0x0C, 0) | 0x10
            return False
        self.rx.append((ident, bytes(data), ide))
        self._load_rx()
        return True

    def _load_rx(self) -> None:
        if not self.rx:
            self.regs[0x0C] = 0
            self.update_irq()
            return
        ident, data, ide = self.rx[0]
        self.regs[0x1B0] = ((ident << 3) | 4) if ide else (ident << 21)
        self.regs[0x1B4] = len(data)
        d = data.ljust(8, b"\0")
        self.regs[0x1B8] = int.from_bytes(d[:4], "little")
        self.regs[0x1BC] = int.from_bytes(d[4:], "little")
        self.regs[0x0C] = min(len(self.rx), 3) | (self.regs.get(0x0C, 0) & 0x18)
        self.update_irq()


# --------------------------------------------------------------------------- misc
class Pwr(Base):
    """Power control, with STOP0 and STOP2 (4.2.2, 4.2.3).  While the chip is stopped only the interrupts of the
    EXTI, so pins and the RTC, wake it; the IWDG counts on.  What the other blocks would do meanwhile (events of
    timers, received frames) still happens in their registers, but asks for no interrupt: on the chip their
    clocks stand still.  Afterwards the HSI is the system clock in the RCC; the emulator's time keeps its rate."""

    #: what keeps its registers in STOP2, and the end of the SRAM that is lost in it
    KEPT, LOST_SRAM = ("RCC", "PWR", "RTC", "BKP", "IWDG", "EXTI", "GPIO", "FLASH"), 0x20000

    def reset(self):
        super().reset()
        self.regs.update({0x08: 0x6E4, 0x0C: 0x5B70})
        self._resume()

    def _resume(self) -> None:
        self.m.nvic.__dict__.pop("set_pending", None) if hasattr(self.m, "nvic") else None

    def deep_sleep(self) -> bool:
        """WFI or WFE with SLEEPDEEP: False for STANDBY (CTRL.PDS), which is not modelled."""
        ctrl, nvic = self.regs.get(0x00, 0), self.m.nvic
        if ctrl & 2:
            return False
        if nvic.pend_set:
            return True                                     # it goes on at once
        stop2 = self.regs.get(0x08, 0) & 1 and not ctrl & 1
        wakes = {16 + irq for irq in self.m.bus.get("EXTI")._lines}

        def set_pending(exc: int) -> None:
            if exc in wakes and nvic.enabled[exc]:
                self._resume()
                self._woken(stop2)
                nvic.set_pending(exc)
            elif exc in wakes:
                nvic.pending[exc] = True
        nvic.set_pending = set_pending
        self.m.bus.get("WWDG").hold()
        return True

    def _woken(self, stop2: bool) -> None:
        bus = self.m.bus
        rcc = bus.get("RCC").regs
        rcc[0x00] = rcc.get(0x00, 0) & ~0x03030000 | 3      # HSE and PLL off, HSI on
        rcc[0x04] = rcc.get(0x04, 0) & ~0xF
        if stop2:
            self.m.write(self.m.sram_base, random.Random(self.m.clock.cycles).randbytes(min(self.LOST_SRAM, self.m.sram_size)))
            for name, p in bus.peripherals.items():
                if not name.startswith(self.KEPT) and p.base < 0xE0000000:       # those are the core's
                    p.reset()
        else:
            bus.get("WWDG").go_on()

    def write32(self, off, v):
        self.regs[off] = v & ~0xC if off == 0x00 else v     # CWKUP, CSBVBAT: always read 0

    def backup_open(self) -> bool:
        """The backup domain can be written (DBKP)."""
        return bool(self.regs.get(0x00, 0) & 1 << 8)


class Qspi(Base):
    """QSPI controller (DesignWare SSI style) in front of a serial NOR flash.

    Transfers happen at once.  Standard frames (``CTRL0.FRF`` = 0) exchange one
    byte per ``DATx`` write; the chip select is released when the firmware
    starts polling or reading.  Enhanced (dual/quad) frames take the opcode and
    a 24-bit address as one ``DATx`` word each, then data: written bytes
    (``TMOD`` = transmit only, ends on reconfiguration) or ``CTRL1`` + 1 read
    bytes (``TMOD`` = receive only).  Memory-mapped (XIP) reads are served by
    the window :func:`attach_qspi_flash` maps."""

    CTRL0, CTRL1, EN, TXFN, RXFN, STS, DAT = 0x00, 0x04, 0x08, 0x20, 0x24, 0x28, 0x60
    raw_reads = (RXFN, STS, DAT)
    #: opcodes SpiNorFlash implements (0xFF: mode bit reset, nothing to do)
    OPCODES = frozenset((0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x0B, 0x20, 0x32, 0x35, 0x52, 0x60, 0x6B,
                         0x90, 0x9F, 0xAB, 0xB9, 0xC7, 0xD8, 0xFF))

    def __init__(self, machine, name, base):
        self.device: Optional["SpiNorFlash"] = None
        self._warned: set = set()
        super().__init__(machine, name, base)

    def reset(self):
        super().reset()
        self._rx = deque()
        self._end()

    # one chip-select frame
    def _end(self) -> None:
        if self.device is not None and getattr(self, "_frame", 0):
            self.device.end()
        self._frame = 0       # DATx words written in this frame
        self._reading = 0     # bytes an enhanced read still delivers

    def _warn(self, key, msg, *args) -> None:
        if key not in self._warned:
            self._warned.add(key)
            log.warning(msg, *args)

    def _xfer(self, b: int) -> int:
        pins = self.m.pins
        if pins is not None and not pins.quad(self.name):
            return 0xFF
        v = self.device.xfer(b & 0xFF) if self.device is not None else 0xFF
        # IO1 is MISO of a standard frame, and may be an input then (above table 7-36)
        return v if pins is None or pins.into(self.name + "_IO1") else 0

    def _tx(self, v: int) -> None:
        ctrl0 = self.regs.get(self.CTRL0, 0)
        enhanced = bool(ctrl0 & 0x00C00000)
        tmod = ctrl0 & 0x0C00
        first = self._frame == 0
        if first and (v & 0xFF) not in self.OPCODES:
            self._warn(("op", v & 0xFF), "QSPI: unknown flash command 0x%02x at pc=0x%08x", v & 0xFF, self.m.pc)
        if not enhanced:
            self._rx.append(self._xfer(v))
        elif self._frame == 1:
            for shift in (16, 8, 0):
                self._xfer(v >> shift)
            if tmod == 0x0800:
                self._xfer(0)  # the controller's wait cycles
                self._reading = (self.regs.get(self.CTRL1, 0) & 0xFFFF) + 1
        else:
            self._xfer(v)
        self._frame += 1

    def read32(self, off):
        standard = not self.regs.get(self.CTRL0, 0) & 0x00C00000
        if standard and off in (self.STS, self.RXFN, self.DAT):
            self._end()
        if off == self.STS:  # never busy, TX FIFO empty, RX not empty
            return 0x2 | 0x4 | (0x8 if self._rx or self._reading else 0)
        if off == self.RXFN:
            return len(self._rx) + self._reading
        if off == self.TXFN:
            return 0
        if off == self.DAT:
            if self._rx:
                return self._rx.popleft()
            if self._reading:
                self._reading -= 1
                return self._xfer(0)
            return 0
        self._check_register(off)
        return self.regs.get(off, 0)

    def write32(self, off, value):
        if off == self.DAT:
            self._tx(value)
            return
        self._check_register(off)
        if off in (self.CTRL0, self.EN):  # reconfiguration releases the chip select
            self._end()
            self._rx.clear()
        self.regs[off] = value

    def _check_register(self, off) -> None:
        if off not in self.reg_names:
            self._warn(("reg", off), "QSPI: unknown register +0x%03x at pc=0x%08x", off, self.m.pc)


class Bkp(Base):
    """Backup registers survive soft resets (they are battery backed)."""

    def reset(self):
        if not hasattr(self, "regs") or not self.regs:
            super().reset()

    def backup_reset(self) -> None:
        super().reset()

    def write32(self, off, v):
        if self.m.strict and not self.m.bus.get("PWR").backup_open():
            self.m.violation("rtc", "BKP", "a backup register is written while the backup domain is protected "
                             "(PWR_CTRL.DBKP)")
            return
        self.regs[off] = v & 0xFFFF


class Wwdg(Base):
    """Window watchdog (17.3; RM0440, chapter 36; RM0360, chapter 20)."""

    #: where the prescaler is in CFG, and how wide
    TIMERB, TIMERB_MASK = 7, 3

    def __init__(self, machine, name, base, **kw):
        self.enabled = True  # can be disabled from the CLI
        self.ev = None
        super().__init__(machine, name, base, **kw)
        self.register_levels()

    def reset(self):
        super().reset()
        self.regs.update({0x00: 0x7F, 0x04: 0x7F})
        #: when the counter had the value in CTRL
        self.t0 = self.m.clock.cycles
        if self.ev:
            self.ev.cancel()
        self.ev = None

    @property
    def started(self) -> bool:
        return bool(self.regs.get(0x00, 0) & 0x80)

    def level(self):
        return {"WWDG": bool(self.regs.get(0x08, 0) & 1 and self.regs.get(0x04, 0) & 0x200)}

    def _tick(self) -> int:
        """Core cycles per count: PCLK1 / 4096 / a power of 2."""
        return (4096 << (self.regs.get(0x04, 0) >> self.TIMERB & self.TIMERB_MASK)) * self._apb_div()

    def _apb_div(self) -> int:
        ppre = self.m.bus.get("RCC").regs.get(0x04, 0) >> 8 & 7
        return 1 if ppre < 4 else 2 << ppre - 4

    def _count(self) -> int:
        """It counts down, and on from 0x7F, also while the watchdog is off."""
        return (self.regs.get(0x00, 0) & 0x7F) - (self.m.now() - self.t0) // self._tick() & 0x7F

    def _set(self, count: int) -> None:
        """Go on from ``count``."""
        self.regs[0x00] = self.regs.get(0x00, 0) & 0x80 | count
        self.t0 = self.m.now()
        if self.ev:
            self.ev.cancel()
        self.ev = None
        if self.started:
            if count > 0x40:
                self.ev = self.m.clock.at(self.t0 + (count - 0x40) * self._tick(), self._warn, "wwdg")
            elif count == 0x40:
                self.ev = self.m.clock.at(self.t0 + self._tick(), self._expire, "wwdg")
            else:
                self._expire()

    def hold(self) -> None:
        """PCLK1 stops."""
        self.regs[0x00] = self.regs.get(0x00, 0) & 0x80 | self._count()
        if self.ev:
            self.ev.cancel()
        self.ev = None

    def go_on(self) -> None:
        self._set(self.regs.get(0x00, 0) & 0x7F)

    def _warn(self) -> None:
        self._set(0x40)
        self.regs[0x08] = 1
        self.update_irq()

    def _expire(self) -> None:
        self.ev = None
        if self.enabled:
            log.warning("WWDG expired, or was fed too early (pc=0x%08x) -> reset", self.m.pc)
            self.m.request_reset("WWDG")

    def read32(self, off):
        if off == 0x00:
            return self.regs[0x00] & 0x80 | self._count()
        return self.regs.get(off, 0)

    def write32(self, off, v):
        if off == 0x00:
            early = self.started and self._count() > self.regs.get(0x04, 0) & 0x7F
            self.regs[0x00] = self.regs.get(0x00, 0) & 0x80 | v & 0x80      # ACTB stays until a reset
            self._set(v & 0x7F)
            if early:
                self._expire()
        elif off == 0x04:
            count = self._count()
            self.regs[0x04] = v & (0x27F | self.TIMERB_MASK << self.TIMERB) | self.regs.get(0x04, 0) & 0x200    # and so does EWINT
            self._set(count)
            self.update_irq()
        elif off == 0x08:
            self.regs[0x08] = self.regs.get(0x08, 0) & v & 1


CLASSES = {
    "RCC": Rcc, "FLASH": FlashCtl, "EXTI": Exti, "DMA1": Dma, "DMA2": Dma, "IWDG": Iwdg, "RTC": RtcN32, "AFIO": Afio, "DBG": Dbg,
    "CRC": Crc, "DAC": Dac, "PWR": Pwr, "QSPI": Qspi, "BKP": Bkp, "WWDG": Wwdg,
    "CAN1": Can, "CAN2": Can,
}
for _n in ("USART1", "USART2", "USART3", "UART4", "UART5", "UART6", "UART7"):
    CLASSES[_n] = Usart
for _n in ("TIM1", "TIM2", "TIM3", "TIM4", "TIM5", "TIM6", "TIM7", "TIM8"):
    CLASSES[_n] = AdcTimer
for _n in ("ADC1", "ADC2", "ADC3", "ADC4"):
    CLASSES[_n] = Adc
for _n in ("I2C1", "I2C2", "I2C3", "I2C4"):
    CLASSES[_n] = I2c
for _n in ("SPI1", "SPI2", "SPI3"):
    CLASSES[_n] = Spi


def build(machine, uid: bytes = bytes.fromhex("4d5354454d55303132333435"), flash_kb: int = 512, sram_kb: int = 144) -> None:
    """Attach all N32G45x peripherals to ``machine``."""
    machine.level_sources = getattr(machine, "level_sources", {})
    for name, info in _DB.items():
        base = info["base"]
        if name.startswith("GPIO"):
            p = Gpio(machine, name, base, name[-1])
        else:
            cls = CLASSES.get(name, Base)
            p = cls(machine, name, base)
        machine.bus.attach(p)
    machine.bus.get("AFIO").handled = Exti.EXTICR
    machine.bus.get("RCC").watchers.append(machine.bus.get("RTC").clock_changed)
    # DBG_ID: SRAM and flash size, 0x452 in three parts (the revision is unknown); SysTick calibration: 1 ms at HCLK/8
    machine.idcode = sram_kb // 16 - 1 << 28 | 2 << 20 | flash_kb // 64 << 16 | 4 << 12 | 5 << 8
    machine.nvic.st_calib = 18000
    # the SRAM but for its last 16 KB, the R-SRAM, is there a second time for fast execution
    machine.map_sram_alias(0x10000000, min(machine.sram_size - 0x4000, 0x20000))
    # peripheral windows (APB1/APB2/AHB) and the QSPI/XMC control block
    machine.bus.map_window(0x40000000, 0x30000)
    machine.bus.map_window(0xA0000000, 0x2000)
    # external SRAM of the Venus E 3.0/A/D control boards (XMC bank 1): their
    # firmware uses it up to the last bytes of 4 MB
    machine.map_ram(EXT_RAM_BASE, EXT_RAM_SIZE)
    machine.ext_ram = EXT_RAM_BASE, EXT_RAM_SIZE
    # system memory: UID (0x1FFFF7F0) and flash size (0x1FFFF7E0)
    machine.map_ram(0x1FFF0000, 0x10000)
    machine.write(0x1FFFF7E0, (flash_kb).to_bytes(2, "little"))
    uid12 = uid[:12].ljust(12, b"\0")
    machine.write(0x1FFFF7F0, uid12)  # UID (reference manual)
    machine.write(0x1FFFF270, uid12)  # where Marstek firmware actually reads its 96-bit ID
    machine.write(0x1FFFF7C0, (uid12 + b"N32G").ljust(16, b"\0"))  # UCID
    machine.write(0x1FFFF7E8, uid12)  # STM32F1-style location, too
    _map_bitband(machine)


EXT_RAM_BASE, EXT_RAM_SIZE = 0x60000000, 0x400000

#: where the QSPI flash appears for memory-mapped (XIP) reads
QSPI_XIP_BASE = 0x90000000


def attach_qspi_flash(machine, path: str = None, size: int = 4 << 20) -> "SpiNorFlash":
    """Put a serial NOR flash behind the QSPI controller and map its content at
    :data:`QSPI_XIP_BASE`."""
    flash = SpiNorFlash(machine, size=size, path=path, gpio_framing=False)
    machine.map_ram(QSPI_XIP_BASE, size)

    def mirror(addr: int, length: int) -> None:
        machine.write(QSPI_XIP_BASE + addr, flash.mem[addr:addr + length])

    flash.on_change = mirror
    mirror(0, size)
    machine.bus.get("QSPI").device = flash
    return flash


def _map_bitband(machine) -> None:
    """Bit-band alias regions for SRAM (0x22000000) and peripherals (0x42000000)."""
    uc = machine.uc

    def sram_rd(uc_, off, size, _):
        addr = 0x20000000 + (off >> 5)
        bit = (off >> 2) & 7
        return (machine.read(addr, 1)[0] >> bit) & 1

    def sram_wr(uc_, off, size, value, _):
        addr = 0x20000000 + (off >> 5)
        bit = (off >> 2) & 7
        b = machine.read(addr, 1)[0]
        b = (b | (1 << bit)) if value & 1 else (b & ~(1 << bit))
        machine.write(addr, bytes([b & 0xFF]))

    # tracers see the word register behind the alias, as kind "rb" or "wb"
    def per_rd(uc_, off, size, _):
        addr = 0x40000000 + (off >> 5)
        bitpos = ((off >> 2) & 7) + 8 * (addr & 3)
        p, reg = machine.bus.route(addr & ~3)
        v = p.read32(reg)
        for t in machine.bus.tracers:
            t("rb", p, reg, 4, v)
        return (v >> bitpos) & 1

    def per_wr(uc_, off, size, value, _):
        addr = 0x40000000 + (off >> 5)
        bitpos = ((off >> 2) & 7) + 8 * (addr & 3)
        p, reg = machine.bus.route(addr & ~3)
        cur = p.regs.get(reg, 0)
        new = (cur | (1 << bitpos)) if value & 1 else (cur & ~(1 << bitpos))
        for t in machine.bus.tracers:
            t("wb", p, reg, 4, new)
        p.write32(reg, new)

    uc.mmio_map(0x22000000, 0x02000000, sram_rd, None, sram_wr, None)
    uc.mmio_map(0x42000000, 0x00600000, per_rd, None, per_wr, None)
    machine._bitband_cbs = (sram_rd, sram_wr, per_rd, per_wr)


# --------------------------------------------------------------------------- SPI NOR flash
class SpiNorFlash(SpiDevice):
    """W25Qxx-style serial NOR flash on an SPI bus.

    Commands: 9F (JEDEC ID), 90 (manufacturer/device ID), 05/35 (status),
    01 (write status: quad enable), 06/04 (write enable/disable),
    03/0B/6B (read / fast read / quad read), 02/32 (page program), 20/52/D8 (4K/32K/64K erase), C7/60 (chip erase), B9/AB (power down/up).

    Chip select: if ``cs`` = (gpio_peripheral, pin) is given, transactions are
    framed by that pin; otherwise any change of a GPIO output ends the
    current command (firmwares toggle CS between transactions).  With
    ``gpio_framing=False`` the controller frames them by calling :meth:`end`."""

    def __init__(self, machine, size: int = 4 << 20, jedec: bytes = b"\xef\x40\x16", path: str = None,
                 cs=None, gpio_framing: bool = True):
        self.m = machine
        self.mem = bytearray(b"\xff" * size)
        self.jedec = jedec
        self.path = path
        #: called with (address, length) after the content changed
        self.on_change: Optional[Callable[[int, int], None]] = None
        if path:
            self.load(path)
        self.qe = False
        self.cmd = []
        self.wel = False
        self.selected = False
        self.dirty = False
        #: how long an erase or a page program keeps the BUSY bit set (0: done at once);
        #: while busy only the status registers can be read, other commands are ignored
        self.erase_ms = 0.0
        self.program_ms = 0.0
        self._busy_until = 0
        if cs is not None:
            gpio, pin = cs
            gpio.board(pin, low=False)
            gpio.watchers.append(lambda p, lvl: self._cs(lvl == 0) if p == pin else None)
        elif gpio_framing:
            for name, p in machine.bus.peripherals.items():
                if name.startswith("GPIO") and hasattr(p, "watchers"):
                    p.watchers.append(lambda pin, lvl: self._end())

    def load(self, path: str) -> None:
        """Use ``path`` as backing file and read it if it exists."""
        self.path = path
        try:
            data = open(path, "rb").read()[: len(self.mem)]
        except OSError:
            return
        self.mem[:len(data)] = data
        self._changed(0, len(self.mem))

    def _changed(self, addr: int, length: int) -> None:
        if self.on_change is not None:
            self.on_change(addr, length)

    def end(self) -> None:
        """Release the chip select: finish the current command."""
        self._end()

    def _cs(self, active: bool) -> None:
        if not active:
            self._end()
        self.selected = active

    def _end(self) -> None:
        if self.cmd:
            self._finish()
        self.cmd = []

    @property
    def busy(self) -> bool:
        return self.m.clock.cycles < self._busy_until

    def _start_busy(self, ms: float) -> None:
        if ms:
            self._busy_until = self.m.clock.cycles + self.m.clock.ms_to_cycles(ms)

    def _addr(self) -> int:
        return ((self.cmd[1] << 16) | (self.cmd[2] << 8) | self.cmd[3]) % len(self.mem)

    def xfer(self, b: int) -> int:
        self.cmd.append(b)
        op = self.cmd[0]
        n = len(self.cmd)
        if self.busy:
            if op == 0x05:
                return 0x01
            if op != 0x35:
                return 0xFF
        if op == 0x9F:
            return self.jedec[n - 2] if 2 <= n <= 1 + len(self.jedec) else 0xFF
        if op == 0x90:
            return (self.jedec[0], self.jedec[2])[(n - 5) % 2] if n >= 5 else 0
        if op in (0x05, 0x35):
            return (0x02 if self.wel else 0x00) if op == 0x05 else (0x02 if self.qe else 0x00)
        if op == 0x03 and n > 4:
            return self.mem[(self._addr() + n - 5) % len(self.mem)]
        if op in (0x0B, 0x6B) and n > 5:
            return self.mem[(self._addr() + n - 6) % len(self.mem)]
        if op in (0x02, 0x32) and n > 4 and self.wel:
            a = self._addr()
            page = a & ~0xFF
            self.mem[page | ((a + n - 5) & 0xFF)] &= b
            self.dirty = True
        return 0xFF

    def _finish(self) -> None:
        op = self.cmd[0]
        if self.busy:
            return
        if op == 0x06:
            self.wel = True
        elif op == 0x04:
            self.wel = False
        elif op in (0x20, 0x52, 0xD8) and len(self.cmd) >= 4 and self.wel:
            size = {0x20: 0x1000, 0x52: 0x8000, 0xD8: 0x10000}[op]
            a = self._addr() & ~(size - 1)
            self.mem[a:a + size] = b"\xff" * size
            self.wel = False
            self.dirty = True
            self._start_busy(self.erase_ms)
            self._changed(a, size)
        elif op in (0xC7, 0x60) and self.wel:
            self.mem[:] = b"\xff" * len(self.mem)
            self.wel = False
            self.dirty = True
            self._start_busy(self.erase_ms)
            self._changed(0, len(self.mem))
        elif op == 0x01 and len(self.cmd) >= 2 and self.wel:
            if len(self.cmd) >= 3:
                self.qe = bool(self.cmd[2] & 0x02)
            self.wel = False
        elif op in (0x02, 0x32):
            if self.wel and len(self.cmd) > 4:
                self._changed(self._addr() & ~0xFF, 0x100)
                self._start_busy(self.program_ms)
            self.wel = False

    def save(self) -> None:
        if self.path and self.dirty:
            open(self.path, "wb").write(self.mem)
            self.dirty = False
