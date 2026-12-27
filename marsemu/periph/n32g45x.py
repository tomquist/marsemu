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
from typing import Callable, Dict, List, Optional, Tuple

from unicorn import UcError

from ..core.bus import Peripheral, UnknownPeripheral
from ..core.machine import ALL_REGS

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
    def __init__(self, machine, name, base, **kw):
        #: called with (offset, old, new) on each write, with offset None on a reset
        self.watchers: List[Callable[[Optional[int], int, int], None]] = []
        super().__init__(machine, name, base, **kw)

    def reset(self):
        # the reset flags in CTRLSTS survive a system reset until RMRSTF removes them; power-on sets PIN and POR
        before = getattr(self, "regs", {}).get(0x24)
        flags = 0x0C000000 if before is None else before & 0xFFF80000
        super().reset()
        self.regs.update({0x00: 0x83, 0x04: 0, 0x14: 0x14, 0x24: flags | 3, 0x2C: 0x3800, 0x30: 0x3840})
        for w in self.watchers:
            w(None, 0, 0)

    def write32(self, off, v):
        if off == 0x00:  # CTRL: ready flags follow enables
            v &= ~((1 << 1) | (1 << 17) | (1 << 25))
            if v & 1:
                v |= 1 << 1
            if v & (1 << 16):
                v |= 1 << 17
            if v & (1 << 24):
                v |= 1 << 25
        elif off == 0x04:  # CFG: switch status follows switch
            v = (v & ~0xC) | ((v & 3) << 2)
        elif off == 0x08:  # CLKINT: clear bits
            v &= 0x1F00
        elif off == 0x20:  # BDCTRL: LSE ready
            v = (v & ~2) | (2 if v & 1 else 0)
            if v & (1 << 16):  # BDSFTRST
                v = 0
                self.reset_backup_domain()
        elif off == 0x24:  # CTRLSTS: LSI ready, RMRSTF clears reset flags
            keep = self.regs.get(0x24, 0) & 0xFFF80000
            if v & (1 << 24):
                keep = 0
            v = (v & 0x1) | (2 if v & 1 else 0) | keep
        old = self.regs.get(off, 0)
        self.regs[off] = v
        for w in self.watchers:
            w(off, old, v)

    #: control/status register with the reset-cause flags.  Their positions, that they
    #: stay until the firmware removes them, and that a reset from inside the chip also
    #: pulls the reset pin (PINRSTF), are from memory of the STM32 manuals.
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

    def reset_backup_domain(self) -> None:
        for name in ("RTC", "BKP", "TAMP"):
            p = self.m.bus.peripherals.get(name)
            if p is not None:
                p.backup_reset()

    def sysclk(self) -> int:
        return self.m.clock.hz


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
        ctypes.memmove(ctypes.addressof(self.m.flash) + off, torn, len(torn))
        return True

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

    def reset(self):
        super().reset()
        self.regs.update({0x00: 0x30, 0x10: 0x80, 0x1C: 0x03FFFFFC, 0x20: 0xFFFFFFFF})
        self.key_stage = 0
        self.erases = 0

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
        try:
            self.m.uc.ctl_remove_cache(addr, addr + size)
            self.m.uc.ctl_remove_cache(off, off + size)
        except Exception:  # pragma: no cover
            pass
        self.erases += 1
        log.debug("flash erase 0x%08x +0x%x (pc=0x%08x)", addr, size, self.m.pc)


# --------------------------------------------------------------------------- GPIO
class Gpio(Base):
    pure_reads = (0x08,)

    def __init__(self, machine, name, base, port: str):
        self.port = port
        self.inputs: Dict[int, int] = {}  # pin -> forced input level
        #: level read on floating inputs; boards mostly use external pull-ups
        #: (buttons, open-drain status lines), so idle-high is the safe default
        self.float_level = 1
        self.watchers: List[Callable[[int, int], None]] = []
        #: (pin, fn): ``fn(level)`` whenever what the MCU drives on ``pin``
        #: changes: 0 or 1 as an output, None when released (an input), e.g.
        #: on a reset; unlike :attr:`watchers` this sees mode changes too
        self.drive_watchers: List[Tuple[int, Callable[[Optional[int]], None]]] = []
        super().__init__(machine, name, base)

    def reset(self):
        before = self._drives()
        super().reset()
        self.regs.update({0x00: 0x44444444, 0x04: 0x44444444})
        self._notify_drives(before)

    def mode(self, pin: int) -> int:
        cfg = self.regs.get(0x00 if pin < 8 else 0x04, 0)
        return (cfg >> (4 * (pin & 7))) & 0xF

    def pin_out(self, pin: int) -> int:
        return (self.regs.get(0x0C, 0) >> pin) & 1

    def driven(self, pin: int) -> Optional[int]:
        """The level the MCU drives on ``pin``, or None if it is an input."""
        return self.pin_out(pin) if self.mode(pin) & 3 else None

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
            if pin in self.inputs:
                bit = self.inputs[pin]
            else:
                md = self.mode(pin)
                if md & 3:  # output: reads back the driven level
                    bit = (odr >> pin) & 1
                elif (md >> 2) == 2:  # input with pull-up/down
                    bit = (odr >> pin) & 1
                elif md == 0:  # analog
                    bit = 0
                else:
                    bit = self.float_level
            v |= (bit & 1) << pin
        return v

    def read32(self, off):
        if off == 0x08:
            return self._pid()
        return self.regs.get(off, 0)

    def write32(self, off, v):
        old = self.regs.get(0x0C, 0)
        drives = self._drives() if self.drive_watchers else None
        if off == 0x10:  # PBSC: set/reset
            new = (old | (v & 0xFFFF)) & ~(v >> 16)
            self.regs[0x0C] = new
        elif off == 0x14:  # PBC
            self.regs[0x0C] = old & ~(v & 0xFFFF)
        else:
            self.regs[off] = v
        new = self.regs.get(0x0C, 0)
        if new != old and self.watchers:
            for pin in range(16):
                if (new ^ old) >> pin & 1:
                    for w in self.watchers:
                        w(pin, (new >> pin) & 1)
        if drives is not None:
            self._notify_drives(drives)

    def set_input(self, pin: int, level: int) -> None:
        self.inputs[pin] = level & 1
        self.m.bus.get("EXTI").gpio_edge(self.port, pin, level)


# --------------------------------------------------------------------------- EXTI
class Exti(Base):
    LINE_IRQ = {0: 6, 1: 7, 2: 8, 3: 9, 4: 10, **{i: 23 for i in range(5, 10)},
                **{i: 40 for i in range(10, 16)}, 16: 1, 17: 41, 18: 42}

    def __init__(self, machine, name, base):
        super().__init__(machine, name, base, irqs={})

    def write32(self, off, v):
        if off == 0x14:  # PEND: write-1-to-clear
            self.regs[0x14] = self.regs.get(0x14, 0) & ~v
            return
        if off == 0x10:  # SWIE
            self.regs[0x10] = v
            for line in range(20):
                if v & (1 << line):
                    self.trigger(line)
            return
        self.regs[off] = v

    def trigger(self, line: int) -> None:
        self.regs[0x14] = self.regs.get(0x14, 0) | (1 << line)
        if self.regs.get(0x00, 0) & (1 << line):
            irq = self.LINE_IRQ.get(line)
            if irq is not None:
                self.m.nvic.set_pending(16 + irq)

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
        edge = 0x08 if level else 0x0C
        if self.regs.get(edge, 0) & (1 << pin):
            self.trigger(pin)


# --------------------------------------------------------------------------- USART
class UartDevice:
    """Something on the other end of a UART (FC41D, BMS, a console, ...)."""

    def attach(self, uart: "Usart") -> None:
        self.uart = uart

    def on_tx(self, data: bytes) -> None:  # bytes sent by the MCU
        raise NotImplementedError


class Usart(Base):
    """USART with an STM32F1-style register file (N32G45x).  Subclasses
    change the offsets/bits for the newer STM32 USART (ISR/ICR/RDR/TDR)."""

    O_STS, O_RDR, O_TDR, O_BRR, O_CR1, O_CR3 = 0x00, 0x04, 0x04, 0x08, 0x0C, 0x14
    CR1_UE, CR1_RE = 1 << 13, 1 << 2
    STS_RESET = 0xC0
    DMA_REG = 0x04          # the data register: the one DMA transfers are modelled for
    TXE, TC, RXNE, IDLE, ORE = 0x80, 0x40, 0x20, 0x10, 0x08
    CR3_DMAR = 0x40

    def __init__(self, machine, name, base):
        self.device: Optional[UartDevice] = None
        self.rx: deque = deque()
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
        self._tx_dma = self._tx_prev = None
        #: the channel that sends, and whether the byte on the line is lost (the transmitter went off)
        self.dma_tx = None
        self._cut = False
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
                   self._tx_prev and self._tx_prev[0]):
            if ev:
                ev.cancel()
        self.rx_event = self.idle_event = None
        self._tx_ev = self._tx_dma = self._tx_prev = self.dma_tx = None
        self._cut, self._seen = False, 0
        self._tx_hold.clear()
        self.rx.clear()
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
            return self.m.clock.hz // self.pclk_div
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
        now, regs = m.now(), m.rr_many(ALL_REGS)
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
            turns = (self._tx_ev.when - now) // period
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
        self._cut = bool(txen)
        if txen or lost:
            self.m.violation("uart", self.name + " cut", f"{self.name} is switched off while it still sends")

    def _garble_last(self, data: bytes) -> bytes:
        if self._cut and data:
            data = data[:-1] + bytes((data[-1] ^ 0xA5,))
        self._cut = False
        return data

    def _line(self, data: bytes) -> bytes:
        """``data`` as it arrives over a line whose ends may have different baud rates."""
        if not self.m.strict:
            return data
        brr = self.regs.get(self.O_BRR, 0)
        baud = self.baud() if brr >= 16 else 0      # the smallest divider is 1
        if baud:
            if not self.line_baud:
                return data
            # what a receiver tolerates that takes noise for an error, with 8 data bits
            if abs(baud / self.line_baud - 1) < (0.0333 if brr & 15 else 0.0375):
                if not self.regs.get(self.O_CR1, 0) & 0x1400:
                    return data
                self.m.violation("uart", self.name + " format", f"{self.name} uses 9 data bits or a parity bit, what is "
                                 "connected to it 8 data bits without parity")
                return bytes(b ^ 0xA5 for b in data)
        self.m.violation("uart", self.name + " baud", f"{self.name} runs at {baud} baud, what is connected to it at "
                         f"{self.line_baud}" if baud else f"{self.name} is used without a baud rate")
        return bytes(b ^ 0xA5 for b in data)        # some garbage

    def _tx_off(self) -> bool:
        """Strict mode: the firmware sends while its transmitter is off."""
        if not self.m.strict or self.regs.get(self.O_CR1, 0) & self.CR1_UE and self.regs.get(self.O_CR1, 0) & 8:
            return False
        self.m.violation("uart", self.name + " tx", f"{self.name} sends with its transmitter off")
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
            if self._tx_hold:
                self._tx_frame(self._tx_hold.popleft(), self.m.clock.cycles)
                self._set(self.TXE)
            else:
                self._set(self.TXE if self._tx_dma else self.TXE | self.TC)
            self._tx(self._garble_last(bytes((b,))) if self._cut else bytes((b,)))
            self.update_irq()
        self._tx_ev = self.m.clock.at(start + self.byte_cycles(), end, self.name + "-tx")

    def _tx(self, data: bytes) -> None:
        if self.m.strict:
            data = self._line(data)
        if not data:
            return
        self.tx_total += len(data)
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
        self.rx.extend(self._line(data))
        self._schedule_rx()

    def _listening(self) -> bool:
        gate = self.m.bus.gate
        return self.rx_enabled() and (gate is None or gate.enabled(self.name))

    def rx_enabled(self) -> bool:
        c1 = self.regs.get(self.O_CR1, 0)
        return bool(c1 & self.CR1_UE) and bool(c1 & self.CR1_RE)

    def rx_fifo(self) -> bool:
        """Whether a receive FIFO takes bytes beyond the first (only on newer STM32 USARTs)."""
        return False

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
            dma.push(b)
            self.rx_total += 1
        else:
            unread = self.regs.get(self.O_STS, 0) & self.RXNE and not self.rx_fifo()
            if unread and not self._held:
                self.rx_overruns += 1
                if self.m.strict:
                    # the CPU stood still for a flash operation: shipped firmware loses bytes that way too
                    flash = self.m.flash_held(self.byte_cycles())
                    self.m.violation("uart", f"{self.name} overrun {flash}", f"{self.name} lost received bytes that "
                                     "were not read in time" + flash * ", during a flash operation", note=flash)
            if self.regs.get(self.O_STS, 0) & self.RXNE and not (unread and self.strict_rx):
                # previous byte not consumed: hold the line (flow control)
                self._held = True
                self.rx_event = self.m.clock.after(self.byte_cycles(), self._rx_byte, self.name + "-rx")
                return
            self._held = False
            b = self.rx.popleft()
            if unread:
                self._set(self.ORE)
            else:
                self.rx_total += 1
                self.regs[self.O_RDR] = b
                self._set(self.RXNE)
        if self.rx:
            self.rx_event = self.m.clock.after(self.byte_cycles(), self._rx_byte, self.name + "-rx")
        else:
            if self.idle_event:
                self.idle_event.cancel()
            self.idle_event = self.m.clock.after(self.byte_cycles(), self._idle, self.name + "-idle")
        self.update_irq()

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
            self._tx_prev = self._tx_dma
            start = max(start, self._tx_dma[0].when)
        self._clear_tc()
        if self._tx_off():
            data = b""
        if self._tx_ev is not None:                 # behind the bytes the CPU wrote
            start = self._tx_ev.when + bc * len(self._tx_hold)

        def done():
            block = self._garble_last(rec[2])
            if self._tx_dma is not rec:             # another block follows without a gap
                self._tx_prev = None
                self._tx(block)
                return
            self._tx_dma = None
            # a circular channel goes on without a gap: no TC between its passes
            more = self._tx_hold or ch.active() and ch.cfg() & 0x20
            self._set(self.TXE if more else self.TXE | self.TC)
            self._tx(block)
            if self._tx_hold and self._tx_ev is None:
                self._tx_frame(self._tx_hold.popleft(), clock.cycles)
            self.update_irq()
        end = start + bc * len(data)
        self._tx_dma = rec = [clock.at(end, done, self.name + "-txc"), done, data, start]
        return end - clock.cycles

    def dma_stopped(self) -> None:
        """The channel was disabled: the byte on the line still leaves, the rest does not."""
        if self._tx_dma is None:
            return
        ev, done, data, start = self._tx_dma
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
        """The receive DMA goes on: a byte that waits in the data register is the first it takes (F1-style parts)."""
        ch = self.dma_rx
        if self.O_RDR == self.O_TDR and ch is not None and self.regs.get(self.O_STS, 0) & self.RXNE and \
                self.regs.get(self.O_CR3, 0) & self.CR3_DMAR and ch.active() and ch.ndtx:
            self._clr(self.RXNE)
            ch.push(self.regs.get(self.O_RDR, 0))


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
            if self.dma.m.strict and not self.dma.m.is_ram(addr, len(data)):
                raise ValueError(addr)
            self.dma.m.write(addr, data)
        except Exception:                                       # noqa: BLE001 - UcError, or ours
            return not self._bad_memory(addr)
        return True

    def _complete(self) -> None:
        """All items are transferred (not circular): on the N32 that also disables the channel."""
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
        self._sink = None
        if cfg & 0x4000:  # mem2mem
            if self.total:
                self._copy()
            return
        if owner is None or self.dma.N32 and not self._served(owner):
            return
        if cfg & 0x10:  # memory -> peripheral
            self._sink = getattr(owner, "dma_from_memory", None)
            if self._sink is not None and self.total:
                self._send()
        else:  # peripheral -> memory
            src = getattr(owner, "dma_to_memory", None)
            if src is not None:
                src(self)

    def _served(self, owner) -> bool:
        """Whether the requests of the peripheral at PADDR reach this channel (N32G45x)."""
        cfg, m, me = self.cfg(), self.dma.m, f"{self.dma.name} channel {self.idx}"
        off = self.paddr - owner.base
        if off != getattr(owner, "DMA_REG", None):
            m.bus.note(owner, off, "DMA", 0)
            if m.strict:
                m.violation("unmodelled", f"{self.dma.name}.{self.idx}", f"{me} is set up for {owner.name} "
                            f"{owner.reg_name(off)}: marsemu does not model such transfers", note=True)
            return False
        if m.strict and cfg & 0x40 and self.total > 1:
            m.violation("dma", me + " pinc", f"{me} increments the address of {owner.name}'s data register")
        req = owner.name if isinstance(owner, Adc) else owner.name + ("_TX" if cfg & 0x10 else "_RX")
        if req not in _ALL_REQUESTS:
            return True
        lines, regs = DMA_REQUESTS[self.dma.name], self.dma.regs
        if regs.get(0xA8, 0) & 1:
            sel, names = regs.get(self.off + 0x10, 0) & 0x3F, " ".join(lines).split()
            if sel < len(names) and names[sel] == req:
                return True
        elif req in lines[self.idx - 1].split():
            return True
        text = f"{me} is set up for {req}, whose requests do not reach it"
        if not m.strict:
            log.warning(text)
            return True
        m.violation("dma", f"{me} {req}", text)
        return False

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
                items = struct.unpack(_PACK[size] % k, m.read(src, k * size))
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
                data = self.dma.m.read(self.maddr + first, end - first)
            else:
                data = bytes(self.dma.m.read(self.maddr + i * step, 1)[0] for i in range(first, end))
        except UcError:
            if self._bad_memory(self.maddr):
                return
            raise
        delay = self._sink(self, data)
        self._waiting, self._first = delay is None, first
        gen = self.gen
        if delay is None:
            if self.dma.m.strict:
                def check():
                    if gen == self.gen and self._waiting:
                        name = self._sink.__self__.name
                        self.dma.m.violation("dma", f"{self.dma.name}.{self.idx} {name}", f"{self.dma.name} channel "
                                             f"{self.idx} waits for {name}, whose transmit DMA is not enabled")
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
            # follows them (from memory of the STM32 manuals, same INTCLR layout; the N32's
            # manual says of the global bit only that it clears the global flag)
            if self.m.strict:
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
    or compare match that an interrupt or DMA request listens to.  It counts up
    in every mode: the direction, centre-aligned counting and the slave modes
    are ignored.

    From memory of the STM32 manuals: a channel in output mode raises its flag
    when the counter reaches the compare value, whether the channel is enabled
    or not.  The prescaler, and reload and compare values with their preload bit
    set, take effect at the next update; while the timer is stopped they do at
    once, which spares init code its UG."""

    #: compare channels, where not 4
    CHANNELS = {"TIM6": 0, "TIM7": 0, "TIM14": 1, "TIM15": 2, "TIM16": 1, "TIM17": 1}

    CEN, UDIS, URS, OPM, ARPE = 1, 2, 4, 8, 0x80

    def __init__(self, machine, name, base):
        self.ev = None
        self.t0 = 0
        self.overflows = 0
        #: values still in effect until the next update, where they differ from the register
        self.held: Dict[int, int] = {}
        super().__init__(machine, name, base)
        self.register_levels()

    def reset(self):
        super().reset()
        self.regs[0x2C] = 0xFFFF
        if getattr(self, "ev", None):
            self.ev.cancel()
        self.ev = None
        self.held = {}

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
            return {n: up or cc for n in self.irqs} or {self.name: up or cc}
        out = {}
        for n in self.irqs:
            if "_UP" in n:
                out[n] = up
            elif "_CC" in n:
                out[n] = cc
            else:
                out[n] = False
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
            return 1
        cfg = rcc.regs.get(0x04, 0)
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
        return self._active(0x2C, 0xFFFF) & self.COUNT_MASK

    def period(self) -> int:
        return self._tick() * (self._top() + 1)

    def _set_count(self, count: int) -> None:
        """Continue from ``count`` (in a running timer)."""
        self.t0 = self.m.clock.cycles - count * self._tick()
        self._check_top(count)

    def _check_top(self, count: int) -> None:
        if count > self._top():             # past the reload value: on to the end of the counter
            self.held[0x2C] = self.COUNT_MASK

    def _advance(self) -> None:
        """Bring the count and the flags up to now."""
        if not self.regs.get(0x00, 0) & self.CEN:
            return
        elapsed = self.m.clock.cycles - self.t0
        period = self.period()
        if elapsed >= period:
            self.overflows += 1
            ctrl = self.regs[0x00]
            flags = self._matches(self.regs.get(0x24, 0) + 1, self._top()) | (0 if ctrl & self.UDIS else 1)
            self.held.clear()
            if ctrl & self.OPM:
                self.regs[0x00] = ctrl & ~self.CEN
                self.regs[0x24] = 0
                self.regs[0x10] = self.regs.get(0x10, 0) | flags | self._matches(0, 0)
                return
            self.t0 += period
            elapsed -= period
            period = self.period()
            more = elapsed // period
            self.overflows += more
            self.t0 += more * period
            count = elapsed % period // self._tick()
            flags |= self._matches(0, self._top() if more else count)
        else:
            count = elapsed // self._tick()
            flags = self._matches(self.regs.get(0x24, 0) + 1, count)
        self.regs[0x24] = count
        if flags:
            self.regs[0x10] = self.regs.get(0x10, 0) | flags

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
        if self.regs.get(0x00, 0) & self.CEN:
            wrap = self._top() + 1
            on = self.regs.get(0x0C, 0)
            on = (on | on >> 8) & 0x1E
            # a held value may bring a compare channel into range at the next update
            counts = [wrap] if self._listened() or on and self.held else []
            if on:
                now = self.regs.get(0x24, 0)
                for flag, ccr in self._compares():
                    if on & flag and ccr < wrap:
                        # past it: next period, whose length is only known when nothing is held
                        counts.append(ccr if ccr > now else wrap if self.held else wrap + ccr)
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

    def _matches(self, first: int, last: int) -> int:
        """Flags of the compare values the counter passed from ``first`` to ``last``."""
        flags = 0
        if first <= last:
            for flag, ccr in self._compares():
                if first <= ccr <= last:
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
        saved = dict(self.regs), dict(self.held), self.t0, self.overflows
        try:
            self._advance()
            return fn()
        finally:
            regs, held, self.t0, self.overflows = saved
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
                self.held.clear()
                self.regs[0x24] = 0
                self._set_count(0)
                if not ctrl & (self.UDIS | self.URS):
                    self.regs[0x10] = self.regs.get(0x10, 0) | 1
        elif off == 0x24:  # CNT
            self.regs[0x24] = v & self.COUNT_MASK
            if running:
                self.held.pop(0x2C, None)
                self._set_count(self.regs[0x24])
        elif running and self._preloaded(off):
            self.held.setdefault(off, old)
            self.regs[off] = v
        else:
            self.regs[off] = v
            if off == 0x00 and (old ^ v) & self.CEN:
                self.held.clear()
                if v & self.CEN:
                    self._set_count(self.regs.get(0x24, 0))
            elif off == 0x2C and running:
                self.held.pop(0x2C, None)
                self._check_top(self.regs.get(0x24, 0))
        self._schedule()
        if off in (0x0C, 0x14):
            self.update_irq()


class AdcTimer(Timer):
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
        if self._trig_ev[injected] is not None:
            self._trig_ev[injected].cancel()
            self._trig_ev[injected] = None
        delay = self._next_trigger(*src) if src else None
        if delay is not None:
            self._trig_ev[injected] = self.m.clock.after(delay, lambda: self._triggered(injected), self.name + "-trg")

    def _next_trigger(self, timer: str, ch: int) -> Optional[int]:
        """Cycles to the timer's next update (its TRGO in mode "update") or, for
        a compare channel, the next match (from memory), or None."""
        tim = self.m.bus.peripherals[timer]
        tim._catch_up()
        c1, top = tim.regs.get(0x00, 0), tim._top()
        if not c1 & 1 or not top:
            return None
        now = self.m.clock.cycles - tim.t0
        left = tim.period() - now
        if not ch:
            return left if (tim.regs.get(0x04, 0) >> 4) & 7 == 2 else None
        if tim.regs.get(0x18 if ch < 3 else 0x1C, 0) >> (0 if ch & 1 else 8) & 3:  # input capture
            return None
        at = tim._active(0x30 + 4 * ch) & 0xFFFF
        if at <= top and at * tim._tick() > now:
            return at * tim._tick() - now
        # in the next period, by then with the values that wait for the update
        at = tim.regs.get(0x30 + 4 * ch, 0) & 0xFFFF
        if at > tim.regs.get(0x2C, 0xFFFF) & tim.COUNT_MASK or c1 & 8 and at:  # one-pulse mode: no next period
            # a later update may still bring it into range, but only after a write, which arms again
            return None
        return left + at * ((tim.regs.get(0x28, 0) & 0xFFFF) + 1) * tim.core_cycles_per_tick()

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
        vals = [self.sample(ch) for ch in chans]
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
            vals = [self.sample(ch) for ch in chans]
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

    Blank cells read 0xFF.  Writes wrap inside a page like the real part."""

    def __init__(self, address: int = 0x50, size: int = 32768, addr_bytes: int = 2, page: int = 64,
                 path: Optional[str] = None):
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

    def start(self, read: bool) -> bool:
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
        self.dirty = True
        base = self.ptr - self.ptr % self.page
        self.ptr = base + (self.ptr + 1) % self.page
        return True

    def read(self) -> int:
        v = self.mem[self.ptr]
        self.ptr = (self.ptr + 1) % self.size
        return v

    def save(self) -> None:
        if self.path and self.dirty:
            open(self.path, "wb").write(self.mem)
            self.dirty = False


class I2c(Base):
    DMA_REG = 0x10

    def __init__(self, machine, name, base):
        self.devices: Dict[int, I2cDevice] = {}
        self.cur: Optional[I2cDevice] = None
        self.reading = False
        self.default_ack = True
        self.unknown_seen: set = set()
        #: bytes on the wire since the last STOP (the CPU waits for them at STOP)
        self.txn_bytes = 0
        super().__init__(machine, name, base)
        self.register_levels()

    def bit_seconds(self) -> float:
        """SCL period from the clock control register and the APB clock (CTRL2.FREQ)."""
        mhz = self.regs.get(0x04, 0) & 0x3F
        cc = self.regs.get(0x1C, 0)
        ccr = cc & 0xFFF
        if not mhz or not ccr:
            return 10e-6
        k = (25 if cc & 0x4000 else 3) if cc & 0x8000 else 2
        return k * ccr / (mhz * 1e6)

    def level(self):
        s1 = self.regs.get(0x14, 0)
        c2 = self.regs.get(0x04, 0)
        ev = bool(c2 & 0x200 and s1 & 0x1F) or bool(c2 & 0x600 == 0x600 and s1 & 0xC0)
        er = bool(c2 & 0x100 and s1 & 0xDF00)
        evn, ern = f"{self.name}_EV", f"{self.name}_ER"
        return {evn: ev, ern: er}

    def read32(self, off):
        if off == 0x18:
            # reading STS2 after STS1 clears ADDRF
            s1 = self.regs.get(0x14, 0)
            if s1 & 2:
                self.regs[0x14] = s1 & ~2
                if self.reading and self.cur is not None:
                    self._load_rx()
            s2 = self.regs.get(0x18, 0)
            return s2
        if off == 0x10:
            v = self.regs.get(0x10, 0)
            if self.reading and self.cur is not None:
                self._load_rx()
            else:
                self.regs[0x14] = self.regs.get(0x14, 0) & ~0x44   # last byte taken: RXNE/BTF clear
            return v
        if off == 0x14:
            return self.regs.get(0x14, 0)
        return self.regs.get(off, 0)

    def _load_rx(self) -> None:
        self.txn_bytes += 1
        self.regs[0x10] = self.cur.read() & 0xFF
        self.regs[0x14] = self.regs.get(0x14, 0) | 0x40 | 0x04

    def write32(self, off, v):
        if off == 0x00:
            if v & (1 << 15):  # software reset
                self.regs = {0x00: 0}
                self.cur = None
                return
            if not v & 1:
                # switched off (EN = 0): gives up the bus and drops its flags.  That
                # BUSY falls too is assumed: HMJ-2 116 recovers from a silent
                # front end this way and then waits for it
                if self.cur:
                    self.cur.stop()
                self.cur = None
                self.reading = False
                self.txn_bytes = 0
                self.regs[0x14] = self.regs[0x18] = 0
            if v & (1 << 8):  # START
                v &= ~(1 << 8)
                self.regs[0x14] = (self.regs.get(0x14, 0) | 1) & ~0x0400
                self.regs[0x18] = self.regs.get(0x18, 0) | 3
            if v & (1 << 9):  # STOP
                v &= ~(1 << 9)
                if self.cur:
                    self.cur.stop()
                # a byte already shifted in during a read stays readable (RXNE)
                keep = self.regs.get(0x14, 0) & 0x44 if self.reading else 0
                if self.txn_bytes:
                    # the transfer took bus time the model skipped: let the CPU wait
                    n, self.txn_bytes = self.txn_bytes, 0
                    self.m.stall(int((9 * n + 2) * self.bit_seconds() * self.m.clock.hz))
                self.cur = None
                self.reading = False
                self.regs[0x18] = 0
                self.regs[0x14] = (self.regs.get(0x14, 0) & ~0xC6) | keep
            self.regs[0x00] = v
            self.update_irq()
            return
        if off == 0x10:
            s1 = self.regs.get(0x14, 0)
            self.txn_bytes += 1
            if s1 & 1:  # address phase
                addr7 = (v >> 1) & 0x7F
                rd = bool(v & 1)
                dev = self.devices.get(addr7)
                if dev is None and self.default_ack:
                    if addr7 not in self.unknown_seen:
                        self.unknown_seen.add(addr7)
                        log.info("%s: transaction with unmodelled device 0x%02x (pc=0x%08x)", self.name, addr7, self.m.pc)
                    dev = self.devices.setdefault(addr7, RegI2cDevice(addr7))
                s1 &= ~1
                if dev is not None and dev.start(rd):
                    self.cur = dev
                    self.reading = rd
                    s1 |= 2
                    if rd:
                        self.regs[0x18] = 3
                    else:
                        self.regs[0x18] = 7
                        s1 |= 0x80
                else:
                    s1 |= 0x400
                self.regs[0x14] = s1
            else:
                if self.cur is not None and not self.reading:
                    if not self.cur.write(v & 0xFF):
                        self.regs[0x14] = self.regs.get(0x14, 0) | 0x400
                self.regs[0x14] = self.regs.get(0x14, 0) | 0x84
            self.regs[0x10] = v & 0xFF
            self.update_irq()
            return
        if off == 0x14:
            self.regs[0x14] = self.regs.get(0x14, 0) & (v | 0xFF)
            return
        self.regs[off] = v
        if off == 0x04:
            self.update_irq()

    def dma_from_memory(self, ch, data: bytes) -> int:
        for b in data:
            if self.cur is not None:
                self.cur.write(b)
        return 0

    def dma_to_memory(self, ch) -> None:
        if self.cur is not None:
            for _ in range(ch.ndtx):
                ch.push(self.cur.read())


# --------------------------------------------------------------------------- SPI
class SpiDevice:
    def select(self, active: bool) -> None:
        pass

    def xfer(self, b: int) -> int:
        return 0xFF


class Spi(Base):
    """SPI master with 8-bit frames.  With DMA the device sees a whole pass at
    its start; the received bytes reach memory (or DAT) when it ends."""

    #: SPIs on APB2 (the rest are on APB1)
    APB2_SPIS = ("SPI1",)

    pure_reads = (0x08,)
    DMA_REG = 0x0C

    def __init__(self, machine, name, base):
        self.device: Optional[SpiDevice] = None
        self.dma_rx = self.dma_tx = None
        #: when the DMA's last frame ends (N32G45x: BUSY until then), 0 if none is on the line
        self._busy = 0
        super().__init__(machine, name, base)
        self.register_levels()

    def reset(self):
        super().reset()
        self.regs[0x08] = 0x02
        self.dma_rx = self.dma_tx = None
        self._busy = 0

    def frame_cycles(self) -> int:
        """Core cycles per 8-bit frame, from CTRL1.BR and the N32's APB prescaler."""
        rcc = self.m.bus.peripherals.get("RCC")
        div = 2 << ((self.regs.get(0x00, 0) >> 3) & 7)
        if type(rcc) is Rcc:            # the STM32 builds' APBs run undivided
            ppre = (rcc.regs.get(0x04, 0) >> (11 if self.name in self.APB2_SPIS else 8)) & 7
            div *= 1 if ppre < 4 else 2 << (ppre - 4)
        return 8 * div

    def level(self):
        sts = self.regs.get(0x08, 0)
        c2 = self.regs.get(0x04, 0)
        return {self.name: bool((c2 & 0x80 and sts & 2) or (c2 & 0x40 and sts & 1))}

    def read32(self, off):
        if off == 0x0C:
            self.regs[0x08] = self.regs.get(0x08, 0) & ~1
            return self.regs.get(0x0C, 0)
        if off == 0x08:
            return self.regs.get(0x08, 0) | (0x82 if self._busy else 2)
        return self.regs.get(off, 0)

    def write32(self, off, v):
        if off == 0x0C:
            self._received(bytes((self.device.xfer(v & 0xFF) if self.device else 0xFF,)))
            return
        old = self.regs.get(off, 0)
        self.regs[off] = v
        if off == 0x04 and v & ~old & 2 and self.dma_tx is not None:
            self.dma_tx.request()

    def _received(self, data: bytes) -> None:
        """Bytes came in: to the receive DMA channel if one is on, else to DAT."""
        ch = self.dma_rx if self.regs.get(0x04, 0) & 1 else None
        self.regs[0x0C] = data[-1]
        if ch is not None and ch.active() and ch.paddr == self.base + 0x0C:
            self.regs[0x08] = self.regs.get(0x08, 0) | 2
            ch.push_many(data)
        else:
            self.regs[0x08] = self.regs.get(0x08, 0) | 3
        self.update_irq()

    def dma_ahead(self) -> int:
        """See :meth:`Usart.dma_ahead`."""
        return 2 * self.frame_cycles()

    def dma_from_memory(self, ch, data: bytes) -> Optional[int]:
        self.dma_tx = ch
        if not self.regs.get(0x04, 0) & 2:      # TDMAEN off: no requests yet
            return None
        out = bytes(self.device.xfer(b) for b in data) if self.device else b"\xff" * len(data)
        stops, clock = ch.stops, self.m.clock
        delay = self.frame_cycles() * len(data)
        if ch.dma.N32:
            delay += max(0, self._busy - clock.cycles)
            self._busy = until = clock.cycles + delay

        def end():
            if ch.dma.N32 and self._busy == until:
                self._busy = 0
            if ch.stops == stops:
                self._received(out)
        self.m.clock.after(delay, end, self.name + "-dma")
        return delay

    def dma_to_memory(self, ch) -> None:
        self.dma_rx = ch        # filled by what the transmit side clocks in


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

    def timeout_cycles(self) -> int:
        pd = self.regs.get(0x04, 0) & 7
        rl = self.regs.get(0x08, 0xFFF) & 0xFFF
        secs = (4 << pd) * (rl + 1) / 40000.0
        return int(secs * self.m.clock.hz)

    def _kick(self) -> None:
        # cheap: just remember the time; the pending event re-arms itself lazily
        self.last_kick = self.m.clock.cycles
        if self.ev is None:
            self.ev = self.m.clock.after(self.timeout_cycles(), self._expire, "iwdg")

    def _expire(self) -> None:
        self.ev = None
        if self.m.feeding_watchdog():
            # asleep in a loop that reloads the watchdog on every iteration
            self.last_kick = self.m.clock.cycles
        due = self.last_kick + self.timeout_cycles()
        if due > self.m.clock.cycles:
            self.ev = self.m.clock.at(due, self._expire, "iwdg")
            return
        self.fired += 1
        if self.enabled:
            log.warning("IWDG expired (pc=0x%08x) -> reset", self.m.pc)
            self.m.request_reset("IWDG")
        else:
            log.info("IWDG expired (ignored)")

    def read32(self, off):
        if off == 0x0C:
            return 0
        return self.regs.get(off, 0)

    def write32(self, off, v):
        if off == 0x00:
            k = v & 0xFFFF
            if k == 0xCCCC:
                self.started = True
                self._kick()
            elif k == 0xAAAA and self.started:
                self._kick()
            return
        self.regs[off] = v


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

    def __init__(self, machine, name, base):
        self.epoch = _dt.datetime.now().replace(microsecond=0)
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

    def now(self) -> _dt.datetime:
        return self.epoch + _dt.timedelta(seconds=self.m.clock.seconds + self.offset)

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
        if not self.regs.get(self.CTRL, 0) & 0x100 << i:
            return
        due = self._next_match(self.regs.get(off, 0), after)
        if due is None:
            return

        def fire():
            self.regs[self.FLAGS] = self.regs.get(self.FLAGS, 0) | flag
            self.m.bus.get("EXTI").trigger(17)
            self.update_irq()
            self._arm_alarm(i, due)
        # now() counts whole microseconds: one more, so that the calendar shows the alarm's second
        us = (due - self.now()) // _dt.timedelta(microseconds=1) + 1
        self.alarm_evs[i] = self.m.clock.after_us(us, fire, "rtc-alarm")

    def _wkup(self) -> None:
        if self.wkup_ev:
            self.wkup_ev.cancel()
            self.wkup_ev = None
        ctrl = self.regs.get(0x08, 0)
        if ctrl & 0x400:
            sel = ctrl & 7
            n = (self.regs.get(0x14, 0) & 0xFFFF) + 1
            secs = n if sel & 4 else n * (16 >> sel) / 32768.0
            secs = max(secs, 0.001)

            def fire():
                self.regs[0x0C] = self.regs.get(0x0C, 0) | 0x400
                self.m.bus.get("EXTI").trigger(20)
                self.update_irq()
                self._wkup()
            self.wkup_ev = self.m.clock.after(int(secs * self.m.clock.hz), fire, "rtc-wkup")


# --------------------------------------------------------------------------- CRC
class Crc(Base):
    pure_reads = (0x00, 0x10)

    def reset(self):
        super().reset()
        self.crc = 0xFFFFFFFF
        self.crc16 = 0

    def read32(self, off):
        if off == 0x00:
            return self.crc
        if off == 0x10:
            return self.crc16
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
        if off == 0x14:  # CRC16D: one byte at a time (CRC16/MODBUS style)
            ctrl = self.regs.get(0x0C, 0)
            crc = self.crc16
            b = v & 0xFF
            if ctrl & 2:  # little endian input
                crc ^= b
                for _ in range(8):
                    crc = (crc >> 1) ^ 0xA001 if crc & 1 else crc >> 1
            else:
                crc ^= b << 8
                for _ in range(8):
                    crc = ((crc << 1) ^ 0x8005) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
            self.crc16 = crc & 0xFFFF
            return
        if off == 0x10:
            self.crc16 = v & 0xFFFF
            return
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
            return
        if off == 0x0C:  # RFF0: release mailbox
            if v & 0x20 and self.rx:
                self.rx.popleft()
                self._load_rx()
            return
        self.regs[off] = v
        if off in (0x180, 0x190, 0x1A0) and v & 1:
            mb = (off - 0x180) // 0x10
            tmi = v
            ide = bool(tmi & 4)
            ident = (tmi >> 3) if ide else (tmi >> 21)
            dlc = self.regs.get(off + 4, 0) & 0xF
            data = (self.regs.get(off + 8, 0).to_bytes(4, "little") + self.regs.get(off + 12, 0).to_bytes(4, "little"))[:dlc]
            self.regs[off] = v & ~1
            self.regs[0x08] = self.regs.get(0x08, 0) | (3 << (8 * mb)) | (1 << (26 + mb))
            for l in self.tx_listeners:
                l(ident, data, ide)
            self.update_irq()
        elif off == 0x14:
            self.update_irq()

    def inject(self, ident: int, data: bytes, ide: bool = False) -> bool:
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
    def reset(self):
        super().reset()
        self.regs[0x08] = 0x6E4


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
        return self.device.xfer(b & 0xFF) if self.device is not None else 0xFF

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


class Wwdg(Base):
    def reset(self):
        super().reset()
        self.regs.update({0x00: 0x7F, 0x04: 0x7F})


CLASSES = {
    "RCC": Rcc, "FLASH": FlashCtl, "EXTI": Exti, "DMA1": Dma, "DMA2": Dma, "IWDG": Iwdg, "RTC": Rtc,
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


def build(machine, uid: bytes = bytes.fromhex("4d5354454d55303132333435"), flash_kb: int = 512) -> None:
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
