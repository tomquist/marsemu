"""BK7231N peripherals: everything but the radios.

Behavioural models of what the FC41D firmware touches.  Register layouts are
those of Beken's public SDK headers.  Peripherals the firmware only
configures are plain register files.
"""
from __future__ import annotations

import logging
import random
from collections import deque
from typing import Callable, Dict, List, Optional

from ..core.bus import Peripheral
from .machine import Arm9Machine

log = logging.getLogger("fc41d.soc")

CPU_HZ = 120_000_000
XTAL_HZ = 26_000_000

IRQ_UART1, IRQ_UART2, IRQ_GPIO, IRQ_TIMER, IRQ_PWM, IRQ_SARADC, IRQ_GDMA = 0, 1, 7, 8, 9, 11, 15
FIQ_MASK = 0xFFFF0000


class Periph(Peripheral):
    def __init__(self, machine: Arm9Machine, name: str, base: int, size: int = 0x100,
                 reset: Optional[Dict[int, int]] = None):
        super().__init__(machine, name, base)
        self.size = size
        self.reset_values = reset or {}
        self.regs = dict(self.reset_values)

    def after_us(self, us: float, fn: Callable[[], None], name: str = ""):
        clock = self.m.clock
        return clock.at(self.m.now + clock.us_to_cycles(us), fn, name or self.name)


class Icu(Periph):
    """Interrupt controller at 0x802000: bits 0-15 drive the CPU's IRQ, 16-31 its FIQ.

    Lines are levels.  The status register reads the active, enabled lines;
    the clear the handler writes before it serves a device therefore has no
    effect while that device still asserts its line, and pulses
    (:meth:`pulse`) stay until cleared.
    """
    ENABLE, GLOBAL, RAW, STATUS, WAKE = 0x40, 0x44, 0x48, 0x4C, 0x50

    def __init__(self, m):
        super().__init__(m, "ICU", 0x802000)
        self.level = 0
        self.latched = 0

    def reset(self):
        super().reset()
        self.level = self.latched = 0

    def set(self, n: int, on: bool) -> None:
        level = self.level | 1 << n if on else self.level & ~(1 << n)
        if level != self.level:
            self.level = level
            self.update()

    def pulse(self, n: int) -> None:
        self.latched |= 1 << n
        self.update()

    def update(self) -> None:
        act = (self.level | self.latched) & self.r(self.ENABLE)
        g = self.r(self.GLOBAL)
        irq, fiq = bool(act & 0xFFFF) and bool(g & 1), bool(act & FIQ_MASK) and bool(g & 2)
        m = self.m
        rose = (irq and not m.irq_line) or (fiq and not m.fiq_line)
        m.irq_line, m.fiq_line = irq, fiq
        if rose:
            m.attention()
        elif m.sleeping and (self.level | self.latched) & self.r(self.WAKE):
            m.sleeping = False

    def read32(self, off):
        if off == self.RAW:
            return self.level | self.latched
        if off == self.STATUS:
            return (self.level | self.latched) & self.r(self.ENABLE)
        return self.r(off)

    def write32(self, off, v):
        if off in (self.STATUS, self.RAW):
            self.latched &= ~v
        else:
            self.regs[off] = v
        self.update()


class SysCtrl(Periph):
    """System control at 0x800000: chip ID, clocks, power domains, analog SPI, efuse."""
    BLE_WAKE = 0x34
    ANA_SPI_STATE, EFUSE_CTRL, EFUSE_OPTR, SLEEP, RETENTION = 0x40, 0x74, 0x78, 0x104, 0x150
    #: in RETENTION: the last reset came from the watchdog (cleared by writing 1)
    WDT_FLAG = 1 << 16

    def __init__(self, m, efuse: bytes = b""):
        super().__init__(m, "SCTRL", 0x800000, 0x400, reset={0x00: 0x7231C, 0x04: 0x20521024, 0x08: 0x03})
        self.efuse = bytearray(efuse.ljust(32, b"\0"))
        self.on_deep_sleep: Optional[Callable[[], None]] = None
        #: the CPU wants the Bluetooth core awake
        self.on_ble_wake: Callable[[], None] = lambda: None

    def reset(self):
        kept = self.regs.get(self.RETENTION, 0)
        super().reset()
        self.regs[self.RETENTION] = kept & 0xFFFF | (self.WDT_FLAG if self.m.last_reset == "watchdog" else 0)

    def read32(self, off):
        if off == self.ANA_SPI_STATE:           # analog register writes finish at once
            return self.r(off) & ~0x7FF
        return self.r(off)

    def write32(self, off, v):
        if off == self.EFUSE_CTRL and v & 1:
            a = v >> 8 & 0x1F
            if v & 2:
                self.efuse[a] |= v >> 16 & 0xFF
            self.regs[self.EFUSE_OPTR] = 0x100 | self.efuse[a]
            v &= ~1
        elif off in (0x00, 0x04):
            return
        elif off == self.BLE_WAKE and v & ~self.r(off) & 1 << 27:
            self.on_ble_wake()
        elif off == self.RETENTION:
            v = v & 0xFFFF | self.r(off) & ~v & self.WDT_FLAG
        self.regs[off] = v


class Timers(Periph):
    """Timers 0-2 (26 MHz) and 3-5 (32 kHz) at 0x802A00; the PWM channels follow."""

    def __init__(self, m, icu: Icu):
        super().__init__(m, "TIMER", 0x802A00)
        self.icu = icu
        self.start: List[Optional[int]] = [None] * 6
        self.events = [None] * 6
        self.expired = [0] * 6

    def reset(self):
        super().reset()
        for i in range(6):
            self._halt(i)

    @staticmethod
    def _bank(i):
        return 0x40 * (i // 3)

    def _tick_cycles(self, i) -> float:
        div = (self.r(self._bank(i) + 0xC) >> 3 & 7) + 1
        return self.m.clock.hz * div / (XTAL_HZ if i < 3 else 32768)

    def _halt(self, i):
        if self.events[i] is not None:
            self.events[i].cancel()
        self.events[i] = self.start[i] = None

    def _arm(self, i, at=None):
        self._halt(i)
        period = self.r(self._bank(i) + 4 * (i % 3))
        self.start[i] = self.m.now if at is None else at
        self.expired[i] = 0
        if period:
            self._next(i, period)

    def _next(self, i, period):
        self.expired[i] += 1
        when = self.start[i] + int(self.expired[i] * period * self._tick_cycles(i))
        self.events[i] = self.m.clock.at(when, lambda: self._expire(i, period), "timer%d" % i)

    def _expire(self, i, period):
        ctl = self._bank(i) + 0xC
        self.regs[ctl] = self.r(ctl) | 0x80 << i % 3
        self._next(i, period)
        self._irq()

    def _irq(self):
        self.icu.set(IRQ_TIMER, bool((self.r(0x0C) | self.r(0x4C)) & 0x380))

    def count(self, i) -> int:
        if self.start[i] is None:
            return 0
        n = int((self.m.now - self.start[i]) / self._tick_cycles(i))
        return n % (self.r(self._bank(i) + 4 * (i % 3)) or 1 << 32)

    def read32(self, off):
        if off in (0x14, 0x54):
            bank = off & 0x40
            return self.count((self.r(bank + 0x10) >> 2 & 3) % 3 + (3 if bank else 0))
        if off in (0x10, 0x50):
            return self.r(off) & ~1
        return self.r(off)

    def write32(self, off, v):
        if off in (0x0C, 0x4C):
            old = self.r(off)
            self.regs[off] = (v & ~0x380) | (old & 0x380 & ~v)
            for k in range(3):
                i = k + (3 if off & 0x40 else 0)
                if not v >> k & 1:
                    self._halt(i)
                elif not old >> k & 1 or (v ^ old) & 0x38:
                    self._arm(i)
            self._irq()
            return
        old, self.regs[off] = self.r(off), v
        for i in range(6):
            if off == self._bank(i) + 4 * (i % 3) and self.start[i] is not None and v != old:
                self._arm(i)


class Uart(Periph):
    """UART at 0x802100 / 0x802200 with 128-byte FIFOs."""
    CONFIG, FIFO_CFG, FIFO_STATUS, PORT, INT_EN, INT_ST = 0, 4, 8, 0xC, 0x10, 0x14
    FIFO = 128
    STOP_BITS = (32, 64, 128, 256)

    def __init__(self, m, name, base, icu: Icu, irq: int):
        super().__init__(m, name, base)
        self.icu, self.irq_no = icu, irq
        self.tx: deque = deque()
        self.rx: deque = deque()
        self.wire: deque = deque()          # bytes on their way to us
        self.on_tx: Optional[Callable[[bytes], None]] = None
        self.tx_event = self.rx_event = self.stop_event = None
        self.overflows = 0
        self.rx_total = self.tx_total = 0

    def reset(self):
        super().reset()
        self.tx.clear()
        self.rx.clear()
        for ev in (self.tx_event, self.stop_event):
            if ev is not None:
                ev.cancel()
        self.tx_event = self.stop_event = None

    @property
    def baud(self) -> float:
        return XTAL_HZ / ((self.r(self.CONFIG) >> 8 & 0x1FFF) + 1)

    def byte_cycles(self) -> int:
        cfg = self.r(self.CONFIG)
        bits = 2 + 5 + (cfg >> 3 & 3) + (cfg >> 5 & 1) + (cfg >> 7 & 1)
        return max(1, int(bits * self.m.clock.hz / self.baud))

    # -- interrupts
    def _status(self) -> int:
        st = self.r(self.INT_ST)
        cfg = self.r(self.FIFO_CFG)
        if len(self.tx) < (cfg & 0xFF):
            st |= 1
        if len(self.rx) >= max(1, cfg >> 8 & 0xFF):
            st |= 2
        return st

    def _irq(self):
        self.icu.set(self.irq_no, bool(self._status() & self.r(self.INT_EN)))

    # -- transmit
    def _send_next(self):
        self.tx_event = self.m.clock.at(self.m.now + self.byte_cycles(), self._sent, self.name + "-tx")

    def _sent(self):
        self.tx_event = None
        b = self.tx.popleft()
        self.tx_total += 1
        if self.on_tx is not None:
            self.on_tx(bytes((b,)))
        if self.tx:
            self._send_next()
        else:
            self.regs[self.INT_ST] = self.r(self.INT_ST) | 0x20
        self._irq()

    # -- receive
    def inject(self, data: bytes) -> None:
        """Bytes arrive on RXD, at line speed."""
        self.wire.extend(data)
        if self.wire and self.rx_event is None:
            self.rx_event = self.m.clock.at(self.m.now + self.byte_cycles(), self._arrive, self.name + "-rx")

    def _arrive(self):
        self.rx_event = None
        b = self.wire.popleft()
        self.receive(b)
        if self.wire:
            self.rx_event = self.m.clock.at(self.m.clock.cycles + self.byte_cycles(), self._arrive, self.name + "-rx")

    def receive(self, b: int) -> None:
        """One byte has been received now."""
        if self.r(self.CONFIG) & 2:
            self.rx_total += 1
            if len(self.rx) >= self.FIFO:
                self.overflows += 1
                self.regs[self.INT_ST] = self.r(self.INT_ST) | 4
            else:
                self.rx.append(b)
            if self.stop_event is not None:
                self.stop_event.cancel()
            bits = self.STOP_BITS[self.r(self.FIFO_CFG) >> 16 & 3]
            self.stop_event = self.m.clock.at(self.m.now + int(bits * self.m.clock.hz / self.baud), self._stopped,
                                              self.name + "-stop")
        self._irq()

    def _stopped(self):
        self.stop_event = None
        self.regs[self.INT_ST] = self.r(self.INT_ST) | 0x40
        self._irq()

    # -- registers
    def read32(self, off):
        if off == self.FIFO_STATUS:
            t, r = len(self.tx), len(self.rx)
            if t >= self.FIFO:
                self.m.poll()
            return (min(t, 255) | min(r, 255) << 8 | (t >= self.FIFO) << 16 | (not t) << 17 | (r >= self.FIFO) << 18
                    | (not r) << 19 | (t < self.FIFO) << 20 | bool(r) << 21)
        if off == self.PORT:
            v = self.rx.popleft() if self.rx else 0
            self._irq()
            return v << 8
        if off == self.INT_ST:
            return self._status()
        return self.r(off)

    def write32(self, off, v):
        if off == self.PORT:
            if self.r(self.CONFIG) & 1 and len(self.tx) < self.FIFO:
                self.tx.append(v & 0xFF)
                if self.tx_event is None:
                    self._send_next()
        elif off == self.INT_ST:
            self.regs[off] = self.r(off) & ~v
        else:
            self.regs[off] = v
        self._irq()


class Watchdog(Periph):
    """0x802900: reloaded by the key sequence 0x5A, 0xA5; the period counts milliseconds."""

    def __init__(self, m):
        super().__init__(m, "WDT", 0x802900)
        self.event = None

    def reset(self):
        super().reset()
        self._cancel()

    def _cancel(self):
        if self.event is not None:
            self.event.cancel()
        self.event = None

    def write32(self, off, v):
        if off == 0 and v >> 16 & 0xFF == 0xA5 and self.r(0) >> 16 & 0xFF == 0x5A:
            self._cancel()
            if v & 0xFFFF:
                self.event = self.after_us((v & 0xFFFF) * 1000, lambda: self.m.request_reset("watchdog"))
        self.regs[off] = v


class Gpio(Periph):
    """0x802800: one configuration word per pin (bit 0 input level, bit 1 output level)."""

    def __init__(self, m):
        super().__init__(m, "GPIO", 0x802800)
        self.inputs: Dict[int, int] = {}

    def read32(self, off):
        v = self.r(off)
        pin = off // 4
        if off < 0xC0:
            level = self.inputs.get(pin)
            if level is None:
                # nothing drives the pin: its pull-up, or what it drives itself
                level = (v >> 1 & 1) if not v & 8 else (v >> 5 & 1 and v >> 4 & 1)
            v = (v & ~1) | (level & 1)
        return v


CALIB_TRIG = 1 << 8


class SarAdc(Periph):
    """0x802C00: 10/12-bit samples; one source function per channel."""

    def __init__(self, m, icu: Icu):
        super().__init__(m, "SARADC", 0x802C00)
        self.icu = icu
        #: channel -> raw sample. 0: supply voltage, 7: die temperature
        self.channels: Dict[int, int] = {}
        self.default = 2048
        self.event = None
        self.fifo: deque = deque()

    def reset(self):
        super().reset()
        if self.event is not None:
            self.event.cancel()
        self.event = None

    def _convert(self):
        self.event = self.after_us(20, self._done)

    def _done(self):
        self.event = None
        if self.r(0) & 3:
            if len(self.fifo) < 32:
                self.fifo.append(self.channels.get(self.r(0) >> 3 & 0xF, self.default))
            self.icu.set(IRQ_SARADC, True)
            if self.r(0) & 3 == 3:              # continuous
                self._convert()

    def read32(self, off):
        if off == 0:
            return self.r(0) & ~(7 << 29) | (self.event is not None) << 29 | (not self.fifo) << 30 | (
                len(self.fifo) >= 32) << 31
        if off in (4, 0x10):
            return self.fifo.popleft() if self.fifo else self.channels.get(self.r(0) >> 3 & 0xF, self.default)
        return self.r(off)

    def write32(self, off, v):
        if off == 0 and v & 0x100:              # interrupt clear
            v &= ~0x100
            self.icu.set(IRQ_SARADC, False)
        if off == 8:                            # a calibration is over at once
            v &= ~CALIB_TRIG
        self.regs[off] = v
        if off == 0:
            if v & 3 and v & 4:
                if self.event is None:
                    self._convert()
            else:
                self.fifo.clear()
                if self.event is not None:
                    self.event.cancel()
                    self.event = None


class Trng(Periph):
    """The random number generator at 0x802480 (seeded: runs are reproducible)."""

    def __init__(self, m, seed: int = 0x7231):
        super().__init__(m, "TRNG", 0x802480, 0x80)
        self.rng = random.Random(seed)

    def read32(self, off):
        return self.rng.getrandbits(32) if off == 4 else self.r(off)


class Gdma(Periph):
    """General DMA at 0x809000: six channels, transfers complete at once."""

    def __init__(self, m, icu: Icu):
        super().__init__(m, "GDMA", 0x809000)
        self.icu = icu

    def write32(self, off, v):
        if off == 0xE0:                         # interrupt status, write 1 to clear
            self.regs[off] = self.r(off) & ~v
            self.icu.set(IRQ_GDMA, bool(self.r(off)))
            return
        self.regs[off] = v
        if off < 0xC0 and not off & 0x1F and v & 1:
            self._transfer(off // 0x20)

    def _transfer(self, ch):
        b = ch * 0x20
        conf = self.r(b)
        dst, src, n = self.r(b + 4), self.r(b + 8), (conf >> 16) + 1
        if self.r(b + 0x1C) & 0xFF:
            log.warning("GDMA channel %d: peripheral request %02x is not modelled", ch, self.r(b + 0x1C) & 0xFF)
        try:
            if conf & 0x300 == 0x300:
                self.m.write(dst, self.m.read(src, n))
            else:
                log.warning("GDMA channel %d: configuration %08x is not modelled", ch, conf)
        except Exception as e:  # noqa: BLE001 - an address error must not kill the module
            log.warning("GDMA channel %d: %08x -> %08x (%d): %s", ch, src, dst, n, e)
        self.regs[b] = conf & ~1
        self.regs[0xE0] = self.r(0xE0) | (1 << ch if conf & 2 else 0) | (0x100 << ch if conf & 4 else 0)
        self.icu.set(IRQ_GDMA, bool(self.r(0xE0)))


class FlashController(Periph):
    """The SPI flash behind the controller at 0x803000.

    Data moves through an eight-word FIFO in 32-byte pages.  The CPU's
    instruction fetches see the same flash without the two CRC bytes that
    follow every 32 (:meth:`Bk7231n.load_app` fills that view).
    """
    OP, WR, RD, ID, SR, CONF = 0x00, 0x04, 0x08, 0x10, 0x14, 0x1C
    WREN, WRDI, RDSR, WRSR, READ, RDSR2, WRSR2, PP, SE, BE1, BE2, CE = 1, 2, 3, 4, 5, 6, 7, 12, 13, 14, 15, 16
    RDID = 20

    def __init__(self, m, flash_id: int = 0xC84015):
        super().__init__(m, "FLASH", 0x803000)
        self.flash_id = flash_id
        self.sr = 0
        self.fifo: deque = deque()
        self.out: List[int] = []
        self.busy_until = 0
        self.changed: Optional[Callable[[int, int], None]] = None
        self.writes = self.erases = 0

    def reset(self):
        super().reset()
        self.fifo.clear()
        self.out.clear()
        self.busy_until = 0

    def read32(self, off):
        if off == self.OP:
            busy = self.m.now < self.busy_until
            if busy:
                self.m.poll()
            return (self.r(off) & 0x7FFFFFFF) | busy << 31
        if off == self.RD:
            return self.fifo.popleft() if self.fifo else 0xFFFFFFFF
        if off == self.ID:
            return self.flash_id
        return self.r(off)

    def write32(self, off, v):
        if off == self.WR:
            self.out.append(v)
            del self.out[:-8]
            return
        self.regs[off] = v
        if off == self.OP and v >> 29 & 1:
            self._command(v >> 24 & 0x1F, v & 0xFFFFFF)
            self.regs[off] = v & ~(1 << 29)

    def _command(self, op, addr):
        flash, size = self.m.flash, self.m.flash_size
        us = 1.0
        if op == self.READ:
            a = addr & ~31
            data = flash[a:a + 32] if a + 32 <= size else b"\xff" * 32
            self.fifo = deque(int.from_bytes(data[i:i + 4], "little") for i in range(0, 32, 4))
            us = 2.0
        elif op == self.PP:
            a = addr & ~31
            data = b"".join(w.to_bytes(4, "little") for w in self.out).ljust(32, b"\xff")
            self.out.clear()
            if a + 32 <= size:
                flash[a:a + 32] = bytes(x & y for x, y in zip(flash[a:a + 32], data))
                self.writes += 1
                self._changed(a, 32)
            us = 60.0
        elif op in (self.SE, self.BE1, self.BE2):
            n = {self.SE: 0x1000, self.BE1: 0x8000, self.BE2: 0x10000}[op]
            a = addr & ~(n - 1)
            if a + n <= size:
                flash[a:a + n] = b"\xff" * n
                self.erases += 1
                self._changed(a, n)
            us = {self.SE: 45_000.0, self.BE1: 120_000.0, self.BE2: 150_000.0}[op]
        elif op in (self.RDSR, self.RDSR2):
            v = self.sr >> 8 if op == self.RDSR2 else self.sr & 0xFF
            self.regs[self.SR] = (self.r(self.SR) & ~0xFF) | v
        elif op in (self.WRSR, self.WRSR2):
            self.sr = self.r(self.CONF) >> 10 & 0xFFFF
            us = 1000.0
        self.busy_until = self.m.now + self.m.clock.us_to_cycles(us)
        self.m.clock.at(self.busy_until, lambda: None, "flash")

    def _changed(self, a, n):
        if self.changed is not None:
            self.changed(a, n)
