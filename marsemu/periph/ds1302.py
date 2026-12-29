"""DS1302 trickle-charge timekeeping chip, the battery-backed clock on the
B2500's board (hardware v2: HMA and HMJ; the test points of an HMA board are
labelled CE_1302, SCLK_1302 and DATA_1302).

Three wires, least significant bit first.  A transfer lasts while CE is high::

    command (1 A A A A A R, bit 6 set: RAM), then 8 data bits, or 8 per register in a burst (address 31)

The chip takes a bit on a rising edge of SCLK and puts one out on a falling
edge.  Registers (BCD): seconds with the clock halt bit, minutes, hours, date,
month, day of the week, year; then control (write protection) and the trickle
charger, and 31 bytes of RAM.  From the public datasheet's description.

The datasheet asks for SCLK low when CE rises.  The B2500's firmware breaks
that after every read, as it leaves SCLK high.  What the chip makes of it is not
specified; :attr:`Ds1302.gated` chooses: True (assumed) counts CE's edge as
one of SCLK, which makes the firmware's reads work; False loses the first bit, and
with it every command after a read.  Either way the write that is to lift the
write protection fails after a read.

Not modelled: the accuracy of the crystal, how long the backup supply lasts, and
the timing limits (the firmware is far slower).
"""
from __future__ import annotations

import datetime as _dt
import json
import logging
import os
from typing import List, Optional

log = logging.getLogger(__name__)

SECONDS, MINUTES, HOURS, DATE, MONTH, DAY, YEAR, CONTROL, TRICKLE = range(9)
#: bits that exist in each register
MASKS = (0xFF, 0x7F, 0xBF, 0x3F, 0x1F, 0x07, 0xFF, 0x80, 0xFF)


def _bcd(n: int) -> int:
    return n // 10 << 4 | n % 10


def _num(b: int) -> int:
    return (b >> 4) * 10 + (b & 0xF)


class Ds1302:
    """The chip on three pins of a GPIO port (see :meth:`attach`)."""

    def __init__(self, machine, path: Optional[str] = None):
        self.machine = machine
        #: file that keeps the registers and the RAM between runs (see :meth:`save`)
        self.path = path
        #: a rising CE with SCLK high counts as an edge of SCLK (see the module's text)
        self.gated = True
        #: a chip that has never been set: clock halted, no write protection
        self.regs: List[int] = [0x80, 0, 0, 1, 1, 1, 0, 0, 0x5C]
        self.ram = bytearray(31)
        self._t = machine.clock.seconds              # when the registers were right
        self._ce = self._clk = 0
        self._bits: List[int] = []
        self._out: Optional[List[int]] = None        # what a read puts out, bit by bit
        self._level = 0
        self._gpio = None
        if path:
            self._load()

    # -- clock
    @property
    def running(self) -> bool:
        return not self.regs[SECONDS] & 0x80

    def now(self) -> Optional[_dt.datetime]:
        """The chip's date and time, None if its registers hold none."""
        self._advance()
        return self._parse()

    def set(self, when: _dt.datetime) -> None:
        """Set the clock and let it run."""
        self.regs[:7] = [_bcd(when.second), _bcd(when.minute), _bcd(when.hour), _bcd(when.day), _bcd(when.month),
                         when.isoweekday(), _bcd(when.year % 100)]
        self._t = self.machine.clock.seconds

    def _parse(self) -> Optional[_dt.datetime]:
        r = self.regs
        h = r[HOURS]
        hour = _num(h & 0x1F) % 12 + (12 if h & 0x20 else 0) if h & 0x80 else _num(h & 0x3F)
        try:
            return _dt.datetime(2000 + _num(r[YEAR]), _num(r[MONTH]), _num(r[DATE]), hour, _num(r[MINUTES]),
                                _num(r[SECONDS] & 0x7F))
        except ValueError:
            return None

    def _advance(self) -> None:
        """Bring the registers up to the present."""
        t = self.machine.clock.seconds
        n = int(t - self._t + 1e-9)
        if not self.running:
            self._t = t
            return
        if n <= 0:
            return
        self._t += n
        was = self._parse()
        if was is None:                              # not a date: what the chip counts then is not specified
            return
        new = was + _dt.timedelta(seconds=n)
        twelve = self.regs[HOURS] & 0x80
        day = (self.regs[DAY] - 1 + (new.date() - was.date()).days) % 7 + 1
        self.regs[:7] = [_bcd(new.second), _bcd(new.minute), _bcd(new.hour), _bcd(new.day), _bcd(new.month), day,
                         _bcd(new.year % 100)]
        if twelve:
            self.regs[HOURS] = 0x80 | (0x20 if new.hour >= 12 else 0) | _bcd(new.hour % 12 or 12)

    # -- pins
    def attach(self, gpio, ce: int, clk: int, io: int) -> None:
        """Connect the chip; it holds the three lines low while nobody drives them (its own pull-downs)."""
        self._gpio, self._io, self._pins = gpio, io, (ce, clk, io)
        gpio.drive_watchers += [(ce, self._on_ce), (clk, self._on_clk), (io, lambda level: self._drive())]
        self._drive()

    def _drive(self) -> None:
        """What the MCU reads on the lines that it does not drive: the chip's level on the data line, low on the others."""
        for pin in self._pins:
            if self._gpio.driven(pin) is not None:
                self._gpio.inputs.pop(pin, None)
            else:
                self._gpio.inputs[pin] = self._level if pin == self._io else 0

    def _on_ce(self, level: Optional[int]) -> None:
        level = level or 0
        if level == self._ce:
            return
        self._ce = level
        self._bits, self._out, self._level = [], None, 0
        self._drive()
        if level and self._clk:
            self.machine.violation("clock chip", "SCLK", "DS1302: CE raised while SCLK is high: what the chip makes of "
                                   "the first bit is not specified", note=True)
            if self.gated:
                self._rise()

    def _on_clk(self, level: Optional[int]) -> None:
        level = level or 0
        if level == self._clk:
            return
        self._clk = level
        self._drive()
        if self._ce:
            self._rise() if level else self._fall()

    def _rise(self) -> None:
        if self._out is not None:
            return
        self._bits.append(self._gpio.driven(self._io) or 0)
        n = len(self._bits)
        if n % 8:
            return
        cmd = self._byte(0)
        if n == 8:
            if cmd & 0x81 == 0x81:
                self._out = [b >> i & 1 for b in self._read(cmd) for i in range(8)]
        elif cmd & 0x80:
            self._write(cmd, n // 8 - 2, self._byte(n - 8))

    def _fall(self) -> None:
        if self._out:
            self._level = self._out.pop(0)
            self._out.append(self._level)            # more clocks read the same again
            self._drive()

    def _byte(self, at: int) -> int:
        return sum(b << i for i, b in enumerate(self._bits[at:at + 8]))

    # -- registers
    def _read(self, cmd: int) -> bytes:
        self._advance()
        a = cmd >> 1 & 31
        if cmd & 0x40:
            return bytes(self.ram) if a == 31 else bytes([self.ram[a]])
        return bytes(self.regs[:8]) if a == 31 else bytes([self.regs[a] if a < len(self.regs) else 0])

    def _write(self, cmd: int, n: int, value: int) -> None:
        """Byte ``n`` of a write."""
        a, ram = cmd >> 1 & 31, cmd & 0x40
        if a == 31:
            a = n
            if not ram and n == 0:
                self._burst = []
        elif n:
            return
        if self.regs[CONTROL] & 0x80 and (ram or a != CONTROL or cmd >> 1 & 31 == 31):
            return
        if ram:
            if a < 31:
                self.ram[a] = value
            return
        if cmd >> 1 & 31 == 31:                      # the clock burst counts only as a whole
            self._burst.append(value)
            if len(self._burst) == 8:
                for reg, v in enumerate(self._burst):
                    self._put(reg, v)
            return
        if a < len(self.regs):
            self._put(a, value)

    def _put(self, reg: int, value: int) -> None:
        self._advance()
        self.regs[reg] = value & MASKS[reg]
        if reg == SECONDS:
            self._t = self.machine.clock.seconds     # the divider starts over

    # -- the backup supply
    def _load(self) -> None:
        try:
            with open(self.path) as f:
                saved = json.load(f)
            regs, ram = bytes.fromhex(saved["regs"]), bytes.fromhex(saved["ram"])
            if len(regs) != len(self.regs) or len(ram) != len(self.ram):
                raise ValueError("wrong size")
            self.regs[:], self.ram[:] = [v & m for v, m in zip(regs, MASKS)], ram
        except FileNotFoundError:
            pass
        except (OSError, ValueError, KeyError, TypeError) as e:
            log.warning("ignoring %s: %s", self.path, e)

    def save(self) -> None:
        """Write registers and RAM to :attr:`path`.  The next run goes on from there, as if no time had passed."""
        if self.path:
            self._advance()
            tmp = self.path + ".tmp"
            with open(tmp, "w") as f:
                json.dump({"regs": bytes(self.regs).hex(), "ram": self.ram.hex()}, f)
            os.replace(tmp, self.path)


__all__ = ["Ds1302"]
