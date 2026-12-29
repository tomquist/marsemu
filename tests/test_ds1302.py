"""The DS1302 clock chip on three pins of a port."""
import datetime as dt
import types

import pytest

from marsemu.periph.ds1302 import CONTROL, HOURS, SECONDS, Ds1302

CE, CLK, IO = 3, 5, 4


class Port:
    """As much of a GPIO port as the chip needs."""

    def __init__(self):
        self.inputs, self.drive_watchers, self.levels = {}, [], {}

    def driven(self, pin):
        return self.levels.get(pin)

    def drive(self, pin, level):
        if self.levels.get(pin) != level:
            self.levels[pin] = level
            for p, fn in self.drive_watchers:
                if p == pin:
                    fn(level)

    def read(self, pin):
        return self.inputs[pin] if pin in self.inputs else self.levels.get(pin, 1)     # as the real one: inputs first


class Bus:
    def __init__(self, **kw):
        self.found = []
        self.clock = types.SimpleNamespace(seconds=0.0)
        self.port = Port()
        self.chip = Ds1302(self, **kw)
        self.chip.attach(self.port, CE, CLK, IO)

    def violation(self, kind, key, text, note=False):
        self.found.append((key, note))

    def _send(self, *data):
        for b in data:
            for i in range(8):
                self.port.drive(IO, b >> i & 1)
                self.port.drive(CLK, 1)
                self.port.drive(CLK, 0)

    def write(self, cmd, *data):
        self.port.drive(CE, 1)
        self._send(cmd, *data)
        self.port.drive(CE, 0)

    def read(self, cmd, n=1, leave_high=False):
        self.port.drive(CE, 1)
        self._send(cmd)
        self.port.drive(IO, None)
        out = []
        for _ in range(n):
            v = 0
            for i in range(8):
                v |= self.port.read(IO) << i
                self.port.drive(CLK, 1)
                self.port.drive(CLK, 0)
            out.append(v)
        self.port.drive(CE, 0)
        if leave_high:                                # as the B2500's firmware ends a read
            self.port.drive(CLK, 1)
            self.port.drive(IO, 1)
        return out if n > 1 else out[0]


def test_a_new_chip_stands_still_until_its_seconds_are_written():
    b = Bus()
    assert b.read(0x81) == 0x80
    b.clock.seconds = 100
    assert b.read(0x81) == 0x80 and not b.chip.running
    for cmd, v in ((0x8E, 0), (0x82, 0x59), (0x84, 0x23), (0x86, 0x28), (0x88, 0x02), (0x8A, 7), (0x8C, 0x24), (0x80, 0x58)):
        b.write(cmd, v)
    b.clock.seconds += 1.9
    assert b.read(0x81) == 0x59
    b.clock.seconds += 0.2
    assert [b.read(c) for c in (0x81, 0x83, 0x85, 0x87, 0x89, 0x8B, 0x8D)] == [0, 0, 0, 0x29, 2, 1, 0x24], "a leap year"
    b.clock.seconds += 86400
    assert b.chip.now() == dt.datetime(2024, 3, 1) and not b.found


def test_write_protection_covers_all_but_itself():
    b = Bus()
    b.write(0x8E, 0x80)
    b.write(0x80, 0x10)
    b.write(0xC0, 0x55)
    assert b.read(0x81) == 0x80 and b.read(0xC1) == 0
    b.write(0x8E, 0)
    b.write(0x80, 0x10)
    b.write(0xC0, 0x55)
    assert b.read(0x81) == 0x10 and b.read(0xC1) == 0x55


def test_bursts():
    b = Bus()
    b.write(0xBE, 0x10, 0x20, 0x11, 0x05, 0x06, 0x04, 0x25)          # not all 8: not taken over
    assert not b.chip.running
    b.write(0xBE, 0x10, 0x20, 0x11, 0x05, 0x06, 0x04, 0x25, 0x80)
    assert b.read(0xBF, 8) == [0x10, 0x20, 0x11, 0x05, 0x06, 0x04, 0x25, 0x80]
    b.write(0x8E, 0)
    b.write(0xFE, *range(31))
    assert b.read(0xFF, 31) == list(range(31))


def test_a_transfer_that_ce_cuts_short_does_nothing():
    b = Bus()
    b.port.drive(CE, 1)
    b._send(0x80)
    for _ in range(7):
        b.port.drive(CLK, 1), b.port.drive(CLK, 0)
    b.port.drive(CE, None)                                           # a reset of the MCU releases the pins
    assert b.chip.regs[SECONDS] == 0x80
    b.port.drive(IO, None)
    b.port.drive(CLK, 1)
    b.port.drive(CLK, None)
    assert [b.port.read(pin) for pin in (CE, CLK, IO)] == [0, 0, 0], "its pull-downs"
    b.port.drive(CE, 1)
    assert b.port.read(CE) == 1


def test_a_command_of_the_other_kind_is_ignored():
    b = Bus()
    b.write(0x00, 0x12)                                              # bit 7 clear
    assert b.read(0x01) == 0 and b.chip.regs[SECONDS] == 0x80


@pytest.mark.parametrize("gated", [True, False])
def test_sclk_left_high_before_the_next_command(gated):
    b = Bus()
    b.chip.gated = gated
    b.chip.set(dt.datetime(2025, 6, 7, 8, 9, 10))
    b.chip.regs[CONTROL] = 0x80
    assert b.read(0x81, leave_high=True) == 0x10
    assert b.read(0x83, leave_high=True) == (0x09 if gated else 0)
    assert b.found == [("SCLK", True)]
    b.write(0x8E, 0)
    assert b.chip.regs[CONTROL] == 0x80, "the first bit is 1 or missing"
    b.write(0x8E, 0)
    assert b.chip.regs[CONTROL] == 0


def test_twelve_hour_mode():
    b = Bus()
    b.chip.set(dt.datetime(2025, 1, 1, 0, 0, 0))
    b.chip.regs[HOURS] = 0x80 | 0x11                                 # 11 AM
    b.clock.seconds = 3600
    assert b.read(0x85) == 0x80 | 0x20 | 0x12
    b.clock.seconds += 12 * 3600
    assert b.read(0x85) == 0x80 | 0x12 and b.chip.now() == dt.datetime(2025, 1, 2)


def test_it_is_kept_between_runs(tmp_path):
    path = str(tmp_path / "ds1302.json")
    b = Bus(path=path)
    b.chip.set(dt.datetime(2025, 6, 7, 8, 9, 10))
    b.write(0xC0, 0x55)
    b.clock.seconds = 5
    b.chip.save()
    again = Bus(path=path)
    assert again.chip.now() == dt.datetime(2025, 6, 7, 8, 9, 15) and again.read(0xC1) == 0x55
    (tmp_path / "ds1302.json").write_text("{}")
    assert not Bus(path=path).chip.running
