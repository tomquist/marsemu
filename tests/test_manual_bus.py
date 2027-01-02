"""I2C and SPI of the N32G45x behave as its reference manual says; no firmware needed."""
import struct

import pytest

from marsemu.core.machine import Machine
from marsemu.core.strict import APB1EN, APB2EN, enable
from marsemu.periph import n32g45x, stm32

RAM, SPIN = 0x20001000, b"\xfe\xe7"
CTRL1, CTRL2, DAT, STS1, STS2, CLKCTRL, TMRISE = 0x00, 0x04, 0x10, 0x14, 0x18, 0x1C, 0x20
EN, START, STOP, ACK, POS = 1, 0x100, 0x200, 0x400, 0x800
BIT = 1440                                      # 100 kHz at 144 MHz


class Slave(n32g45x.I2cDevice):
    """Sends 0x13, 0x14, ...; acknowledges the first ``acks`` bytes."""

    def __init__(self, acks=99):
        self.got, self.sent, self.acks, self.log = [], 0, acks, []

    def start(self, read):
        self.log.append("r" if read else "w")
        return True

    def write(self, b):
        self.got.append(b)
        return len(self.got) <= self.acks

    def read(self):
        self.sent += 1
        return 0x12 + self.sent

    def stop(self):
        self.log.append("stop")


def machine(strict=False, code=SPIN):
    m = Machine(flash_size=0x20000, sram_size=144 * 1024)
    n32g45x.build(m)
    m.load_flash(struct.pack("<16I", 0x20010000, 0x08000101, *[0x08000201] * 14).ljust(0x100, b"\xff")
                 + code.ljust(0x100, b"\xff") + SPIN)
    if strict:
        enable(m)
        m.pins = None                # wired without a set-up: the pins have tests of their own (test_pins.py)
        rcc = m.bus.get("RCC")
        rcc.write32(APB1EN, 0xFFFFFFFF)
        rcc.write32(APB2EN, 0xFFFFFFFF)
        rcc.write32(0x14, 0xFFFFFFFF)
    m.reset()
    return m


class Bus:
    """An I2C1 whose registers are accessed as by a running CPU: things take their time."""

    def __init__(self, monkeypatch, strict=False, slave=None, setup=True):
        self.m = machine(strict)
        self.i2c = self.m.bus.get("I2C1")
        if strict:
            for reg, v in ((APB1EN, 1 << 21), (0x14, 1)):
                self.m.bus.get("RCC").regs[reg] = v
        self.slave = self.i2c.devices[0x50] = slave or Slave()
        monkeypatch.setattr(self.m, "running", True)
        monkeypatch.setattr(self.i2c, "_wait_polled", lambda off: None, raising=False)
        if setup:
            self.m.bus.get("RCC").regs[0x04] = 5 << 8               # APB1 = 36 MHz
            self.w(CTRL2, 36)
            self.w(CLKCTRL, 180)                                    # 100 kHz
            self.w(CTRL1, EN)
            self.w(CTRL1, EN | ACK)

    def w(self, off, v):
        self.i2c.write32(off, v)

    def r(self, off):
        return self.i2c.read32(off)

    def bits(self, n):
        """Let ``n`` SCL periods go by."""
        clock = self.m.clock
        end = clock.cycles + int(n * BIT)
        while (t := clock.next_deadline()) is not None and t <= end:
            clock.cycles = max(t, clock.cycles)
            clock.run_due()
        clock.cycles = end

    def address(self, read, c1=EN | ACK):
        self.w(CTRL1, c1 | START)
        self.bits(1)
        assert self.r(STS1) & 1
        self.w(DAT, 0xA0 | read)
        self.bits(9)

    def clear(self):
        s1 = self.r(STS1)
        self.r(STS2)
        return s1

    def violations(self):
        return [v["text"] for v in self.m.violations() if not v["note"]]


# ------------------------------------------------------------------ I2C: time and flags
def test_i2c_flags_come_when_the_bus_is_done(monkeypatch):
    b = Bus(monkeypatch)
    b.w(CTRL1, EN | ACK | START)
    b.bits(0.9)
    assert b.r(STS1) == 0 and b.r(CTRL1) & START
    b.bits(0.1)
    assert b.r(STS1) == 1 and b.r(STS2) == 3 and not b.r(CTRL1) & START
    b.w(DAT, 0xA0)
    b.bits(8.9)
    assert b.r(STS1) == 0
    b.bits(0.1)
    assert b.clear() == 0x82
    b.w(DAT, 1)
    assert b.r(STS1) == 0x80                        # it went on to the shift register
    b.w(DAT, 2)
    assert b.r(STS1) == 0 and b.slave.got == []
    b.bits(9)
    assert b.r(STS1) == 0x80 and b.slave.got == [1]
    b.bits(9)
    assert b.r(STS1) == 0x84 and b.slave.got == [1, 2]
    b.w(CTRL1, EN | ACK | STOP)
    b.bits(1)
    assert b.r(STS1) == 0 and b.r(STS2) == 0 and b.slave.log == ["w", "stop"]


def test_an_address_flag_that_comes_between_the_reads_of_sts1_and_sts2_is_not_lost(monkeypatch):
    b = Bus(monkeypatch)
    b.w(CTRL1, EN | ACK | START)
    b.bits(1)
    b.w(DAT, 0xA0)
    assert b.r(STS1) == 0
    b.bits(9)
    assert b.r(STS2) == 7 and b.r(STS1) == 0x82 and b.r(STS2) == 7 and b.r(STS1) == 0x80


# wait until STARTBF is set or r2 (or the word at r1) has counted down: r4 = 2 or 1
IN_REGISTER = bytes.fromhex("0848 0949 094a 0160 4369 db07 03d4 013a fad1 0124 fee7 0224 fee7".replace(" ", ""))
IN_RAM = bytes.fromhex("0848 0949 094a 0160 0949 0a60 4369 db07 05d4 0a68 013a 0a60 f8d1 0124 fee7 0224 fee7"
                       .replace(" ", ""))


@pytest.mark.parametrize("code", [IN_REGISTER, IN_RAM], ids=["register", "RAM"])
@pytest.mark.parametrize("limit,result", [(20, 1), (2000, 2)])
def test_a_polling_loop_with_a_time_out_that_is_too_short_fails(code, limit, result):
    """The skipped turns of the loop count."""
    literals = struct.pack("<4I", 0x40005400, EN | ACK | START, limit, RAM)
    m = machine(code=code.ljust(0x24, b"\0") + literals)
    m.run(cycles=20_000)
    assert m.reg("r4") == result
    left = m.r32(RAM) if code is IN_RAM else m.reg("r2")
    assert left == 0 if result == 1 else 1700 < left < 1990
    assert m.bus.get("I2C1").regs[STS1] == 1


# two reads of STS1 in a turn, as HAL's drivers do it: STARTBF (r4 = 2) or ACKFAIL, else r2 counts down (r4 = 1)
TWO_READS = struct.pack("<16H", 0x4808, 0x4909, 0x4A09, 0x6001, 0x6943, 0x07DD, 0xD406, 0x6943, 0x055D, 0xD401,
                        0x3A01, 0xD1F7, 0x2401, 0xE7FE, 0x2402, 0xE7FE)


def with_time_out(code, before=b""):
    """A machine with ``code``, whose time-out of 300 turns is long enough for a start at 100 kHz, but not if a
    turn takes one cycle per instruction."""
    return machine(code=before + code.ljust(0x24, b"\0") + struct.pack("<4I", 0x40005400, EN | ACK | START, 300, RAM))


@pytest.mark.parametrize("speed", [100, 130])
def test_a_polling_loop_that_reads_the_status_twice_is_recognised(speed):
    m = with_time_out(TWO_READS)
    m.cpu_speed = speed
    m.run(cycles=20_000)
    assert m.reg("r4") == 2


def test_a_wait_that_starts_late_in_the_cpus_slice_ends_with_the_bus():
    # nops ; r0 = I2C1 ; r2 = EN | START ; [r0] = r2 ; loop: r5 -= 1 ; r1 = STS1 ; beq loop on STARTBF ; r6 += 1 ; b .
    prog = struct.pack("<11H", 0xF245, 0x4000, 0xF2C4, 0x0000, 0x6002, 0x3D01, 0x6941, 0x07C9, 0xD0FB, 0x3601, 0xE7FE)
    left = []
    for nops in (0, 3000):
        m = Machine(flash_size=0x20000, sram_size=144 * 1024)
        n32g45x.build(m)
        m.load_flash(struct.pack("<16I", 0x20010000, 0x08000101, *[0x08000101] * 14).ljust(0x100, b"\xff")
                     + b"\x00\xbf" * nops + prog)
        m.reset()
        m.set_reg("r2", EN | START)
        i2c = m.bus.get("I2C1")
        for reg, v in ((CTRL2, 36), (CLKCTRL, 0x500), (CTRL1, EN)):
            i2c.write32(reg, v)
        ends = []
        read32 = i2c.read32

        def read(off):
            when = i2c._ev and i2c._ev.when
            v = read32(off)
            ends.append((m.now(), when, v & 1))
            return v
        i2c.read32 = read
        m.run(cycles=20_000)
        due = next(w for _, w, _ in ends if w)
        assert m.reg("r6") == 1 and next(t for t, _, v in ends if v) - due < 30
        left.append(-m.reg("r5") & 0xFFFFFFFF)
    assert abs(left[0] - left[1]) <= 2                      # the time-out lost the same


def test_a_polling_loop_in_a_handler_is_recognised():
    m = with_time_out(SPIN)
    m.load_flash(struct.pack("<16I", 0x20010000, 0x08000201, *[0x08000101] * 14).ljust(0x100, b"\xff")
                 + IN_REGISTER.ljust(0x24, b"\0") + struct.pack("<4I", 0x40005400, EN | ACK | START, 300, RAM)
                 .ljust(0x100 - 0x24, b"\xff") + b"\x00\xdf" + SPIN)          # svc 0
    m.reset()
    m.run(cycles=20_000)
    assert m.nvic.active == [11] and m.reg("r4") == 2


@pytest.mark.parametrize("exits", [False, True])
@pytest.mark.parametrize("when", [20, 700])
def test_a_masked_interrupt_does_not_disturb_a_polling_loop(when, exits):
    m = with_time_out(IN_REGISTER, b"\x72\xb6\x00\xbf")                   # cpsid i ; nop
    if exits:                                               # the way whole images are run
        m.install_unmask_exits(m.read(0x08000100, 0x24) + b"\x62\xb6", 0x08000100)
    m.nvic.enabled[16 + 40] = True
    m.clock.at(when, lambda: m.nvic.set_pending(16 + 40))
    m.run(cycles=20_000)
    assert m.reg("r4") == 2 and m.nvic.pending[16 + 40]
    left = m.reg("r2")
    m = with_time_out(IN_REGISTER, b"\x72\xb6\x00\xbf")
    m.skip_loop = lambda *a: None                           # every turn runs, and sees the time
    m.slice_cycles = 20
    m.run(cycles=20_000)
    assert abs(m.reg("r2") - left) <= 1                     # each skipped turn was taken off once


def test_a_known_polling_loop_whose_flag_is_there_does_not_sleep():
    """One place waits for BSF and RXDATNE in turn; the status is the same when RXDATNE is there already."""
    # ldr r2,[r0,#STS2] ; r1 = BSF ; loop: ldr r3,[r0,#STS1] ; tst r3,r1 ; beq loop ; ldr r3,[r0,#DAT] ; eors r1,r5 ; b loop
    m = machine(code=struct.pack("<10HI", 0x4804, 0x6982, 0x2104, 0x2544, 0x6943, 0x420B, 0xD0FC, 0x6903, 0x4069, 0xE7F9,
                                 0x40005400))
    i2c = m.bus.get("I2C1")
    i2c.devices[0x50] = Slave()
    for off, v in ((CLKCTRL, 720), (CTRL1, EN), (CTRL1, EN | ACK | START), (DAT, 0xA1)):
        i2c.write32(off, v)
    i2c.read32(STS1)
    times, read = [], i2c.read32

    def read32(off):
        if off == DAT:
            times.append(m.now())
        return read(off)
    i2c.read32 = read32
    m.run(cycles=20 * 9 * BIT)
    assert len(times) >= 18 and max(b - a for a, b in zip(times[::2], times[1::2])) < 50


def test_a_polling_loop_that_has_what_it_waits_for_goes_on():
    """It reads STS1 (RXDATNE is set), then STS2, whose value did not change: no reason to sleep."""
    # r0 = I2C1 ; loop: ldr r3,[r0,#STS1] ; ldr r5,[r0,#STS2] ; lsls r3,r3,#25 ; bpl loop ; ldr r3,[r0,#DAT] ;
    # adds r4,#1 ; b loop
    m = machine(code=struct.pack("<8HI", 0x4803, 0x6943, 0x6985, 0x065B, 0xD5FB, 0x6903, 0x3401, 0xE7F8, 0x40005400))
    i2c = m.bus.get("I2C1")
    i2c.devices[0x50] = Slave()
    # at first so fast that no turn is worth skipping: both reads are seen to wait
    for off, v in ((CLKCTRL, 3), (CTRL1, EN), (CTRL1, EN | ACK | START), (DAT, 0xA1)):
        i2c.write32(off, v)
    held, read, polls = [], i2c.read32, []

    def read32(off):
        polls.append(off)
        if off == DAT:
            held.append(i2c._shift)
        return read(off)
    i2c.read32 = read32
    m.run(cycles=1000)
    i2c.write32(CLKCTRL, 720)
    n = m.reg("r4")
    held.clear()
    m.run(cycles=40 * 9 * BIT)
    assert 38 <= m.reg("r4") - n <= 41 and set(held) == {None}
    assert len(polls) < 40 * 40                             # and it did sleep the rest of the time


def test_i2c_speed_follows_the_apb_clock_of_the_block():
    m = machine()
    m.bus.get("RCC").regs[0x04] = 5 << 8 | 4 << 11          # APB1 = HCLK / 4, APB2 = HCLK / 2
    for name, mhz in (("I2C1", 36), ("I2C3", 72)):
        i2c = m.bus.get(name)
        i2c.write32(CTRL2, 8)                               # wrong: SCL is made from the APB clock
        i2c.write32(CLKCTRL, 180)
        assert i2c.bit_seconds() == pytest.approx(360 / (mhz * 1e6))


def test_a_repeated_start_clears_the_send_flags(monkeypatch):
    b = Bus(monkeypatch)
    b.address(0)
    b.clear()
    b.w(DAT, 5)
    b.bits(9)
    b.w(CTRL1, EN | ACK | START)
    b.bits(1)
    assert b.r(STS1) == 0x01
    b.w(DAT, 0xA1)
    b.bits(9)
    assert b.clear() == 0x02
    b.bits(9)
    assert b.r(STS1) == 0x40


def test_nothing_is_sent_behind_a_nack_and_only_software_clears_ackfail(monkeypatch):
    b = Bus(monkeypatch, slave=Slave(acks=1))
    b.address(0)
    b.clear()
    for x in (1, 2, 3):
        b.w(DAT, x)
        b.bits(9)
    assert b.slave.got == [1, 2]
    assert b.r(STS1) == 0x400
    b.w(CTRL1, EN | ACK | STOP)
    b.bits(1)
    b.w(CTRL1, EN | ACK | START)
    b.bits(1)
    assert b.r(STS1) == 0x401
    b.w(STS1, 0)
    assert b.r(STS1) == 0x001


# ------------------------------------------------------------------ I2C: receiving
def test_a_read_goes_on_only_while_it_is_acknowledged(monkeypatch):
    b = Bus(monkeypatch, strict=True)
    b.address(1)
    b.clear()
    got = []
    for k in range(3):
        b.bits(9)
        assert b.r(STS1) & 0x44 == 0x40
        got.append(b.r(DAT))
        if k == 1:                                          # before the last byte ends
            b.w(CTRL1, EN)
            b.w(CTRL1, EN | STOP)
    b.bits(1)
    assert got == [0x13, 0x14, 0x15] and b.slave.log == ["r", "stop"]
    assert b.r(DAT) == 0x15 and b.r(STS1) == 0 and b.r(STS2) == 0
    assert b.violations() == []


def test_without_acken_the_slave_lets_go_after_the_first_byte(monkeypatch):
    b = Bus(monkeypatch, strict=True)
    b.w(CTRL1, EN)
    b.address(1, c1=EN)
    b.clear()
    got = []
    for _ in range(3):
        b.bits(9)
        got.append(b.r(DAT))
    assert got == [0x13, 0xFF, 0xFF] and b.slave.sent == 1


def test_a_read_that_ends_without_a_nack_is_listed(monkeypatch):
    b = Bus(monkeypatch, strict=True)
    b.address(1)
    b.clear()
    b.bits(9)
    b.w(CTRL1, EN | ACK | STOP)
    b.bits(10)
    assert len(b.violations()) == 1 and "acknowledged" in b.violations()[0]


@pytest.mark.parametrize("ack_off_first", [False, True])
def test_two_bytes_with_ackpos_and_bsf(monkeypatch, ack_off_first):
    b = Bus(monkeypatch, strict=True)
    b.address(1, c1=EN | ACK | POS)
    if ack_off_first:                                       # both orders are in use
        b.w(CTRL1, EN | POS)
    b.clear()
    b.w(CTRL1, EN | POS)
    b.bits(9)
    assert b.r(STS1) == 0x40
    b.bits(9)
    assert b.r(STS1) == 0x44
    b.bits(20)                                              # the bus stands still
    b.w(CTRL1, EN | POS | STOP)
    b.bits(1)
    assert b.r(DAT) == 0x13 and b.r(STS1) & 0x44 == 0x40
    assert b.r(DAT) == 0x14 and b.r(STS1) == 0
    assert b.slave.sent == 2 and b.violations() == []


def test_a_single_byte_read_whose_stop_comes_late(monkeypatch):
    """ACKEN is cleared after the address, STOP set after the byte: one more byte is clocked, nobody sends it."""
    b = Bus(monkeypatch, strict=True)
    b.address(1)
    b.clear()
    b.w(CTRL1, EN)
    b.bits(9)
    assert b.r(DAT) == 0x13
    b.w(CTRL1, EN | STOP)
    b.w(CTRL1, b.r(CTRL1) | ACK)                            # does not take the STOP back
    assert b.slave.log == ["r"]
    b.bits(10)
    assert b.slave.log == ["r", "stop"] and b.slave.sent == 1
    assert b.violations() == []


# ------------------------------------------------------------------ I2C: set-up (strict mode)
def test_a_disabled_i2c_does_nothing(monkeypatch):
    b = Bus(monkeypatch, strict=True)
    b.w(CTRL1, ACK | POS)
    assert b.r(CTRL1) == 0                                  # not kept while EN is 0
    b.w(CTRL1, START)
    b.w(DAT, 0xA0)
    b.bits(20)
    assert b.r(STS1) == b.r(STS2) == b.r(CTRL1) == 0 and b.slave.log == []
    assert [v["kind"] for v in b.m.violations()] == ["i2c"]


@pytest.mark.parametrize("freq,ccr", [(0, 180), (1, 180), (37, 180), (36, 3), (36, 0x8000)])
def test_i2c_does_not_start_without_a_clock(monkeypatch, freq, ccr):
    b = Bus(monkeypatch, strict=True)
    b.w(CTRL1, 0)
    b.w(CTRL2, freq)
    b.w(CLKCTRL, ccr)
    b.w(CTRL1, EN)
    b.w(CTRL1, EN | START)
    b.bits(100)
    assert b.r(STS1) == 0 and len(b.violations()) == 1


def test_the_i2c_clock_registers_are_for_a_disabled_block(monkeypatch):
    b = Bus(monkeypatch, strict=True)
    b.w(CLKCTRL, 90)
    b.w(TMRISE, 37)
    assert b.r(CLKCTRL) == 180 and b.r(TMRISE) == 2 and len(b.violations()) == 2


def test_a_wrong_clkfreq_is_a_note(monkeypatch):
    b = Bus(monkeypatch, strict=True)
    b.w(CTRL2, 8)
    b.address(0)
    assert b.violations() == [] and "36 MHz" in b.m.violations()[0]["text"]
    assert b.r(STS1) == 0x82


def test_strict_nobody_answers_at_an_unknown_address(monkeypatch):
    b = Bus(monkeypatch, strict=True)
    for _ in range(2):
        b.w(CTRL1, EN | START)
        b.bits(1)
        b.r(STS1)
        b.w(DAT, 0x22)
        b.bits(9)
        assert b.r(STS1) == 0x400 and b.r(STS2) == 3
    v = b.m.violations()
    assert len(v) == 1 and v[0]["note"] and "0x11" in v[0]["text"]


def test_strict_start_and_address_flags_need_their_reads(monkeypatch):
    b = Bus(monkeypatch, strict=True)
    b.w(CTRL1, EN | START)
    b.bits(1)
    b.w(DAT, 0xA0)                                          # STS1 was not read
    b.bits(20)
    assert b.r(STS1) == 1 and b.slave.log == [] and len(b.violations()) == 1
    b.w(DAT, 0xA0)
    b.bits(9)
    b.r(STS2)                                               # not after STS1: ADDRF stays
    b.w(DAT, 7)
    b.bits(20)
    assert b.r(STS1) & 2 and b.slave.got == []
    b.r(STS2)
    b.bits(9)
    assert b.slave.got == [7] and len(b.violations()) == 1
    b.w(CTRL1, EN | START)
    b.bits(1)
    b.r(STS1)
    b.w(DAT, 0xA0)
    b.bits(9)
    b.w(DAT, 8)
    b.w(CTRL1, EN | STOP)
    b.bits(10)
    assert b.slave.got == [7] and len(b.violations()) == 2


def test_swreset_holds_the_i2c_until_it_is_cleared(monkeypatch):
    b = Bus(monkeypatch)
    b.w(CTRL1, 0x8001)
    b.w(CLKCTRL, 90)
    b.w(CTRL1, 0x8000 | EN | START)
    b.bits(5)
    assert b.r(CTRL1) == 0x8000 and b.r(CLKCTRL) == 0 and b.r(STS1) == 0
    b.w(CTRL1, 0)
    b.w(CLKCTRL, 90)
    assert b.r(CTRL1) == 0 and b.r(CLKCTRL) == 90


# ------------------------------------------------------------------ I2C: DMA
def dma(m, ch, cfg, count, periph):
    d = m.bus.get("DMA1")
    off = 0x08 + 0x14 * (ch - 1)
    for i, v in ((4, count), (8, periph), (12, RAM), (0, cfg)):
        d.write32(off + i, v)
    return d, off


def test_i2c_dma_sends_a_byte_per_event(monkeypatch):
    b = Bus(monkeypatch)
    b.m.write(RAM, b"\x01\x02\x03\x04")
    d, off = dma(b.m, 6, 0x80 | 0x10 | 1, 4, b.i2c.base + DAT)     # armed before the start
    b.address(0)
    b.clear()
    b.bits(20)
    assert d.read32(off + 4) == 4 and b.slave.got == []     # no requests yet
    b.w(CTRL2, 36 | 0x800)
    b.bits(9)
    assert b.slave.got == [1] and d.read32(off + 4) == 1 and d.read32(0) == 0x500000
    b.bits(9)
    assert d.read32(0) == 0x700000 and not b.r(STS1) & 4
    b.bits(18)
    assert b.slave.got == [1, 2, 3, 4] and b.r(STS1) == 0x84


def test_i2c_dma_receives_a_byte_per_event_and_nacks_the_last(monkeypatch):
    b = Bus(monkeypatch, strict=True)
    b.w(CTRL2, 36 | 0x800 | 0x1000)
    d, off = dma(b.m, 7, 0x80 | 1, 4, b.i2c.base + DAT)
    b.address(1)
    b.clear()
    b.bits(27)
    assert d.read32(off + 4) == 1
    b.bits(9)
    assert d.read32(0) == 0x7000000 and b.m.read(RAM, 4) == b"\x13\x14\x15\x16"
    b.w(CTRL1, EN | ACK | STOP)
    b.bits(10)
    assert b.slave.sent == 4 and b.slave.log == ["r", "stop"] and b.violations() == []


@pytest.mark.parametrize("dmaen, listed", [(0, 1), (0x800, 0)])
def test_i2c_transmit_dma_that_waits_is_listed_only_without_its_request_bit(monkeypatch, dmaen, listed):
    b = Bus(monkeypatch, strict=True)
    b.w(CTRL2, 36 | dmaen)
    dma(b.m, 6, 0x80 | 0x10 | 1, 4, b.i2c.base + DAT)
    b.m.clock.cycles += b.m.clock.hz // 5                   # no transfer comes, as after a NACK
    b.m.clock.run_due()
    assert len(b.violations()) == listed


def test_i2c_transmit_dma_that_is_done_is_not_listed(monkeypatch):
    b = Bus(monkeypatch, strict=True)
    b.w(CTRL2, 36 | 0x800)
    b.address(0)
    b.clear()
    d, off = dma(b.m, 6, 0x80 | 0x10 | 1, 2, b.i2c.base + DAT)
    b.bits(30)
    assert len(b.slave.got) == 2 and not d.read32(off) & 1
    d.write32(off, 0)
    b.w(CTRL2, 36)
    b.m.clock.cycles += b.m.clock.hz // 5
    b.m.clock.run_due()
    assert b.violations() == []


# ------------------------------------------------------------------ SPI
MASTER = 0x344                                              # SSMEN, SSEL, SPIEN, MSEL


class Echo(n32g45x.SpiDevice):
    def __init__(self):
        self.got = []

    def xfer(self, b):
        self.got.append(b)
        return 0x20 + len(self.got)


def spi1(m, ctrl1=MASTER):
    spi = m.bus.get("SPI1")
    spi.device = Echo()
    spi.write32(0x00, ctrl1)
    return spi


def test_an_unread_spi_frame_stays_and_the_next_is_lost():
    spi = spi1(machine())
    spi.write32(0x0C, 1)
    spi.write32(0x0C, 2)
    assert spi.read32(0x08) == 0x43 and spi.read32(0x0C) == 0x21
    assert spi.read32(0x08) == 0x42 and spi.read32(0x08) == 0x02     # cleared by DAT, then STS
    spi.write32(0x0C, 3)
    assert spi.read32(0x0C) == 0x23
    spi.write32(0x04, 0x20)                                 # ERRINTEN
    assert not spi.level()["SPI1"]
    spi.write32(0x0C, 4)
    spi.write32(0x0C, 5)
    spi.read32(0x08)
    assert spi.level()["SPI1"]


def test_spi_keeps_two_frames_going(monkeypatch):
    """The manual's full-duplex sequence: the second frame is written before the first answer is read."""
    m = machine()
    spi = spi1(m)
    monkeypatch.setattr(m, "running", True)
    spi.write32(0x0C, 1)
    spi.write32(0x0C, 2)
    assert spi.read32(0x08) == 0x83                         # BUSY, room for another, one to read
    assert [spi.read32(0x0C), spi.read32(0x08), spi.read32(0x0C)] == [0x21, 0x03, 0x22]
    spi.write32(0x0C, 3)
    spi.write32(0x0C, 4)
    m.clock.cycles += spi.frame_cycles()                    # too late
    assert spi.read32(0x08) == 0x43 and spi.read32(0x0C) == 0x23
    assert spi.read32(0x08) == 0x42 and spi.read32(0x0C) == 0x23


def test_spi_receive_dma_fetches_an_unread_frame_first():
    m = machine()
    spi = spi1(m)
    spi.write32(0x0C, 0x9F)                                 # a command whose answer nobody reads
    spi.write32(0x04, 3)
    d, off = dma(m, 2, 0x80 | 1, 2, spi.base + 0x0C)
    assert d.read32(off + 4) == 1 and spi.read32(0x08) == 2
    d.write32(0x08 + 0x14 * 2 + 12, RAM + 0x100)
    for i, v in ((4, 2), (8, spi.base + 0x0C), (0, 0x80 | 0x10 | 1)):
        d.write32(0x08 + 0x14 * 2 + i, v)
    m.clock.cycles += 2 * spi.frame_cycles()
    m.clock.run_due()
    assert m.read(RAM, 2) == b"\x21\x22"                    # one behind, as on the chip
    assert spi.read32(0x08) & 1 and spi.read32(0x0C) == 0x23    # the finished channel leaves it
    spi.write32(0x0C, 0)
    spi.write32(0x0C, 0)
    assert spi.read32(0x08) & 0x41 == 0x41 and spi.read32(0x0C) == 0x24


def test_spi_with_16_bit_frames():
    for lsb_first, order in ((0, [0x12, 0x34]), (0x80, [0x34, 0x12])):
        m = machine()
        spi = spi1(m, MASTER | 0x800 | lsb_first)
        assert spi.frame_cycles() == 32
        spi.write32(0x0C, 0x1234)
        assert spi.device.got == order
        assert spi.read32(0x0C) == (0x2221 if lsb_first else 0x2122)
        m.write(RAM, struct.pack("<2H", 0x1234, 0x5678))
        spi.device = Echo()
        spi.write32(0x04, 2)
        dma(m, 3, 0x500 | 0x80 | 0x10 | 1, 2, spi.base + 0x0C)
        assert spi.device.got == order + ([0x78, 0x56] if lsb_first else [0x56, 0x78])


def test_strict_spi_needs_its_enable_and_master_bits():
    for ctrl1 in (0, 0x304, 0x340):
        m = machine(strict=True)
        spi = spi1(m, ctrl1)
        spi.write32(0x0C, 1)
        assert spi.device.got == [] and spi.read32(0x08) == 2
        assert [v["note"] for v in m.violations()] == [False]
    m = machine(strict=True)
    spi = spi1(m, 0)
    spi.write32(0x04, 2)
    dma(m, 3, 0x80 | 0x10 | 1, 2, spi.base + 0x0C)          # waits for the enable
    assert spi.device.got == []
    spi.write32(0x00, MASTER)
    assert len(spi.device.got) == 2 and m.violations() == []


def test_strict_spi_master_without_ssel_is_a_mode_fault():
    m = machine(strict=True)
    spi = spi1(m, 0x244)
    assert spi.read32(0x08) & 0x20 and spi.read32(0x00) == 0x200 and len(m.violations()) == 1
    spi.write32(0x00, MASTER)
    assert not spi.read32(0x08) & 0x20 and spi.read32(0x00) == MASTER
    spi.write32(0x00, MASTER | 0x800)                       # the frame size, while enabled
    assert len(m.violations()) == 2


def test_the_stm32_spi_keeps_its_own_rules():
    m = Machine(hz=170_000_000, sram_size=128 * 1024)
    stm32.build_g4(m, uid=bytes(12))
    spi = spi1(m, 0x800)                                    # CRCL there, not a 16-bit frame
    spi.write32(0x0C, 0x101)
    spi.write32(0x0C, 0x102)
    assert spi.device.got == [1, 2] and spi.read32(0x08) == 3 and spi.read32(0x0C) == 0x22
