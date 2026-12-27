"""Strict mode refuses what the chip refuses (marsemu.core.strict)."""
import struct

import pytest

from marsemu.core.machine import Machine
from marsemu.core.strict import APB1EN, APB2EN, enable
from marsemu.periph import n32g45x

RCC, DAC, USART1, FLASH = 0x40021000, 0x40007400, 0x40013800, 0x40022000
SPIN = b"\xfe\xe7"


def chip(code=SPIN, handler=SPIN, strict=True, seed=0, r0=0, r1=0):
    m = Machine(flash_size=0x20000, sram_size=144 * 1024)
    n32g45x.build(m)
    image = bytearray(b"\xff" * 0x400)
    struct.pack_into("<16I", image, 0, 0x20010000, 0x08000201, *[0x08000301] * 14)
    struct.pack_into("<2I", image, 0x100, r0, r1)
    image[0x200:0x200 + len(code)] = code
    image[0x300:0x300 + len(handler)] = handler
    m.load_flash(bytes(image))
    if strict:
        enable(m, seed)
    m.reset()
    return m


def kinds(m):
    return [(v["kind"], v["note"]) for v in m.violations()]


#: ldr r2, =0x08000100; ldrd r0, r1, [r2]; then what follows
def with_regs(op):
    return bytes.fromhex("40f20012c0f60002d2e90001") + op + SPIN


LDR, STR = b"\x02\x68", b"\x01\x60"             # ldr r2, [r0]; str r1, [r0]


@pytest.mark.parametrize("op", [LDR, STR])
@pytest.mark.parametrize("addr", [0x20024000, 0x30000000, 0x08020000])
def test_memory_that_is_not_there_is_a_bus_error(op, addr):
    m = chip(with_regs(op), r0=addr)
    m.run(seconds=0.001)
    assert m.fault and "bus error" in m.fault and kinds(m) == [("memory", False)]
    assert m.nvic.bfar == addr and m.nvic.cfsr & 1 << 9
    assert m.pc == 0x08000300                                    # in the HardFault handler


def test_without_strict_mode_it_reads_as_zero():
    m = chip(with_regs(LDR), strict=False, r0=0x30000000)
    m.run(seconds=0.001)
    assert m.fault is None and m.violations() == []


def test_a_store_to_locked_flash_and_to_system_memory_changes_nothing():
    for addr in (0x08001000, 0x1000, 0x1FFFF7E8):
        m = chip(with_regs(STR), r0=addr, r1=0x12345678)
        before = m.read(addr, 4)
        m.run(seconds=0.001)
        assert m.read(addr, 4) == before and m.fault is None and len(m.violations()) == 1


def test_an_unlocked_store_reaches_the_flash():
    m = chip(with_regs(STR), r0=0x08001000, r1=0x12345678)
    m.bus.get("FLASH").locked = False
    m.bus.get("FLASH").regs[0x10] = 1
    m.run(seconds=0.001)
    assert m.r32(0x08001000) == 0x12345678 and m.violations() == []


def test_a_locked_erase_does_nothing():
    m = chip()
    f = m.bus.get("FLASH")
    f.regs[0x14] = 0x08000000
    f.write32(0x10, 0x42)
    assert m.r32(0x08000000) == 0x20010000 and kinds(m) == [("flash", False)]


def test_a_peripheral_without_its_clock_ignores_writes():
    m = chip(with_regs(STR), r0=DAC + 8, r1=0x123)
    m.run(seconds=0.001)
    assert m.bus.get("DAC").regs.get(8, 0) == 0 and kinds(m) == [("clock", True)]
    m = chip(with_regs(STR), r0=DAC + 8, r1=0x123)
    m.bus.get("RCC").write32(APB1EN, 1 << 29)
    m.run(seconds=0.001)
    assert m.bus.get("DAC").regs[8] == 0x123 and m.violations() == []


def test_the_clock_can_be_switched_after_the_first_access():
    m = chip()
    dac, rcc = (lambda: m.bus.route(DAC + 8)[0]), m.bus.get("RCC")
    assert dac() is not m.bus.get("DAC")
    rcc.write32(APB1EN, 1 << 29)
    assert dac() is m.bus.get("DAC")
    rcc.write32(APB1EN, 0)
    assert dac() is not m.bus.get("DAC")
    rcc.write32(APB1EN, 1 << 29)
    rcc.system_reset("IWDG")
    assert dac() is not m.bus.get("DAC")


def test_a_pulse_on_the_reset_bit_resets_only_that_peripheral():
    m = chip()
    rcc, dac, tim2 = (m.bus.get(n) for n in ("RCC", "DAC", "TIM2"))
    dac.regs[8] = tim2.regs[0x2C] = 5
    rcc.write32(0x10, 1 << 29)
    assert dac.regs.get(8, 0) == 0 and tim2.regs[0x2C] == 5


def test_ram_starts_with_the_content_of_the_seed():
    a, b, c = (chip(seed=s).read(0x20000000, 64) for s in (1, 1, 2))
    assert a == b != c and any(a)


def uart(m, cr1=0x200C, brr=72_000_000 // 115200):
    u = m.bus.get("USART1")
    m.bus.get("RCC").write32(APB2EN, 1 << 14)
    u.regs[u.O_CR1] = cr1
    u.baud = lambda: 72_000_000 // brr
    return u


def test_a_uart_with_its_transmitter_off_sends_nothing():
    m = chip()
    u, got = uart(m, cr1=0x2004), []
    u.tx_listeners.append(got.append)
    u._tx(b"x")
    assert got == [] and kinds(m) == [("uart", False)]


@pytest.mark.parametrize("line, ok", [(115200, True), (112500, True), (9600, False), (None, True)])
def test_both_ends_of_a_serial_line_need_the_same_baud_rate(line, ok):
    m = chip()
    u, got = uart(m), []
    u.tx_listeners.append(got.append)
    u.line_baud = line
    u._tx(b"AT")
    assert (b"".join(map(bytes, got)) == b"AT") is ok and (m.violations() == []) is ok


def test_strict_mode_is_for_the_n32g45x(tmp_path):
    from marsemu.emulator import Emulator
    with pytest.raises(ValueError, match="N32G45x"):
        Emulator(b"\0" * 1024, profile="venus", strict=True)


def test_a_converter_needs_its_references(b2500_bench):
    bench = b2500_bench()
    plant, m = bench.plant, bench.plant.m
    enable(m)
    rcc, gb = m.bus.get("RCC"), m.bus.get("GPIOB")
    rcc.regs.update({APB2EN: 1 << 3 | 1 << 13, APB1EN: 1})
    gb.regs.update({0x00: 0x11444444, 0x0C: 0xC0})
    for t in (plant.tim8, plant.tim2):
        t.regs.update({0x00: 1, 0x20: 0x1100, 0x44: 0x8000})
    plant._read_refs()
    assert plant.pv[0].enabled and plant.pv[1].enabled and m.violations() == []
    plant.tim8.regs[0x00] = 0                                    # the counter stops
    plant._read_refs()
    assert not plant.pv[0].enabled and plant.pv[1].enabled and kinds(m) == [("power stage", False)]
    gb.regs[0x00] = 0x44444444                                   # the pins are inputs again
    plant._read_refs()
    assert not plant.pv[1].enabled
