"""Strict mode refuses what the chip refuses (marsemu.core.strict)."""
import struct

import pytest
from unicorn.arm_const import UC_ARM_REG_SP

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
        m.pins = None                # wired without a set-up: the pins have tests of their own (test_pins.py)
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


def uart(m, cr1=0x200C, baud=115200):
    u = m.bus.get("USART1")
    m.bus.get("RCC").write32(APB2EN, 1 << 14)
    u.regs[u.O_CR1] = cr1
    u.regs[u.O_BRR] = u.pclk() // baud if baud else 0
    return u


def test_a_uart_with_its_transmitter_off_sends_nothing():
    m = chip()
    u, got = uart(m, cr1=0x2004), []
    u.tx_listeners.append(got.append)
    u.write32(u.O_TDR, 0x55)
    m.run(seconds=0.001)
    assert got == [] and kinds(m) == [("uart", False)]


@pytest.mark.parametrize("line, ok", [(115200, True), (112500, True), (9600, False), (None, True)])
def test_both_ends_of_a_serial_line_need_the_same_baud_rate(line, ok):
    m = chip()
    u, got = uart(m), []
    u.tx_listeners.append(got.append)
    u.line_baud = line
    u._tx(b"AT")
    assert (b"".join(map(bytes, got)) == b"AT") is ok and (m.violations() == []) is ok


def test_an_external_module_has_the_baud_rate_it_was_given(b2500_image):
    from types import SimpleNamespace

    from marsemu.emulator import Emulator
    e = Emulator(b2500_image, profile="b2500-v3", strict=True)
    e.external = SimpleNamespace(baud=9600, port="p", attach=lambda u: None)
    e.bind_fc41d("USART1")
    assert e.machine.bus.get("USART1").line_baud == 9600


def test_a_violation_takes_the_place_of_a_note():
    m = chip()
    m.violation("adc", "k", "odd", note=True)
    m.violation("adc", "k", "wrong")
    m.violation("adc", "k", "odd", note=True)
    assert [(v["text"], v["note"], v["count"]) for v in m.violations()] == [("wrong", False, 2)]


def test_every_board_has_a_strict_mode():
    from marsemu.core.strict import CLOCK_MAPS
    from marsemu.profiles import PROFILES
    assert {p.soc for p in PROFILES.values()} <= {*CLOCK_MAPS, "f2803x"}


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


def test_a_uart_without_a_baud_rate_sends_garbage():
    m = chip()
    u, got = uart(m, baud=0), []
    u.tx_listeners.append(got.append)
    u.line_baud = 115200
    u._tx(b"AT")
    assert got != [b"AT"] and "without a baud rate" in m.violations()[0]["text"]


def test_bytes_for_a_receiver_that_is_off_are_lost_without_a_report():
    m = chip()
    u = uart(m, cr1=0, baud=0)                      # as after a reset, while an extension pack still answers
    u.line_baud = 9600
    u.inject(b"abc")
    u.regs[u.O_CR1] = 0x2004
    m.run(seconds=0.01)
    assert u.rx_total == 0 and m.violations() == []


def test_unread_bytes_are_lost_and_reported():
    m = chip()
    u = uart(m, cr1=0x2004)
    u.inject(b"abc")
    m.run(seconds=0.01)
    assert u.regs[u.O_RDR] == ord("a") and not u.rx and kinds(m) == [("uart", False)]


def bx(target, r0=0):
    """Jumps to ``target``."""
    return dict(code=bytes.fromhex("40f20010c0f600000068") + b"\x00\x47", r0=target | 1)


@pytest.mark.parametrize("addr", [0x30000000, 0x20030000])
def test_a_jump_to_missing_memory_is_listed_and_reaches_the_handler(addr):
    m = chip(**bx(addr))
    m.run(seconds=0.001)
    assert m.pc == 0x08000300 and m.nvic.cfsr & 1 << 8 and m._locked is None
    assert [v["kind"] for v in m.violations()] == ["memory"] and f"0x{addr:08x}" in m.violations()[0]["text"]


def test_a_jump_to_missing_memory_reaches_the_handler_without_strict_mode_too():
    m = chip(strict=False, **bx(0x30000000))
    m.run(seconds=0.001)
    assert m.pc == 0x08000300 and m._locked is None


def test_a_bit_band_alias_of_missing_sram_is_listed():
    m = chip(with_regs(LDR), r0=0x22000000 + 0x24000 * 32)
    m.run(seconds=0.001)
    assert m.fault and len(m.violations()) == 1


@pytest.mark.parametrize("sp", [0x20000010, 0x08001040])
def test_a_stack_outside_the_ram_is_a_fault(sp):
    m = chip()
    before = m.read(sp - 0x40, 0x40)
    m.run(seconds=0.0001)
    m.rw(UC_ARM_REG_SP, sp)
    m.nvic.enabled[16 + 6] = True
    m.nvic.set_pending(16 + 6)
    m.run(seconds=0.0001)
    assert "stack" in m.fault and m.nvic.cfsr == 1 << 12 and m.read(sp - 0x40, 0x40) == before
    assert m.nvic.active == [3]                                  # its handler uses no stack: it runs
    assert kinds(m) == [("memory", False)]


def test_dma_to_missing_memory_is_a_transfer_error():
    m = chip()
    dma = m.bus.get("DMA1")
    ch = (dma.channels if hasattr(dma, "channels") else dma.ch)[5]                  # USART1_RX
    dma.regs.update({ch.off + 4: 4, ch.off + 8: 0x40013804, ch.off + 12: 0x20024000, ch.off: 0x81})
    ch.start()
    ch.push(1)
    assert not ch.active() and dma.regs[0] & 0x80000 and kinds(m) == [("memory", False)]


@pytest.mark.parametrize("primask", [0, 1])
def test_a_bus_error_escalates_only_when_its_handler_cannot_run(primask):
    # cpsid i or nop, then a read of missing memory
    m = chip(bytes.fromhex("72b6" if primask else "00bf") + with_regs(LDR), r0=0x30000000)
    m.nvic.enabled[5] = True
    m.run(seconds=0.0001)
    assert m.nvic.active == ([3] if primask else [5]) and bool(m.nvic.hfsr & 1 << 30) is bool(primask)


def test_a_handler_does_not_start_inside_the_it_block_it_interrupts():
    # cmp r0,r0; ite eq; udf (eq); nop (ne) - handler: movs r5,#1; movs r6,#2; movs r7,#3; b .
    m = chip(bytes.fromhex("80420cbf00de00bf") + SPIN, handler=bytes.fromhex("012502260327") + SPIN, strict=False)
    m.run(seconds=0.0001)
    assert [m.reg(r) for r in ("r5", "r6", "r7")] == [1, 2, 3]


def test_flash_control_needs_the_keys_first_and_programs_erased_words_only():
    m = chip(with_regs(STR), r0=0x08001000, r1=0x1234)
    f = m.bus.get("FLASH")
    f.write32(0x10, 1)                                           # ignored: still locked
    f.write32(0x04, 0x45670123)
    f.write32(0x04, 0xCDEF89AB)
    m.run(seconds=0.001)
    assert m.r32(0x08001000) == 0xFFFFFFFF and f.regs[0x0C] & 0x04
    m = chip(with_regs(STR), r0=0x08001000, r1=0x1234)
    m.load_flash(struct.pack("<I", 0xFFFF), 0x1000)
    f = m.bus.get("FLASH")
    f.locked, f.regs[0x10] = False, 1
    m.run(seconds=0.001)
    assert m.r32(0x08001000) == 0xFFFF and "without an erase" in m.violations()[0]["text"]


#: bits of the vendor's n32g45x.h (RCC_AHBPCLKEN_*, RCC_APB2PCLKEN_*, RCC_APB1PCLKEN_*)
@pytest.mark.parametrize("name, reg, bit", [
    ("DMA1", 0x14, 0), ("ADC1", 0x14, 12), ("ADC4", 0x14, 15), ("QSPI", 0x14, 17), ("AFIO", 0x18, 0), ("GPIOA", 0x18, 2),
    ("GPIOB", 0x18, 3), ("GPIOC", 0x18, 4), ("TIM1", 0x18, 11), ("TIM8", 0x18, 13), ("USART1", 0x18, 14),
    ("UART6", 0x18, 17), ("I2C3", 0x18, 19), ("TIM2", 0x1C, 0), ("TIM5", 0x1C, 3), ("USART2", 0x1C, 17),
    ("UART4", 0x1C, 19), ("UART5", 0x1C, 20), ("I2C1", 0x1C, 21), ("I2C2", 0x1C, 22), ("PWR", 0x1C, 28),
    ("DAC", 0x1C, 29)])
def test_clock_bits(name, reg, bit):
    m = chip()
    gate, rcc = m.bus.gate, m.bus.get("RCC")
    rcc.regs.update({0x14: 0, 0x18: 0, 0x1C: 0})
    assert not gate.enabled(name)
    rcc.write32(reg, 1 << bit)
    assert gate.enabled(name) and [n for n in gate.off if gate.enabled(n)] == [name]


def test_the_bit_band_alias_of_a_peripheral_needs_its_clock():
    m = chip(with_regs(STR), r0=0x42000000 + 0x7408 * 32, r1=1)
    m.run(seconds=0.001)
    assert m.bus.get("DAC").regs.get(8, 0) == 0 and kinds(m)[0] == ("clock", True)


def test_a_made_up_status_is_listed():
    m = chip()
    p = m.bus.get("TSC")
    m.bus.get("RCC").write32(APB1EN, 1 << 10)
    for _ in range(p._poll.threshold + 1 if hasattr(p, "_poll") else 400):
        p.read32(0x1C)
    assert ("unmodelled", False) in kinds(m)


def test_a_strict_board_has_the_memory_of_its_part(b2500_image):
    from marsemu.emulator import Emulator
    m = Emulator(b2500_image, profile="b2500-v3", strict=True).machine
    assert m.sram_size == 144 * 1024 and not m.is_ram(0x60000000, 4)
    assert m.bus.get("USART1").strict_rx and m.bus.get("UART5").strict_rx
    with pytest.raises(Exception):
        m.read(0x60000000, 4)
    m = Emulator(b2500_image, profile="venus3", strict=True).machine
    assert m.is_ram(0x603FFFFC, 4) and m.read(0x603FFFFC, 4) == b"\0" * 4


def test_the_b2500_knows_the_baud_rates_of_its_lines(b2500_image):
    from marsemu.plant.b2500 import B2500
    b = B2500(b2500_image, extension_packs=1, control_kwargs=dict(profile="b2500-v3", strict=True, fc41d_uart="USART1"))
    try:
        assert b.control.machine.bus.get("UART5").line_baud == 9600
        assert b.control.machine.bus.get("USART1").line_baud == 115200
    finally:
        b.close()


@pytest.mark.parametrize("reg, value", [(0x20, 0x0100), (0x44, 0), (0x00, 0)])
def test_each_part_of_the_reference_timer_counts(b2500_bench, reg, value):
    plant = b2500_bench().plant
    m = plant.m
    enable(m)
    m.bus.get("RCC").regs.update({APB2EN: 1 << 3 | 1 << 13, APB1EN: 1})
    m.bus.get("GPIOB").regs.update({0x00: 0x11444444, 0x0C: 0xC0})
    for t in (plant.tim8, plant.tim2):
        t.regs.update({0x00: 1, 0x20: 0x1100, 0x44: 0x8000})
    plant.tim8.regs[reg] = value
    plant._read_refs()
    assert not plant.pv[0].enabled and plant.pv[1].enabled


@pytest.mark.parametrize("mode, ok", [(0x5050, True), (0x6060, False), (0x5060, False)])
def test_references_forced_to_a_level_need_no_running_counter(b2500_bench, mode, ok):
    plant = b2500_bench().plant
    m = plant.m
    enable(m)
    m.bus.get("RCC").regs.update({APB2EN: 1 << 3 | 1 << 13, APB1EN: 1})
    m.bus.get("GPIOB").regs.update({0x00: 0x11444444, 0x0C: 0xC0})
    plant.tim8.regs.update({0x00: 0, 0x1C: mode, 0x20: 0x1100, 0x44: 0x8000})
    plant._read_refs()
    assert plant.pv[0].enabled is ok


def test_the_wifi_modules_chip_shares_the_bus_code():
    from marsemu.bk7231n.machine import Arm9Machine
    from marsemu.core.bus import PollResolver
    m = Arm9Machine(hz=120_000_000, flash_size=0x10000, ram=[(0x400000, 0x10000)], windows=[(0x800000, 0x10000)])
    p, off = m.bus.route(0x800010)
    p.write32(off, 5)
    assert [p.read32(off) for _ in range(PollResolver.threshold)][0] == 5
