"""Strict mode of the STM32G4 and STM32F0 (marsemu.core.strict, marsemu.periph.stm32)."""
import struct

import pytest

from marsemu.core.machine import Machine
from marsemu.core.strict import enable
from marsemu.periph import stm32

SPIN = b"\xfe\xe7"
RCC, PWR, FLASH = 0x40021000, 0x40007000, 0x40022000
LDR, STR, STRH = b"\x02\x68", b"\x01\x60", b"\x01\x80"          # ldr r2, [r0]; str r1, [r0]; strh r1, [r0]


def with_regs(op):
    """r0 and r1 from 0x08000100 (Thumb-1 only), then ``op``."""
    # ldr r3, [pc, #4]; ldr r0, [r3]; ldr r1, [r3, #4]; b over the literal
    return struct.pack("<4HI", 0x4B01, 0x6818, 0x6859, 0xE001, 0x08000100) + op + SPIN


def chip(soc="g4", code=SPIN, r0=0, r1=0, seed=0, strict=True):
    g4 = soc == "g4"
    m = Machine(hz=170_000_000 if g4 else 48_000_000, flash_size=(512 if g4 else 128) * 1024, sram_size=(128 if g4 else 16) * 1024)
    (stm32.build_g4 if g4 else stm32.build_f0)(m, uid=bytes(12), flash_kb=512 if g4 else 128)
    m.bus.get("RCC").hse_hz = 8_000_000
    image = bytearray(b"\xff" * 0x400)
    struct.pack_into("<16I", image, 0, 0x20003000, 0x08000201, *[0x08000301] * 14)
    struct.pack_into("<2I", image, 0x100, r0, r1)
    image[0x200:0x200 + len(code)] = code
    image[0x300:0x302] = SPIN
    m.load_flash(bytes(image))
    if strict:
        enable(m, seed)
        m.pins = None                # wired without a set-up: the pins have tests of their own (test_pins.py)
    m.reset()
    return m


def texts(m, notes=False):
    return [v["text"] for v in m.violations() if notes or not v["note"]]


def clocks(m, *regs):
    """Turn on everything in these enable registers."""
    for off in regs:
        m.bus.write(RCC + off, 0xFFFFFFFF)


def g4():
    m = chip()
    clocks(m, 0x48, 0x4C, 0x58, 0x60)
    return m


# -- memory
@pytest.mark.parametrize("soc, addr", [("g4", 0x20020000), ("g4", 0x10008000), ("g4", 0x08080000), ("g4", 0x30000000),
                                       ("f0", 0x20004000), ("f0", 0x10000000), ("f0", 0x08020000)])
@pytest.mark.parametrize("op", [LDR, STR])
def test_memory_that_is_not_there_is_a_bus_error(soc, addr, op):
    m = chip(soc, with_regs(op), r0=addr)
    m.run(seconds=0.001)
    assert m.fault and "bus error" in m.fault and [v["kind"] for v in m.violations()] == ["memory"]


def test_the_ccm_is_the_end_of_the_sram():
    m = chip(code=with_regs(STR), r0=0x10000010, r1=0x12345678)
    m.run(seconds=0.001)
    assert m.r32(0x20018010) == m.r32(0x10000010) == 0x12345678 and texts(m) == []


def test_ram_holds_other_things_at_each_power_on():
    a, b, c = chip(), chip(seed=1), chip()
    assert a.read(0x20000000, 64) == c.read(0x20000000, 64) != b.read(0x20000000, 64)


# -- the Cortex-M0
def test_a_cortex_m0_reads_no_unaligned_words():
    for soc, faults in (("f0", True), ("g4", False)):
        m = chip(soc, with_regs(LDR), r0=0x20000002)
        m.run(seconds=0.001)
        assert bool(m.fault) is faults, soc


def test_the_sram_at_address_0_brings_its_vectors():
    m = chip("f0")
    clocks(m, 0x18)
    m.w32(0x2000003C, 0x08000301)
    m.bus.write(0x40010000, 3)                                  # SYSCFG CFGR1.MEM_MODE
    assert m.nvic.vtor == 0x20000000 and m.r32(0x3C) == 0x08000301
    m.bus.write(0x40010000, 0)
    assert m.nvic.vtor == m.boot_vtor and m.r32(0) == 0x20003000


def remapped(code=SPIN, r0=0, r1=0):
    """An F0 with a copy of its vectors in the SRAM, and the SysTick's there at 0x08000340."""
    m = chip("f0", code, r0, r1)
    clocks(m, 0x18)
    m.load_flash(SPIN, 0x340)
    m.write(0x20000000, m.read(0x08000000, 0x40))
    m.w32(0x2000003C, 0x08000341)
    return m


def test_the_sram_at_address_0_is_ram():
    m = remapped()
    for on in (3, 0):
        m.bus.write(0x40010000, on)
        assert m.is_ram(0x3000, 0x20) is bool(on) and m.is_ram(0x20003000, 0x20)
        assert not m.is_ram(0x4000, 4)


def test_the_instructions_at_address_0_are_checked_where_they_are():
    from unicorn.arm_const import UC_ARM_REG_PC, UC_ARM_REG_R0
    for on, sram, flash in ((3, b"\x00\xbf", LDR), (3, LDR, b"\x00\xbf"), (0, b"\x00\xbf", LDR)):
        m = remapped()
        m.write(0x20000400, sram + SPIN)
        m.load_flash(flash + SPIN, 0x400)
        m.bus.write(0x40010000, 3)
        m.bus.write(0x40010000, on)
        m.rw(UC_ARM_REG_R0, 2)
        m.rw(UC_ARM_REG_PC, 0x401)
        m.run(cycles=50)
        assert bool(m.fault) is ((sram if on else flash) == LDR)


def test_code_in_the_sram_at_address_0_runs_on_during_an_erase():
    from unicorn.arm_const import UC_ARM_REG_PC, UC_ARM_REG_R3
    for on, pc in ((3, 0x20000400), (3, 0x400), (0, 0x400)):
        m = remapped()
        code = with_regs(STR + b"\x01\x33\xfd\xe7")[:-2]           # FLASH_CR = PER | STRT; 1: adds r3, #1; b 1b
        m.write(0x20000400, code)
        m.load_flash(code, 0x400)
        m.load_flash(struct.pack("<2I", FLASH + 0x10, 0x42), 0x100)
        for reg, v in ((RCC, 1), (0x40010000, on), (FLASH + 4, 0x45670123), (FLASH + 4, 0xCDEF89AB), (FLASH + 0x10, 2),
                       (FLASH + 0x14, 0x08010000)):
            m.bus.write(reg, v)
        m.rw(UC_ARM_REG_PC, pc | 1)
        m.run(seconds=0.01)
        assert texts(m) == [] and (m.rr(UC_ARM_REG_R3) > 0x08000200) is bool(on)


def test_an_interrupt_that_waits_takes_the_new_vectors():
    from unicorn.arm_const import UC_ARM_REG_PRIMASK
    code = with_regs(STR + b"\x62\xb6")                         # CFGR1 = 3; cpsie i
    for waits in (True, False):
        m = remapped(code, r0=0x40010000, r1=3)
        m.install_unmask_exits(m.flash_bytes(), m.flash_base)
        m.rw(UC_ARM_REG_PRIMASK, 1)
        if waits:
            m.nvic.set_pending(15)
        m.run(cycles=100)
        if not waits:
            m.nvic.set_pending(15)
            m.run(cycles=100)
        assert m.pc == 0x08000340


def test_a_cortex_m0_has_no_fpu_to_turn_on():
    for soc in ("f0", "g4"):
        m = chip(soc, with_regs(STR + b"\x00\xee\x10\x0a"), r0=0xE000ED88, r1=0xF << 20)       # vmov s0, r0
        m.run(seconds=0.001)
        assert bool(m.fault) is (soc == "f0") and m.bus.read(0xE000ED88) == (0 if soc == "f0" else 0xF << 20)


# -- clocks and resets
@pytest.mark.parametrize("soc, name, addr, en, bit", [
    ("g4", "USART1", 0x40013800, 0x60, 14), ("g4", "GPIOB", 0x48000404, 0x4C, 1), ("f0", "USART2", 0x40004408, 0x1C, 17),
    ("f0", "GPIOF", 0x48001404, 0x14, 22)])
def test_a_block_without_a_clock_takes_nothing(soc, name, addr, en, bit):
    for on in (0, 1 << bit):
        m = chip(soc, with_regs(STR), r0=addr, r1=1)
        m.bus.write(RCC + en, on)
        m.run(seconds=0.001)
        m.bus.write(RCC + en, 1 << bit)
        assert m.bus.read(addr) & 1 == bool(on)
        assert [t.split(":")[0] for t in texts(m, True)] == ([] if on else [name])


def test_the_reset_registers_reset():
    m = g4()
    m.bus.write(0x4000440C, 1234)
    m.bus.write(RCC + 0x38, 1 << 17)                            # APB1RSTR1.USART2RST
    m.bus.write(RCC + 0x38, 0)
    assert m.bus.read(0x4000440C) == 0


def start_pll(m, n=85, ws=4, boost=True):
    w = m.bus.write
    w(RCC + 0x58, 1 << 28)
    if boost:
        w(PWR + 0x80, 0)
    w(RCC, 1 << 16 | 0x500)
    m.run(seconds=0.003)
    w(RCC + 0x0C, 3 | 1 << 4 | n << 8 | 1 << 24)                # HSE / 2 * n / 2
    w(RCC, 1 << 24 | 1 << 16 | 0x500)
    m.run(seconds=0.001)
    w(FLASH, 0x40600 | ws)
    w(RCC + 0x08, 3)
    m.run(seconds=0.0001)


def test_the_f0_has_its_pll_divider_in_two_registers():
    m = chip("f0")
    m.bus.get("RCC").hse_hz = 16_000_000
    w, r = m.bus.write, m.bus.read
    w(RCC, 1 << 16 | 0x83)
    m.run(seconds=0.003)
    w(RCC + 0x2C, 1)                                            # HSE / 2
    assert r(RCC + 4) == 1 << 17
    cfg = 1 << 17 | 2 << 15 | 4 << 18                           # * 6
    w(RCC + 4, cfg)
    w(FLASH, 0x11)
    w(RCC, 1 << 24 | 1 << 16 | 0x83)
    m.run(seconds=0.001)
    w(RCC + 4, cfg | 2)
    m.run(seconds=0.6)
    assert m.bus.get("RCC").clocks() == (48e6,) * 4 and texts(m) == []
    m = chip("f0")
    m.bus.write(RCC + 0x2C, 3)
    m.bus.write(RCC + 4, 0)
    assert m.bus.read(RCC + 0x2C) == 2


@pytest.mark.parametrize("off, value, text", [
    (PWR + 0x80, 0x100, "150 MHz"), (PWR, 0x400, "26 MHz"), (RCC + 0x38, 1 << 28, "150 MHz")])
def test_the_voltage_range_can_not_drop_at_170_mhz(off, value, text):
    m = chip()
    start_pll(m)
    m.bus.write(PWR, 0x200)
    m.bus.write(PWR + 0x80, 0)
    assert texts(m) == []
    m.bus.write(off, value)
    assert text in texts(m)[0]


def test_the_f0_needs_its_wait_state():
    m = chip("f0")
    w = m.bus.write
    w(RCC, 1 << 16 | 0x83)
    m.run(seconds=0.003)
    w(RCC + 4, 1 << 16 | 4 << 18)
    w(FLASH, 0x11)
    w(RCC, 1 << 24 | 1 << 16 | 0x83)
    m.run(seconds=0.001)
    w(RCC + 4, 1 << 16 | 4 << 18 | 2)
    m.run(seconds=0.001)
    assert m.bus.get("RCC").clocks()[0] == 48e6 and texts(m) == []
    w(FLASH, 0x10)
    assert texts(m) == ["0 flash wait states at 48 MHz: the chip needs 1 to read the flash correctly"]


def test_the_g4_at_170_mhz():
    m = chip()
    start_pll(m)
    assert m.bus.get("RCC").clocks() == (170e6,) * 4 and texts(m) == []


@pytest.mark.parametrize("kw, text", [({"ws": 1}, "wait states"), ({"boost": False}, "150 MHz"),
                                      ({"n": 80}, "marsemu runs at 170 MHz"), ({"n": 100}, "400 MHz")])
def test_a_wrong_g4_clock_is_told(kw, text):
    m = chip()
    start_pll(m, **kw)
    m.run(seconds=0.5)                                          # time to set it up
    assert any(text in t for t in texts(m)), texts(m)


# -- flash
def unlock(m):
    m.bus.write(FLASH + (8 if m.bus.get("RCC").PART == "stm32g4" else 4), 0x45670123)
    m.bus.write(FLASH + (8 if m.bus.get("RCC").PART == "stm32g4" else 4), 0xCDEF89AB)


def test_the_g4_programs_doublewords():
    # str r1, [r0]; str r1, [r0, #4]
    m = chip(code=with_regs(b"\x01\x60\x41\x60"), r0=0x08001000, r1=0x11223344)
    unlock(m)
    m.bus.write(FLASH + 0x14, 1)
    m.run(seconds=0.001)
    assert m.r32(0x08001000) == m.r32(0x08001004) == 0x11223344 and texts(m) == []


@pytest.mark.parametrize("op, off, flag", [(STR, 4, 5), (STRH, 0, 6)])
def test_the_g4_refuses_other_stores(op, off, flag):
    m = chip(code=with_regs(op), r0=0x08001000 + off, r1=0x11223344)
    unlock(m)
    m.bus.write(FLASH + 0x14, 1)
    m.run(seconds=0.001)
    assert m.r32(0x08001000 + off) == 0xFFFFFFFF and m.bus.read(FLASH + 0x10) == 1 << flag and len(texts(m)) == 1


def test_the_otp_area_takes_a_doubleword_once():
    two = b"\x01\x60\x41\x60"                                 # str r1, [r0]; str r1, [r0, #4]
    for old, new in ((b"\xff" * 8, 0x11223344), (b"\xff" * 7 + b"\xfe", 0), (bytes(8), 0x11223344)):
        m = chip(code=with_regs(two), r0=0x1FFF7008, r1=new)
        assert m.read(0x1FFF7000, 0x400) == b"\xff" * 0x400
        if old != b"\xff" * 8:
            m.write(0x1FFF7008, old)
        unlock(m)
        m.bus.write(FLASH + 0x14, 1)
        m.run(seconds=0.001)
        blank = old == b"\xff" * 8
        assert m.read(0x1FFF7008, 8) == (struct.pack("<2I", new, new) if blank else old)
        assert m.bus.read(FLASH + 0x10) == (0 if blank else 1 << 3) and len(texts(m)) == (not blank)


def test_the_otp_area_needs_the_program_bit_and_whole_doublewords():
    for pg, op, flag in ((0, STR, 7), (1, STRH, 6)):
        m = chip(code=with_regs(op), r0=0x1FFF7000, r1=0)
        unlock(m)
        m.bus.write(FLASH + 0x14, pg)
        m.run(seconds=0.001)
        assert m.r32(0x1FFF7000) == 0xFFFFFFFF and m.bus.read(FLASH + 0x10) == 1 << flag and len(texts(m)) == 1


def test_a_power_cut_tears_the_otp_area_only():
    m = chip(code=with_regs(b"\x01\x60\x41\x60"), r0=0x1FFF7000, r1=0)
    unlock(m)
    m.bus.write(FLASH + 0x14, 1)
    before = m.flash_bytes()
    m.run(seconds=20e-6)
    assert m.bus.get("FLASH").tear() and m.flash_bytes() == before
    assert m.read(0x1FFF7000, 8) not in (bytes(8), b"\xff" * 8)


def test_the_f0_flash_works_without_flitfen():
    m = chip("f0")
    m.bus.write(RCC + 0x14, 4)                                  # AHBENR: the bit is for sleep mode
    unlock(m)
    assert not m.bus.get("FLASH").locked and texts(m, True) == []


def test_the_f0_programs_halfwords():
    m = chip("f0", with_regs(STRH), r0=0x08001000, r1=0x3344)
    unlock(m)
    m.bus.write(FLASH + 0x10, 1)
    m.run(seconds=0.001)
    assert m.r32(0x08001000) == 0xFFFF3344 and texts(m) == []


def test_a_locked_flash_stays_as_it_is():
    m = chip(code=with_regs(STR), r0=0x08001000, r1=0)
    m.run(seconds=0.001)
    assert m.r32(0x08001000) == 0xFFFFFFFF and len(texts(m)) == 1


# -- HRTIM
def test_the_dll_calibration_ends():
    m = g4()
    m.bus.write(0x40016BCC, 3)
    assert not m.bus.read(0x40016B88) & 1 << 16
    m.run(cycles=4096)
    assert m.bus.read(0x40016B88) & 1 << 16
    m.bus.write(0x40016B8C, 1 << 16)
    assert not m.bus.read(0x40016B88) & 1 << 16


# -- serial ports
def test_a_uart_keeps_its_rate_while_it_is_on():
    m = g4()
    m.bus.write(0x4000440C, 1476)
    m.bus.write(0x40004400, 0xD)
    m.bus.write(0x4000440C, 100)
    assert m.bus.read(0x4000440C) == 1476 and "while it is on" in texts(m)[0]


def test_the_uart_clock_and_frame():
    m = g4()
    u = m.bus.get("USART2")
    m.bus.write(RCC + 0x88, 2 << 2)                             # HSI16
    m.bus.write(0x4000442C, 1)                                  # / 2
    m.bus.write(0x4000440C, 80)
    m.bus.write(0x40004400, 1 << 12 | 1 << 10 | 0xD)            # 8 data bits and parity
    assert u.baud() == 100_000 and u.frame_bits() == 11


# -- DMA
def uart_dma(m, request):
    m.w32(0x20000000, 0x44434241)
    sent = []
    m.bus.get("USART2").on_tx = lambda t, d: sent.append(d)
    w = m.bus.write
    w(0x4000440C, 1476)
    w(0x40004408, 1 << 7)
    w(0x40004400, 0xD)
    w(0x40020800, request)                                      # DMAMUX channel 0: DMA1 channel 1
    w(0x40020010, 0x40004428)
    w(0x40020014, 0x20000000)
    w(0x4002000C, 4)
    w(0x40020008, 1 << 7 | 1 << 4 | 1)
    m.run(seconds=0.002)


def test_dmamux_leads_the_requests_to_the_channel():
    m = g4()
    uart_dma(m, 27)
    assert m.bus.read(0x4002000C) == 0 and texts(m) == []
    m = g4()
    uart_dma(m, 26)
    assert m.bus.read(0x4002000C) == 4 and "gets the requests of USART2_RX" in texts(m)[0]


def test_a_dma_channel_keeps_its_set_up_while_it_is_on():
    m = g4()
    m.bus.write(0x40020008, 1)
    m.bus.write(0x4002000C, 7)
    assert m.bus.read(0x4002000C) == 0 and "while the channel is on" in texts(m)[0]


@pytest.mark.parametrize("ccm, ok", [(0x10000000, False), (0x20018000, True)])
@pytest.mark.parametrize("to_uart", [True, False])
def test_the_dma_reads_the_ccm_only_behind_the_sram(ccm, ok, to_uart):
    m = g4()
    m.w32(ccm, 0x44434241)
    w = m.bus.write
    w(0x4000440C, 1476)
    w(0x40004408, 1 << 7)
    w(0x40004400, 0xD)
    w(0x40020800, 27)                                           # USART2_TX
    w(0x40020010, 0x40004428 if to_uart else ccm)
    w(0x40020014, ccm if to_uart else 0x20000000)
    w(0x4002000C, 4)
    w(0x40020008, 0x91 if to_uart else 0x40C1)
    m.run(seconds=0.002)
    assert bool(m.bus.read(0x40020000) & 8) is not ok and len(texts(m)) == (not ok)     # TEIF


# -- ADC
ADC1, CR = 0x50000000, 0x50000008


def test_an_adc_starts_in_the_order_of_the_manual():
    m = g4()
    m.bus.write(0x50000308, 3 << 16)                            # HCLK / 4
    m.bus.write(CR, 0)
    m.bus.write(CR, 1 << 28)
    m.run(cycles=170 * 21)
    m.bus.write(CR, 1 << 31 | 1 << 28)
    assert m.bus.read(CR) >> 31
    m.run(cycles=116 * 4 + 100)
    assert not m.bus.read(CR) >> 31
    m.bus.write(CR, 1 << 28 | 1)
    assert not m.bus.read(ADC1) & 1
    m.run(cycles=200)
    assert m.bus.read(ADC1) & 1 and texts(m, True) == []


def test_an_adc_stays_off_if_it_is_enabled_right_after_its_calibration():
    for cycles in (8, 16):                                      # 4 clocks of HCLK / 4
        m = g4()
        m.bus.write(0x50000308, 3 << 16)
        m.bus.write(CR, 0)
        m.bus.write(CR, 1 << 28)
        m.run(cycles=170 * 21)
        m.bus.write(CR, 1 << 31 | 1 << 28)
        while m.bus.read(CR) >> 31:
            m.run(cycles=1)
        m.run(cycles=cycles)
        m.bus.write(CR, 1 << 28 | 1)
        assert m.bus.read(CR) & 1 == (cycles == 16) == (texts(m, True) == []) and texts(m) == []
        m.run(cycles=8)
        m.bus.write(CR, 1 << 28 | 1)                            # as the HAL: again until it is ready
        m.run(cycles=200)
        assert m.bus.read(ADC1) & 1


@pytest.mark.parametrize("ccr, cr, text", [
    (0, (0, 1 << 28), "without a clock"), (3 << 16, (0,), "regulator is off"), (1 << 16, (0, 1 << 28), "at most 60 MHz")])
def test_an_adc_that_can_not_start(ccr, cr, text):
    m = g4()
    m.bus.write(0x50000308, ccr)
    for v in cr:
        m.bus.write(CR, v)
    m.run(cycles=170 * 21)
    m.bus.write(CR, cr[-1] | 1)
    m.run(cycles=2000)
    assert not m.bus.read(ADC1) & 1 and text in texts(m)[0]


@pytest.mark.parametrize("off", [0x30, 0x34, 0x38, 0x3C])
def test_the_sequence_stays_during_conversions(off):
    m = g4()
    adc = m.bus.get("ADC1")
    adc.regs[8] = 1 << 28 | 5
    m.bus.write(ADC1 + off, 1)
    assert "changed while conversions run" in texts(m)[0]


# -- I2C, SPI, RTC, FDCAN
def test_i2c_must_be_on():
    m = g4()
    m.bus.write(0x40005404, 1 << 13 | 1 << 16 | 0xA0)
    assert "CR1.PE" in texts(m)[0]


@pytest.mark.parametrize("sel, hz", [(0, 85e6), (1, 170e6), (2, 16e6)])
def test_i2c4_has_its_clock_from_ccipr2(sel, hz):
    m = g4()
    m.bus.write(RCC + 0x5C, 2)
    m.bus.write(RCC + 0x08, 4 << 8)                             # PCLK1 = HCLK / 2
    m.bus.write(RCC + 0x88, 0x3 << 30)
    m.bus.write(RCC + 0x9C, sel)
    m.bus.write(0x40008410, 0x00300F38)
    assert m.bus.get("I2C4").bus_hz() == pytest.approx(hz / (0x39 + 0x10))


SPI, SPI_ON = 0x40013000, 0x344                                 # SSM, SSI, SPE, MSTR


def spi(m):
    class Dev:
        got = []

        def xfer(self, b):
            self.got.append(b)
            return b ^ 0xFF
    d = m.bus.get("SPI1").device = Dev()
    d.got = []
    return d.got


def test_spi_data_wait_in_the_fifo_until_it_is_on():
    m = g4()
    got = spi(m)
    m.bus.write(SPI + 4, 0x700)                                 # 8 bits
    m.bus.write(SPI, SPI_ON & ~0x40)
    sr = []
    for b in (1, 2, 3):
        m.bus.write(SPI + 0xC, b)
        sr.append(m.bus.read(SPI + 8))
    assert sr == [2 | 1 << 11, 2 | 2 << 11, 3 << 11] and got == []          # TXE, FTLVL
    assert texts(m) == [] and "wait in its FIFO" in texts(m, True)[0]
    m.bus.write(SPI + 0xC, 4)
    assert "more data than its FIFO holds" in texts(m)[0]
    m.bus.write(SPI, SPI_ON)
    assert got == [1, 2, 3] and m.bus.read(SPI + 8) == 3 and m.bus.read(SPI + 0xC) == 3 ^ 0xFF


def test_an_spi_slave_may_load_its_answer():
    m = g4()
    got = spi(m)
    m.bus.write(SPI + 4, 0xF00)                                 # 16 bits
    m.bus.write(SPI, 0x40)
    m.bus.write(SPI + 0xC, 0x1234)
    assert got == [] and texts(m) == [] and m.bus.read(SPI + 8) == 2 | 2 << 11


def test_the_calibration_interrupts_as_the_master_not_as_a_fault():
    m = g4()
    common = m.bus.get("HRTIM_Common")
    common.write32(0x10, 1 << 16)
    common.write32(0x4C, 1)
    m.run(seconds=0.0001)
    assert (m.nvic.pending[16 + 67], m.nvic.pending[16 + 73]) == (1, 0)


@pytest.mark.parametrize("cr1", [0x40, 0x344])
@pytest.mark.parametrize("n", [2, 8])
def test_the_dma_fills_the_fifo_of_an_spi_slave(cr1, n):
    m = g4()
    got = spi(m)
    w, dma = m.bus.write, 0x40020000
    m.write(0x20001000, bytes(range(1, 9)))
    w(SPI + 4, 0x702)                                           # 8 bits, TXDMAEN
    w(SPI, cr1)
    w(0x40020800, 11)                                           # DMAMUX: SPI1_TX
    for off, v in ((0x10, SPI + 0xC), (0x14, 0x20001000), (0xC, n), (8, 0x93)):
        w(dma + off, v)
    m.run(seconds=0.15)
    if cr1 == 0x40:
        fits = min(n, 3)
        assert got == [] and m.bus.read(dma + 0xC) == n - fits and bool(m.bus.read(dma) & 2) == (n == fits)
        assert m.bus.read(SPI + 8) >> 11 & 3 == fits and texts(m) == []
        w(SPI, 0x344)
        m.run(seconds=0.001)
    assert got == list(range(1, n + 1)) and m.bus.read(dma + 0xC) == 0 and m.bus.read(dma) & 2 and texts(m) == []


def test_an_empty_spi_interrupts_as_soon_as_it_may():
    m = g4()
    spi(m)
    m.bus.write(SPI, SPI_ON)
    assert not m.nvic.pending[16 + 35]
    m.bus.write(SPI + 4, 0x780)                                 # TXEIE
    assert m.nvic.pending[16 + 35]


def test_nobody_acknowledges_an_address_without_a_device():
    m = g4()
    m.bus.write(0x40005410, 0x30A0A7FB)
    m.bus.write(0x40005400, 1)
    m.bus.write(0x40005404, 1 << 25 | 1 << 13 | 1 << 16 | 0xA0)
    assert m.bus.read(0x40005418) & 0x10 and texts(m) == [] and "0x50" in texts(m, True)[0]


def test_the_rtc_is_locked():
    m = g4()
    w, rtc = m.bus.write, 0x40002800
    w(rtc + 0x10, 0x7F00FF)
    w(PWR, 0x300)
    w(rtc + 0x10, 0x7F00FF)
    w(rtc + 0x24, 0xCA)
    w(rtc + 0x24, 0x53)
    w(rtc + 0x0C, 0x80)                                         # no RTCCLK
    told = texts(m)
    assert len(told) == 3 and "PWR DBP" in told[0] and "RTC_WPR" in told[1] and "without a clock" in told[2]


def test_fdcan_is_set_up_in_init_mode_only():
    m = g4()
    w, can = m.bus.write, 0x40006400
    w(can + 0x18, 1)
    w(can + 0x1C, 0x01020304)
    assert "INIT and CCE" in texts(m)[0]
    w(can + 0x18, 3)
    w(can + 0x1C, 0x01020304)
    assert m.bus.read(can + 0x1C) == 0x01020304
    w(can + 0xCC, 1)
    w(can + 0x18, 0)
    assert "CCCR.INIT" in texts(m)[1] and "kernel clock" in texts(m)[2]


def test_shipped_boards_are_strict_by_default():
    from marsemu.emulator import Emulator
    from tests.test_debug_options import image
    for profile in ("venus", "aux-g4", "ct00x"):
        assert Emulator(image(SPIN), profile=profile).machine.strict


def lost(m):
    """Whether each report about a serial port is a note."""
    return [v["note"] for v in m.violations() if v["kind"] == "uart"]


def losing(irq=0):
    m = g4()
    m.bus.write(0x4000440C, 1476)
    m.bus.write(0x40004400, 0xD | irq)
    m.bus.get("USART2").inject(b"abc")
    m.run(seconds=0.001)
    return m


@pytest.mark.parametrize("irq", [0, 0x20])
def test_bytes_lost_before_the_receiver_is_set_up_are_a_note(irq):
    m = losing(irq)
    assert m.bus.read(0x4000441C) & 8 and lost(m) == [not irq]


@pytest.mark.parametrize("off, value", [(0x00, 0x2D), (0x08, 0x40)])
def test_a_firmware_that_begins_to_receive_loses_no_more(off, value):
    m = losing()
    m.bus.write(0x40004400 + off, value)
    m.run(seconds=1.2)
    assert lost(m) == [True]
    m.bus.get("USART2").inject(b"abc")
    m.run(seconds=0.001)
    assert lost(m)[-1] is False


def test_a_firmware_that_never_reads_its_uart_is_told():
    m = losing()
    m.run(seconds=1.0)
    assert lost(m) == [False]
    m = g4()                                                    # the same if the bytes come late
    m.bus.write(0x4000440C, 1476)
    m.bus.write(0x40004400, 0xD)
    m.run(seconds=1.1)
    m.bus.get("USART2").inject(b"abc")
    m.run(seconds=0.001)
    assert lost(m) == [False]


def test_a_polling_receiver_has_no_excuse():
    m = losing()
    m.bus.read(0x40004424)
    m.run(seconds=1.0)
    assert lost(m) == [False]


def test_old_bytes_read_before_the_start_are_no_polling():
    m = losing()
    m.bus.read(0x40004424)
    m.bus.write(0x40004420, 8)                                  # ICR: ORE
    m.bus.write(0x40004400, 0x2D)
    m.run(seconds=1.2)
    assert lost(m) == [True]


def test_turning_the_receiver_off_and_on_buys_no_time():
    m = losing()
    for _ in range(2):
        m.run(seconds=0.6)
        m.bus.write(0x40004400, 0x9)
        m.bus.write(0x40004400, 0xD)
    assert lost(m) == [False]


@pytest.mark.parametrize("n", [1000, 10000])
def test_a_time_out_that_counts_in_ram_takes_its_time_without_a_clock(n):
    """Waiting for a flag of a block without a clock: the counter is on the stack, r2 only a copy."""
    # push {r1}; loop: ldr r3, [sp]; subs r2, r3, #1; str r2, [sp]; cmp r3, #0; beq out; ldr r3, [r0]; cmp r3, #0;
    # beq loop; out: movs r4, #1
    code = struct.pack("<10H", 0xB402, 0x9B00, 0x1E5A, 0x9200, 0x2B00, 0xD002, 0x6803, 0x2B00, 0xD0F7, 0x2401)
    m = chip(code=with_regs(code), r0=0x4001381C, r1=n)
    m.run(cycles=30 * n)
    from unicorn.arm_const import UC_ARM_REG_R4
    assert m.rr(UC_ARM_REG_R4) == 1


def test_the_bootloader_of_the_venus_ce_leaves_usart1_on():
    from marsemu.emulator import Emulator
    code = with_regs(STR).replace(struct.pack("<I", 0x08000100), struct.pack("<I", 0x08002900))
    image = bytearray(b"\xff" * 0x400)
    struct.pack_into("<16I", image, 0, 0x20003000, 0x08002A01, *[0x08002B01] * 14)
    struct.pack_into("<2I", image, 0x100, 0x40013828, 0x41)     # USART1_TDR
    image[0x200:0x200 + len(code)] = code
    image[0x300:0x302] = SPIN
    emu = Emulator(bytes(image), profile="venus")
    assert emu.base == 0x08002800
    emu.run(seconds=0.001)
    m = emu.machine
    assert m.bus.read(RCC + 0x60) == 1 << 14 and [v["note"] for v in m.violations()] == [True]
    assert m.r32(0x08000000) == 0x20020000 and m.r32(0x08000004) == 0x08002A01


def test_the_bootloader_excuses_only_the_port_it_leaves_on():
    m = g4()
    m.bus.get("RCC").left_on = {0x60: 1 << 14}
    for tdr in (0x40013828, 0x40004428):                        # USART1, USART2
        m.bus.write(tdr, 0x41)
    assert [(v["text"].split()[0], v["note"]) for v in m.violations()] == [("USART1", True), ("USART2", False)]


def test_a_power_board_is_as_strict_as_the_control_board():
    from marsemu.emulator import board_kwargs
    assert board_kwargs({"strict": False, "strict_seed": 3, "state_dir": "x"}, {"cpu_speed": 90}, "aux-g4") == {
        "profile": "aux-g4", "strict": False, "strict_seed": 3, "cpu_speed": 90}
    assert board_kwargs({"strict": False}, {"strict": True}, "aux-g4")["strict"]
    assert board_kwargs(None, None, "aux-g4") == {"profile": "aux-g4"}
