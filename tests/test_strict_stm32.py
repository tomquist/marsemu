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


# -- I2C, SPI, RTC, FDCAN
def test_i2c_and_spi_must_be_on():
    m = g4()
    m.bus.write(0x40005404, 1 << 13 | 1 << 16 | 0xA0)
    m.bus.write(0x4001300C, 1)
    assert "CR1.PE" in texts(m)[0] and "SPE" in texts(m)[1]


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


@pytest.mark.parametrize("irq", [0, 0x20])
def test_bytes_lost_before_the_receiver_is_set_up_are_a_note(irq):
    m = g4()
    m.bus.write(0x4000440C, 1476)
    m.bus.write(0x40004400, 0xD | irq)
    m.bus.get("USART2").inject(b"abc")
    m.run(seconds=0.001)
    assert m.bus.read(0x4000441C) & 8 and [v["note"] for v in m.violations()] == [not irq]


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


def test_a_power_board_is_as_strict_as_the_control_board():
    from marsemu.emulator import board_kwargs
    assert board_kwargs({"strict": False, "strict_seed": 3, "state_dir": "x"}, {"cpi": 2}, "aux-g4") == {
        "profile": "aux-g4", "strict": False, "strict_seed": 3, "cpi": 2}
    assert board_kwargs({"strict": False}, {"strict": True}, "aux-g4")["strict"]
    assert board_kwargs(None, None, "aux-g4") == {"profile": "aux-g4"}
