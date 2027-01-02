"""The N32G45x's ADC, DMA, DAC and USART where the vendor manual states a rule, without firmware."""
import struct

import pytest

from marsemu.core.strict import AHBEN, APB1EN, APB2EN, enable
from test_periph_io import ADC_ON, ADC_SW, RAM, SPI1_DAT, dma_setup, g4, n32, pass_time

ADC_DMA = 1 << 8
P2M, M2P = 0x580 | 1, 0x90 | 1          # 16 bits into memory; bytes to a peripheral
TXEN, RXEN, UEN = 8, 4, 1 << 13


def strict():
    m = n32()
    enable(m)
    m.pins = None                # wired without a set-up: the pins have tests of their own (test_pins.py)
    rcc = m.bus.get("RCC")
    for reg in (AHBEN, APB2EN, APB1EN):
        rcc.write32(reg, 0xFFFFFFFF)
    rcc.regs[0x2C] = 0x3807                                 # ADC clock HCLK/16 = 9 MHz
    return m


def found(m):
    return [(v["kind"], v["note"]) for v in m.violations()]


def us(m, t):
    pass_time(m, m.clock.us_to_cycles(t))


def adc_on(m, name="ADC1", channels=(1,), ctrl2=0):
    """The ADC, ready, for a scan of ``channels``."""
    adc = m.bus.get(name)
    adc.write32(0x04, 0x100)
    adc.write32(0x2C, len(channels) - 1 << 20)
    adc.write32(0x34, sum(c << 5 * i for i, c in enumerate(channels)))
    adc.write32(0x08, ADC_ON | ctrl2)
    us(m, 30)
    return adc


# ------------------------------------------------------------------ ADC
def test_a_sequence_takes_its_sampling_and_conversion_time():
    m = strict()
    adc = adc_on(m, channels=(1, 2, 3, 6, 7))
    adc.write32(0x10, 0x3FFFFFFF)                           # 239.5 clocks on every channel
    adc.write32(0x08, ADC_SW)
    pass_time(m, 5 * 252 * 16 - 1)
    assert adc.read32(0) & 0x12 == 0x10                     # started, not over
    pass_time(m, 1)
    assert adc.read32(0) & 2
    adc.write32(0x5C, 8)                                    # the other table: 601.5
    adc.write32(0x08, ADC_ON)
    adc.write32(0, 0)
    adc.write32(0x08, ADC_SW)
    pass_time(m, 5 * 614 * 16 - 1)
    assert not adc.read32(0) & 2
    pass_time(m, 1)
    assert adc.read32(0) & 2 and m.violations() == []


def test_a_continuous_sequence_repeats_at_its_own_rate():
    m = strict()
    adc = adc_on(m, channels=(1, 2, 3, 6, 7), ctrl2=ADC_DMA)
    adc.write32(0x10, 0x3FFFFFFF)
    d, irqs = dma_setup(m, 1, P2M | 0x20 | 2, 5, adc.base + 0x4C, RAM), []
    d.ch[1].flag = irqs.append
    adc.write32(0x08, ADC_SW | ADC_DMA | 2)
    us(m, 1401)
    assert irqs.count(2) == 10                              # one in 140 us


@pytest.mark.parametrize("make", [n32, strict])
def test_a_polled_continuous_conversion_answers_in_microseconds(make):
    m = make()
    adc = adc_on(m)
    adc.write32(0x08, ADC_SW | 2)
    for _ in range(20):
        us(m, 5)
        assert adc.read32(0) & 2
        adc.read32(0x4C)


def test_a_fast_continuous_sequence_fills_a_buffer_at_its_rate():
    m = n32()
    adc = adc_on(m, ctrl2=ADC_DMA)
    m.bus.get("RCC").regs[0x2C] = 0x3807
    d = dma_setup(m, 1, P2M, 4000, adc.base + 0x4C, RAM)
    adc.write32(0x08, ADC_SW | ADC_DMA | 2)
    us(m, 3001)                                             # 14 clocks at 9 MHz: 1.56 us each
    assert 4000 - d.regs[0x0C] in range(1200, 1931)


def test_a_batch_leaves_a_circular_buffer_where_single_conversions_would():
    m = n32()
    adc = adc_on(m, ctrl2=ADC_DMA)
    m.bus.get("RCC").regs[0x2C] = 0x3807
    d = dma_setup(m, 1, P2M | 0x20, 9, adc.base + 0x4C, RAM)
    adc.write32(0x08, ADC_SW | ADC_DMA | 2)
    cycles = 14 * 16
    pass_time(m, cycles)
    assert d.regs[0x0C] == 8
    n = -(-m.clock.us_to_cycles(1000) // cycles)
    pass_time(m, n * cycles)
    assert (1 + n) % 9 and d.regs[0x0C] == 9 - (1 + n) % 9


def test_clearing_endc_keeps_a_continuous_conversion_at_its_pace():
    m = n32()
    adc = adc_on(m)
    adc.write32(0x08, ADC_SW | 2)
    for _ in range(3):
        us(m, 5)
        assert adc.read32(0) & 2
        adc.write32(0, ~2)


def test_without_scan_mode_only_the_first_injected_channel_converts():
    m = strict()
    adc = adc_on(m)
    adc.values.update({5: 5, 6: 6})
    adc.write32(0x04, 0)
    adc.write32(0x38, 1 << 20 | 5 << 10 | 6 << 15)
    adc.write32(0x08, ADC_ON | 1 << 15 | 7 << 12 | 1 << 21)
    us(m, 100)
    assert adc.read32(0x3C) == 5 and not adc.regs.get(0x40) and found(m) == [("adc", True)]


def test_a_conversion_after_a_stopped_continuous_one_takes_its_full_time():
    m = n32()
    m.bus.get("RCC").regs[0x2C] = 0x3807
    adc = adc_on(m)
    adc.write32(0x10, 0x3FFFFFFF)                           # 28 us
    adc.write32(0x08, ADC_SW | 2)
    us(m, 40)
    adc.write32(0x08, 0)
    adc.write32(0x08, ADC_ON)
    us(m, 30)
    adc.write32(0x08, ADC_SW)
    us(m, 5)
    adc.read32(0x4C)
    us(m, 22)
    assert not adc.read32(0) & 2
    us(m, 2)
    assert adc.read32(0) & 2


def test_only_a_start_converts():
    m = n32()
    adc = m.bus.get("ADC1")
    d = dma_setup(m, 1, P2M | 0x20, 4, adc.base + 0x4C, RAM)
    adc.write32(0x08, ADC_ON | ADC_DMA | 2)                 # powers up
    us(m, 2000)
    adc.write32(0x08, ADC_ON | ADC_DMA)                     # another bit changes with ON
    dma_setup(m, 1, P2M | 0x20, 4, adc.base + 0x4C, RAM)
    us(m, 2000)
    assert d.read32(0) == 0 and not adc.read32(0) & 2
    adc.write32(0x08, ADC_ON | ADC_DMA)                     # ON again
    us(m, 100)
    assert d.regs[0x0C] == 3


def test_scan_mode_and_the_selected_trigger_are_needed():
    m = strict()
    adc = adc_on(m, channels=(1, 2, 3), ctrl2=ADC_DMA)
    d = dma_setup(m, 1, P2M, 6, adc.base + 0x4C, RAM)
    for ctrl2 in (0, 1 << 20, 7 << 17):                     # no trigger enabled; T1_CC1 selected; not enabled
        adc.write32(0x08, ADC_ON | ADC_DMA | ctrl2 | 1 << 22)
        us(m, 100)
        assert d.regs[0x0C] == 6
    assert found(m) == [("adc", False)]
    adc.write32(0x04, 0)
    adc.write32(0x08, ADC_SW | ADC_DMA)
    us(m, 100)
    assert d.regs[0x0C] == 5 and found(m) == [("adc", False), ("adc", True)]


def test_ready_flags_and_the_reset_value_of_ctrl3():
    m = n32()
    adc = m.bus.get("ADC1")
    assert adc.read32(0x58) == 0x43
    adc.write32(0x58, 0x63)
    adc.write32(0x08, ADC_ON)
    assert adc.read32(0x58) == 0x03
    us(m, 21)
    assert adc.read32(0x58) == 0x23
    adc.write32(0x08, 0)
    assert adc.read32(0x58) == 0x43


def test_a_calibration_takes_time_and_leaves_its_factor():
    m = strict()
    adc = adc_on(m)
    adc.write32(0x08, ADC_ON | 4)
    pass_time(m, 82 * 16 - 1)
    assert adc.read32(0x08) & 4 and not adc.read32(0x54)
    pass_time(m, 1)
    assert not adc.read32(0x08) & 4 and adc.read32(0x54) & 0x7F and m.violations() == []
    adc.write32(0x08, ADC_SW | 2)
    adc.write32(0x08, adc.read32(0x08) | 4)                 # while it converts all the time
    us(m, 5000)
    assert adc.read32(0x08) & 4 and found(m) == [("adc", False)]
    adc.write32(0x08, 0)
    assert not adc.read32(0x08) & 4


@pytest.mark.parametrize("cfg2, ctrl3, notes", [
    (0x3807, 0x03, []), (0x3801, 0x03, []), (0x3800, 0x03, [False]), (0x3807, 0x13, [False]),
    (0x3917, 0x13, []), (0x0007, 0x03, [False]), (0x3C07, 0x03, [False])])
def test_the_adc_clocks_are_checked(cfg2, ctrl3, notes):
    m = strict()                                            # HSE is off
    m.bus.get("RCC").regs[0x2C] = cfg2
    adc = adc_on(m)
    adc.write32(0x58, ctrl3)
    adc.write32(0x08, ADC_SW)
    assert [v["note"] for v in m.violations()] == notes


def test_channels_inside_the_chip():
    m = strict()
    a1, a2 = adc_on(m), adc_on(m, "ADC2")
    assert a1.sample(18) == 0 and found(m) == [("adc", False)]          # TEMPEN is off
    for adc in (a1, a2):
        adc.regs[0x08] |= 1 << 23
        assert abs(adc.sample(18) * 3.3 / 4095 - 1.2) < 0.01
    assert abs(30 + (1.32 - a1.sample(16) * 3.3 / 4095) / 0.0041 - 25) < 1
    assert a1.sample(17) == 0 and len(m.violations()) == 2              # VBATMEN is off
    a1.regs[0x58] |= 1 << 11
    assert a1.sample(17) == 2048 and len(m.violations()) == 2


def test_resolution_alignment_and_offset():
    m = n32()
    adc = adc_on(m)
    adc.values[1] = 0xA03
    adc.write32(0x38, 1 << 15)
    adc.write32(0x14, 0x100)

    def result(res, ctrl2, start, reg):
        adc.write32(0x58, res)
        adc.write32(0x08, ADC_ON | ctrl2)
        adc.write32(0x08, start | ctrl2)
        us(m, 10)
        return adc.read32(reg)
    left, inj = 1 << 11, ADC_ON | 1 << 15 | 7 << 12 | 1 << 21
    assert result(3, 0, ADC_SW, 0x4C) == 0xA03 and result(3, left, ADC_SW, 0x4C) == 0xA030
    assert result(1, 0, ADC_SW, 0x4C) == 0xA0 and result(1, left, ADC_SW, 0x4C) == 0xA000
    assert result(3, 0, inj, 0x3C) == 0x903 and result(3, left, inj, 0x3C) == 0x4818
    adc.values[1] = 0x80
    assert result(3, 0, inj, 0x3C) == 0xFF80


def test_the_end_of_an_injected_group_sets_endc_and_the_regular_one_waits():
    m = n32()
    adc = adc_on(m)
    m.bus.get("RCC").regs[0x2C] = 0x3807
    adc.write32(0x38, 2 << 15)
    adc.write32(0x08, ADC_SW)
    pass_time(m, 100)
    adc.write32(0x08, ADC_ON | 1 << 15 | 7 << 12 | 1 << 21)
    pass_time(m, 14 * 16)
    assert adc.read32(0) & 0x46 == 0x46
    adc.write32(0, 0)
    pass_time(m, 99)
    assert not adc.read32(0) & 2
    pass_time(m, 200)
    assert adc.read32(0) & 2


def test_the_watchdog_interrupt_ends_a_scan():
    m = strict()
    adc = adc_on(m, channels=(1, 2, 3), ctrl2=ADC_DMA)
    adc.values[2] = 4000
    adc.write32(0x24, 3000)
    d = dma_setup(m, 1, P2M, 6, adc.base + 0x4C, RAM)
    for ctrl1, left in ((1 << 23 | 0x100, 3), (1 << 23 | 0x140, 4)):
        dma_setup(m, 1, P2M, 6, adc.base + 0x4C, RAM)
        adc.write32(0x04, ctrl1)
        adc.write32(0x08, ADC_SW | ADC_DMA)
        us(m, 100)
        assert d.regs[0x0C] == left
    assert found(m) == [("adc", True)]


def test_modes_that_are_not_modelled_are_listed():
    m = strict()
    m.running = True                                        # as from the CPU
    m.bus.get("ADC1").write32(0x04, 0x100 | 1 << 11)
    m.bus.get("DAC").write32(0, 5)
    assert [e["peripheral"] for e in m.bus.unmodelled()] == ["ADC1", "DAC"]
    assert found(m) == [("unmodelled", True)] * 2


# ------------------------------------------------------------------ DMA
@pytest.mark.parametrize("adc, dma, ch, remap, ok", [
    ("ADC1", "DMA1", 1, None, True), ("ADC1", "DMA1", 5, None, False), ("ADC2", "DMA1", 8, None, True),
    ("ADC2", "DMA2", 2, None, False), ("ADC4", "DMA2", 8, None, True), ("ADC1", "DMA1", 5, 0, True),
    ("ADC2", "DMA1", 5, 39, True), ("ADC2", "DMA1", 8, 0, False)])
def test_a_channel_answers_only_the_requests_mapped_to_it(adc, dma, ch, remap, ok):
    m = strict()
    a, d = adc_on(m, adc, ctrl2=ADC_DMA), m.bus.get(dma)
    if remap is not None:
        d.write32(0xA8, 1)
        d.write32(0x18 + 0x14 * (ch - 1), remap)
    dma_setup(m, ch, P2M, 4, a.base + 0x4C, RAM, dma)
    a.write32(0x08, ADC_SW | ADC_DMA)
    us(m, 100)
    assert (d.ch[ch].ndtx == 3) is ok
    us(m, 100_000)                                          # until then a timer may still be set up to ask
    assert found(m) == ([] if ok else [("dma", False)])


def test_a_request_is_selected_only_with_the_remap_on_which_clears_the_selections():
    m = strict()
    d = m.bus.get("DMA1")
    d.write32(0x18, 39)
    assert not d.read32(0x18) and found(m) == [("dma", False)]
    d.write32(0xA8, 1)
    d.write32(0x18, 39)
    d.write32(0xA8, 1)
    assert d.read32(0x18) == 39
    d.write32(0xA8, 0)
    d.write32(0xA8, 1)
    assert not d.read32(0x18)


def test_the_end_of_a_transfer_disables_the_channel_on_the_n32_only():
    for m, on in ((strict(), 0), (g4(), 1)):
        u, d = m.bus.get("USART1"), m.bus.get("DMA1")
        u.write32(u.O_BRR, 312)
        u.write32(u.O_CR3, 0x80)
        u.write32(u.O_CR1, u.CR1_UE | TXEN)
        dma_setup(m, 4, M2P, 3, u.addr_dat, RAM)
        pass_time(m, 5 * u.byte_cycles())
        assert d.read32(0) & 0x2000 and d.read32(0x44) & 1 == on


def test_a_finished_channel_starts_again_when_it_is_enabled():
    m = strict()
    adc = adc_on(m, ctrl2=ADC_DMA)
    d = dma_setup(m, 1, P2M, 1, adc.base + 0x4C, RAM)
    adc.write32(0x08, ADC_SW | ADC_DMA)
    us(m, 100)
    d.write32(0x0C, 1)
    d.write32(0x08, P2M)                                    # no disable in between
    adc.write32(0x08, ADC_SW | ADC_DMA)
    us(m, 100)
    assert d.regs[0x0C] == 0 and found(m) == [("dma", True)]


def test_registers_are_locked_while_the_channel_is_on():
    m = strict()
    d = dma_setup(m, 1, P2M | 0x20, 4, 0x4002084C, RAM)
    d.write32(0x08, P2M | 0x20 | 2)                         # an interrupt enable: only a note
    assert d.regs[0x08] == P2M | 0x20 | 2 and found(m) == [("dma", True)]
    for off, v in ((0x0C, 9), (0x10, 0x40013804), (0x14, RAM + 64), (0x08, P2M | 2)):
        old = d.regs[off]
        d.write32(off, v)
        assert d.regs[off] == old
    assert found(m) == [("dma", True)] + 4 * [("dma", False)]
    d.write32(0x08, 0)
    d.write32(0x0C, 9)
    assert d.regs[0x0C] == 9
    d = (m := g4()).bus.get("DMA1")
    d.regs[0x08] = 1
    d.write32(0x0C, 9)
    assert d.regs[0x0C] == 9                                # an STM32's stay writable


def test_memory_to_memory_uses_both_sizes_and_increments():
    m = strict()
    m.write(RAM, bytes(range(1, 9)))

    def copy(cfg, n, src=RAM, dst=RAM + 0x100):
        m.write(RAM + 0x100, bytes(16))
        d = dma_setup(m, 1, 0x4001 | cfg, n, src, dst)
        flags = [d.read32(0)]
        for _ in range(2):
            pass_time(m, 2 * n)
            flags.append(d.read32(0))
        d.write32(0x04, 0xF)
        assert flags == [0, 5, 7]
        return m.read(RAM + 0x100, 8)
    assert copy(0xC0, 8) == bytes(range(1, 9))
    assert copy(0xA80, 2) == bytes((1, 2, 3, 4)) * 2        # a fixed source: a fill
    assert copy(0x4C0, 4) == bytes((1, 0, 2, 0, 3, 0, 4, 0))
    assert copy(0x1C0, 4) == bytes((1, 3, 5, 7, 0, 0, 0, 0))
    crc = m.bus.get("CRC")                                  # into a register: the CRC sees every word
    crc.write32(8, 1)
    for w in struct.unpack("<2I", m.read(RAM, 8)):
        crc.write32(0, w)
    want = crc.read32(0)
    crc.write32(8, 1)
    copy(0xA40, 2, dst=crc.base)
    assert crc.read32(0) == want and m.violations() == []


def test_a_byte_wide_read_loses_the_upper_bits():
    m = n32()
    adc = adc_on(m, channels=(1, 2), ctrl2=ADC_DMA)
    adc.values.update({1: 0xA01, 2: 0xB02})
    for inc in (0x80, 0):
        dma_setup(m, 1, 0x401 | inc, 2, adc.base + 0x4C, RAM)
        adc.write32(0x08, ADC_SW | ADC_DMA)
        us(m, 100)
        assert m.read(RAM, 4) == (b"\1\0\2\0" if inc else b"\2\0\2\0")


def test_dma_for_a_block_without_a_model_of_it_and_a_moving_register_are_listed():
    m = strict()
    m.running = True
    dma_setup(m, 2, M2P, 4, 0x4000002C, RAM)                # TIM2_UP to its reload register: modelled
    assert m.bus.unmodelled() == []
    dma_setup(m, 8, M2P, 4, 0x4000002C, RAM)                # no timer asks on channel 8
    assert [(e["peripheral"], e["access"]) for e in m.bus.unmodelled()] == [("TIM2", "DMA")]
    dma_setup(m, 1, P2M | 0x40, 4, 0x4002084C, RAM)
    assert found(m) == [("unmodelled", True), ("dma", False)]


def test_only_the_data_register_gives_data():
    m = strict()
    m.running = True
    adc = adc_on(m, ctrl2=ADC_DMA)
    d = dma_setup(m, 1, P2M, 4, adc.base + 0x50, RAM)       # DIFSEL, next to DAT
    adc.write32(0x08, ADC_SW | ADC_DMA)
    us(m, 100)
    assert d.regs[0x0C] == 4 and found(m) == [("unmodelled", True)]


@pytest.mark.parametrize("make", [n32, g4])
def test_the_low_bits_of_an_address_are_ignored(make):
    m = make()
    m.write(RAM, bytes(range(8)))
    dma_setup(m, 1, 0x4001 | 0x5C0, 2, RAM + 5, RAM + 0x101)    # memory to memory, 16 bits
    pass_time(m, 100)
    assert m.read(RAM + 0x100, 6) == bytes((4, 5, 6, 7, 0, 0))
    ch = m.bus.get("DMA1").ch[2]
    dma_setup(m, 2, 0x580, 4, 0x40013804, RAM + 0x201)
    ch.dma.regs[ch.off] |= 1
    ch.total = 4
    ch.push(0x1234)
    ch.push_many([0x5678, 0x9ABC])
    assert m.read(RAM + 0x200, 6) == bytes((0x34, 0x12, 0x78, 0x56, 0xBC, 0x9A))


def test_a_reset_of_the_dma_leaves_what_it_has_handed_over():
    m = strict()
    u, out = uart(m, ctrl3=0x80)
    m.write(RAM, b"abcdef")
    d = dma_setup(m, 4, M2P, 6, u.addr_dat, RAM)
    pass_time(m, 9 * u.byte_cycles() // 2)
    assert d.read32(0) & 0x2000
    d.reset()
    d.regs[0x4C] = u.addr_dat
    d.write32(0x44, M2P)
    pass_time(m, 3 * u.byte_cycles())
    assert out == [b"abcdef"] and m.violations() == []


def test_a_clear_of_only_the_global_flag_is_a_note():
    m = strict()
    d = m.bus.get("DMA1")
    d.ch[1].flag(2)
    d.write32(0x04, 3)
    assert m.violations() == []
    d.ch[1].flag(2)
    d.write32(0x04, 1)
    assert found(m) == [("dma", True)]


def test_the_last_item_is_written_before_it_has_been_sent():
    m = strict()
    spi, d = m.bus.get("SPI1"), m.bus.get("DMA1")
    spi.write32(0x00, 0x344)
    spi.write32(0x04, 2)
    fc = spi.frame_cycles()
    dma_setup(m, 3, M2P, 10, SPI1_DAT, RAM)
    pass_time(m, 8 * fc)
    assert d.read32(0) & 0x200 and spi.read32(0x08) & 0x80
    dma_setup(m, 3, M2P, 10, SPI1_DAT, RAM)                 # the next block goes behind it
    pass_time(m, 11 * fc)
    assert spi.read32(0x08) & 0x80
    pass_time(m, fc)
    assert not spi.read32(0x08) & 0x80
    u, out = uart(m, ctrl3=0x80)
    dma_setup(m, 4, M2P, 10, u.addr_dat, RAM)
    pass_time(m, 8 * u.byte_cycles())
    assert d.read32(0) & 0x2000 and not u.read32(0) & u.TC and out == []
    dma_setup(m, 4, M2P, 3, u.addr_dat, RAM)
    pass_time(m, 5 * u.byte_cycles())
    assert [len(x) for x in out] == [10, 3] and u.read32(0) & u.TC and m.violations() == []


# ------------------------------------------------------------------ USART
def uart(m, ctrl1=UEN | TXEN | RXEN, ctrl3=0, baud=115200):
    u, out = m.bus.get("USART1"), []
    u.tx_listeners.append(out.append)
    u.write32(u.O_BRR, u.pclk() // baud)
    u.write32(u.O_CR3, ctrl3)
    u.write32(u.O_CR1, ctrl1)
    u.read32(0)
    return u, out


def test_transmit_dma_waits_for_its_request_bit():
    m = strict()
    u, out = uart(m)
    m.write(RAM, b"abc")
    dma_setup(m, 4, M2P, 3, u.addr_dat, RAM)
    us(m, 50_000)
    assert out == [] and m.violations() == [] and u.read32(0) & u.TC
    us(m, 60_000)
    assert found(m) == [("dma", False)]
    u.write32(u.O_CR3, 0x80)
    pass_time(m, 3 * u.byte_cycles())
    assert out == [b"abc"]


def test_error_flags_and_tc_need_a_read_of_the_status_first():
    m = n32()
    u, _ = uart(m)
    u.regs[0] = 0xF8
    u.read32(4)
    assert u.regs[0] == 0xD8                                # only RXDNE
    u.read32(0)
    u.regs[0] |= 1                                          # comes after that read
    u.read32(4)
    assert u.regs[0] == 0xC1
    u.reset()
    u.write32(4, 0x55)
    assert u.regs[0] & 0x40                                 # TXC from the reset is still there
    pass_time(m, u.byte_cycles())
    u.read32(0)
    u.write32(4, 0x55)
    assert not u.regs[0] & 0x40


@pytest.mark.parametrize("off, want", [(TXEN, [0x11 ^ 0xA5]), (UEN, [0x11])])
@pytest.mark.parametrize("dma", [False, True])
def test_switching_the_transmitter_off_cuts_what_it_sends(off, want, dma):
    m = strict()
    u, out = uart(m, ctrl3=0x80)
    m.write(RAM, b"\x11\x22\x33")
    if dma:
        dma_setup(m, 4, M2P, 3, u.addr_dat, RAM)
    else:
        u.write32(4, 0x11)
        u.write32(4, 0x22)
    pass_time(m, u.byte_cycles() // 2)
    u.write32(u.O_CR1, (UEN | TXEN | RXEN) & ~off)
    pass_time(m, 10 * u.byte_cycles())
    assert list(b"".join(out)) == want and found(m) == [("uart", False)]
    assert not m.bus.get("DMA1").read32(0) & 0x2000


def test_receive_dma_takes_a_waiting_byte_and_leaves_what_comes_after_its_end():
    m = strict()
    u, _ = uart(m)
    u.inject(b"x")
    pass_time(m, 2 * u.byte_cycles())
    u.write32(u.O_CR3, 0x41)                                # DMARXEN, ERRIEN
    d = dma_setup(m, 5, 0x81, 2, u.addr_dat, RAM)
    assert d.ch[5].ndtx == 1 and not u.regs[0] & u.RXNE
    u.inject(b"abc")
    pass_time(m, 5 * u.byte_cycles())
    assert m.read(RAM, 2) == b"xa" and u.regs[4] == ord("b") and u.regs[0] & 0x28 == 0x28
    assert u.level() == {"USART1": True}
    assert m.nvic.pending[16 + 37]


def test_receive_dma_enabled_in_the_usart_last_takes_a_waiting_byte():
    m = strict()
    u, _ = uart(m)
    d = dma_setup(m, 5, 0x81, 2, u.addr_dat, RAM)
    u.inject(b"x")
    pass_time(m, 2 * u.byte_cycles())
    assert u.regs[0] & u.RXNE and d.ch[5].ndtx == 2
    u.write32(u.O_CR3, 0x40)
    assert m.read(RAM, 1) == b"x" and d.ch[5].ndtx == 1 and not u.regs[0] & u.RXNE


def test_a_dma_block_goes_on_the_line_behind_the_one_before():
    m = strict()
    u, out = uart(m, ctrl3=0x80)
    bc = u.byte_cycles()
    dma_setup(m, 4, M2P, 10, u.addr_dat, RAM)
    pass_time(m, 8 * bc)                                    # complete, two frames to go
    dma_setup(m, 4, M2P, 3, u.addr_dat, RAM)
    pass_time(m, 5 * bc - 1)
    assert [len(x) for x in out] == [10]
    pass_time(m, 1)
    assert [len(x) for x in out] == [10, 3]


def test_the_frame_format_counts():
    m = strict()
    u, out = uart(m)
    u.line_baud = 115200
    bc = u.byte_cycles()
    u.regs[0x10] = 2 << 12
    assert u.byte_cycles() == pytest.approx(bc * 1.1, abs=1)
    u._tx(b"a")
    assert out == [b"a"] and m.violations() == []
    u.regs[u.O_CR1] |= 0x1400                               # 8E1, stop 2
    assert u.byte_cycles() == pytest.approx(bc * 1.2, abs=1)
    u._tx(b"ac")                                            # even parity: 1 looks like a stop bit, 0 does not
    assert out[1] == b"a" and found(m) == [("uart", False)]


def test_the_baud_rate_must_fit_better_than_3_33_percent():
    m = strict()
    u, _ = uart(m, baud=9600)
    u.line_baud = 9600
    for brr, ok in ((0x1D4C, True), (int(0x1D4C * 1.031) | 1, True), (int(0x1D4C * 1.037) | 1, False)):
        brr = brr * u.pclk() // 72_000_000 | 1
        u.regs[u.O_BRR] = brr
        u._line(b"a")
        assert (found(m) == []) is ok
    m = strict()
    u, _ = uart(m)
    u.regs[u.O_BRR] = 5                                     # below 1, whatever the other end wants
    assert u._line(b"a") != b"a" and found(m) == [("uart", False)]
    u.regs[u.O_BRR] = 0xFFFF
    assert u.baud() == u.pclk() // 0xFFFF
    u.write32(u.O_BRR, 0x271)                               # while it is on
    assert found(m) == [("uart", False), ("uart", True)]


# ------------------------------------------------------------------ DAC
def test_the_dac_output_waits_for_its_trigger():
    m = strict()
    dac = m.bus.get("DAC")
    dac.write32(0x00, 0x00010001)
    dac.write32(0x08, 0x123)
    dac.write32(0x24, 0x45606780)
    assert (dac.read32(0x2C), dac.read32(0x30)) == (0x678, 0x456)
    dac.write32(0x00, 0x007F007F)                           # software trigger on both
    dac.write32(0x08, 0x111)
    dac.write32(0x1C, 0x22)
    assert (dac.read32(0x2C), dac.read32(0x30)) == (0x678, 0x456)
    dac.write32(0x04, 1)
    assert (dac.read32(0x2C), dac.read32(0x30), dac.read32(0x04)) == (0x111, 0x456, 0)
    dac.write32(0x04, 2)
    assert dac.read32(0x30) == 0x220 and m.violations() == []


def test_the_b2500_outputs_follow_the_dac_only_with_its_trigger(b2500_bench):
    p = b2500_bench().plant
    p.dac.write32(0x00, 0x007F007F)
    p.dac.write32(0x08, 610 + 339)
    p._read_refs()
    assert p.out[0].i_lim < 0.1
    p.dac.write32(0x04, 1)
    p._read_refs()
    assert p.out[0].i_lim == pytest.approx(2.015, abs=0.01)
    assert p.m.bus.get("UART5").line_baud == 9600


# ------------------------------------------------------------------ CPU
def test_a_store_that_ends_a_slice_is_not_done_twice():
    # r0 = USART1 ; r2 = 0 ; loop: adds r2,#1 ; str r2,[r0,#4] ; b loop - with events at every distance
    m = n32({}, {0x400: struct.pack("<6HI", 0x4802, 0x2200, 0x3201, 0x6042, 0xE7FC, 0xBF00, 0x40013800)})
    u, got = m.bus.get("USART1"), []
    u.write32 = lambda off, v: (got.append(v), m.stall(50))

    def tick(k=1):
        m.clock.after(20 + k % 97, lambda: tick(k + 1))
    tick()
    m.run(cycles=100_000)
    assert len(got) > 500 and got == list(range(1, len(got) + 1))


# ------------------------------------------------------------------ the blocks together
@pytest.mark.parametrize("disable", [False, True])
@pytest.mark.parametrize("dma, ch, paddr, kind", [
    ("DMA1", 3, 0x40000034, ("unmodelled", True)),          # TIM2_CCDAT1, but TIM2_UP is on channel 2
    ("DMA2", 3, 0x40007408, ("unmodelled", True)),          # the DAC's own request, on the line of TIM6_UP
    ("DMA1", 2, 0x40013804, ("dma", False))])               # USART1_DAT on the line of USART3_TX
def test_a_channel_that_nobody_asks_is_listed(dma, ch, paddr, kind, disable):
    m = strict()
    m.running = True
    m.bus.get("TIM2").write32(0x0C, 0x100)                  # asks on DMA1 channel 2 only
    if ch == 2:
        m.bus.get("TIM2").write32(0x0C, 0)
    d = dma_setup(m, ch, M2P, 4, paddr, RAM, dma)
    us(m, 1000)
    assert found(m) == []
    if disable:
        d.write32(0x08 + 0x14 * (ch - 1), 0)
    else:
        us(m, 100_000)
    assert found(m) == [kind]


@pytest.mark.parametrize("late", [False, True])
def test_a_timer_sets_the_pace_of_a_uart(late):
    m = strict()
    u, out = uart(m)
    t = m.bus.get("TIM2")
    t.write32(0x2C, 49_999)
    if not late:
        t.write32(0x0C, 0x100)
    m.write(RAM, b"abcd")
    dma_setup(m, 2, M2P & ~0x20, 4, u.addr_dat, RAM)        # TIM2_UP
    t.write32(0x0C, 0x100)
    t.write32(0x00, 1)
    pass_time(m, 125_000)
    assert out == [b"a", b"b"]
    us(m, 100_000)
    assert b"".join(out) == b"abcd" and found(m) == []


def test_a_timer_whose_dma_writes_it_still_triggers_the_adc():
    m = strict()
    adc, t, at = adc_on(m), m.bus.get("TIM3"), []
    adc.provider = lambda name, ch: at.append(m.clock.cycles - start)
    t.write32(0x2C, 9999)
    t.write32(0x04, 2 << 4)
    t.write32(0x0C, 0x100)
    dma_setup(m, 3, M2P | 0x20 | 0x500, 4, t.base + 0x34, RAM)
    adc.write32(0x08, 1 | 1 << 20 | 4 << 17)                # T3_TRGO
    t.write32(0x00, 1)
    start = m.clock.cycles
    pass_time(m, 45_000)
    assert at == [10_000, 20_000, 30_000, 40_000]


def test_dma_goes_on_after_a_reset_of_the_peripheral_alone():
    m = strict()
    rcc = m.bus.get("RCC")
    u = m.bus.get("USART1")
    dma_setup(m, 5, 0x81, 4, u.addr_dat, RAM)               # before the firmware's DeInit and Init
    rcc.write32(0x0C, 1 << 14)
    rcc.write32(0x0C, 0)
    uart(m, ctrl3=0x40)
    u.inject(b"ABCD")
    pass_time(m, 6 * u.byte_cycles())
    assert m.read(RAM, 4) == b"ABCD"
    spi, got = m.bus.get("SPI1"), []
    spi.device = type("Dev", (), {"xfer": lambda self, b: got.append(b) or b})()
    dma_setup(m, 3, M2P, 4, SPI1_DAT, RAM)
    rcc.write32(0x0C, 1 << 12)
    rcc.write32(0x0C, 0)
    spi.write32(0x00, 0x344)
    spi.write32(0x04, 2)
    assert bytes(got) == b"ABCD"
    pass_time(m, spi.frame_cycles())
    rcc.write32(0x0C, 1 << 12)                              # in the middle of the pass
    rcc.write32(0x0C, 0)
    pass_time(m, 10 * spi.frame_cycles())
    assert spi.read32(0x08) == 2 and found(m) == []         # nothing of it arrives any more
