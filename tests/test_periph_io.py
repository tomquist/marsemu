"""The DMA, ADC, SPI and USART models on their registers, without firmware."""
import struct

import pytest

from marsemu.core.machine import Machine
from marsemu.periph import n32g45x, stm32

BASE = 0x08000000
RAM = 0x20001000
DMA1, SPI1_DAT = 0x40020000, 0x4001300C


def n32(vectors: dict = None, code: dict = None) -> Machine:
    """An N32G45x whose main program counts in r4; ``vectors`` and ``code`` give
    handlers by exception number and their code by offset."""
    m = Machine()
    n32g45x.build(m)
    vt = [0x20008000, BASE + 0x401] + [0] * 78
    for exc, off in (vectors or {}).items():
        vt[exc] = BASE + off | 1
    img = bytearray(b"\xff" * 0x1000)
    img[0:320] = struct.pack("<80I", *vt)
    img[0x400:0x406] = struct.pack("<3H", 0x2400, 0x3401, 0xE7FD)       # movs r4,#0 ; adds r4,#1 ; b .-2
    for off, c in (code or {}).items():
        img[off:off + len(c)] = c
    m.load_flash(bytes(img))
    m.reset()
    return m


def g4() -> Machine:
    m = Machine(hz=170_000_000, sram_size=128 * 1024)
    stm32.build_g4(m, uid=bytes(12))
    return m


def pass_time(m: Machine, cycles: int) -> None:
    """Let ``cycles`` go by without a CPU, firing each event at its time."""
    end = m.clock.cycles + cycles
    while (t := m.clock.next_deadline()) is not None and t <= end:
        m.clock.cycles = max(t, m.clock.cycles)
        m.clock.run_due()
    m.clock.cycles = end


def dma_setup(m: Machine, ch: int, cfg: int, count: int, periph: int, mem: int, dma: str = "DMA1"):
    d = m.bus.get(dma)
    off = 0x08 + 0x14 * (ch - 1)
    d.write32(off, 0)
    for i, v in ((4, count), (8, periph), (12, mem), (0, cfg)):
        d.write32(off + i, v)
    return d


# ------------------------------------------------------------------ DMA flags
def test_dma_global_clear_takes_all_flags_of_its_channel():
    for m in (n32(), g4()):
        d = m.bus.get("DMA1")
        for ch in (1, 3):
            d.ch[ch].flag(0x2 | 0x4)
        assert d.read32(0) == 0x707
        d.write32(0x04, 0x1)                               # channel 1: global
        assert d.read32(0) == 0x700
        d.write32(0x04, 0x200)                             # channel 3: TC only
        assert d.read32(0) == 0x500
        d.write32(0x04, 0x400)                             # ... HT: the global flag goes with the last one
        assert d.read32(0) == 0


def test_dma_handler_that_clears_only_the_global_flag_runs_once():
    # ldr r0,=INTCLR ; movs r1,#1 ; str r1,[r0] ; bx lr
    handler = struct.pack("<4HI", 0x4801, 0x2101, 0x6001, 0x4770, DMA1 + 4)
    m = n32({16 + 11: 0x500}, {0x500: handler})
    m.bus.write(0xE000E100, 1 << 11)                       # NVIC: DMA1 channel 1
    d = m.bus.get("DMA1")
    d.write32(0x08, 0x2)                                   # TCIE
    d.ch[1].flag(0x2)
    m.run(cycles=20_000)
    assert m.nvic.irq_count[16 + 11] == 1 and m.reg("r4") > 4000


# ------------------------------------------------------------------ memory to peripheral
def test_circular_uart_transmit_goes_on_until_the_channel_is_disabled():
    for m in (n32(), g4()):
        u, d = m.bus.get("USART1"), m.bus.get("DMA1")
        sent = []
        u.tx_listeners.append(sent.append)
        m.write(RAM, b"abcd")
        u.read32(u.O_STS)                                  # or TC stays set (see test_manual_adc.py)
        dma_setup(m, 4, 0x80 | 0x20 | 0x10 | 1, 4, u.addr_dat, RAM)
        half = 2 * u.byte_cycles()
        pass_time(m, half)
        assert d.read32(0) == 0x5000 and d.read32(0x08 + 0x3C + 4) == 2     # half way: HT, two items left
        m.write(RAM, b"AB")                                # refill the half that has been sent
        pass_time(m, half)
        assert d.read32(0) == 0x7000
        assert not u.read32(u.O_STS) & u.TC                # the line never goes idle
        m.write(RAM + 2, b"CD")
        pass_time(m, 4 * half)
        assert b"".join(sent) == b"abcd" + 2 * b"ABCD"
        d.write32(0x08 + 0x3C, 0)
        d.write32(0x04, 0xF000)
        pass_time(m, 10 * half)
        assert b"".join(sent) == b"abcd" + 2 * b"ABCD" and d.read32(0) == 0
        assert u.read32(u.O_STS) & u.TC


def test_dma_transmit_raises_half_then_complete_and_nothing_after_a_disable():
    m = n32()
    u, d = m.bus.get("USART1"), m.bus.get("DMA1")
    dma_setup(m, 4, 0x80 | 0x10 | 1, 100, u.addr_dat, RAM)
    pass_time(m, 60 * u.byte_cycles())
    assert d.read32(0) == 0x5000
    pass_time(m, 40 * u.byte_cycles())
    assert d.read32(0) == 0x7000
    d.write32(0x04, 0xF000)
    dma_setup(m, 4, 0x80 | 0x10 | 1, 100, u.addr_dat, RAM)
    d.write32(0x08 + 0x3C, 0)
    pass_time(m, 200 * u.byte_cycles())
    assert d.read32(0) == 0
    dma_setup(m, 4, 0x80 | 0x10 | 1, 100, u.addr_dat, RAM)
    d.reset()
    pass_time(m, 200 * u.byte_cycles())
    assert d.read32(0) == 0


def test_circular_dma_to_a_peripheral_without_a_bus_time_is_paced():
    m = n32()
    i2c, d = m.bus.get("I2C1"), m.bus.get("DMA1")
    passes = []
    i2c.dma_from_memory = lambda ch, data: passes.append(len(data)) or 0
    dma_setup(m, 6, 0x80 | 0x20 | 0x10 | 1, 4, i2c.base + 0x10, RAM)
    pass_time(m, m.clock.us_to_cycles(1000))
    assert 10 < len(passes) < 100 and set(passes) == {2}


def test_spi_dma_receives_what_the_transmit_channel_clocks_in():
    """Full duplex with a channel pair, in both orders of enabling the channels
    and with the SPI's request bits set before or after them."""
    rx, tx = (2, 0x80 | 2 | 1, 4, SPI1_DAT, RAM + 0x100), (3, 0x80 | 0x10 | 1, 4, SPI1_DAT, RAM)
    for order in ((rx, tx), (tx, rx)):
        for requests_first in (True, False):
            m = n32()
            spi, d = m.bus.get("SPI1"), m.bus.get("DMA1")
            spi.device = n32g45x.SpiNorFlash(m, size=4096)
            m.write(RAM, b"\x9f\0\0\0")
            spi.write32(0x00, 3 << 3)                      # clock / 16
            if requests_first:
                spi.write32(0x04, 3)
            for ch in order:
                dma_setup(m, *ch)
            if not requests_first:
                pass_time(m, 10_000)
                assert d.read32(0) == 0 and d.read32(0x08 + 0x28 + 4) == 4  # waits for TDMAEN
                spi.write32(0x04, 1)
                spi.write32(0x04, 3)
            pass_time(m, 4 * 8 * 16 - 1)
            assert not d.read32(0) & 0x20                  # (the transmit channel wrote its last item earlier)
            pass_time(m, 1)
            assert d.read32(0) == 0x770
            assert m.read(RAM + 0x100, 4) == b"\xff\xef\x40\x16"
            assert m.nvic.pending[16 + 12]                 # the receive channel's interrupt
            assert not spi.read32(0x08) & 1                # DMA took the data


def test_spi_transmit_dma_alone_leaves_the_first_byte_in_dat():
    m = n32()
    spi = m.bus.get("SPI1")
    spi.device = n32g45x.SpiNorFlash(m, size=4096)
    m.write(RAM, b"\x9f\0")
    spi.write32(0x04, 2)
    d = dma_setup(m, 3, 0x80 | 0x10 | 1, 2, SPI1_DAT, RAM)
    pass_time(m, spi.frame_cycles() * 2)
    # nobody read the first byte: it stays, the second is lost (OVER; reference manual, 21.3.7)
    assert d.read32(0) == 0x700 and spi.read32(0x08) & 0x41 == 0x41 and spi.read32(0x0C) == 0xFF


# ------------------------------------------------------------------ N32G45x ADC
ADC_ON, ADC_SW = 1, 1 | 1 << 20 | 7 << 17 | 1 << 22         # software start as the vendor library does it


def test_adc_end_of_conversion_interrupts_once_per_start():
    # ldr r0,=ADC1_DAT ; ldr r5,[r0] ; bx lr ; nop
    handler = struct.pack("<4HI", 0x4801, 0x6805, 0x4770, 0xBF00, 0x4002084C)
    m = n32({16 + 18: 0x500}, {0x500: handler})
    m.bus.write(0xE000E100, 1 << 18)
    adc = m.bus.get("ADC1")
    adc.values[3] = 1234
    adc.write32(0x34, 3)                                   # one conversion, channel 3
    adc.write32(0x04, 0x20)                                # ENDCIEN
    for n in (1, 2):
        adc.write32(0x08, ADC_SW)
        m.run(cycles=5000)
        assert m.nvic.irq_count[16 + 18] == n and m.reg("r5") == 1234
        assert not adc.read32(0) & 2


def test_adc_injected_end_and_shared_vector():
    m = n32()
    m.bus.get("ADC4").write32(0x04, 0x80)                  # JENDCIEN
    m.bus.get("ADC4").write32(0x08, 1 | 1 << 21)
    pass_time(m, 5000)
    assert m.nvic.pending[16 + 47] and [src() for src in m.level_sources[16 + 47]] == [False, True]
    m.bus.get("ADC4").write32(0, ~0x4)
    assert not any(src() for src in m.level_sources[16 + 47])


def test_adc_with_dma_does_not_hold_its_interrupt():
    """The DMA's read of DAT clears ENDC: with both enabled no interrupt storm."""
    m = n32()
    adc = m.bus.get("ADC1")
    adc.write32(0x04, 0x20)
    adc.write32(0x08, 1 | 1 << 8)
    dma_setup(m, 1, 0x80 | 0x20 | 0x500 | 1, 4, adc.base + 0x4C, RAM)
    adc.write32(0x08, ADC_SW | 1 << 8)
    pass_time(m, 5000)
    assert m.read(RAM, 2) == (2048).to_bytes(2, "little")
    assert not adc.read32(0) & 2 and not m.nvic.pending[16 + 18]


def test_adc_analog_watchdog():
    m = n32()
    adc = m.bus.get("ADC1")
    adc.values.update({1: 500, 2: 3000})
    adc.write32(0x2C, 1 << 20)
    adc.write32(0x34, 1 | 2 << 5)                          # channels 1, 2

    def flagged(ctrl1, low, high, start=ADC_SW):
        adc.write32(0x00, 0)
        m.nvic.pending[16 + 18] = False
        for off, v in ((0x04, ctrl1), (0x28, low), (0x24, high), (0x08, start)):
            adc.write32(off, v)
        pass_time(m, 5000)
        assert bool(m.nvic.pending[16 + 18]) == bool(adc.read32(0) & 1)
        return bool(adc.read32(0) & 1)
    every, single = 1 << 23 | 0x140, 1 << 23 | 1 << 9 | 0x140       # with scan mode
    assert not flagged(every, 500, 3000)                   # on the limits is inside
    assert flagged(every, 501, 3000) and flagged(every, 500, 2999)
    assert flagged(single | 2, 500, 2999) and not flagged(single | 1, 500, 2999)
    assert not flagged(0x40, 501, 2999)                    # off
    adc.write32(0x38, 2 << 15)                             # injected: channel 2
    inj = 1 | 1 << 21
    assert not flagged(every, 0, 2999, inj) and flagged(1 << 22 | 0x40, 0, 2999, inj)


def test_n32_adc_converts_on_timer_events():
    """TIM3's TRGO at its updates, TIM2 CC2 at the compare value, and an injected group on TIM4's TRGO."""
    m = n32()
    adc = m.bus.get("ADC1")
    at = []
    adc.provider = lambda name, ch: at.append((m.clock.cycles, ch))

    def start(tim, *regs):
        t = m.bus.get(tim)
        for off, v in ((0x28, 9), (0x2C, 99)) + regs + ((0x14, 1), (0x00, 1)):       # UDGN loads the prescaler
            t.write32(off, v)
        return t, m.clock.cycles
    adc.write32(0x34, 5)
    adc.write32(0x08, 1 | 1 << 20 | 4 << 17)               # EXTRTRIG, T3_TRGO
    t3, t0 = start("TIM3")
    pass_time(m, 3000)
    assert at == []                                        # TRGO is still "reset"
    t3.write32(0x04, 2 << 4)
    pass_time(m, 3000)
    assert at == [(t0 + k * 1000, 5) for k in (4, 5, 6)]
    pass_time(m, 500)
    t3.write32(0x00, 0)
    pass_time(m, 5000)
    assert len(at) == 3

    at.clear()
    adc.write32(0x08, 1 | 1 << 20 | 3 << 17)               # T2_CC2
    assert t3.adcs == []
    t2, t0 = start("TIM2", (0x38, 30))
    pass_time(m, 2500)
    assert at == [(t0 + 300 + k * 1000, 5) for k in range(3)]
    t2.write32(0x38, 100)                                  # beyond the period: no match
    pass_time(m, 3000)
    assert len(at) == 3

    at.clear()
    adc.write32(0x38, 7 << 15)
    adc.write32(0x08, 1 | 1 << 15 | 5 << 12)               # EXTJTRIG, T4_TRGO
    t4, t0 = start("TIM4", (0x04, 2 << 4))
    pass_time(m, 2000)
    assert at == [(t0 + 1000, 7), (t0 + 2000, 7)] and adc.read32(0) & 4
    adc.reset()
    pass_time(m, 5000)
    assert len(at) == 2


def test_n32_adc_trigger_fills_a_dma_buffer_at_the_timers_rate():
    m = n32()
    adc, tim = m.bus.get("ADC3"), m.bus.get("TIM8")
    tim.write32(0x2C, 999)
    tim.write32(0x04, 2 << 4)
    tim.write32(0x00, 1)
    adc.write32(0x08, 1 | 1 << 8 | 1 << 20 | 4 << 17)      # T8_TRGO
    d = dma_setup(m, 5, 0x80 | 0x500 | 1, 3, adc.base + 0x4C, RAM, "DMA2")
    pass_time(m, 2999)
    assert d.read32(0x08 + 0x50 + 4) == 1                  # nothing before the first trigger
    pass_time(m, 1 + 14)                                   # the trigger, and a conversion
    assert d.read32(0) >> 16 & 2


# ------------------------------------------------------------------ USART receive
def _receiver(m, strict, cr1_extra=0):
    u = m.bus.get("USART1")
    u.strict_rx = strict
    u.write32(u.O_CR1, u.CR1_UE | u.CR1_RE | 0x20 | cr1_extra)
    u.inject(b"ABCD")
    pass_time(m, 10 * u.byte_cycles())
    return u


def _read_all(m, u):
    out = b""
    while u.read32(u.O_STS) & u.RXNE:
        out += bytes([u.read32(u.O_RDR) & 0xFF])
        pass_time(m, u.byte_cycles())
    return out


def test_unread_uart_bytes_wait_and_are_counted():
    u = _receiver(m := n32(), strict=False)
    assert u.rx_overruns == 1 and not u.read32(u.O_STS) & u.ORE
    pass_time(m, 50 * u.byte_cycles())
    assert u.rx_overruns == 1                              # once per byte
    assert _read_all(m, u) == b"ABCD" and u.rx_overruns == 1


def test_strict_uart_loses_unread_bytes_and_sets_ore():
    for m in (n32(), g4()):
        u = _receiver(m, strict=True)
        assert u.rx_overruns == 3 and u.read32(u.O_STS) & u.ORE and not u.rx
        assert any(u.level().values())
        if u.O_RDR != u.O_TDR:
            u.write32(u.O_ICR, 0x8)                        # ORECF
        assert _read_all(m, u) == b"A" and not u.read32(u.O_STS) & u.ORE
        u.inject(b"EF")
        pass_time(m, u.byte_cycles())
        assert u.read32(u.O_RDR) == ord("E")               # and it goes on
    u = _receiver(m := g4(), strict=True, cr1_extra=1 << 29)
    assert u.rx_overruns == 0 and _read_all(m, u) == b"ABCD"   # FIFO mode: bytes wait


def _conversions(tim, sel, *regs):
    """An N32 whose ADC1 converts on event ``sel`` of ``tim`` (period 1000), without a timer interrupt."""
    m = n32()
    adc, t, at = m.bus.get("ADC1"), m.bus.get(tim), []
    adc.provider = lambda name, ch: at.append(m.clock.cycles)
    adc.write32(0x34, 5)
    adc.write32(0x08, 1 | 1 << 20 | sel << 17)
    for off, v in ((0x2C, 999), *regs):
        t.write32(off, v)
    t.write32(0x00, t.regs.get(0x00, 0) | 1)
    t0 = m.clock.cycles
    return m, t, lambda: [c - t0 for c in at]


def test_n32_adc_trigger_follows_a_change_while_the_timer_runs():
    trgo = (0x04, 2 << 4)
    m, t, at = _conversions("TIM3", 4, trgo)
    pass_time(m, 1500)
    t.write32(0x28, 9)                                     # prescaler: from the next update
    pass_time(m, 21_000)
    assert at() == [1000, 2000, 12_000, 22_000]

    m, t, at = _conversions("TIM3", 4, trgo, (0x00, 0x80))
    pass_time(m, 1500)
    t.write32(0x2C, 1999)                                  # preloaded reload value
    pass_time(m, 5000)
    assert at() == [1000, 2000, 4000, 6000]

    m, t, at = _conversions("TIM3", 4, trgo)
    pass_time(m, 500)
    t.write32(0x2C, 99)                                    # already past it: once around the counter
    pass_time(m, 65_536)
    assert at() == [65_536 + k * 100 for k in range(6)]


def test_n32_adc_compare_trigger_takes_a_preloaded_value_at_the_update():
    m, t, at = _conversions("TIM2", 3, (0x18, 0x08 << 8), (0x38, 500), (0x14, 1))
    pass_time(m, 2600)
    t.write32(0x38, 700)                                   # this period's match has passed
    pass_time(m, 2400)
    assert at() == [500, 1500, 2500, 3700, 4700]
    t.write32(0x38, 5000)                                  # out of range from the next update on
    pass_time(m, 2000)
    assert at()[5:] == [5700]
    t.write32(0x38, 300)                                   # and back
    pass_time(m, 2000)
    assert at()[6:] == [8300]


def test_n32_adc_trigger_in_one_pulse_mode_comes_once():
    for dinten in (0, 1):
        m, t, at = _conversions("TIM3", 4, (0x04, 2 << 4), (0x0C, dinten), (0x00, 8))
        pass_time(m, 5000)
        assert at() == [1000], dinten


def test_circular_spi_dma_goes_on_with_the_half_that_waited():
    m = n32()
    spi, got = m.bus.get("SPI1"), []
    spi.device = type("Dev", (), {"xfer": lambda self, b: got.append(b) or 0xFF})()
    m.write(RAM, b"ABCD")
    spi.write32(0x04, 2)
    dma_setup(m, 3, 0x80 | 0x20 | 0x10 | 1, 4, SPI1_DAT, RAM)
    spi.write32(0x04, 0)                                   # requests off during the first half
    pass_time(m, 10 * spi.frame_cycles())
    assert bytes(got) == b"AB"
    spi.write32(0x04, 2)
    pass_time(m, 2 * spi.frame_cycles())
    assert bytes(got[:6]) == b"ABCDAB"


# ------------------------------------------------------------------ USART transmit
def _sent(m, name="USART1"):
    u, out = m.bus.get(name), []
    u.tx_listeners.append(lambda d: out.append((m.clock.cycles, d)))
    return u, out


def test_polled_uart_bytes_take_their_time_on_the_line():
    for m in (n32(), g4()):
        u, out = _sent(m)
        bc, t0 = u.byte_cycles(), m.clock.cycles
        for b in range(100):
            while not u.read32(u.O_STS) & u.TXE:
                pass_time(m, 100)
            u.write32(u.O_TDR, b)
        while not u.read32(u.O_STS) & u.TC:
            pass_time(m, 100)
        assert b"".join(d for _, d in out) == bytes(range(100))
        assert 100 * bc <= m.clock.cycles - t0 < 101 * bc and out[-1][0] - t0 == 100 * bc


def test_uart_txe_goes_down_with_the_second_byte_and_tc_comes_after_the_last():
    m = n32()
    u, out = _sent(m)
    bc, t0 = u.byte_cycles(), m.clock.cycles
    u.read32(0)                                            # with the write that follows it clears TC
    u.write32(u.O_TDR, 1)
    assert u.read32(0) & 0xC0 == u.TXE
    u.write32(u.O_TDR, 2)
    assert u.read32(0) & 0xC0 == 0
    pass_time(m, bc)
    assert u.read32(0) & 0xC0 == u.TXE
    pass_time(m, bc)
    assert u.read32(0) & 0xC0 == 0xC0 and out == [(t0 + bc, b"\1"), (t0 + 2 * bc, b"\2")]


def test_g4_uart_fifo_takes_eight_bytes_behind_the_first():
    m = g4()
    u, out = _sent(m)
    u.write32(u.O_CR1, 1 << 29 | 9)
    for b in range(9):
        assert u.read32(u.O_STS) & u.TXE
        u.write32(u.O_TDR, b)
    assert not u.read32(u.O_STS) & u.TXE
    pass_time(m, 9 * u.byte_cycles())
    assert len(out) == 9 and u.read32(u.O_STS) & u.TC


def test_uart_dma_block_arrives_when_its_last_byte_has_left():
    m = n32()
    u, out = _sent(m)
    bc, t0 = u.byte_cycles(), m.clock.cycles
    m.write(RAM, b"abcdef")
    u.write32(u.O_TDR, 0x21)                               # still on the line when the DMA starts
    d = dma_setup(m, 4, 0x80 | 0x10 | 1, 6, u.addr_dat, RAM)
    pass_time(m, 7 * bc)
    assert out == [(t0 + bc, b"!"), (t0 + 7 * bc, b"abcdef")] and d.read32(0) == 0x7000
    # stopped on the way: what has been started leaves
    out.clear()
    dma_setup(m, 4, 0x80 | 0x10 | 1, 6, u.addr_dat, RAM)
    pass_time(m, bc * 5 // 2)
    d.write32(0x08 + 0x3C, 0)
    dma_setup(m, 4, 0x80 | 0x10 | 1, 2, u.addr_dat, RAM)
    pass_time(m, 20 * bc)
    assert [x for _, x in out] == [b"abc", b"ab"]
    # a reset cuts everything off
    out.clear()
    u.write32(u.O_TDR, 1)
    dma_setup(m, 4, 0x80 | 0x10 | 1, 2, u.addr_dat, RAM)
    u.reset()
    pass_time(m, 20 * bc)
    assert out == []
    u.write32(u.O_TDR, 5)
    pass_time(m, bc)
    assert out[0][1] == b"\5"


#: r0 = USART1 ; r2 = 0x55 ; loop: str r2,[r0,#4] ; wait: OP ; ldr r1,[r0] ; lsls r1,r1,#24 ; bpl wait ; b loop
def _sender(op: int = 0xBF00) -> bytes:
    return struct.pack("<8HI", 0x4803, 0x2255, 0x6042, op, 0x6801, 0x0609, 0xD5FB, 0xE7F9, 0x40013800)


@pytest.mark.parametrize("op, reg, skips", [(0xBF00, None, True), (0x3D01, "r5", True), (0x3601, "r6", False)],
                         ids=["nop", "counts down", "counts up"])
@pytest.mark.parametrize("tick", [False, True])
def test_a_skipped_wait_leaves_what_the_loop_would_have_left(op, reg, skips, tick):
    def run(skip):
        # SysTick every 3001 cycles: its handler (bx lr) interrupts the waits
        m = n32({15: 0x500} if tick else {}, {0x400: _sender(op), 0x500: b"\x70\x47"})
        u, out = _sent(m)
        reads, read32 = [], u.read32
        u.read32 = lambda off: reads.append(off) or read32(off)
        if not skip:
            u._wait_polled = lambda sts: None
        if tick:
            m.bus.write(0xE000E014, 3000)
            m.bus.write(0xE000E018, 0)
            m.bus.write(0xE000E010, 7)
        bc = u.byte_cycles()
        m.run(cycles=50 * bc)
        n = m.clock.cycles // bc
        if m._skip:                                         # the end came during a wait
            m._end_skip()
        assert abs(len(out) - n) <= 1
        gaps = {b - a for (a, _), (b, _) in zip(out[1:], out[2:])}
        assert max(gaps) - min(gaps) < 100 and min(gaps) >= bc
        return len(reads), (reg and m.reg(reg)), m.nvic.irq_count[15]
    (few, a, ticks), (many, b, ticks2) = run(True), run(False)
    assert (few < many / 20) if skips and not tick else few <= many
    assert abs(ticks - ticks2) <= 1 and (ticks > 100) is tick
    if reg:
        turns = min(a, (1 << 32) - a), min(b, (1 << 32) - b)
        assert turns[1] > 10_000 and abs(turns[0] / turns[1] - 1) < 0.02


def test_a_wait_times_out_after_as_many_turns_as_on_the_chip():
    # r0 = USART1 ; r5 = 200 ; ldr r1,[r0] ; str r2,[r0,#4] ; wait: subs r5,#1 ; beq out ; ldr r1,[r0] ; lsls r1,r1,#25 (TC) ;
    # bpl wait ; out: adds r6,#1 ; b .
    prog = struct.pack("<11HHI", 0x4805, 0x25C8, 0x6801, 0x6042, 0x3D01, 0xD003, 0x6801, 0x0649, 0xD5FA, 0xBF00, 0x3601,
                       0xE7FE, 0x40013800)
    m = n32({}, {0x400: prog})
    u = m.bus.get("USART1")
    m.run(cycles=u.byte_cycles() // 2)
    assert m.reg("r5") == 0 and m.reg("r6") == 1


def test_a_reset_during_a_skipped_wait_leaves_nothing_of_it():
    def wait(m):
        while not m._skip:
            m.run(cycles=100)

    def machine():
        return n32({}, {0x400: _sender(0x3D01)})
    m, new = machine(), machine()
    wait(m)
    m.request_reset("SYSRESETREQ")
    r5 = {m: [], new: []}
    for x in r5:
        for _ in range(300):
            x.run(cycles=100)
            r5[x].append(x.reg("r5"))
    assert r5[m] == r5[new]


def test_a_masked_interrupt_does_not_stop_a_loop_that_polls_the_uart():
    # cpsid i, nop, then the sender
    m = n32({}, {0x400: struct.pack("<2H", 0xB672, 0xBF00) + _sender()})
    u, out = _sent(m)
    m.run(cycles=100)                                       # interrupts are off from here on
    m.nvic.enabled[16 + 6] = True
    m.nvic.set_pending(16 + 6)
    stops = m.early_stops
    m.run(cycles=20 * u.byte_cycles())
    assert len(out) >= 18 and m.early_stops - stops < 200


def test_a_byte_written_during_a_dma_block_goes_behind_it():
    m = n32()
    u, out = _sent(m)
    bc, t0 = u.byte_cycles(), m.clock.cycles
    m.write(RAM, b"abcdef")
    dma_setup(m, 4, 0x80 | 0x10 | 1, 6, u.addr_dat, RAM)
    pass_time(m, 2 * bc)
    u.read32(0)
    u.write32(u.O_TDR, 0x21)
    pass_time(m, 9 * bc // 2)
    assert not u.read32(0) & u.TC
    pass_time(m, bc)
    assert out == [(t0 + 6 * bc, b"abcdef"), (t0 + 7 * bc, b"!")] and u.read32(0) & u.TC


def test_a_byte_written_before_a_queued_dma_block_starts_goes_behind_it_too():
    m = n32()
    u, out = _sent(m)
    bc, t0 = u.byte_cycles(), m.clock.cycles
    m.write(RAM, b"bcd")
    u.write32(u.O_TDR, 0x41)
    dma_setup(m, 4, 0x80 | 0x10 | 1, 3, u.addr_dat, RAM)
    u.write32(u.O_TDR, 0x58)
    pass_time(m, 3 * bc // 2)
    assert not u.read32(0) & u.TXE                         # it still waits
    pass_time(m, 9 * bc // 2)
    assert out == [(t0 + bc, b"A"), (t0 + 4 * bc, b"bcd"), (t0 + 5 * bc, b"X")] and u.read32(0) & u.TC


def test_bytes_written_before_a_dma_block_go_first():
    m = n32()
    u, out = _sent(m)
    bc = u.byte_cycles()
    m.write(RAM, b"cd")
    u.write32(u.O_TDR, 0x41)
    u.write32(u.O_TDR, 0x42)
    dma_setup(m, 4, 0x80 | 0x10 | 1, 2, u.addr_dat, RAM)
    pass_time(m, 5 * bc)
    assert b"".join(x for _, x in out) == b"ABcd"


def test_an_answer_of_the_receiver_goes_behind_a_byte_that_waits():
    m = n32()
    u, out = _sent(m)
    u.tx_listeners.append(lambda d: d == b"ab" and u.write32(u.O_TDR, 0x59))
    bc, t0 = u.byte_cycles(), m.clock.cycles
    m.write(RAM, b"ab")
    dma_setup(m, 4, 0x80 | 0x10 | 1, 2, u.addr_dat, RAM)
    pass_time(m, bc + 2)
    u.write32(u.O_TDR, 0x58)
    pass_time(m, 6 * bc)
    assert out == [(t0 + 2 * bc, b"ab"), (t0 + 3 * bc, b"X"), (t0 + 4 * bc, b"Y")]


def test_a_receiver_may_reset_the_usart():
    m = n32()
    u, out = _sent(m)
    u.tx_listeners.append(lambda d: d == b"ab" and u.reset())
    bc = u.byte_cycles()
    m.write(RAM, b"abcdef")
    dma_setup(m, 4, 0x80 | 0x10 | 1, 2, u.addr_dat, RAM)
    pass_time(m, bc + 2)
    u.write32(u.O_TDR, 0x58)
    dma_setup(m, 4, 0x80 | 0x10 | 1, 4, u.addr_dat, RAM + 2)
    pass_time(m, 10 * bc)
    assert [x for _, x in out] == [b"ab"] and not u._tx_hold and u._tx_ev is None


@pytest.mark.parametrize("chip, fifo", [(n32, False), (g4, True)])
def test_a_byte_written_between_two_dma_blocks_goes_between_them(chip, fifo):
    m = chip()
    u, out = _sent(m)
    if fifo:
        u.write32(u.O_CR1, 1 << 29 | 9)
    bc, t0 = u.byte_cycles(), m.clock.cycles
    m.write(RAM, b"abcdef")
    dma_setup(m, 4, 0x80 | 0x10 | 1, 2, u.addr_dat, RAM)
    pass_time(m, bc + 2)                                    # the DMA is done, the line is not
    u.write32(u.O_TDR, 0x58)
    dma_setup(m, 4, 0x80 | 0x10 | 1, 4, u.addr_dat, RAM + 2)
    pass_time(m, 4 * bc)
    assert u.read32(u.O_STS) & u.TXE
    u.write32(u.O_TDR, 0x59)
    pass_time(m, 6 * bc)
    assert b"".join(x for _, x in out) == b"abXcdefY" and out[-1][0] - t0 == 8 * bc
    assert u.read32(u.O_STS) & 0xC0 == 0xC0


def test_a_reset_ends_every_dma_block_that_waits():
    def queue():
        m = n32()
        u, out = _sent(m)
        for i in range(3):                                  # one-byte blocks: each is handed over at once
            m.write(RAM + i, bytes((0x61 + i,)))
            dma_setup(m, 4, 0x80 | 0x10 | 1, 1, u.addr_dat, RAM + i)
            pass_time(m, 2)
        return m, u, out
    m, u, out = queue()
    assert len(u._tx_prev) == 2
    pass_time(m, 5 * u.byte_cycles())
    assert [x for _, x in out] == [b"a", b"b", b"c"] and not u._tx_prev
    m, u, out = queue()
    u.reset()
    pass_time(m, 5 * u.byte_cycles())
    assert out == []


def test_a_skipped_wait_ends_when_the_loop_would():
    def run(skip):
        # 600 nops first, so that the wait starts late in the CPU's slice
        m = n32({}, {0x400: struct.pack("<600H", *[0xBF00] * 600) + _sender(0x3D01)})
        u, out = _sent(m)
        ends = []
        if skip:
            end = m._stall_end
            m._stall_end = lambda: (ends.append((m.clock.cycles, u._tx_ev and u._tx_ev.when)), end())
        else:
            u._wait_polled = lambda sts: None
        m.run(cycles=600 + u.byte_cycles() + 2000)
        if m._skip:
            m._end_skip()
        return ends, -m.reg("r5") & 0xFFFFFFFF
    ends, turns = run(True)
    assert ends and 0 <= ends[0][1] - ends[0][0] < 30       # a few turns at most are left
    assert abs(turns - run(False)[1]) <= 2


def test_a_stopped_dma_block_ends_with_the_byte_on_the_line():
    m = n32()
    u, out = _sent(m)
    bc, t0 = u.byte_cycles(), m.clock.cycles
    m.write(RAM, b"abcdef")
    u.read32(0)
    d = dma_setup(m, 4, 0x80 | 0x10 | 1, 6, u.addr_dat, RAM)
    pass_time(m, bc * 5 // 2)
    d.write32(0x08 + 0x3C, 0)
    assert not u.read32(0) & u.TC
    pass_time(m, bc)
    assert out == [(t0 + 3 * bc, b"abc")] and u.read32(0) & u.TC
    u.write32(u.O_TDR, 0x31)
    pass_time(m, bc)
    assert [x for _, x in out] == [b"abc", b"1"]


def test_a_slow_uart_is_slow():
    u = (m := n32()).bus.get("USART1")
    u.write32(u.O_BRR, u.pclk() // 2400)
    assert abs(u.byte_cycles() / m.clock.hz - 10 / 2400) < 1e-4
