"""The DMA, ADC, SPI and USART models on their registers, without firmware."""
import struct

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
        dma_setup(m, 4, 0x80 | 0x20 | 0x10 | 1, 4, u.addr_dat, RAM)
        half = 2 * u.byte_cycles()
        pass_time(m, half)
        assert d.read32(0) == 0x5000 and d.read32(0x08 + 0x3C + 4) == 2     # half way: HT, two items left
        m.write(RAM, b"AB")                                # refill the half that has been sent
        pass_time(m, half)
        assert d.read32(0) == 0x7000
        assert not u.read32(u.O_STS) & u.TC                # the line never goes idle
        m.write(RAM + 2, b"CD")
        pass_time(m, 4 * half - 1)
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
            assert not d.read32(0) & 0x220
            pass_time(m, 1)
            assert d.read32(0) == 0x770
            assert m.read(RAM + 0x100, 4) == b"\xff\xef\x40\x16"
            assert m.nvic.pending[16 + 12]                 # the receive channel's interrupt
            assert not spi.read32(0x08) & 1                # DMA took the data


def test_spi_transmit_dma_alone_leaves_the_last_byte_in_dat():
    m = n32()
    spi = m.bus.get("SPI1")
    spi.device = n32g45x.SpiNorFlash(m, size=4096)
    m.write(RAM, b"\x9f\0")
    spi.write32(0x04, 2)
    d = dma_setup(m, 3, 0x80 | 0x10 | 1, 2, SPI1_DAT, RAM)
    pass_time(m, spi.frame_cycles() * 2)
    assert d.read32(0) == 0x700 and spi.read32(0x08) & 1 and spi.read32(0x0C) == 0xEF
