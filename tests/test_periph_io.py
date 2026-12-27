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
