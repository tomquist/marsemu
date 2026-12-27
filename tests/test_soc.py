"""The microcontroller models: bit-band, SysTick, resets, timers, RTC, flash."""
from test_core import _g4, boot, m_reg, make, thumb


LDR, STR = 0x6801, 0x6001                              # ldr r1,[r0] ; str r1,[r0]


def cpu_access(m, op, addr, r1=0) -> int:
    """Run a single load or store at a fresh address in RAM; returns r1."""
    m.test_code = getattr(m, "test_code", 0x20001000) + 8       # no stale translation
    m.write(m.test_code, thumb(op, 0xBF00))
    m.rw(m_reg("r0"), addr)
    m.rw(m_reg("r1"), r1)
    m.uc.emu_start(m.test_code | 1, 0, count=1)
    return m.reg("r1")


def _bitband_builds():
    m, img = make(thumb(0xE7FE))
    boot(m, img)
    return [(m, "USART3", 0x08), (_g4(), "VREFBUF", 0x04)]     # on the G4 VREFBUF shares its page


def test_bitband_reads_and_writes_reach_their_bit():
    """alias = 0x42000000 + byte offset * 32 + bit * 4, for all 32 bits."""
    for m, name, off in _bitband_builds():
        p = m.bus.get(name)
        reg = p.base + off
        alias = 0x42000000 + (reg - 0x40000000) * 32
        p.regs[off] = pattern = 0xA5C3_1E78
        assert [cpu_access(m, LDR, alias + 4 * b) for b in range(32)] == [pattern >> b & 1 for b in range(32)], name
        for b in range(32):
            p.regs[off] = 0
            cpu_access(m, STR, alias + 4 * b, 1)
            assert p.regs[off] == 1 << b, (name, b)
        cpu_access(m, STR, alias + 4 * 31, 0)
        assert p.regs[off] == 0, name


def test_bitband_reads_one_high_gpio_pin():
    m, img = make(thumb(0xE7FE))
    boot(m, img)
    gpio = m.bus.get("GPIOB")
    gpio.float_level = 0
    gpio.inputs[9] = 1
    pid = 0x42000000 + (gpio.base + 0x08 - 0x40000000) * 32
    assert [cpu_access(m, LDR, pid + 4 * n) for n in range(16)] == [int(n == 9) for n in range(16)]


def test_mmio_trace_shows_bitband_accesses(tmp_path):
    from types import SimpleNamespace
    from marsemu.analysis.trace import MmioTracer
    m, img = make(thumb(0xE7FE))
    boot(m, img)
    t = MmioTracer(SimpleNamespace(machine=m), str(tmp_path / "t"))
    pod14 = 0x42000000 + (m.bus.get("GPIOB").base + 0x0C - 0x40000000) * 32 + 4 * 14
    cpu_access(m, STR, pod14, 1)
    cpu_access(m, LDR, pod14)
    t.f.close()
    lines = [ln.split()[2:] for ln in open(tmp_path / "t")]
    assert lines == [["wb", "GPIOB.POD", "4", "00004000"], ["rb", "GPIOB.POD", "4", "00004000"]]
