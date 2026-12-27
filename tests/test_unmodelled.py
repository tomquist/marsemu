"""The list of registers and memory a firmware used that nothing models."""
import json
import struct

from marsemu.core.machine import Machine
from marsemu.periph import stm32
from test_core import boot, m_reg, make, thumb
from test_debug_options import b2500  # noqa: F401 - fixture
from test_halts import device


#: r0 = TSC, r1 = 0x40018000 (no block), r2 = 0x70000000 (unmapped), r3 = GPIOB, then
#: write TSC twice, the unknown page, GPIOB; read unmapped memory; poll TSC+4 for ever
PROGRAM = thumb(0x4805, 0x4906, 0x4A06, 0x4B07, 0x6000, 0x6000, 0x6009, 0x601B, 0x6814, 0x6845, 0xE7FD, 0xBF00)


def test_unmodelled_registers_polls_and_memory_are_listed_once():
    m, img = make(b"")
    tsc = m.bus.get("TSC").base
    img[0x400:0x400 + 40] = PROGRAM + struct.pack("<4I", tsc, 0x40018000, 0x70000000, 0x40010C00)
    boot(m, img)
    m.run(cycles=4000)
    got = {(e["kind"], e["address"], e["access"]): e for e in m.bus.unmodelled()}
    assert set(got) == {("register", tsc, "write"), ("register", 0x40018000, "write"), ("memory", 0x70000000, "read"),
                        ("register", tsc + 4, "read"), ("poll", tsc + 4, "read")}
    w = got["register", tsc, "write"]
    assert w["peripheral"] == "TSC" and w["register"] == m.bus.get("TSC").reg_name(0)
    assert w["count"] == 2 and w["pc"] == 0x08000408 and w["value"] == tsc
    assert got["register", 0x40018000, "write"]["pc"] == 0x0800040C
    assert got["register", tsc + 4, "read"]["count"] > 200 and got["poll", tsc + 4, "read"]["value"] == 0xFFFFFFFF
    json.dumps(m.bus.unmodelled())


def test_registers_a_board_model_reads_are_not_listed():
    # r0 = DAC ; [r0] = r0 (CTRL) ; [r0+4] = r0 (SWTRIG) ; [r0+8] = r0 (DHR12R1) ; b .
    prog = thumb(0x4802, 0x6000, 0x6040, 0x6080, 0xE7FE, 0xBF00)
    d = device(prog + struct.pack("<I", 0x40007400))
    dac = d.control.machine.bus.get("DAC")
    assert dac.base == 0x40007400
    d.run(0.02)
    assert [e["address"] - dac.base for e in d.control.machine.bus.unmodelled()] == [4]


def test_stm32_blocks_and_gaps_between_blocks_are_covered():
    m = Machine()
    stm32.build_g4(m, uid=bytes(12))
    m.running = True            # as from the CPU
    m.bus.write(m.bus.get("RNG").base, 1)
    m.bus.write(m.bus.get("SYSCFG").base + 8, 1)       # EXTICR1: the EXTI model reads it
    m.bus.write(m.bus.get("HRTIM_Common").base, 1)
    vref = m.bus.get("VREFBUF")
    m.bus.read(vref.base + vref.size + 0x20)            # nothing there on this page
    assert [e["peripheral"] for e in m.bus.unmodelled()] == ["RNG", f"PAGE_{vref.base & ~0x3FF:08x}"]


def test_cli_report(b2500, capsys):     # noqa: F811
    prog = thumb(0x4801, 0x6801, 0xE7FE, 0xBF00) + struct.pack("<I", 0x70000000)
    assert b2500(prog, "-t", "0.1", "--report-unmodelled") == 0
    assert "unmapped memory 0x70000000: read, first at t=0.000 pc=0x08000402" in capsys.readouterr().out


def test_debugger_reads_do_not_count_and_aligned_words_in_gaps_do():
    m, img = make(b"")
    tsc = m.bus.get("TSC").base
    img[0x400:0x400 + 8] = thumb(0x4801, 0x6801, 0xE7FE, 0xBF00)      # ldr r0,=TSC ; ldr r1,[r0] ; b .
    img[0x408:0x40C] = struct.pack("<I", tsc)
    boot(m, img)
    m.run(cycles=400)
    m.bus.read(tsc)                                     # as GDB reads it
    assert [e["count"] for e in m.bus.unmodelled() if e["kind"] == "register"] == [1]

    m = Machine()
    stm32.build_g4(m, uid=bytes(12))
    vref = m.bus.get("VREFBUF")
    gap = vref.base + vref.size + 0x20
    m.write(0x20001000, thumb(0x6801, 0x6001, 0xE7FE))                # ldr r1,[r0] ; str r1,[r0] ; b .
    m.rw(m_reg("r0"), gap)
    m.running = True
    m.uc.emu_start(0x20001001, 0, count=2)
    assert [(e["address"], e["access"]) for e in m.bus.unmodelled()] == [(gap, "read"), (gap, "write")]
