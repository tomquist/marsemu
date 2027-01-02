"""Machine.add_mem_hook and --watch: who changes this memory."""
import json
import struct

import pytest

from test_core import boot, make, thumb
from test_debug_options import b2500  # noqa: F401 - fixture

RAM = 0x20000100
#: r0 = RAM, r1 = 0x11223344 ; loop: str r1,[r0] ; strh r0,[r0,#2] ; strb r0,[r0,#1] ; ldr r2,[r0] ; b loop
STORES = thumb(0x4803, 0x4904, 0x6001, 0x8040, 0x7040, 0x6802, 0xE7FA, 0xBF00) + struct.pack("<II", RAM, 0x11223344)


def machine(program=STORES):
    return boot(*make(program))


def test_writes_of_every_size_with_pc_old_and_new():
    m = machine()
    got = []
    m.add_mem_hook(RAM, got.append)
    m.run(cycles=2 * 7)
    assert [(a.kind, a.pc, a.addr, a.size, a.old, a.new) for a in got[:3]] == [
        ("w", 0x08000404, RAM, 4, 0, 0x11223344),
        ("w", 0x08000406, RAM + 2, 2, 0x1122, 0x0100),
        ("w", 0x08000408, RAM + 1, 1, 0x33, 0x00)]


def test_only_overlapping_accesses_and_reads_on_request():
    m = machine()
    one, reads = [], []
    m.add_mem_hook(RAM + 1, one.append, size=1)
    m.add_mem_hook(RAM + 3, reads.append, size=1, on="r")
    m.run(cycles=14)
    assert [a.size for a in one[:2]] == [4, 1]
    assert [(a.kind, a.pc, a.addr, a.old, a.new) for a in reads[:1]] == [("r", 0x0800040A, RAM, 0x01000044, 0x01000044)]


def test_hook_on_warm_code_and_removal():
    m = machine()
    m.run(cycles=10_000)
    got = []
    h = m.add_mem_hook(RAM, got.append)
    m.run(cycles=10_000)
    assert len(got) > 1000 and got[-1].t > got[0].t
    h.remove()
    h.remove()
    n = len(got)
    m.run(cycles=10_000)
    assert len(got) == n


def test_peripheral_registers_are_not_read_for_the_old_value():
    # r0 = ADC1 ; loop: str r0,[r0,#0x4C] ; b loop: the old value comes without clearing STS.ENDC
    m = machine(thumb(0x4801, 0x64C0, 0xE7FD, 0xBF00) + struct.pack("<I", 0x40020800))
    adc = m.bus.get("ADC1")
    assert adc.base == 0x40020800
    got = []
    m.add_mem_hook(adc.base + 0x4C, got.append)
    adc.regs[0x00], adc.regs[0x4C] = 2, 0x123
    m.run(cycles=4)
    assert (got[0].old, got[0].new) == (0x123, adc.base) and adc.regs[0x00] & 2


def test_unmapped_memory_can_be_watched():
    # r0 = 0x70000000 ; str r0,[r0] ; b .
    m = machine(thumb(0x4801, 0x6000, 0xE7FE, 0xBF00) + struct.pack("<I", 0x70000000))
    got = []
    m.add_mem_hook(0x70000000, got.append)
    assert m.run(cycles=1000) == "time"
    assert (got[0].old, got[0].new) == (0, 0x70000000) and m.r32(0x70000000) == 0x70000000


def test_bad_arguments():
    with pytest.raises(ValueError):
        machine().add_mem_hook(RAM, print, on="x")


def test_watch_option(b2500, tmp_path, capsys):     # noqa: F811
    log = tmp_path / "j"
    # r0 = RAM ; r1 = 7 ; strh r1,[r0] ; b .
    prog = thumb(0x4801, 0x2107, 0x8001, 0xE7FE) + struct.pack("<I", RAM)
    assert b2500(prog, "-t", "0.1", "--lenient", "--watch", hex(RAM) + ":2", "--json-log", str(log)) == 0
    assert "0x20000100: 0x0000 -> 0x0007 at pc=0x08000404" in capsys.readouterr().out
    row, = [r for r in map(json.loads, log.read_text().splitlines()) if r["kind"] == "WATCH"]
    assert row["pc"] == 0x08000404 and row["old"] == 0 and row["new"] == 7


def test_core_and_timer_registers_have_their_value_without_side_effects():
    # r0 = VTOR, r1 = 0x08000000 ; str r1,[r0] ; r0 = SYST_CSR ; ldr r1,[r0] ; b .
    m = machine(thumb(0x4803, 0x4904, 0x6001, 0x4804, 0x6801, 0xE7FE, 0xBF00, 0xBF00)
                + struct.pack("<III", 0xE000ED08, 0x08000000, 0xE000E010))
    m.nvic.vtor = 0x08004000
    m.nvic.st_countflag = True
    got = []
    m.add_mem_hook(0xE000ED08, got.append)
    m.add_mem_hook(0xE000E010, got.append, on="r")
    m.run(cycles=2 * 6)
    assert [(a.kind, a.old, a.new) for a in got] == [("w", 0x08004000, 0x08000000), ("r", 0x10000, 0x10000)]
    assert m.reg("r1") == 0x10000                    # the CPU still saw COUNTFLAG
    t = m.bus.get("TIM3")
    t.write32(0x00, 1)
    m.clock.cycles += 1234
    before = dict(t.regs), t.t0
    assert t.peek(0x24) == 1234 // t.core_cycles_per_tick() and before == (dict(t.regs), t.t0)
