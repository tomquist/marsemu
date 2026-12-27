"""Register snapshots by name: no side effects, for every MCU's peripherals."""
import json

import pytest

from marsemu.core.machine import Machine
from marsemu.periph import n32g45x, stm32
from test_debug_options import Cpu, gdb  # noqa: F401 - fixture
from test_core import boot, make, thumb
from test_halts import SPIN


def n32():
    m = Machine()
    n32g45x.build(m)
    return m


def g4():
    m = Machine()
    stm32.build_g4(m, uid=bytes(12))
    return m


def f0():
    m = Machine()
    stm32.build_f0(m, uid=bytes(12))
    return m


@pytest.mark.parametrize("build", [n32, g4, f0])
def test_snapshot_changes_nothing(build):
    m = build()
    m.bus.write(0x40019000, 5)                          # a block nobody knows
    for p in m.bus.peripherals.values():                # flags in every register
        for off in p.reg_names:
            p.regs[off] = p.regs.get(off, 0) | 0xA5
    before = {n: dict(p.regs) for n, p in m.bus.peripherals.items()}
    one, two = m.bus.snapshot(), m.bus.snapshot()
    assert one == two and set(one) == set(m.bus.peripherals)
    assert {n: dict(p.regs) for n, p in m.bus.peripherals.items()} == before
    json.dumps(one)
    assert one["MMIO_40019000"]["regs"] == {"+0x000": 5}
    for p in m.bus.peripherals.values():                # no name stands for two registers
        assert p.name == "PPB" or len(one[p.name]["regs"]) == len(set(p.reg_names) | set(p.regs)), p.name


def test_snapshot_shows_what_the_cpu_would_read():
    m = n32()
    m.bus.get("GPIOB").write32(0x04, 4 << 4 * 6)        # an input: analog after a reset, which reads 0
    m.bus.get("GPIOB").set_input(14, 1)
    tim = m.bus.get("TIM8")
    tim.write32(0x2C, 999)
    tim.write32(0x00, 1)
    m.clock.advance(1234)
    s = m.bus.snapshot(["GPIOB", "TIM8", "ADC1"])
    assert s["GPIOB"]["regs"]["PID"] >> 14 & 1
    assert s["TIM8"]["regs"]["CNT"] == tim.read32(0x24) > 0
    m.bus.get("ADC1").regs[0x00] = 2                    # end of conversion
    m.bus.snapshot(["ADC1"])
    assert m.bus.get("ADC1").regs[0x00] == 2


def test_core_snapshot_names_exceptions():
    m = n32()
    m.nvic.st_ctrl, m.nvic.st_countflag = 7, True
    m.nvic.set_pending(16 + 6)
    s = m.bus.snapshot(["PPB"])["PPB"]
    assert s["regs"]["SYST_CSR"] == 0x10007 and m.nvic.st_countflag
    assert s["pending"] == [m.nvic.name_of(22)] and "SysTick" in s["enabled"]


def test_monitor_regs_in_gdb(gdb):      # noqa: F811
    g = gdb(Cpu(SPIN))
    g.m.bus.get("TIM8").regs[0x2C] = 0x1234

    def monitor(cmd):
        return bytes.fromhex(g.handle("qRcmd," + cmd.encode().hex())).decode()
    assert "0x00001234" in monitor("regs tim8") and "TIM8 at 0x" in monitor("regs tim8")
    assert "TIM8" in monitor("regs") and "no peripheral NOPE" in monitor("regs nope")


def test_interactive_regs(monkeypatch, capsys):
    import io
    import sys
    import threading
    from types import SimpleNamespace
    from marsemu.cli import interactive
    emu = SimpleNamespace(machine=n32(), fc41d=SimpleNamespace(post=lambda fn: fn()), on=lambda *a: None)
    monkeypatch.setattr(sys, "stdin", io.StringIO("regs DAC GPIOA\n"))
    interactive(emu, threading.Event())
    out = capsys.readouterr().out
    assert "DAC at 0x40007400" in out and "GPIOA at 0x40010800" in out


@pytest.mark.parametrize("build", [n32, g4, f0])
def test_snapshot_leaves_a_running_timer_alone(build):
    m = build()
    tim = m.bus.get("TIM3")
    tim.write32(0x2C, 999)
    tim.write32(0x34, 100)                              # compare match on channel 1
    tim.write32(0x0C, 3)                                # interrupts: update, channel 1
    tim.write32(0x00, 1)
    m.clock.cycles += 5 * tim.period() // 2             # events are due but have not run
    before = dict(tim.regs), dict(tim.held), tim.t0, tim.overflows, tim.ev, list(m.nvic.pending)
    regs = m.bus.snapshot(["TIM3"])["TIM3"]["regs"]
    assert before == (dict(tim.regs), dict(tim.held), tim.t0, tim.overflows, tim.ev, list(m.nvic.pending))
    names = {off: tim.reg_name(off) for off in (0x10, 0x24)}
    assert regs[names[0x24]] == 500 and regs[names[0x10]] & 3 == 3
    assert {off: tim.read32(off) for off in names} == {off: regs[n] for off, n in names.items()}


def test_shcsr_shows_the_active_exceptions():
    m, img = make(thumb(0xE7FE))
    boot(m, img)
    m.nvic.active.append(14)
    shcsr = m.nvic.snapshot()["regs"]["SHCSR"]
    assert shcsr == m.nvic.read32(0xE000ED24 - m.nvic.base) == 0x400
