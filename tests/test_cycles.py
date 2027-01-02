"""How long instructions, the flash and exceptions take (docs/internals.md, "Instruction times")."""
import struct

import pytest

from marsemu.core import guard as G
from marsemu.core.machine import Machine
from marsemu.periph import n32g45x, stm32

pytestmark = pytest.mark.skipif(G.ON_INSN is None, reason="C extension not built")

RAM = 0x20001000
AT = 0x08000400


def g4(m):
    stm32.build_g4(m, uid=bytes(12))


def f0(m):
    stm32.build_f0(m, uid=bytes(12))


def machine(code, *, m0=False, regs=(), build=n32g45x.build, vectors=(), **kw):
    """``code`` (halfwords in hex, or bytes) at 0x08000400, then a jump to itself."""
    m = Machine(flash_size=0x20000, sram_size=0x10000, **kw)
    build(m)
    if m0:
        m.nvic.be_cortex_m0()
    vt = [0x20008000, AT | 1] + [0] * 62
    image = bytearray(b"\xff" * 0x1000)
    for exc, (addr, handler) in dict(vectors).items():
        vt[exc] = addr | 1
        image[addr - 0x08000000:addr - 0x08000000 + len(handler)] = handler
    image[:256] = struct.pack("<64I", *vt)
    code = hw(code)
    image[0x400:0x400 + len(code) + 2] = code + b"\xfe\xe7"
    m.load_flash(bytes(image))
    m.reset()
    for name, v in dict(regs).items():
        m.set_reg(name, v)
    return m


def hw(code):
    return code if isinstance(code, bytes) else b"".join(struct.pack("<H", int(h, 16)) for h in code.split())


def took(m, start=AT, end=None, size=0):
    """Cycles from before the first instruction at ``start`` until the one at ``end`` can start."""
    seen = {}
    end = start + size if end is None else end
    for a in (start, end):
        assert m.guard.watch(a, lambda a=a: seen.setdefault(a, m.guard.total()) and None)
    m.run(cycles=5000)
    assert m.fault is None
    return seen[end] - seen[start]


def cycles(code, **kw):
    return took(machine(code, **kw), size=len(hw(code)))


M4 = [
    ("adds", "3401", 1), ("mov", "4625", 1), ("muls", "4354", 1), ("add.w", "eb04 0405", 1), ("mla", "fb04 5406", 1),
    ("umull", "fba4 5606", 1), ("movw", "f240 1434", 1), ("ldr", "680a", 2), ("ldr reg", "580a", 2), ("ldr.w", "f8d1 2000", 2),
    ("str imm", "600a", 1), ("str reg", "500a", 2), ("str.w", "f8c1 2000", 1), ("ldr literal", "4a04", 2),
    ("push 4", "b41e", 5), ("ldm 3", "c91c", 4), ("stm 3", "c11c", 4), ("ldm.w 5", "e891 007c", 6),
    ("ldrd", "e9d1 2300", 3), ("strd", "e9c1 2300", 3), ("ldrex", "e851 2f00", 2),
    ("b", "e000 bf00", 2), ("bl", "f000 f801 bf00", 2), ("beq not taken", "2801 d002", 2), ("bne taken", "2801 d102 bf00 bf00 bf00", 3), ("cbz not taken", "b109", 1),
    ("mrs", "f3ef 8210", 2), ("msr", "f380 8811", 2), ("cpsie", "b662", 1), ("isb", "f3bf 8f6f", 4), ("dsb", "f3bf 8f4f", 1),
    ("nop", "bf00", 1),
    ("ldr, other ldr", "680a 684b", 3), ("ldr, str", "680a 604b", 3), ("ldr, its address used", "6809 680b", 4),
    ("address computed before", "3100 680a", 4), ("ldr, adds, ldr", "680a 3401 684b", 5),
    ("ldr unaligned word", "f8d1 2001", 4), ("ldr at a halfword", "f8d1 2002", 3),
    ("address computed before an ldm", "3100 c91c", 6), ("address computed before an ldrd", "3100 e9d1 2300", 5),
    ("stack pointer moved before a push", "b081 b41e", 7), ("ldr, pop 1", "680a bc08", 4),
    ("it taken, folded", "bf00 bf18 3401", 2), ("it behind 32 bits", "eb04 0405 bf18 3401", 3),
    ("it, two skipped", "bf04 3401 3401", 3),
]


@pytest.mark.parametrize("code,n", [c[1:] for c in M4], ids=[c[0] for c in M4])
def test_instruction_times_of_the_cortex_m4(code, n):
    assert cycles(code, regs={"r0": 0, "r1": RAM, "r4": 7, "r6": 3}) == n


M0 = [
    ("adds", "3401", 1), ("muls", "4354", 1), ("ldr", "680a", 2), ("str", "600a", 2), ("two loads", "680a 684b", 4),
    ("push 4", "b41e", 5), ("ldm 3", "c91c", 4), ("b", "e000 bf00", 3), ("beq not taken", "2801 d002", 2), ("bne taken", "2801 d102 bf00 bf00 bf00", 4),
    ("bl", "f000 f801 bf00", 4), ("mrs", "f3ef 8210", 4), ("dsb", "f3bf 8f4f", 4), ("cpsie", "b662", 1),
]


@pytest.mark.parametrize("code,n", [c[1:] for c in M0], ids=[c[0] for c in M0])
def test_instruction_times_of_the_cortex_m0(code, n):
    assert cycles(code, m0=True, regs={"r0": 0, "r1": RAM, "r4": 7}) == n


@pytest.mark.parametrize("m0,branch,n", [(False, "4770", 3), (True, "4770", 3), (False, "bd00", 5), (True, "bd00", 5),
                                         (False, "46f7", 3), (True, "46f7", 3)])
def test_returns_from_functions(m0, branch, n):
    """BX LR, POP {PC} and MOV PC, LR."""
    m = machine(branch + " bf00 bf00", m0=m0, regs={"lr": (AT + 5)})
    if branch == "bd00":
        m.set_reg("sp", RAM)
        m.w32(RAM, AT + 5)
    assert took(m, end=AT + 4) == n


@pytest.mark.parametrize("target,n", [("bf00 bf00", 2), ("eb04 0405", 3)], ids=["narrow", "wide"])
def test_a_branch_to_a_wide_instruction_at_an_odd_halfword_takes_longer(target, n):
    m = machine("e001 bf00 bf00 " + target)
    assert took(m, end=AT + 6) == n


@pytest.mark.parametrize("n,d,lo,hi", [(1, 2, 2, 2), (0, 5, 2, 2), (100, 7, 3, 5), (0xFFFFFFFF, 1, 12, 12), (5, 0, 2, 2)])
def test_a_division_takes_2_to_12_cycles(n, d, lo, hi):
    assert lo <= cycles("fbb1 f2f4", regs={"r1": n, "r4": d}) <= hi
    if n < 1 << 31:
        assert cycles("fb91 f2f4", regs={"r1": -n & 0xFFFFFFFF, "r4": d}) == cycles("fbb1 f2f4", regs={"r1": n, "r4": d})


FPU = [
    ("vadd", "ee30 0a81", 1), ("vmul", "ee20 0a81", 1), ("vmla", "ee00 0a81", 3), ("vfma", "eea0 0a81", 3),
    ("vdiv alone", "ee80 0a81", 1), ("vdiv, used", "ee80 0a81 ee30 1a01", 16), ("vdiv, not used", "ee80 0a81 ee32 1a22", 15), ("vdiv, adds, vadd", "ee80 0a81 3401 3401 ee32 1a22", 15),
    ("vsqrt, vadd", "eeb1 0ac1 ee32 1a22", 15), ("vsqrt, used", "eeb1 0ac1 ee30 1a01", 16),
    ("address computed before a vldr", "3100 ed91 0a00", 4), ("vadd, vmov r, r, s, s", "ee30 0a81 ec53 2a10", 4), ("vadd, result used", "ee30 0a81 ee30 1a01", 3), ("vadd, not used", "ee30 0a81 ee32 1a22", 2),
    ("vldr", "ed91 0a00", 2), ("vldr d", "ed91 0b00", 3), ("vstr", "ed81 0a00", 2), ("vldm 4", "ec91 0a04", 5),
    ("vmov s, r", "ee00 4a10", 2), ("vcvt", "eeb8 0ae0", 1),
]


@pytest.mark.parametrize("code,n", [c[1:] for c in FPU], ids=[c[0] for c in FPU])
def test_times_of_the_fpu(code, n):
    m = machine(code, regs={"r1": RAM})
    m.nvic.write32(0xED88, 0xF << 20)
    assert took(m, size=len(hw(code))) == n


@pytest.mark.parametrize("m0,turn", [(False, 3), (True, 4)])
def test_a_delay_loop_takes_its_known_time(m0, turn):
    """``subs r0,#1 ; bne``: what the vendors' delay loops count on."""
    m = machine("3801 d1fd", m0=m0, regs={"r0": 1000})
    assert took(m, end=AT + 4) == 1000 * turn - (turn - 2)


# ---------------------------------------------------------------- flash
NOPS = "bf00 " * 64


def flash_time(m, code_size, n=1, **flash):
    """Of the ``n``-th run through the code, with a cold cache."""
    m.guard.flash(**flash)
    m.guard.flush(True, True)
    return took(m, size=code_size)


def test_code_waits_for_the_flash_once_per_unit():
    for unit in (4, 8, 16):
        assert flash_time(machine(NOPS), 128, wait=4, prefetch=False, unit=unit) == 64 + 4 * 128 // unit


def test_the_prefetch_buffer_hides_the_wait_states_of_straight_code():
    """RM0440, 3.3.4, figure 3: with 16-bit instructions and 64 bits at once there is no wait."""
    assert flash_time(machine(NOPS), 128, wait=3, prefetch=True, unit=8) <= 64 + 3 + 1
    wide = "eb04 0405 " * 32            # four bytes per cycle: faster than the flash
    assert flash_time(machine(wide), 128, wait=3, prefetch=True, unit=8) == pytest.approx(128 // 8 * 4, abs=3)


def test_a_loop_runs_from_the_cache_without_wait_states():
    m = machine("3801 " + "bf00 " * 20 + "d1e9", regs={"r0": 100})
    t = {}
    for on in (1, 0):
        m.reset()
        m.set_reg("r0", 100)
        t[on] = flash_time(m, 44, wait=4, prefetch=False, unit=16, icache=(on, 512, 4, 16))
        m.guard.unwatch(AT), m.guard.unwatch(AT + 44)
    turn = 21 + 2
    assert 100 * turn <= t[1] <= 100 * turn + 4 * 4
    assert t[0] >= 100 * (turn + 3 * 4) - 10


def test_code_that_does_not_fit_into_the_cache_waits_again():
    """The least recently used line of a set goes."""
    c = dict(wait=4, prefetch=False, unit=16)
    jumps = "3801 " + "bf00 " * 30 + "d1df"                  # four units
    for lines, misses in ((4, 4), (2, 400)):
        m = machine(jumps, regs={"r0": 100})
        t = flash_time(m, len(hw(jumps)), **c, icache=(1, lines, lines, 16))
        assert t == pytest.approx(100 * 33 + 4 * misses, abs=5)


def test_literals_wait_for_the_flash_unless_cached():
    two = "4a07 4b07"                   # two words of the same unit
    kw = dict(wait=4, prefetch=False, unit=8)
    plain = flash_time(machine(two), 4, **kw)
    buffered = flash_time(machine(two), 4, data_buffer=True, **kw)
    assert plain - buffered == 4 and plain == 3 + 2 * 4


def test_changed_code_is_timed_anew():
    m = machine("3401 3401")
    assert took(m, size=4) == 2
    m.guard.unwatch(AT), m.guard.unwatch(AT + 4)
    m.load_flash(hw("680a"), 0x400)
    m.reset()
    m.set_reg("r1", RAM)
    assert took(m, size=4) == 3


@pytest.mark.parametrize("alias", [0, 0x08000000])
def test_code_written_from_python_is_timed_anew(alias):
    """As a debugger does."""
    m = machine("3401 3401 e7fc")
    m.run(cycles=100)
    m.write(AT - 0x08000000 + alias, hw("680a 680a"))
    m.set_reg("r1", RAM)
    t, n = m.guard.total(), m.guard.insns
    m.run(cycles=3000)
    assert (m.guard.total() - t) / (m.guard.insns - n) == pytest.approx(5 / 3, rel=0.01)


def test_the_instruction_behind_a_changed_wide_one_is_timed_anew():
    m = machine("f8d1 2000 681a", regs={"r1": RAM, "r3": RAM})
    m.guard.start(AT | 1, AT + 6, 100)
    m.write(AT, hw("f8c1"))                                     # ldr.w -> str.w
    t = m.guard.total()
    m.guard.start(AT | 1, AT + 6, 100)
    assert m.guard.total() - t == 3


def test_the_last_instruction_is_remembered_when_its_entry_goes():
    """The next one's time depends on it, and is kept."""
    m = machine("2901 680a", regs={"r1": RAM})
    m.guard.start(AT | 1, 1, 1)
    m.guard.changed(0x400, 2)
    t = m.guard.total()
    m.guard.start(AT + 2 | 1, 1, 1)
    assert m.guard.total() - t == 2


def test_the_n32s_flash_registers_set_the_speed():
    m = machine(NOPS)
    ctl = m.bus.get("FLASH")
    ctl.write32(0, 0xB4)
    s = m.guard.state
    assert (s.wait, s.prefetch, s.icache.on, s.icache.lines, s.icache.ways) == (4, 1, 1, 512, 4)
    ctl.write32(0, 0x04)
    assert (s.wait, s.prefetch, s.icache.on) == (4, 0, 0)
    m.reset()
    assert s.wait == 0


def test_the_g4s_and_f0s_flash_registers_set_the_speed():
    m = machine(NOPS, build=g4)
    s = m.guard.state
    assert s.wait == 1                  # the reset value
    m.bus.get("FLASH").write32(0, 0x40604)
    assert (s.wait, s.prefetch, s.unit, s.icache.on, s.icache.lines, s.dcache.on, s.dcache.lines) == (4, 0, 3, 1, 32, 1, 8)
    m = machine(NOPS, build=f0)
    s = m.guard.state
    m.bus.get("FLASH").write32(0, 0x11)
    assert (s.m0, s.wait, s.prefetch, s.unit, s.ahead) == (1, 1, 1, 2, 3)


def test_code_in_sram_takes_longer_than_in_ccm():
    """M4 TRM, 2.3.1: instruction fetches over the system bus take two cycles."""
    t = {}
    for base in (0x20001000, 0x10001000):
        m = machine("4700")                         # bx r0
        m.write(0x20001000, hw("eb04 0405 " * 16 + "4708"))      # bx r1
        m.set_reg("r0", base | 1), m.set_reg("r1", AT + 3)
        t[base] = took(m, end=AT + 2)
    assert t[0x20001000] - t[0x10001000] >= 15


# ---------------------------------------------------------------- peripherals
def test_loads_from_a_peripheral_wait_for_its_bus():
    """At least two cycles of the APB each; stores go into the write buffer, the next access waits for it."""
    gpio, apb1, apb2 = 0x40010C00, 0x40000024, 0x40010C08
    t = {}
    for div in (1, 2, 4):
        for what, code, addr in (("load", "680a", apb1), ("store", "600a", apb1), ("two stores", "600a 600a", apb1)):
            m = machine(code, regs={"r1": addr})
            m.guard.apb(div, 1)
            t[div, what] = took(m, size=len(hw(code)))
    assert t[1, "load"] < t[2, "load"] < t[4, "load"] and 8 <= t[4, "load"] <= 2 + 2 * 4 + 3
    assert t[4, "store"] == 1 and t[4, "two stores"] >= 8
    m = machine("680a", regs={"r1": apb2})
    m.guard.apb(4, 1)
    assert took(m, size=2) == t[1, "load"]


def test_a_store_to_a_bit_band_alias_is_two_transfers():
    """M4 TRM, 3.7.1: a read and a write on the bus; the CPU goes on meanwhile."""
    t = {}
    for addr in (0x40000024, 0x42000000 + 0x24 * 32):
        m = machine("600a f3bf 8f4f", regs={"r1": addr})
        m.guard.apb(4, 1)
        t[addr] = took(m, size=6)
    assert t[0x42000000 + 0x24 * 32] - t[0x40000024] == 8


def test_a_dsb_waits_for_the_write_buffer():
    m = machine("600a f3bf 8f4f", regs={"r1": 0x40000024})
    m.guard.apb(4, 2)
    assert took(m, size=6) >= 8


def test_the_clock_set_up_gives_the_apb_dividers():
    m = machine(NOPS)
    m.bus.get("RCC").write32(4, 0x2805250A)
    assert list(m.guard.state.apb) == [4, 2]
    assert m.guard.state.bridge == 2
    m.reset()
    assert list(m.guard.state.apb) == [1, 1]
    for build, off, cfg, apb in ((g4, 8, 0x3000, [4, 8]), (f0, 4, 0x500, [4, 4])):
        m = machine(NOPS, build=build)
        m.bus.get("RCC").write32(off, m.bus.get("RCC").read32(off) | cfg | (0x500 if off == 8 else 0))
        assert (list(m.guard.state.apb), m.guard.state.bridge) == (apb, 1)


# ---------------------------------------------------------------- exceptions
HANDLER = AT + 0x200


def svc(m0=False, fp=False, handler="4770", **kw):
    m = machine("df00 bf00", m0=m0, vectors={11: (HANDLER, hw(handler))}, **kw)
    if fp:
        m.nvic.write32(0xED88, 0xF << 20)
        m.set_reg("control", 4)
    return m


@pytest.mark.parametrize("m0,n", [(False, 12), (True, 16)])
def test_exception_entry(m0, n):
    assert took(svc(m0), end=HANDLER) == 1 + n


@pytest.mark.parametrize("m0,n", [(False, 10), (True, 12)])
def test_exception_return(m0, n):
    assert took(svc(m0), start=HANDLER, end=AT + 2) - 1 in (n, n + 2)          # with BX's own refill


def test_lazy_stacking_costs_its_time_at_the_first_fpu_instruction():
    plain = took(svc(handler="3401 4770"), start=HANDLER, size=2)
    lazy = took(svc(fp=True, handler="ee30 0a81 4770"), start=HANDLER, size=4)
    assert took(svc(fp=True), end=HANDLER) == 13                # the entry does not wait for them
    assert plain == 1 and lazy == 1 + 17
    m = svc(fp=True)
    m.nvic.write32(0xEF34, 0x80000000)                           # FPCCR.LSPEN off
    assert took(m, end=HANDLER) == 1 + 29


def test_a_reset_ends_what_was_under_way():
    m = svc(fp=True, handler="e7fe")
    m.bus.get("FLASH").write32(0, 0xB4)
    m.run(cycles=200)
    s = m.guard.state
    assert s.lazy and any(s.icache.tag)
    m.reset()
    assert not s.lazy and not s.fp_free and not s.bus_free and not any(s.icache.tag)


def test_a_pending_interrupt_follows_without_unstacking():
    irq = 16 + 5
    m = machine("df00 bf00", vectors={11: (HANDLER, hw("bf00 4770")), irq: (HANDLER + 0x40, hw("4770"))})
    m.nvic.enabled[irq] = True
    m.nvic.prio[irq] = 0xF0
    m.nvic.prio[11] = 0
    m.guard.watch(HANDLER, lambda: m.nvic.set_pending(irq))
    assert took(m, start=HANDLER + 2, end=HANDLER + 0x40) - 1 in (6, 8)


# ---------------------------------------------------------------- the whole
def test_the_time_does_not_depend_on_how_the_run_is_cut():
    code = "3401 680a 4622 fbb1 f2f4 b41e bc1e bf18 4622 3d01 d1f4"
    t = set()
    for slice_cycles in (1, 7, 100, 8000):
        m = machine(code, regs={"r0": 0, "r1": RAM, "r5": 50}, slice_cycles=slice_cycles)
        m.bus.get("FLASH").write32(0, 0xB4)
        t.add(took(m, size=len(hw(code))))
    assert len(t) == 1


@pytest.mark.parametrize("speed,turns", [(100, 1000), (50, 500), (200, 2000)])
def test_cpu_speed(speed, turns):
    m = machine("3401 e7fd")            # 3 cycles
    m.cpu_speed = speed
    m.run(cycles=3000)
    assert m.clock.cycles == pytest.approx(3000, abs=3) and m.reg("r4") == pytest.approx(turns, abs=2)


def test_cpu_load():
    """SysTick every ms, whose handler counts 9000 cycles down in steps of 3, between WFIs."""
    m = machine("b662 bf30 e7fd", vectors={15: (HANDLER, hw("f640 30b8 3801 d1fd 4770"))})      # r0 = 3000
    m.nvic.write32(0xE014, 144_000 - 1)
    m.nvic.write32(0xE010, 7)
    m.run(seconds=0.0105)
    load = m.cpu_load()
    irq = load["interrupts"]["SysTick"]
    assert load["load"] == pytest.approx(9000 / 144_000, rel=0.1)
    assert irq["count"] == 10 and irq["longest_run_us"] == pytest.approx(9000 / 144, rel=0.02)
    assert irq["load"] <= load["load"] and irq["longest_wait_us"] < 1
    m.reset_cpu_load()
    m.run(seconds=0.0001)
    assert m.cpu_load()["load"] < 0.01 and not m.cpu_load()["interrupts"]


def handler_of_1000_turns():
    """3000 cycles in SVCall, after which the CPU goes on in a loop."""
    return svc(handler="f240 30e8 3801 d1fd 4770", slice_cycles=100)


def test_cpu_load_counts_a_handler_that_still_runs():
    m = handler_of_1000_turns()
    m.run(cycles=1000)
    for _ in range(2):
        assert m.cpu_load()["interrupts"]["SVCall"]["load"] == pytest.approx(1, abs=0.03)
    m.reset_cpu_load()
    m.run(cycles=1000)
    assert m.cpu_load()["interrupts"]["SVCall"]["load"] == pytest.approx(1, abs=0.01)
    m.run(cycles=2000)
    irq = m.cpu_load()["interrupts"]["SVCall"]
    assert irq["count"] == 0 and irq["load"] == pytest.approx(2 / 3, abs=0.02)
    assert irq["longest_run_us"] == pytest.approx(3000 / 144, rel=0.02)


def test_a_reset_keeps_the_time_of_the_handler_it_ends():
    m = handler_of_1000_turns()
    m.run(cycles=1000)
    m.reset("watchdog")
    u = m.nvic.usage[11]
    assert u.own == u.run == pytest.approx(985, abs=15)


def test_short_slices_take_no_more_time_than_long_ones():
    m = machine("3401 3401 3401 3401 3401 3401 3401 3401")
    m.cpu_speed = 200
    t = m.clock.cycles
    for i in range(8):
        m.begin_slice()
        m.counter.start(AT + 2 * i | 1, 1, 1)
        m.end_slice()
    assert m.clock.cycles - t == 4


def test_the_average_keeps_its_fractions(monkeypatch):
    monkeypatch.setattr(G, "ON_INSN", None)
    m = machine("3401 3401 3401 3401", cpi=2.5)
    c = m.counter
    for i in range(4):
        c.start(AT + 2 * i | 1, 1, 1)
    assert (c.total(), c.insns) == (10, 4)
    for _ in range(10):
        c.add_emulated(AT, 2, 1)
    assert (c.total(), c.insns) == (35, 14)


def test_without_the_c_extension_instructions_take_the_average(monkeypatch):
    said = []
    monkeypatch.setattr(G, "ON_INSN", None)
    monkeypatch.setattr("marsemu.core.machine.log.warning", lambda *a: said.append(a[0]))
    m = machine("3401 e7fd", cpi=2.5)
    assert m.guard is None and any("right on average only" in t for t in said)
    m.run(cycles=5000)
    assert m.reg("r4") == pytest.approx(1000, abs=2)
    assert m.cpu_load()["cycles_per_instruction"] == pytest.approx(2.5, rel=0.01)


def test_without_a_count_an_early_stop_is_not_a_whole_slice(monkeypatch):
    """Unicorn's own counter may not be found either."""
    monkeypatch.setattr(G, "ON_INSN", None)
    monkeypatch.setattr("marsemu.core.ucount.counter_offset", lambda: None)
    m = machine("e7fe", vectors={14: (HANDLER, hw("e7fe"))}, cpi=2)
    m.load_flash(hw("6008 e7fe"), 0x400)                    # str r0,[r1]: PENDSVSET
    m.reset()
    m.set_reg("r0", 1 << 28), m.set_reg("r1", 0xE000ED04)
    m.run(cycles=100_000, until=lambda: m.nvic.active)
    assert m.nvic.active == [14] and m.clock.cycles < 1.5 * m.slice_cycles       # that of the handler


def test_the_cpu_speed_option():
    import argparse
    from marsemu.debugopts import add_debug_options, emulator_options
    from marsemu.emulator import Emulator
    p = argparse.ArgumentParser()
    add_debug_options(p)
    assert emulator_options(p.parse_args(["--cpu-speed", "80"]))["cpu_speed"] == 80
    assert "cpu_speed" not in emulator_options(p.parse_args([]))
    image = struct.pack("<2I", 0x20001000, 0x08000401).ljust(0x400, b"\xff") + b"\xfe\xe7"
    assert Emulator(image, profile="aux", cpu_speed=80).machine.cpu_speed == 80
    with pytest.raises(ValueError):
        Emulator(image, profile="aux", cpu_speed=0)


def test_a_time_out_of_a_shipped_driver_outlasts_a_byte():
    """The loop of an I2C driver, which counts down in RAM and is long enough on the device: 3000 turns for 9 bits at
    20 kHz, with the CPU at 144 and the APB at 36 MHz."""
    # b in ; loop: ldr.w r3,[r8,#4] ; subs r1,r3,#1 ; str.w r1,[r8,#4] ; bhs in ; nop*3 ; in: ldrh r1,[r0] ; lsls ; bpl loop
    code = "e009 f8d8 3004 1e59 f8c8 1004 d203 bf00 bf00 bf00 bf00 8801 0649 d5f2"
    m = machine(code, regs={"r0": 0x40005814, "r8": RAM})
    m.w32(RAM + 4, 100)
    m.bus.get("RCC").write32(4, 0x2805250A)
    m.bus.get("FLASH").write32(0, 0xB4)
    seen = []
    m.guard.watch(AT + 2, lambda: seen.append(m.guard.total()) and None)
    m.slice_cycles = 50
    m.run(cycles=3000)
    turn = seen[20] - seen[19]
    assert 3000 * turn / 144e6 > 9 / 20e3 and turn == seen[30] - seen[29]


# ---------------------------------------------------------------- debugger
def gdb(m):
    from marsemu.analysis.gdbstub import GdbServer
    g = GdbServer.__new__(GdbServer)
    g.m, g.bps, g.wps = m, {}, {}
    return g


def test_a_debugger_steps_off_a_breakpoint_at_a_branch():
    m = machine("3401 e001 3401 3401 e7fe")
    g = gdb(m)
    g._add_bp(AT + 2)
    m.run(cycles=100)
    assert m.pc == AT + 2
    g._step()
    assert m.pc == AT + 8


def test_a_step_into_a_fault_counts_the_entry_once():
    m = machine("fbb0 f1f2", vectors={6: (HANDLER, hw("4770"))}, regs={"r2": 0})
    m.nvic.write32(0xED14, 0x210)                               # DIV_0_TRP
    m.nvic.write32(0xED24, 1 << 18)
    t = m.clock.cycles
    gdb(m)._step()
    assert m.pc == HANDLER and 12 <= m.clock.cycles - t <= 14


def test_a_step_over_an_exception_entry_and_its_return_counts_them_once():
    m = svc()
    for pc, n in ((HANDLER, 1 + 12), (AT + 2, 1 + 10)):
        t, c = m.clock.cycles, m.guard.total()
        gdb(m)._step()
        assert m.pc == pc and m.clock.cycles - t == m.guard.total() - c and n <= m.clock.cycles - t <= n + 2
