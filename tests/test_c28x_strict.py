"""Strict mode of the TMS320F2803x (marsemu.c28x.strict): each rule on the
interpreted core, on it with the CLA interpreted too, on the native core with
the Python peripherals and on the all-native one.  The accesses are executed
instructions (:class:`Bus`), as the native core checks them in C and not in
the Python methods of the CPU.  No firmware needed."""
import random
from array import array

import pytest

from marsemu.c28x.f2803x import BLOCKS, DEVICE_CAL, build
from marsemu.c28x.machine import C28xMachine
from marsemu.c28x.strict import enable

SYSCTRL, PIE, ADC, RES, CLA, CAN, CMP1 = 0x7010, 0x0CE0, 0x7100, 0x0B00, 0x1400, 0x6000, 0x6400
EPWM1, SCIA = 0x6800, 0x7050
PLLSTS, CLKCTL, PLLLOCKPRD, PLLCR = SYSCTRL + 1, SYSCTRL + 2, SYSCTRL + 3, SYSCTRL + 0x11
PCLKCR0, PCLKCR1, PCLKCR3 = SYSCTRL + 0xC, SYSCTRL + 0xD, SYSCTRL + 0x10
SCSR, WDKEY, WDCR = SYSCTRL + 0x12, SYSCTRL + 0x15, SYSCTRL + 0x19
MMEMCFG, MCTL, MIFRC, MIER, MIRUN = CLA + 0x11, CLA + 0x10, CLA + 0x22, CLA + 0x25, CLA + 0x26
CODE = 0x8000
#: the instructions of Bus: MOV AL,*+XAR0[0]; MOV *+XAR0[0],AL; MOVL ACC,*+XAR0[0]; MOVL *+XAR0[0],ACC
BUS = {"rd16": (0x87F0, 0x92C0), "wr16": (0x87F2, 0x96C0), "rd32": (0x87F4, 0x06C0), "wr32": (0x87F6, 0x1EC0)}

VARIANTS = ("python", "python-cla-interpreter", "native-core", "native")


class Bus:
    """``m.cpu`` whose rd16() to wr32() execute an instruction that does the access."""

    def __init__(self, m):
        self.__dict__["cpu"] = m.cpu

    def __getattr__(self, name):
        return getattr(self.cpu, name)

    def __setattr__(self, name, v):
        setattr(self.cpu, name, v)

    def _run(self, op, a, v=0):
        c = self.cpu
        keep = c.pc, c.acc, c.xar[0], c.st0
        c.pc, c.xar[0], c.acc = BUS[op][0], a, v
        c.run(1)
        assert c.pc == BUS[op][0] + 1
        got = c.acc
        c.pc, c.acc, c.xar[0], c.st0 = keep
        return got

    def rd16(self, a):
        return self._run("rd16", a) & 0xFFFF

    def rd32(self, a):
        return self._run("rd32", a)

    def wr16(self, a, v):
        self._run("wr16", a, v)

    def wr32(self, a, v):
        self._run("wr32", a, v)


def chip(variant="python", words=(), seed=0):
    m = C28xMachine()
    build(m)
    if variant.startswith("native"):
        from marsemu.c28x.cpu import accelerate
        from marsemu.c28x.f2803x_native import accelerate_peripherals
        if not accelerate(m.cpu) or variant == "native" and not accelerate_peripherals(m):
            pytest.skip("the native C28x core is not built")
    m.cla.jit = variant != "python-cla-interpreter"
    enable(m, seed)
    m.pins = None                # wired without a set-up: the pins have tests of their own (test_pins.py)
    for at, word in BUS.values():
        m.cpu.mem[at] = word
    if words:
        m.cpu.mem[CODE:CODE + len(words)] = array("H", words)
    m.entry = CODE
    m.reset()
    return m


def report(m):
    return [(v["kind"], v["text"], v["note"], v["count"]) for v in m.violations()]


def everywhere(script, **kw):
    """The same script on all variants: the same reports and results.  Returns them."""
    out = []
    for variant in VARIANTS:
        try:
            m = chip(variant, **kw)
        except pytest.skip.Exception:
            continue
        got = script(m)
        out.append((variant, got, report(m)))
    for variant, got, rep in out[1:]:
        assert rep == out[0][2], variant
        assert got == out[0][1], variant
    return out[0][1], out[0][2]


def eallow(m, *writes):
    """Registers written with EALLOW."""
    cpu = Bus(m)
    cpu.eallow = 1
    for a, v in writes:
        cpu.wr16(a, v)
    cpu.eallow = 0


def clocks(m):
    eallow(m, (PCLKCR0, 0x4F1C), (PCLKCR1, 0x417F), (PCLKCR3, 0x6707), (SYSCTRL + 9, 0x300))


def cla_program(m, *prog, at=0x9000):
    for i, (msw, lsw) in enumerate(prog):
        m.cpu.mem[at + 2 * i] = lsw
        m.cpu.mem[at + 1 + 2 * i] = msw


def run_task(m, *prog, cfg=0x31):
    """Give the CLA its memories and run ``prog`` as task 1."""
    clocks(m)
    cla_program(m, *prog)
    eallow(m, (MMEMCFG, cfg), (CLA, 0), (MIER, 1), (MCTL, 4), (MIFRC, 1))
    m.advance(1e-5)
    m.cla.sync_from_core()


MSTOP, MNOP = (0x7F80, 0), (0x7FA0, 0)
MEALLOW, MEDIS = (0x7F90, 0), (0x7FB0, 0)


def ld16(a):        # MMOVZ16 MR0,mem16
    return 0x7580, a


def st16(a):        # MMOV16 mem16,MR0
    return 0x75C0, a


def ld32(a):        # MUI32TOF32 MR0,mem32
    return 0x7480, a


def st32(a):        # MMOV32 mem32,MR0
    return 0x74C0, a


# ------------------------------------------------------------------ registers
def test_a_reset_chip_has_nothing_to_report():
    def script(m):
        m.advance(0.3)
        return m.reset_count
    got, rep = everywhere(script)
    # ... but that nobody has set up its clock and the flash
    assert [r[0] for r in rep] == ["clock"] and "10 MHz" in rep[0][1]


def test_protected_registers_need_eallow():
    def script(m):
        cpu = Bus(m)
        clocks(m)
        # PCLKCR0, TBPRD (not protected), TZCTL, SOC0CTL, COMPCTL, MIER, vector, CANMC, GPAMUX1
        regs = (PCLKCR0, EPWM1 + 5, EPWM1 + 0x14, ADC + 0x20, CMP1, MIER, 0x0D40, 0x6F86)
        out = []
        for a in regs:
            old = cpu.rd16(a)
            cpu.wr16(a, 5)
            out.append((a, cpu.rd16(a) == old or old == 5))
        eallow(m, *((a, 5) for a in regs[1:]))
        return out, [cpu.rd16(a) for a in regs[1:]]
    (kept, after), rep = everywhere(script)
    assert [a for a, same in kept if not same] == [EPWM1 + 5]
    assert after == [5] * 7
    assert [r[0] for r in rep] == ["eallow"] * 7 and not any(r[2] for r in rep)
    assert "SYSCTRL.PCLKCR0" in rep[0][1]


def test_the_ecan_protects_some_bits_and_wants_32_bit_accesses():
    def script(m):
        clocks(m)
        cpu = Bus(m)
        cpu.wr32(CAN + 0x14, 0x0000_0040)          # CANMC.STM needs EALLOW
        a = cpu.rd32(CAN + 0x14)
        cpu.eallow = 1
        cpu.wr32(CAN + 0x14, 0x0000_0040)
        cpu.eallow = 0
        b = cpu.rd32(CAN + 0x14)
        cpu.rd16(CAN + 0x14)
        return a & 0x40, b & 0x40
    got, rep = everywhere(script)
    assert got == (0, 0x40)
    assert [(r[0], r[2]) for r in rep] == [("eallow", False), ("can", True)]


def test_peripheral_frame_2_ignores_32_bit_accesses():
    def script(m):
        clocks(m)
        cpu = Bus(m)
        cpu.eallow = 1
        cpu.wr16(ADC + 0x20, 0x46)
        cpu.wr32(ADC + 0x20, 0x12341234)
        return cpu.rd16(ADC + 0x20), cpu.rd32(ADC + 0x20)
    got, rep = everywhere(script)
    assert got == (0x46, 0)
    assert [r[0] for r in rep] == ["memory", "memory"] and "32-bit" in rep[0][1]


def test_a_peripheral_without_its_clock_does_nothing():
    def script(m):
        cpu = Bus(m)
        cpu.eallow = 1
        for a in (ADC + 0x20, EPWM1 + 5, SCIA + 2, CLA + 0x25, CMP1, CAN + 0x16):
            cpu.wr16(a, 7)
            assert cpu.rd16(a) == 0
        cpu.eallow = 0
        clocks(m)
        return [cpu.rd16(a) for a in (EPWM1 + 5, ADC + 0x20, SCIA + 2)]
    got, rep = everywhere(script)
    assert got == [0, 0, 0]
    assert all(r[0] == "clock" for r in rep) and len(rep) == 12
    assert {r[1].split(":")[0] for r in rep if not r[2]} == {"ADC", "ECANA"}


def test_a_block_stands_still_without_its_clock():
    def script(m):
        cpu = Bus(m)
        clocks(m)
        value = [100]
        m.adc.source = lambda ch: value[0]
        # ePWM1 SOCA starts SOC0 every 100 us; ADCINT1 at its end; timers 0 and 1 count
        eallow(m, (ADC, 0x40E0), (ADC + 0x20, 5 << 11 | 0x46), (ADC + 8, 0x60))
        m.advance(2e-3)
        for off, v in ((5, 5999), (0x19, 0x0A00), (0x1A, 0x0100), (0, 0)):
            cpu.wr16(EPWM1 + off, v)
        m.advance(1e-3)
        out = [cpu.rd16(RES), cpu.rd16(ADC + 4)]
        value[0] = 200
        eallow(m, (PCLKCR0, 0x4F14))
        m.advance(1e-3)
        out.append(cpu.rd16(RES))
        eallow(m, (PCLKCR0, 0x4F1C))
        m.advance(1e-3)
        out.append(cpu.rd16(RES))
        eallow(m, (PCLKCR3, 0x6607))            # timer 0 off
        a = [cpu.rd16(0x0C00), cpu.rd16(0x0C08)]
        m.advance(1e-4)
        b = [cpu.rd16(0x0C00), cpu.rd16(0x0C08)]
        return out, a[0] == b[0], (a[1] - b[1]) & 0xFFFF
    (out, still, ticks), rep = everywhere(script)
    assert out == [100, 1, 100, 200] and still and 6000 <= ticks <= 6010 and rep == []


def test_a_conversion_under_way_waits_for_the_clock():
    def script(m):
        cpu = Bus(m)
        clocks(m)
        eallow(m, (ADC, 0x40E0), (ADC + 0x20, 0x46), (ADC + 8, 0x60))
        m.advance(2e-3)
        cpu.wr16(ADC + 0x1A, 1)                 # 21 cycles
        eallow(m, (PCLKCR0, 0x4F14))
        m.advance(1e-4)
        eallow(m, (PCLKCR0, 0x4F1C))
        early = cpu.rd16(ADC + 4)
        m.advance(1e-6)
        return early, cpu.rd16(ADC + 4)
    got, rep = everywhere(script)
    assert got == (0, 1) and rep == []


def test_no_cla_task_without_its_clock():
    def script(m):
        run_task(m, MNOP, MSTOP)
        out = [m.cla.task_counts[1]]
        for v in (0x2707, 0x6707):
            eallow(m, (PCLKCR3, v))
            m.cpu.pc = CODE
            m.cpu.run(1)
            m.advance(1e-5)
            out.append(m.cla.task_counts[1])
        return out
    got, rep = everywhere(script, words=[0x763F, 1, 0x6F00])        # IACK #1
    assert got == [1, 1, 2] and rep == []


def test_bytes_and_frames_for_a_block_without_its_clock_are_lost():
    def script(m):
        clocks(m)
        cpu = Bus(m)
        cpu.wr16(SCIA + 1, 0x21)
        cpu.wr32(CAN + 0x10, 1)                 # CANRMP
        eallow(m, (PCLKCR0, 0))
        m.get("SCIA").inject(b"A")
        taken = m.get("ECANA").inject(0x100, b"1")
        m.advance(0.01)
        eallow(m, (PCLKCR0, 0x4F1C))
        m.get("SCIA").inject(b"B")
        m.advance(0.01)
        return taken, cpu.rd16(SCIA + 7)
    got, _ = everywhere(script)
    assert got == (False, ord("B"))


def test_the_hrcaps_unclear_registers_are_a_note():
    def script(m):
        eallow(m, (SYSCTRL + 9, 0x300))
        cpu = Bus(m)
        cpu.wr16(0x6AC3, 2)
        cpu.wr16(0x6AC0, 1)
        eallow(m, (0x6AC2, 2))
    _, rep = everywhere(script)
    assert [(r[0], r[2]) for r in rep] == [("eallow", True), ("eallow", False)]


def test_device_cal_leaves_eallow_alone():
    def script(m):
        out = []
        for on in (0, 1):
            m.cpu.eallow, m.cpu.pc = on, CODE
            for _ in range(4):
                m.cpu.run(1)
            out.append((m.cpu.eallow, m.cpu.pc))
        return out
    got, rep = everywhere(script, words=[0x7640 | DEVICE_CAL >> 16, DEVICE_CAL & 0xFFFF, 0x6F00])     # LCR
    assert got == [(0, CODE + 2), (1, CODE + 2)] and rep == []


def test_the_epwm_stands_still_without_tbclksync():
    def script(m):
        cpu = Bus(m)
        clocks(m)
        cpu.wr16(EPWM1 + 5, 59999)
        cpu.wr16(EPWM1, 0)
        m.advance(100e-6)
        a = cpu.rd16(EPWM1 + 4)
        eallow(m, (PCLKCR0, 0x4F18))            # TBCLKSYNC off
        b = cpu.rd16(EPWM1 + 4)
        m.advance(100e-6)
        c = cpu.rd16(EPWM1 + 4)
        eallow(m, (PCLKCR0, 0x4F1C))
        m.advance(100e-6)
        return a, b, c, cpu.rd16(EPWM1 + 4)
    (a, b, c, d), rep = everywhere(script)
    # (the accesses take some cycles)
    assert 6000 <= a < 6020 and a <= b < a + 20 and c == b and b + 6000 <= d < b + 6020 and rep == []


def epwm_pair(m):
    """ePWM2 follows ePWM1 (TBPRD 99, TBPHS 0) and is in step with it."""
    cpu = Bus(m)
    clocks(m)
    for a in (EPWM1, EPWM1 + 0x40):
        cpu.wr16(a + 5, 99)
    cpu.wr16(EPWM1 + 0x40, 4)                   # PHSEN
    cpu.wr16(EPWM1, 0x10)                       # sync at zero
    m.advance(10e-6)
    return cpu, m.epwm[1], m.epwm[2]


def test_an_epwm_without_its_clock_takes_no_sync():
    def script(m):
        cpu, a, b = epwm_pair(m)
        cpu.wr16(EPWM1 + 0x19, 9)               # ETSEL, ETPS: interrupts, so that ePWM1 has events
        cpu.wr16(EPWM1 + 0x1A, 1)
        cpu.wr16(EPWM1 + 0x43, 7)               # TBPHS: the next sync would load it
        eallow(m, (PCLKCR1, 0x417D))            # ePWM2 off
        at = b.counter()
        m.advance(10e-6)
        return at != 7 and b.counter() == at
    got, rep = everywhere(script)
    assert got and rep == []


@pytest.mark.parametrize("pause", [0x417D, 0x417E])
def test_an_epwm_that_gets_its_clock_back_is_synchronized_again(pause):
    """The slave (ePWM2) or the master paused."""
    def script(m):
        cpu, a, b = epwm_pair(m)
        before = a.counter() - b.counter()
        eallow(m, (PCLKCR1, pause))
        m.advance(50 / 60e6)
        eallow(m, (PCLKCR1, 0x417F))
        apart = a.counter() - b.counter()
        m.advance(300 / 60e6)
        return before, apart != 0, a.counter() - b.counter()
    got, rep = everywhere(script)
    assert got == (0, True, 0) and rep == []


def test_a_sync_slave_moved_by_software_is_synchronized_again():
    def script(m):
        cpu, a, b = epwm_pair(m)
        out = []
        for off, v in ((4, 50), (3, 20)):       # TBCTR, TBPHS
            cpu.wr16(EPWM1 + 0x40 + off, v)
            m.advance(300 / 60e6)
            out.append((b.counter() - a.counter()) % 100)
        return out
    got, rep = everywhere(script)
    assert got == [0, 20] and rep == []


def test_a_new_period_waits_for_zero_and_keeps_the_epwms_in_step():
    def script(m):
        cpu, a, b = epwm_pair(m)
        cpu.wr16(EPWM1 + 0x43, 25)              # TBPHS
        m.advance(300 / 60e6)
        while a.counter() < 80:                 # ePWM1 is at zero first, with ePWM2 still in its old period
            m.advance(1 / 60e6)
        cpu.wr16(EPWM1 + 5, 149)
        cpu.wr16(EPWM1 + 0x45, 149)
        cpu.wr16(EPWM1 + 9, 30)                 # CMPA
        out = [a.counter() in range(80, 90), a.period_cycles(), a.cmpa]
        m.advance(600 / 60e6)
        return out + [a.period_cycles(), a.cmpa, (b.counter() - a.counter()) % 150]
    got, rep = everywhere(script)
    assert got == [True, 100, 0, 150, 30, 25] and rep == []


def test_a_sync_slave_with_another_period_is_synchronized_every_time():
    def script(m):
        cpu, a, b = epwm_pair(m)
        cpu.wr16(EPWM1 + 5, 149)
        m.advance(300 / 60e6)
        out = []
        for _ in range(8):
            m.advance(37 / 60e6)
            out.append(b.counter() - a.counter() % 100)
        return out
    got, rep = everywhere(script)
    assert got == [0] * 8 and rep == []


def test_a_sync_to_zero_is_a_zero():
    """An HMI's pair: ePWM2 counts up and down in half of ePWM1's TBPRD, TBPHS 0.  With a much
    shorter period ePWM1 sets ePWM2 to zero before it gets there by itself.  That loads the
    shadow registers too: they wait for TBCTR = 0, no matter why."""
    def script(m):
        cpu = Bus(m)
        clocks(m)
        a, b = m.epwm[1], m.epwm[2]
        cpu.wr16(EPWM1 + 5, 599)
        cpu.wr16(EPWM1 + 0x45, 300)
        cpu.wr16(EPWM1 + 0x59, 9)               # interrupt at zero
        cpu.wr16(EPWM1 + 0x5A, 1)
        cpu.wr16(EPWM1 + 0x40, 0x2036)          # up and down, PHSEN, PHSDIR
        cpu.wr16(EPWM1, 0x10)
        m.advance(2000 / 60e6)
        while a.counter() < 400:
            m.advance(1 / 60e6)
        cpu.wr16(EPWM1 + 5, 199)
        m.advance(1000 / 60e6)                  # ePWM2 no longer gets to zero by itself
        cpu.wr16(EPWM1 + 0x45, 100)
        cpu.wr16(EPWM1 + 0x49, 40)
        m.advance(400 / 60e6)
        n = b.ints
        for _ in range(10):
            cpu.wr16(EPWM1 + 0x5C, 1)
            m.advance(200 / 60e6)
        return a.period_cycles(), b.period_cycles(), b.cmpa, 9 <= b.ints - n <= 11
    got, rep = everywhere(script)
    assert got == (200, 200, 40, True) and rep == []


@pytest.mark.parametrize("at", [1, 5])
def test_every_sync_to_zero_counts(at):
    """Also one tick after the counter's own zero."""
    def script(m):
        cpu, a, b = epwm_pair(m)
        cpu.wr16(EPWM1, 0)                      # no sync at zero
        slow = 7 << 10 | 7 << 7                 # 1792 cycles a tick
        for reg, v in ((0x40, 4 | slow), (0x59, 9), (0x5A, 1), (0x44, 0)):  # interrupt at zero; TBCTR
            cpu.wr16(EPWM1 + reg, v)
        m.advance((at + 0.5) * 1792 / 60e6)
        cpu.wr16(EPWM1 + 0x5C, 1)               # ETCLR
        cpu.wr16(EPWM1 + 0x49, 40)              # CMPA
        was, n = (b.counter(), b.cmpa), b.ints
        cpu.wr16(EPWM1 + 0x40, 0x44 | slow)     # SWFSYNC
        return was, b.counter(), b.ints - n, b.cmpa
    got, rep = everywhere(script)
    assert got == ((at, 0), 0, 1, 40) and rep == []


def test_a_software_sync():
    def script(m):
        cpu, a, b = epwm_pair(m)
        cpu.wr16(EPWM1 + 0x43, 70)
        cpu.wr16(EPWM1, 0)                      # no sync at zero
        out = []
        for reg, v in ((EPWM1 + 0x40, 0x44), (EPWM1, 0x40), (EPWM1, 0x50)):     # SWFSYNC; not with SYNCOSEL 1
            cpu.wr16(EPWM1 + 0x44, 10)
            cpu.wr16(reg, v)
            out.append(70 <= b.counter() < 75)
        return out
    got, rep = everywhere(script)
    assert got == [True, True, False] and rep == []


def test_a_sync_at_zero_keeps_the_slaves_own_events():
    def script(m):
        cpu, a, b = epwm_pair(m)
        for base in (EPWM1, EPWM1 + 0x40):
            cpu.wr16(base + 0x19, 9)            # interrupt at zero
            cpu.wr16(base + 0x1A, 1)
        n = 0
        for _ in range(10):
            cpu.wr16(EPWM1 + 0x5C, 1)           # ETCLR
            m.advance(100 / 60e6)
            n += cpu.rd16(EPWM1 + 0x5B) & 1
        return n
    got, rep = everywhere(script)
    assert got == 10 and rep == []


# --------------------------------------------------------------------- memory
def test_memory_that_is_not_there():
    def script(m):
        cpu = Bus(m)
        cpu.wr16(0x3000, 5)
        cpu.wr16(0xB000, 5)
        cpu.wr32(0x3E0000, 5)
        cpu.wr16(0x0C50, 5)
        return [cpu.rd16(a) for a in (0x3000, 0xB000, 0x3E0000, 0x3F9000, 0x0C50)]
    got, rep = everywhere(script)
    assert got == [0] * 5 and all(r[0] == "memory" and not r[2] for r in rep)
    assert "write of 0x003000: nothing there" in rep[0][1]


def test_flash_and_adc_results_are_read_only():
    def script(m):
        cpu = Bus(m)
        clocks(m)
        cpu.wr16(0x3F0000, 5)
        cpu.wr16(0x3D7900, 5)
        cpu.wr16(RES + 1, 5)
        return cpu.rd16(0x3F0000), cpu.rd16(RES + 1)
    got, rep = everywhere(script)
    assert got == (0xFFFF, 0)
    assert [r[0] for r in rep] == ["flash", "flash", "memory"]


def test_ram_holds_anything_at_power_on_and_keeps_it_over_a_reset():
    a, b, c = chip(), chip(seed=1), chip()
    look = [0, 0x7FF, 0x8000, 0x9FFF, 0x0D41]
    assert [a.cpu.mem[i] for i in look] == [c.cpu.mem[i] for i in look] != [b.cpu.mem[i] for i in look]
    a.cpu.wr16(0x8123, 77)
    a.reset()
    assert a.cpu.rd16(0x8123) == 77


def test_l0_is_at_two_addresses():
    def script(m):
        Bus(m).wr16(0x3F8010, 0x4711)
        m.cpu.pc = 0x3F8000
        m.cpu.run(20)
        out = [Bus(m).rd16(0x8010), Bus(m).rd16(0x3F8010), m.cpu.acc & 0xFF, m.cpu.pc]
        for a, op in ((0x8000, 0x0206), (0x8001, 0x6F80)):       # MOVB ACC,#6; SB -128
            Bus(m).wr16(a, op)
        m.cpu.pc = 0x3F8000
        m.cpu.run(2)
        return out + [m.cpu.acc & 0xFF, m.cpu.pc]
    got, rep = everywhere(script, words=[0x0205, 0x6F00])       # MOVB ACC,#5; SB $
    assert got == [0x4711, 0x4711, 5, 0x3F8001, 6, 0x3F7F81] and rep == []


def test_the_stack_runs_out_of_the_ram():
    def script(m):
        m.cpu.sp = 0x07FE
        for _ in range(6):
            m.cpu.run(1)
        return m.cpu.sp
    # PUSH ACC, forever
    got, rep = everywhere(script, words=[0x1EBD, 0x1EBD, 0x1EBD, 0x1EBD, 0x6F00])
    assert got == 0x0806
    assert [r[0] for r in rep] == ["stack"] and "outside the RAM" in rep[0][1]


# ------------------------------------------------------------------ execution
@pytest.mark.parametrize("words,where", [([0x0000], "illegal instruction 0x0000 at 0x008000"),
                                         ([0x007F, 0xB000], "jump to 0x3fb000"),
                                         ([0x0040, 0x1480], "jump to 0x001480")])
def test_an_illegal_instruction_ends_in_the_boot_roms_handler(words, where):
    """With the PIE off, the ITRAP vector is the boot ROM's: it waits for the watchdog."""
    def script(m):
        for _ in range(60):
            m.cpu.run(5)
        pc, wdcr = m.cpu.pc, Bus(m).rd16(WDCR)
        m.run(0.2)
        return pc >> 12, wdcr & 0x40, m.sysctrl.wd_resets > 0
    got, rep = everywhere(script, words=words)
    assert got == (0x3FF, 0, True)
    faults = [r for r in rep if r[0] == "fault"]
    assert len(faults) == 1 and where in faults[0][1]


@pytest.mark.parametrize("words", [[0x5619], [0x92AE], [0x06AF], [0xB4C0, 1], [0x3B40], [0x561E]])
def test_what_marsemu_cannot_execute_is_not_called_illegal(words):
    """CMPR 1; MOV AL,*BR0++; MOVL ACC,*BR0--; IN; SETC PAGE0; LPADDR"""
    got, rep = everywhere(lambda m: m.run(1e-3), words=words + [0x6F00])
    assert got.startswith("fault: instruction not implemented by marsemu at 0x008000") and rep == []


# ------------------------------------------------------- clocks, PLL, watchdog
def pll(m, *, lock=True, div=2, n=12):
    cpu = Bus(m)
    eallow(m, (PLLSTS, 0), (PLLCR, n))
    while lock and not cpu.rd16(PLLSTS) & 1:
        m.advance(1e-4)
    eallow(m, (PLLSTS, div << 7))


def test_the_pll_set_up_as_the_manual_says():
    def script(m):
        eallow(m, (0x0A86, 0x0202), (0x0A87, 3))
        assert Bus(m).rd16(PLLSTS) == 0x0181          # as the boot ROM leaves it
        pll(m)
        t = m.clock.cycles / m.clock.hz
        m.advance(0.3)
        return round(t, 4), Bus(m).rd16(PLLSTS), Bus(m).rd16(PLLCR)
    got, rep = everywhere(script)
    assert rep == []
    assert 0.0065 <= got[0] <= 0.0067 and got[1:] == (0x0101, 12)     # 65535 cycles of 10 MHz


@pytest.mark.parametrize("script_,kind,text", [
    (lambda m: eallow(m, (PLLCR, 12)), "clock", "DIVSEL = 3"),
    (lambda m: pll(m, lock=False), "clock", "before the PLL was locked"),
    (lambda m: pll(m, n=14), "clock", "reserved"),
    (lambda m: pll(m, n=4), "clock", "at least 50"),
    (lambda m: eallow(m, (CLKCTL, 3)), "clock", "INTOSC2"),
    (lambda m: (pll(m, n=10), m.advance(0.3)), "clock", "at 50 MHz; marsemu runs it at 60"),
    (lambda m: (pll(m), m.advance(0.3)) and None, None, None),
    (lambda m: (eallow(m, (0x0A86, 0x0101)), pll(m), m.advance(0.3)), "flash", "wait states"),
])
def test_pll_and_flash_rules(script_, kind, text):
    _, rep = everywhere(lambda m: script_(m) and None)
    if kind is None:
        assert rep == []        # the reset values are slow enough
    else:
        assert len(rep) == 1 and rep[0][0] == kind and text in rep[0][1]


@pytest.mark.parametrize("ctl,n", [(1, 12), (2, 0), (3, 0), (0, 0)])
def test_another_clock_source_bypasses_the_pll(ctl, n):
    """From the crystal: to itself, to INTOSC1 with the other bit set, to INTOSC2, to INTOSC1."""
    def script(m):
        eallow(m, (CLKCTL, 1))
        pll(m)
        eallow(m, (CLKCTL, ctl))
        return Bus(m).rd16(PLLCR), len(report(m))
    got, _ = everywhere(script)
    assert got == (n, 0)


def test_the_watchdog():
    def script(m):
        cpu = Bus(m)
        eallow(m, (WDCR, 0x68))                 # off
        off = cpu.rd16(WDCR)
        eallow(m, (WDKEY, 0x55), (WDKEY, 0x12), (SCSR, 1), (WDCR, 0x28))
        locked = cpu.rd16(WDCR)
        return off, locked, cpu.rd16(SCSR)
    got, rep = everywhere(script)
    assert got == (0x40, 0x40, 4)               # WDDIS stays; WDOVERRIDE is gone, WDINTS reads 1
    assert [(r[0], r[2]) for r in rep] == [("watchdog", True), ("watchdog", False)]


def test_wrong_check_bits_reset_at_once():
    def script(m):
        eallow(m, (WDCR, 0x68), (WDCR, 0x40))
        m.run(0.001)
        return m.reset_count, Bus(m).rd16(WDCR) & 0x80
    got, _ = everywhere(script, words=[0x6F00])
    assert got == (2, 0x80)                     # and WDFLAG tells


# ---------------------------------------------------------------- PIE, ADC
def test_pie_rules():
    def script(m):
        cpu = Bus(m)
        cpu.intm = 0
        cpu.wr16(PIE, 1)
        cpu.wr16(PIE + 2, 3)
        cpu.wr16(PIE + 2, 1)                    # disables with interrupts on
        cpu.wr16(PIE + 3, 2)
        cpu.wr16(PIE + 3, 0)                    # clears a flag
        cpu.intm = 1
        cpu.wr16(PIE + 2, 0)
        eallow(m, (0x0D40, 0x1234), (0x0D41, 0x3E), (0x0D26, 0x5678), (0x0D27, 0))
        return (m.cpu.vector_hook(1), m.cpu.vector_hook(19)) if m.cpu.vector_hook else None
    got, rep = [], []
    m = chip("python")
    assert script(m) == (0x3E1234, 0x5678)
    assert [(r[0], r[2]) for r in report(m)] == [("pie", True)] * 3
    assert "INT1.1" in report(m)[2][1]
    m = chip("native")
    script(m)
    assert [r[1] for r in report(m)][:2] == [r[1] for r in report(chip_after(script))][:2]


def chip_after(script):
    m = chip("python")
    script(m)
    return m


def test_adc_rules():
    def script(m):
        cpu = Bus(m)
        clocks(m)
        m.adc.source = lambda ch: 100
        eallow(m, (ADC + 0x20, 0x46), (ADC + 0x21, 0x53))        # SOC1: ACQPS = 13h
        cpu.eallow = 1
        cpu.wr16(ADC + 0x1A, 1)                                  # not enabled
        m.advance(1e-4)
        out = [cpu.rd16(RES)]
        cpu.wr16(ADC, 0x4000)
        cpu.wr16(ADC + 0x1A, 1)                                  # not powered up
        m.advance(1e-4)
        out.append(cpu.rd16(RES))
        cpu.wr16(ADC, 0x40E0)
        cpu.wr16(ADC + 0x1A, 1)                                  # too early
        m.advance(2e-3)
        cpu.wr16(ADC + 0x1A, 3)                                  # SOC1 has an invalid window
        m.advance(1e-4)
        cpu.wr16(ADC + 0x1A, 1)
        m.advance(1e-4)
        return out
    got, rep = everywhere(script)
    assert got == [0, 100]
    assert [r[0] for r in rep] == ["adc"] * 4 and [r[3] for r in rep] == [1, 1, 1, 1]
    for r, t in zip(rep, ("ADCENABLE", "not powered up", "1 ms", "ACQPS = 19")):
        assert t in r[1]


# ------------------------------------------------------------------------ CLA
def test_the_cla_and_its_memories():
    def script(m):
        clocks(m)
        m.cpu.mem[0x8800], m.cpu.mem[0x1500] = 0, 0x1234
        run_task(m, ld16(0x1500), MNOP, MNOP, st16(0x8800), st16(0x1480), MSTOP)
        out = [Bus(m).rd16(0x1480), m.cla.task_counts[1], m.cpu.mem[0x8800]]
        assert report(m) == []
        Bus(m).wr16(0x8800, 7)                   # the CLA's now
        Bus(m).wr16(0x9000, 7)
        out += [Bus(m).rd16(0x8800), Bus(m).rd16(0x9000)]
        Bus(m).wr16(0x1480, 7)
        eallow(m, (MMEMCFG, 0))
        return out + [Bus(m).rd16(0x1480), Bus(m).rd16(0x8800), m.cpu.mem[0x9001]]
    got, rep = everywhere(script)
    assert got == [0x1234, 1, 0x1234, 0, 0, 0x1234, 0x1234, 0x7580]
    assert all(r[0] == "cla" for r in rep) and len(rep) == 5


def test_the_cla_reaches_only_its_registers():
    def script(m):
        # GPIO data, its own registers and the CPU's RAM are not on its bus; ePWM1's TBPRD is
        run_task(m, (0x7880, 0x55), ld16(0x6FC0), ld16(0x8000), st16(0x1500), st16(0x0400), (0x7840, 0), (0x7880, 99),
                 st16(EPWM1 + 5), MSTOP)
        return Bus(m).rd16(EPWM1 + 5), m.cla.task_counts[1]
    got, rep = everywhere(script)
    assert got == (99, 1)
    assert [r[0] for r in rep] == ["cla"] * 4


def test_the_cla_does_not_reach_the_adc_and_the_pie():
    def script(m):
        eallow(m, (SYSCTRL + 0xC, 0x4F1C), (ADC, 0x40E0), (PIE, 1))
        run_task(m, ld16(ADC), MNOP, MNOP, st16(0x1480), ld16(PIE), MNOP, MNOP, st16(0x1481), MEALLOW,
                 (0x7880, 5), st16(ADC + 0x20), MSTOP)
        cpu = Bus(m)
        return cpu.rd16(0x1480), cpu.rd16(0x1481), cpu.rd16(ADC + 0x20)
    got, rep = everywhere(script)
    assert got == (0, 0, 0) and [r[0] for r in rep] == ["cla"] * 3


def test_the_cla_has_its_own_eallow():
    def script(m):
        m.cpu.eallow = 0
        run_task(m, (0x7840, 0), (0x7880, 5), st16(EPWM1 + 0x14), MEALLOW, st16(EPWM1 + 0x15), MEDIS,
                 st16(EPWM1 + 0x14), MSTOP)
        return Bus(m).rd16(EPWM1 + 0x14), Bus(m).rd16(EPWM1 + 0x15)
    got, rep = everywhere(script)
    assert got == (0, 5)
    assert [(r[0], r[3]) for r in rep] == [("eallow", 2)] and "MEALLOW" in rep[0][1]


@pytest.mark.parametrize("cfg,text", [(0x31, "illegal opcode at 0x9002"), (0x30, "MMEMCFG.PROGE is 0")])
def test_an_illegal_cla_opcode_halts_it(cfg, text):
    def script(m):
        Bus(m).wr16(PIE, 1)
        run_task(m, MNOP, (0x7D01, 0), MSTOP, cfg=cfg)
        halted = Bus(m).rd16(MIRUN), m.pie.ifr[11] & 1
        eallow(m, (MIFRC, 1))
        m.advance(1e-5)
        again = m.cla.task_counts[1]
        eallow(m, (MCTL, 1))                    # HARDRESET
        return halted, again, Bus(m).rd16(MIRUN), Bus(m).rd16(MMEMCFG)
    got, rep = everywhere(script)
    assert got == ((1, 1), 1, 0, 0)
    assert [r[0] for r in rep] == ["fault"] and text in rep[0][1]


def test_the_cla_runs_out_of_its_program_ram():
    def script(m):
        clocks(m)
        cla_program(m, MSTOP)
        cla_program(m, (0x7980 | 14, 0xF002), at=0x9FFE)        # MBCNDD 0x9000: no room for the delay slots
        eallow(m, (MMEMCFG, 0x31), (CLA, 0xFFE), (MIER, 1), (MCTL, 4), (MIFRC, 1))
        m.advance(1e-5)
        return m.cla.faults
    got, rep = everywhere(script)
    assert got == 1 and [r[0] for r in rep] == ["fault"] and "0xa000" in rep[0][1]


def test_lenient_machines_have_no_guard():
    m = C28xMachine()
    build(m)
    m.reset()
    m.cpu.wr16(0x3000, 5)
    m.cpu.wr16(PCLKCR0, 0xFFFF)
    assert not m.strict and m.violations() == []


# ----------------------------------------------------- both cores, at random
@pytest.mark.parametrize("seed", range(8))
def test_random_accesses_end_the_same_on_all_cores(seed):
    r = random.Random(seed)
    pool = [b for b in BLOCKS if b[0] not in ("SCIA", "LINA", "SPIA", "SPIB", "I2CA", "DEVEMU")]
    ops = []
    for _ in range(300):
        k = r.random()
        if k < .12:
            ops.append(("eallow", r.randint(0, 1), 0))
        elif k < .2:
            ops.append(("advance", r.choice([1e-6, 1e-5, 1e-4]), 0))
        elif k < .27:
            ops.append(("wr16", r.choice([PCLKCR0, PCLKCR1, PCLKCR3]), r.getrandbits(16)))
        elif k < .32:
            ops.append(("wr16", MMEMCFG, r.choice([0, 0x31, 0x30, 1, 0x11])))
        else:
            _, base, size = r.choice(pool)
            a = base + r.randrange(size) if r.random() < .93 else \
                r.choice([0x3000, 0x8800, 0x9000, 0x1480, 0x1500, 0x0D40, 0x3D7900, 0x0B05, 0x7000])
            if a not in (WDCR, SCSR):
                op = r.choice(["rd16", "wr16", "rd32", "wr32"])
                ops.append((op, a & ~1 if "32" in op else a, r.getrandbits(int(op[2:]))))

    def script(m):
        cpu, out = Bus(m), []
        m.adc.source = lambda ch: 100 + ch
        for i, (op, a, v) in enumerate(ops):
            if op == "eallow":
                cpu.eallow = a
            elif op == "advance":
                m.advance(a)
            elif op.startswith("rd"):
                out.append((i, op, a, getattr(cpu, op)(a)))
            else:
                getattr(cpu, op)(a, v)
        return out
    everywhere(script)
