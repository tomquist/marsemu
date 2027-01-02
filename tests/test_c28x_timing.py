"""C28x and CLA cycle counts: SPRU430F chapter 6 and 4.4, SPRUI10A 1.1.3, 1.5.4, 10.5."""
from array import array

import pytest

from marsemu.c28x.cpu import accelerate
from marsemu.c28x.f2803x import build
from marsemu.c28x.f2803x_native import accelerate_peripherals
from marsemu.c28x.isa import TABLE
from marsemu.c28x.machine import C28xMachine
from marsemu.c28x.timing import CYCLES, TAKEN

RAM, FLASH, DATA = 0x8000, 0x3F0000, 0x8800
CORES = ["python", "native"]


def machine(words, at=RAM, native=False, peripherals=False):
    m = C28xMachine()
    build(m)
    m.cpu.mem[at:at + len(words)] = array("H", words)
    m.entry = at
    m.reset()
    if native and not accelerate(m.cpu):
        pytest.skip("the native C28x core is not built")
    if peripherals:
        assert accelerate_peripherals(m)
    m.cpu.eallow = 1
    return m


def steps(m, n):
    """The cycles of each of the next ``n`` instructions (an RPT with the one it repeats)."""
    out = []
    for _ in range(n):
        t = m.clock.cycles
        m.cpu.run(1)
        out.append(m.clock.cycles - t)
    return out


NOP = 0x7700
MOV_MEM_AL, MOV_AH_MEM = 0x9600, 0x9300         # MOV @0,AL ; MOV AH,@0


@pytest.mark.parametrize("core", CORES)
@pytest.mark.parametrize("name,words,setup,want", [
    ("SUBB ACC,#1", [0x1901], {}, 1),
    ("BF taken", [0x56C3, 4], {"n": 0}, 4),
    ("BF not taken", [0x56C3, 4], {"n": 1}, 4),
    ("SB taken", [0x6104], {"z": 1}, 7),
    ("SB not taken", [0x6104], {"z": 0}, 4),
    ("B taken", [0xFFE1, 4], {"z": 1}, 7),
    ("B not taken", [0xFFE1, 4], {"z": 0}, 4),
    ("SBF taken", [0xEC04], {"z": 1}, 4),
    ("BANZ taken", [0x000A, 4], {"xar2": 1}, 4),
    ("BANZ done", [0x000A, 4], {"xar2": 0}, 2),
    ("LB", [0x0040, 0x8010], {}, 4),
    ("LCR", [0x7640, 0x8010], {}, 4),
    ("LRETR", [0x0006], {"rpc": 0x8010}, 4),
    ("LC", [0x0080, 0x8010], {}, 4),
    ("LRET", [0x7614], {}, 8),
    ("IRET", [0x7602], {}, 8),
    ("TRAP", [0x0021], {}, 8),
    ("XCALL *AL", [0x5634], {"acc": 0x8010}, 7),
    ("EALLOW", [0x7622], {}, 4),
    ("SETC INTM", [0x3B10], {}, 2),
    ("SETC SXM", [0x3B01], {}, 1),
    ("IMPYL ACC,XT,@P", [0x5644, 0xAB], {}, 2),
    ("RPT #9 || NOP", [0xF609, NOP], {}, 11),
    ("RPT #9 || ROL ACC", [0xF609, 0xFF53], {}, 11),
    ("RPT #4 || MAC P,*XAR6++,*XAR7++", [0xF604, 0x5607, 0x8786], {}, 1 + 6),
    ("MAC P,*XAR6++,*XAR7++", [0x5607, 0x8786], {}, 2),
    ("RPT #4 || PREAD *XAR6++,*XAR7", [0xF604, 0x2486], {}, 1 + 6),
    ("RPT #4 || PWRITE *XAR7,*XAR6++", [0xF604, 0x2686], {}, 1 + 9),
    ("RPT @AL || NOP", [0xF7A9, NOP], {"acc": 4}, 4 + 5),
])
def test_an_instruction_takes_the_cycles_of_the_manual(core, name, words, setup, want):
    m = machine(words + [NOP] * 8, native=core == "native")
    c = m.cpu
    c.xar[6], c.xar[7] = DATA, DATA + 0x100
    c.sp = 0x8C00
    for k, v in setup.items():
        if k == "xar2":
            c.xar[2] = v
        else:
            setattr(c, k, v)
    steps(m, 1)
    assert m.clock.cycles == want, name


def test_every_entry_of_the_cycle_tables_is_an_instruction():
    keys = {k for k, *_ in TABLE}
    assert set(CYCLES) <= keys and set(TAKEN) <= keys


@pytest.mark.parametrize("core", CORES)
def test_push_of_two_address_registers_takes_their_low_halves(core):
    for op, at in ((0x760D, 0), (0x760F, 2), (0x760C, 4)):
        m = machine([op, 0x0005], native=core == "native")          # PUSH ARn+1:ARn ; PUSH AR1H:AR0H
        m.cpu.sp = 0x8C00
        for i in range(8):
            m.cpu.xar[i] = (0xA0001 + i) + (i << 16)
        steps(m, 2)
        assert list(m.cpu.mem[0x8C00:0x8C04]) == [1 + at, 2 + at, 0xA, 0xB]


@pytest.mark.parametrize("core", CORES)
def test_tis_delay_loop_takes_five_cycles_a_turn(core):
    """DSP28x_usDelay: L: SUBB ACC,#1 ; BF L,GEQ ; LRETR - "9 + 5*LoopCount" with the call."""
    times = []
    for count in (100, 101, 1000):
        m = machine([0x7640, 0x8004, 0x6F00, NOP, 0x1901, 0x56C3, 0xFFFF, 0x0006], native=core == "native")
        m.cpu.acc = count
        while m.cpu.pc != RAM + 2:
            m.cpu.run(1)
        times.append(m.clock.cycles)
    assert times[1] - times[0] == 5 and times[2] - times[0] == 900 * 5
    assert times[0] == 4 + 5 * 101 + 4


@pytest.mark.parametrize("core", CORES)
@pytest.mark.parametrize("between,want", [(0, 4), (1, 3), (2, 2), (3, 1)])
def test_a_read_waits_for_a_write_to_the_same_word(core, between, want):
    m = machine([MOV_MEM_AL] + [NOP] * between + [MOV_AH_MEM], native=core == "native")
    m.cpu.dp = DATA >> 6
    assert steps(m, 2 + between)[-1] == want
    # not for one to the word next to it
    m = machine([MOV_MEM_AL] + [NOP] * between + [MOV_AH_MEM + 1], native=core == "native")
    m.cpu.dp = DATA >> 6
    assert steps(m, 2 + between)[-1] == 1


@pytest.mark.parametrize("core", CORES)
def test_an_address_register_loaded_in_e_is_late_for_d2(core):
    native = core == "native"
    use = 0x92C4                                                    # MOV AL,*+XAR4[0]
    for load, want in (([0x8A00], [1, 4]),                          # MOVL XAR4,@0
                       ([0x8F00, 0x8800], [1, 1]),                  # MOVL XAR4,#0x8800: in D2
                       ([0x8A00, NOP, NOP], [1, 1, 1, 2]),
                       ([0x8B00], [1, 1])):                         # MOVL XAR5,@0: another one
        m = machine(load + [use], native=native)
        m.cpu.dp = DATA >> 6
        m.cpu.mem[DATA], m.cpu.mem[DATA + 1] = 0x8900, 0
        m.cpu.xar[4] = 0x8900
        assert steps(m, len(want)) == want, load


@pytest.mark.parametrize("core", CORES)
def test_a_wide_instruction_at_an_odd_address_after_a_branch(core):
    for odd, want in ((0, 1), (1, 2)):
        words = [0x0040, 0x8010 + odd] + [NOP] * 14 + [NOP] * odd + [0x28A9, 5, 0x28A9, 5]     # LB ; MOV AL,#5 twice
        m = machine(words, native=core == "native")
        assert steps(m, 3) == [4, want, 1]


@pytest.mark.parametrize("core", CORES)
def test_flash_wait_states(core):
    native = core == "native"

    def run(wait, pipe, words, n):
        m = machine(words, FLASH, native)
        m.cpu.set_flash(wait, wait, 3, pipe)
        return sum(steps(m, n))
    short, wide = [NOP] * 64, [0x28A9, 5] * 32
    assert run(0, 1, short, 40) == 40
    # the prefetch brings 4 words in 3 cycles: enough for 16-bit instructions, 1.5 cycles for a 32-bit one
    assert run(2, 1, short, 40) == 2 + 40
    assert run(2, 1, wide, 20) == 2 + 10 * 3 - 1
    # without it every 32 bits are an access
    assert run(2, 0, short, 40) == 2 + 20 * 3 - 1
    assert run(2, 0, wide, 20) == 2 + 20 * 3 - 2
    # a data read from flash waits for the prefetch under way, then for its own access
    m = machine([0x9200] + [NOP] * 63, FLASH, native)               # MOV AL,@0
    m.cpu.set_flash(2, 2, 3, 1)
    m.cpu.dp = (FLASH + 0x400) >> 6
    assert steps(m, 1) == [2 + 3 + 3]
    m = machine([0x9200], native=native)                            # from RAM there is none
    m.cpu.set_flash(2, 2, 3, 1)
    m.cpu.dp = (FLASH + 0x400) >> 6
    assert steps(m, 1) == [3]


@pytest.mark.parametrize("core", CORES)
def test_the_flash_registers_set_the_wait_states(core):
    m = machine([NOP] * 64, FLASH, core == "native")
    assert steps(m, 1) == [16]                                      # 15 after a reset
    fl = m.get("FLASH")
    for off, v in ((6, 0x0202), (7, 3), (0, 1)):
        fl.write(off, v)
    m.cpu.pc = FLASH + 0x20
    assert steps(m, 1) == [3]


@pytest.mark.parametrize("core", CORES)
def test_peripheral_frames(core):
    native = core == "native"

    def run(words, dp, n):
        m = machine(words, native=native)
        m.cpu.dp = dp
        return steps(m, n)
    pf0, pf1, pf2, pf3 = 0x0B00 >> 6, 0x6F80 >> 6, 0x7040 >> 6, 0x6800 >> 6
    assert run([0x9200], pf0, 1) == [1]                             # ADC results: no wait states
    for dp in (pf1, pf2, pf3):
        assert run([0x9200], dp, 1) == [3]                          # a read: two
    assert run([0x9600, 0x9602], pf2, 2) == [1, 1]                  # writes: none
    assert run([0x9600, 0x9602], pf1, 2) == [1, 2]                  # back to back in frame 1: one
    assert run([0x9600, 0x9202], pf3, 2) == [1, 6]                  # a read after a write to another register


HANDLER = 0x8100


@pytest.mark.parametrize("peripherals", [False, True])
@pytest.mark.parametrize("core", CORES)
def test_an_interrupt_costs_nine_cycles_and_the_load_says_so(core, peripherals):
    """SPRUI10A 1.6: nine cycles for the vector and the context save; IRET is 8."""
    if peripherals and core == "python":
        pytest.skip("the native peripherals are part of the core")
    m = machine([0x6F00], native=core == "native", peripherals=peripherals)         # SB $,UNC
    c = m.cpu
    c.mem[HANDLER:HANDLER + 7] = array("H", [NOP, NOP, 0x7622, NOP, 0x7602, NOP, NOP])  # two NOPs, EALLOW, NOP, IRET
    c.mem[0xD40], c.mem[0xD41] = HANDLER, 0
    c.sp = 0x8C00
    m.pie.write(0, 1)
    m.pie.write(2, 1)
    c.ier, c.intm = 1, 0
    m.load_clear()
    m.pie.raise_irq(1, 1)
    assert m.load()["overruns"] == {}
    c.ack = 0
    m.pie.raise_irq(1, 1)                   # again while it waits
    assert steps(m, 5) == [9 + 1, 1, 4, 1, 8]
    got = m.load()
    assert got["overruns"] == {"ADCINT1": 1}
    (h,) = got["handlers"]
    assert (h["name"], h["count"], h["own"], h["longest"]) == ("ADCINT1", 1, 24, 24)
    assert got["busy"] == 1.0
    m.load_clear()
    assert m.load()["handlers"] == [] and m.load()["overruns"] == {}


@pytest.mark.parametrize("core", CORES)
def test_a_handler_inside_a_handler_counts_for_itself(core):
    m = machine([0x6F00], native=core == "native")
    c = m.cpu
    c.mem[HANDLER:HANDLER + 2] = array("H", [0x2910, 0x7602])       # CLRC INTM ; IRET
    c.mem[HANDLER + 16:HANDLER + 18] = array("H", [NOP, 0x7602])
    for g, at in ((0, HANDLER), (8, HANDLER + 16)):
        c.mem[0xD40 + 2 * g], c.mem[0xD41 + 2 * g] = at, 0
    c.sp = 0x8C00
    m.pie.write(0, 1)
    m.pie.write(2, 1)
    m.pie.write(4, 1)
    c.ier, c.intm = 3, 0
    m.load_clear()
    m.pie.raise_irq(1, 1)
    m.pie.raise_irq(2, 1)
    steps(m, 4)
    rows = {h["name"]: h for h in m.load()["handlers"]}
    inner, outer = rows["EPWM1_TZINT"], rows["ADCINT1"]
    assert inner["own"] == inner["longest"] == 9 + 1 + 8
    assert outer["own"] == 9 + 2 + 8 and outer["longest"] == outer["own"] + inner["own"]


# ------------------------------------------------------------------------- CLA
MNOP, MSTOP = (0x7FA0, 0), (0x7F80, 0)
MSG = 0x1480


def cla_machine(prog, kind):
    m = machine([NOP] * 400 + [0x6F00], native=kind != "python" and kind != "jit off", peripherals=kind == "native")
    for i, (msw, lsw) in enumerate(prog):
        m.cpu.mem[0x9000 + 2 * i], m.cpu.mem[0x9001 + 2 * i] = lsw, msw
    cla = m.get("CLA1")
    cla.jit = kind != "jit off"
    cla.write(0, 0)
    cla.write(0x25, 1)          # MIER
    return m, cla


CLAS = ["python", "jit off", "native registers", "native"]


@pytest.mark.parametrize("kind", CLAS)
def test_cla_start_stop_and_overrun(kind):
    """SPRUI10A table 10-3: the first instruction is in D2 six cycles after the
    trigger; MIRUN goes off when MSTOP is there (table 10-19), and a pending
    task's first follows six cycles later."""
    m, cla = cla_machine([MNOP] * 9 + [MSTOP], kind)
    cla.write(0x22, 1)          # MIFRC
    end = 6 + 10 - 1
    t0 = m.clock.cycles
    seen = []
    cla.write(0x22, 1)          # pending
    cla.write(0x22, 1)          # triggered again: lost
    assert cla.read(0x21) == 1 and cla.read(0x26) == 1
    for t in range(1, 2 * end + 3):
        m.run(cycles=1)
        if cla.task_counts[1] > len(seen):
            seen.append(m.clock.cycles - t0)
        assert cla.read(0x26) == (1 if len(seen) < 2 else 0)
    assert seen == [end, 2 * end]
    assert m.load()["overruns"] == {"CLA task 1": 1} and cla.task_longest[1] == 10


@pytest.mark.parametrize("kind", CLAS)
def test_what_the_cla_writes_shows_at_its_time(kind):
    """MMOVIZ MR0,#1.0; 40 MNOPs; MMOV32 to the message RAM; 20 MNOPs; MSTOP."""
    m, cla = cla_machine([(0x7840, 0x3F80)] + [MNOP] * 40 + [(0x74C0, MSG)] + [MNOP] * 20 + [MSTOP], kind)
    t0 = m.clock.cycles
    cla.write(0x22, 1)
    while m.cpu.mem[MSG + 1] != 0x3F80:
        assert m.clock.cycles < t0 + 60
        m.run(cycles=1)
    assert m.clock.cycles - t0 in (6 + 41, 6 + 42)
    assert cla.read(0x26) == 1                      # still running


@pytest.mark.parametrize("kind", CLAS)
def test_what_the_cla_reads_is_of_its_time(kind):
    """A message the CPU writes 30 cycles after the trigger: seen by the read
    after 40 instructions, not by the one after 10."""
    m, cla = cla_machine([MNOP] * 10 + [(0x7480 | 0x10, 0x1500)]      # MUI32TOF32 MR1,@0x1500
                         + [MNOP] * 29 + [(0x7480 | 0x20, 0x1500)] + [MSTOP], kind)
    m.clock.after(30, lambda: m.cpu.wr16(0x1500, 7), "msg")
    cla.write(0x22, 1)
    m.run(cycles=100)
    assert cla.read(0x35) == 0 and cla.read(0x39) == 0x40E0     # MR1 = 0, MR2 = 7.0


@pytest.mark.parametrize("kind", CLAS)
def test_a_cla_task_that_never_ends_keeps_the_cla(kind):
    m, cla = cla_machine([(0x798E, 0)] + [MNOP] * 3 + [MSTOP], kind)      # MBCNDD to itself, always
    cla.write(0x22, 1)
    m.run(cycles=50_000)
    cla.write(0x22, 1)
    assert cla.read(0x26) == 1 and cla.task_counts[1] == 0 and cla.read(0x20) == 1


# --------------------------------------------------------------- delay loops
DELAY = [0x2B41,                # MOV *-SP[1],#0
         0xF600 | 9, NOP,       # L: RPT #9 || NOP
         0x0A41,                # INC *-SP[1]
         0x1B41, 200,           # CMP *-SP[1],#200
         0x68FB,                # SB L,LO
         NOP, 0x6F00]


@pytest.mark.parametrize("at", [RAM, RAM + 1, FLASH])
@pytest.mark.parametrize("core", CORES)
def test_a_delay_loop_skipped_takes_as_long_as_it_does(core, at):
    took = []
    for hook in (False, True):
        m = machine(DELAY, at, core == "native")
        m.cpu.set_flash(2, 2, 3, 1)
        m.cpu.sp = 0x8C00
        if hook:
            assert m.install_delay_loops(at, at + 20) == [at + 1]
        n0 = m.cpu.insn_count
        while m.cpu.pc != at + 7 or m.cpu.wait_left:
            m.run(cycles=1)
        took.append(m.clock.cycles)
        assert (m.cpu.insn_count - n0 < 40) == hook
        assert m.cpu.mem[0x8BFF] == 200
    assert abs(took[0] - took[1]) <= 2


@pytest.mark.parametrize("peripherals", [False, True])
def test_a_pwm_keeps_its_period_whatever_the_cpu_does(peripherals):
    """Its turning points fall inside instructions of 8 cycles; the slave the
    sync pulse resets stays in step."""
    m = machine([0x7640, 0x8010] + [NOP] * 14 + [0x0006], native=peripherals, peripherals=peripherals)      # LCR ; LRETR
    m.cpu.mem[RAM + 2], m.cpu.mem[RAM + 3] = 0x0040, 0x8000                                                  # LB
    m.cpu.sp = 0x8C00
    one, two = m.epwm[1], m.epwm[2]
    for e, phsen in ((one, 0), (two, 4)):
        e.write(0x05, 1002)
        e.write(0x19, 0x0A00)           # SOCA at zero
        e.write(0x1A, 0x0100)
        e.write(0x00, 0x0010 | phsen)
    t0, n0 = m.clock.cycles, one.socas
    first = one.anchor_t
    m.run(cycles=1003 * 400)
    assert one.socas - n0 == 400 and two.periods >= 400
    assert (one.anchor_t - first) % 1003 == 0 and one.counter() == two.counter()


@pytest.mark.parametrize("peripherals", [False, True])
@pytest.mark.parametrize("off", [0x00, 0x05])
def test_a_turning_point_inside_the_instruction_that_writes_tbctl_is_not_lost(off, peripherals):
    """OR @TBCTL,#0 waits two cycles for its read: when TBCTR gets to zero just
    then, its SOCA is still given although the write sets the counter's time anew."""
    for nops in (1, 2, 3, 6):
        m = machine([0x1A00 | off, 0] + [NOP] * nops + [0x6F00 | -(nops + 2) & 0xFF], native=peripherals,
                    peripherals=peripherals)
        m.cpu.dp = 0x6800 >> 6
        one = m.epwm[1]
        for r, v in ((0x05, 1002), (0x19, 0x0A00), (0x1A, 0x0100), (0x00, 0x0018)):       # PRDLD = 1: TBPRD at once
            one.write(r, v)
        m.run(cycles=1003 * 50)
        assert one.socas == 50, nops


@pytest.mark.parametrize("core", CORES)
def test_a_cpu_timer_that_runs_out_inside_the_instruction_that_writes_it_still_interrupts(core):
    m = machine([NOP], native=core == "native")
    t = m.get("CPUTIMER")
    t.write(8 + 2, 99)          # TIMER1: PRD
    t.write(8 + 3, 0)
    t.write(8 + 4, 0x4020)      # TCR: TIE, TRB
    m.clock.cycles += 102       # the writing instruction waited past the end of the period
    t.write(8 + 4, 0x4000)
    assert m.cpu.ifr == 1 << 12 and t.read(8 + 4) & 0x8000


@pytest.mark.parametrize("core", CORES)
def test_a_handler_behind_the_iret_before_it_is_fetched_anew(core):
    """Two interrupts wait; the second's handler is the code behind the first
    one's IRET: a discontinuity all the same, with the wait states of the flash."""
    m = machine([0x7602, NOP, NOP, NOP], FLASH, core == "native")           # IRET ; NOPs
    c = m.cpu
    c.mem[RAM] = 0x6F00                                                     # SB $,UNC
    c.pc, c.sp = RAM, 0x8C00
    c.set_flash(2, 2, 3, 1)
    for g, at in ((0, FLASH), (8, FLASH + 1)):
        c.mem[0xD40 + 2 * g], c.mem[0xD41 + 2 * g] = at & 0xFFFF, at >> 16
    m.pie.write(0, 1)
    m.pie.write(2, 1)
    m.pie.write(4, 1)
    c.ier, c.intm = 3, 0
    m.pie.raise_irq(1, 1)
    m.pie.raise_irq(2, 1)
    assert steps(m, 2) == [9 + 2 + 8, 9 + 2 + 1]


@pytest.mark.parametrize("core", CORES)
def test_a_repeated_instruction_that_writes_an_address_register_is_late_too(core):
    store, use = [0x28A4, 0x8900], [0x92C4]                         # MOV @AR4,#0x8900 ; MOV AL,*+XAR4[0]
    for words, want in ((store + use, [1, 4]), ([0xF601] + store + use, [3, 4]),
                        ([0xF601] + store + [NOP] * 2 + use, [3, 1, 1, 2])):
        assert steps(machine(words, native=core == "native"), len(want)) == want


def test_load_puts_words_into_the_memory():
    m = machine([NOP])
    m.cpu.load(DATA, [0x7700, 1])
    assert list(m.cpu.mem[DATA:DATA + 2]) == [0x7700, 1]


@pytest.mark.parametrize("core", CORES)
def test_the_load_cleared_inside_a_handler_counts_the_rest_of_it(core):
    m = machine([0x6F00], native=core == "native")
    c = m.cpu
    c.mem[HANDLER:HANDLER + 3] = array("H", [NOP, 0x2910, 0x7602])              # NOP ; CLRC INTM ; IRET
    c.mem[HANDLER + 16:HANDLER + 19] = array("H", [NOP, NOP, 0x7602])
    for g, at in ((0, HANDLER), (8, HANDLER + 16)):
        c.mem[0xD40 + 2 * g], c.mem[0xD41 + 2 * g] = at, 0
    c.sp = 0x8C00
    for off in (0, 2, 4):
        m.pie.write(off, 1)
    c.ier, c.intm = 3, 0
    m.pie.raise_irq(1, 1)
    steps(m, 2)
    m.pie.raise_irq(2, 1)
    steps(m, 1)                                                     # the first NOP of the inner one
    m.load_clear()
    steps(m, 3)
    got = m.load()
    rows = {h["name"]: (h["count"], h["own"], h["longest"]) for h in got["handlers"]}
    assert rows == {"EPWM1_TZINT": (1, 9, 19), "ADCINT1": (1, 8, 9 + 1 + 2 + 19 + 8)}
    assert got["busy"] == 1.0
    m.load_clear()
    assert m.load()["handlers"] == []


@pytest.mark.parametrize("kind", CLAS)
def test_the_load_cleared_inside_a_cla_task_counts_the_rest_of_it(kind):
    m, cla = cla_machine([MNOP] * 99 + [MSTOP], kind)
    cla.write(0x22, 1)
    m.run(cycles=90)
    m.load_clear()
    m.run(cycles=15)
    got = m.load()
    assert got["cla_busy"] == 1.0 and got["tasks"][0]["count"] == 1 and got["tasks"][0]["longest"] == 100
    cla.write(0x22, 1)
    m.run(cycles=200)
    assert m.load()["tasks"][0]["own"] == 15 + 100


@pytest.mark.parametrize("kind", ["python", "jit off", "native registers"])
@pytest.mark.parametrize("words", [[NOP], [0xF6FF, NOP]])
def test_cla_reads_keep_their_order_among_events_in_a_long_instruction(kind, words):
    """Two messages and the task's two reads fall into RPT #255 || NOP."""
    m, cla = cla_machine([MNOP] * 10 + [(0x7480 | 0x10, 0x1500)] + [MNOP] * 29 + [(0x7480 | 0x20, 0x1500)] + [MSTOP],
                         kind)
    m.cpu.mem[RAM:RAM + len(words)] = array("H", words)
    for t, v in ((30, 7), (50, 9)):
        m.clock.after(t, lambda v=v: m.cpu.wr16(0x1500, v), "msg")
    cla.write(0x22, 1)
    m.run(cycles=100)
    assert cla.read(0x35) == 0 and cla.read(0x39) == 0x40E0         # MR1 = 0, MR2 = 7.0


@pytest.mark.parametrize("kind", CLAS)
@pytest.mark.parametrize("words", [[NOP], [0xF6FF, NOP]])
def test_cla_reads_keep_their_order_around_a_conversion_in_a_long_instruction(kind, words):
    """The second of two back to back falls between the two reads of ADCRESULT0."""
    m, cla = cla_machine([MNOP] + [(0x7480 | 0x10, 0x0B00)] + [MNOP] * 99 + [(0x7480 | 0x20, 0x0B00)] + [MSTOP], kind)
    m.cpu.mem[RAM:RAM + len(words)] = array("H", words)
    values = iter([0, 0x80])
    m.adc.source = lambda ch: next(values)
    m.adc.write(0x20, 6)        # ADCSOC0CTL
    cla.write(0x22, 1)
    m.adc.write(0x1A, 1)        # ADCSOCFRC1
    m.adc.write(0x1A, 1)
    m.run(cycles=150)
    assert cla.read(0x35) == 0 and cla.read(0x39) == 0x4300         # MR1 = 0, MR2 = 128.0


@pytest.mark.parametrize("kind", CLAS)
def test_a_cla_task_that_resets_the_cla_and_stops(kind):
    m, cla = cla_machine([(0x7880, 2), (0x75C0, 0x1410), MSTOP], kind)      # MMOVXI MR0,#2 ; MMOV16 @MCTL,MR0
    cla.write(0x22, 1)
    m.run(cycles=100)
    assert cla.read(0x26) == 0 and cla.task_counts[1] == 0


@pytest.mark.parametrize("kind", CLAS)
@pytest.mark.parametrize("words", [[NOP], [0xF6FF, NOP]])
def test_a_queued_cla_task_starts_when_the_one_before_ended(kind, words):
    """Whatever the CPU does meanwhile (RPT #255 || NOP)."""
    m, cla = cla_machine([MNOP] * 9 + [MSTOP], kind)
    m.cpu.mem[RAM:RAM + len(words)] = array("H", words)
    cla.write(0x22, 1)
    cla.write(0x22, 1)
    m.run(cycles=40)
    assert cla.task_counts[1] == 2 and cla.read(0x26) == 0


@pytest.mark.parametrize("kind", CLAS)
def test_a_task_forced_after_the_end_of_another_starts_from_there(kind):
    """RPT #99 || MOV @MIFRC,AL: each of the writes comes at its own cycle."""
    m, cla = cla_machine([MNOP] * 9 + [MSTOP], kind)
    c = m.cpu
    c.mem[RAM:RAM + 2] = array("H", [0xF663, MOV_MEM_AL | 0x22])
    c.dp, c.acc = 0x1400 >> 6, 1
    m.run(cycles=100)
    assert cla.task_counts[1] == 6                                  # 1 + 99 cycles, 15 each


@pytest.mark.parametrize("kind", CLAS)
def test_a_cla_register_read_inside_a_task_changes_nothing(kind):
    """MMOVXI MR0,#1 ; MMOV16 @0x1500,MR0 ; MMOVXI MR0,#2 ; MSTOP, then a task that stores MR0."""
    store = (0x75C0, 0x1500)
    m, cla = cla_machine([(0x7880, 1)] + [MNOP] * 20 + [store, (0x7880, 2), MSTOP, store, MSTOP], kind)
    cla.write(1, 2 * 24)        # MVECT2
    cla.write(0x25, 3)
    cla.write(0x22, 1)
    m.run(cycles=15)
    assert cla.read(0x26) == 1 and cla.read(0x30) in (0, 1)
    m.run(cycles=40)
    cla.write(0x22, 2)
    m.run(cycles=40)
    assert cla.task_counts[2] == 1 and m.cpu.rd16(0x1500) == 2


@pytest.mark.parametrize("peripherals", [False, True])
def test_events_inside_an_instruction_that_writes_an_epwm_keep_their_order(peripherals):
    """RPT #120 || MOV @ETCLR,AL: a conversion ends in it before ePWM1 turns."""
    m = machine([0xF678, MOV_MEM_AL | 0x1C], native=peripherals, peripherals=peripherals)
    seen = []
    m.adc.int_listeners.append(lambda n: seen.append("ADC"))
    pwm = m.epwm[1]
    pwm.boundary_listeners.append(lambda e, kind: seen.append(kind))
    pwm.write(5, 99)
    pwm.write(0, 0)                                                 # up, TBCLK = SYSCLKOUT
    m.adc.write(0x8, 0x20)                                          # ADCINT1 <- EOC0
    m.adc.write(0x20, 6)
    m.adc.write(0x1A, 1)
    m.cpu.dp, m.cpu.acc = 0x6800 >> 6, 0
    m.run(cycles=100)
    assert seen == ["ADC", "prd", "zero"]


@pytest.mark.parametrize("peripherals", [False, True])
def test_a_slave_epwm_loses_no_events_in_an_instruction_that_writes_its_master(peripherals):
    """RPT #255 || MOV @ETCLR,AL, twice: as many starts of conversion as with short instructions."""
    socas = []
    for words in ([0xF6FF, MOV_MEM_AL | 0x1C] * 2, [NOP]):
        m = machine(words, native=peripherals, peripherals=peripherals)
        m.cpu.mem[RAM + len(words):RAM + 600] = array("H", [NOP] * (600 - len(words)))
        master, slave = m.epwm[1], m.epwm[2]
        slave.write(5, 24)
        slave.write(0x19, 0x0900)                                   # SOCA at zero
        slave.write(0x1A, 0x0100)
        slave.write(3, 1)
        slave.write(0, 0x4)                                         # PHSEN
        master.boundary_listeners.append(lambda e, kind: None)
        master.write(5, 99)
        master.write(0, 0x10)                                       # SYNCO at zero
        m.cpu.dp, m.cpu.acc = 0x6800 >> 6, 0
        m.run(cycles=512)
        m.cpu.run(max(0, 514 - m.clock.cycles))
        m.run(cycles=1)
        socas.append(slave.socas)
    assert socas[0] == socas[1] > 15
