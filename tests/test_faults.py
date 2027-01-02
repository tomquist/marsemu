"""Faults of the Cortex-M4 that Unicorn does not raise, and how they are taken."""
import struct

import pytest

from marsemu.core import guard, machine
from marsemu.core.machine import (BFARVALID, DEBUGEVT, DIVBYZERO, FORCED, IACCVIOL, INVPC, INVSTATE, NOCP, PRECISERR,
                                  STKERR, UNALIGNED, UNDEFINSTR, UNSTKERR, VECTTBL)
from test_strict import SPIN, chip

RAM, SP = 0x20000100, 0x20010000
CCR, SHCSR, CPACR, VTOR = 0xE000ED14, 0xE000ED24, 0xE000ED88, 0xE000ED08
FPCCR, FPCAR = 0xE000EF34, 0xE000EF38
HARD, MEM, BUS, USAGE, SVC = 3, 4, 5, 6, 11
NOP, BX_LR = "00bf", "7047"
SVC0, UDF, CPSID_I, CPSID_F, PUSH = "00df", "00de", "72b6", "71b6", "01b4"

needs_guard = pytest.mark.skipif(guard.ON_INSN is None, reason="the C extension core._guard is not built")


def cpu(code, r2=0, r3=0, strict=True, handler="", fpu=True, enabled=True, **regs):
    """A chip about to run ``code`` (hex); all exceptions share ``handler``.  ``enabled``: the
    handlers of the three configurable faults."""
    m = chip(bytes.fromhex(code) + SPIN, bytes.fromhex(handler) + SPIN, strict=strict)
    m.set_reg("r2", r2)
    m.set_reg("r3", r3)
    for r, v in regs.items():
        m.set_reg(r, v)
    if fpu:
        m.bus.write(CPACR, 0xF00000)
    if enabled:
        m.bus.write(SHCSR, 0x70000)
    return m


def run(m, cycles=200):
    m.run(cycles=cycles)
    return m


def taken(m):
    """Active exceptions, CFSR, and the PC in the frame on the main stack."""
    return m.nvic.active, m.nvic.cfsr, m.r32(m.reg("sp") + 0x18)


ALWAYS = {"ldrd r0,r1,[r2]": "d2e90001", "strd r0,r1,[r2]": "c2e90001", "ldm.w r2,{r0,r1}": "92e80300",
          "stm r2!,{r0,r1}": "03c2", "ldmdb r2,{r0,r1}": "12e90300", "vldr s0,[r2]": "92ed000a",
          "vstm r2,{s0-s3}": "82ec040a", "ldrex r0,[r2]": "52e8000f", "strex r0,r1,[r2]": "42e80010",
          "strexh r0,r1,[r2]": "c2e8501f"}
TRAPPED = {"ldr r0,[r2]": "1068", "strh r0,[r2]": "1080", "ldr r0,[r2,r3]": "d058", "ldr.w r0,[r2,#4]": "d2f80400",
           "ldr.w r0,[r2,r3,lsl #2]": "52f82300", "ldr r0,[r2],#4": "52f8040b", "ldr r0,[r2,#-4]": "52f8040c",
           "tbh [r2,r3,lsl #1]": "d2e813f0"}


# ------------------------------------------------------------------ unaligned accesses
@needs_guard
@pytest.mark.parametrize("op", ALWAYS.values(), ids=ALWAYS)
def test_these_need_an_aligned_address_whatever_the_settings(op):
    before = bytes(range(32))
    m = cpu(op, RAM + 1)
    m.write(RAM, before)
    run(m)
    assert taken(m) == ([USAGE], UNALIGNED, 0x08000200) and m.read(RAM, 32) == before
    assert m.reg("r2") == RAM + 1 and [v["kind"] for v in m.violations()] == ["fault"]
    m = run(cpu(op, RAM + 4))
    assert m.nvic.active == [] and m.violations() == []


@needs_guard
@pytest.mark.parametrize("op", TRAPPED.values(), ids=TRAPPED)
@pytest.mark.parametrize("strict", [True, False])
def test_other_unaligned_accesses_fault_with_unalign_trp_only(op, strict):
    # tbh: its table is all zero, so it goes to the instruction after it
    m = cpu(op, RAM + 1, strict=strict)
    m.write(RAM - 8, bytes(32))
    assert run(m).nvic.active == []
    m = cpu(op, RAM + 1, strict=strict)
    m.bus.write(CCR, 0x208)
    assert taken(run(m)) == ([USAGE], UNALIGNED, 0x08000200)


#: with r2 = RAM, r5 = RAM + 2, r6 = RAM + 1, r3 = 1, r7 = 2, lr = all ones, at 0x08000202:
#: the address that makes the instruction fault with UNALIGN_TRP, or None
ADDRESSES = [
    ("strh r0,[r2,r3]", "d052", RAM+1),
    ("ldrh r0,[r2,r3]", "d05a", RAM+1),
    ("ldrsh r0,[r2,r3]", "d05e", RAM+1),
    ("str r0,[r5,#4]", "6860", RAM+6),
    ("ldrh r0,[r6,#2]", "7088", RAM+3),
    ("ldr.w r0,[r2,#0x102]", "d2f80201", RAM+0x102),
    ("ldr.w r0,[r2,r3,lsl #1]", "52f81300", RAM+2),
    ("ldr r0,[r2,#-3]!", "52f8030d", RAM-3),
    ("ldr r0,[r2,#3]!", "52f8030f", RAM+3),
    ("ldr.w r0,[pc,#6]", "dff80600", 0x0800020A),
    ("ldr.w r0,[pc,#-2]", "5ff80200", 0x08000202),
    ("ldrex r0,[r5,#8]", "55e8020f", RAM+10),
    ("ldrd r0,r1,[r5,#8]", "d5e90201", RAM+10),
    ("ldrd r0,r1,[r5],#8", "f5e80201", RAM+2),
    ("strd r0,r1,[r5,#-8]!", "65e90201", RAM-6),
    ("vldr s0,[r5,#-8]", "15ed020a", RAM-6),
    ("vldmia r5!,{s0}", "b5ec010a", RAM+2),
    ("ldrh r0,[r5]", "2888", None),
    ("strh r0,[r5]", "2880", None),
    ("ldrh r0,[r2,r7]", "d05b", None),
    ("ldr r0,[r2,r7]", "d059", RAM+2),
    ("ldrsh.w r0,[r5]", "b5f90000", None),
    ("strh.w r0,[r6,#0x101]", "a6f80101", None),
    ("ldr r0,[r2],#1", "52f8010b", None),
    ("ldr.w r0,[r2,r3,lsl #2]", "52f82300", None),
    ("ldrex r0,[r2,#4]", "52e8010f", None),
    ("ldrexb r0,[r6]", "d6e84f0f", None),
    ("tbb [r6,r3]", "d6e803f0", None),
    ("ldrd r0,r1,[pc,#4]", "dfe90101", None),
    ("vldr s0,[pc,#4]", "9fed010a", None),
    ("vmov s2,s3,r0,r6", "46ec110a", None),
    ("ldrh.w pc,[r2,#1]: a hint", "b2f801f0", None),
]


@needs_guard
@pytest.mark.parametrize("name, op, addr", ADDRESSES, ids=[a[0] for a in ADDRESSES])
def test_the_address_of_every_kind_of_load_and_store(name, op, addr):
    m = cpu(NOP + op, RAM, 1, r5=RAM + 2, r6=RAM + 1, r7=2)
    m.write(RAM - 8, bytes(24))
    m.bus.write(CCR, 0x208)
    run(m)
    assert (m.nvic.active, m.nvic.cfsr) == (([USAGE], UNALIGNED) if addr else ([], 0))
    assert addr is None or f"unaligned access to 0x{addr:08x} at pc=0x08000202" in m.fault


@needs_guard
def test_strb_and_aligned_accesses_pass_with_unalign_trp():
    m = cpu("1070" "1280", RAM + 1)                 # strb r0,[r2] ; strh r2,[r2]
    m.set_reg("r2", RAM + 2)
    m.bus.write(CCR, 0x208)
    assert run(m).nvic.active == []


@needs_guard
def test_an_instruction_that_an_it_block_skips_does_not_fault():
    # cmp r3,#0 ; it ne ; ldrdne r0,r1,[r2]
    for r3, active in ((0, []), (1, [USAGE])):
        assert run(cpu("002b18bfd2e90001", RAM + 1, r3)).nvic.active == active
    # cmp r3,#0 ; ite ne ; movne r4,#1 ; ldrdeq r0,r1,[r2]
    for r3, active in ((0, [USAGE]), (1, [])):
        assert run(cpu("002b14bf0124d2e90001", RAM + 1, r3)).nvic.active == active


@needs_guard
@pytest.mark.parametrize("op", [*ALWAYS.values(), *TRAPPED.values(), "90fbf3f0", "9058", "52f82200"],
                         ids=[*ALWAYS, *TRAPPED, "sdiv", "ldr r0,[r2,r2]", "ldr.w r0,[r2,r2,lsl #2]"])
@pytest.mark.parametrize("then", ["1360", "20b5", "1ded000a", "c4bf0127"],
                         ids=["str r3,[r2]", "push {r5,lr}", "vldr s0,[sp]", "two blocks"])
def test_a_fault_inside_an_it_block_leaves_everything_as_it_was(op, then):
    # nop ; ittt eq ; moveq r5,#1 ; op ; then
    m = cpu("00bf" "02bf" "0125" + op + then, RAM + 1, 0, xpsr=0x41000000, r0=7)
    before, below = m.read(RAM, 32), m.read(SP - 0x40, 0x20)
    m.bus.write(CCR, 0x218)
    if then == "c4bf0127":                      # the block ends with the op: itt eq
        m.load_flash(bytes.fromhex("04bf"), 0x202)
    run(m)
    active, cfsr, pc = taken(m)
    assert active == [USAGE] and cfsr in (UNALIGNED, DIVBYZERO) and pc == 0x08000206
    r0, _, r2, r3 = struct.unpack("<4I", m.read(m.reg("sp"), 16))
    assert (r0, r2, r3, m.reg("r5"), m.reg("sp")) == (7, RAM + 1, 0, 1, SP - 0x20)
    assert m.read(RAM, 32) == before and m.read(SP - 0x40, 0x20) == below and m.reg("s0") == 0
    # the ITSTATE of the op, for the return to it
    psr = m.r32(m.reg("sp") + 0x1C)
    assert psr >> 8 & 0xFC | psr >> 25 & 3 == (8 if then == "c4bf0127" else 4)
    assert [v["kind"] for v in m.violations()] == ["fault"]


@needs_guard
@pytest.mark.parametrize("cycles", range(1, 7))
def test_a_slice_that_ends_inside_an_it_block_skips_no_check(cycles):
    # nop ; itttt eq ; 2 x moveq r5,#1 ; ldrdeq r0,r1,[r2] ; moveq r5,#2
    m = cpu("00bf" "01bf" "0125" "0125" "d2e90001" "0225", RAM + 1, xpsr=0x41000000)
    run(m, cycles)
    run(m)
    assert taken(m) == ([USAGE], UNALIGNED, 0x08000208) and m.reg("r5") == 1


@needs_guard
@pytest.mark.parametrize("op", ["d550", "42f80350"])
def test_an_index_register_does_not_bring_a_faulting_store_back_to_memory(op):
    # it eq ; streq r5,[r2,r3]: r3 is large
    m = cpu("08bf" + op, RAM + 1 - 0x2F000000 & 0xFFFFFFFF, 0x2F000000, r5=0x55, xpsr=0x41000000)
    m.bus.write(CCR, 0x208)
    m.write(0x20000000, bytes(0x1000))
    run(m)
    assert taken(m) == ([USAGE], UNALIGNED, 0x08000202) and m.read(0x20000000, 0x1000) == bytes(0x1000)


@needs_guard
def test_an_svc_after_a_fault_inside_an_it_block_is_not_taken():
    # itt eq ; udiveq r0,r0,r3 ; svceq 0
    m = cpu("04bf" "b0fbf3f0" + SVC0, xpsr=0x41000000)
    m.bus.write(CCR, 0x210)
    run(m)
    assert taken(m) == ([USAGE], DIVBYZERO, 0x08000202) and not m.nvic.irq_count[SVC]


@needs_guard
@pytest.mark.parametrize("sysm, reg, before, value", [
    ("10", "primask", 0, 1), ("11", "basepri", 0, 0x10), ("12", "basepri", 0x80, 0x10), ("13", "faultmask", 0, 1),
    ("14", "control", 0, 1), ("14", "control", 0, 2), ("08", "msp", SP, RAM), ("09", "psp", RAM + 0x200, RAM)])
def test_an_msr_after_a_fault_inside_an_it_block_is_not_done(sysm, reg, before, value):
    # itt eq ; sdiveq r0,r0,r3 ; msreq <reg>,r5
    m = cpu("04bf" "90fbf3f0" "85f3" + sysm + "88", r5=value, xpsr=0x41000000, psp=RAM + 0x200)
    m.set_reg(reg, before)
    m.bus.write(CCR, 0x210)
    m.nvic.prio[USAGE] = 0
    run(m)
    assert taken(m) == ([USAGE], DIVBYZERO, 0x08000202)
    assert m.reg(reg) == (SP - 0x20 if reg == "msp" else before)
    assert m.reg("psp") == RAM + 0x200


@needs_guard
def test_an_exception_return_after_a_fault_inside_an_it_block_is_not_taken():
    # svc 0 ; the handler: cmp r3,r3 ; itt eq ; sdiveq r0,r0,r3 ; bxeq lr
    m = cpu(SVC0, handler="9b42" "04bf" "90fbf3f0" + BX_LR)
    m.bus.write(CCR, 0x210)
    m.nvic.prio[SVC] = 0x80
    m.run(cycles=25)
    assert m.nvic.cfsr == DIVBYZERO and m.nvic.active[:2] == [SVC, USAGE]


@needs_guard
def test_a_return_into_an_it_block_goes_on_with_it():
    # The handler has an IT block of its own: cmp r3,r3 ; it eq ; nopeq.
    # ittt eq ; vmoveq.f32 s0,#1.0 ; vmoveq.f32 s1,#1.0 ; ldrdeq r4,r5,[r2,#4]; the handler turns the
    # FPU on: str r3,[r6] ; bx lr
    m = cpu("02bf" "b7ee000a" "f7ee000a" "d2e90145", RAM + 1, 0xF00000, fpu=False,
            handler="9b42" "08bf" "00bf" "3360" + BX_LR, r6=CPACR, r5=9, xpsr=0x41000000)
    run(m, 1000)
    assert m.reg("s0") == m.reg("s1") == 0x3F800000 and m.reg("r5") == 9
    assert m.nvic.cfsr == NOCP | UNALIGNED
    assert "unaligned access to 0x20000105 at pc=0x0800020a" in m.fault


@needs_guard
def test_an_unaligned_peripheral_access_inside_an_it_block_is_listed_once():
    # ite eq ; ldreq r0,[r2] ; movne r4,#1 ; ldr r1,[r2]
    m = run(cpu("0cbf" "1068" "0124" "1168", 0x40021001, xpsr=0x41000000))
    assert [(v["pc"], v["count"]) for v in m.violations()] == [(0x08000202, 1), (0x08000206, 1)]


@needs_guard
def test_code_in_ram_is_checked_too():
    m = cpu("1047", 0x20000201)                     # bx r2
    m.write(0x20000200, bytes.fromhex("d3e90001") + SPIN)       # ldrd r0,r1,[r3]
    m.set_reg("r3", RAM + 2)
    assert taken(run(m)) == ([USAGE], UNALIGNED, 0x20000200)


@needs_guard
@pytest.mark.parametrize("addr", [0x40021001, 0xE000ED15])
def test_an_unaligned_access_to_a_peripheral_is_listed_and_done(addr):
    m = run(cpu("1068" "0124", addr))               # ldr r0,[r2] ; movs r4,#1
    assert m.reg("r4") == 1 and m.nvic.active == []
    v, = m.violations()
    assert f"0x{addr:08x}" in v["text"] and not v["note"] and v["pc"] == 0x08000200


# ------------------------------------------------------------------ division, FPU
@needs_guard
@pytest.mark.parametrize("op", ["90fbf3f0", "b0fbf3f0"], ids=["sdiv", "udiv"])
@pytest.mark.parametrize("strict", [True, False])
def test_division_by_zero_faults_with_div_0_trp_only(op, strict):
    m = run(cpu(op, r0=5, strict=strict))
    assert m.reg("r0") == 0 and m.nvic.active == []
    m = cpu(op, r0=5, strict=strict)
    m.bus.write(CCR, 0x210)
    assert taken(run(m)) == ([USAGE], DIVBYZERO, 0x08000200)
    m = cpu(op, r0=6, r3=2, strict=strict)
    m.bus.write(CCR, 0x210)
    assert run(m).reg("r0") == 3


@needs_guard
def test_firmware_turns_the_trap_on_itself():
    # str r3,[r2] ; sdiv r0,r0,r1
    m = run(cpu("1360" "90fbf1f0", CCR, 0x210, strict=False))
    assert m.nvic.active == [USAGE] and m.nvic.cfsr == DIVBYZERO


@needs_guard
def test_the_fpu_needs_cpacr():
    op = "b7ee000a"                                 # vmov.f32 s0,#1.0
    m = run(cpu(op, fpu=False))
    assert taken(m) == ([USAGE], NOCP, 0x08000200)
    assert run(cpu(op)).nvic.active == []
    m = run(cpu("1360" + op, CPACR, 0xF00000, fpu=False))
    assert m.nvic.active == [] and m.reg("s0") == 0x3F800000


# ------------------------------------------------------------------ lazy stacking
def frame_s0(handler, strict=True, **kw):
    """s0 after an SVC whose ``handler`` ends with str r3,[sp,#0x20] ; bx lr: it puts
    2.0 where the frame has s0.  r2 = FPCCR, r4 = what the handler read there."""
    m = cpu("b7ee000a" + SVC0, FPCCR, 0x40000000, strict, handler + "0893" + BX_LR, **kw)
    return run(m)


@needs_guard
def test_an_untouched_fp_context_is_not_loaded_from_the_frame():
    m = frame_s0("1468")                            # ldr r4,[r2]
    assert m.reg("s0") == 0x3F800000 and m.reg("r4") & 0xC000000B == 0xC0000009     # LSPACT, THREAD
    assert m.bus.read(FPCAR) == SP - 0x68 + 0x20 and not m.bus.read(FPCCR) & 1


@needs_guard
def test_an_fp_instruction_in_the_handler_ends_the_lazy_state():
    m = frame_s0("f7ee000a" "1468")                 # vmov.f32 s1,#1.0 ; ldr r4,[r2]
    assert m.reg("s0") == 0x40000000 and not m.reg("r4") & 1


def test_without_lazy_stacking_the_frame_is_loaded():
    m = cpu("b7ee000a" + SVC0, r3=0x40000000, handler="0893" + BX_LR)
    m.bus.write(FPCCR, 0x80000000)
    assert run(m).reg("s0") == 0x40000000
    assert frame_s0("1468", strict=False).reg("s0") == 0x40000000


def test_without_automatic_stacking_the_frame_is_small_and_the_handler_shares_the_registers():
    # vmov.f32 s0,#1.0 ; svc 0 - vmov.f32 s0,#2.0 ; mov r4,sp ; bx lr
    m = cpu("b7ee000a" + SVC0, handler="b0ee000a" "6c46" + BX_LR)
    m.bus.write(FPCCR, 0)
    run(m)
    assert m.reg("s0") == 0x40000000 and m.reg("r4") == SP - 0x20


def test_without_automatic_stacking_the_fpscr_survives_an_exception():
    # vmov.f32 s0,#1.0 ; vcmp.f32 s0,s0 ; svc 0 ; vmov.f32 s0,#1.0 ; vmrs r5,fpscr - vmrs r4,fpscr ; bx lr
    m = cpu("b7ee000a" "b4ee400a" + SVC0 + "b7ee000a" "f1ee105a", handler="f1ee104a" + BX_LR)
    m.bus.write(FPCCR, 0)
    run(m)
    assert m.reg("r4") == m.reg("r5") == 0x60000000              # Z, C
    # the same in a handler that PendSV (at 0x08000380: bx lr) interrupts:
    # vcmp.f32 s0,s0 ; str r3,[r2] ; vmov.f32 s0,#1.0 ; vmrs r4,fpscr
    m = cpu(SVC0, 0xE000ED04, 1 << 28, handler="b4ee400a" "1360" "b7ee000a" "f1ee104a")
    vectors(m, 14, 0x08000381)
    m.load_flash(bytes.fromhex(BX_LR), 0x380)
    m.nvic.prio[SVC] = 0x80
    m.bus.write(FPCCR, 0)
    run(m)
    assert m.nvic.irq_count[14] == 1 and m.reg("r4") == 0x60000000


# ------------------------------------------------------------------ priorities and escalation
def test_svc_that_cannot_preempt_is_a_hard_fault():
    m = run(cpu(SVC0))
    assert m.nvic.active == [SVC]
    m = run(cpu(CPSID_I + SVC0))
    assert taken(m) == ([HARD], 0, 0x08000204) and m.nvic.hfsr == FORCED
    m = cpu(SVC0, handler=SVC0)                     # an SVC in the SVC handler
    assert run(m).nvic.active == [SVC, HARD] or m._locked


def test_a_fault_with_faultmask_set_locks_up():
    for op in (UDF, SVC0):
        m = run(cpu(CPSID_F + op))
        assert m._locked and m.nvic.active == []


def test_an_exception_return_clears_faultmask():
    m = run(cpu(SVC0 + UDF, handler=CPSID_F + BX_LR))
    assert m.nvic.cfsr == UNDEFINSTR and m._locked is None       # the UDF reached a handler


def test_a_fault_costs_no_more_time_than_the_instructions_took():
    m = cpu("1068", 0x30000000)                     # ldr r0,[r2]
    m.run(cycles=10_000, until=lambda: m.nvic.active)
    assert m.nvic.active == [BUS] and m.clock.cycles < 10 + 12     # the exception's entry


def test_a_disabled_fault_escalates_and_keeps_its_cause():
    m = run(cpu(UDF, enabled=False))
    assert taken(m) == ([HARD], UNDEFINSTR, 0x08000200) and m.nvic.hfsr == FORCED
    m = run(cpu("00be"))                            # bkpt 0
    assert m.nvic.active == [HARD] and m.nvic.hfsr == DEBUGEVT


@pytest.mark.parametrize("op, cfsr", [("1068", BFARVALID | PRECISERR), (UDF, UNDEFINSTR), ("1047", INVSTATE),
                                      pytest.param("d2e90001", UNALIGNED, marks=needs_guard)])
def test_a_fault_while_a_masked_interrupt_waits(op, cfsr):
    # ldr r0,[r2] ; udf ; bx r2 ; ldrd r0,r1,[r2]
    m = cpu(op, {"1068": 0x30000000, "1047": 0x08000400}.get(op, RAM + 1), primask=1)
    m.unmask_table[0x08000390] = ("cpsie", 0, 2)
    m.nvic.enabled[16] = m.nvic.pending[16] = True
    run(m)
    assert m.nvic.active == [HARD] and m.nvic.cfsr == cfsr


# ------------------------------------------------------------------ where code can run
@pytest.mark.parametrize("addr", [0x40021000, 0xE000E000, 0xA0000000, 0xFFFFFFF8])
@pytest.mark.parametrize("strict", [True, False])
def test_peripherals_and_system_registers_are_never_executable(addr, strict):
    # 0xFFFFFFF9: an EXC_RETURN is nothing special in thread mode
    m = run(cpu("1047", addr | 1, strict=strict))
    assert taken(m) == ([MEM], IACCVIOL, addr) and not m.nvic.cfsr & 0x80         # MMFAR is not valid


@pytest.mark.parametrize("cycles", [2, 200])
@pytest.mark.parametrize("native", [pytest.param(True, marks=needs_guard), False])
def test_a_jump_to_an_even_address_leaves_thumb_state(cycles, native, monkeypatch):
    if not native:
        monkeypatch.setattr(machine.G, "ON_INSN", None)
    m = cpu("1047", 0x08000400)
    run(m, cycles)                                  # 2: the slice ends right after the jump
    run(m)
    assert taken(m) == ([USAGE], INVSTATE, 0x08000400) and not m.r32(m.reg("sp") + 0x1C) & 1 << 24


def vectors(m, exc, value):
    m.load_flash(struct.pack("<I", value), 4 * exc)


def test_a_vector_without_the_thumb_bit():
    m = cpu(SVC0)
    vectors(m, SVC, 0x08000300)
    m.nvic.prio[SVC] = 0x80
    assert taken(run(m)) == ([SVC, USAGE], INVSTATE, 0x08000300)


def test_a_vector_table_where_there_is_no_memory():
    m = cpu(SVC0)
    m.nvic.vtor = 0x30000000
    assert run(m)._locked and m.nvic.hfsr & VECTTBL


# ------------------------------------------------------------------ exception return
def test_a_frame_without_the_thumb_bit():
    m = run(cpu(SVC0, handler="0793" + BX_LR, r3=0x21000000 & ~(1 << 24)))        # str r3,[sp,#0x1c]
    assert m.nvic.active == [USAGE] and m.nvic.cfsr == INVSTATE


@pytest.mark.parametrize("lr", [0xFFFFFFF1, 0xFFFFFFF5])
def test_an_exception_return_that_does_not_match_the_state(lr):
    # mov lr,r3 ; bx lr: "to handler mode" with a thread's frame, and a reserved value
    m = run(cpu(SVC0, handler="9e46" + BX_LR, r3=lr))
    assert m.nvic.active == [USAGE] and m.nvic.cfsr == INVPC and m.reg("lr") == lr


def test_a_return_to_thread_mode_from_a_nested_exception():
    code, handler = SVC0, "9e46" + BX_LR
    for ccr, cfsr in ((0x200, INVPC), (0x201, 0)):
        m = cpu(code, handler=handler, r3=0xFFFFFFF9)
        m.bus.write(CCR, ccr)
        m.nvic.active.append(16)                    # an interrupt that is active underneath
        m.nvic.prio[16] = 0x80
        assert run(m).nvic.cfsr == cfsr


# ------------------------------------------------------------------ the stack
def test_a_bad_process_stack_is_a_bus_fault_on_entry():
    for enabled, active in ((True, [SVC]), (False, [HARD])):
        # msr psp,r2 ; msr control,r3 ; svc 0
        m = run(cpu("82f30988" "83f31488" + SVC0, 0x20000010, 2, enabled=enabled))
        assert m.nvic.cfsr == STKERR and m.nvic.active == active and m._locked is None
        assert m.nvic.pending[BUS if enabled else SVC]              # same priority: the lower one waits
        assert bool(m.nvic.hfsr & FORCED) is not enabled


def test_a_bad_main_stack_locks_up_at_its_first_use():
    m = run(cpu(UDF, sp=0x30000010, handler=PUSH, enabled=False), 100_000)
    assert m._locked and m.nvic.cfsr & STKERR and m.nvic.cfsr & PRECISERR


def test_a_bad_stack_on_exception_return():
    # mov sp,r2 ; bx lr
    m = run(cpu(SVC0, 0x30000000, handler="9546" + BX_LR, enabled=False))
    assert m.nvic.cfsr & UNSTKERR and (m._locked or m.nvic.active == [HARD])


def test_a_bad_stack_of_a_hard_fault_escalates_the_stacking_fault_too():
    m = run(cpu(UDF, sp=0x30000010, primask=1))     # BusFault, on but masked, is no more urgent
    assert m.nvic.active == [HARD] and m.nvic.hfsr == FORCED and m.nvic.cfsr == UNDEFINSTR | STKERR
    assert not m.nvic.pend_set


def test_a_frame_in_the_flash_is_no_frame_in_strict_mode():
    m = cpu(SVC0, 0x08000100, handler="9546" + BX_LR)            # mov sp,r2 ; bx lr
    m.load_flash(struct.pack("<8I", 0, 0, 0, 0, 0, 0, 0x08000202, 1 << 24), 0x100)
    run(m)
    assert m.nvic.cfsr & UNSTKERR


def test_a_return_from_an_exception_that_is_not_active():
    m = run(cpu(SVC0, handler=NOP * 40 + BX_LR), 20)
    assert m.nvic.active == [SVC]
    m.nvic.active.clear()
    assert run(m).nvic.cfsr == INVPC


@pytest.mark.parametrize("ccr, sp", [(0x200, SP + 4), (0, SP)])
def test_a_return_realigns_the_stack_only_with_stkalign(ccr, sp):
    m = cpu(SVC0, r3=1 << 24 | 1 << 9, handler="0793" + BX_LR)   # str r3,[sp,#0x1c]
    m.bus.write(CCR, ccr)
    run(m)
    assert m.nvic.active == [] and m.reg("sp") == sp


@pytest.mark.parametrize("ccr, sp", [(0x200, SP - 8 - 0x20), (0, SP - 4 - 0x20)])
def test_stkalign_aligns_the_frame_to_eight_bytes(ccr, sp):
    m = cpu(PUSH + SVC0 + NOP, handler="6c46" + BX_LR)           # push {r0} ; svc 0 - mov r4,sp ; bx lr
    m.bus.write(CCR, ccr)
    run(m)
    assert m.reg("r4") == sp and m.reg("sp") == SP - 4 and m.nvic.active == []


# ------------------------------------------------------------------ privilege
@needs_guard
@pytest.mark.parametrize("op, reg", [("1068", CPACR), ("1360", VTOR)])
def test_unprivileged_code_cannot_reach_system_registers(op, reg):
    m = cpu("83f31488" + op, reg, 1)                # msr control,r3 ; ldr r0,[r2] / str r3,[r2]
    before = m.bus.read(reg)
    run(m)
    assert taken(m) == ([BUS], BFARVALID | PRECISERR, 0x08000204) and m.nvic.bfar == reg
    assert m.nvic.peek(reg - 0xE0000000) == before
    assert run(cpu(op, reg)).nvic.active == []


@needs_guard
@pytest.mark.parametrize("op", ["1068", "1360", "52f8040b", "07ca"],
                         ids=["ldr r0,[r2]", "str r3,[r2]", "ldr r0,[r2],#4", "ldm r2,{r0-r2}"])
@pytest.mark.parametrize("drop", ["before", "inside", "no block"])
def test_a_refused_access_leaves_everything_as_it_was(op, drop):
    # msr control,r3 ; ittt eq ; moveq r5,#1 ; op ; streq r6,[r4]
    code, pc = {"before": ("83f31488" "02bf" "0125" + op + "2660", 0x08000208),
                "inside": ("02bf" "83f31488" + op + "2660", 0x08000206),
                "no block": ("83f31488" + op + "2660", 0x08000204)}[drop]
    m = cpu(code, VTOR, 1, r0=7, r4=RAM, r6=0x55, xpsr=0x41000000)
    before, vtor = m.read(RAM, 4), m.bus.read(VTOR)
    run(m)
    assert taken(m) == ([BUS], BFARVALID | PRECISERR, pc) and m.nvic.bfar == VTOR
    r0, _, r2, r3 = struct.unpack("<4I", m.read(m.reg("sp"), 16))
    assert (r0, r2, r3, m.read(RAM, 4), m.nvic.peek(VTOR - 0xE0000000)) == (7, VTOR, 1, before, vtor)
    psr = m.r32(m.reg("sp") + 0x1C)
    assert psr >> 8 & 0xFC | psr >> 25 & 3 == (0 if drop == "no block" else 4)
    assert len([v for v in m.violations() if v["kind"] == "memory"]) == 1


@needs_guard
def test_the_firmware_can_allow_unprivileged_code_the_stir():
    STIR = 0xE000EF00
    for ccr, reg, active in ((0x202, STIR, []), (0x200, STIR, [BUS]), (0x202, 0xE000ED10, [BUS])):
        # ldr r0,[r2] (privileged) ; msr control,r3 ; str r5,[r2]
        m = cpu("1068" "83f31488" "1560", reg, 1, r5=7)
        m.bus.write(CCR, ccr)
        assert run(m).nvic.active == active and m.nvic.pending[16 + 7] is (active == [])


def test_unprivileged_code_cannot_unmask():
    m = cpu("83f31488" "62b6", r3=1)                # msr control,r3 ; cpsie i
    m.install_unmask_exits(m.read(0x08000000, 0x400), 0x08000000)
    m.set_reg("primask", 1)
    m.nvic.enabled[16] = True
    m.nvic.pending[16] = True
    run(m)
    assert m._exec_priority() == 0 and m.nvic.active == []


def test_an_exception_of_unprivileged_code_returns_to_it():
    # msr psp,r2 ; msr control,r3 ; svc 0 ; mrs r5,control ; mov r6,sp - mrs r4,control ; bx lr
    m = run(cpu("82f30988" "83f31488" + SVC0 + "eff31485" "6e46", RAM + 0x100, 3, handler="eff31484" + BX_LR))
    assert m.nvic.active == [] and m.nvic.irq_count[SVC] == 1 and m.nvic.cfsr == 0
    assert m.reg("r4") == 1 and m.reg("r5") == 3 and m.reg("r6") == RAM + 0x100


# ------------------------------------------------------------------ registers
def test_narrow_writes_to_system_registers_keep_the_rest():
    m = cpu("")
    m.bus.write(CCR, 0x210)
    m.nvic.write(CCR - 0xE0000000, 1, 0x18)
    assert m.bus.read(CCR) == 0x218
    m.bus.write(0xE000ED18, 0x30201000)
    m.nvic.write(0xE000ED1A - 0xE0000000, 2, 0x5040)
    assert m.bus.read(0xE000ED18) == 0x50401000


def test_reserved_bits_read_as_zero():
    m = cpu("")
    m.bus.write(CCR, 0xFFFFFFFF)
    m.bus.write(CPACR, 0xFFFFFFFF)
    assert m.bus.read(CCR) == 0x31B and m.bus.read(CPACR) == 0xF00000
    m.load_flash(struct.pack("<I", SP + 3))
    m.reset()
    assert m.reg("sp") == SP


def test_strict_mode_lists_the_mpu():
    m = cpu("")
    assert m.bus.read(0xE000ED90) == 0x800                       # 8 regions
    m.bus.write(0xE000ED94, 1)
    assert [v["kind"] for v in m.violations()] == ["unmodelled"]


def test_without_the_c_extension_the_rest_still_works(monkeypatch):
    monkeypatch.setattr(machine.G, "ON_INSN", None)
    m = run(cpu(CPSID_I + SVC0))
    assert m.guard is None and m.nvic.active == [HARD] and m.nvic.hfsr == FORCED
    assert run(cpu("d2e90001", RAM + 1)).nvic.active == []       # ldrd: not checked


# ------------------------------------------------------------------ the hook
@needs_guard
def test_an_exception_in_a_watch_function_ends_the_run():
    m = cpu(NOP)

    def fail():
        raise KeyboardInterrupt
    assert m.guard.watch(0x08000200, fail)
    with pytest.raises(KeyboardInterrupt):
        run(m)


@needs_guard
def test_an_idle_loop_is_found_in_code_that_came_later():
    m = cpu(NOP + NOP)
    m.set_idle_loop(0x08000204)                 # b . ; then nop ; b .-2 as a new program puts it there
    m.load_flash(bytes.fromhex("00bf" "fde7"), 0x204)
    m.reset()
    run(m, 100_000)
    assert m.idle_sleeps


@needs_guard
def test_a_gdb_step_gets_past_a_listed_access():
    from marsemu.analysis.gdbstub import GdbServer
    m = cpu("1068", 0x40021001)
    g = GdbServer.__new__(GdbServer)
    g.m = m
    g._step()
    assert m.pc == 0x08000202 and len(m.violations()) == 1


@needs_guard
@pytest.mark.parametrize("code, r2, cfsr", [("08bf" "d2e90001", RAM + 1, UNALIGNED),       # it eq ; ldrdeq r0,r1,[r2]
                                            ("83f31488" "1068", VTOR, BFARVALID | PRECISERR)])
def test_a_gdb_step_takes_a_fault(code, r2, cfsr):
    from marsemu.analysis.gdbstub import GdbServer
    m = cpu(code, r2, 1, r0=7, xpsr=0x41000000)
    g = GdbServer.__new__(GdbServer)
    g.m = m
    for _ in range(2):
        g._step()
    assert m.nvic.cfsr == cfsr and len(m.nvic.active) == 1 and not m.guard.state.saved
    assert struct.unpack("<3I", m.read(m.reg("sp"), 12))[::2] == (7, r2)
