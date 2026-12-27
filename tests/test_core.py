"""Unit tests of the CPU/exception model with small hand-assembled programs."""
import struct

import pytest

from marsemu.core.machine import Machine
from marsemu.core.ucount import counter_offset
from marsemu.periph import n32g45x

BASE = 0x08000000


def thumb(*halfwords):
    return b"".join(struct.pack("<H", h) for h in halfwords)


def make(program: bytes, vectors: dict = None, sp=0x20008000) -> Machine:
    m = Machine()
    n32g45x.build(m)
    vt = [sp, BASE + 0x400 + 1] + [0] * 62
    for exc, addr in (vectors or {}).items():
        vt[exc] = addr | 1
    image = bytearray(b"\xff" * 0x1000)
    image[0:256] = struct.pack("<64I", *vt)
    image[0x400:0x400 + len(program)] = program
    return m, image


def boot(m, image):
    m.load_flash(bytes(image))
    m.reset()
    return m


def test_instruction_counter_found():
    assert counter_offset() is not None


def test_svc_and_exception_return():
    # main: movs r4,#0 ; loop: adds r4,#1 ; svc #0 ; b loop
    main = thumb(0x2400, 0x3401, 0xDF00, 0xE7FC)
    # SVC handler at 0x500: adds r5,#1 ; bx lr
    m, img = make(main, {11: BASE + 0x500})
    img[0x500:0x504] = thumb(0x3501, 0x4770)
    boot(m, img)
    m.run(cycles=2000)
    r4, r5 = m.reg("r4"), m.reg("r5")
    assert r4 > 10
    assert r5 in (r4, r4 - 1)
    assert m.reg("ipsr") in (0, 11)


def test_systick_interrupt_and_wfi_fast_forward():
    # main: cpsie i ; loop: wfi ; b loop
    main = thumb(0xB662, 0xBF30, 0xE7FD)
    m, img = make(main, {15: BASE + 0x500})
    img[0x500:0x504] = thumb(0x3601, 0x4770)  # adds r6,#1 ; bx lr
    boot(m, img)
    # SysTick every 1 ms at 144 MHz, core clock source
    m.bus.write(0xE000E014, 144_000 - 1)
    m.bus.write(0xE000E010, 7)
    m.run(seconds=0.1)
    assert 95 <= m.reg("r6") <= 101
    assert m.nvic.irq_count[15] == m.reg("r6")


def test_pendsv_is_taken_right_after_the_store():
    """FreeRTOS relies on PendSV running immediately after PENDSVSET."""
    # main: ldr r0,=ICSR ; ldr r1,=PENDSVSET ; str r1,[r0] ; movs r2,r6 ; b .
    main = thumb(0x4802, 0x4903, 0x6001, 0x0032, 0xE7FE, 0xBF00) + struct.pack("<II", 0xE000ED04, 1 << 28)
    m, img = make(main, {14: BASE + 0x500})
    img[0x500:0x504] = thumb(0x2607, 0x4770)  # PendSV: movs r6,#7 ; bx lr
    boot(m, img)
    m.run(cycles=10_000)
    # r2 = r6 copied *after* the store: PendSV must already have run
    assert m.reg("r2") == 7
    assert m.nvic.irq_count[14] == 1


@pytest.mark.parametrize("reg, value", [(0xE000E200, 1 << 5), (0xE000EF00, 5)], ids=["ISPR", "STIR"])
@pytest.mark.parametrize("masked", [False, True])
def test_software_interrupt_is_taken_right_after_the_store(reg, value, masked):
    """NVIC_SetPendingIRQ() writes ISPR: the handler runs before the next
    instruction, or right after the BASEPRI unmask."""
    # ldr r0,=reg ; ldr r1,=value ; str r1,[r0] ; movs r2,r6 ; movs r3,#0 ; msr basepri,r3 ; movs r4,r6 ; b .
    main = thumb(0x4804, 0x4905, 0x6001, 0x0032, 0x2300, 0xF383, 0x8811, 0x0034, 0xE7FE, 0xBF00) \
        + struct.pack("<II", reg, value)
    m, img = make(main, {16 + 5: BASE + 0x500})
    img[0x500:0x504] = thumb(0x2607, 0x4770)            # movs r6,#7 ; bx lr
    boot(m, img)
    m.install_unmask_exits(bytes(img[0x400:0x500]), BASE + 0x400)
    m.bus.write(0xE000E405, 0x80, 1)
    m.bus.write(0xE000E100, 1 << 5)
    m.set_reg("basepri", 0x50 if masked else 0)
    m.run(cycles=10_000)
    assert (m.reg("r2"), m.reg("r4")) == ((0, 7) if masked else (7, 7))
    assert m.nvic.irq_count[16 + 5] == 1


def test_pending_a_disabled_interrupt_does_not_stop_the_slice():
    m, img = make(thumb(0x4801, 0x4902, 0x6001, 0xE7FE) + struct.pack("<II", 0xE000E200, 1 << 5))
    boot(m, img)
    m.run(cycles=2000)
    assert m.bus.read(0xE000E200) == 1 << 5 and m.early_stops == 0


def test_basepri_unmask_takes_pending_interrupt_immediately():
    # movs r0,#0x50 ; msr basepri,r0 ; ldr r1,=ICSR ; ldr r2,=PENDSVSET ; str r2,[r1]
    # movs r0,#0 ; msr basepri,r0 ; movs r3,r6 ; b .
    main = thumb(0x2050, 0xF380, 0x8811, 0x4904, 0x4A04, 0x600A, 0x2000, 0xF380, 0x8811, 0x0033, 0xE7FE,
                 0xBF00) + struct.pack("<II", 0xE000ED04, 1 << 28)
    m, img = make(main, {14: BASE + 0x500})
    img[0x500:0x504] = thumb(0x2609, 0x4770)  # PendSV: movs r6,#9 ; bx lr
    # PendSV priority 0xF0 (masked by BASEPRI 0x50)
    boot(m, img)
    m.bus.write(0xE000ED20, 0x00F00000)
    m.install_unmask_exits(bytes(img[0x400:0x500]), BASE + 0x400)
    m.run(cycles=10_000)
    assert m.reg("r3") == 9


def test_dma_push_many_matches_single_pushes():
    """An ADC sequence written in one go leaves memory, NDTR, the position and
    the flags (and their interrupt checks) exactly as item-by-item pushes."""
    import random
    from marsemu.periph.n32g45x import DmaChannel

    class Mem:
        strict = False

        def __init__(self):
            self.bytes = {}

        def write(self, a, d):
            for i, b in enumerate(d):
                self.bytes[a + i] = b

    class Dma:
        name, N32 = "DMA", True

        def __init__(self):
            self.regs, self.m, self.irq_checks = {}, Mem(), []

        def update_irq(self, idx):
            self.irq_checks.append(self.regs[0])

    def channel(cfg, n, ht):
        d = Dma()
        ch = DmaChannel(d, 1)
        ch.half_transfer = ht
        d.regs.update({ch.off: cfg, ch.off + 4: n, ch.off + 12: 0x20000000})
        ch.total = n
        return d, ch

    rnd = random.Random(1)
    for _ in range(500):
        n = rnd.randint(1, 40)
        cfg = 1 | rnd.choice([0, 0x80]) | rnd.choice([0, 0x20]) | rnd.choice([0, 0x400, 0x800]) | rnd.choice([0, 0x2, 0x6])
        ht = rnd.random() < 0.5
        seqs = [[rnd.randint(0, 4095) for _ in range(rnd.randint(1, 12))] for _ in range(rnd.randint(1, 8))]
        a, ca = channel(cfg, n, ht)
        b, cb = channel(cfg, n, ht)
        for seq in seqs:
            for v in seq:
                ca.push(v)
            cb.push_many(seq)
        assert (a.m.bytes, a.regs, ca.pos, a.irq_checks) == (b.m.bytes, b.regs, cb.pos, b.irq_checks)


def test_byte_stores_set_system_handler_and_interrupt_priorities():
    """uC/OS-III sets PendSV's priority with ``strb 0xff, [0xE000ED22]`` and
    CMSIS NVIC_SetPriority writes one byte per interrupt: each store changes
    exactly its own priority (PendSV must end up lowest, or it preempts
    interrupt handlers and switches tasks inside them)."""
    m, img = make(thumb(0xE7FE))
    boot(m, img)
    m.bus.write(0xE000ED22, 0xFF, 1)            # SHPR3 byte 2: PendSV
    m.bus.write(0xE000ED1F, 0x80, 1)            # SHPR2 byte 3: SVCall
    m.bus.write(0xE000E434, 0x60, 1)            # IPR13 byte 0: IRQ52
    m.bus.write(0xE000E436, 0xA0, 1)            # IPR13 byte 2: IRQ54
    assert m.nvic.prio[14] == 0xF0 and m.nvic.prio[11] == 0x80
    assert m.nvic.prio[16 + 52] == 0x60 and m.nvic.prio[16 + 54] == 0xA0 and m.nvic.prio[16 + 53] == 0
    assert m.bus.read(0xE000ED20) == 0x00F00000
    # a pending PendSV waits while a higher-priority handler runs
    assert m.nvic.best_pending(m.nvic.group_prio(0x60)) is None or not m.nvic.pending[14]
    m.nvic.set_pending(14)
    assert m.nvic.best_pending(m.nvic.group_prio(0x60)) is None
    assert m.nvic.best_pending(256) == 14


def test_timers_run_at_their_apb_clock():
    """N32G45x timers count at their APB clock, doubled when the APB is
    divided: with HCLK 144 MHz and APB1 = HCLK/4 (PPRE1 = 5), TIM2-7 run at
    72 MHz, so PSC 1 / ARR 35999 is a 1 kHz tick (the Venus E Mini's TIM6);
    TIM1/TIM8 on APB2 = HCLK/2 (PPRE2 = 4) run at 144 MHz."""
    m, img = make(thumb(0xE7FE))
    boot(m, img)
    m.bus.write(0x40021004, (5 << 8) | (4 << 11))
    t6, t1 = m.bus.get("TIM6"), m.bus.get("TIM1")
    for t in (t6, t1):
        t.write32(0x28, 1)
        t.write32(0x2C, 35999)
        t.write32(0x14, 1)                    # UDGN: the prescaler takes effect
    assert t6.period() == 144_000 and t1.period() == 72_000
    m.bus.write(0x40021004, 0)                # undivided APBs: timers at HCLK
    assert t6.period() == 72_000


def test_uart_baud_follows_its_apb_clock():
    """N32G45x UARTs run on their APB clock: with HCLK 144 MHz, APB1 = HCLK/4
    (36 MHz) and APB2 = HCLK/2 (72 MHz), the dividers the firmwares program
    give the FC41D's 115200 baud on USART2 and UART6 alike."""
    m, img = make(thumb(0xE7FE))
    boot(m, img)
    m.bus.write(0x40021004, (5 << 8) | (4 << 11))
    u2, u6 = m.bus.get("USART2"), m.bus.get("UART6")
    u2.regs[u2.O_BRR] = 312                    # 36 MHz / 312
    u6.regs[u6.O_BRR] = 625                    # 72 MHz / 625
    assert abs(u2.baud() - 115200) < 300 and u6.baud() == 115200
    assert u2.byte_cycles() == m.clock.us_to_cycles(10_000_000 / u2.baud())


def test_peripheral_errors_stop_the_emulation():
    """An exception in a peripheral model, raised from inside an MMIO access,
    stops the emulation and surfaces from emu_start."""
    import pytest

    # ldr r0, =0x40013800 ; ldr r1, [r0] ; b .
    main = thumb(0x4801, 0x6801, 0xE7FE, 0x0000, 0x3800, 0x4001)
    m, img = make(main)
    boot(m, img)
    uart = m.bus.owner(0x40013800)

    def broken(off):
        raise RuntimeError("model bug")
    uart.read32 = broken
    with pytest.raises(RuntimeError, match="model bug"):
        m.uc.emu_start(BASE + 0x401, 0, count=20)


def test_store_exclusive_interrupted_by_its_own_effect_happens_once():
    """HAL's atomic register updates: LDREX/STREX sets TXEIE, the interrupt is
    taken at once and its handler turns TXEIE off again.  The interrupted STREX
    has succeeded, so the loop must not run (and enable it) a second time."""
    # movs r2,#1 ; loop: ldrex r1,[r0] ; orr r1,#0x80 ; strex r2,r1,[r0] ; cmp r2,#0 ; bne loop ; b .
    main = thumb(0x2201, 0xE850, 0x1F00, 0xF041, 0x0180, 0xE840, 0x1200, 0x2A00, 0xD1F7, 0xE7FE)
    m, img = make(main, {16 + 37: BASE + 0x500})
    # ldr r3,[r0] ; bic r3,#0x80 ; str r3,[r0] ; adds r6,#1 ; bx lr
    img[0x500:0x50C] = thumb(0x6803, 0xF023, 0x0380, 0x6003, 0x3601, 0x4770)
    boot(m, img)
    cr1 = 0x4001380C
    m.rw(m_reg("r0"), cr1)
    m.rw(m_reg("r6"), 0)
    m.bus.write(0xE000E104, 1 << (37 - 32))            # NVIC: USART1
    m.bus.write(cr1, 0x2008)                           # UE, TE
    m.run(cycles=5000)
    assert m.reg("r6") == 1
    assert m.reg("r2") == 0
    assert not m.bus.read(cr1) & 0x80


def m_reg(name: str) -> int:
    import unicorn.arm_const as A
    return getattr(A, "UC_ARM_REG_" + name.upper())


def test_adc_converts_on_a_timer_trgo():
    """STM32G4: ADSTART with a timer trigger only arms the ADC; it converts on
    the timer's updates while the timer's TRGO is set to "update"."""
    from marsemu.periph import stm32
    m = Machine(hz=170_000_000, sram_size=128 * 1024)
    stm32.build_g4(m, uid=bytes(12))
    tim, adc = m.bus.get("TIM1"), m.bus.get("ADC1")
    done = []
    adc._convert = lambda: done.append(m.clock.cycles)
    adc.write32(0x0C, 1 << 10 | 9 << 5)                # CFGR: EXTEN rising, EXTSEL TIM1_TRGO
    adc.write32(0x08, 0x10000001)                      # ADEN
    adc.write32(0x08, 0x10000005)                      # ADSTART
    assert done == [] and adc.read32(0x08) & 4
    tim.write32(0x28, 16)                              # PSC, ARR: 17 * 400 cycles
    tim.write32(0x2C, 399)
    tim.write32(0x04, 2 << 4)                          # MMS: update
    tim.write32(0x00, 1)
    for _ in range(5):
        tim._update()
    assert len(done) == 5
    tim.write32(0x04, 0)                               # TRGO back to "reset": no more triggers
    tim._update()
    assert len(done) == 5


def _g4():
    from marsemu.periph import stm32
    m = Machine(hz=170_000_000, sram_size=128 * 1024)
    stm32.build_g4(m, uid=bytes(12))
    return m


def test_g4_uart_baud_follows_its_selected_clock():
    """RCC_CCIPR selects each UART's kernel clock; the Venus E Mini's inverter
    board runs UART5 from HSI16."""
    m = _g4()
    u = m.bus.get("UART5")
    u.write32(0x0C, 833)
    assert u.baud() == 170_000_000 // 833
    m.bus.get("RCC").write32(0x88, 2 << 8)
    assert u.baud() == 16_000_000 // 833               # 19200


def test_g4_tim2_counts_to_32_bits():
    m = _g4()
    for name, period in (("TIM2", 1_000_000), ("TIM3", 1_000_000 & 0xFFFF)):
        t = m.bus.get(name)
        t.write32(0x28, 169)
        t.write32(0x2C, 999_999)
        assert t.period() == 170 * period, name


def test_systick_does_not_run_twice_after_a_reset():
    # main: cpsie i ; loop: wfi ; b loop
    main = thumb(0xB662, 0xBF30, 0xE7FD)
    m, img = make(main, {15: BASE + 0x500})
    img[0x500:0x504] = thumb(0x3601, 0x4770)  # adds r6,#1 ; bx lr

    def start_systick():
        m.bus.write(0xE000E014, 144_000 - 1)  # 1 ms at 144 MHz
        m.bus.write(0xE000E010, 7)

    boot(m, img)
    start_systick()
    m.run(seconds=0.0105)  # half a period off, so that two tick chains cannot coincide
    m.reset()
    start_systick()
    m.run(seconds=0.1)
    assert 95 <= m.nvic.irq_count[15] <= 101


def test_reset_flags_survive_a_reset_until_they_are_removed():
    ctrlsts = 0x40021024
    m, img = make(thumb(0xE7FE))
    boot(m, img)
    rcc = m.bus.get("RCC")
    assert m.bus.read(ctrlsts) >> 26 == 0b000011  # power-on: PINRSTF, PORRSTF
    m.bus.write(ctrlsts, 1 << 24)                 # RMRSTF
    rcc.note_reset("IWDG")
    m.reset()
    assert m.bus.read(ctrlsts) >> 26 == 0b001000  # only IWDGRSTF


def test_unmask_exits_follow_a_replaced_program():
    # first program: cpsie i ; b .     second: the cpsie one halfword later
    m, img = make(thumb(0xB662, 0xE7FE))
    boot(m, img)
    m.install_unmask_exits(bytes(img), BASE)
    assert BASE + 0x400 in m.unmask_table
    new = bytearray(img)
    new[0x400:0x406] = thumb(0xBF00, 0xB662, 0xE7FE)
    m.load_flash(bytes(new))
    m.reset()
    assert sorted(m.unmask_table) == [BASE + 0x402]


def test_unmask_exits_return_with_the_program_they_belong_to():
    m, img = make(thumb(0xB662, 0xE7FE))
    boot(m, img)
    m.install_unmask_exits(bytes(img), BASE)
    plain = bytearray(img)
    plain[0x400:0x404] = thumb(0xBF00, 0xE7FE)  # nothing that unmasks
    m.load_flash(bytes(plain))
    m.reset()
    assert not m.unmask_table
    m.load_flash(bytes(img))
    m.reset()
    assert sorted(m.unmask_table) == [BASE + 0x400]
