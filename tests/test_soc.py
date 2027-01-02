"""The microcontroller models: bit-band, SysTick, resets, timers, RTC, flash."""
import struct

import pytest

from test_core import BASE, _g4, boot, m_reg, make, thumb

from marsemu.core.machine import Machine


LDR, STR, STRH = 0x6801, 0x6001, 0x8001                # ldr r1,[r0] ; str r1,[r0] ; strh r1,[r0]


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
    gpio.regs.update({0x00: 0x44444444, 0x04: 0x44444444})     # inputs: analog after a reset, which reads 0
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
    # PB4 is 1 after a reset
    assert lines == [["wb", "GPIOB.POD", "4", "00004010"], ["rb", "GPIOB.POD", "4", "00004010"]]


def _queued(m):
    m.clock.next_deadline()
    return sorted(ev.name for ev in m.clock._q if not ev.cancelled)


@pytest.mark.parametrize("phase_ms", [0.1, 0.5, 0.95])
def test_systick_keeps_its_rate_over_a_reset(phase_ms):
    # ldr r0,=STK_CTRL ; ldr r1,=143999 ; str r1,[r0,#4] ; movs r2,#7 ; str r2,[r0] ; cpsie i ; loop: wfi ; b loop
    main = thumb(0x4803, 0x4904, 0x6041, 0x2207, 0x6002, 0xB662, 0xBF30, 0xE7FD) + \
        struct.pack("<II", 0xE000E010, 144_000 - 1)
    m, img = make(main, {15: BASE + 0x500})
    img[0x500:0x502] = thumb(0x4770)
    boot(m, img)
    m.run(seconds=0.02 + phase_ms / 1000)
    m.request_reset("SYSRESETREQ")
    m.run(seconds=0.05)
    assert m.reset_count == 2 and 49 <= m.nvic.irq_count[15] <= 50


def test_systick_stays_off_after_a_reset():
    """Its old event must not re-arm itself (every 8 cycles, with LOAD = 0)."""
    m, img = make(thumb(0xE7FE))
    boot(m, img)
    m.bus.write(0xE000E014, 144_000 - 1)
    m.bus.write(0xE000E010, 5)
    m.run(seconds=0.0105)
    m.request_reset("SYSRESETREQ")
    m.run(seconds=0.002)
    assert "systick" not in _queued(m) and not m.bus.read(0xE000E010) & 0x10000


@pytest.mark.parametrize("build", ["n32", "g4"])
def test_a_reset_cancels_uart_and_rtc_events(build):
    if build == "n32":
        m, img = make(thumb(0xE7FE))
        boot(m, img)
        ctrl, cr1, ue_re = 0x08, 0x0C, 0x2004
    else:
        m = _g4()
        ctrl, cr1, ue_re = 0x18, 0x00, 0x5
    uart, rtc = m.bus.get("USART1"), m.bus.get("RTC")
    uart.write32(cr1, ue_re)
    uart.inject(b"ab")
    uart.idle_event = m.clock.after_ms(1, uart._idle, "USART1-idle")
    uart.dma_from_memory(m.bus.get("DMA1").ch[1], b"xyz")
    rtc.write32(ctrl, 0x404)                           # wake-up timer, 1 Hz clock
    assert _queued(m) == ["USART1-idle", "USART1-rx", "USART1-txc", "rtc-wkup"]
    uart.reset()
    rtc.reset()
    assert _queued(m) == []
    uart.write32(cr1, ue_re)                           # receives again afterwards
    uart.inject(b"c")
    assert _queued(m) == ["USART1-rx"]


def _f0():
    from marsemu.periph import stm32
    m = Machine(hz=48_000_000, flash_size=128 * 1024, sram_size=256 * 1024)
    stm32.build_f0(m, uid=bytes(12))
    return m


@pytest.mark.parametrize("build, csr, rmvf", [("n32", 0x40021024, 24), ("f0", 0x40021024, 24), ("g4", 0x40021094, 23)])
def test_reset_cause_flags(build, csr, rmvf):
    """CTRLSTS/CSR tells the firmware why it started, until it removes the flags."""
    PIN, POR, SFT, IWDG = 1 << 26, 1 << 27, 1 << 28, 1 << 29
    m, img = make(thumb(0xE7FE))
    if build != "n32":
        m = {"f0": _f0, "g4": _g4}[build]()
    boot(m, img)

    def flags():
        return m.bus.read(csr) & 0xFE000000

    def system_reset(why):
        n = m.reset_count
        m.request_reset(why)
        m.run(cycles=100)
        assert m.reset_count == n + 1 and m.last_reset == why

    assert flags() == PIN | POR
    m.bus.write(csr, 1 << rmvf)
    assert flags() == 0
    m.bus.write(0x40003004, 0)                         # the watchdog: 4 * 16 / 40 kHz (G4: 32 kHz)
    m.bus.write(0x40003008, 15)
    m.bus.write(0x40003000, 0xAAAA)                    # else the first period counts from 0xFFF
    m.bus.write(0x40003000, 0xCCCC)
    m.run(seconds=0.0021)
    assert m.last_reset == "IWDG" and flags() == PIN | IWDG
    system_reset("SYSRESETREQ")
    assert flags() == PIN | IWDG | SFT                 # not removed: still there
    m.bus.write(csr, 1 << rmvf)
    system_reset("SYSRESETREQ")
    assert flags() == PIN | SFT
    m.bus.write(csr, 1 << rmvf)
    system_reset("gdb")
    assert flags() == PIN


@pytest.mark.parametrize("build", ["n32", "f0", "g4"])
def test_backup_domain_survives_a_system_reset(build):
    """RTC set-up, LSE and backup registers stay over a watchdog or software
    reset, so firmware that finds its backup magic has a working RTC."""
    if build == "g4":
        m, bdcr, rtc, ctrl, flag, bkp = _g4(), 0x40021090, 0x40002800, 0x18, (0x50, 4), 0x40002500
    else:
        m = make(thumb(0xE7FE))[0] if build == "n32" else _f0()
        bdcr, rtc, ctrl, flag, bkp = 0x40021020, 0x40002800, 0x08, (0x0C, 0x400), 0x40006C04
        if build == "f0":
            bkp = rtc + 0x50
    boot(m, make(thumb(0xE7FE))[1])
    w, r = m.bus.write, m.bus.read
    w(bkp, 0xA5A5)
    w(bdcr, 0x8101)                                    # LSE, RTC from LSE, RTC on
    w(rtc + 0x14, 1)                                   # wake-up every 2 s
    w(rtc + ctrl, 0x4404)
    m.run(seconds=0.5)
    m.request_reset("IWDG")
    m.run(seconds=0.1)
    assert m.reset_count == 2
    assert (r(bkp), r(bdcr), r(rtc + 0x14), r(rtc + ctrl)) == (0xA5A5, 0x8103, 1, 0x4404)
    assert not r(rtc + flag[0]) & flag[1]
    m.run(seconds=1.5)
    assert r(rtc + flag[0]) & flag[1]                  # on time, 2 s after it was started
    w(bdcr, 1 << 16)                                   # backup domain reset
    w(bdcr, 0)
    assert (r(bkp), r(bdcr), r(rtc + 0x14), r(rtc + ctrl)) == (0, 0, 0xFFFF, 0)
    assert _queued(m) == []


CTRL1, DINTEN, STS, EVTGEN, CNT, PSC, ARR, CCR1 = 0x00, 0x0C, 0x10, 0x14, 0x24, 0x28, 0x2C, 0x34


def _timers():
    """(machine, timer, core clocks per timer clock): undivided, and TIM3 with APB1 = HCLK/4."""
    a, b, f0, g4 = make(thumb(0xE7FE))[0], make(thumb(0xE7FE))[0], _f0(), _g4()
    b.bus.write(0x40021004, 5 << 8)
    return [(a, a.bus.get("TIM1"), 1), (b, b.bus.get("TIM3"), 2), (f0, f0.bus.get("TIM3"), 1), (g4, g4.bus.get("TIM2"), 1)]


def _wait(m, cycles):
    """Pass virtual time without a CPU, running the events that fall due."""
    m.advance(cycles / m.clock.hz + 1e-12)


@pytest.mark.parametrize("psc", [0, 7])
def test_timer_counter_can_be_written_stopped_and_preset(psc):
    for m, t, div in _timers():
        tick = (psc + 1) * div
        t.write32(PSC, psc)
        t.write32(ARR, 9999)
        t.write32(EVTGEN, 1)                           # UG: the prescaler takes effect
        t.write32(STS, 0)
        t.write32(CTRL1, 1)
        _wait(m, 1000 * tick)
        assert t.read32(CNT) == 1000
        t.write32(CNT, 0)                              # TIM_SetCounter(t, 0); while (TIM_GetCounter(t) < us);
        assert t.read32(CNT) == 0
        _wait(m, 300 * tick)
        assert t.read32(CNT) == 300
        t.write32(CTRL1, 0)
        _wait(m, 50 * tick)
        assert t.read32(CNT) == 300                    # keeps its value when stopped
        t.write32(CNT, 500)
        t.write32(CTRL1, 1)
        _wait(m, 100 * tick)
        assert t.read32(CNT) == 600 and not t.read32(STS) & 1
        _wait(m, 9400 * tick)                          # and overflows from there
        assert t.read32(CNT) == 0 and t.read32(STS) & 1
        t.write32(CNT, 20_000)                         # past the reload value: on to 0xFFFF
        _wait(m, 1000 * tick)
        assert t.read32(CNT) == 21_000


@pytest.mark.parametrize("psc", [0, 7])
def test_timer_interrupt_enable_keeps_the_count(psc):
    for m, t, div in _timers():
        tick = (psc + 1) * div
        fired = []
        t.update_irq = lambda: fired.append(m.clock.cycles) if t.regs.get(STS, 0) & t.regs.get(DINTEN, 0) else None
        t.write32(PSC, psc)
        t.write32(ARR, 9999)
        t.write32(EVTGEN, 1)                           # UG: the prescaler takes effect
        t.write32(STS, 0)
        t.write32(CTRL1, 1)
        start = m.clock.cycles
        _wait(m, 1000 * tick)
        t.write32(DINTEN, 1)
        assert t.read32(CNT) == 1000
        _wait(m, 25_000 * tick)
        assert fired == [start + 10_000 * tick, start + 20_000 * tick]
        t.write32(STS, 0)
        t.write32(EVTGEN, 1)                           # UG at 6000: flag now, next update a whole period later
        assert t.read32(CNT) == 0 and len(fired) == 3
        t.write32(STS, 0)
        _wait(m, 9_999 * tick)
        assert len(fired) == 3
        _wait(m, tick)
        assert len(fired) == 4
        t.write32(STS, 0)
        t.write32(CTRL1, 1 | t.URS)
        t.write32(EVTGEN, 1)                           # URS: UG sets no flag
        assert not t.read32(STS) & 1


def test_timer_reload_and_prescaler_changes_while_running():
    for m, t, div in _timers():
        t.write32(ARR, 9999)
        t.write32(CTRL1, 1)
        t.write32(DINTEN, 1)
        _wait(m, 1000 * div)
        t.write32(ARR, 4999)                           # no preload: at once, without a jump
        assert t.read32(CNT) == 1000
        _wait(m, 4000 * div)
        assert t.overflows == 1 and t.read32(CNT) == 0
        t.write32(CTRL1, 1 | t.ARPE)
        t.write32(ARR, 1999)                           # preloaded: from the next update on
        t.write32(PSC, 1)                              # as the prescaler always is
        assert t.read32(ARR) == 1999
        _wait(m, 4999 * div)
        assert t.overflows == 1 and t.read32(CNT) == 4999
        _wait(m, (1 + 2000 * 2) * div)
        assert t.overflows == 3 and t.read32(CNT) == 0


def test_timer_one_pulse_stops_without_an_interrupt_and_writes_do_not_repend():
    for m, t, div in _timers():
        t.write32(ARR, 999)
        t.write32(CTRL1, 1 | t.OPM)
        _wait(m, 1500 * div)
        assert t.read32(CTRL1) == t.OPM and t.read32(STS) & 1 and t.read32(CNT) == 0
        # a handler that writes another register before it clears the flag runs once
        t.write32(DINTEN, 1)
        exc = 16 + next(n for k, n in t.irqs.items() if "BRK" not in k and "TRG" not in k and "CC" not in k)
        assert m.nvic.pending[exc]
        m.nvic.pending[exc] = False
        t.write32(CCR1, 5)
        assert not m.nvic.pending[exc]


def test_timer_halfword_write_uses_the_live_32_bit_count():
    m = _g4()
    t = m.bus.get("TIM2")
    t.write32(ARR, 0xFFFFFFFF)
    t.write32(CTRL1, 1)
    _wait(m, 0x30005)
    t.write(CNT, 2, 0x0001)
    assert t.read32(CNT) == 0x30001


def test_arming_an_adc_keeps_the_timers_count():
    m = _g4()
    t, adc = m.bus.get("TIM1"), m.bus.get("ADC1")
    done = []
    adc.timer_trigger = lambda name: done.append(m.clock.cycles)
    t.write32(ARR, 9999)
    t.write32(0x04, 2 << 4)                            # TRGO on update
    t.write32(CTRL1, 1)
    _wait(m, 1000)
    t.arm_adc(adc, True)
    assert t.read32(CNT) == 1000
    _wait(m, 19_000)
    assert done == [10_000, 20_000]


def _irqs_of(m, t):
    """Record (cycle, flags that interrupt) at each interrupt check, and clear them like a handler."""
    out = []

    def check():
        on = t.regs.get(STS, 0) & t.regs.get(DINTEN, 0)
        if on:
            out.append((m.clock.cycles, on))
            t.regs[STS] &= ~on
    t.update_irq = check
    return out


def test_timer_compare_flags_come_at_their_count():
    """Without an interrupt (polled) and with one, in channel order."""
    for m, t, div in _timers():
        t.write32(ARR, 9999)
        t.write32(CCR1, 100)
        t.write32(CCR1 + 4, 5000)
        t.write32(CCR1 + 8, 0)                         # matches when the counter wraps to 0
        t.write32(CCR1 + 12, 10_000)                   # beyond the reload value: at the overflow on the N32
        late = 1 << 4 if t.MANUAL else 0
        t.write32(CTRL1, 1)
        start = m.clock.cycles
        _wait(m, 99 * div)
        assert t.read32(STS) == 0
        _wait(m, div)
        assert t.read32(STS) == 1 << 1
        _wait(m, 4900 * div)
        assert t.read32(STS) == 1 << 1 | 1 << 2
        t.write32(STS, 0)
        assert t.read32(STS) == 0                      # a cleared flag stays clear until the next match
        _wait(m, 5000 * div)
        assert t.read32(STS) == 1 | 1 << 3 | late
        t.write32(STS, 0)
        irqs = _irqs_of(m, t)
        t.write32(DINTEN, 0x1E)
        _wait(m, 20_000 * div)
        assert irqs == [(start + n * div, 1 << ch | (late if ch == 3 else 0)) for n, ch in
                        [(10_100, 1), (15_000, 2), (20_000, 3), (20_100, 1), (25_000, 2), (30_000, 3)]]


def test_timer_output_compare_tick_moves_its_own_compare_value():
    """CCR += delta in the handler: a tick of delta counts on a free-running timer."""
    for m, t, div in _timers():
        t.write32(ARR, 0xFFFF)
        times = []

        def handler():
            if t.regs.get(STS, 0) & 2 and t.regs.get(DINTEN, 0) & 2:
                times.append(m.clock.cycles)
                t.write32(STS, ~2 & 0xFFFF)
                t.write32(CCR1, (t.read32(CCR1) + 1000) & 0xFFFF)
        t.update_irq = handler
        t.write32(CCR1, 1000)
        t.write32(DINTEN, 2)
        t.write32(CTRL1, 1)
        start = m.clock.cycles
        _wait(m, 200_500 * div)
        assert times == [start + 1000 * div * (i + 1) for i in range(200)]


def test_timer_compare_ignores_inputs_and_honours_preload():
    for m, t, div in _timers():
        t.write32(ARR, 9999)
        t.write32(0x18, 1 | 8 << 8)                    # channel 1 an input, channel 2's value preloaded
        t.write32(CCR1, 100)
        t.write32(CCR1 + 4, 200)
        t.external_cc = 1 << 3                         # channel 3 driven by a board model
        t.write32(CCR1 + 8, 300)
        t.write32(CCR1 + 12, 400)
        t.write32(EVTGEN, 1)                           # UG: the preloaded value takes effect
        irqs = _irqs_of(m, t)
        t.write32(DINTEN, 0x1E)
        t.write32(CTRL1, 1)
        start = m.clock.cycles
        _wait(m, 1000 * div)
        assert irqs == [(start + 200 * div, 4), (start + 400 * div, 16)]
        t.write32(CCR1 + 4, 5000)                      # from the next period on
        _wait(m, 15_000 * div)
        assert irqs[2:] == [(start + 10_400 * div, 16), (start + 15_000 * div, 4)]
        t.capture(1)
        assert irqs[-1] == (m.clock.cycles, 2) and t.read32(CCR1) == 6000


def test_basic_timers_have_no_compare_flags():
    m = _g4()
    t = m.bus.get("TIM6")
    t.write32(ARR, 99)
    t.write32(CTRL1, 1)
    _wait(m, 1000)
    assert t.read32(STS) == 1


def _rtcs():
    """(machine, RTC, control register, flag register, first alarm register, first alarm flag)."""
    a, f0, g4 = make(thumb(0xE7FE))[0], _f0(), _g4()
    return [(m, m.bus.get("RTC"), *regs) for m, regs in
            ((a, (0x08, 0x0C, 0x1C, 0x100)), (f0, (0x08, 0x0C, 0x1C, 0x100)), (g4, (0x18, 0x50, 0x40, 1)))]


def _set_rtc(rtc, *writes, init=True):
    if init:
        rtc.write32(0x0C, 0x80)
    for off, v in writes:
        rtc.write32(off, v)
    if init:
        rtc.write32(0x0C, 0)


def _date(rtc):
    return hex(rtc.read32(0x04) & 0xFF1FFF), hex(rtc.read32(0x00))


TSH, DATE = 0x00, 0x04
DAY = 86400


@pytest.mark.parametrize("init", [True, False])
def test_rtc_setting_only_time_or_date_keeps_the_other(init):
    for m, rtc, *_ in _rtcs():
        for order in ((TSH, 0x120000), (DATE, 0x261220)), ((DATE, 0x261220), (TSH, 0x120000)):
            _set_rtc(rtc, *order, init=init)
            assert _date(rtc) == ("0x261220", "0x120000")
        m.advance(3 * DAY)
        _set_rtc(rtc, (TSH, 0x123000), init=init)
        assert _date(rtc) == ("0x261223", "0x123000")
        m.advance(5 * 3600)
        _set_rtc(rtc, (DATE, 0x270101), init=init)
        assert _date(rtc) == ("0x270101", "0x173000")
        rtc.system_reset("SYSRESETREQ")
        _set_rtc(rtc, (TSH, 0x080000), init=init)
        assert _date(rtc) == ("0x270101", "0x80000")


def test_rtc_init_mode_without_a_write_loses_no_time():
    """The Venus D's warm start enters init mode only to set the prescaler."""
    for m, rtc, *_ in _rtcs():
        _set_rtc(rtc, (TSH, 0x120000), (DATE, 0x261220))
        rtc.write32(0x0C, 0x80)
        m.advance(10)
        assert rtc.read32(TSH) == 0x120000              # stands still while it can be set
        rtc.write32(0x10, 0x7F00FF)
        rtc.write32(0x0C, 0)
        assert _date(rtc) == ("0x261220", "0x120010")


def test_rtc_alarms():
    MSK_S, MSK_M, MSK_H, WDSEL, MSK_D = 1 << 7, 1 << 15, 1 << 23, 1 << 30, 1 << 31
    for m, rtc, ctrl, flags, alarm, bit in _rtcs():
        exti = m.bus.get("EXTI")

        def seen(seconds):
            """Times at which alarm A fires during the next ``seconds``, its flag cleared each time."""
            out, end = [], m.clock.seconds + seconds
            while m.clock.seconds < end:
                m.advance(min(0.5, end - m.clock.seconds))
                if rtc.read32(flags) & bit:
                    out.append(_date(rtc))
                    rtc.write32(*((0x5C, bit) if flags == 0x50 else (flags, ~bit & 0xFFFF7F)))
                    assert exti.regs.get(0x14, 0) & 1 << 17
                    exti.write32(0x14, 1 << 17)
            return out

        def start(value):
            _set_rtc(rtc, (TSH, 0x115930), (DATE, 0x261220))         # a Sunday
            rtc.write32(alarm, value)
            rtc.write32(ctrl, 0x100)

        start(MSK_D | 0x120000)
        assert seen(60) == [("0x261220", "0x120000")]
        rtc.write32(TSH, 0x115959)                                   # set back: comes again
        assert seen(3) == [("0x261220", "0x120000")]
        start(MSK_D | MSK_H | MSK_M | 0x15)
        assert seen(120) == [("0x261220", "0x120015"), ("0x261220", "0x120115")]
        start(MSK_D | MSK_H | MSK_M | MSK_S)
        assert len(seen(10.1)) == 10                                 # every second
        rtc.write32(ctrl, 0)
        assert seen(5) == []
        after = rtc.now().replace(year=2026, month=12, day=20, hour=12, minute=0, second=0, microsecond=0)
        nxt = [rtc._next_match(v, after) for v in (0x31 << 24 | 0x120000, 0x20 << 24 | 0x120000,
                                                   WDSEL | 3 << 24 | 0x235959, 0)]
        assert [t and t.isoformat() for t in nxt] == ["2026-12-31T12:00:00", "2027-01-20T12:00:00",
                                                      "2026-12-23T23:59:59", None]


def test_rtc_alarm_interrupts():
    for (m, rtc, ctrl, *_), irq in zip(_rtcs(), (41, 2, 41)):
        alarm = 0x20 if ctrl == 8 else 0x48                          # alarm B
        rtc.write32(alarm, 1 << 31 | 1 << 23 | 1 << 15 | 1 << 7)
        rtc.write32(ctrl, 0x200)
        m.advance(2)
        assert not m.nvic.pending[16 + irq]
        rtc.write32(ctrl, 0x2200)                                    # with its interrupt
        m.advance(2)
        assert m.nvic.pending[16 + irq]
        rtc.reset()
        assert _queued(m) == []


@pytest.mark.parametrize("build", ["n32", "f0", "g4"])
def test_flash_warns_about_operations_the_chip_refuses(build, caplog):
    """They still take effect (settings of real images must not depend on this
    check), and each kind is logged once."""
    m = make(thumb(0xE7FE))[0] if build == "n32" else {"f0": _f0, "g4": _g4}[build]()
    boot(m, make(thumb(0xE7FE))[1])
    key, cr, erase, lock = (0x40022008, 0x40022014, 1 << 16 | 2 | 8 << 3, 1 << 31) if build == "g4" else \
        (0x40022004, 0x40022010, 0x42, 0x80)
    w, cell = m.bus.write, 0x08004000

    def warnings():
        out = [r.getMessage() for r in caplog.records if "refuse" in r.getMessage()]
        caplog.clear()
        return out

    def unlock_and_erase():
        w(key, 0x45670123)
        w(key, 0xCDEF89AB)
        if build != "g4":
            w(0x40022014, cell)
        w(cr, erase)

    unlock_and_erase()                                 # as firmware does it: silent
    w(cr, 1)
    if build == "f0":
        cpu_access(m, STRH, cell + 2, 0x0F00)
        cpu_access(m, STRH, cell, 0)
    else:
        cpu_access(m, STR, cell, 0x0F000000)
    w(cr, 0)
    w(cr, lock)
    assert warnings() == [] and m.r32(cell) == 0x0F000000

    cpu_access(m, STR, 0x4000, 0xFF345678)             # a wild pointer, through the alias at 0
    pc = m.test_code
    first, second = warnings()
    assert f"0x08004000 written while locked at pc=0x{pc:08x}" in first and "without an erase" in second
    assert m.r32(cell) == m.r32(0x4000) == 0xFF345678
    cpu_access(m, STR, cell, 0xFFFFFFFF)
    assert warnings() == []                            # once
    w(cr, erase)
    assert "erased while locked" in warnings()[0] and m.r32(cell) == 0xFFFFFFFF
    unlock_and_erase()
    cpu_access(m, STR, cell, 0)
    assert "without the program bit" in warnings()[0]


def test_code_written_to_flash_by_the_cpu_runs():
    """A store drops the old translation, at the flash's address and at its alias."""
    for base in (BASE, 0):
        # ldr r0,=f|1 ; ldr r1,=cell ; ldr r3,=(movs r2,#7) ; blx r0 ; movs r4,r2 ; strh r3,[r1] ; nop ; blx r0 ; b .
        main = thumb(0x4804, 0x4905, 0x4B05, 0x4780, 0x0014, 0x800B, 0xBF00, 0x4780, 0xE7FE, 0xBF00) + \
            struct.pack("<III", BASE + 0x501, base + 0x500, 0x2207)
        m, img = make(main)
        img[0x500:0x504] = thumb(0x2201, 0x4770)        # movs r2,#1 ; bx lr
        boot(m, img)
        m.run(cycles=2000)
        assert (m.reg("r4"), m.reg("r2")) == (1, 7)


def test_timer_parked_compare_channel_comes_back_through_a_preload():
    """Only the channel's interrupt is on, and only a value that waits for the update is in range."""
    def matches(m, t, *writes):
        for off, v in writes:
            t.write32(off, v)
        n = 0
        for _ in range(50):
            _wait(m, 1000 * t.core_cycles_per_tick())
            n += t.regs.get(STS, 0) >> 1 & 1                 # not read32: that would bring it up to date
            t.regs[STS] = 0
        return n
    for build in (lambda: make(thumb(0xE7FE))[0], _f0, _g4):
        m = build()
        t = m.bus.get("TIM3")
        for off, v in ((ARR, 999), (0x18, 0x08), (CCR1, 0xFFFF), (DINTEN, 2), (CTRL1, 1)):
            t.write32(off, v)
        assert matches(m, t, (CCR1, 500)) >= 48
        m = build()
        t = m.bus.get("TIM3")
        for off, v in ((ARR, 999), (CCR1, 1500), (DINTEN, 2), (CTRL1, 0x81)):
            t.write32(off, v)
        assert matches(m, t, (ARR, 1999)) >= 23


def test_g4_rtc_misr_shows_enabled_flags():
    rtc = _g4().bus.get("RTC")
    rtc.regs[0x50] = 7
    assert rtc.read32(0x54) == 0
    for bit in range(3):
        rtc.regs[0x18] = 1 << 12 + bit
        assert rtc.read32(0x54) == 1 << bit


def test_rtc_interrupt_turned_on_after_the_alarm_comes_at_once():
    for (m, rtc, ctrl, *_), irq in zip(_rtcs(), (41, 2, 41)):
        rtc.write32(0x20 if ctrl == 8 else 0x48, 1 << 31 | 1 << 23 | 1 << 15 | 1 << 7)
        rtc.write32(ctrl, 0x200)
        m.advance(2)
        assert not m.nvic.pending[16 + irq]
        rtc.write32(ctrl, 0x2200)
        assert m.nvic.pending[16 + irq]


def test_rtc_control_write_in_the_handler_does_not_repeat_the_interrupt():
    for (m, rtc, ctrl, *_), irq in zip(_rtcs(), (41, 2, 41)):
        rtc.write32(0x20 if ctrl == 8 else 0x48, 1 << 31 | 1 << 23 | 1 << 15 | 1 << 7)
        rtc.write32(ctrl, 0x2200)
        m.advance(2)
        assert m.nvic.pending[16 + irq]
        m.nvic.pending[16 + irq] = False                             # taken
        rtc.write32(ctrl, 0x2200)                                    # before it clears the flag
        assert not m.nvic.pending[16 + irq]
