"""TIM1-TIM8 against the N32G45x user manual (chapters 11 to 13), without firmware."""
import pytest

from test_periph_io import RAM, dma_setup, n32, pass_time

from marsemu.core.strict import APB1EN, APB2EN, enable

CTRL1, CTRL2, SMCTRL, DINTEN, STS, EVTGEN, CCMOD1, CCMOD2, CCEN, CNT, PSC, AR, REPCNT, CC1, BKDT, DCTRL, DADDR = (
    0x00, 0x04, 0x08, 0x0C, 0x10, 0x14, 0x18, 0x1C, 0x20, 0x24, 0x28, 0x2C, 0x30, 0x34, 0x44, 0x48, 0x4C)
UPDIS, ONEPM, DIR, ARPEN = 2, 8, 0x10, 0x80


def tim(name, *writes, strict=False):
    m = n32()
    if strict:
        enable(m)
        m.bus.get("RCC").regs.update({APB1EN: 0x3F, APB2EN: 1 << 11 | 1 << 13})
    t = m.bus.get(name)
    for off, v in writes:
        t.write32(off, v)
    return m, t


def irq_times(m, t, flags):
    """The cycles at which ``flags`` raise an interrupt; clears them like a handler."""
    out, start = [], m.clock.cycles

    def check():
        if t.regs.get(STS, 0) & t.regs.get(DINTEN, 0) & flags:
            out.append(m.clock.cycles - start)
            t.regs[STS] = 0
    t.update_irq = check
    return out


def counts(m, t, n):
    out = []
    for _ in range(n):
        out.append(t.read32(CNT))
        pass_time(m, 1)
    return out


# ------------------------------------------------------------------ when values take effect
def test_the_prescaler_waits_for_an_update_in_a_stopped_timer_too():
    m, t = tim("TIM3", (PSC, 99), (AR, 9), (CTRL1, 1))
    pass_time(m, 10)
    assert t.read32(STS) & 1                                # the first period runs undivided
    t.write32(STS, 0)
    pass_time(m, 999)
    assert not t.read32(STS) & 1
    pass_time(m, 1)
    assert t.read32(STS) & 1
    m, t = tim("TIM3", (PSC, 99), (AR, 9), (EVTGEN, 1), (STS, 0), (CTRL1, 1))
    pass_time(m, 999)
    assert not t.read32(STS) & 1


def test_preloaded_values_wait_and_lose_their_wait_with_the_preload_bit():
    m, t = tim("TIM3", (AR, 999), (CCMOD1, 0x68), (CC1, 500), (CTRL1, 1))
    assert t.pwm_duty(1) == 0
    pass_time(m, 1000)
    assert t.pwm_duty(1) == 0.5
    t.write32(CC1, 250)
    assert t.pwm_duty(1) == 0.5
    t.write32(CCMOD1, 0x60)
    assert t.pwm_duty(1) == 0.25


def test_updis_keeps_the_values_even_on_udgn():
    m, t = tim("TIM3", (AR, 999), (CCMOD1, 0x68), (CC1, 500), (PSC, 9), (CTRL1, 1 | UPDIS))
    pass_time(m, 1500)
    t.write32(EVTGEN, 1)
    assert t.read32(CNT) == 0 and not t.read32(STS) & 1 and t.pwm_duty(1) == 0
    pass_time(m, 500)
    assert t.read32(CNT) == 500                             # the prescaler, too
    t.write32(CTRL1, 1)
    pass_time(m, 500)
    assert t.pwm_duty(1) == 0.5


def test_updis_does_not_end_one_pulse_mode():
    m, t = tim("TIM3", (AR, 99), (CTRL1, 1 | UPDIS | ONEPM))
    pass_time(m, 250)
    assert t.read32(CTRL1) & 1 and t.read32(CNT) == 50


def test_a_reload_value_of_0_stops_the_counter():
    m, t = tim("TIM3", (AR, 0), (DINTEN, 1), (CTRL1, 1))
    pass_time(m, 1000)
    assert t.read32(STS) == 0 and t.read32(CNT) == 0 and m.clock.next_deadline() is None
    t.write32(AR, 99)
    pass_time(m, 99)
    assert t.read32(STS) == 0
    pass_time(m, 1)
    assert t.read32(STS) & 1
    t.write32(STS, 0)
    t.write32(CTRL1, 1 | ARPEN)
    t.write32(AR, 0)                                        # from the next update on
    pass_time(m, 1000)
    assert t.read32(STS) & 1 and t.overflows == 2


def test_a_reload_value_of_0_stops_a_counter_that_is_past_0():
    m, t = tim("TIM3", (AR, 99), (DINTEN, 1), (CTRL1, 1))
    pass_time(m, 40)
    t.write32(AR, 0)
    pass_time(m, 100_000)
    assert t.read32(CNT) == 40 and t.read32(STS) == 0 and m.clock.next_deadline() is None
    t.write32(AR, 99)
    pass_time(m, 60)
    assert t.read32(STS) & 1 and t.read32(CNT) == 0


# ------------------------------------------------------------------ repetition counter
@pytest.mark.parametrize("dinten", [0, 1])
def test_an_update_comes_every_repcnt_plus_1_overflows(dinten):
    m, t = tim("TIM1", (AR, 99), (REPCNT, 9), (EVTGEN, 1), (STS, 0), (DINTEN, dinten))
    irqs = irq_times(m, t, 1)
    t.write32(CTRL1, 1)
    pass_time(m, 999)
    assert not t.read32(STS) & 1 and not irqs
    pass_time(m, 1)
    assert irqs == [1000] if dinten else t.read32(STS) & 1
    t.write32(REPCNT, 1)                                    # loaded at the next update
    t.write32(STS, 0)
    pass_time(m, 1400)
    assert irqs[1:] == [2000, 2200, 2400] if dinten else t.read32(STS) & 1
    assert t.overflows == 24 and t.rep == 1
    t.write32(EVTGEN, 1)                                    # an update at once, whatever the count
    assert t.held == {}
    m, t = tim("TIM3", (AR, 99), (REPCNT, 9), (EVTGEN, 1), (STS, 0), (CTRL1, 1))     # has none
    pass_time(m, 100)
    assert t.read32(STS) & 1


def test_the_repetition_counter_holds_preloads_and_adc_triggers_back():
    m, t = tim("TIM8", (AR, 9999), (REPCNT, 3), (CTRL2, 2 << 4), (CCMOD1, 0x68), (EVTGEN, 1), (CC1, 5000))
    adc, at = m.bus.get("ADC3"), []
    adc.provider = lambda name, ch: at.append(m.clock.cycles - start)
    adc.write32(0x08, 1 | 1 << 20 | 4 << 17)                # T8_TRGO
    t.write32(CTRL1, 1)
    start = m.clock.cycles
    pass_time(m, 39_999)
    assert t.pwm_duty(1) == 0
    pass_time(m, 80_001)
    assert t.pwm_duty(1) == 0.5 and at == [40_000, 80_000, 120_000]


def test_no_trgo_without_update_events():
    m, t = tim("TIM3", (AR, 99), (CTRL2, 2 << 4), (CTRL1, 1 | UPDIS))
    adc, at = m.bus.get("ADC1"), []
    adc.provider = lambda name, ch: at.append(ch)
    adc.write32(0x08, 1 | 1 << 20 | 4 << 17)
    pass_time(m, 1000)
    assert at == []


# ------------------------------------------------------------------ direction
def test_counting_down():
    m, t = tim("TIM3", (AR, 4), (CTRL1, DIR), (EVTGEN, 1), (STS, 0), (CC1, 3), (CTRL1, DIR | 1))
    assert counts(m, t, 11) == [4, 3, 2, 1, 0, 4, 3, 2, 1, 0, 4]
    t.write32(CTRL1, DIR)
    t.write32(CNT, 4)
    t.write32(STS, 0)
    irqs = irq_times(m, t, 3)
    t.write32(DINTEN, 3)
    t.write32(CTRL1, DIR | 1)
    pass_time(m, 11)
    assert irqs == [1, 5, 6, 10, 11]                        # compare at 3, underflow after 0


def test_counting_down_with_a_new_reload_value_keeps_the_count():
    m, t = tim("TIM3", (AR, 99), (CTRL1, DIR), (EVTGEN, 1), (CTRL1, DIR | 1))
    pass_time(m, 40)
    t.write32(AR, 199)
    assert t.read32(CNT) == 59
    pass_time(m, 60)
    assert t.read32(CNT) == 199
    t.write32(CNT, 300)                                     # above the reload value: down from there
    pass_time(m, 301)
    assert t.read32(CNT) == 199


@pytest.mark.parametrize("camsel, cc4, cc0, cc8", [(1, [12], [], [8]), (2, [4], [16], []), (3, [4, 12], [16], [8])])
def test_centre_aligned_counting(camsel, cc4, cc0, cc8):
    """Figure 11-22: reload 8, compare values 4, 0, 8 and beyond."""
    writes = (AR, 8), (CC1, 4), (CC1 + 4, 0), (CC1 + 8, 8), (CC1 + 12, 9), (CTRL1, camsel << 5)
    m, t = tim("TIM1", *writes, (CTRL1, camsel << 5 | 1))
    assert counts(m, t, 18) == [0, 1, 2, 3, 4, 5, 6, 7, 8, 7, 6, 5, 4, 3, 2, 1, 0, 1]
    assert t.read32(CTRL1) & DIR == 0
    pass_time(m, 8)
    assert t.read32(CTRL1) & DIR                            # the direction, by hardware
    for flag, want in ((1, [8, 16]), (2, cc4), (4, cc0), (8, cc8), (16, [8])):
        m, t = tim("TIM1", *writes, (DINTEN, flag))
        irqs = irq_times(m, t, flag)
        t.write32(CTRL1, camsel << 5 | 1)
        pass_time(m, 16)
        assert irqs == want, flag
        m, t = tim("TIM1", *writes, (CTRL1, camsel << 5 | 1))       # polled, much later
        pass_time(m, 1600)
        assert bool(t.read32(STS) & flag) == bool(want)


def test_adc_triggers_follow_the_direction():
    m, t = tim("TIM1", (AR, 10_000), (CC1, 3000), (CTRL1, DIR), (EVTGEN, 1))
    adc, at = m.bus.get("ADC1"), []
    adc.provider = lambda name, ch: at.append(m.clock.cycles - start)
    adc.write32(0x08, 1 | 1 << 20)                          # T1_CC1
    t.write32(CTRL1, DIR | 1)
    start = m.clock.cycles
    pass_time(m, 20_002)
    assert at == [7000, 17_001]


# ------------------------------------------------------------------ compare flags, inputs
@pytest.mark.parametrize("dinten", [0, 2])
def test_a_compare_value_beyond_the_reload_raises_its_flag_at_the_overflow(dinten):
    m, t = tim("TIM3", (AR, 9), (CC1, 20), (DINTEN, dinten))
    irqs = irq_times(m, t, 2)
    t.write32(CTRL1, 1)
    pass_time(m, 9)
    assert not t.read32(STS) & 2
    pass_time(m, 11)
    assert irqs == [10, 20] if dinten else t.read32(STS) & 2


def test_reading_a_captured_value_clears_the_flag_and_a_second_capture_shows():
    m, t = tim("TIM3", (AR, 9999), (CCMOD1, 1), (CTRL1, 1))
    pass_time(m, 100)
    t.capture(1)
    assert t.peek(CC1) == 100 and t.read32(STS) == 2
    assert t.read32(CC1) == 100 and t.read32(STS) == 0
    t.capture(1)
    t.capture(1)
    assert t.read32(STS) == 0x202


def test_events_by_software():
    m, t = tim("TIM1", (AR, 9999), (CCMOD1, 1 << 8), (BKDT, 0x8000), (CTRL2, 1), (DINTEN, 0xFE), (CTRL1, 1))
    pending = lambda name: m.nvic.pending[16 + t.irqs[name]]            # noqa: E731
    pass_time(m, 100)
    t.write32(EVTGEN, 6)
    assert t.read32(STS) == 6 and t.read32(CC1 + 4) == 100 and pending("TIM1_CC") and not pending("TIM1_BRK")
    t.write32(EVTGEN, 0x60)
    assert t.read32(STS) & 0x60 == 0x60 and pending("TIM1_TRG_COM")
    t.write32(EVTGEN, 0x80)
    assert t.read32(STS) & 0x80 and pending("TIM1_BRK") and not t.read32(BKDT) & 0x8000
    m, t = tim("TIM6", (EVTGEN, 0xFE))                      # has only the update
    assert t.read32(STS) == 0


def test_what_waits_for_an_unmodelled_input_is_named():
    m, t = tim("TIM3", (CCMOD1, 1), (CCEN, 1), (SMCTRL, 0x54), strict=True)
    t.write32(CCEN, 1)
    assert [(v["kind"], v["note"], v["text"][:22]) for v in m.violations()] == [
        ("unmodelled", True, "TIM3: the input captur"), ("unmodelled", True, "TIM3: the slave mode i")]


# ------------------------------------------------------------------ outputs
def test_aoen_turns_the_outputs_on_at_the_next_update():
    m, t = tim("TIM8", (AR, 99), (BKDT, 0x4000), (CTRL1, 1))
    pass_time(m, 99)
    assert t.read32(BKDT) == 0x4000
    pass_time(m, 1)
    assert t.read32(BKDT) == 0xC000
    m, t = tim("TIM8", (BKDT, 0x4000), (CTRL1, UPDIS), (EVTGEN, 1))
    assert t.read32(BKDT) == 0x4000


@pytest.mark.parametrize("writes, duty", [
    ([], 0.25), ([(CCMOD2, 0x70)], 0.75), ([(CCEN, 0x300)], 0.75), ([(CCMOD2, 0x50)], 1), ([(CCMOD2, 0x40)], 0),
    ([(CCMOD2, 0)], 0), ([(CC1 + 8, 5000)], 1), ([(AR, 1999)], 0.5), ([(CTRL1, DIR)], 1001 / 4000),
    ([(CTRL1, 0x20), (AR, 4000)], 0.25)])
def test_the_duty_cycle_of_an_output(writes, duty):
    m, t = tim("TIM8", (AR, 3999), (CCMOD2, 0x60), (CC1 + 8, 1000), (CCEN, 0x100), *writes)
    assert t.pwm_duty(3) == pytest.approx(duty)


def test_the_b2500s_references_are_duty_cycles(b2500_bench):
    plant = b2500_bench().plant
    t = plant.tim8
    for off, v in ((AR, 1999), (CCMOD2, 0x6060), (CC1 + 8, 1257), (CC1 + 12, 1000)):
        t.write32(off, v)
    plant._read_refs()
    assert plant.pv[0].v_ref == pytest.approx((4374 - 2514) * 500 / 31 / 1000)
    assert plant.pv[0].i_lim == pytest.approx((4224 - 2000) / 0.2793 / 1000)
    t.write32(CC1 + 12, 4224)                               # 100 %, and no more than that
    plant._read_refs()
    assert plant.pv[0].i_lim == pytest.approx(224 / 0.2793 / 1000)


@pytest.mark.parametrize("writes, why", [
    ([], None), ([(CCMOD2, 0x6000)], "no PWM mode"), ([(CCMOD2, 0x6061)], "channels are inputs"),
    ([(PSC, 7199), (EVTGEN, 1)], "a PWM of 5 Hz"), ([(AR, 0)], "auto-reload is 0"),
    ([(CCMOD2, 0x5040), (AR, 0)], None),                    # forced levels need no counter
    ([(BKDT, 0x4000)], None)])
def test_strict_mode_wants_a_real_pwm_for_a_converter(b2500_bench, writes, why):
    plant = b2500_bench().plant
    m = plant.m
    enable(m)
    m.bus.get("RCC").regs.update({APB2EN: 1 << 3 | 1 << 13, APB1EN: 1})
    m.bus.get("GPIOB").regs.update({0x00: 0x11444444, 0x0C: 0xC0})
    for t in (plant.tim8, plant.tim2):
        for off, v in ((AR, 3999), (CCMOD2, 0x6060), (BKDT, 0x8000)):
            t.write32(off, v)
    for off, v in [*writes, (CCEN, 0x1100), (CTRL1, 1)]:
        plant.tim8.write32(off, v)
    plant.tim2.write32(CCEN, 0x1100)
    plant.tim2.write32(CTRL1, 1)
    m.clock.cycles += 5000
    plant._read_refs()
    texts = [v["text"] for v in m.violations() if not v["note"]]
    assert plant.pv[1].enabled and plant.pv[0].enabled == (why is None)
    assert texts == [] if why is None else why in texts[0]


def test_strict_mode_keeps_locked_bits():
    m, t = tim("TIM1", (CCMOD1, 0x68), (BKDT, 0x8300 | 0x20), strict=True)
    t.write32(BKDT, 0x0030)                                 # MOEN can go, dead time and lock level stay
    t.write32(CCMOD1, 0x70)
    t.write32(CCEN, 3)
    t.write32(CTRL2, 0x120)
    assert [t.read32(o) for o in (BKDT, CCMOD1, CCEN, CTRL2)] == [0x0320, 0x68, 1, 0x20]
    assert [v["kind"] for v in m.violations()] == ["timer"] * 4
    t.write32(CCMOD2, 1)                                    # channel 3 is an input: its polarity is free
    t.write32(CCEN, 1 | 0x200)
    assert t.read32(CCEN) == 0x201 and len(m.violations()) == 4
    t.reset()
    t.write32(BKDT, 0x30)
    assert t.read32(BKDT) == 0x30


def test_strict_mode_takes_the_lock_level_only_once():
    m, t = tim("TIM8", (BKDT, 0x8000), (BKDT, 0x8000), strict=True)
    assert m.violations() == []
    t.write32(BKDT, 0x8300)
    assert t.read32(BKDT) == 0x8000 and "keeps bits 0x300 " in m.violations()[0]["text"]


def test_strict_mode_reports_centre_aligned_counting_set_in_a_running_timer():
    m, t = tim("TIM1", (AR, 99), (CTRL1, 0x20), (CTRL1, 0x21), strict=True)
    assert m.violations() == []
    m, t = tim("TIM1", (AR, 99), (CTRL1, 1), (CTRL1, 0x21), strict=True)
    assert "centre-aligned" in m.violations()[0]["text"]


def test_strict_mode_keeps_ccxsel_while_the_channel_is_on():
    m, t = tim("TIM3", (CCEN, 0x10), (CCMOD1, 0x0101), strict=True)
    assert t.read32(CCMOD1) == 1 and [v["kind"] for v in m.violations()] == ["timer"]


# ------------------------------------------------------------------ clock, DMA
def test_timclksel_runs_tim1_and_tim8_from_sysclk():
    m = n32()
    rcc = m.bus.get("RCC")
    rcc.regs.update({0x04: 5 << 11 | 5 << 8, 0x2C: 0x3800})             # both APBs at HCLK/4
    names = "TIM1", "TIM8", "TIM2"
    assert [m.bus.get(n).core_cycles_per_tick() for n in names] == [2, 2, 2]
    rcc.regs[0x2C] |= 1 << 29
    assert [m.bus.get(n).core_cycles_per_tick() for n in names] == [1, 1, 2]


def test_an_update_asks_for_a_dma_item():
    m, t = tim("TIM3", (AR, 99), (CCMOD1, 0x60), (DINTEN, 0x100))
    m.write(RAM, b"".join(v.to_bytes(2, "little") for v in (10, 20, 30, 40)))
    d = dma_setup(m, 3, 0x400 | 0x100 | 0x80 | 0x20 | 0x10 | 1, 4, t.base + CC1, RAM)       # TIM3_UP, circular
    seen = []
    t.write32(CTRL1, 1)
    for _ in range(5):
        pass_time(m, 100)
        seen.append((t.regs[CC1], d.read32(0x08 + 2 * 0x14 + 4)))
    assert seen == [(10, 3), (20, 2), (30, 1), (40, 4), (10, 3)] and d.read32(0) >> 8 & 6 == 6
    t.write32(DINTEN, 0)
    pass_time(m, 500)
    assert t.regs[CC1] == 10


@pytest.mark.parametrize("ccdsel, at", [(0, 30), (8, 100)])
def test_a_compare_match_moves_a_port_to_memory(ccdsel, at):
    m, t = tim("TIM2", (AR, 99), (CC1 + 8, 30), (DINTEN, 0x800), (CTRL2, ccdsel))
    gpio = m.bus.get("GPIOB")
    gpio.float_level = 0
    gpio.inputs[9] = 1
    d = dma_setup(m, 1, 0x400 | 0x100 | 0x80 | 1, 2, gpio.base + 0x10 - 8, RAM)             # TIM2_CH3
    t.write32(CTRL1, 1)
    pass_time(m, at - 1)
    assert d.read32(0x0C) == 2
    pass_time(m, 1)
    assert d.read32(0x0C) == 1 and m.read(RAM, 2) == gpio.read32(8).to_bytes(4, "little")[:2]


def test_a_dma_burst_through_daddr_and_a_mapped_channel():
    m, t = tim("TIM8", (AR, 99), (DINTEN, 0x100), (DCTRL, 2 << 8 | 13))
    m.write(RAM, b"".join(v.to_bytes(2, "little") for v in (11, 12, 13)))
    d = m.bus.get("DMA2")
    d.write32(0xA8, 1)
    d.write32(0x18 + 5 * 0x14, 3)                           # channel 6: TIM8_UP
    dma_setup(m, 6, 0x400 | 0x100 | 0x80 | 0x10 | 1, 3, t.base + DADDR, RAM, "DMA2")
    t.write32(EVTGEN, 1)
    assert [t.regs.get(CC1 + 4 * i) for i in range(3)] == [11, 12, 13]
    assert d.read32(0) >> 20 & 2


def test_a_channel_is_off_after_the_last_item_a_timer_asked_for():
    m, t = tim("TIM3", (AR, 99), (CCMOD1, 0x60), (DINTEN, 0x100))
    d = dma_setup(m, 3, 0x400 | 0x100 | 0x80 | 0x10 | 1, 2, t.base + CC1, RAM)
    t.write32(CTRL1, 1)
    pass_time(m, 150)
    assert d.read32(0x08 + 2 * 0x14) & 1 and not d.read32(0) & 0x200
    pass_time(m, 100)
    assert not d.read32(0x08 + 2 * 0x14) & 1 and d.read32(0) & 0x200
