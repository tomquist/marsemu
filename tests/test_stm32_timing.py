"""What takes time on the STM32G4 and F0, and the blocks that wait for it (no firmware needed)."""
import pytest

from marsemu.periph import n32g45x as n32
from marsemu.periph.comp import HYST_MV
from tests.test_micro import _board, _g4, _relays
from tests.test_strict_stm32 import chip, clocks, g4, texts

ADC, COMMON = "ADC1", "ADC12_Common"
ISR, IER, CR, CFGR, CFGR2, SMPR1, SQR1, DR = 0x00, 0x04, 0x08, 0x0C, 0x10, 0x14, 0x30, 0x40
JSQR, JDR1, TR1 = 0x4C, 0x80, 0x20
EOC, EOS, OVR, JEOC, JEOS, AWD1 = 4, 8, 0x10, 0x20, 0x40, 0x80


def step(m, cycles):
    m.advance((int(cycles) + 0.5) / m.clock.hz)


# -- HRTIM
def hrtim(per=1000, cmp=(), udm=False, trigger=0, key="A"):
    """A timer with a tick of one CPU cycle; the returned list gets the times of the ADC triggers."""
    m = _g4()
    h, u, at = m.hrtim, m.hrtim.units[key], []
    h.adc_listeners[:] = [lambda trg: at.append((trg, m.now()))]
    u.write32(0x00, 5)
    u.write32(0x14, per)
    for off, v in zip(u.CMP_OFF, cmp):
        u.write32(off, v)
    u.write32(0x6C, 0x10 if udm else 0)
    h.common.write32(0x3C, trigger)
    h.active = True
    h.units["M"].write32(0x00, 1 << 17)
    return m, u, at


@pytest.mark.parametrize("udm, want", [(False, [300, 1000, 1300, 2000]), (True, [300, 1000, 1700, 2000, 2300])])
def test_an_hrtim_compare_event_comes_when_the_counter_gets_there(udm, want):
    m, u, at = hrtim(cmp=(0, 0, 300), udm=udm, trigger=1 << 11 | 1 << 13)        # ADC1R: compare 3 and period of A
    step(m, 2301 if udm else 2001)
    assert [t for _, t in at] == want and {n for n, _ in at} == {1}


def test_the_hrtims_counter_can_be_read_and_is_written_only_while_it_stands():
    m, u, _ = hrtim(udm=True)
    step(m, 1300)
    assert u.read32(0x10) == 700                                # on the way down
    u.write32(0x10, 5)
    assert u.read32(0x10) == 700
    m.hrtim.units["M"].write32(0x00, 0)
    u.write32(0x10, 5)
    step(m, 50)
    assert u.read32(0x10) == 5


def test_an_hrtim_interrupt_and_the_repetition_counter():
    m, u, _ = hrtim(cmp=(250,))
    m.hrtim.units["M"].write32(0x00, 0)
    u.write32(0x18, 2)                                          # loaded at the start
    u.write32(0x0C, 1 | 0x10)                                   # compare 1, repetition
    m.hrtim.units["M"].write32(0x00, 1 << 17)
    got = []
    for _ in range(6):
        step(m, 500)
        got.append(u.read32(0x04) & 0x11)
        u.write32(0x08, 0x7F)
    assert got == [1, 0, 1, 0, 1, 0x10]


@pytest.mark.parametrize("rom, want", [(0, [1000, 2000, 3000]), (1, [2000, 4000]), (2, [1000, 3000])])
def test_roll_overs_up_and_down_and_what_counts_them(rom, want):
    for rep in (0, 1):
        m, u, at = hrtim(udm=True, trigger=1 << 14)             # ADC1R: reset and roll-over of A
        m.hrtim.units["M"].write32(0x00, 0)
        u.write32(0x6C, 0x10 | rom << 6 | rom << 10)
        u.write32(0x18, rep)
        u.write32(0x0C, 0x10 | 1 << 13)                         # repetition, reset and roll-over
        m.hrtim.units["M"].write32(0x00, 1 << 17)
        reps, rolls = [], []
        for t in range(1000, 5000, 1000):
            step(m, t - m.now())
            isr = u.read32(0x04)
            u.write32(0x08, 0x3FFF)
            reps += [t] * bool(isr & 0x10)
            rolls += [t] * bool(isr & 1 << 13)
        assert rolls[:len(want)] == want and [t for _, t in at] == rolls
        assert reps == rolls[rep::rep + 1] and m.nvic.pending[16 + 68]


def test_a_new_compare_value_counts_from_the_next_period():
    m, u, at = hrtim(cmp=(0, 0, 300), trigger=1 << 11)
    step(m, 100)
    u.write32(0x28, 600)
    step(m, 2000)
    assert [t for _, t in at] == [300, 1600]


def test_a_compare_value_written_after_the_last_event_counts_from_the_next_period():
    m, u, at = hrtim(cmp=(0, 0, 300), trigger=1 << 11)
    step(m, 500)
    u.write32(0x28, 700)
    u.write32(0x28, 600)
    step(m, 2200)
    assert [t for _, t in at] == [300, 1600, 2600]


@pytest.mark.parametrize("unit, off, v", [("A", 0x0C, 1), ("M", 0x00, 0), (None, 0x04, 1 << 9)])     # DIER, off, reset
def test_a_write_loses_no_event_that_came_due_in_its_slice(unit, off, v):
    m, u, at = hrtim(cmp=(0, 0, 300), trigger=1 << 11)
    m.clock.cycles = 301                                        # as inside a slice: the clock has delivered nothing yet
    (m.hrtim.units[unit] if unit else m.hrtim.common).write32(off, v)
    assert len(at) == 1
    m.clock.run_due()
    assert len(at) == 1


def event(m, low=0, sens=0):
    """COMP4 against 2000 counts on external event 2, which resets output TA1."""
    dac, comp = m.bus.get("DAC1"), m.bus.get("COMP")
    dac.write32(0x00, 1)
    dac.write32(0x08, 2000)
    comp.write32(0x0C, 0x51)
    common = m.hrtim.common
    common.write32(common.EECR1, (1 | low << 2 | sens << 3) << 6)
    m.hrtim.units["A"].write32(0x40, 1 << 22)
    return comp


def test_an_external_event_resets_the_outputs_that_name_it():
    m, u, _ = hrtim()
    comp, h = event(m), m.hrtim
    comp.drive("PB0", 1000)
    assert h.take_cut() == 0
    comp.drive("PB0", 2100)
    assert h.take_cut() == h.take_cut() == 1                    # as long as it is active
    comp.drive("PB0", 1000)
    assert h.take_cut() == 0
    u.write32(0x40, 1 << 21)                                    # another event
    comp.drive("PB0", 2100)
    assert h.take_cut() == 0


def test_an_external_event_by_its_edge_resets_once():
    m, _, _ = hrtim()
    comp, h = event(m, sens=2), m.hrtim                         # falling
    comp.drive("PB0", 2100)
    assert h.take_cut() == 0
    comp.drive("PB0", 1000)
    assert (h.take_cut(), h.take_cut()) == (1, 0)


def test_a_reset_forgets_what_an_external_event_did():
    m, _, _ = hrtim()
    comp, h = event(m, sens=1), m.hrtim
    comp.drive("PB0", 2100)
    h.common.reset()
    assert h.take_cut() == 0


def test_a_comparators_hysteresis_is_below_its_threshold():
    m = _g4()
    comp = event(m)
    comp.write32(0x0C, 0x51 | 3 << 16)
    width = 3 * HYST_MV * 4.096 / comp.vref
    for v, out in ((1999, False), (2001, True), (2001 - width, True), (1998 - width, False), (1999, False)):
        comp.drive("PB0", v)
        assert comp.output(4) is out, v


def test_the_bridge_current_is_limited_by_the_firmwares_comparators():
    m, plant = _board()
    _relays(m, grid=True)
    m.hrtim.units["M"].write32(0x00, 2 | 1 << 17)
    assert plant.limit.apply(60.0, 0.05) is None                # nothing is set up
    dac3, dac1, comp, common = (m.bus.get(n) for n in ("DAC3", "DAC1", "COMP", "HRTIM_Common"))
    for dac, v in ((dac3, 0x900), (dac1, 0x700)):               # +-256 counts
        dac.write32(0x00, 1)
        dac.write32(0x08, v)
    comp.write32(0x00, 0x41)
    comp.write32(0x0C, 0x51)
    common.write32(common.EECR1, (1 | 1 << 2) << 6 | 1 << 18)   # event 2: COMP4, active low; event 4: COMP1
    for off in (0x40, 0x48):
        m.hrtim.units["A"].write32(off, 1 << 22 | 1 << 24)
    got = [plant.limit.apply(i, 0.05) for i in (12.7, 60.0, 12.7, -60.0, 0.0)]
    assert got == [None, pytest.approx(12.8), None, pytest.approx(-12.8), None] and plant.limit.cuts == 2


# -- ADC
def adc(name=ADC, seq=(1,), cfgr=0, ckmode=3, **kw):
    """An ADC with HCLK / 4 (42.5 MHz), 2.5 clocks of sampling, and a list of its samples' (channel, time)."""
    m = _g4()
    a = m.bus.get(name)
    m.bus.get("ADC12_Common" if name in ("ADC1", "ADC2") else "ADC345_Common").write32(0x08, ckmode << 16)
    got = []

    def provider(_, ch):
        got.append((ch, m.now()))
        return 100 * ch + len(got)
    a.provider = provider
    a.write32(SQR1, len(seq) - 1 | sum(c << 6 + 6 * i for i, c in enumerate(seq)))
    a.write32(CFGR, cfgr)
    a.write32(CR, 1 << 28 | 1)
    return m, a, got


def start(a, bit=4):
    a.write32(CR, a.regs[CR] | bit)


LAT = 2.125 * 4


def test_a_conversion_takes_its_sampling_time_and_12_5_clocks():
    m, a, got = adc(seq=(1, 2))
    a.write32(SMPR1, 2 << 6)                                    # IN2: 12.5 clocks
    a.write32(IER, EOC)
    start(a)
    step(m, LAT + 4 * 15 - 1)
    assert not a.read32(ISR) & EOC
    step(m, 2)
    assert a.read32(ISR) & (EOC | EOS) == EOC and a.read32(DR) == 101 and m.nvic.pending[16 + 18]
    step(m, 4 * 25 - 2)
    assert not a.read32(ISR) & EOC
    step(m, 2)
    assert a.read32(ISR) & (EOC | EOS) == EOC | EOS and a.read32(DR) == 202 and not a.read32(CR) & 4
    assert [t for _, t in got] == pytest.approx([0, LAT + 60], abs=1)            # each when it begins


@pytest.mark.parametrize("cfgr, cfgr2, clocks_, value", [
    (3 << 3, 0, 9, 200 >> 6), (1 << 15, 0, 15, 200 << 4), (0, 1 | 1 << 2 | 2 << 5, 60, 200)])
def test_resolution_alignment_and_oversampling(cfgr, cfgr2, clocks_, value):
    m, a, _ = adc(cfgr=cfgr)
    a.provider = lambda *_: 200
    a.write32(CFGR2, cfgr2)
    start(a)
    step(m, LAT + 4 * clocks_ - 2)
    assert not a.read32(ISR) & EOC
    step(m, 4)
    assert a.read32(ISR) & EOC and a.read32(DR) == value


def test_an_unread_result_is_an_overrun():
    for ovrmod, want in ((0, 101), (1, 202)):
        m, a, _ = adc(seq=(1, 2), cfgr=ovrmod << 12)
        start(a)
        step(m, 200)
        assert a.read32(ISR) & OVR and a.read32(DR) == want


def test_a_trigger_during_a_conversion_is_ignored():
    m, a, got = adc(cfgr=1 << 10 | 21 << 5)                     # HRTIM ADC trigger 1, rising
    m.hrtim.active = True
    start(a)
    for wait in (10, 10, 100):
        a.hrtim_trigger(1)
        step(m, wait)
    a.hrtim_trigger(1)
    assert [t for _, t in got] == pytest.approx([0, 120], abs=1)


def test_discontinuous_mode_converts_one_group_per_trigger():
    m, a, got = adc(seq=(1, 2, 3), cfgr=1 << 10 | 21 << 5 | 1 << 16 | 1 << 17)          # two at a time
    m.hrtim.active = True
    start(a)
    flags = []
    for _ in range(3):
        a.hrtim_trigger(1)
        step(m, 300)
        flags.append(a.read32(ISR) & EOS)
        a.write32(ISR, 0x7FF)
    assert [ch for ch, _ in got] == [1, 2, 3, 1, 2] and flags == [0, EOS, 0]


def test_injected_conversions_go_first_and_the_regular_one_starts_again():
    m, a, got = adc(seq=(1,))
    a.write32(JSQR, 5 << 9)
    start(a)
    step(m, LAT + 20)
    start(a, 8)
    step(m, LAT + 61)
    assert not a.read32(ISR) & JEOC                             # breaking one off takes a clock more
    step(m, 4)
    assert a.read32(ISR) & (EOC | JEOC | JEOS) == JEOC | JEOS and a.read32(JDR1) == 502
    step(m, 54)
    assert not a.read32(ISR) & EOC
    step(m, 6)
    assert a.read32(ISR) & EOC and not a.read32(ISR) & JEOC     # the read of JDR1 cleared it


def test_the_analog_watchdog_counts_with_its_filter():
    m, a, _ = adc(cfgr=1 << 23 | 1 << 13)                       # continuous
    level = [500]
    a.provider = lambda *_: level[0]
    a.write32(TR1, 1000 << 16 | 2 << 12)                        # three in a row
    a.write32(IER, AWD1)
    start(a)
    step(m, 600)
    assert not a.read32(ISR) & AWD1
    level[0] = 1001
    step(m, 120)
    assert not a.read32(ISR) & AWD1
    step(m, 120)
    assert a.read32(ISR) & AWD1 and m.nvic.pending[16 + 18]


def test_an_injected_start_during_the_latency_loses_nothing():
    m, a, _ = adc()
    a.write32(JSQR, 5 << 9)
    start(a)
    step(m, 2)                                                  # the regular conversion has not begun
    start(a, 8)
    step(m, 2 + 2 * LAT + 4 + 120)
    assert a.read32(ISR) & (EOC | JEOC) == EOC | JEOC


@pytest.mark.parametrize("dma", [False, True])
def test_a_trigger_during_the_injected_group_starts_one_group(dma):
    m, a, got = adc(seq=(1, 2, 3, 4), cfgr=1 << 10 | 21 << 5 | 1 << 16 | 3 * dma)       # one at a time
    m.hrtim.active = True
    ch = Channel()
    if dma:
        a.dma_to_memory(ch)
    a.write32(JSQR, 5 << 9)
    start(a)
    for n in (1, 2):
        start(a, 8)
        step(m, 20)
        a.hrtim_trigger(1)
        step(m, 500)
        assert [c for c, _ in got if c != 5] == [1, 2][:n]


def test_the_regular_group_goes_on_when_the_injected_one_is_stopped():
    m, a, _ = adc(cfgr=1 << 10 | 21 << 5)
    m.hrtim.active = True
    a.write32(JSQR, 5 << 9)
    start(a)
    start(a, 8)
    step(m, 20)
    a.hrtim_trigger(1)
    a.write32(CR, a.regs[CR] | 0x20)                            # JADSTP
    step(m, 100)
    assert a.read32(ISR) & (EOC | JEOC) == EOC


def test_with_autdly_software_may_start_again_before_it_reads():
    m, a, got = adc(cfgr=1 << 14)
    for n in (1, 2):
        start(a)
        step(m, 100)
        assert not a.read32(CR) & 4 and len(got) == n
    m, a, got = adc(cfgr=1 << 14 | 1 << 10 | 21 << 5)           # a trigger has to wait
    m.hrtim.active = True
    start(a)
    for _ in range(2):
        a.hrtim_trigger(1)
        step(m, 100)
    assert len(got) == 1


def test_a_result_read_during_the_injected_group_lets_the_regular_one_go_on_after_it():
    m, a, got = adc(seq=(1, 2), cfgr=1 << 14)
    a.write32(JSQR, 3 << 9)
    a.write32(SMPR1, 7 << 9)                                    # IN3: 640.5 clocks
    start(a)
    step(m, 100)
    start(a, 8)
    step(m, 100)
    assert a.read32(DR) == 101
    step(m, 2000)
    assert [ch for ch, _ in got] == [1, 3]
    step(m, 800)
    assert [ch for ch, _ in got] == [1, 3, 2] and a.read32(DR) == 203
    assert got[2][1] - got[1][1] == pytest.approx(LAT + 4 * 653, abs=1)


def test_after_an_overrun_results_are_discarded_until_it_is_cleared():
    m, a, _ = adc()
    for _ in range(2):
        start(a)
        step(m, 100)
    assert a.read32(ISR) & OVR and a.read32(DR) == 101
    start(a)
    step(m, 100)
    assert a.read32(DR) == 101 and not a.read32(ISR) & EOC
    a.write32(ISR, OVR)
    start(a)
    step(m, 100)
    assert a.read32(DR) == 104


def test_hrtim_triggers_of_the_injected_group_depend_on_the_adc():
    for name, trg in (("ADC1", ""), ("ADC3", 1)):               # RM0440, tables 167 and 169
        _, a, _ = adc(name)
        a.write32(JSQR, 27 << 2 | 1 << 7)
        assert a._source(1) == trg
    a.write32(CFGR, 1 << 10 | 16 << 5)
    assert a._source(0) == "TIM20"


@pytest.mark.parametrize("res, ofr, want", [(3, 1 << 31, 0x3F << 1), (3, 0, 0x3F << 2), (0, 1 << 31, 0xFFF << 3),
                                            (1, 1 << 31, 0x3FF << 5), (3, 1 << 31 | 1 << 25, 0x3F << 2)])
def test_left_alignment_with_an_offset(res, ofr, want):         # RM0440, figures 117 and 118
    _, a, _ = adc(cfgr=1 << 15 | res << 3)
    a.write32(0x60, ofr | 1 << 26)
    assert a._data(0, 1, 0xFFF)[0] == want


def test_a_sequence_that_waits_for_another_adcs_does_not_lose_a_trigger():
    m, a, got = adc(seq=(1, 2), cfgr=1 << 10 | 21 << 5 | 3)
    b = m.bus.get("ADC2")
    b.write32(CFGR, 1 << 10 | 21 << 5)
    b.write32(SMPR1, 5)                                         # IN0: 92.5 clocks
    b.write32(CR, 1 << 28 | 1)
    m.hrtim.active = True
    ch = Channel()
    a.dma_to_memory(ch)
    start(a)
    start(b)
    b.hrtim_trigger(1)
    a.hrtim_trigger(1)                                          # over after 128 cycles, delivered with b's after 428
    assert a._conv[0].when == b._conv[0].when
    step(m, 200)
    a.hrtim_trigger(1)
    assert len(ch.got) == 2 and len(got) == 4


def test_an_injected_group_does_not_start_while_the_adc_is_off():
    m = g4()
    a = m.bus.get(ADC)
    a.write32(CR, 1 << 28 | 8)
    assert not a.read32(CR) & 8 and "CR.ADEN" in " ".join(texts(m))


class Channel:
    """A DMA channel as the ADC sees it."""

    idx = 0

    def __init__(self, circular=True):
        self.total = 1000 if circular else 8
        self.ndtx, self.circular, self.got = 8, circular, []
        self.dma = self
        self.irqs = {"C1": 11}

    def _irq_for(self, idx):
        return "C1"

    def active(self):
        return True

    def cfg(self):
        return 0x20 * self.circular

    def push_many(self, vals):
        self.got += vals
        self.ndtx = max(0, self.ndtx - len(vals)) if not self.circular else self.total


def test_a_fast_continuous_sequence_reaches_the_dma_in_portions():
    m, a, got = adc(seq=(1, 2), cfgr=1 << 13 | 3)
    ch = Channel()
    a.dma_to_memory(ch)
    start(a)
    step(m, 1_700_000)                                          # 10 ms, 120 cycles each
    assert len(ch.got) == pytest.approx(2 * 1_700_000 / 120, rel=0.11) and len(got) < 50


def test_a_one_shot_dma_transfer_stops_the_adc():
    m, a, _ = adc(seq=(1, 2, 3, 4), cfgr=1 << 13 | 1)
    ch = Channel(circular=False)
    a.dma_to_memory(ch)
    start(a)
    step(m, 5000)
    assert len(ch.got) == 8 and a.read32(DR) == ch.got[-1] and not a.read32(ISR) & OVR
    assert a.read32(CR) & 4                                     # in continuous mode only ADSTP clears it (21.4.15)
    a.write32(CR, a.regs[CR] | 0x10)
    start(a)                                                    # without a new transfer there is nothing to get
    step(m, 5000)
    assert len(ch.got) == 8 and not a.read32(ISR) & OVR and a.read32(DR) == ch.got[-1]
    a.write32(CR, a.regs[CR] | 0x10)
    a.dma_to_memory(ch)
    ch.ndtx = 8
    start(a)
    step(m, 5000)
    assert len(ch.got) == 16


def test_the_f0s_adc_takes_its_time_with_hsi14():
    m = chip("f0", strict=False)
    a = m.bus.get("ADC1")
    a.values[0] = 77
    a.write32(0x28, 1)
    a.write32(SMPR1, 7)
    a.write32(CR, 1)
    a.write32(CR, 5)
    us = (239.5 + 12.5) / 14
    m.advance((us - 0.1) * 1e-6)
    assert not a.read32(ISR) & EOC
    m.advance(0.5e-6)
    assert a.read32(ISR) & EOC and a.read32(DR) == 77


# -- I2C
class Slave(n32.I2cDevice):
    def __init__(self, ack=True, fail_at=None, data=b""):
        self.ack, self.fail_at, self.got, self.data, self.ended = ack, fail_at, [], list(data), 0

    def start(self, reading):
        return self.ack

    def write(self, b):
        self.got.append(b)
        return len(self.got) != self.fail_at

    def read(self):
        return self.data.pop(0)

    def stop(self):
        self.ended += 1


TXIS, RXNE, NACKF, STOPF, TC, TCR, BUSY = 2, 4, 0x10, 0x20, 0x40, 0x80, 1 << 15
WRITE = 1 << 13 | 0xA0


def i2c(monkeypatch, slave, cr1=1):
    """I2C2 at 170 MHz with PRESC 9, SCLL 49, SCLH 29: 824 cycles per bit."""
    m = g4()
    d = m.bus.get("I2C2")
    monkeypatch.setattr(m, "running", True)
    monkeypatch.setattr(d, "_wait_polled", lambda off: None)
    d.devices[0x50] = slave
    d.write32(0x10, 9 << 28 | 29 << 8 | 49)
    d.write32(0x00, cr1)
    return m, d


BIT, HIGH = 804, 302


def test_an_i2c_write_takes_nine_bits_a_byte(monkeypatch):
    s = Slave()
    m, d = i2c(monkeypatch, s, cr1=1 | 2 | 0x20)                # TXIE, STOPIE
    d.write32(0x04, WRITE | 2 << 16 | 1 << 25)
    assert d.read32(0x18) & BUSY and d.read32(0x04) & 1 << 13
    step(m, HIGH + 9 * BIT - 1)
    assert not d.read32(0x18) & TXIS
    step(m, 2)
    assert d.read32(0x18) & TXIS and not d.read32(0x04) & 1 << 13 and m.nvic.pending[16 + 33]
    step(m, 5000)                                               # SCL is held low meanwhile
    for b in (0x11, 0x22):
        d.write32(0x28, b)
        assert not d.read32(0x18) & TXIS and b not in s.got
        step(m, 9 * BIT + 1)
        assert s.got[-1] == b
    assert d.read32(0x18) & (TXIS | STOPF | BUSY) == BUSY
    step(m, BIT)
    assert d.read32(0x18) & (STOPF | BUSY) == STOPF and s.ended == 1


@pytest.mark.parametrize("slave, got", [(None, None), (Slave(ack=False), []), (Slave(fail_at=1), [7])])
def test_what_is_not_acknowledged_ends_with_nackf_and_a_stop(monkeypatch, slave, got):
    m, d = i2c(monkeypatch, slave or Slave())
    if slave is None:
        del d.devices[0x50]
    d.write32(0x04, WRITE | 2 << 16)                            # software end: the stop comes all the same
    step(m, HIGH + 9 * BIT + 1)
    if got:
        d.write32(0x28, 7)
        step(m, 9 * BIT + 1)
    assert d.read32(0x18) & (TXIS | NACKF | STOPF) == NACKF
    step(m, BIT)
    assert d.read32(0x18) & (TXIS | NACKF | STOPF | BUSY) == NACKF | STOPF
    assert slave is None or slave.got == got


def test_an_i2c_read_waits_while_the_data_register_is_full(monkeypatch):
    m, d = i2c(monkeypatch, Slave(data=b"abc"))
    d.write32(0x04, WRITE | 1 << 10 | 3 << 16)
    step(m, HIGH + 17 * BIT + 2)
    assert d.read32(0x18) & RXNE                                # before the acknowledge
    step(m, 40 * BIT)
    assert d.read32(0x18) & (RXNE | TC) == RXNE and d.read32(0x24) == ord("a")
    assert d.read32(0x24) == ord("b")
    step(m, 9 * BIT + 2)
    assert d.read32(0x24) == ord("c")
    step(m, BIT)
    assert d.read32(0x18) & (RXNE | TC | STOPF) == TC
    d.write32(0x04, 1 << 14)
    step(m, BIT + 1)
    assert d.read32(0x18) & (TC | STOPF) == STOPF and not d.read32(0x04) & 1 << 14


def test_an_i2c_stop_comes_after_the_byte_that_waits_for_the_data_register(monkeypatch):
    s = Slave(data=b"abc")
    m, d = i2c(monkeypatch, s)
    d.write32(0x04, WRITE | 1 << 10 | 3 << 16)
    step(m, 40 * BIT)                                           # "a" is unread, SCL held low with "b"
    d.write32(0x04, 1 << 14)
    step(m, 5 * BIT)
    assert d.read32(0x18) & (STOPF | BUSY) == BUSY
    assert d.read32(0x24) == ord("a")
    step(m, 2 * BIT + 2)                                        # its acknowledge and the stop
    assert d.read32(0x18) & (RXNE | STOPF | BUSY) == RXNE | STOPF and d.read32(0x24) == ord("b")
    step(m, 20 * BIT)
    assert not d.read32(0x18) & RXNE and s.data == [ord("c")] and s.ended == 1


def test_i2c_events_count_from_the_access_and_a_stop_clears_tc(monkeypatch):
    m, d = i2c(monkeypatch, Slave())
    monkeypatch.setattr(m, "now", lambda: m.clock.cycles + 5000)        # in the middle of a slice
    d.write32(0x04, WRITE)
    assert d._ev.when - m.clock.cycles == pytest.approx(5000 + HIGH + 9 * BIT, abs=1)
    step(m, 5000 + HIGH + 9 * BIT + 1)
    assert d.read32(0x18) & TC
    d.write32(0x04, 1 << 14)
    assert d.read32(0x18) & (TC | STOPF) == 0


def test_i2c_reload_goes_on_with_the_next_count(monkeypatch):
    s = Slave()
    m, d = i2c(monkeypatch, s)
    d.write32(0x04, WRITE | 1 << 16 | 1 << 24)
    step(m, HIGH + 9 * BIT + 1)
    d.write32(0x28, 1)
    step(m, 9 * BIT + 1)
    assert d.read32(0x18) & (TCR | TXIS) == TCR
    d.write32(0x04, 0xA0 | 1 << 16 | 1 << 25)
    assert d.read32(0x18) & (TCR | TXIS) == TXIS
    d.write32(0x28, 2)
    step(m, 10 * BIT + 2)
    assert d.read32(0x18) & STOPF and s.got == [1, 2]


def test_i2c_gives_up_when_it_is_switched_off(monkeypatch):
    s = Slave()
    m, d = i2c(monkeypatch, s)
    d.write32(0x04, WRITE | 1 << 16)
    step(m, 12 * BIT)
    d.write32(0x00, 0)
    step(m, 12 * BIT)
    assert d.read32(0x18) == 1 and s.ended == 1


# -- serial ports
def levels(data, bits=8):
    return [x for b in data for x in [0, 0] + [b >> n // 2 & 1 for n in range(2 * bits)] + [1, 1]]


@pytest.mark.parametrize("ratio", [0.965, 1.0, 1.035])
def test_a_uart_receives_what_is_not_too_far_off(ratio):
    data = bytes(range(0, 256, 7))
    assert n32.receive(levels(data), ratio, 8) == list(data)


def test_what_a_uart_makes_of_other_rates_and_formats():
    fe = n32.FE << 9
    assert n32.receive(levels(b"\0"), 0.5, 8)[0] & 0x1FF == 0 and n32.receive(levels(b"\0"), 0.5, 8)[0] & fe
    assert n32.receive(levels(b"aa"), 2.0, 8) != list(b"aa")
    nine = n32.receive(levels(b"ab"), 1.0, 9)                   # the stop bit is the ninth, the next start the stop
    assert nine[0] == ord("a") | 0x100 | fe
    parity = [v >> 9 & n32.PE for v in n32.receive(levels(b"\1\3"), 1.0, 8, 0)]     # 7 bits and even parity
    assert parity == [1, 0]
    odd = levels(b"a")
    odd[2 * 3 + 1] ^= 1                                         # a spike at the samples of a bit
    assert n32.receive(odd, 1.0, 8)[0] & n32.NE << 9


def port(soc="g4", name="USART1", cr1=0x2D, line=115200, cr3=0):
    m = g4() if soc == "g4" else chip("f0")
    if soc != "g4":
        clocks(m, 0x14, 0x18, 0x1C)
    u = m.bus.get(name)
    u.line_baud = line
    u.write32(0x0C, m.clock.hz // 115200)
    u.write32(0x08, cr3)
    u.write32(0x00, cr1)
    return m, u


def test_a_framing_error_comes_with_its_byte():
    m, u = port(cr3=1)
    u.inject_break()
    step(m, u.byte_cycles() + 1)
    assert u.read32(0x1C) & 0x2F == 0x22 and u.read32(0x24) == 0
    u.write32(0x20, 2)                                          # FECF
    assert not u.read32(0x1C) & 2


def test_bytes_at_another_rate_arrive_with_errors_not_at_all_or_wrong():
    m, u = port(line=57600)
    u.inject(b"U")
    got = []
    for _ in range(4):
        step(m, u.byte_cycles() + 1)
        if u.read32(0x1C) & 0x20:
            got.append((u.read32(0x1C) & 7, u.read32(0x24)))
    assert got and (0, ord("U")) not in got and "57600" in texts(m)[0]


def test_a_parity_bit_that_the_other_end_does_not_send():
    m, u = port(cr1=0x2D | 1 << 10 | 1 << 8)                    # 7 bits and even parity
    u.inject(b"\3\1")
    step(m, u.byte_cycles() + 1)
    assert not u.read32(0x1C) & 1 and u.read32(0x24) == 3
    step(m, u.byte_cycles() + 1)
    assert u.read32(0x1C) & 1 and "parity" in texts(m)[0]


@pytest.mark.parametrize("cfg, level", [(0, 1), (2, 4), (5, 8)])
def test_the_receive_fifo_keeps_nine_bytes(cfg, level):
    m, u = port(cr1=0xD | 1 << 29, cr3=cfg << 25 | 1 << 28)     # RXFTIE alone
    flags = []
    u.inject(bytes(range(10)))
    for n in range(9):
        step(m, u.byte_cycles() + 1)
        flags.append(u.read32(0x1C))
    assert [bool(f & 1 << 26) for f in flags] == [n + 1 >= level for n in range(9)]
    assert [bool(f & 1 << 24) for f in flags] == [False] * 8 + [True] and not flags[-1] & 8
    step(m, u.byte_cycles())
    assert u.read32(0x1C) & 8 and "lost" in texts(m, True)[0]
    assert [u.read32(0x24) for _ in range(9)] == list(range(9)) and not u.read32(0x1C) & 0x20


class Sink:
    """A receive DMA channel."""

    def __init__(self, n):
        self.ndtx, self.got = n, []

    def active(self):
        return self.ndtx > 0

    def push(self, b):
        self.got.append(b)
        self.ndtx -= 1


def test_the_dma_takes_what_waits_in_the_fifo_first():
    m, u = port(cr1=0xD | 1 << 29)
    u.inject(b"abcd")
    step(m, 3 * u.byte_cycles() + 3)
    u.write32(0x08, 1 << 6)                                     # DMAR
    u.dma_to_memory(Sink(2))
    assert bytes(u.dma_rx.got) == b"ab" and u.read32(0x1C) & 0x20
    u.dma_to_memory(Sink(9))
    step(m, 2 * u.byte_cycles())
    assert bytes(u.dma_rx.got) == b"cd" and not u.read32(0x1C) & 0x20


def test_switched_off_a_usart_drops_what_it_received():
    m, u = port(cr1=0xD | 1 << 29)
    u.inject(b"ab")
    step(m, 3 * u.byte_cycles() + 2)
    u.write32(0x00, 0xC | 1 << 29)
    assert not u.read32(0x1C) & 0x3F
    u.write32(0x00, 0xD | 1 << 29)
    u.inject(b"c")
    step(m, 2 * u.byte_cycles())
    assert u.read32(0x24) == ord("c") and not u.read32(0x1C) & 0x20


def test_errors_in_the_fifo_show_with_their_byte():
    m, u = port(cr1=0xD | 1 << 29)
    u.inject(b"a")
    u.inject_break()
    step(m, 2 * u.byte_cycles() + 2)
    assert not u.read32(0x1C) & 2 and u.read32(0x24) == ord("a")
    assert u.read32(0x1C) & 2
    u.write32(0x18, 1 << 3)                                     # RXFRQ
    assert not u.read32(0x1C) & 0x20


def test_a_break_request_ends_by_itself():
    m, u = port()
    u.write32(0x18, 2)
    assert u.read32(0x1C) >> 18 & 1
    step(m, 2 * u.byte_cycles())
    assert not u.read32(0x1C) >> 18 & 1


def test_a_reset_drops_the_break_request():
    m, u = port()
    n = u.byte_cycles()
    u.write32(0x18, 2)
    step(m, n // 2)
    u.reset()
    u.write32(0x0C, m.clock.hz // 115200)
    u.write32(0x00, 0x2D)
    u.write32(0x18, 2)
    step(m, n * 3 // 4)                                         # the first one would be over
    assert u.read32(0x1C) >> 18 & 1
    step(m, n // 2)
    assert not u.read32(0x1C) >> 18 & 1


# -- watchdogs
@pytest.mark.parametrize("soc, prescaler, hclk_div", [("g4", 7 << 11, 128), ("g4", 2 << 11, 4), ("f0", 3 << 7, 8)])
def test_the_window_watchdog(soc, prescaler, hclk_div):
    m = chip(soc, strict=False)
    w = m.bus.get("WWDG")
    w.write32(0x04, prescaler | 0x200 | 0x7F)
    w.write32(0x00, 0xC0 | 2)
    tick = 4096 * hclk_div
    step(m, 2 * tick - 1)
    assert not w.read32(0x08) and not m.nvic.pending[16]
    step(m, 2)
    assert w.read32(0x08) == 1 and m.nvic.pending[16] and m._reset_req is None
    step(m, tick)
    assert m._reset_req == "WWDG"


def test_the_window_watchdog_is_not_fed_early():
    m = chip(strict=False)
    w = m.bus.get("WWDG")
    w.write32(0x04, 0x50)
    w.write32(0x00, 0xFF)
    step(m, 4096 * 10)
    w.write32(0x00, 0xFF)
    assert m._reset_req == "WWDG"


@pytest.mark.parametrize("soc", ["g4", "f0"])
@pytest.mark.parametrize("ms, reset", [(40, True), (60, False)])
def test_the_independent_watchdogs_window(soc, ms, reset):
    m = chip(soc, strict=False)
    w = m.bus.get("IWDG")
    m.lsi_hz = 32_000
    w.write32(0x00, 0xCCCC)
    w.write32(0x00, 0x5555)
    w.write32(0x08, 799)                                        # /4: 100 ms
    w.write32(0x10, 400)                                        # from 50 ms on; loads the counter
    assert w.read32(0x0C) == 6
    m.advance(ms / 1000)
    assert w.read32(0x0C) == 0
    w.write32(0x00, 0xAAAA)
    assert (m._reset_req == "IWDG") is reset


def test_the_window_register_is_protected():
    m = g4()
    m.bus.write(0x40003010, 100)
    assert m.bus.read(0x40003010) == 0xFFF and "0x5555" in texts(m)[0]
