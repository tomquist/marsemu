"""GPIO, EXTI, RCC, PWR, RTC, backup domain, watchdogs, CRC and SRAM alias of the
N32G45x as its manual describes them (most of it only checked in strict mode)."""
import datetime
import struct

import pytest
from unicorn import arm_const

from marsemu.core.machine import Machine
from marsemu.core.strict import APB1EN, APB2EN, enable
from marsemu.periph import n32g45x, stm32

BASE = 0x08000000
SPIN = b"\xfe\xe7"
CTRL, CFG, CLKINT, BDCTRL, CTRLSTS = 0x00, 0x04, 0x08, 0x20, 0x24
#: what the shipped images set: HSE 8 MHz x 18, APB1 / 4, APB2 / 2
PLL144 = 0x08052500


def chip(strict=True, code=SPIN, handler=SPIN, clocks=True):
    m = Machine(flash_size=0x20000, sram_size=144 * 1024)
    n32g45x.build(m, flash_kb=512)
    image = bytearray(b"\xff" * 0x400)
    struct.pack_into("<2I", image, 0, 0x20010000, BASE + 0x201)
    struct.pack_into("<62I", image, 8, *[BASE + 0x301] * 62)
    image[0x200:0x200 + len(code)] = code
    image[0x300:0x300 + len(handler)] = handler
    m.load_flash(bytes(image))
    if strict:
        enable(m)
    m.reset()
    if clocks:
        m.bus.get("RCC").regs.update({CTRL: 0x03030083, CFG: PLL144 | 0xA})
        m.bus.get("PWR").regs[0] = 0x100
    return m


def texts(m, notes=False):
    return [v["text"] for v in m.violations() if notes or not v["note"]]


# -- GPIO
@pytest.mark.parametrize("build", ["n32", "g4"])
def test_set_wins_over_clear_in_one_write(build):
    if build == "n32":
        g, bsrr, odr = chip(False).bus.get("GPIOC"), 0x10, 0x0C
    else:
        m = Machine()
        stm32.build_g4(m, uid=bytes(12))
        g, bsrr, odr = m.bus.get("GPIOC"), 0x18, 0x14
    g.regs[odr] = 0xF00F
    g.write32(bsrr, 0x00FF0055)
    assert g.regs[odr] == 0xF055


def test_ports_start_analog_but_for_the_debug_pins():
    m = chip(False)
    a, b, c, f = (m.bus.get("GPIO" + p) for p in "ABCF")
    assert (a.regs[4], a.regs[0x0C], b.regs[0], b.regs[0x0C]) == (0x88800000, 0xA000, 0x00080800, 0x10)
    assert [g.read32(0x08) for g in (a, b, c)] == [0xA000, 0x10, 0]
    assert (c.regs[0x20], f.regs[0x24]) == (0xFFFF, 0xF03F)
    c.inputs[3] = 1
    assert c.read32(0x08) == 0                              # analog: whatever the level
    c.write32(0x00, 4 << 12)
    assert c.read32(0x08) == 8


def test_an_edge_needs_a_change_of_the_level():
    m = chip(False)
    c, exti = m.bus.get("GPIOC"), m.bus.get("EXTI")
    m.bus.get("AFIO").regs[0x08] = 2 << 8
    c.write32(0x00, 4 << 8)
    c.set_input(2, 0)
    exti.regs.update({0x00: 4, 0x08: 4})
    seen = []
    for level in (1, 1, 0, 1):
        c.set_input(2, level)
        seen.append(exti.regs.get(0x14, 0))
        exti.write32(0x14, 4)
    assert seen == [4, 0, 0, 4]


def test_locked_pins_keep_their_configuration():
    m = chip()
    c = m.bus.get("GPIOC")
    c.write32(0x00, 0x44444444)
    for wrong in ((0x10005, 0x4, 0x10005), (0x10005, 0x5, 0x5)):
        for v in wrong:
            c.write32(0x18, v)
        c.read32(0x18)
        c.write32(0x00, 0x11111111)
        assert c.regs[0x00] == 0x11111111
    for v in (0x10005, 0x5, 0x10005):
        c.write32(0x18, v)
    assert c.read32(0x18) == 5 and c.read32(0x18) == 0x10005 and texts(m) == []
    c.write32(0x00, 0)
    c.write32(0x18, 0x10)
    assert c.regs[0x00] == 0x00000101 and c.read32(0x18) == 0x10005 and "locked" in texts(m)[0]
    c.reset()
    c.write32(0x00, 0x22222222)
    assert c.regs[0x00] == 0x22222222


@pytest.mark.parametrize("remaps, kept", [((), {"PA13", "PA15", "PB3", "PB4"}), ((1 << 24,), {"PA13", "PA15", "PB3"}),
                                          ((2 << 24, 7 << 24 | 0x30), {"PA13"}), ((4 << 24,), set())])
def test_outputs_on_pins_of_the_debug_port(remaps, kept):
    m = chip()
    m.bus.get("GPIOA").write32(0x04, 0x18114444)            # PA15, PA13 and PA12 are outputs
    m.bus.get("GPIOB").write32(0x00, 0x44411444)
    for v in remaps:
        m.bus.get("AFIO").write32(0x04, v)
    m.advance(0.2)
    assert {t.split()[0] for t in texts(m)} == kept


# -- EXTI
def test_a_request_that_is_not_cleared_comes_again():
    m = chip(False)
    exti = m.bus.get("EXTI")
    m.nvic.enabled[16 + 6] = True
    exti.write32(0x10, 1)                                   # SWIE: masked still
    assert not m.nvic.pending[16 + 6]
    exti.write32(0x00, 1)                                   # comes when it is unmasked
    assert m.nvic.pending[16 + 6]
    m.nvic.active.append(16 + 6)
    m.nvic.pending[16 + 6] = False
    level, = m.level_sources[16 + 6]
    assert level()
    exti.write32(0x14, 1)
    assert not level() and exti.regs[0x10] == 0             # SWIE goes with it


def test_the_handler_runs_again_and_again():
    # movs r0,#1 ; ldr r1,=EXTI ; str r0,[r1,#0] ; str r0,[r1,#0x10] ; cpsie i ; b .    handler: adds r5,#1 ; bx lr
    code = struct.pack("<6HI", 0x2001, 0x4902, 0x6008, 0x6108, 0xB662, 0xE7FE, 0x40010400)
    m = chip(False, code=code, handler=struct.pack("<2H", 0x3501, 0x4770))
    m.nvic.enabled[16 + 6] = True
    m.run(seconds=0.0005)
    assert m.reg("r5") > 10


def test_swie_triggers_only_bits_that_were_0():
    exti = chip(False).bus.get("EXTI")
    exti.write32(0x10, 1)
    exti.regs[0x14] = 0
    exti.write32(0x10, 1 | 1 << 20)
    assert exti.regs[0x14] == 1 << 20


# -- RCC
def set_up(rcc, cfg=PLL144, pll=1 << 24, hse=1 << 16):
    rcc.write32(CTRL, 0x83 | hse)
    rcc.m.advance(0.01)
    rcc.write32(CFG, cfg)
    rcc.write32(CTRL, 0x83 | hse | pll)
    rcc.m.advance(0.01)
    rcc.write32(CFG, cfg | 2)
    rcc.m.advance(0.01)


def test_the_usual_clock_set_up_is_right():
    m = chip(clocks=False)
    rcc = m.bus.get("RCC")
    assert rcc.regs[CFG] == 0x20000000
    set_up(rcc)
    m.advance(1)
    assert rcc.regs[CFG] & 0xC == 8 and rcc.clocks() == (144e6, 144e6, 36e6, 72e6) and texts(m, True) == []


@pytest.mark.parametrize("kw, text", [
    (dict(pll=0), "which is off"),
    (dict(hse=0), "its source, the HSE, is off"),
    (dict(cfg=0x08092500), "HCLK is 152 MHz, above"),
    (dict(cfg=0x00252500), "HCLK is 88 MHz, but"),
    (dict(cfg=0x08052400), "PCLK1 is 72 MHz, above"),
    (dict(cfg=0x08050500), "PCLK2 is 144 MHz, above"),
    (dict(cfg=0x080525A0), "HCLK is 18 MHz, but"),
    (dict(cfg=0x00052500), "the PLL makes 24 MHz"),
    (dict(cfg=0x083C2500), "HCLK is 128 MHz, but"),        # HSI / 2 x 32
])
def test_a_wrong_clock_tree_is_listed(kw, text):
    m = chip(clocks=False)
    set_up(m.bus.get("RCC"), **kw)
    m.advance(1)
    assert any(text in t for t in texts(m)), texts(m)


def test_a_firmware_that_stays_on_the_hsi_is_listed():
    m = chip(clocks=False)
    m.advance(1)
    assert len(texts(m)) == 1 and "HCLK is 8 MHz, but marsemu runs at 144 MHz" in texts(m)[0]


def test_a_switch_waits_for_its_source():
    m = chip(clocks=False)
    rcc = m.bus.get("RCC")
    rcc.write32(CTRL, 0x10083)
    rcc.write32(CFG, 1)
    assert not rcc.regs[CTRL] & 1 << 17 and rcc.regs[CFG] & 0xC == 0
    assert texts(m) == [] and "before it is ready" in texts(m, True)[0]
    m.advance(0.01)
    assert rcc.regs[CTRL] & 1 << 17 and rcc.regs[CFG] & 0xC == 4


def test_clock_settings_in_use_cannot_be_changed():
    m = chip()
    rcc = m.bus.get("RCC")
    rcc.write32(CTRL, 0x83)
    assert rcc.regs[CTRL] == 0x03030083
    rcc.write32(CFG, 0x0809250A)
    assert rcc.regs[CFG] == PLL144 | 0xA and len(texts(m)) == 3
    rcc.write32(CFG, PLL144)                                # on the HSI again
    rcc.write32(CTRL, 0x83)
    assert rcc.regs[CTRL] == 0x83 and len(texts(m)) == 3


def test_the_pll_needs_its_source_all_the_time():
    m = chip()
    rcc = m.bus.get("RCC")
    rcc.write32(CFG, PLL144)                                # on the HSI again
    rcc.write32(CTRL, 0x01000083)                           # the HSE goes first, then the PLL
    assert not rcc.regs[CTRL] & 1 << 25 and texts(m) == []
    rcc.write32(CFG, PLL144 | 2)
    assert rcc.regs[CFG] & 0xC == 0
    # HSI and PLL turned on in one write, while running from the HSE
    m = chip(clocks=False)
    rcc = m.bus.get("RCC")
    rcc.regs.update({CTRL: 0x30080, CFG: 5})
    rcc.write32(CTRL, 0x01010081)
    m.advance(0.01)
    assert rcc.regs[CTRL] & 1 << 25 and texts(m) == []


def test_the_time_to_settle_starts_anew():
    m = chip()
    rcc = m.bus.get("RCC")
    for cfg, ms in (PLL144, 200), (PLL144 | 2, 1), (PLL144, 100), (PLL144 | 2, 1):
        rcc.write32(CFG, cfg)
        m.advance(ms / 1000)
    assert texts(m) == []
    rcc.write32(CFG, PLL144)
    m.advance(0.3)
    assert "HCLK is 8 MHz" in texts(m)[0]


def test_ready_interrupt():
    m = chip(False, clocks=False)
    rcc = m.bus.get("RCC")
    rcc.write32(CLKINT, 1 << 11)
    rcc.write32(CTRL, 0x10083)
    assert rcc.regs[CLKINT] == 1 << 11 | 8 and m.nvic.pending[16 + 5]
    rcc.write32(CLKINT, 1 << 19)
    assert rcc.regs[CLKINT] == 0


def test_tim1_can_run_from_sysclk():
    m = chip(False)
    m.bus.get("RCC").write32(CFG, 6 << 11 | 6 << 8)         # both APBs / 8
    tim1, tim2 = m.bus.get("TIM1"), m.bus.get("TIM2")
    assert (tim1.core_cycles_per_tick(), tim2.core_cycles_per_tick()) == (4, 4)
    m.bus.get("RCC").write32(0x2C, 1 << 29)
    assert (tim1.core_cycles_per_tick(), tim2.core_cycles_per_tick()) == (1, 4)


def test_a_block_stays_in_reset_until_the_bit_is_cleared():
    # ldr r0,=TIM2 ; movs r1,#5 ; str r1,[r0,#0x2c] ; b .
    m = chip(code=struct.pack("<4HI", 0x4801, 0x2105, 0x62C1, 0xE7FE, 0x40000000))
    rcc = m.bus.get("RCC")
    rcc.write32(APB1EN, 1)
    rcc.write32(0x10, 1)
    m.run(seconds=0.0001)
    assert m.bus.get("TIM2").regs.get(0x2C) != 5 and "reset bit is still set" in texts(m)[0]
    rcc.write32(0x10, 0)
    assert m.bus.route(0x40000000)[0] is m.bus.get("TIM2")


# -- backup domain and RTC
def test_the_backup_domain_needs_dbkp():
    m = chip()
    m.bus.get("PWR").regs[0] = 0
    rcc, bkp, rtc = (m.bus.get(n) for n in ("RCC", "BKP", "RTC"))
    rcc.write32(BDCTRL, 0x8101)
    bkp.write32(0x04, 0xA5A5)
    rtc.write32(0x24, 0xCA)
    assert rcc.regs[BDCTRL] == 0 and not bkp.regs.get(0x04) and len(texts(m)) == 3
    m.bus.get("PWR").write32(0, 0x100)
    rcc.write32(BDCTRL, 0x8101)
    bkp.write32(0x04, 0x1234A5A5)
    assert rcc.regs[BDCTRL] == 0x8103 and bkp.regs[0x04] == 0xA5A5 and len(texts(m)) == 3
    rcc.write32(BDCTRL, 0x8001)                 # cleared and set again to the same: nothing happens
    assert rcc.regs[BDCTRL] == 0x8103 and m.violations()[3]["note"]
    rcc.write32(BDCTRL, 0x8101)
    assert len(texts(m)) == 3
    rcc.write32(BDCTRL, 0x8201)
    assert rcc.regs[BDCTRL] == 0x8103 and "without a reset of the backup domain" in texts(m)[3]


def rtc_on(m, source=2, divs=0x136):
    """As the Venus controls do it."""
    m.bus.get("RCC").write32(BDCTRL, 0x8000 | source << 8 | (source == 1))
    rtc = m.bus.get("RTC")
    rtc.write32(0x24, 0xCA)
    rtc.write32(0x24, 0x53)
    rtc.write32(0x0C, 0x80)
    rtc.write32(0x10, 0x7F0000 | divs)
    rtc.write32(0x04, 0x268101)
    rtc.write32(0x00, 0x120000)
    rtc.write32(0x0C, 0x77)
    return rtc


def test_the_rtc_needs_its_keys_and_init_mode():
    m = chip()
    rtc = m.bus.get("RTC")
    m.bus.get("RCC").write32(BDCTRL, 0x8101)
    rtc.write32(0x10, 0x10001)
    rtc.write32(0x24, 0x53)
    rtc.write32(0x0C, 0x80)
    assert rtc.regs[0x10] == 0x7F00FF and not rtc.regs[0x0C] & 0x40 and len(texts(m)) == 2
    rtc.write32(0x24, 0xCA)
    rtc.write32(0x24, 0x53)
    rtc.write32(0x10, 0x10001)
    assert rtc.regs[0x10] == 0x7F00FF and "outside init mode" in texts(m)[2]
    m = chip()
    rtc_on(m)
    assert texts(m) == []


def test_the_rtc_stands_still_without_a_clock():
    m = chip()
    rtc = m.bus.get("RTC")
    assert not rtc.read32(0x0C) & 0x30                      # neither set nor synchronised
    m.advance(5)
    assert rtc.now() == datetime.datetime(2000, 1, 1)
    rtc = rtc_on(m, divs=0xFF, source=1)
    assert not rtc.read32(0x0C) & 0x20                      # RSYF takes two of its clocks
    m.advance(5)
    assert rtc.read32(0x0C) & 0x30 == 0x30 and rtc.read32(0x00) in (0x120004, 0x120005)


@pytest.mark.parametrize("strict", [False, True])
def test_the_prescaler_sets_the_speed_of_the_rtc(strict):
    m = chip(strict)
    rtc = rtc_on(m)                                         # LSI / 128 / 311
    assert rtc.rate == pytest.approx(1.0048, abs=1e-4) and 300 < rtc.read32(0x28) <= 310
    m.advance(100)
    assert rtc.read32(0x00) == 0x120140
    m.lsi_hz = 60_000
    m.bus.get("RCC").write32(CTRLSTS, 1)
    assert rtc.rate == pytest.approx(1.507, abs=1e-3)
    rtc.write32(0x14, 1)
    rtc.write32(0x08, 0x400)                                # wake-up every 2 * 16 clocks
    m.advance(0.0005)
    assert not rtc.regs[0x0C] & 0x400
    m.advance(0.0001)
    assert rtc.regs[0x0C] & 0x400


def test_the_rtc_runs_on_over_a_system_reset():
    m = chip()
    rtc = rtc_on(m)
    m.advance(10)
    m.request_reset("SYSRESETREQ")
    m.run(seconds=0.001)
    assert m.reset_count == 2 and rtc.rate > 1
    m.advance(10)
    assert rtc.read32(0x00) == 0x120020 and rtc.read32(0x0C) & 0x30 == 0x30


def test_a_wrong_prescaler_is_listed():
    m = chip()
    rtc = rtc_on(m, divs=0xFF)
    m.running = True
    rtc.read32(0x00)
    m.running = False
    m.advance(0.3)
    assert len(texts(m)) == 1 and "wrong prescaler" in texts(m)[0]


def test_the_calendar_may_be_read_before_it_is_set_up():
    for set_up_later in True, False:
        m = chip()
        rtc = m.bus.get("RTC")
        m.running = True
        rtc.read32(0x04)                                    # no clock yet
        m.running = False
        if set_up_later:
            rtc_on(m)
        m.advance(0.3)
        assert ("stands still" in "".join(texts(m))) is not set_up_later


@pytest.mark.parametrize("strict", [False, True])
def test_a_running_wake_up_timer_is_not_restarted(strict):
    m = chip(strict)
    rtc = rtc_on(m, source=1, divs=0xFF)
    rtc.write32(0x14, 1)
    rtc.write32(0x08, 0x404)                                # every 2 s
    m.advance(1.5)
    rtc.write32(0x08, 0x504)                                # alarm A on
    rtc.write32(0x14, 4)                                    # counts from the next wake-up
    m.advance(0.6)
    assert rtc.regs[0x0C] & 0x400
    rtc.write32(0x0C, 0x20)
    m.advance(4.3)
    assert not rtc.regs[0x0C] & 0x400
    m.advance(0.7)
    assert rtc.regs[0x0C] & 0x400 and texts(m) == []
    rtc.write32(0x08, 0x503)
    assert (rtc.regs[0x08] & 7, len(texts(m))) == ((4, 1) if strict else (3, 0))


@pytest.mark.parametrize("exti_on", [False, True])
@pytest.mark.parametrize("ctrl, line, irq", [(0x1100, 17, 41), (0x4404, 20, 3)])
def test_rtc_interrupts_come_through_the_exti(exti_on, ctrl, line, irq):
    m = chip()
    rtc, exti = rtc_on(m), m.bus.get("EXTI")
    if exti_on:
        exti.regs.update({0x00: 1 << line, 0x08: 1 << line})
    rtc.write32(0x14, 0)
    rtc.write32(0x1C, 0x80808080)                           # every second
    rtc.write32(0x08, ctrl)
    m.advance(1.1)
    assert m.nvic.pending[16 + irq] is exti_on and (texts(m) == []) is exti_on
    if exti_on:
        rtc.write32(0x0C, 0)
        assert any(s() for s in m.level_sources[16 + irq])  # PEND is still set
        exti.write32(0x14, 1 << line)
        assert not any(s() for s in m.level_sources[16 + irq])


# -- watchdogs
def feed(w, *writes):
    for off, v in writes:
        w.write32(off, v)


KEY, PREDIV, RELV, STS = 0x00, 0x04, 0x08, 0x0C


def expires(m, limit=30.0):
    """Seconds until the reset."""
    t0 = m.clock.seconds
    while m._reset_req is None and m.clock.seconds - t0 < limit:
        nd = m.clock.next_deadline()
        if nd is None:
            return None
        m.advance(max(1, nd - m.clock.cycles) / m.clock.hz)
    return round(m.clock.seconds - t0, 3) if m._reset_req else None


def test_the_watchdog_settings_need_their_key():
    m = chip()
    w = m.bus.get("IWDG")
    feed(w, (PREDIV, 6), (KEY, 0x5555), (KEY, 0xAAAA), (RELV, 100))
    assert w.regs.get(PREDIV, 0) == 0 and w.regs[RELV] == 0xFFF and len(texts(m)) == 2
    feed(w, (KEY, 0x5555), (PREDIV, 6), (RELV, 100))
    assert (w.regs[PREDIV], w.regs[RELV], w.read32(STS)) == (6, 100, 3) and len(texts(m)) == 2
    feed(w, (RELV, 200))                                    # the first one is still being taken over
    assert w.regs[RELV] == 100 and "taken over" in texts(m)[2]
    feed(w, (RELV, 100))                                    # that changes nothing
    assert m.violations()[2]["count"] == 1
    m.advance(0.001)
    assert w.read32(STS) == 0


def test_the_first_period_counts_from_the_top():
    for start, seconds in ((0xCCCC,), 26.214), ((0xAAAA, 0xCCCC), 0.013), ((0xCCCC, 0xAAAA), 0.013):
        m = chip(False)
        feed(m.bus.get("IWDG"), (KEY, 0x5555), (PREDIV, 6), (RELV, 1), *((KEY, k) for k in start))
        assert expires(m) == seconds


def test_a_new_reload_value_counts_from_the_next_feed():
    m = chip(False)
    w = m.bus.get("IWDG")
    feed(w, (KEY, 0x5555), (RELV, 99), (KEY, 0xAAAA), (KEY, 0xCCCC), (KEY, 0x5555), (RELV, 0xFFF))      # 10 ms
    assert expires(m) == 0.01
    m = chip(False)
    w = m.bus.get("IWDG")
    feed(w, (KEY, 0xCCCC), (KEY, 0xAAAA), (KEY, 0x5555), (RELV, 99), (KEY, 0xAAAA))
    assert expires(m) == 0.01
    m = chip(False)
    w = m.bus.get("IWDG")
    feed(w, (KEY, 0xCCCC))
    m.advance(0.2048)
    feed(w, (KEY, 0x5555), (PREDIV, 1))                     # the rest at half the rate
    assert expires(m) == 0.41


@pytest.mark.parametrize("hz, seconds", [(30_000, 0.546), (40_000, 0.41), (60_000, 0.273)])
def test_the_frequency_of_the_lsi_is_an_option(b2500_image, hz, seconds):
    from marsemu.emulator import Emulator
    m = Emulator(b2500_image, profile="b2500-v3", lsi_hz=hz).machine
    m.bus.get("IWDG").write32(KEY, 0xCCCC)
    m.run(seconds=1, until=lambda: m.last_reset is not None)
    assert m.last_reset == "IWDG" and m.clock.seconds == pytest.approx(seconds, abs=0.001)


def test_the_watchdogs_reset_can_be_off():
    m = chip()
    m.bus.get("PWR").write32(0x08, 0x2E4)
    m.bus.get("IWDG").write32(KEY, 0xCCCC)
    m.advance(1)
    assert m._reset_req is None and any("IWDGRSTEN" in t for t in texts(m, True))


def test_the_window_watchdog():
    m = chip(False)
    m.bus.get("RCC").regs[CFG] = PLL144 | 0xA               # PCLK1 36 MHz
    w = m.bus.get("WWDG")
    m.advance(0.01)
    assert w.read32(0) == 0x7F - 87                         # counts while it is off, 113.8 us each
    w.write32(0x04, 0x3FF)
    w.write32(0x00, 0xFF)
    w.write32(0x00, 0x7F)                                   # stays on
    assert expires(m) == 0.058                              # 64 * 910 us (manual, table 17-1)
    assert w.regs[0x08] == 1 and m.nvic.pending[16]
    w.write32(0x08, 0)
    assert w.regs[0x08] == 0


def test_the_window_watchdog_refuses_an_early_feed():
    for wait, reset in (0.001, True), (0.006, False):
        m = chip(False)
        m.bus.get("RCC").regs[CFG] = PLL144 | 0xA
        w = m.bus.get("WWDG")
        w.write32(0x04, 0x50)
        w.write32(0x00, 0xFF)
        m.advance(wait)
        w.write32(0x00, 0xFF)
        assert (m._reset_req == "WWDG") is reset
    w.write32(0x00, 0xBF)                                   # T6 = 0
    assert m._reset_req == "WWDG"


# -- CRC
def test_crc16():
    m = chip(False)
    crc = m.bus.get("CRC")
    for ctrl, start, want in ((0, 0, 0xFEE8), (2, 0xFFFF, 0x4B37)):    # CRC-16/UMTS, Modbus
        crc.write32(0x0C, ctrl | 4)                         # CLR
        assert crc.read32(0x14) == 0 and crc.read32(0x0C) == ctrl
        crc.write32(0x14, start)
        crc.write32(0x18, 0)
        for b in b"123456789":
            crc.write(0x10, 1, b)
        assert crc.read32(0x14) == want and crc.read32(0x18) == 0x31


# -- memory, core and low power
def test_the_sram_is_there_a_second_time():
    m = chip(code=struct.pack("<4HI", 0x4801, 0x6801, 0x4708, 0xBF00, 0x10000100))      # runs what the alias points to
    m.w32(0x20000100, 0x10000105)
    m.w32(0x20000104, 0xE7FE2507)                           # movs r5,#7 ; b .
    m.run(seconds=0.0001)
    assert m.reg("r5") == 7 and m.fault is None and texts(m) == []
    assert m.is_ram(0x1001FFFC, 4) and not m.is_ram(0x10020000, 4)


def test_chip_identification():
    m = chip()
    assert m.bus.read(0xE0042000) == 0x80284500 and m.bus.read(0xE000E01C) == 18000


def test_systick_keeps_its_count():
    m = chip(False)
    w, r = m.bus.write, m.bus.read
    w(0xE000E014, 999)
    w(0xE000E010, 5)
    assert r(0xE000E018) == 0                               # it loads at its first tick
    m.clock.advance(401)
    w(0xE000E010, 7)                                        # only the interrupt is turned on
    assert r(0xE000E018) == 599
    w(0xE000E014, 4999)                                     # from the next period on
    assert r(0xE000E018) == 599
    w(0xE000E010, 0)
    m.advance(0.001)
    assert r(0xE000E018) == 599
    w(0xE000E010, 7)
    m.advance(598 / m.clock.hz + 1e-12)
    assert r(0xE000E018) == 1 and not m.nvic.pending[15]
    m.advance(1 / m.clock.hz + 1e-12)
    assert r(0xE000E018) == 0 and m.nvic.pending[15]        # it interrupts at 0, not at the reload
    m.advance(1 / m.clock.hz + 1e-12)
    assert r(0xE000E018) == 4999
    w(0xE000E018, 0)
    assert r(0xE000E018) == 0
    m.clock.advance(10)
    assert r(0xE000E018) == 4990
    m.nvic.pending[15] = False
    m.advance(4990 / m.clock.hz + 1e-12)
    assert m.nvic.pending[15]
    m.nvic.pending[15] = False
    m.advance(4999 / m.clock.hz + 1e-12)
    assert not m.nvic.pending[15]
    m.advance(1 / m.clock.hz + 1e-12)
    assert m.nvic.pending[15]                               # the period is LOAD + 1


def test_systick_takes_the_load_value_of_the_reload():
    m = chip(False)
    w, r = m.bus.write, m.bus.read
    w(0xE000E014, 4)
    w(0xE000E010, 3)                                        # HCLK / 8
    m.clock.advance(3)
    w(0xE000E014, 9)                                        # before its first tick
    assert r(0xE000E018) == 0
    m.advance(5 / m.clock.hz + 1e-12)
    assert r(0xE000E018) == 9
    m.advance(71 / m.clock.hz + 1e-12)
    assert r(0xE000E018) == 1 and not m.nvic.pending[15]
    m.advance(1 / m.clock.hz + 1e-12)
    assert r(0xE000E018) == 0 and m.nvic.pending[15]
    m.nvic.pending[15] = False
    w(0xE000E014, 5)                                        # between 0 and the reload
    m.advance(8 / m.clock.hz + 1e-12)
    assert r(0xE000E018) == 5
    m.advance(40 / m.clock.hz + 1e-12)
    assert r(0xE000E018) == 0 and m.nvic.pending[15]
    m.nvic.pending[15] = False
    m.clock.advance(48)                                     # at 0 again, but the event has not run yet
    w(0xE000E014, 3)
    m.clock.run_due()
    assert m.nvic.pending[15]
    w(0xE000E014, 0)                                        # stops there
    m.nvic.pending[15] = False
    m.advance(0.001)
    assert r(0xE000E018) == 0 and not m.nvic.pending[15]
    w(0xE000E014, 7)
    m.advance(8 / m.clock.hz + 1e-12)
    assert r(0xE000E018) == 7


def test_a_delay_that_reads_systick_right_after_its_start():
    # r0 = 0xE000E010 ; r1 = 0xFFFFFF ; LOAD = r1 ; VAL = 0 ; CTRL = 5 ; r3 = 100000 ; r5 = VAL ;
    # loop: r6 = VAL ; r7 = r5 - r6 ; cmp r7, r3 ; bcc loop ; r4 = 1 ; b .
    prog = (0xF24E, 0x0010, 0xF2CE, 0x0000, 0xF04F, 0x31FF, 0x0A09, 0x6041, 0x2200, 0x6082, 0x2305, 0x6003, 0xF248,
            0x63A0, 0xF2C0, 0x0301, 0x2400, 0x6885, 0x6886, 0x1BAF, 0x429F, 0xD3FB, 0x2401, 0xE7FE)
    m = chip(False, code=struct.pack(f"<{len(prog)}H", *prog))
    while m.reg("r4") != 1 or m.reg("r3") != 100000:
        m.run(cycles=500)
        assert m.clock.cycles < 110_000
    assert m.clock.cycles >= 100_000


@pytest.mark.parametrize("ctrl, first, then, due", [(3, 20000, 99, 800), (7, 0, 99, 100)])
def test_a_shorter_systick_period_starts_in_time(ctrl, first, then, due):
    # LOAD = r1 ; CTRL = r2 ; nop ; LOAD = r3 ; b .       (r0 = 0xE000E010)
    m, irq = chip(False, code=struct.pack("<5H", 0x6041, 0x6002, 0xBF00, 0x6043, 0xE7FE), handler=b"\x70\x47"), []
    pend = m.nvic.set_pending
    m.nvic.set_pending = lambda e: (irq.append(m.clock.cycles), pend(e))
    for name, v in (("r0", 0xE000E010), ("r1", first), ("r2", ctrl), ("r3", then)):
        m.uc.reg_write(getattr(arm_const, "UC_ARM_REG_" + name.upper()), v)
    m.run(cycles=5 * due)
    assert due <= irq[0] <= due + 20 and all(0 <= t - irq[0] - k * due <= 2 for k, t in enumerate(irq))


@pytest.mark.parametrize("load", [50, 99, 1000])
def test_the_systick_period_does_not_drift(load):
    m, irq = chip(False, handler=b"\x70\x47"), []
    m.nvic.set_pending = lambda e: irq.append(m.clock.cycles)
    m.bus.write(0xE000E014, load)
    m.bus.write(0xE000E010, 7)
    m.run(cycles=101 * (load + 1))
    assert abs(irq[100 - 1] - 100 * (load + 1)) <= 2


def test_the_cycle_counter_runs_inside_a_slice_and_can_be_set():
    # r1 = CYCCNT ; 4 x nop ; r2 = CYCCNT ; CYCCNT = r3 ; r4 = CYCCNT ; b .
    m = chip(False, code=struct.pack("<9H", 0x6841, 0xBF00, 0xBF00, 0xBF00, 0xBF00, 0x6842, 0x6043, 0x6844, 0xE7FE))
    m.uc.reg_write(arm_const.UC_ARM_REG_R0, 0xE0001000)
    m.uc.reg_write(arm_const.UC_ARM_REG_R3, 1000)
    m.run(cycles=100)
    assert 5 <= m.reg("r2") - m.reg("r1") <= 15 and 1000 < m.reg("r4") <= 1010


def test_the_bus_fault_address_can_be_written():
    m = chip(False)
    m.bus.write(0xE000ED38, 0x20000100)
    assert m.bus.read(0xE000ED38) == 0x20000100
    m.bus.write(0xE000ED38, 0x42, 1)
    m.bus.write(0xE000ED3A, 0x2001, 2)
    assert m.bus.read(0xE000ED38) == 0x20010142


def test_standby_is_listed():
    m = chip(code=struct.pack("<2H", 0xBF30, 0xE7FD))
    m.bus.get("PWR").regs[0] |= 2
    m.nvic.scr = 4
    m.run(seconds=0.0001)
    assert len(texts(m)) == 1 and "SLEEPDEEP" in texts(m)[0]


def stopped(ctrl=0, ctrl2=1, before=lambda m: None, **kw):
    """Stopped with the pin PC2 (EXTI2) to wake it."""
    m = chip(code=b"\x30\xbf" + SPIN, **kw)                     # wfi
    m.nvic.scr = 4
    m.bus.get("PWR").regs.update({0x00: 0x100 | ctrl, 0x08: 0x2E4 | ctrl2})
    m.bus.get("EXTI").regs.update({0x00: 4, 0x08: 4})
    m.bus.get("AFIO").regs[0x08] = 2 << 8
    m.nvic.enabled[16 + 8] = m.nvic.enabled[15] = m.nvic.enabled[16 + 28] = True
    m.write(0x20001000, b"kept")
    m.write(0x20020000, b"kept")
    m.bus.get("TIM2").regs[0x2C] = 1234
    before(m)
    m.run(seconds=0.001)
    return m


@pytest.mark.parametrize("ctrl2", [0, 1])
def test_in_stop_only_the_exti_wakes(ctrl2):
    m = stopped(ctrl2=ctrl2)
    m.nvic.set_pending(16 + 28)                             # a timer's: its clock stands still
    m.nvic.set_pending(15)
    m.run(seconds=0.001)
    assert m._sleeping
    m.bus.get("EXTI").trigger(2)
    m.run(seconds=0.001)
    rcc = m.bus.get("RCC")
    assert m.nvic.irq_count[16 + 8] == 1 and m.nvic.irq_count[16 + 28] == 0 and texts(m) == []
    assert rcc.regs[CFG] & 0xF == 0 and rcc.regs[CTRL] & 0x03030003 == 3
    assert (m.read(0x20001000, 4) == b"kept", m.bus.get("TIM2").regs.get(0x2C) == 1234) == (not ctrl2, not ctrl2)
    assert m.read(0x20020000, 4) == b"kept"
    m.nvic.set_pending(16 + 28)
    assert m.nvic.pending[16 + 28]


def test_the_independent_watchdog_ends_a_stop_if_it_may():
    for may in (False, True):
        m = stopped()
        m.bus.get("PWR").regs[0x08] |= may << 10
        m.bus.get("IWDG").write32(0x00, 0xCCCC)
        assert (expires(m, 1.0) is not None) is may


def test_the_window_watchdog_stands_still_in_stop():
    m = stopped(ctrl2=0, before=lambda m: m.bus.get("WWDG").write32(0x00, 0xFF))
    w = m.bus.get("WWDG")
    left = w.regs[0] & 0x7F
    m.run(seconds=0.1)                                      # it would be over after 3.6 ms at 72 MHz
    assert left > 0x50 and w.regs[0] == 0x80 | left
    m.bus.get("EXTI").trigger(2)
    assert w.ev is not None and w.read32(0) & 0x7F == left

def test_power_register_reset_values():
    pwr = chip(False, clocks=False).bus.get("PWR")
    assert (pwr.regs[0x08], pwr.regs[0x0C]) == (0x6E4, 0x5B70)


# -- rules that need one write only
@pytest.mark.parametrize("name, off, value, left, text", [
    ("RCC", CTRL, 0x03070083, 0x03030083, "HSE bypass"),
    ("RCC", CFG, PLL144 | 3, PLL144 | 0xB, "SCLKSW set to 3"),
    ("RTC", 0x1C, 5, 0, "while the alarm is on"),
    ("RTC", 0x00, 0x120001, 0x120000, "outside init mode"),
])
def test_strict_mode_refuses(name, off, value, left, text):
    m = chip()
    if name == "RTC":
        rtc_on(m).write32(0x08, 0x100)
    p = m.bus.get(name)
    p.write32(off, value)
    assert p.regs.get(off, 0) == left and len(texts(m)) == 1 and text in texts(m)[0]


def test_init_mode_needs_a_clock():
    m = chip()
    feed(m.bus.get("RTC"), (0x24, 0xCA), (0x24, 0x53), (0x0C, 0x80))
    assert "without a clock" in texts(m)[0]


def test_another_polarity_clears_the_request():
    exti = chip(False).bus.get("EXTI")
    feed(exti, (0x10, 3), (0x08, 1))
    assert exti.regs[0x14] == 2


def test_the_window_watchdogs_interrupt_stays_on_and_it_ends_a_lock_up():
    m = chip(False)
    w = m.bus.get("WWDG")
    feed(w, (0x04, 0x27F), (0x04, 0x7F))
    assert w.regs[0x04] == 0x27F and not m._watchdog_running()
    w.write32(0x00, 0xFF)
    assert m._watchdog_running()


def test_the_running_watchdog_keeps_the_lsi_on():
    m = chip()
    rcc = m.bus.get("RCC")
    rcc.write32(CTRLSTS, 0)
    assert not rcc.regs[CTRLSTS] & 3
    rcc.write32(CTRLSTS, 1)
    m.advance(0.01)
    m.bus.get("IWDG").write32(KEY, 0xCCCC)
    rcc.write32(CTRLSTS, 0)
    assert rcc.regs[CTRLSTS] & 3 == 3


def test_bits_that_clear_flags_read_as_0():
    pwr = chip(False).bus.get("PWR")
    pwr.write32(0, 0x10C)
    assert pwr.regs[0] == 0x100
