"""Pin multiplexing (marsemu.core.pins): a signal needs a pin that is set up for it."""
import os
import struct
from types import SimpleNamespace

import pytest

from marsemu import wiring
from marsemu.core import pins
from marsemu.core.machine import Machine
from marsemu.core.strict import AHBEN, APB1EN, APB2EN, enable
from marsemu.periph import n32g45x, stm32

SPIN = b"\xfe\xe7"
AF, FLOAT, PULL, OUT, OD, ANALOG = 0xB, 0x4, 0x8, 0x3, 0x7, 0x0             # N32: CNF and MODE of a pin


def machine(soc="n32", strict=True):
    m = Machine(hz={"n32": 128, "g4": 170, "f0": 48}[soc] * 1_000_000, flash_size=128 * 1024)
    if soc == "n32":
        n32g45x.build(m, uid=bytes(12), flash_kb=128)
    else:
        (stm32.build_g4 if soc == "g4" else stm32.build_f0)(m, uid=bytes(12), flash_kb=128)
    image = bytearray(b"\xff" * 0x400)
    struct.pack_into("<16I", image, 0, 0x20003000, 0x08000201, *[0x08000201] * 14)
    image[0x200:0x202] = SPIN
    m.load_flash(bytes(image))
    if strict:
        enable(m)
    pins.attach(m)
    m.reset()
    rcc = m.bus.get("RCC")
    for reg in {"n32": (AHBEN, APB2EN, APB1EN), "g4": (0x48, 0x4C, 0x58, 0x5C, 0x60), "f0": (0x14, 0x18, 0x1C)}[soc]:
        rcc.write32(reg, 0xFFFFFFFF)
    if soc == "g4":
        rcc.write32(0x88, 0x01000000)                                       # FDCAN's kernel clock: HSE
    return m


def put(m, pin, value):
    """A pin's mode: N32 the nibble of PL/PH_CFG, else the alternate function, or "in", "out", "analog"."""
    g, n = m.bus.get("GPIO" + pin[1]), int(pin[2:])

    def field(off, bits, k, v):
        g.write32(off, g.regs.get(off, 0) & ~((1 << bits) - 1 << bits * k) | v << bits * k)
    if g.IDR == 0x08:
        field(0x04 if n > 7 else 0x00, 4, n & 7, value)
    elif isinstance(value, int):
        field(0x24 if n > 7 else 0x20, 4, n & 7, value)
        field(0x00, 2, n, 2)
    else:
        field(0x00, 2, n, {"in": 0, "out": 1, "analog": 3}[value])


def problems(m):
    return [v["text"] for v in m.violations() if v["kind"] == "pins" and not v["note"]]


def notes(m):
    return [v["text"] for v in m.violations() if v["kind"] == "pins" and v["note"]]


class Uart:
    """USART1 of any of the chips, switched on, and what comes out of it."""

    def __init__(self, soc="n32", strict=True, name="USART1"):
        self.m = m = machine(soc, strict)
        self.u = u = m.bus.get(name)
        u.write32(u.O_BRR, 1000)
        u.write32(u.O_CR1, u.CR1_UE | 8 | u.CR1_RE)
        self.sent = bytearray()
        u.tx_listeners.append(self.sent.extend)

    def send(self, b):
        self.u.write32(self.u.O_TDR, b)
        self.m.run(seconds=0.002)

    def receive(self, data):
        before = self.u.rx_total
        self.u.inject(data)
        self.m.run(seconds=0.002)
        return self.u.rx_total - before


# ------------------------------------------------------------------ N32G45x
def test_bytes_leave_only_through_a_configured_pin():
    b = Uart()
    b.send(0x41)
    assert not b.sent and len(problems(b.m)) == 1
    assert "USART1_TX" in problems(b.m)[0] and "PA9" in problems(b.m)[0] and "GPIOA.PH_CFG" in problems(b.m)[0]
    put(b.m, "PA9", OUT)                                                    # a general output is not enough
    b.send(0x42)
    assert not b.sent
    put(b.m, "PA9", AF)
    b.send(0x43)
    assert b.sent == b"C"


def test_lenient_mode_only_logs(caplog):
    caplog.set_level("INFO", "emu.pins")
    b = Uart(strict=False)
    b.send(0x41)
    assert b.sent == b"A" and b.m.violations() == [] and "USART1_TX" in caplog.text


@pytest.mark.parametrize("mode,enters,listed", [(ANALOG, False, 1), (FLOAT, True, 0), (PULL, True, 0), (OUT, False, 1),
                                                (AF, True, 2), (OD, True, 2)])
def test_what_an_input_signal_needs(mode, enters, listed):
    """Table 7-2: the input stage is off only in analog mode; a push-pull output drives the line itself."""
    b = Uart()
    put(b.m, "PA10", mode)
    assert bool(b.receive(b"x")) == enters
    b.m.run(seconds=0.2)
    assert len(problems(b.m)) == (listed == 1) and len(notes(b.m)) == (listed == 2)


def test_an_input_set_up_soon_after_is_a_note():
    b = Uart()
    assert not b.receive(b"x")
    put(b.m, "PA10", FLOAT)
    assert b.receive(b"x")
    b.m.run(seconds=0.2)
    assert problems(b.m) == [] and len(notes(b.m)) == 1


def test_a_remap_moves_the_signals():
    b = Uart()
    afio = b.m.bus.get("AFIO")
    put(b.m, "PB6", AF)
    b.send(1)
    assert not b.sent
    afio.write32(0x04, 1 << 2)
    b.send(2)
    assert b.sent == b"\x02"
    put(b.m, "PA9", AF)
    afio.write32(0x04, 0)                                                   # and back
    b.send(3)
    assert b.sent == b"\x02\x03"


#: some fields of AFIO_RMP_CFG (4) and RMP_CFG3 (0x20), with a signal's pin
@pytest.mark.parametrize("reg,value,signal,pin", [
    (4, 1, "SPI1_SCK", "PB3"), (0x20, 1 << 18, "SPI1_NSS", "PB2"), (4, 1 << 3, "USART2_TX", "PD5"),
    (0x20, 1 << 19, "USART2_TX", "PC8"), (4, 3 << 4, "USART3_TX", "PD8"), (0x20, 1 << 20, "UART4_RX", "PE7"),
    (0x20, 3 << 22, "UART5_TX", "PB8"), (0x20, 2 << 24, "UART6_TX", "PC0"), (0x20, 1 << 26, "UART7_TX", "PC2"),
    (0x20, 3 << 30, "TIM8_CH1", "PD14"), (4, 2 << 8, "TIM2_CH3", "PB10"), (4, 2 << 13, "CAN1_RX", "PB8"),
    (0x20, 1 << 1, "CAN2_TX", "PB6"), (0x20, 3 << 6, "I2C2_SCL", "PA4"), (0x20, 2 << 14, "SPI3_MISO", "PD11"),
    (0x20, 1 << 6, "I2C2_SDA", "PG3"), (4, 1 << 12, "TIM4_CH1", "PD12"), (4, 1 << 16, "TIM5_CH4", None),
    (4, 2 << 4, "USART3_TX", None)])
def test_the_remap_tables(reg, value, signal, pin):
    m = machine()
    m.bus.get("AFIO").write32(reg, value)
    assert m.pins.pin(signal)[0] == pin


def test_pins_of_the_debug_port_are_none_until_released():
    m = machine()
    afio, g, seen = m.bus.get("AFIO"), m.bus.get("GPIOB"), []
    g.drive_watchers.append((3, seen.append))
    put(m, "PB3", OUT)
    g.write32(0x10, 1 << 3)
    assert g.driven(3) is None and seen == []
    afio.write32(0x04, 2 << 24)
    assert g.driven(3) == 1 and seen == [1]
    put(m, "PB3", AF)
    afio.write32(0x04, 2 << 24 | 1)
    assert seen == [1, None] and m.pins.out("SPI1_SCK")
    afio.write32(0x04, 1)
    assert not m.pins.out("SPI1_SCK") and "debug port" in problems(m)[0]


class Echo:
    def __init__(self):
        self.got = []

    def xfer(self, b):
        self.got.append(b)
        return 0x5A


@pytest.mark.parametrize("missing,got,answer", [(None, [0x12], 0x5A), ("PA5", [], 0x5A), ("PA7", [0xFF], 0x5A),
                                                ("PA6", [0x12], 0)])
def test_spi_lines(missing, got, answer):
    m = machine()
    spi = m.bus.get("SPI1")
    spi.device = Echo()
    for pin, mode in (("PA5", AF), ("PA6", FLOAT), ("PA7", AF)):
        if pin != missing:
            put(m, pin, mode)
    spi.write32(0x00, 0x344)
    spi.write32(0x0C, 0x12)
    m.run(seconds=0.2)
    assert spi.device.got == got and len(problems(m)) == (missing in ("PA5", "PA7"))
    assert len(notes(m)) == (missing == "PA6")                              # a master that only sends needs no MISO
    assert spi.read32(0x0C) == (answer if missing != "PA5" else 0xFF)
    if missing:
        put(m, missing, FLOAT if missing == "PA6" else AF)
        spi.write32(0x0C, 0x34)
        assert spi.device.got[-1] == 0x34 and spi.read32(0x0C) == 0x5A


def test_i2c_needs_both_lines():
    m = machine()
    i2c = m.bus.get("I2C1")
    i2c.write32(i2c.CTRL2, 32)
    i2c.write32(i2c.CLKCTRL, 160)
    i2c.write32(i2c.CTRL1, i2c.EN)
    put(m, "PB6", 0xF)
    i2c.write32(i2c.CTRL1, i2c.EN | i2c.START)
    m.run(seconds=0.001)
    assert not i2c.regs.get(i2c.STS1, 0) & i2c.STARTBF and [t for t in problems(m) if "SDA" in t and "PB7" in t]
    put(m, "PB7", AF)                                                       # push-pull: works, but is not what it should be
    i2c.write32(i2c.CTRL1, i2c.EN | i2c.START)
    m.run(seconds=0.001)
    assert i2c.regs[i2c.STS1] & i2c.STARTBF and len(problems(m)) == 1 and "PB7 is push-pull" in notes(m)[0]


def test_a_can_frame_waits_for_its_pins():
    m = machine()
    can, sent = m.bus.get("CAN1"), []
    can.tx_listeners.append(lambda *f: sent.append(f))
    can.write32(0x00, 0)
    can.write32(0x184, 1)
    can.write32(0x188, 7)
    can.write32(0x180, 0x123 << 21 | 1)
    assert not can.inject(1, b"1") and sent == [] and not can.regs[0x08] >> 26 & 1
    put(m, "PA12", AF)
    put(m, "PA11", PULL)
    m.run(seconds=0.002)
    assert sent == [(0x123, b"\x07", False)] and can.regs[0x08] >> 26 & 1 and can.inject(1, b"1")


def test_a_can_frame_that_waits_can_be_given_up():
    """20.4.1: ABRQM ends the request of a mailbox that is pending."""
    m = machine()
    can, sent = m.bus.get("CAN1"), []
    can.tx_listeners.append(lambda *f: sent.append(f))
    can.write32(0x00, 0)
    can.write32(0x180, 0x123 << 21 | 1)
    can.write32(0x08, 1 << 7)
    assert can.regs[0x08] & 0xF == 1 and can.regs[0x08] >> 26 & 1 and not can.regs[0x180] & 1
    put(m, "PA12", AF)
    put(m, "PA11", PULL)
    m.run(seconds=0.2)
    assert sent == [] and problems(m) == []


def test_a_can_controller_that_is_off_asks_for_no_pin():
    m = machine()
    can = m.bus.get("CAN1")
    assert not can.inject(1, b"1")                                          # asleep since the reset
    m.run(seconds=0.2)
    assert problems(m) == notes(m) == []


def test_a_can_frame_whose_pins_come_in_time_is_no_violation():
    m = machine()
    can = m.bus.get("CAN1")
    can.write32(0x00, 0)
    can.write32(0x180, 1)
    m.run(seconds=0.01)
    put(m, "PA12", AF)
    put(m, "PA11", PULL)
    m.run(seconds=0.2)
    assert can.regs[0x08] >> 26 & 1 and problems(m) == []


@pytest.mark.parametrize("ctrl,mosi,pins_used", [(0x344 | 0x400, None, {"SPI1_SCK", "SPI1_MISO"}),
                                                 (0x344 | 0x8000, AF, {"SPI1_SCK", "SPI1_MOSI"}),
                                                 (0x344 | 0xC000, AF, {"SPI1_SCK", "SPI1_MOSI"})])
def test_spi_modes_that_need_fewer_pins(ctrl, mosi, pins_used):
    """Table 7-45: with one data line MISO is free; RONLY sends nothing."""
    m = machine()
    spi = m.bus.get("SPI1")
    spi.device = Echo()
    put(m, "PA5", AF)
    put(m, "PA7", mosi) if mosi else put(m, "PA6", FLOAT)
    spi.write32(0x00, ctrl)
    spi.write32(0x0C, 0x12)
    m.run(seconds=0.2)
    assert len(spi.device.got) == 1 and problems(m) == notes(m) == [] and set(m.pins.used) == pins_used


def test_qspi_io1_may_be_an_input():
    """Before table 7-36: in single-line mode QSPI_IO1 is MISO: an alternate output, or a floating or pull-up input."""
    m = machine()
    q = m.bus.get("QSPI")
    q.device = Echo()
    for pin in ("PA4", "PA5", "PA6"):
        put(m, pin, AF)
    assert q._xfer(1) == 0 and q.device.got == [1]                          # the flash hears it, the answer is lost
    put(m, "PA7", FLOAT)
    assert q._xfer(2) == 0x5A
    put(m, "PA5", ANALOG)
    q._xfer(3)
    assert q.device.got == [1, 2]


def test_a_reset_ends_the_wait_for_a_pin():
    b = Uart()
    g = b.m.bus.get("GPIOC")
    g.board(4, low=False)
    b.receive(b"x")
    g.write32(0x10, 1 << 4)                                                 # the level first, then the mode
    g.write32(0x14, 1 << 4)
    put(b.m, "PA10", FLOAT)
    put(b.m, "PC4", OUT)
    b.m.reset()                                                             # takes both pins back
    b.m.run(seconds=0.2)
    assert problems(b.m) == []


def test_what_comes_in_after_a_reset_waits_by_itself():
    b = Uart()
    b.receive(b"x")
    b.m.run(seconds=0.05)
    b.m.reset()
    b.m.bus.get("RCC").write32(APB2EN, 0xFFFFFFFF)
    b.u.write32(b.u.O_BRR, 1000)
    b.u.write32(b.u.O_CR1, b.u.CR1_UE | b.u.CR1_RE)
    assert not b.receive(b"y")
    b.m.run(seconds=0.09)                                                   # the first one's time is over
    assert problems(b.m) == []
    b.m.run(seconds=0.02)
    assert len(problems(b.m)) == 1 and "USART1_RX" in problems(b.m)[0]


def test_a_timer_gives_no_pwm_without_its_pin():
    m = machine()
    t = m.bus.get("TIM8")
    for off, v in ((0x2C, 99), (0x1C, 0x60), (0x3C, 50), (0x44, 0x8000), (0x20, 1 << 8), (0x00, 1)):
        t.write32(off, v)
    assert t.pwm_duty(3) == 0
    put(m, "PC8", AF)                                                       # set up after the start, as firmware may
    assert t.pwm_duty(3) == 0.5
    m.run(seconds=0.2)
    assert problems(m) == []
    put(m, "PC8", OUT)
    assert t.pwm_duty(3) == 0
    m.run(seconds=0.2)
    assert "TIM8_CH3" in problems(m)[0]


def test_adc_and_dac_pins():
    m = machine()
    adc = m.bus.get("ADC1")
    adc.values[1] = 1234
    assert adc._samples([1]) == [1234] and notes(m) == problems(m) == []
    put(m, "PA0", FLOAT)                                                    # converts all the same
    assert adc._samples([1]) == [1234] and "analog mode" in notes(m)[0]
    put(m, "PA0", OUT)
    assert adc._samples([1]) == [0] and "PA0 is an output" in problems(m)[0]
    m.bus.get("GPIOA").write32(0x10, 1)                                     # the level changes, the pin's mode does not
    assert adc._samples([1]) == [4095] and adc._samples([1, 2]) == [4095, adc.sample(2)]
    put(m, "PA4", FLOAT)
    m.bus.get("DAC").write32(0x00, 1)
    m.run(seconds=0.2)
    assert [t for t in notes(m) if "DAC_OUT1" in t]


def test_two_blocks_on_one_pin_are_a_note():
    m = machine()
    u = m.bus.get("USART3")
    u.write32(u.O_CR1, u.CR1_UE | 8)
    put(m, "PB10", 0xF)
    put(m, "PB11", 0xF)
    i2c = m.bus.get("I2C2")
    i2c.write32(i2c.CTRL1, 1)
    assert m.pins.bus("I2C2_SCL", "I2C2_SDA")
    assert problems(m) == [] and len(notes(m)) == 1 and "USART3_TX" in notes(m)[0]


def test_the_board_sees_outputs_only():
    m = machine()
    g, seen = m.bus.get("GPIOC"), []
    g.board(5)                                                              # an enable, and a chip select
    g.board(4, low=False)
    g.watchers.append(lambda pin, level: seen.append((pin, level)))
    assert (g.level_on(5), g.level_on(4)) == (0, 1)
    g.write32(0x10, 1 << 5)
    assert g.level_on(5) == 0 and seen == []
    put(m, "PC5", OUT)
    assert g.level_on(5) == 1 and seen == [(5, 1)]
    put(m, "PC4", OUT)
    assert seen == [(5, 1), (4, 0)]
    m.run(seconds=0.2)
    assert problems(m) == []
    put(m, "PC5", AF)
    assert g.level_on(5) == 0
    g.write32(0x14, 1 << 5)
    g.write32(0x10, 1 << 5)
    m.run(seconds=0.2)
    assert problems(m) == ["PC5 is set, but is no output (GPIOC): the board does not see it"]


def test_a_reset_lets_go_of_the_outputs():
    m = machine()
    g = m.bus.get("GPIOC")
    g.board(5)
    put(m, "PC5", OUT)
    g.write32(0x10, 1 << 5)
    assert g.level_on(5) == 1
    m.reset()
    assert g.level_on(5) == 0


def test_answers_are_kept_until_a_register_changes():
    b = Uart()
    put(b.m, "PA9", AF)
    p, calls = b.m.pins, []
    find, p.find = p.find, lambda *a: calls.append(a) or find(*a)
    for _ in range(5):
        b.send(1)
    assert len(calls) == 1
    put(b.m, "PC3", OUT)                                                    # another port
    b.m.bus.get("GPIOA").write32(0x10, 1)                                   # an output level
    b.send(1)
    assert len(calls) == 1
    put(b.m, "PA9", FLOAT)
    b.send(1)
    assert len(calls) == 2


def test_another_valid_pin_than_the_boards_is_a_note():
    b = Uart()
    b.m.pins.board = {"USART1_TX": "PA9"}
    put(b.m, "PB6", AF)
    b.m.bus.get("AFIO").write32(0x04, 1 << 2)
    b.send(1)
    assert b.sent and problems(b.m) == [] and "PB6" in notes(b.m)[0] and "PA9" in notes(b.m)[0]


def test_the_boards_wiring_is_possible():
    """Each pin of marsemu/wiring.py is one that the chip's tables have for the signal."""
    n32 = {f"{b}_{role}": {maps[v].get(role) for v in maps} for b, (_, maps) in pins.N32_REMAP.items()
           for role in {r for v in maps.values() for r in v}}
    n32.update({f"{a}_IN{c}": {p} for a, chans in pins.N32_ADC.items() for c, p in chans.items()})
    stm32 = []
    for part in ("stm32g4", "stm32f0"):
        at, adc = pins._stm32(part)
        stm32.append({s: {p for p, _ in where} for s, where in at.items()})
        stm32[-1].update({f"{a}_IN{c}": {p} for a, chans in adc.items() for c, p in chans.items()})
    g4, f0 = stm32
    c28 = {}
    for n, funcs in enumerate(pins.C2000_MUX):
        for s in funcs:
            c28.setdefault(s, set()).add(f"GPIO{n}")
    chips = {"venus": g4, "inverter": g4, "mini-inverter": g4, "mini-dcdc": g4, "ct00x": f0, "hmi": c28, "mppt": c28}
    for board, signals in wiring.BOARDS.items():
        for signal, pin in signals.items():
            assert pin in chips.get(board, n32)[signal], (board, signal, pin)


def test_the_wiring_names_profiles_and_is_in_the_docs():
    from marsemu.profiles import PROFILES
    assert set(wiring.BOARDS) - set(PROFILES) == {"bms", "inverter", "mini-inverter", "mini-dcdc"}
    b = Uart()
    wiring.wire(b.m, "ct00x")
    assert b.m.pins.board["USART2_RX"] == "PA3"
    with open(os.path.join(os.path.dirname(__file__), "..", "docs", "internals.md"), encoding="utf-8") as f:
        docs = f.read()
    assert wiring.markdown() in docs


# ------------------------------------------------------------------ STM32
@pytest.mark.parametrize("soc,pin,af,rx,rx_af", [("g4", "PA9", 7, "PA10", 7), ("f0", "PA9", 1, "PA10", 1)])
def test_stm32_needs_the_alternate_function(soc, pin, af, rx, rx_af):
    b = Uart(soc)
    b.send(1)
    put(b.m, pin, af + 1)
    b.send(2)
    assert not b.sent and len(problems(b.m)) == 1 and "AFRL/AFRH" in problems(b.m)[0]
    put(b.m, pin, af)
    b.send(3)
    assert b.sent == b"\x03"
    assert not b.receive(b"x")
    put(b.m, rx, rx_af)
    assert b.receive(b"x")


def test_two_pins_for_one_input_are_a_note():
    b = Uart("g4")
    put(b.m, "PA10", 7)
    put(b.m, "PB7", 7)
    assert b.receive(b"x") and problems(b.m) == [] and "PA10 and PB7" in notes(b.m)[0]


def test_reset_modes_of_the_ports():
    f0, g4 = machine("f0"), machine("g4")
    assert [f0.bus.get("GPIO" + p).regs[0] for p in "ABC"] == [0x28000000, 0, 0]
    assert [g4.bus.get("GPIO" + p).regs[0] for p in "ABC"] == [0xABFFFFFF, 0xFFFFFEBF, 0xFFFFFFFF]


def test_the_data_sheets_tables():
    g4, f0 = machine("g4").pins, machine("f0").pins
    assert ("PC12", 5) in g4.at["UART5_TX"] and ("PB12", 13) in g4.at["HRTIM1_CHC1"] and ("PB5", 9) in g4.at["FDCAN2_RX"]
    assert ("PA2", 1) in f0.at["USART2_TX"] and ("PC10", 0) in f0.at["USART4_TX"] and ("PB6", 1) in f0.at["I2C1_SCL"]
    assert g4.adc_pins["ADC1"][5] == "PB14" and g4.adc_pins["ADC5"][1] == "PA8" and f0.adc_pins["ADC1"][15] == "PC5"


def test_hrtim_outputs_need_their_pins():
    m = machine("g4")
    h = m.hrtim
    put(m, "PA8", 13)
    h.outputs = 3
    assert h.outputs == 1 and h.common.outputs == 3
    put(m, "PA9", 13)
    assert h.outputs == 3
    put(m, "PA9", "out")
    assert h.outputs == 1
    m.run(seconds=0.2)
    assert len(problems(m)) == 1 and "HRTIM1_CHA2" in problems(m)[0]
    h.outputs = 1


def test_a_fault_stops_an_output_that_is_on_no_pin_yet():
    m = machine("g4")
    h = m.hrtim
    h.units["A"].write32(0x64, 0x10)                                        # FAULT1
    h.units["A"].write32(0x68, 1)
    h.common.write32(h.common.OENR, 5)                                      # TA1, and TB1 without a fault
    h._fault_input(1, True)
    assert h.common.read32(h.common.OENR) == 4 and h.common.read32(h.common.ODSR) == 1
    put(m, "PA8", 13)
    assert h.outputs == 0


def test_a_capture_from_inside_needs_no_pin():
    m = machine("g4")
    t = m.bus.get("TIM20")
    t.write32(0x18, 1)
    t.write32(0x20, 1)
    t.capture(1)
    assert not t.regs.get(0x10, 0) & 2
    t.write32(0x5C, 3)                                                      # TISEL: COMP3
    t.capture(1)
    assert t.regs[0x10] & 2


def test_a_capture_from_the_other_channels_pin():
    """CCxS = 2: channel 2 measures the input of channel 1."""
    m = machine("g4")
    t = m.bus.get("TIM2")
    t.write32(0x18, 2 << 8)
    t.write32(0x20, 1 << 4)
    put(m, "PA1", 1)
    t.capture(2)
    assert not t.regs.get(0x10, 0) & 4
    put(m, "PA0", 1)
    t.capture(2)
    assert t.regs[0x10] & 4


@pytest.mark.parametrize("soc,af", [("g4", 7), ("f0", 1)])
def test_swapped_uart_pins(soc, af):
    b = Uart(soc)
    b.u.write32(b.u.O_CR1, 0)
    b.u.write32(0x04, 1 << 15)                                              # CR2.SWAP
    b.u.write32(b.u.O_CR1, b.u.CR1_UE | 8 | b.u.CR1_RE)
    put(b.m, "PA10", af)
    b.send(1)
    assert b.sent == b"\x01" and not b.receive(b"x")
    put(b.m, "PA9", af)
    assert b.receive(b"x") and "CR2.SWAP" in notes(b.m)[0]


def test_fdcan_requests_wait_and_can_be_given_up():
    """RM0440, 44.4.27 to 44.4.32."""
    m = machine("g4")
    can, sent = m.bus.get("FDCAN2"), []
    can.tx_listeners.append(lambda *f: sent.append(f))
    can.write32(0x18, 0)
    can.write32(0xCC, 1)
    can.write32(0xCC, 1)                                                    # again: ignored
    can.write32(0xCC, 2)
    assert can.read32(0xC8) == 3 and can.read32(0xC4) == 2 << 16 | 1 and can.regs.get(0xD4, 0) == 0
    can.write32(0xD0, 2)
    assert can.read32(0xC8) == 1 and can.read32(0xD8) == 2
    put(m, "PB5", 9)
    put(m, "PB6", 9)
    m.run(seconds=0.2)
    assert len(sent) == 1 and can.read32(0xC8) == 0 and can.read32(0xC4) == 3 and can.read32(0xD4) == 1
    assert problems(m) == []


def test_fdcan_and_i2c_of_the_g4():
    m = machine("g4")
    i2c = m.bus.get("I2C1")
    started = []
    i2c.devices[0x50] = SimpleNamespace(start=lambda rd: started.append(rd) or True, stop=lambda: None, write=lambda b: True,
                                        clocked=lambda hz: None)
    i2c.write32(0x10, 0x10909CEC)
    i2c.write32(0x00, 1)
    i2c.write32(0x04, 0x50 << 1 | 1 << 16 | 1 << 13)
    assert started == [] and problems(m)
    put(m, "PA15", 4)
    put(m, "PB9", 4)
    i2c.write32(0x04, 0x50 << 1 | 1 << 16 | 1 << 13)
    assert started == [False]
    can, sent = m.bus.get("FDCAN2"), []
    can.tx_listeners.append(lambda *f: sent.append(f))
    can.write32(0x18, 0)
    can.write32(0xCC, 1)
    assert sent == []
    put(m, "PB5", 9)
    put(m, "PB6", 9)
    m.run(seconds=0.002)
    assert len(sent) == 1


def test_a_comparator_on_an_output_is_listed():
    m = machine("g4")
    put(m, "PA1", "out")
    m.bus.get("COMP").write32(0x00, 1)
    m.run(seconds=0.2)
    assert "COMP1_INP" in problems(m)[0]
    put(m, "PB13", 13)                                                      # an output of the HRTIM, as on the Venus C/E
    m.bus.get("COMP").write32(0x10, 1)
    m.run(seconds=0.2)
    assert len(problems(m)) == 1 and "PB13 belongs to another block" in notes(m)[0]


def test_the_comparators_last_input_is_checked():
    m = machine("g4")
    put(m, "PB1", "out")
    m.bus.get("COMP").write32(0x00, 1)
    m.bus.get("COMP").write32(0x00, 1 | 1 << 8)                             # PA1, then PB1
    m.run(seconds=0.2)
    assert len(problems(m)) == 1 and "PB1" in problems(m)[0]


# ------------------------------------------------------------------ C2000
GPAMUX1, GPAMUX2, GPADIR, GPASET = 0x6, 0x8, 0xA, 0x2


def c2000(strict=True, native=False):
    from marsemu.c28x import f2803x
    from marsemu.c28x.cpu import accelerate
    from marsemu.c28x.f2803x_native import accelerate_peripherals
    from marsemu.c28x.machine import C28xMachine
    from marsemu.c28x.strict import enable as enable28
    m = C28xMachine()
    f2803x.build(m)
    if native and not (accelerate(m.cpu) and accelerate_peripherals(m)):
        pytest.skip("the native C28x core is not built")
    if strict:
        enable28(m)
    pins.attach(m)
    m.reset()
    for p in m.peripherals.values():
        if getattr(p, "stopped", False):
            p.stop_clock(False)
    return m


def mux(m, n, k):
    c = m.get("GPIOCTRL")
    off, sh = (GPAMUX1, GPAMUX2, 0x16)[n >> 4], 2 * (n & 15)
    v = c._get32(off) & ~(3 << sh) | k << sh
    c.write(off, v & 0xFFFF)
    c.write(off + 1, v >> 16)


def later(m, seconds):
    m.clock.cycles += int(m.clock.hz * seconds)
    m.clock.run_due()


def test_c2000_serial_lines():
    m = c2000()
    u, sent = m.get("SCIA"), bytearray()
    u.tx_listeners.append(sent.extend)
    u.regs[0x1] = 0x23
    u.tx_fifo.append(0x41)
    u._tx_byte()
    assert not sent and "GPIO12 (GPAMUX1 = 2), GPIO29 (GPAMUX2 = 1)" in problems(m)[0]
    mux(m, 29, 1)
    u.tx_fifo.append(0x42)
    u._tx_byte()
    assert sent == b"B"
    u.rx_q.append(1)
    u._rx_byte()
    assert not u.rx_fifo
    mux(m, 28, 1)
    u.rx_q.append(2)
    u._rx_byte()
    assert list(u.rx_fifo) == [2]
    mux(m, 7, 2)                                                            # a second pin: connected to none
    u.rx_q.append(3)
    u._rx_byte()
    later(m, 0.2)
    assert list(u.rx_fifo) == [2] and "GPIO7 and GPIO28" in problems(m)[1] and "reads 1" in problems(m)[1]


@pytest.mark.parametrize("strict", [True, False])
def test_c2000_i2c_lines_come_in_too(strict):
    m = c2000(strict)
    mux(m, 28, 2)
    mux(m, 29, 2)
    assert m.pins.bus("SCLA", "SDAA")
    mux(m, 32, 1)                                                           # a second pin: the input is on none
    assert m.pins.bus("SCLA", "SDAA") is not strict
    later(m, 0.2)
    assert [("GPIO28 and GPIO32" in t) for t in problems(m)] == [True] * strict


def test_ecan_needs_its_mux_and_the_io_control_registers():
    m = c2000()
    c, sent = m.get("ECANA"), []
    c.tx_listeners.append(lambda *a: sent.append(a))
    c.regs[0x14] = 0                                                        # no configuration mode
    c.write(0x00, 1)                                                        # CANME
    c.write(0x04, 1)                                                        # CANTRS
    later(m, 0.01)
    assert not sent
    mux(m, 30, 1)
    mux(m, 31, 1)
    later(m, 0.01)
    assert not sent
    m.cpu.eallow = 1
    c.write(0x2A, 8)                                                        # CANTIOC.TXFUNC
    later(m, 0.01)
    assert not sent
    c.write(0x2C, 8)                                                        # CANRIOC.RXFUNC
    later(m, 0.01)
    assert len(sent) == 1
    c.write(0x14, 0x20)                                                     # CANMC.SRES takes them back
    assert not m.pins.out("CANTXA") and "TXFUNC" in problems(m)[-1]


@pytest.mark.parametrize("native", [False, True])
def test_epwm_duties_follow_the_mux(native):
    m = c2000(native=native)
    e = m.epwm[2]
    for off, v in ((0x00, 8), (0x05, 99), (0x07, 0x50), (0x09, 50), (0x0B, 0x12)):      # up, high at zero, low at CMPA
        e.write(off, v)
    assert e.block_duty("A") > 0.4 and e.duty("A") == 0 and m.pwm_outputs()[1][0] == 0
    mux(m, 2, 1)
    assert e.duty("A") == e.block_duty("A") == m.pwm_outputs()[1][0]
    later(m, 0.2)
    assert problems(m) == []
    mux(m, 2, 0)
    assert e.duty("A") == 0
    later(m, 0.2)
    assert len(problems(m)) == 1 and "EPWM2A" in problems(m)[0]


def test_a_relay_needs_an_output():
    m = c2000()
    ctrl, data, seen = m.get("GPIOCTRL"), m.get("GPIODAT"), []
    m.gpio.board(21, seen.append)
    data.write(GPASET + 1, 1 << 5)
    later(m, 0.2)
    assert seen == [] and "GPIO21 is set, but is no output" in problems(m)[0]
    ctrl.write(GPADIR + 1, 1 << 5)
    assert seen == [1]
    mux(m, 21, 1)
    assert seen == [1, 0]
    mux(m, 21, 0)
    m.reset()
    assert seen == [1, 0, 1, 0] and m.gpio.driven(21) is None


def test_c2000_reset_values():
    m = c2000()
    c = m.get("GPIOCTRL")
    assert c._get32(0x36) == 0x22202220 and c._get32(0xC) == 0xFFF
