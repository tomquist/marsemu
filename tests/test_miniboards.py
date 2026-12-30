"""The Venus E Mini's inverter and DC/DC board models (no firmware needed)."""
import math

import pytest

from marsemu.core.machine import Machine
from marsemu.periph import stm32
from marsemu.plant import miniboards as B


class _Emu:
    def __init__(self):
        self.machine = Machine(hz=170_000_000, sram_size=128 * 1024)
        stm32.build_g4(self.machine, uid=bytes(12))
        self.persist = []


# ---------------------------------------------------------------------- sensors
def test_ntc_curves_meet_what_the_firmware_reports():
    """Temperatures DCDC 269 and Micro 276 reported for these ADC codes."""
    for ntc, points in ((B.CELL_NTC, ((700, 72.8), (1900, 28.9), (3100, -2.9))),
                        (B.BOARD_NTC, ((1000, 87.5), (2500, 43.0), (3700, 2.9)))):
        for raw, temp in points:
            assert abs(ntc.raw(temp) - raw) <= 5


# -------------------------------------------------------------------- converter
def test_converter_is_a_fixed_ratio_near_resonance():
    s = B.MiniPowerSpec()
    assert abs(B.tank_gain(s, s.dcdc_fr_hz) - 1) < 1e-9
    for hz in (58e3, 66e3):
        assert abs(B.tank_gain(s, hz) - 1) < 0.03
    # discharging: the bus settles at the ratio times the battery voltage
    assert B.converter_currents(s, 1.0, 1.0, 0.0, 6.6, 0.0005, 6.6 * s.ratio) == (0.0, 0.0)
    i_bus, i_bat = B.converter_currents(s, 1.0, 1.0, 0.0, 6.6, 0.0005, 390.0)
    assert i_bus > 0 > i_bat
    # charging the other way round, with losses both times
    c_bus, c_bat = B.converter_currents(s, 1.0, 0.0, 1.0, 6.6, 0.0005, 402.0)
    assert c_bus < 0 < c_bat
    assert -i_bat * (6.6 + i_bat * 0.0005) > i_bus * 390.0
    assert c_bat * (6.6 + c_bat * 0.0005) < -c_bus * 402.0


def test_converter_only_rectifies_into_the_side_that_is_not_driven():
    s = B.MiniPowerSpec()
    assert B.converter_currents(s, 1.0, 1.0, 0.0, 6.0, 0.0005, 420.0) == (0.0, 0.0)
    assert B.converter_currents(s, 1.0, 0.0, 1.0, 7.0, 0.0005, 380.0) == (0.0, 0.0)
    assert B.converter_currents(s, 1.0, 0.0, 0.0, 6.6, 0.0005, 380.0) == (0.0, 0.0)


# ------------------------------------------------------------------ DC/DC board
def test_dcdc_board_reads_its_bridges_and_drives_its_sensors():
    emu = _Emu()
    p = B.MiniDcdcPlant(emu)
    p.apply({"cells_v": [3.3, 3.2], "cell_temp_c": 28.9, "vbus": 400.0, "i_bat": -50.0,
             "discharge": 1, "off_grid": 0})
    a1, a2 = p.a1, p.a2
    assert abs(a1[6] * 598.562 / 4096 - 400) < 0.2 and abs(a1[8] * 9.0 / 4096 - 6.5) < 0.003
    assert abs(a1[9] * 900 / 4096 - 450 + 50) < 0.2 and abs(a1[1] * 230 / 4096 - 115 + 50) < 0.05
    assert abs(a2[17] * 1.07698 - 3300) < 1 and abs(a2[13] * 1.07698 - 3200) < 1
    gpio = emu.machine.bus.get
    for port in "ABC":                         # inputs, as the firmware makes them: analog pins read 0
        gpio(f"GPIO{port}").write32(0x00, 0)
    assert gpio("GPIOA").read32(0x10) >> 12 & 1 == 1 and gpio("GPIOB").read32(0x10) >> 6 & 1 == 0
    assert gpio("GPIOC").read32(0x10) >> 13 & 1 == 0, "the strap the firmware waits for"
    h = emu.machine.hrtim
    h.units["B"].write32(0x00, 3)
    h.units["B"].write32(0x14, 10302)
    a = h.units["A"]
    for off, v in ((0x1C, 0), (0x24, 5151 - 190), (0x28, 5151), (0x2C, 10302 - 190)):
        a.write32(off, v)
    assert p.drive()["bat"] == 0.0, "outputs still off"
    h.common.write32(0x14, 0x3)
    d = p.drive()
    assert d["bat"] == 1.0 and d["bus"] == 0.0 and abs(d["hz"] - 66e3) < 100


# --------------------------------------------------------------- inverter board
def _inverter(**spec):
    emu = _Emu()
    p = B.MiniInverterPlant(emu, B.MiniPowerSpec(**spec))
    a = emu.machine.hrtim.units["A"]
    a.write32(0x00, 3)
    a.write32(0x6C, 0x10)
    a.write32(0x14, 17708)
    return emu, p


def _relays(emu, *pins):
    emu.machine.bus.get("GPIOB").write32(0x18, sum(1 << p for p in pins) | 0xE000 << 16 & ~(sum(1 << p for p in pins) << 16))


def test_up_down_counting_takes_two_periods():
    emu, p = _inverter()
    assert abs(170e6 / emu.machine.hrtim.units["A"].period_cycles() - 19.2e3) < 5


@pytest.mark.parametrize("pins,mid,load", [((), 0, 0), ((13,), 1, 0), ((14,), 0, 0), ((13, 14), 1, 1)])
def test_grid_relays_in_series_as_the_firmware_tests_them(pins, mid, load):
    """Its relay self-test: closing PB14 alone must leave the midpoint without
    voltage, closing PB13 alone the backup socket."""
    emu, p = _inverter()
    _relays(emu, *pins)
    for _ in range(96):                       # a quarter period: the grid's peak
        p._sample(1)
    assert (p.v2[3] - 2048 > 1000) == bool(mid) and (p.v1[1] - 2048 > 1000) == bool(load)
    assert p.v2[5] - 2048 > 1000, "the grid is measured before the relays"


def _drive(emu, amplitude, p):
    """Modulate the bridge like the firmware: one leg low, the other's upper switch on for PER - CMP1."""
    per = 17708
    m = amplitude * math.sin(p.theta) / max(p.vbus, 1.0)
    a, b = emu.machine.hrtim.units["A"], emu.machine.hrtim.units["B"]
    emu.machine.hrtim.outputs = 0xB if m >= 0 else 0xE
    on = per - int(min(1.0, abs(m)) * per)
    a.write32(0x1C, on if m >= 0 else per)
    b.write32(0x1C, on if m < 0 else per)


def _feed(emu, p, watts):
    """A plain current controller around :func:`_drive`: the grid's voltage plus a correction."""
    ref = math.sqrt(2) * watts / 230 * math.sin(p.theta)
    v = math.sqrt(2) * 230 * math.sin(p.theta) + 10.0 * (ref - p.i)
    m = v / p.vbus
    per = 17708
    a, b = emu.machine.hrtim.units["A"], emu.machine.hrtim.units["B"]
    emu.machine.hrtim.outputs = 0xB if m >= 0 else 0xE
    on = per - int(min(1.0, abs(m)) * per)
    a.write32(0x1C, on if m >= 0 else per)
    b.write32(0x1C, on if m < 0 else per)


def test_bridge_feeds_the_grid_from_the_battery():
    emu, p = _inverter()
    _relays(emu, 13, 14, 15)
    p.vbus = 390.0
    p.apply({"converter": {"hz": 62e3, "bat": 1.0, "bus": 0.0}, "vbat": 6.6, "rbat": 0.0005, "temp_c": 25.0})
    for _ in range(384 * 6):
        _feed(emu, p, 500.0)
        p._sample(1)
    r = p.report()
    assert 400 < r["p_grid"] < 600 and r["i_bat"] < 0
    assert -r["i_bat"] * 6.6 > r["p_grid"], "the battery also covers the losses"
    assert 380 < r["vbus"] < 397


def test_backup_socket_runs_from_the_bridge_without_a_grid():
    emu, p = _inverter(grid_present=False, load_w=300.0)
    _relays(emu, 15)
    p.vbus = 390.0
    p.apply({"converter": {"hz": 62e3, "bat": 1.0, "bus": 0.0}, "vbat": 6.6, "rbat": 0.0005, "temp_c": 25.0})
    for _ in range(384 * 6):
        _drive(emu, math.sqrt(2) * 230, p)
        p._sample(1)
    r = p.report()
    assert 230 < r["p_load"] < 370 and r["p_grid"] == 0


def test_filter_ripple_neither_makes_nor_loses_energy():
    """A bridge voltage that jumps every few periods (as with an oscillating
    current loop): what leaves the bus has to arrive at the load, but for the
    small resistive losses."""
    emu, p = _inverter(grid_present=False, load_w=200.0)
    p.spec.bus_aux_w = p.spec.bridge_idle_w = p.spec.aux_w = 0.0
    _relays(emu, 15)
    p.vbus = 390.0
    p.apply({"converter": {"hz": 62e3, "bat": 1.0, "bus": 0.0}, "vbat": 6.6, "rbat": 0.0005, "temp_c": 25.0})

    def run(periods):
        for k in range(384 * periods):
            _drive(emu, math.sqrt(2) * 230 * (1.15 if k % 6 < 3 else 0.85), p)
            p._sample(1)
        return p.report()
    run(10)
    r = run(10)
    from_bus = -r["i_bat"] * 6.6 * p.spec.dcdc_efficiency
    assert r["p_load"] < from_bus < r["p_load"] * 1.04, r


def test_the_idle_top_up_from_the_grid_does_not_charge_the_bus():
    """Before it charges, the inverter takes 20 W from the grid while the DC/DC
    is still set to discharge: the boards' own consumption takes it."""
    emu, p = _inverter()
    _relays(emu, 13, 14, 15)
    p.vbus = 440.0                                  # the DC/DC pauses above 430 V
    for _ in range(384 * 50):
        _feed(emu, p, -20.0)
        p._sample(1)
    assert p.report()["vbus"] <= 441 and p.vbus < 440


def test_both_images_or_neither():
    from marsemu.plant.venusmini import VenusMini
    with pytest.raises(ValueError, match="both images"):
        VenusMini(b"", micro=b"x")
