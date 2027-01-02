"""Hardware protection: comparators, HRTIM fault inputs, the boards' trip latches (no firmware needed)."""
import pytest

from marsemu.core.machine import Machine
from marsemu.periph import stm32
from marsemu.plant import micro, venusce
from marsemu.plant.battery import LfpPack
from marsemu.plant.miniboards import MiniDcdcPlant, MiniInverterPlant
from marsemu.plant.protection import fault_target

CSR1, CSR2, CSR3 = 0x00, 0x04, 0x08
OENR, ODISR, ODSR = 0x14, 0x18, 0x1C


def _g4(strict=False):
    m = Machine(hz=170_000_000, sram_size=128 * 1024)
    m.strict = strict
    stm32.build_g4(m, uid=bytes(12))
    return m


class _Emu:
    def __init__(self, machine):
        self.machine = machine
        self.persist = []


def _comp3(m, threshold=2978):
    """COMP3: PC1 against DAC1 channel 1, as the Venus E Mini's inverter sets it."""
    dac, comp = m.bus.get("DAC1"), m.bus.get("COMP")
    dac.write32(0x00, 1)
    dac.write32(0x08, threshold)
    comp.write32(CSR3, 0x151)
    return comp


def _fault5(m, src=1, outar=0x200120):
    """Fault input 5 from COMP3, active high, for timers A and B; all four outputs on."""
    common = m.bus.get("HRTIM_Common")
    common.write32(0x54, 3 | (src & 1) << 2)
    for key in "AB":
        m.hrtim.units[key].write32(0x64, outar)
        m.hrtim.units[key].write32(0x68, 0x10)
    common.write32(OENR, 0xF)
    return common


# ------------------------------------------------------------------ chip
def test_a_comparator_compares_its_pin_with_the_dac():
    m = _g4()
    exti = m.bus.get("EXTI")
    exti.write32(0x08, 1 << 29)                     # rising edge
    exti.write32(0x00, 1 << 29)
    comp = _comp3(m, 2000)
    comp.drive("PC1", 2000)
    assert not comp.output(3) and not comp.read32(CSR3) >> 30
    comp.drive("PC1", 2001)
    assert comp.output(3) and comp.read32(CSR3) >> 30 & 1
    assert exti.read32(0x14) == 1 << 29 and m.nvic.pending[16 + 64]
    m.bus.get("DAC1").write32(0x08, 2500)           # the threshold moves, not the pin
    assert not comp.output(3)
    comp.drive("PC1", 4095)
    assert comp.rises[2] == 2
    comp.write32(CSR3, 0x150)                       # off
    assert not comp.output(3) and not comp.read32(CSR3) >> 30


def test_a_comparators_value_bit_comes_before_its_polarity():
    m = _g4()
    comp = _comp3(m, 2000)
    comp.write32(CSR3, 0x8151)
    assert comp.output(3) and not comp.read32(CSR3) >> 30 & 1
    comp.drive("PC1", 3000)
    assert not comp.output(3) and comp.read32(CSR3) >> 30 & 1


def test_a_locked_comparator_keeps_its_configuration_until_a_reset():
    m = _g4()
    comp = _comp3(m)
    comp.write32(CSR3, 0x80000151)
    comp.write32(CSR3, 0)
    assert comp.read32(CSR3) == 0x80000151
    comp.reset()
    assert comp.read32(CSR3) == 0


def test_a_locked_fault_input_keeps_its_configuration_until_a_reset():
    m = _g4()
    common = _fault5(m)
    unit = m.hrtim.units["A"]
    common.write32(0x54, 0x0487)                # input 5 locked, input 6 not
    common.write32(0x54, 0x0200)
    assert common.read32(0x54) == 0x0287
    unit.write32(0x68, 1 << 31 | 0x10)
    unit.write32(0x68, 0)
    assert unit.read32(0x68) == 1 << 31 | 0x10
    common.reset()
    unit.reset()
    assert (common.read32(0x54), unit.read32(0x68)) == (0, 0)
    common.write32(0x54, 3)
    assert common.read32(0x54) == 3


def test_a_dac_channel_with_its_trigger_on_keeps_its_output():
    m = _g4()
    comp = _comp3(m, 2000)
    dac = m.bus.get("DAC1")
    comp.drive("PC1", 1500)
    dac.write32(0x00, 3)                            # EN1, TEN1, software trigger
    dac.write32(0x08, 1000)
    assert dac.read32(0x2C) == 2000 and not comp.output(3)
    dac.write32(0x04, 1)
    assert dac.read32(0x2C) == 1000 and comp.output(3)


def test_a_fault_input_takes_the_outputs_to_the_fault_state():
    m = _g4()
    comp, common = _comp3(m), _fault5(m)
    common.write32(OENR, 0x30)                      # timer C does not listen to the fault
    comp.drive("PC1", 3000)
    assert common.read32(OENR) == 0x30 and common.read32(ODSR) == 0xF
    assert common.read32(0x08) & 0x10, "FLT5 flag"
    common.write32(OENR, 0xF)
    assert common.read32(OENR) == 0x30, "no way back while the fault lasts"
    common.write32(ODISR, 0x3)
    assert common.read32(ODSR) == 0xC, "ODISR takes an output from fault to idle"
    comp.drive("PC1", 2048)
    assert common.read32(OENR) == 0x30, "the outputs stay off until the firmware enables them"
    common.write32(OENR, 0xF)
    assert common.read32(OENR) == 0x3F and common.read32(ODSR) == 0
    common.write32(0x0C, 0x10)
    assert not common.read32(0x08) & 0x10


def test_an_output_without_a_fault_level_ignores_the_fault():
    m = _g4()
    comp, common = _comp3(m), _fault5(m, outar=0x20)       # FAULT1 = 2, FAULT2 = 0
    comp.drive("PC1", 3000)
    assert common.read32(OENR) == 0xA and common.read32(ODSR) == 0x5


def test_a_fault_interrupts_when_enabled_and_a_reset_ends_everything():
    m = _g4()
    comp, common = _comp3(m), _fault5(m)
    comp.drive("PC1", 3000)
    assert not m.nvic.pending[16 + 73]
    common.write32(0x10, 0x10)
    assert m.nvic.pending[16 + 73]
    common.reset()
    assert (common.read32(OENR), common.read32(ODSR), m.hrtim.outputs) == (0, 0, 0)


def test_software_triggers_the_comparators_lines():
    m = _g4()
    exti = m.bus.get("EXTI")
    exti.write32(0x00, 1 << 21 | 1 << 30 | 1 << 18)
    exti.write32(0x10, 1 << 21 | 1 << 30 | 1 << 18)
    assert exti.read32(0x14) == 1 << 21 | 1 << 30 and m.nvic.pending[16 + 64] and m.nvic.pending[16 + 65]


def test_strict_mode_notes_what_is_not_modelled():
    m = _g4(strict=True)
    m.bus.get("COMP").write32(CSR1, 0x51)           # nothing on PA1
    _fault5(m, src=0)                               # the pin
    texts = {v["text"]: v["note"] for v in m.violations()}
    assert any("COMP1" in t and "PA1" in t for t in texts) and any("fault input 5" in t for t in texts)
    assert all(texts.values())


# ------------------------------------------------------------------ latches
def _d():
    m = _g4()
    return m, micro.MicroPlant(_Emu(m), type("P", (), {"voltage": 52.8})(), micro.MicroBoardSpec())


def _ce():
    m = _g4()
    return m, venusce.PowerStage(_Emu(m), LfpPack(soc=0.5))


def _reset_line(m, level):
    b = m.bus.get("GPIOB")
    b.write32(0x00, b.read32(0x00) & ~(3 << 6) | 1 << 6)
    b.write32(0x18, 1 << 3 if level else 1 << 19)


def _level(m, pin):
    return m.bus.get(f"GPIO{pin[0]}").read32(0x10) >> pin[1] & 1


@pytest.mark.parametrize("make, mod", [(_d, micro), (_ce, venusce)])
def test_a_trip_stays_until_the_firmwares_reset(make, mod):
    m, plant = make()
    for port, pin in [*mod.FAULT_INPUTS.values(), mod.FAULT_LATCH_OK]:      # inputs
        g = m.bus.get(f"GPIO{port}")
        g.write32(0x00, g.read32(0x00) & ~(3 << 2 * pin))
    m.bus.get("HRTIM_Common").write32(OENR, 0xFFF)
    assert plant.bridge_on() and _level(m, mod.FAULT_LATCH_OK) == 1
    for name, pin in mod.FAULT_INPUTS.items():
        plant.trip(name)
        assert _level(m, pin) == 1 and _level(m, mod.FAULT_LATCH_OK) == 0
        assert m.hrtim.outputs == 0xFFF and not plant.bridge_on(), "off whatever the MCU drives"
        assert plant.status()["protection"]["tripped"] == [name]
        _reset_line(m, 1)
        assert _level(m, pin) == 0 and _level(m, mod.FAULT_LATCH_OK) == 1 and plant.bridge_on()
        _reset_line(m, 0)
    assert plant.status()["protection"] == {"tripped": [], "trips": 4, "resets": 4}


def test_a_condition_that_lasts_outlives_the_reset():
    m, plant = _d()
    plant.trip("bus_overvoltage", hold=True)
    plant.trip("grid_overcurrent")
    assert plant.overrides == {"bus_overvoltage": "hold"}
    _reset_line(m, 1)
    assert plant.latch.latched == ["bus_overvoltage"]
    _reset_line(m, 0)
    plant.override("bus_overvoltage", None)
    assert plant.latch.latched == ["bus_overvoltage"] and not plant.overrides, "gone, but still latched"
    _reset_line(m, 1)
    assert plant.latch.latched == []


@pytest.mark.parametrize("make", [_d, _ce])
def test_a_condition_that_becomes_a_pulse_during_the_reset_is_over(make):
    m, plant = make()
    _reset_line(m, 1)
    plant.override("bus_overvoltage", "hold")
    assert plant.latch.latched
    plant.override("bus_overvoltage", "trip")
    assert not plant.latch.latched


def test_a_trip_during_the_reset_is_an_edge_only():
    m, plant = _d()
    c = m.bus.get("GPIOC")
    c.write32(0x00, 0)
    m.bus.get("SYSCFG").write32(0x08, 2 << 8)       # EXTI2 = port C
    m.bus.get("EXTI").write32(0x08, 1 << 2)
    _reset_line(m, 1)
    plant.trip("grid_overcurrent")
    assert m.bus.get("EXTI").read32(0x14) == 1 << 2 and not plant.latch.latched


@pytest.mark.parametrize("make", [_d, _ce])
def test_the_comparators_see_that_the_current_is_gone(make):
    m, plant = make()
    dac, comp = m.bus.get("DAC3"), m.bus.get("COMP")
    dac.write32(0x00, 1)
    dac.write32(0x08, 0x900)
    comp.write32(0x00, 0x41)
    common = m.hrtim.common
    common.write32(common.EECR1, (1 | 1 << 3) << 18)        # event 4: COMP1, rising
    m.hrtim.units["M"].write32(0x00, 1 << 17)
    m.hrtim.units["A"].write32(0x40, 1 << 24)
    plant.limit.apply(60.0, 0.05)
    assert comp.output(1)
    comp.drive("PA1", 2048)
    comp.drive("PA1", 3248)
    plant._on_trigger(1)                                    # the bridge is off
    assert plant.i == 0 and not comp.output(1) and comp.inputs["PA1"] == comp.inputs["PB0"] == 2048
    assert m.hrtim.take_cut() == 0 and plant.limit.cuts == 1    # the one of apply()


def test_trip_names_and_values_are_checked():
    _, plant = _d()
    assert plant.check_override("bus_overvoltage", True) == ("bus_overvoltage", "trip")
    assert plant.check_override("bus_overvoltage", "clear") == ("bus_overvoltage", None)
    with pytest.raises(ValueError, match="there are grid_overcurrent"):
        plant.check_override("cell1", 2000)
    with pytest.raises(ValueError, match="trip or hold"):
        plant.check_override("bus_overvoltage", 600)


def test_fault_target_finds_the_board_that_takes_faults():
    _, plant = _d()
    assert fault_target(type("Dev", (), {"stage": object(), "micro": plant})()) is plant
    assert fault_target(type("Dev", (), {"micro": object()})()) is None


# ------------------------------------------------------------------ Venus E Mini
def _inverter():
    m = _g4()
    plant = MiniInverterPlant(_Emu(m))
    m.hrtim.units["A"].write32(0x14, 17708)
    m.hrtim.units["A"].write32(0x6C, 0x10)
    comp = _comp3(m)
    m.bus.get("DAC3").write32(0x00, 0x10000)
    m.bus.get("DAC3").write32(0x14, 3900)
    comp.write32(CSR2, 0x141)
    return m, plant, comp


def test_the_minis_bus_overvoltage_comes_from_the_models_bus():
    m, plant, comp = _inverter()
    for vbus, high in ((535.0, False), (545.0, True), (535.0, False)):
        plant.vbus = vbus
        plant._sample(1)
        assert comp.output(2) is high, vbus


def test_the_minis_bridge_current_limit_switches_the_bridge_off():
    m, plant, comp = _inverter()
    _fault5(m)
    plant.vbus = 400.0
    plant.lines._pins["relay_inv"][0].write32(0x18, 1 << 15)
    plant.v_node, plant.i = 100.0, 13.0
    plant._sample(1)
    assert comp.output(3) and plant.bridge() is None and plant.report()["comp"][2] == 1


def test_a_trip_by_hand_crosses_the_threshold_every_period():
    m = _g4()
    plant = MiniDcdcPlant(_Emu(m))
    m.bus.get("DAC1").write32(0x00, 1)
    m.bus.get("DAC1").write32(0x08, 2737)
    comp = m.bus.get("COMP")
    comp.write32(CSR1, 0x51)

    def run(seconds):
        end = m.clock.cycles + int(seconds * m.clock.hz)
        while m.clock.next_deadline() is not None and m.clock.next_deadline() <= end:
            m.clock.advance(m.clock.next_deadline() - m.clock.cycles)
            m.clock.run_due()
        m.clock.cycles = end
    state = {"cells_v": [3.3, 3.3], "cell_temp_c": 25.0, "vbus": 390.0, "i_bat": 0.0, "discharge": 1, "off_grid": 1}
    plant.apply({**state, "trips": [("PA1", "trip")]})
    run(0.1)
    assert comp.rises[0] == 384 and not comp.output(1)
    plant.apply({**state, "trips": [("PA1", "hold")]})
    run(0.1)
    held = comp.rises[0]
    assert held > 384 + 1900
    plant.apply({**state, "trips": [("PA1", None)]})
    run(0.1)
    assert comp.rises[0] <= held + 1 and not comp.output(1)


# ------------------------------------------------------------------ entry points
def test_the_dashboard_trips_a_board_and_refuses_what_it_has_not():
    from marsemu.ui.session import DeviceSession
    m, plant = _d()
    s = DeviceSession.__new__(DeviceSession)
    s.dev, s.faults, logged = type("Dev", (), {"micro": plant})(), {"wifi": False}, []
    s._log = lambda *a: logged.append(a)
    s._apply_plant_fault({"name": "bus_overvoltage", "on": True, "value": "hold"})
    assert plant.overrides == {"bus_overvoltage": "hold"} and plant.latch.latched == ["bus_overvoltage"]
    s._apply_plant_fault({"name": "bus_overvoltage", "on": False, "value": "hold"})
    assert not plant.overrides and plant.latch.latched, "the latch waits for the firmware"
    assert [a[0] for a in logged] == ["ALARM", "EVT"]
    with pytest.raises(ValueError, match="unknown fault"):
        s._apply_plant_fault({"name": "cell1", "value": 2000})
    s.dev = object()
    with pytest.raises(ValueError, match="unknown fault"):
        s._apply_plant_fault({"name": "bus_overvoltage"})


@pytest.mark.parametrize("cmd,has", [("venus3", True), ("venusd", True), ("venusce", True), ("venusmini", True),
                                     ("venusa", False), ("jupiter", False)])
def test_the_fault_option_is_where_a_board_can_trip(cmd, has, capsys):
    from marsemu import cli
    with pytest.raises(SystemExit):
        cli.main([cmd, "--help"])
    assert ("--fault" in capsys.readouterr().out) is has
