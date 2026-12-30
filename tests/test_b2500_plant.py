"""The B2500 plant as a whole, on a bare MCU and on a synthetic image (no firmware)."""
from types import SimpleNamespace

import pytest

from marsemu.core.machine import Machine
from marsemu.periph import n32g45x
from marsemu.periph.sh367309 import CELL1
from marsemu.plant.b2500 import B2500Plant, BoardStore, HMA_LAYOUT, PackStore, RSENSE_OHM, out_i_to_adc, pv_i_to_adc, v_to_adc
from marsemu.plant.battery import LfpPack


def pack(soc=0.5, capacity_ah=50.0, **kw):
    return LfpPack(cells_n=14, capacity_ah=capacity_ah, soc=soc, **kw)


def test_energy_balance_from_pv_and_outputs(b2500_bench):
    b = b2500_bench(pv=[300, 200])
    b.pins(6, 7)
    b.run(5)
    st = b.plant.status()
    assert st["pv_w"] == [pytest.approx(300, abs=1), pytest.approx(200, abs=1)] and st["i_a"] > 9
    assert b.pack_power() == pytest.approx(500 * 0.97 - 4, abs=2)
    b.output_ma(5000)
    b.pins(6, 7, 14, 15)
    b.run(60)
    p = b.plant
    out = sum(o.power for o in p.out)
    assert out > 400 and p.ac_power == pytest.approx(out * 0.955, abs=1)
    assert b.pack_power() == pytest.approx(b.bus_power(), rel=0.02)
    assert b.bus_power() == pytest.approx(500 * 0.97 - out / 0.97 - 4, abs=2)


def test_references_reach_their_own_side(b2500_bench):
    b = b2500_bench(pv=[300, 300])
    p = b.plant
    p.tim8.regs.update({0x3C: 4374 - 62 * 30, 0x40: 4224 - 2793})
    p.tim2.regs.update({0x40: 4374 - 62 * 40, 0x3C: 4224 - 1396})
    for off, v in ((0x00, 0x10001), (0x08, 610 + 339), (0x14, 610 + 678)):
        p.dac.write32(off, v)
    b.pins(6, 15)
    b.run(1)
    assert [c.v_ref for c in p.pv] == [pytest.approx(30, abs=0.01), pytest.approx(40, abs=0.01)]
    assert [c.i_lim for c in p.pv] == [pytest.approx(10, abs=0.01), pytest.approx(5, abs=0.01)]
    assert [o.i_lim for o in p.out] == [pytest.approx(2.015, abs=0.01), pytest.approx(4.015, abs=0.01)]
    assert [c.enabled for c in p.pv] == [True, False] and [o.enabled for o in p.out] == [True, False]
    b.pins(7, 14)
    b.run(0.1)
    assert [c.enabled for c in p.pv] == [False, True] and [o.enabled for o in p.out] == [False, True]


def test_adc_channels_carry_the_plant_signals(b2500_bench):
    b = b2500_bench(pv=[300, 200])
    b.plant.tim2.regs[0x40] = 4374 - 62 * 40          # PV2 off its MPP: two different voltages
    b.output_ma(3000)
    b.pins(6, 7, 15)
    b.run(40)
    p = b.plant
    want = {"pv_v0": v_to_adc(p.pv[0].v), "pv_i0": pv_i_to_adc(p.pv[0].i), "pv_v1": v_to_adc(p.pv[1].v),
            "pv_i1": pv_i_to_adc(p.pv[1].i), "out_v0": v_to_adc(p.out[0].v), "out_i0": out_i_to_adc(p.out[0].i),
            "out_v1": v_to_adc(p.out[1].v), "out_i1": out_i_to_adc(p.out[1].i)}
    assert len(set(want.values())) == 8, "every signal is different"
    for sig, (adc, ch) in HMA_LAYOUT.items():
        assert p._sample(adc, ch) == want[sig], sig


def test_front_end_measures_the_pack(b2500_bench):
    b = b2500_bench(pack=pack(0.4, spread=0.1, temp_c=10.0), pv=[300, 0])
    b.pins(6)
    b.afe_write(0x40, 0x78)                           # with the CADC
    b.run(5)
    raw = bytes(b.afe_read(CELL1, 28))
    for k, v in enumerate(b.pack.cell_voltages):
        assert int.from_bytes(raw[2 * k:2 * k + 2], "big") * 5 / 32 == pytest.approx(v * 1000, abs=0.2)
    cadc = int.from_bytes(bytes(b.afe_read(0x6E, 2)), "big", signed=True)
    assert 200 * cadc / 21470 / RSENSE_OHM / 1000 == pytest.approx(b.pack.current_a, abs=0.02)


def test_extension_pack_shares_the_bus_power_by_capacity(b2500_bench):
    ext = LfpPack(cells_n=14, capacity_ah=100.0, soc=0.5)
    b = b2500_bench(pack=pack(), extension_packs=[ext], pv=[600, 0])
    b.pins(6)
    b.run(5)
    assert ext.current_a == pytest.approx(2 * b.pack.current_a, rel=0.01)
    assert b.pack_power() == pytest.approx(b.bus_power(), rel=0.01)
    assert b.plant.status()["ext"][0]["i_a"] == pytest.approx(ext.current_a, abs=0.01)


def test_v1_pass_through_leaves_the_battery_alone(b2500_bench):
    b = b2500_bench("b2500-v1", pv=[0, 300])
    b.pins(12)                                        # PV2 straight to output 2
    b.run(60)
    p = b.plant
    assert p.out[1].power > 280 and p.out[0].power == 0
    assert b.pack_power() == pytest.approx(-p.STANDBY_W, abs=0.1)


@pytest.mark.parametrize("pins", [(12,), (7,), (7, 12)])
def test_v1_pv2_has_one_operating_point(b2500_bench, pins):
    """One panel: its voltage is the output's while it passes through, and it
    gives its power once, whatever is switched on."""
    b = b2500_bench("b2500-v1", pv=[0, 300])
    b.pins(*pins)
    p, through = b.plant, 12 in pins
    peak = 0.0
    for _ in range(600):
        b.run(0.1)
        assert p.out[1].power + p.pv[1].power <= 301
        peak = max(peak, p.pv_power[1])
    st = p.status()
    assert peak > 290 and st["pv_w"][1] > 280 and st["passthrough"] is through
    if through:
        assert st["pv_w"][1] == st["out_w"][1] and st["pv_v"][1] == st["out_v"][1] < 40
        assert b.pack_power() == pytest.approx(-p.STANDBY_W, abs=0.1)
    else:
        assert st["out_w"][1] == 0 and b.pack_power() == pytest.approx(300 * 0.97 - 4, abs=2)
    assert p._sample("ADC2", 5) == v_to_adc(p.pv[1].v)
    assert p._sample("ADC2", 12) == pv_i_to_adc(p.pv[1].i, 8.0), "what this sensor sees in pass-through is not known"


def test_v1_pv2_moves_between_pass_through_and_its_converter(b2500_bench):
    b = b2500_bench("b2500-v1", pv=[0, 300])
    b.pins(12)
    b.run(60)
    b.pins(7)
    b.run(2)
    st = b.plant.status()
    assert st["out_w"][1] == 0 and st["pv_w"][1] == pytest.approx(300, abs=1) and b.pack.current_a > 5
    b.pins(7, 12)
    b.run(0.1)
    assert b.plant.pv[1].i == 0 and b.pack.current_a < 0, "the converter gets nothing at once"


def test_whole_device_runs_on_a_synthetic_image(b2500_image):
    from marsemu.plant.b2500 import B2500
    d = B2500(b2500_image, pv=[300, 0], pack=pack(0.37), extension_packs=1, control_kwargs={"profile": "b2500-v3"})
    try:
        d.run(2)
        st = d.status()
        assert st["soc"] == pytest.approx(37, abs=0.1) and st["ext"][0]["soc"] == pytest.approx(37, abs=0.1)
        assert st["pv_w"] == [0, 0] and st["pv_v"][0] == pytest.approx(45, abs=0.1), "converters off"
        assert st["i_a"] == pytest.approx(-4 / 2 / st["pack_v"], abs=0.01)
        page = d.control.hma_record                   # the seeded settings record holds the pack's SOC, marked valid
        assert d.control.machine.read(page + 0x12, 3) == bytes([1, 0, 37])
    finally:
        d.close()


def test_v1_record_takes_the_soc_and_keeps_its_checksum():
    import struct
    from types import SimpleNamespace

    from marsemu.core.machine import Machine
    from marsemu.periph import n32g45x
    from marsemu.profiles import HMB_RECORD_SIZE, set_b2500_soc
    for complement in (False, True):
        m = Machine()
        n32g45x.build(m, uid=b"\0" * 12, flash_kb=256)
        m.load_flash(bytes(HMB_RECORD_SIZE + 4), 0x3F000)
        assert set_b2500_soc(SimpleNamespace(machine=m, v1_record=(0x0803F000, HMB_RECORD_SIZE, complement)), 60)
        rec = m.read(0x0803F000, HMB_RECORD_SIZE + 4)
        assert rec[0x12] == 1 and rec[0x14] == 60
        total = sum(struct.unpack_from("<%dH" % (HMB_RECORD_SIZE // 2), rec))
        assert struct.unpack_from("<I", rec, HMB_RECORD_SIZE)[0] == (~total if complement else total) & 0xFFFFFFFF


# -- the front end's FETs (CONF bit 5 discharge, bit 4 charge)
DSG, CHG = 0x20, 0x10


def test_both_fets_are_on_after_reset():
    from marsemu.periph.sh367309 import Sh367309
    chip = Sh367309()
    assert chip.fets() == 3
    chip.regs[0x40] = 0
    chip.soft_reset()
    for _ in range(3):
        assert chip.fets() == 0, "warming up"
        chip.cycle()
    assert chip.fets() == 3


@pytest.mark.parametrize("conf", [0, DSG, CHG, DSG | CHG])
def test_fets_gate_the_pack_by_the_sign_of_the_current(b2500_bench, conf):
    # PV only
    b = b2500_bench(pv=[300, 200])
    b.afe_write(0x40, conf)
    b.pins(6, 7)
    b.run(5)
    pv = sum(b.plant.status()["pv_w"])
    if conf & CHG:
        assert b.pack.current_a > 9 and pv == pytest.approx(500, abs=1)
    else:
        assert b.pack.current_a == 0 and pv == pytest.approx(4 / 0.97, abs=0.2), "PV backs off to the standby power"
        assert all(c.v > c.array.vmp for c in b.plant.pv)
    # outputs only
    b = b2500_bench()
    b.afe_write(0x40, conf)
    b.output_ma(5000)
    b.pins(14, 15)
    b.run(60)
    st = b.plant.status()
    if conf & DSG:
        assert b.pack.current_a < -10 and min(st["out_w"]) > 250
    else:
        assert b.pack.current_a == 0 and st["out_w"] == [0, 0] and max(st["out_v"]) < 0.1 and st["ac_w"] == 0


@pytest.mark.parametrize("profile", ["b2500-v1", "b2500-v3"])
def test_with_the_fets_open_pv_feeds_the_outputs_directly(b2500_bench, profile):
    b = b2500_bench(profile, pv=[300, 0])
    b.afe_write(0x40, 0)
    b.output_ma(8000)
    b.pins(6, 14, 15)
    b.run(60)
    p = b.plant
    out = sum(o.power for o in p.out)
    assert out > 200 and b.pack.current_a == 0
    assert b.bus_power() == pytest.approx(0, abs=0.01), "PV * eff = outputs / eff + standby"
    b.plant.set_pv([0, 0])                            # and without PV they collapse
    b.run(5)
    assert sum(o.power for o in p.out) == 0 and max(o.v for o in p.out) < 0.1


def test_closing_the_fets_again_resumes(b2500_bench):
    b = b2500_bench(pv=[300, 0])
    b.pins(6)
    b.afe_write(0x40, 0)
    b.run(2)
    assert b.afe_read(0x45, 3)[0] & 0xC3 == 0, "no direction bit while nothing flows"
    b.afe_write(0x40, 0x30)
    b.run(2)
    assert b.plant.status()["pv_w"][0] == pytest.approx(300, abs=1) and b.pack.current_a > 5


def test_extension_packs_carry_on_when_the_main_pack_is_cut_off(b2500_bench):
    b = b2500_bench(extension_packs=[pack()], pv=[300, 0])
    b.pins(6)
    b.afe_write(0x40, 0)
    b.run(5)
    ext = b.plant.ext_packs[0]
    assert b.pack.current_a == 0 and ext.current_a > 5
    assert ext.voltage * ext.current_a == pytest.approx(300 * 0.97 - 4, abs=2)


# -- the ends of the battery
def test_an_empty_pack_stops_delivering(b2500_bench):
    b = b2500_bench(pack=pack(0.0, 10.0), afe_protection=False)
    b.output_ma(5000)
    b.pins(14, 15)
    b.run(100)
    st = b.plant.status()
    assert b.pack.current_a == 0 and st["out_w"] == [0, 0] and st["soc"] == 0
    assert b.pack.discharged_ah == pytest.approx(0.02 * 10, rel=0.01), "2 % below empty, not out of nothing"
    assert b.pack.min_cell_v() < 2.0
    b.plant.set_pv([300, 0])                          # sun: it charges again
    b.pins(6)
    b.run(5)
    assert b.pack.current_a > 5


def test_a_full_pack_stops_absorbing(b2500_bench):
    b = b2500_bench(pack=pack(1.0, 10.0), afe_protection=False, pv=[600, 600])
    b.pins(6, 7)
    b.run(100)
    assert b.pack.current_a == 0 and sum(b.plant.status()["pv_w"]) < 5
    assert b.pack.charged_ah == pytest.approx(0.03 * 10, rel=0.01) and b.pack.max_cell_v() > 4.0


def test_an_empty_extension_pack_leaves_the_load_to_the_main_pack(b2500_bench):
    b = b2500_bench(pack=pack(0.5, 10.0), extension_packs=[pack(0.0, 10.0)])
    b.output_ma(5000)
    b.pins(14, 15)
    b.run(150)
    assert b.plant.ext_packs[0].current_a == 0
    assert b.pack_power() == pytest.approx(b.bus_power(), rel=0.02)


def test_a_status_only_read_sees_the_current_direction(b2500_bench):
    b = b2500_bench(pv=[300, 0])
    b.afe_read(0x43, 0x10)                            # a measurement read while idle
    b.pins(6)
    b.run(2)
    assert b.pack.current_a > 5
    assert b.afe_read(0x45, 1)[0] & 0xC0 == 0x80, "CHGING without reading a measurement"
    b.plant.set_pv([0, 0])
    b.run(2)
    assert b.afe_read(0x43, 3)[2] & 0xC0 == 0


@pytest.mark.parametrize("soc", [0.0, 1.0])
def test_the_front_end_ends_charge_and_discharge_by_itself(b2500_bench, soc):
    """OV and UV protection through the whole plant: the FET opens, the current
    stops, and the pack keeps the other direction."""
    b = b2500_bench(pack=pack(soc, 10.0), pv=[600, 600] if soc else [0, 0])
    b.afe_write(0x02, 0x62, 0xF8, 0x62, 0xDA, 110, 117)   # OV 3.80/3.65 V, UV 2.20/2.34 V, 1 s
    b.output_ma(5000)
    b.pins(*((6, 7) if soc else (14, 15)))
    b.run(60)
    st = b.plant.status()
    assert st["afe_trips"] == (["OV"] if soc else ["UV"]) and st["i_a"] == 0
    assert b.afe_read(0x43, 1) == [1 if soc else 2]
    assert 3.6 < b.pack.max_cell_v() < 4.0 if soc else 1.8 < b.pack.min_cell_v() < 2.4
    b.pins(*((14, 15) if soc else (6, 7)))
    b.plant.set_pv([0, 0] if soc else [300, 300])
    b.run(90)
    st = b.plant.status()
    assert st["afe_trips"] == [] and st["fets"] == 3 and (st["i_a"] < -5 if soc else st["i_a"] > 5)


def test_balancing_takes_charge_out_of_the_selected_cell_only(b2500_bench):
    b = b2500_bench(pack=pack(0.5, 1.0, spread=0.015))
    b.afe_write(0x00, 0x1E)                           # the MCU picks the cells
    b.afe_write(0x41, 0x20)                           # cell 14
    before = [c.soc for c in b.pack.cells]
    b.run(30)
    lost = [x - c.soc for x, c in zip(before, b.pack.cells)]
    assert max(lost[:13]) - min(lost[:13]) < 1e-12
    v = b.pack.cell_voltages[13]
    assert (lost[13] - lost[0]) * 1.0 * 3600 / 30 == pytest.approx(v / 260 * 0.4, rel=0.01)


def test_without_balancing_the_pack_steps_as_before():
    a, b = pack(0.5, spread=0.02), pack(0.5, spread=0.02)
    for _ in range(100):
        a.step(1.0, 10.0)
        b.step(1.0, 10.0, [0.0] * 14)
    assert [c.soc for c in a.cells] == [c.soc for c in b.cells] and a.cell_voltages == b.cell_voltages


# -- heatsink temperatures
def test_heatsinks_follow_the_ambient_temperature_unless_set(b2500_bench):
    from marsemu.plant.b2500 import heatsink_adc
    read = lambda b: [b.plant._sample("ADC2", 8), b.plant._sample("ADC2", 9)]
    b = b2500_bench(pack=pack(ambient_c=45.0))
    assert read(b) == [heatsink_adc(45.0)] * 2
    b.pack.ambient_c = -5.0
    b.run(0.1)
    assert read(b) == [heatsink_adc(-5.0)] * 2
    b.plant.heatsink_c = (70.0, 30.0)
    b.run(0.1)
    assert read(b) == [heatsink_adc(70.0), heatsink_adc(30.0)]
    assert read(b2500_bench(heatsink_c=60.0)) == [heatsink_adc(60.0)] * 2


def test_device_takes_a_heatsink_temperature_and_refuses_unknown_options(b2500_image):
    from marsemu.plant.b2500 import B2500
    kw = {"control_kwargs": {"profile": "b2500-v3"}, "stage": None, "parallel": False}   # as the shared CLI passes them
    assert B2500(b2500_image, heatsink_c=60.0, **kw).plant.heatsinks == (60.0, 60.0)
    assert B2500(b2500_image, pack=pack(ambient_c=-5.0), **kw).plant.heatsinks == (-5.0, -5.0)
    with pytest.raises(TypeError, match="heatsink"):
        B2500(b2500_image, heatsink=60.0, **kw)


@pytest.fixture
def b2500_file(b2500_image, tmp_path, monkeypatch):
    """The synthetic image as a file, recognised as a B2500 without its strings."""
    import marsemu.emulator as emulator
    monkeypatch.setattr(emulator, "detect", lambda image, path="": emulator.PROFILES["b2500-v3"])
    f = tmp_path / "fw.bin"
    f.write_bytes(b2500_image)
    return str(f)


def run_cli(monkeypatch, *argv):
    """``marsemu b2500 ...``; returns the device it built."""
    from marsemu import cli
    from marsemu.plant import b2500
    made = []

    class Spy(b2500.B2500):
        def __init__(self, *a, **kw):
            super().__init__(*a, **kw)
            made.append(self)
    monkeypatch.setattr(b2500, "B2500", Spy)
    assert not cli.main(["b2500", *argv, "--http-port", "0", "--no-setup"])
    return made[-1]


def test_cli_temperature_reaches_the_heatsinks(b2500_file, monkeypatch):
    from marsemu.plant.b2500 import heatsink_adc
    d = run_cli(monkeypatch, b2500_file, "--temp", "45", "-t", "0.1")
    assert d.plant._sample("ADC2", 8) == heatsink_adc(45.0)


def test_dashboard_starts_with_its_ambient_at_the_heatsinks(b2500_file):
    from marsemu.ui.session import B2500Session
    s = B2500Session(b2500_file, ambient_c=40.0)
    try:
        assert s.plant.heatsinks == (43.0, 43.0) and s.snapshot["heatsink"] == 43.0
    finally:
        s.stop()


# -- extension packs at their own limits
def test_an_empty_extension_pack_never_discharges(b2500_bench):
    b = b2500_bench(pack=pack(0.8), extension_packs=[pack(0.0), pack(0.5)])
    b.output_ma(5000)
    b.pins(14, 15)
    empty, half = b.plant.ext_packs
    b.run(60)
    assert empty.current_a == 0 and empty.discharged_ah == 0 and b.plant.status()["ext"][0]["fets"] == 2
    assert b.pack.current_a == pytest.approx(half.current_a, rel=0.02) and half.current_a < -5
    assert b.pack_power() == pytest.approx(b.bus_power(), rel=0.01)
    b.pins(6)                                         # it still takes charge, and comes back
    b.plant.set_pv([1200, 0])
    b.run(600)
    assert empty.current_a > 5 and b.plant.status()["ext"][0]["fets"] == 3


def test_a_full_extension_pack_leaves_the_charge_to_the_others(b2500_bench):
    b = b2500_bench(pack=pack(0.5), extension_packs=[pack(1.0, 10.0)], pv=[600, 0])
    b.pins(6)
    b.run(300)
    full = b.plant.ext_packs[0]
    assert full.current_a == 0 and full.max_cell_v() < 3.7 and b.plant.status()["ext"][0]["fets"] == 1
    assert b.pack_power() == pytest.approx(b.bus_power(), rel=0.01)


def test_all_packs_empty_deliver_nothing(b2500_bench):
    b = b2500_bench(pack=pack(0.0, 1.0), extension_packs=[pack(0.0, 1.0)])
    b.output_ma(5000)
    b.pins(14, 15)
    b.run(100)
    st = b.plant.status()
    assert st["out_w"] == [0, 0] and st["i_a"] == 0 and st["ext"][0]["i_a"] == 0


def test_an_extension_pack_reports_what_it_allows(b2500_bench):
    from marsemu.b2500bus import decode_stream, link_reply
    b = b2500_bench(extension_packs=[pack(0.0)])
    x, sent = b.plant.ext[0], []
    x.uart.inject = sent.append
    x._reply()
    x._link(bytes.fromhex("73000a3600010111005e"))
    assert decode_stream(sent[0])[0]["pack"] == 1 and sent[0][84] == 0x02, "charge only"
    assert sent[1][6] == 0x02 and link_reply(bytes.fromhex("73000a3600010111005e"), 0)[6] == 0x03


# -- a second run on the same state directory
@pytest.mark.parametrize("complement", [False, True])
@pytest.mark.parametrize("profile", ["b2500-v1", "b2500-v3"])
def test_soc_goes_into_the_record_a_firmware_left(profile, complement):
    import struct
    from types import SimpleNamespace

    from marsemu.core.machine import Machine
    from marsemu.periph import n32g45x
    from marsemu.profiles import set_b2500_soc
    size, marker = (0x3C, 0x5A) if profile == "b2500-v1" else (0x58, 0x68)
    rec = bytearray(range(1, size + 1))
    rec[:2], rec[0x12], rec[0x14] = bytes([marker, 0]), 0x40, 80

    def checksum(data):
        total = sum(struct.unpack("<%dH" % (size // 2), data[:size]))
        return struct.pack("<I", (~total if complement else total) & 0xFFFFFFFF)
    m = Machine()
    n32g45x.build(m, uid=b"\0" * 12, flash_kb=256)
    emu = SimpleNamespace(machine=m, profile=SimpleNamespace(name=profile))
    assert not set_b2500_soc(emu, 30), "erased page"
    m.load_flash(bytes(rec) + checksum(rec), 0x3F000)
    assert set_b2500_soc(emu, 30)
    got = bytes(m.read(0x0803F000, size + 4))
    assert got[0x14] == 30 and got[0x12] == (1 if profile == "b2500-v1" else 0x41) and got[size:] == checksum(got)
    assert [k for k in range(size) if got[k] != rec[k]] == [0x12, 0x14]
    m.load_flash(bytes(rec) + b"\1\2\3\4", 0x3F000)
    assert not set_b2500_soc(emu, 30), "a record with a wrong sum is left alone"


def test_a_second_run_goes_on_with_the_packs_of_the_first(b2500_image, tmp_path):
    from marsemu.plant.b2500 import B2500
    kw = {"control_kwargs": {"profile": "b2500-v3", "state_dir": str(tmp_path)}}
    soc_byte = lambda d: d.control.machine.read(0x0803F000 + 0x14, 1)[0]
    d = B2500(b2500_image, pack=pack(0.8, spread=0.02, temp_c=33.0), extension_packs=[pack(0.6)], **kw)
    assert soc_byte(d) == 80
    d.pack.step(3600.0, -25.0)                        # half the capacity, while the record stays as it is
    d.close()
    cells = [(c.soc, c.v_rc) for c in d.pack.cells]
    d = B2500(b2500_image, extension_packs=1, **kw)
    assert [(c.soc, c.v_rc) for c in d.pack.cells] == cells and d.pack.temp_c == pytest.approx(33, abs=1)
    assert d.pack.soc == pytest.approx(0.3) and soc_byte(d) == 30, "firmware and pack agree"
    assert d.plant.ext_packs[0].soc == pytest.approx(0.6) and d.pack.discharged_ah == pytest.approx(25)
    d.close()
    d = B2500(b2500_image, pack=pack(0.9), **kw)      # a pack of one's own counts
    assert d.pack.soc == pytest.approx(0.9) and soc_byte(d) == 90
    d.close()
    (tmp_path / "packs.json").write_text('{"packs": [{"cells": []}]}')
    d = B2500(b2500_image, **kw)                      # damaged: as without one
    assert d.pack.soc == 0.5 and soc_byte(d) == 50


def test_cli_and_dashboard_resume_unless_a_soc_is_given(b2500_file, monkeypatch, tmp_path):
    from marsemu.ui.session import B2500Session
    state = str(tmp_path / "state")
    cli = lambda *a: run_cli(monkeypatch, b2500_file, "--state-dir", state, "-t", "0.1", *a).pack
    assert cli("--soc", "80").soc == pytest.approx(0.8, abs=1e-3)
    assert cli().soc == pytest.approx(0.8, abs=1e-3)
    assert cli("--temp", "-5").temp_c == pytest.approx(-5, abs=0.1)
    assert cli("--soc", "30").soc == pytest.approx(0.3, abs=1e-3)
    for kw, soc in (({}, 0.3), ({"soc": 70}, 0.7), ({"soc": 20, "resume": True}, 0.7)):
        s = B2500Session(b2500_file, state_dir=state, **kw)
        s.stop()
        assert s.pack.soc == pytest.approx(soc, abs=1e-3), kw


def test_dashboard_server_resumes_by_default(monkeypatch, tmp_path):
    from marsemu.ui import server
    made = []

    class Fake:
        def __init__(self, path, **kw):
            made.append(kw)
        start = stop = lambda self: None
    monkeypatch.setitem(server.SESSION_TYPES, "b2500-v3", Fake)
    app = server.UiApp(str(tmp_path), defaults={"soc": 60.0})
    monkeypatch.setattr(app, "images", lambda: [{"name": "x.bin", "supported": True, "profile": "b2500-v3"}])
    app.start({"image": "x.bin"})
    app.start({"image": "x.bin", "soc": 20})
    assert [(k["soc"], k["resume"]) for k in made] == [(60.0, True), (20.0, False)]


# -- faults
ALL_ADC = [*HMA_LAYOUT, "heatsink0", "heatsink1"]


@pytest.mark.parametrize("name", ALL_ADC)
def test_an_adc_signal_can_be_overridden(b2500_bench, name):
    b = b2500_bench(pv=[300, 200])
    b.pins(6, 7)
    b.run(1)
    p = b.plant
    pin, before = p.adc_layout[name], dict(p.adc)
    p.override(name, 1800)
    b.run(0.1)
    assert p._sample(*pin) == 1800 and {k: v for k, v in p.adc.items() if k != pin} == pytest.approx(
        {k: v for k, v in before.items() if k != pin}, abs=2)
    p.override(name)
    assert p._sample(*pin) == pytest.approx(before[pin], abs=2)


def test_front_end_measurements_can_be_overridden(b2500_bench):
    b = b2500_bench(pack=pack(0.5), pv=[300, 0])
    b.pins(6)
    b.afe_write(0x40, 0x78)                           # with the CADC
    b.run(1)
    word = lambda reg: int.from_bytes(bytes(b.afe_read(reg, 2)), "big", signed=True)
    healthy = [word(r) for r in (CELL1 + 4, 0x46, 0x48, 0x6E)]
    for name, value in (("cell3", 2000), ("ntc1", "open"), ("ntc2", "short"), ("current", -10)):
        b.plant.override(name, value)
    b.run(0.3)                                        # until the CADC's next conversion
    assert word(CELL1 + 4) * 5 / 32 == pytest.approx(2000, abs=0.2)
    assert word(0x46) > 32700 and word(0x48) == 0
    assert 200 * word(0x6E) / 21470 / RSENSE_OHM / 1000 == pytest.approx(-10, abs=0.02)
    assert b.pack.min_cell_v() > 3.2 and b.pack.current_a > 5, "the pack itself is fine"
    assert b.plant.status()["faults"] == {"cell3": 2000, "ntc1": "open", "ntc2": "short", "current": -10}
    for name in list(b.plant.overrides):
        b.plant.override(name, "clear")
    b.run(0.3)
    assert [word(r) for r in (CELL1 + 4, 0x46, 0x48, 0x6E)] == pytest.approx(healthy, abs=5)
    assert "faults" not in b.plant.status()


def test_the_front_end_can_be_silent_or_garbled(b2500_bench):
    from marsemu.periph.sh36735 import crc8_07
    b = b2500_bench()
    i2c = b.emu.machine.bus.get("I2C2")

    def acknowledged():
        i2c.write32(0x00, 0x101)
        i2c.write32(0x10, 0x34)
        failed = bool(i2c.read32(0x14) & 0x400)       # acknowledge failure
        i2c.write32(0x14, 0)
        i2c.write32(0x00, 0x201)
        return not failed
    assert acknowledged()
    b.plant.override("afe", "nack")
    assert not acknowledged()
    b.plant.override("afe", None)
    assert acknowledged()
    b.plant.override("afe", "nack")                   # a driver that gives up without a STOP and starts over
    i2c.write32(0x00, 0x101)
    i2c.write32(0x10, 0x34)
    assert i2c.read32(0x18) & 2
    i2c.write32(0x00, 0x400)
    i2c.write32(0x00, 0x401)
    assert not i2c.read32(0x18) & 3 and not i2c.read32(0x14), "bus free again"
    b.plant.override("afe", None)
    assert acknowledged()

    def crc_ok():
        b.afe.start(False)
        for x in (CELL1, 2):
            b.afe.write(x)
        b.afe.start(True)
        d = [b.afe.read() for _ in range(3)]
        return crc8_07([0x34, CELL1, 2, 0x35] + d[:2]) == d[2]
    assert crc_ok()
    b.plant.override("afe", "bad_crc")
    assert not crc_ok()


def test_extension_packs_and_inverters_can_be_unplugged(b2500_bench):
    b = b2500_bench(extension_packs=[pack()])
    b.output_ma(5000)
    b.pins(14, 15)
    b.run(60)
    x, sent = b.plant.ext[0], []
    x.uart.inject = sent.append
    assert x.pack.current_a < -5 and b.plant.out[0].power > 200
    b.plant.override("ext1", "off")
    b.run(1)
    x._reply()
    x._link(bytes.fromhex("73000a3600010111005e"))
    assert x.pack.current_a == 0 and not sent
    assert b.pack_power() == pytest.approx(b.bus_power(), rel=0.02), "the main pack carries it all"
    b.plant.override("inverter1", True)
    b.run(1)
    assert b.plant.out[0].power == 0 and b.plant.out[0].v == 60 and b.plant.out[1].power > 200
    b.plant.override("ext1", False)
    b.plant.override("inverter1")
    b.run(60)
    x._reply()
    assert x.pack.current_a < -5 and len(sent) == 1 and b.plant.out[0].power > 200


@pytest.mark.parametrize("name,value", [("cell15", 3000), ("cell1", "nack"), ("cell1", True), ("cell1", 9000), ("ext1", "off"),
                                        ("afe", 5), ("pv_v0", 4096), ("ntc1", "nan"), ("current", [1]), ("ntc1", [1]), ("volts", 1)])
def test_unknown_faults_are_refused(b2500_bench, name, value):
    b = b2500_bench()
    with pytest.raises(ValueError, match=name):
        b.plant.override(name, value)
    assert not b.plant.overrides


def test_faults_from_the_command_line_and_over_http(b2500_file, monkeypatch, capsys):
    import json
    import urllib.error
    import urllib.request

    from marsemu import cli
    from marsemu.plant import venus3_cli
    servers = []
    serve = venus3_cli.serve_http
    monkeypatch.setattr(venus3_cli, "serve_http", lambda port, *a: servers.append(serve(0, *a)))
    seen = {}

    def post(body):
        url = f"http://127.0.0.1:{servers[0].server_address[1]}/fault"
        try:
            with urllib.request.urlopen(urllib.request.Request(url, json.dumps(body).encode()), timeout=5) as r:
                return r.status, json.load(r)
        except urllib.error.HTTPError as e:
            return e.code, json.load(e)
    from marsemu.plant.cosim import CoSim
    run = CoSim.run

    def spy(sim, seconds, until=None):
        plant = sim.emulators[0].machine.bus.get("ADC1").provider.__self__
        run(sim, 1.5)
        seen["during"] = dict(plant.overrides)
        run(sim, 1.0)
        seen["after"] = dict(plant.overrides)
        seen["ok"], seen["bad"], seen["list"] = post({"cell2": 2500, "current": None}), post({"cell2": 1, "volts": 1}), post([1])
        run(sim, 0.1)
        seen["http"] = dict(plant.overrides)
    monkeypatch.setattr(CoSim, "run", spy)
    argv = ["b2500", b2500_file, "--no-setup", "--lenient", "-t", "3"]
    try:
        assert not cli.main([*argv, "--http-port", "1", "--fault", "1:cell1=2000", "--fault", "2:cell1=clear",
                             "--fault", "2:current=3"])
    finally:
        for s in servers:
            s.shutdown()
            s.server_close()
    assert seen["during"] == {"cell1": 2000} and seen["after"] == {"current": 3}
    assert seen["ok"] == (200, {"faults": {"cell2": 2500}}) and seen["http"] == {"cell2": 2500}, "a bad request changes nothing"
    assert seen["bad"][0] == 400 and "volts" in seen["bad"][1]["error"] and seen["list"][0] == 400
    assert cli.main([*argv, "--http-port", "0", "--fault", "1:volts=3"]) == 2
    assert "unknown fault 'volts'" in capsys.readouterr().err
    with pytest.raises(SystemExit):
        cli.main([*argv, "--fault", "cell1=3"])


def test_dashboard_takes_the_same_faults(b2500_file):
    from marsemu.ui.session import B2500Session
    s = B2500Session(b2500_file)
    try:
        s._apply({"op": "fault", "name": "afe", "on": True})
        s._apply({"op": "fault", "name": "cell1", "value": 2000})
        s._take_snapshot()
        assert s.plant.afe.fail == "nack" and s.snapshot["overrides"] == {"afe": "nack", "cell1": 2000}
        s._apply({"op": "fault", "name": "afe", "on": False})
        assert s.plant.afe.fail is None
        with pytest.raises(ValueError):
            s._apply({"op": "fault", "name": "nothing", "on": True})
        s._apply({"op": "fault", "name": "wifi", "on": True})
        assert s.faults["wifi"] and "wifi" not in s.plant.overrides
    finally:
        s.stop()


# -- status()
def test_status_tells_what_is_switched_on_and_what_the_firmware_reads(b2500_bench):
    b = b2500_bench(pack=pack(0.5, spread=0.1), pv=[300, 200], heatsink_c=(40.0, 30.0))
    b.output_ma(5)                                    # on, with a reference of next to nothing
    b.pins(6, 15)
    b.afe_write(0x00, 0x1E)
    b.afe_write(0x41, 0x20)                           # the MCU balances cell 14
    b.run(20)
    p, st = b.plant, b.plant.status()
    assert st["pv_on"] == [True, False] and st["out_on"] == [True, False]
    assert st["out_w"][0] < 1 and st["out_w"][1] == 0
    assert st["pv_a"][0] * st["pv_v"][0] == pytest.approx(st["pv_w"][0], abs=0.5) and st["pv_a"][1] == 0
    assert st["out_a"][0] == pytest.approx(p.out[0].i, abs=1e-3)
    assert st["cells_mv"] == pytest.approx([v * 1000 for v in b.pack.cell_voltages], abs=0.1)
    assert st["heatsink_c"] == [40, 30]
    assert st["afe"] == {"bstatus": b.afe_read(0x43, 3), "balance": 1 << 13, "bad_crc": 0}
    assert st["afe"]["bstatus"][2] & 0x80, "charging"
    for sig, where in st["adc_layout"].items():
        adc, ch = where.split(":")
        assert st["adc"][sig] == p._sample(adc, int(ch))
    assert set(st["adc"]) == {*HMA_LAYOUT, "heatsink0", "heatsink1"}


def test_v1_status_and_dashboard_show_which_outputs_are_on(b2500_bench):
    b = b2500_bench("b2500-v1", pv=[0, 300])
    b.pins(15)
    b.run(1)
    st = b.plant.status()
    assert st["out_on"] == [True, False] and st["out_w"] == [0, 0], "the inverter has not started"
    assert "out_v0" not in st["adc"] and st["adc_layout"]["out_i0"] == "ADC1:1"
    b.pins(12)
    b.run(60)
    st = b.plant.status()
    assert st["out_on"] == [False, True] and st["pv_on"] == [False, False]
    assert st["pv_a"][1] == st["out_a"][1] > 5


def test_dashboard_snapshot_agrees_with_status(b2500_file):
    from marsemu.ui.session import B2500Session
    s = B2500Session(b2500_file, extension_packs=1)
    try:
        s.dev.run(0.5)
        s._take_snapshot()
        snap, st = s.snapshot, s.plant.status()
        for key, names in (("pv", ("w", "v", "a", "on")), ("out", ("w", "v", "a", "on"))):
            for n in names:
                assert [x[n] for x in snap[key]] == st[f"{key}_{n}"], (key, n)
        assert snap["pack"]["cells"] == st["cells_mv"] and snap["afe"]["bstatus"] == st["afe"]["bstatus"]
        assert snap["heatsink"] == max(st["heatsink_c"]) and snap["ext"][0]["soc"] == st["ext"][0]["soc"]
        assert sorted(snap["mcu"]["adc"].values()) == sorted(st["adc"].values())
    finally:
        s.stop()


def test_ambient_reaches_the_extension_packs(b2500_file, monkeypatch):
    from marsemu.ui.session import B2500Session
    d = run_cli(monkeypatch, b2500_file, "-t", "0.1", "--temp", "-5", "--extension-packs", "2")
    assert [q.ambient_c for q in d.plant.ext_packs] == [-5, -5]
    s = B2500Session(b2500_file, ambient_c=10.0, extension_packs=1)
    try:
        assert s.plant.ext_packs[0].ambient_c == 10.0
    finally:
        s.stop()


def test_over_temperature_fault_ends_with_the_run(b2500_file, tmp_path):
    from marsemu.ui.session import B2500Session
    s = B2500Session(b2500_file, state_dir=str(tmp_path), ambient_c=22.0)
    s.faults["heat"] = True
    s.pack.temp_c = 75.0
    s.stop()
    s = B2500Session(b2500_file, state_dir=str(tmp_path), ambient_c=22.0)
    s.stop()
    assert s.pack.temp_c == pytest.approx(22.0, abs=0.5)


def test_a_lone_output_gets_all_the_pv_leaves(b2500_bench):
    """Without a pack to discharge, for either output alone, and an even share for both."""
    def power(pins, ma=8000):
        b = b2500_bench(pv=[300, 0])
        b.output_ma(ma)
        b.plant._packs = lambda charge: []
        b.pins(6, *pins)
        b.run(60)
        return [o.power for o in b.plant.out]
    first, second = power([15]), power([14])
    assert first[0] == pytest.approx(second[1], rel=0.02) and first[0] > 250
    both = power([14, 15])
    assert both[0] == pytest.approx(both[1], rel=0.05) and sum(both) == pytest.approx(first[0], rel=0.05)


def test_a_huge_fault_value_is_refused(b2500_bench):
    with pytest.raises(ValueError, match="cell1"):
        b2500_bench().plant.override("cell1", 10 ** 400)


def test_a_failed_save_keeps_the_last_state_and_the_flash(b2500_file, tmp_path, monkeypatch):
    from marsemu.plant import b2500 as mod
    from marsemu.plant.b2500 import B2500
    kw = {"control_kwargs": {"profile": "b2500-v3", "state_dir": str(tmp_path)}}
    d = B2500(b2500_file, pack=pack(0.3), **kw)
    d.close()
    before = (tmp_path / "packs.json").read_text()
    (tmp_path / "flash.bin").unlink()

    def full(obj, f, **k):
        f.write("{")
        raise OSError("disk full")
    monkeypatch.setattr(mod, "json", type("J", (), {"dump": staticmethod(full), "load": staticmethod(mod.json.load)}))
    d = B2500(b2500_file, **kw)
    with pytest.raises(OSError, match="disk full"):
        d.close()
    assert (tmp_path / "packs.json").read_text() == before and (tmp_path / "flash.bin").exists()


def test_a_start_waits_for_the_run_before_to_be_saved(monkeypatch, tmp_path):
    import threading
    import time
    from marsemu.ui import server
    log = []

    class Fake:
        def __init__(self, path, **kw):
            log.append("load")
        start = lambda self: None

        def stop(self):
            log.append("saving")
            time.sleep(0.2)
            log.append("saved")
    monkeypatch.setitem(server.SESSION_TYPES, "b2500-v3", Fake)
    app = server.UiApp(str(tmp_path))
    monkeypatch.setattr(app, "images", lambda: [{"name": "x.bin", "supported": True, "profile": "b2500-v3"}])
    app.start({"image": "x.bin"})
    t = threading.Thread(target=app.stop)
    t.start()
    time.sleep(0.05)
    app.start({"image": "x.bin"})
    t.join()
    assert log == ["load", "saving", "saved", "load"]


@pytest.mark.parametrize("profile", ["b2500-v1", "b2500-v3"])
def test_an_output_without_a_load_keeps_its_voltage_beside_one_that_takes_all(b2500_bench, profile):
    b = b2500_bench(profile, pv=[300, 0])
    b.output_ma(8000)
    b.plant._packs = lambda charge: []
    b.plant.override("inverter2", "off")
    b.pins(6, 14, 15)
    b.run(60)
    first, second = (b.plant.out[::-1] if b.plant.out[0].power == 0 else b.plant.out)
    assert first.power > 200 and second.power == 0 and second.v > 40


def test_pa8_switches_the_front_ends_programming_voltage(b2500_bench):
    b = b2500_bench()
    port = b.emu.machine.bus.get("GPIOA")
    port.write32(0x04, 0x88888883)                    # PA8 an output
    assert not b.afe.vpro
    port.write32(0x10, 1 << 8)
    assert b.afe.vpro
    b.afe_write(0x06, 100)
    port.write32(0x04, 0x88888888)                    # and an input again, as after a reset
    assert not b.afe.vpro
    b.afe_write(0x01, 0x12)
    assert b.afe.regs[1] == 0x12
    b.afe.soft_reset()
    assert b.afe.regs[6] == 100 and b.afe.regs[1] == 0


def test_the_front_ends_eeprom_is_kept_in_the_state_dir(b2500_file, tmp_path):
    from marsemu import B2500
    from marsemu.periph.sh36735 import crc8_07
    kw = {"control_kwargs": {"profile": "b2500-v3", "state_dir": str(tmp_path), "strict": False}}
    for value in (100, 101):
        b = B2500(b2500_file, **kw)
        try:
            afe = b.plant.afe
            assert value == 100 or afe.regs[6] == 100
            afe.start(False)
            assert all([afe.write(x) for x in (6, value, crc8_07([0x34, 6, value]))])
            b.control.save_state()
        finally:
            b.close()


def test_the_firmware_reads_what_the_last_conversion_left(b2500_bench):
    b = b2500_bench(pack=pack(0.5))
    b.run(1)
    old = b.afe_read(CELL1, 2)
    for c in b.pack.cells:
        c.soc = 0.9
    assert b.afe_read(0x71, 1)[0] & 0x10 and b.afe_read(CELL1, 2) == old
    assert not b.afe_read(0x71, 1)[0] & 0x10, "the flag comes with the next conversion"
    b.run(0.2)
    assert b.afe_read(0x71, 1)[0] & 0x10 and b.afe_read(CELL1, 2) != old


def test_direct_solar_switches(b2500_bench):
    b = b2500_bench(pv=[300, 180], direct_pv=True)
    b.pins(13, 12)
    b.run(60)
    s = b.plant.status()
    assert s["direct_on"] == [True, True]
    assert s["direct_w"] == pytest.approx([300, 180], abs=6)
    assert s["pv_w"] == s["direct_w"]
    assert s["out_w"] == [0, 0]
    assert all(i > 0 for i in s["pv_a"])
    for k, path in enumerate(b.plant.direct):
        assert s["adc"][f"pv_v{k}"] == s["adc"][f"out_v{k}"] == v_to_adc(path.v)
        assert s["adc"][f"pv_i{k}"] == pv_i_to_adc(path.i) and s["adc"][f"out_i{k}"] == out_i_to_adc(path.i) > 0
    assert s["ac_w"] == pytest.approx(sum(s["direct_w"]) * 0.955, abs=1)
    assert b.pack_power() == pytest.approx(-4, abs=0.1)
    b.pins(6, 12)
    b.run(5)
    assert b.plant.status()["direct_w"] == pytest.approx([0, 180], abs=6)
    assert b.pack_power() == pytest.approx(300 * 0.97 - 4, abs=2)
    b.pins()
    b.run(2)
    assert b.plant.status()["direct_w"] == [0, 0]
    assert b.plant.ac_power == 0


def test_direct_solar_opt_in_and_conflict(b2500_bench):
    assert "direct_on" not in b2500_bench().plant.status()
    b = b2500_bench(direct_pv=True)
    p = b.plant
    p.m.strict = True
    from marsemu.core.strict import ClockGate
    p.m.bus.gate = ClockGate(p.m)
    p.gpiob.regs.update({0: 0x33333333, 4: 0x33333333})
    b.pins(13, 15, 7, 12)
    b.run(0.1)
    for k in (1, 2):
        assert f"PV{k} direct switch and converter both on" in str(p.m.violations())


def test_an_output_starts_afresh_after_pass_through(b2500_bench):
    b = b2500_bench(pv=[300, 0], direct_pv=True)
    b.output_ma(8000)
    b.pins(15)
    b.run(60)
    assert b.plant.out[0].power > 100
    b.pins(13)
    b.run(5)
    b.pins(15)
    b.run(5)
    assert b.plant.out[0].enabled and b.plant.out[0].power == 0, "the inverter waits before it draws power"
    b.run(60)
    assert b.plant.out[0].power > 100


def test_strict_mode_tells_that_pass_through_is_not_modelled(b2500_bench):
    from marsemu.core.strict import ClockGate
    b = b2500_bench()
    m = b.plant.m
    m.strict = True
    m.bus.gate = ClockGate(m)
    b.plant.gpiob.regs.update({0: 0x33333333, 4: 0x33333333})
    b.pins(12)
    b.run(0.1)
    assert [(v["note"], "PV2 straight to output 2" in v["text"]) for v in m.violations()] == [(True, True)]


def test_direct_solar_inverter_pairing_and_handoff(b2500_bench):
    # PB13 feeds the same inverter as PB15, output 1. PB14 remains independent.
    b = b2500_bench(pv=[300, 180], inverter_w=[240, 90], direct_pv=True)
    b.pins(13, 12)
    b.run(60)
    p = b.plant
    assert p.status()["direct_w"] == pytest.approx([240, 90], abs=1)
    p.override("inverter1", "off")
    b.run(1)
    assert p.status()["direct_w"] == pytest.approx([0, 90], abs=1)
    assert p.pv[0].v == p.arrays[0].voc
    p.override("inverter1")
    b.output_ma(8000)
    b.pins(13, 14)
    b.run(60)
    s = p.status()
    assert s["direct_w"] == pytest.approx([240, 0], abs=1)
    assert s["out_w"] == pytest.approx([0, 90], abs=1)
    assert s["ac_w"] == pytest.approx(330 * 0.955, abs=1)
    b.pins(14, 15)
    b.run(60)
    s = p.status()
    assert s["direct_w"] == [0, 0]
    assert s["out_w"] == pytest.approx([240, 90], abs=1)


def test_direct_solar_dark_panel(b2500_bench):
    b = b2500_bench(pv=[0, 180], direct_pv=True)
    b.pins(13, 12)
    b.run(60)
    assert b.plant.status()["direct_on"] == [True, True]
    assert b.plant.status()["direct_w"] == pytest.approx([0, 180], abs=6)
    b.plant.set_pv([300, 0])
    b.run(60)
    assert b.plant.status()["direct_w"] == pytest.approx([300, 0], abs=6)
    assert b.plant.ac_power == pytest.approx(300 * 0.955, abs=6)
    assert b.pack_power() == pytest.approx(-4, abs=0.1)


def test_direct_solar_low_power_restart(b2500_bench):
    b = b2500_bench(pv=[4, 180], direct_pv=True)
    b.pins(13, 12)
    b.run(30)  # both trackers have finished their initial sweep
    weak, strong = b.plant.direct
    assert 0 < weak.power < weak.inv.drop_w
    samples = []
    for _ in range(40):
        b.run(1)
        assert weak.enabled and strong.power > 170
        samples.append(weak.power)
    # The inverter stops drawing, waits through startup, then sweeps again.
    assert samples.count(0) >= int(weak.inv.start_s) - 1
    assert max(samples[samples.index(0):]) > 3


def test_v1_pass_through_keeps_drawing_at_low_power(b2500_bench):
    b = b2500_bench("b2500-v1", pv=[0, 4])
    b.pins(12)
    b.run(30)
    for _ in range(40):
        b.run(1)
        assert b.plant.out[1].power > 3


def test_direct_solar_skipped_stage_reserves_no_bus_power(b2500_bench):
    b = b2500_bench(pv=[180, 300], direct_pv=True)
    b.afe_write(0x40, 0x10)  # allow charging only
    b.output_ma(8000)
    b.pins(13, 7, 14)
    b.run(60)
    p = b.plant
    output = p.out[1].power
    assert output > 270
    # In non-strict mode PB13 still takes precedence if PB15 is also high.
    b.pins(13, 7, 14, 15)
    b.run(5)
    assert p.out[0].enabled and p.out[0].power == 0
    assert p.out[1].power == pytest.approx(output, abs=1)
    assert b.pack_power() == pytest.approx(0, abs=0.1)


# -- the board
def board_emu(profile="b2500-v3", family="HMA", **kw):
    m = Machine()
    n32g45x.build(m, uid=b"\0" * 12, flash_kb=256)
    return SimpleNamespace(machine=m, base=0x08000000, image=family.encode() * 20, persist=[],
                           profile=SimpleNamespace(name=profile, device_type="HMB-1" if profile == "b2500-v1" else "HMA-1"), **kw)


@pytest.fixture
def family_in_image(monkeypatch):
    monkeypatch.setattr("marsemu.analysis.b2500.board_family", lambda image, base=0: {b"HMA": "HMA", b"HMJ": "HMJ"}.get(image[:3]))


@pytest.mark.parametrize("profile,family,device_type,board", [
    ("b2500-v3", "HMA", None, "HMA"), ("b2500-v3", "HMJ", None, "HMJ"), ("b2500-v1", "HMB", None, "HMB"),
    ("b2500-v3", "HMJ", "HMA-1", "HMA"), ("b2500-v3", "HMA", "HMJ-2", "HMJ"), ("b2500-v2", "HMA", "HMB-1", "HMB"),
    ("b2500-v3", "HMA", "HMK-3", "HMA"), ("b2500-v1", "HMB", "HMD-1", "HMB")])
def test_the_device_type_decides_the_board(family_in_image, caplog, profile, family, device_type, board):
    p = B2500Plant(board_emu(profile, family, device_type=device_type))
    assert p.board == p.status()["board"] == board and p.v1 == (board == "HMB")
    assert (p.clock_chip is None) == (board == "HMB")
    assert ("wrong pins" in caplog.text) == (board != family)


def test_an_hmj_board_has_pv2_where_an_hma_has_its_outputs(family_in_image):
    for device_type, pv2, out1 in (("HMA-1", ("ADC2", 5), ("ADC1", 1)), ("HMJ-2", ("ADC1", 2), ("ADC2", 5))):
        p = B2500Plant(board_emu(device_type=device_type))
        p.override("pv_v1", 1234)
        p.override("out_i0", 567)
        assert p._sample(*pv2) == 1234 and p._sample(*out1) == 567


def test_a_device_keeps_its_board_whatever_runs_on_it(family_in_image, caplog, tmp_path):
    def start(family, **kw):
        emu = board_emu(family=family, state_dir=str(tmp_path), **kw)
        p = B2500Plant(emu)
        for x in emu.persist:
            x.save()
        return p.board

    assert start("HMA") == "HMA" and not [r for r in caplog.records if "board" in r.message]
    assert start("HMJ") == "HMA" and "is for an HMJ board, but this is an HMA" in caplog.text
    assert start("HMJ", device_type="HMJ-2") == "HMA" and "--device-type HMJ-2 is for a new device" in caplog.text
    (tmp_path / "board.json").write_text('{"board": []}')
    assert start("HMA") == "HMA" and "ignoring" in caplog.text


@pytest.mark.parametrize("told", [None, "HMA-1"])
def test_an_image_that_reads_no_signals_leaves_the_board_open(family_in_image, caplog, tmp_path, told):
    """V221.1 (also HMJ V101) only replaces the bootloader: the application that follows tells the board."""
    emu = board_emu(family="???", state_dir=str(tmp_path), device_type=told, program_hooks=[])
    p = B2500Plant(emu)
    p.override("pv_v1", 1234)
    assert p.board == "HMA" and ("does not tell" in caplog.text) == (not told)
    [store] = [x for x in emu.persist if isinstance(x, BoardStore)]
    store.save()
    assert (tmp_path / "board.json").exists() == bool(told)
    emu.image = b"HMJ" * 20
    emu.program_hooks[0]()
    p._refresh_adc()
    store.save()
    assert p.board == store.load() == ("HMA" if told else "HMJ")
    assert p._sample(*(("ADC2", 5) if told else ("ADC1", 2))) == 1234
    assert ("wrong pins" in caplog.text) == bool(told)


@pytest.mark.parametrize("resume,soc", [(True, 30), (False, 60)])
def test_a_device_goes_on_from_the_soc_the_firmware_stored(family_in_image, tmp_path, resume, soc):
    from marsemu.profiles import HMA_RECORD_FLAGS, HMA_RECORD_MARKER, HMA_RECORD_PAGE, HMA_RECORD_SIZE, HMA_RECORD_SOC
    from marsemu.profiles import write_v1_record
    PackStore(str(tmp_path / "packs.json"), [pack(0.4)]).save()
    emu = board_emu(state_dir=str(tmp_path))
    cfg = bytearray(HMA_RECORD_SIZE + 4)
    cfg[0:2] = HMA_RECORD_MARKER.to_bytes(2, "little")
    cfg[HMA_RECORD_FLAGS], cfg[HMA_RECORD_SOC] = 1, 30
    write_v1_record(emu, cfg, (HMA_RECORD_PAGE, HMA_RECORD_SIZE, False))
    p = B2500Plant(emu, pack(0.6), resume=resume)
    assert p.pack.soc == pytest.approx(0.4 if resume else 0.6)
    assert emu.machine.read(HMA_RECORD_PAGE + HMA_RECORD_SOC, 1)[0] == soc
