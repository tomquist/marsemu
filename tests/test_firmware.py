"""Boot real firmware images to the cloud-connected state.

These take 30-120 s each and need the images, so they only run with
``pytest -m firmware`` (or ``-m firmware -k b2500``).
"""
import glob
import os
import struct

import pytest

from marsemu.emulator import Emulator

#: firmware images laid out as <device type>/<version>/<file>.bin, e.g. HMA-1/V232/....bin
FW = os.environ.get("MARSEMU_FIRMWARE", "firmware")
#: a firmware archive with the Venus E 3.0/D/A control and BMS images and the CT00x
#: (e.g. sphings79/marstek-firmware-archiv's firmwares directory)
EXTRA = os.environ.get("MARSEMU_ARCHIVE", "")

CASES = [
    # (id, glob, virtual seconds budget); a Jupiter tries its Wi-Fi again only after about 90 s
    ("b2500-v2-HMA-V232", f"{FW}/HMA-1/V232/*.bin", 40),
    ("b2500-v2-HMA-V255", f"{FW}/HMA-1/V255/*V255.2.bin", 40),
    ("b2500-v1-HMB-V144", f"{FW}/HMB-1/V144/*.bin", 40),
    ("b2500-HMJ-V118", f"{FW}/HMJ-2/V118/*.bin", 40),
    ("jupiter-HMN-V142", f"{FW}/HMN-1/V142/*.bin", 130),
    ("venus-HMG-V154", f"{FW}/HMG-50/V154/*.bin", 70),
]
if EXTRA:
    CASES += [
        ("venus3-VNSE3-151", f"{EXTRA}/**/VNSE3-0/Control/151/*.bin", 70),
        ("venus3-VNSE3-401", f"{EXTRA}/**/VNSE3-0/Control/401/*.bin", 70),
        ("ct002-HME4-124", f"{EXTRA}/**/HME-4/124/*.bin", 90),
        ("jupiter-JPLS-143", f"{EXTRA}/**/JPLS-8H/143/*.bin", 130),
        ("venus-mini-VNSEMINI-309", f"{EXTRA}/**/VNSEMINI-0/Control/309/*.bin", 40),
        ("hmi-HMI-1-132", f"{EXTRA}/**/HMI-1/Control/132/*.bin", 40),
    ]


@pytest.mark.firmware
@pytest.mark.parametrize("name,pattern,budget", CASES, ids=[c[0] for c in CASES])
def test_reaches_mqtt(name, pattern, budget):
    files = sorted(glob.glob(pattern, recursive=True))
    if not files:
        pytest.skip(f"firmware not available: {pattern}")
    emu = Emulator(files[0])
    subs, pubs = [], []
    emu.on("mqtt_subscribe", subs.append)
    emu.on("mqtt_publish", lambda t, p: pubs.append(t))
    emu.run(seconds=budget, until=lambda: bool(subs))
    assert subs, f"{name}: no MQTT subscription after {emu.time:.1f}s; AT tail:\n" + emu.fc41d.dump_transcript(20)
    assert emu.machine.reset_count == 1, "unexpected resets"
    topic = subs[0]
    assert "/App/" in topic and topic.endswith("/ctrl")


STRICT = [("b2500-HMJ-V110", f"{FW}/HMJ-2/V110/*.bin"), ("b2500-HMJ-V116", f"{FW}/HMJ-2/V116/*.bin"),
          ("venus-HMG-V146", f"{FW}/HMG-50/V146/*.bin"), ("venus-HMG-V154", f"{FW}/HMG-50/V154/*.bin")]
#: B2500 builds of each generation, on the strict board
STRICT_B2500 = ["HMJ-2/V110", "HMJ-2/V116", "HMA-1/V119", "HMA-1/V224", "HMA-1/V232", "HMA-1/V255", "HMB-1/V144"]
if EXTRA:
    STRICT += [(n.replace("/", "-"), f"{EXTRA}/**/{n}/*.bin") for n in (
        "HMG-50/Control/158", "HME-4/124", "HME-3/122", "VNSA-0/Control/147", "VNSE3-0/Control/401",
        "VNSEMINI-0/Control/309", "JPLS-8H/144", "VNSE3-0/BMS/115")]


def _own_race(name, v):
    """The Venus A 147 reads its I2C bus with polling in a task, and does not keep others out.  When the tick of its RTOS
    comes during a read, a task that sends some 30 characters with polling (2.7 ms at 115200 baud) goes first, and the
    last byte comes before the acknowledge is off.  Whether a tick hits a read depends on the phase of the two."""
    return name == "VNSA-0-Control-147" and v["kind"] == "i2c" and "ACKEN not cleared in time" in v["text"] \
        and v["count"] == 1


@pytest.mark.firmware
@pytest.mark.parametrize("seed", [0, 1])
@pytest.mark.parametrize("name,pattern", STRICT, ids=[c[0] for c in STRICT])
def test_shipped_firmware_passes_strict_mode(name, pattern, seed):
    """What works on real devices must not be refused; whatever the RAM holds at power-on."""
    files = sorted(glob.glob(pattern, recursive=True))
    if not files:
        pytest.skip(f"firmware not available: {pattern}")
    emu = Emulator(files[0], strict=True, strict_seed=seed)
    emu.run(seconds=20)
    assert [v for v in emu.machine.violations() if not v["note"] and not _own_race(name, v)] == []
    assert emu.machine.fault is None and emu.machine.reset_count == 1


def _found(v):
    """What strict mode refused on the boards of a closed device."""
    return [f for f in v.sim.violations() if not f["note"]]


@pytest.mark.firmware
@pytest.mark.parametrize("nth", [17, 1625])
@pytest.mark.parametrize("version", ["V110", "V116"])
def test_a_b2500_starts_again_after_the_power_went_during_a_flash_write(version, nth, tmp_path):
    files = sorted(glob.glob(f"{FW}/HMJ-2/{version}/*.bin"))
    if not files:
        pytest.skip(f"B2500 HMJ-2 {version} not available")
    # lenient with worn flash: the bootloader leaves its SysTick on, which then interrupts the application before
    # that has cleared its RAM.  With the RAM's random content of strict mode the handler writes to nowhere
    emu = Emulator(files[0], state_dir=str(tmp_path), worn_flash=nth == 17, strict=nth != 17)
    m, flash = emu.machine, emu.machine.bus.get("FLASH")
    start, ops, torn = flash._start, [], []

    def counted(*op):
        start(*op)
        ops.append(op[0])
        if len(ops) == nth:
            m.clock.after_ms(0.06, lambda: torn.append((m.power_cut(nth), m.flash_bytes())))
    flash._start = counted
    emu.run(seconds=10, until=lambda: bool(torn))
    assert torn and torn[0][0]
    emu.save_state()
    (tmp_path / "flash.bin").write_bytes(torn[0][1])
    again, subs = Emulator(files[0], state_dir=str(tmp_path)), []
    again.on("mqtt_subscribe", subs.append)
    again.run(seconds=40, until=lambda: bool(subs))
    assert subs and again.machine.fault is None and again.machine.reset_count == 1


@pytest.mark.firmware
@pytest.mark.parametrize("version", ["V110", "V116"])
def test_a_whole_b2500_passes_strict_mode(version):
    """With sun, an extension pack, and resets while it answers."""
    from marsemu import B2500
    files = sorted(glob.glob(f"{FW}/HMJ-2/{version}/*.bin"))
    if not files:
        pytest.skip(f"B2500 HMJ-2 {version} not available")
    b = B2500(files[0], pv=(300, 300), extension_packs=1, control_kwargs=dict(strict=True))
    m = b.control.machine
    sent = []
    m.bus.get("UART5").tx_listeners.append(lambda d: sent.append(d))
    try:
        b.run(20)
        for _ in range(2):
            n = len(sent)
            b.run(5, until=lambda: len(sent) > n)
            assert len(sent) > n, "the control does not talk to its pack"
            m.request_reset("SYSRESETREQ")          # the pack answers 20 ms after a request
            b.run(8)
        assert m.reset_count == 3 and sent
        assert [v for v in m.violations() if not v["note"]] == []
    finally:
        b.close()


@pytest.mark.firmware
@pytest.mark.parametrize("build", ["HMA-1/V232", "HMJ-2/V116"])
def test_a_b2500_keeps_the_time_in_its_clock_chip(build, tmp_path):
    """A new chip is set to the firmware's own first date; one that ran on is left alone."""
    import datetime as dt
    from marsemu import B2500
    files = sorted(glob.glob(f"{FW}/{build}/*.bin"))
    if not files:
        pytest.skip(f"B2500 {build} not available")
    for want in (dt.datetime(2023, 1, 1, 12), dt.datetime(2026, 8, 9, 10, 11, 12)):
        b = B2500(files[0], control_kwargs=dict(strict=True, state_dir=str(tmp_path)))
        try:
            chip = b.plant.clock_chip
            if want.year == 2026:
                assert chip.now().year == 2023, "kept"
                chip.set(want)
            b.run(4)
            assert 0 <= (chip.now() - want).total_seconds() <= 4 and chip.regs[7] == 0x80 and chip.regs[8] == 0xA5
        finally:
            b.close()


@pytest.mark.firmware
@pytest.mark.parametrize("build", STRICT_B2500)
def test_a_strict_b2500_programs_its_front_end_once(build, tmp_path):
    """The EEPROM takes the settings with VPRO on, keeps them, and the next start leaves it alone."""
    from marsemu import B2500
    files = sorted(glob.glob(f"{FW}/{build}/*.bin"))
    if not files:
        pytest.skip(f"B2500 {build} not available")
    for wrote in (True, False):
        b = B2500(files[0], control_kwargs=dict(strict=True, state_dir=str(tmp_path)))
        try:
            b.run(12)
            afe, m = b.plant.afe, b.control.machine
            assert afe.wear == [1] * 0x19 and any(r > 1 for r in afe.writes if r < 0x19) == wrote
            assert afe.regs[:0x1A] == afe.eeprom and not afe.eeprom[1] & 0x10 and afe.fets() == 3
            assert [v for v in m.violations() if not v["note"]] == []
        finally:
            b.close()


@pytest.mark.firmware
def test_venus_mini_answers_a_two_digit_command():
    """The Venus E Mini control (an OTA image with a header, uC/OS-III) reports
    its state on ``cd=01``; it ignores ``cd=1``, which the other devices take."""
    if not EXTRA:
        pytest.skip("set MARSEMU_ARCHIVE to a firmware archive")
    files = sorted(glob.glob(f"{EXTRA}/**/VNSEMINI-0/Control/309/*.bin", recursive=True))
    if not files:
        pytest.skip("Venus E Mini control 309 not in the archive")
    emu = Emulator(files[0])
    assert emu.base == 0x08008000 and emu.idle_loop
    subs, pubs = [], []
    emu.on("mqtt_subscribe", subs.append)
    emu.on("mqtt_publish", lambda t, p: pubs.append((t, bytes(p))))
    emu.run(seconds=40, until=lambda: bool(subs))
    assert subs == ["marstek_energy/VNSEMINI-0/App/69fe087914abec3a00d4841bb5a91bca/ctrl"]
    emu.run(10)
    pubs.clear()
    emu.mqtt_inject(subs[0], "cd=1")
    emu.run(3)
    assert not pubs
    emu.mqtt_inject(subs[0], "cd=01")
    emu.run(3)
    state = [p for t, p in pubs if "/device/" in t]
    assert state and b"pmu=309," in state[0]
    assert emu.machine.reset_count == 1


def _mini_image():
    if not EXTRA:
        pytest.skip("set MARSEMU_ARCHIVE to a firmware archive")
    files = sorted(glob.glob(f"{EXTRA}/**/VNSEMINI-0/Control/309/*.bin", recursive=True))
    if not files:
        pytest.skip("Venus E Mini control 309 not in the archive")
    return files[0]


@pytest.mark.firmware
def test_venus_mini_finds_its_phase_and_regulates_the_grid():
    """Venus E Mini, whole device: the app's setup (self-consumption, the CT002
    as ct_t=3, phase detection), the control's 800 W probe finds phase A, then
    the inverter covers the house load and charges from an export."""
    from marsemu.plant.battery import LfpPack
    from marsemu.plant.venus3_cli import House, configure_self_consumption, connect_house
    from marsemu.plant.venusmini import VenusMini
    v = VenusMini(_mini_image(), pack=LfpPack(cells_n=2, capacity_ah=314, soc=0.6))
    house = House({"A": 600.0})
    meter = connect_house(v, house)
    configure_self_consumption(v)
    try:
        probed = []
        v.inverter.on_reference.append(lambda want, ref: v.inverter.mode in (1, 2) and probed.append(ref))
        v.run(120, until=lambda: probed and v.inverter.mode == 0 and v.ac_power > 500 and abs(house.grid()["A"]) < 25)
        assert probed, "no phase-detection probe (mode 1/2) seen"
        assert meter.polls > 0 and v.inverter.meter_ok
        assert v.inverter.mode == 0, "should regulate on the meter after its phase detection"
        assert abs(house.grid()["A"]) < 25, f"grid {house.grid()} battery {v.ac_power:.0f} W"
        house.loads["A"] = -300.0
        v.run(90, until=lambda: v.ac_power < -250 and abs(house.grid()["A"]) < 25)
        assert v.ac_power < -250 and abs(house.grid()["A"]) < 25, f"grid {house.grid()} battery {v.ac_power:.0f} W"
        assert v.pack.current_a > 30 and v.dcdc.on
        assert v.control.machine.reset_count == 1
    finally:
        v.close()


@pytest.mark.firmware
def test_venus_mini_stops_at_its_depth_of_discharge_and_charges_when_empty():
    """The control's BMS: discharging, it clears the DC/DC's discharge
    permission (0x90 word 1) below its depth of discharge (10 % with do=90)
    and the house falls back on the grid; below 5 % it charges from the grid
    with a fixed 1000 W."""
    from marsemu.plant.battery import LfpPack
    from marsemu.plant.venus3_cli import House, configure_self_consumption, connect_house
    from marsemu.plant.venusmini import VenusMini
    v = VenusMini(_mini_image(), pack=LfpPack(cells_n=2, capacity_ah=314, soc=0.103))
    house = House({"A": 600.0})
    connect_house(v, house)
    configure_self_consumption(v)
    try:
        v.run(90, until=lambda: v.ac_power > 500)
        assert v.ac_power > 500, "should cover the load above its depth of discharge"
        v.run(240, until=lambda: not v.dcdc.discharge_allowed)
        assert not v.dcdc.discharge_allowed and v.pack.soc > 0.095
        v.run(10)
        assert abs(v.ac_power) < 20 and house.grid()["A"] > 550
    finally:
        v.close()
    v = VenusMini(_mini_image(), pack=LfpPack(cells_n=2, capacity_ah=314, soc=0.04))
    connect_house(v, House({"A": 600.0}))
    try:
        v.run(60, until=lambda: v.ac_power < -900)
        assert v.inverter.mode == 1 and v.inverter.mode_power == 1000 and v.ac_power < -900
    finally:
        v.close()


@pytest.mark.firmware
def test_venus_mini_tapers_and_ends_a_charge():
    """Near full the control lowers the DC/DC's charge limit (0x90 word 3)
    while a cell is above 3.45 V, then switches the converter off."""
    from marsemu.plant.battery import LfpPack
    from marsemu.plant.venus3_cli import House, configure_self_consumption, connect_house
    from marsemu.plant.venusmini import VenusMini
    v = VenusMini(_mini_image(), pack=LfpPack(cells_n=2, capacity_ah=314, soc=0.98))
    connect_house(v, House({"A": -900.0}))
    configure_self_consumption(v)
    limits = []
    try:
        v.run(90, until=lambda: v.ac_power < -800)
        assert v.ac_power < -800, "should charge from the export"
        v.run(600, until=lambda: (limits.append(v.dcdc.values[0]) or True) and not v.dcdc.on)
        assert not v.dcdc.on, "should end the charge"
        assert min(limits) <= 400, "should taper the charge power first"
        v.run(5)
        assert v.pack.soc > 0.99 and abs(v.ac_power) < 20, f"soc {v.pack.soc:.4f}, ac {v.ac_power:.0f} W"
    finally:
        v.close()


@pytest.mark.firmware
def test_venus_mini_with_its_inverter_and_dcdc_firmware():
    """All three boards of a Venus E Mini on their firmware: the DC/DC starts
    the bus from the battery, the inverter tests its relays and connects, the
    control's 800 W probe finds the phase, then the inverter regulates on the
    meter; it recovers from a trip of its bus comparator, and when the grid
    fails it keeps the backup socket up."""
    from marsemu.plant.battery import LfpPack
    from marsemu.plant.venus3_cli import House, configure_self_consumption, connect_house
    from marsemu.plant.venusmini import VenusMini
    boards = [sorted(glob.glob(f"{EXTRA}/**/VNSEMINI-0/{b}/*.bin", recursive=True)) for b in ("Micro/276", "DCDC/269")]
    if not all(boards):
        pytest.skip("Venus E Mini Micro 276 / DCDC 269 not in the archive (MARSEMU_ARCHIVE)")
    v = VenusMini(_mini_image(), micro=boards[0][0], dcdc=boards[1][0], pack=LfpPack(cells_n=2, capacity_ah=314, soc=0.6))
    house = House({"A": 600.0})
    connect_house(v, house)
    configure_self_consumption(v)
    st = v.power.status
    try:
        v.run(15, until=lambda: st()["vbus"] > 380)
        assert 380 < st()["vbus"] < 400, "the DC/DC starts the bus from the battery"
        v.run(35, until=lambda: all(st()["relays"]))
        assert st()["relays"] == [1, 1, 1], "should connect after its relay test"
        assert v.dcdc.version == 269 and v.inverter.version == 276
        # the 800 W come up over 3 s; the control takes the first meter reading that
        # shows them, on the way up or at the top, depending on when it polls
        probe = []
        v.inverter.on_reference.append(lambda want, ref: v.inverter.mode == 2 and probe.append(ref))
        v.run(15, until=lambda: v.inverter.mode == 2)
        assert (v.inverter.mode, v.inverter.mode_power) == (2, 800), "the phase detection's 800 W"
        v.run(15, until=lambda: v.inverter.mode == 0)
        assert v.inverter.mode == 0 and 500 < max(probe) < 900, "should see its power on the meter and end the probe"
        v.run(40, until=lambda: v.inverter.mode == 0 and abs(house.grid()["A"]) < 100)
        assert v.inverter.mode == 0 and abs(house.grid()["A"]) < 100, f"grid {house.grid()}"
        assert v.power.inverter.dc_power < -1.03 * v.ac_power, "the battery also covers the losses"
        assert not any(st()["protection"].values()), "no comparator trips in normal operation"
        # the bus comparator stops the inverter; it connects again once the bus has stayed lower for a while
        v.power.override("inverter_bus_overvoltage")
        v.run(1)
        assert st()["relays"] == [0, 0, 0] and st()["faults"][3] == "1000", st()
        v.run(40, until=lambda: all(st()["relays"]))
        assert st()["relays"] == [1, 1, 1] and set(st()["faults"]) == {"0"}, st()
        v.run(5)
        v.power.set_grid(present=False, load_w=200)
        v.run(4)
        assert st()["relays"][0] == 0 and 150 < st()["backup_w"] < 230, st()
        assert [f for f in st()["faults"] if f != "0"] == ["2000000"], "only the grid's failure is reported"
        assert v.control.machine.reset_count == 1
    finally:
        v.close()
    assert _found(v) == []


def _venus3_images():
    if not EXTRA:
        pytest.skip("set MARSEMU_ARCHIVE to a firmware archive")
    ctl = sorted(glob.glob(f"{EXTRA}/**/VNSE3-0/Control/151/*.bin", recursive=True))
    bms = sorted(glob.glob(f"{EXTRA}/**/VNSE3-0/BMS/115/*.bin", recursive=True))
    if not ctl or not bms:
        pytest.skip("Venus E 3.0 control 151 / BMS 115 not in the archive")
    return ctl[0], bms[0]


@pytest.mark.firmware
def test_venus3_bms_and_inverter_on_can():
    """Control and BMS firmware talk over CAN with the inverter model."""
    from marsemu.plant.venus3 import VenusE3
    ctl, bms = _venus3_images()
    v = VenusE3(ctl, bms)
    try:
        v.run(15)
        mi = v.micro
        assert any(func == 0x10 for _, func, _ in mi.log), "control never polled the inverter"
        assert 50 < mi.bms_soc < 57, "BMS SOC should come from the pack's cell voltages (LFP at ~50 %)"
        hi, lo = mi.limits()
        assert hi > 2500 and lo < -2500, "BMS charge/discharge limits not received"
        assert v.mos().get("discharge"), "BMS did not close the discharge MOSFET"
    finally:
        v.close()


@pytest.mark.firmware
def test_venus3_steers_on_ct_reading():
    """Self-consumption: the control firmware detects its phase and covers the house load."""
    from marsemu.plant.venus3 import VenusE3
    from marsemu.plant.venus3_cli import CtMeter, House
    ctl, bms = _venus3_images()
    v = VenusE3(ctl, bms)
    house = House({"A": 600.0})
    v.sim.tickers.append(lambda now, dt: setattr(house, "battery_w", v.ac_power))
    v.control.fc41d.net.udp_handler = CtMeter(v.control, house, "112233445566")
    subs = []
    v.control.on("mqtt_subscribe", subs.append)
    try:
        v.run(70, until=lambda: bool(subs))
        assert subs
        v.run(2)
        v.control.mqtt_inject(subs[0], "cd=2,md=0")
        v.run(2)
        v.control.mqtt_inject(subs[0], "cd=18,meter=3,mac=112233445566")
        v.run(160, until=lambda: abs(house.grid()["A"]) < 20 and v.ac_power > 500)
        assert abs(house.grid()["A"]) < 20, f"grid not balanced: {house.grid()} battery {v.ac_power:.0f} W"
    finally:
        v.close()


@pytest.mark.firmware
def test_venus_d_with_pv_covers_the_load():
    """Venus D: control 151 + BMS 118 + inverter and MPPT models; PV covers the house."""
    from marsemu.plant.venusd import VenusD
    from marsemu.plant.venus3_cli import CtMeter, House
    if not EXTRA:
        pytest.skip("set MARSEMU_ARCHIVE to a firmware archive")
    ctl = sorted(glob.glob(f"{EXTRA}/**/VNSD-0/Control/151/*.bin", recursive=True))
    bms = sorted(glob.glob(f"{EXTRA}/**/VNSD-0/BMS/118/*.bin", recursive=True))
    if not ctl or not bms:
        pytest.skip("Venus D control 151 / BMS 118 not in the archive")
    v = VenusD(ctl[0], bms[0], pv=[600, 0, 0, 0])
    house = House({"A": 400.0})
    v.sim.tickers.append(lambda now, dt: setattr(house, "battery_w", v.ac_power))
    v.control.fc41d.net.udp_handler = CtMeter(v.control, house, "112233445566")
    subs = []
    v.control.on("mqtt_subscribe", subs.append)
    try:
        v.run(70, until=lambda: bool(subs))
        assert subs
        v.run(2)
        v.control.mqtt_inject(subs[0], "cd=2,md=0")
        v.run(2)
        v.control.mqtt_inject(subs[0], "cd=18,meter=3,mac=112233445566")
        v.run(160, until=lambda: abs(house.grid()["A"]) < 20 and v.ac_power > 300)
        assert abs(house.grid()["A"]) < 20, f"grid not balanced: {house.grid()} battery {v.ac_power:.0f} W"
        assert v.pack.current_a > 0, "PV surplus should charge the battery"
        assert v.mppt.limit_w is not None and v.mppt.polls > 10
    finally:
        v.close()


@pytest.mark.firmware
def test_venus_a_with_pv_covers_the_load():
    """Venus A: control 151 + BMS 115 (SH36735, 13 cells) + inverter/MPPT model."""
    from marsemu.plant.venusa import VenusA
    from marsemu.plant.venus3_cli import CtMeter, House
    if not EXTRA:
        pytest.skip("set MARSEMU_ARCHIVE to a firmware archive")
    ctl = sorted(glob.glob(f"{EXTRA}/**/VNSA-0/Control/151/*.bin", recursive=True))
    bms = sorted(glob.glob(f"{EXTRA}/**/VNSA-0/BMS/115/*.bin", recursive=True))
    if not ctl or not bms:
        pytest.skip("Venus A control 151 / BMS 115 not in the archive")
    v = VenusA(ctl[0], bms[0], pv=[600, 0, 0, 0])
    house = House({"A": 400.0})
    v.sim.tickers.append(lambda now, dt: setattr(house, "battery_w", v.ac_power))
    v.control.fc41d.net.udp_handler = CtMeter(v.control, house, "112233445566")
    subs = []
    v.control.on("mqtt_subscribe", subs.append)
    try:
        v.run(70, until=lambda: bool(subs))
        assert subs
        v.run(2)
        v.control.mqtt_inject(subs[0], "cd=2,md=0")
        v.run(2)
        v.control.mqtt_inject(subs[0], "cd=18,meter=3,mac=112233445566")
        v.run(160, until=lambda: abs(house.grid()["A"]) < 20 and v.ac_power > 300)
        assert abs(house.grid()["A"]) < 20, f"grid not balanced: {house.grid()} battery {v.ac_power:.0f} W"
        assert v.pack.current_a > 0, "PV surplus should charge the battery"
        hi, lo = v.micro.limits()
        assert hi == 1450 and lo == -1450, "Venus A limits"
        assert 40 < v.micro.bms_v < 46, "13-cell pack voltage from the BMS"
    finally:
        v.close()


@pytest.mark.firmware
def test_venus_d_coded_stack_charges_one_pack_at_a_time():
    """``coded_stack``: the BMS key codes the stack, the first pack runs as a
    multi-pack master (address 1, role flag 0, the others online) and charges
    the packs one after the other at the full pack current, not all together."""
    from marsemu import LfpPack, VenusD, House, connect_house
    if not EXTRA:
        pytest.skip("set MARSEMU_ARCHIVE to a firmware archive")
    ctl = sorted(glob.glob(f"{EXTRA}/**/VNSD-0/Control/149/*.bin", recursive=True))
    bms = sorted(glob.glob(f"{EXTRA}/**/VNSD-0/BMS/118/*.bin", recursive=True))
    if not ctl or not bms:
        pytest.skip("VNSD-0 control 149 / BMS 118 not in the archive")
    packs = [LfpPack(cells_n=16, capacity_ah=50.0, soc=s) for s in (0.6, 0.5, 0.5)]
    v = VenusD(ctl[0], bms[0], pv=[750.0] * 4, packs=packs, parallel=False, coded_stack=True)
    connect_house(v, House({"A": 0.0}))
    try:
        v.run(30)
        m = v.fronts[0].emu.machine
        assert m.read(0x200041B6, 1)[0] == 1, "master address"
        assert m.read(0x20002894, 1)[0] == 0, "single-pack role flag"
        assert m.read(0x200028DB, 1)[0] == 2, "packs coded behind the master"
        assert [f.emu.machine.read(0x200041B6, 1)[0] for f in v.fronts[1:]] == [2, 3]
        v.run(150, until=lambda: max(p.current_a for p in packs) > 30)
        charging = [p.current_a > 1.0 for p in packs]
        assert charging.count(True) == 1, [round(p.current_a, 1) for p in packs]
        assert max(p.current_a for p in packs) > 30
    finally:
        v.close()


@pytest.mark.firmware
@pytest.mark.parametrize("model,bms_version", [("VNSD-0", "118"), ("VNSA-0", "115")], ids=["venus-d", "venus-a"])
def test_venus_stack_of_two_packs(model, bms_version):
    """Two packs, each with its own BMS: the first claims master and codes the
    second over the coding line; the control reports both over Modbus."""
    import socket
    import struct
    import threading
    from marsemu import LfpPack, VenusA, VenusD, House, connect_house, configure_self_consumption
    from marsemu.modbus import ModbusGateway
    if not EXTRA:
        pytest.skip("set MARSEMU_ARCHIVE to a firmware archive")
    ctl = sorted(glob.glob(f"{EXTRA}/**/{model}/Control/151/*.bin", recursive=True))
    bms = sorted(glob.glob(f"{EXTRA}/**/{model}/BMS/{bms_version}/*.bin", recursive=True))
    if not ctl or not bms:
        pytest.skip(f"{model} control 151 / BMS {bms_version} not in the archive")
    cls = VenusD if model == "VNSD-0" else VenusA
    packs = [LfpPack(cells_n=cls.CELLS, capacity_ah=cls.CAPACITY_AH, soc=s) for s in (0.7, 0.3)]
    v = cls(ctl[0], bms[0], packs=packs)
    house = House({"A": 400.0})
    connect_house(v, house)
    configure_self_consumption(v)
    gw = ModbusGateway(v.control, port=0, host="127.0.0.1")
    regs = {}

    def client():
        with socket.create_connection(("127.0.0.1", gw.port), timeout=60) as s:
            for tid, (addr, n) in enumerate(((32109, 1), (34000, 3), (34100, 3)), 1):
                s.sendall(struct.pack(">HHHBBHH", tid, 0, 6, 1, 3, addr, n))
                _, _, length, _ = struct.unpack(">HHHB", s.recv(7))
                body = s.recv(length - 1)
                regs[addr] = struct.unpack(f">{n}h", body[2:2 + 2 * n]) if body[0] == 3 else body
    try:
        v.run(200, until=lambda: abs(house.grid()["A"]) < 20 and v.ac_power > 300)
        assert abs(house.grid()["A"]) < 20, f"grid not balanced: {house.grid()} battery {v.ac_power:.0f} W"
        t = threading.Thread(target=client, daemon=True)
        t.start()
        v.run(20, until=lambda: len(regs) == 3)
        t.join(5)
        assert regs.get(32109) == (2,), f"pack count: {regs}"
        for addr in (34000, 34100):
            assert 4000 < regs[addr][0] < 6000, f"pack voltage (0.01 V) at {addr}: {regs}"
        assert packs[0].current_a < 0, "the fuller pack discharges"
    finally:
        gw.close()
        v.close()


@pytest.mark.firmware
def test_venus_ce_power_stage_syncs_and_connects():
    """Venus C/E (HMG-50): the control MCU runs the power stage itself.  Its
    PLL locks on the emulated grid, the LLC charges the DC bus from the
    battery, the real BMS firmware reports over CAN, and in self-consumption
    mode the firmware closes the grid relay (state 0xCE), detects the phase it
    is on with a 2 kW charge test against the CT and covers the house.  It
    recovers from a trip of the hardware protection."""
    from marsemu import VenusCE, House, connect_house, configure_self_consumption
    ctl = sorted(glob.glob(f"{FW}/HMG-50/V154/*.bin"))
    bms = sorted(glob.glob(f"{EXTRA}/**/HMG-50/BMS/216/*.bin", recursive=True)) if EXTRA else []
    if not ctl or not bms:
        pytest.skip("Venus C/E control V154 (MARSEMU_FIRMWARE) and BMS 216 (MARSEMU_ARCHIVE) needed")
    v = VenusCE(ctl[0], bms[0])
    house = House({"A": 100.0, "B": 500.0}, battery_phase="B")
    meter = connect_house(v, house)
    configure_self_consumption(v)
    m = v.control.machine
    phase = lambda: next(iter(meter.reports.values()), ("", ""))[0]
    try:
        # it starts at 47 s, goes back after a second and tries again; seen from 1 to more than 11 s later
        v.run(75, until=lambda: v.stage.relay_closed())
        assert v.stage.relay_closed(), f"grid relay never closed: {v.status()}"
        v.run(5)
        assert 400 < v.stage.vbus < 470, "DC bus charged by the LLC"
        # the 1 kHz state machine's state (struct at 0x200002A4 in V151 and V154)
        assert m.read(0x200002A8, 1)[0] == 0xCE, "connected state"
        v.run(40, until=lambda: phase() == "B" and abs(sum(house.grid().values())) < 100)
        assert phase() == "B", f"phase reported in the CT polls: {meter.reports}"
        assert abs(sum(house.grid().values())) < 100, f"house not covered: {house.grid()}, battery {v.ac_power:.0f} W"
        # a hardware trip: off at once, latched until the firmware resets it a minute later, then on again
        v.stage.override("bus_overvoltage")
        assert not v.stage.bridge_on() and not v.stage.llc_on()
        v.run(5)
        assert not v.stage.relay_closed() and v.stage.latch.latched == ["bus_overvoltage"], v.stage.status()
        v.run(75, until=lambda: v.stage.relay_closed())
        assert v.stage.relay_closed() and v.stage.latch.status() == {"tripped": [], "trips": 1, "resets": 1}
    finally:
        v.close()
    assert _found(v) == []


@pytest.mark.firmware
def test_jupiter_with_pv_covers_the_load():
    """Jupiter: control firmware + inverter, MPPT and BMS models on CAN."""
    from marsemu.plant.jupiter import Jupiter
    from marsemu.plant.venus3_cli import CtMeter, House
    files = sorted(glob.glob(f"{FW}/HMN-1/V142/*.bin"))
    if not files:
        pytest.skip("Jupiter HMN-1 V142 not available")
    v = Jupiter(files[0], pv=[600, 0, 0, 0])
    house = House({"A": 400.0})
    v.sim.tickers.append(lambda now, dt: setattr(house, "battery_w", v.ac_power))
    v.control.fc41d.net.udp_handler = CtMeter(v.control, house, "112233445566")
    subs = []
    v.control.on("mqtt_subscribe", subs.append)
    try:
        v.run(130, until=lambda: bool(subs))
        assert subs
        v.run(2)
        v.control.mqtt_inject(subs[0], "cd=2,md=1")
        v.run(2)
        v.control.mqtt_inject(subs[0], "cd=16,meter=3,mac=112233445566")
        v.run(160, until=lambda: abs(house.grid()["A"]) < 20 and v.ac_power > 300)
        assert abs(house.grid()["A"]) < 20, f"grid not balanced: {house.grid()} battery {v.ac_power:.0f} W"
        assert v.pack.current_a > 0
    finally:
        v.close()


def ask_jupiter(v, topic, pubs):
    """Ask the control for its report (cd=14), again if it does not answer: for about half a
    second after it reads an HTTP reply, the firmware takes a message for a part of that reply."""
    for _ in range(3):
        v.control.mqtt_inject(topic, "cd=14")
        v.run(3)
        if any(p.startswith("inv:") for p in pubs):
            return


@pytest.mark.firmware
def test_jupiter_c_plus_reports_mppt_and_bms_battery_current():
    """Jupiter C Plus (JPLS-8H V143) with the BMS model: the control copies the
    battery current of the MPPT and the BMS into cd=14 unchanged."""
    from marsemu.plant.jupiter import Jupiter
    if not EXTRA:
        pytest.skip("set MARSEMU_ARCHIVE to a firmware archive with JPLS-8H")
    files = sorted(glob.glob(f"{EXTRA}/**/JPLS-8H/143/*.bin", recursive=True))
    if not files:
        pytest.skip("Jupiter C Plus JPLS-8H V143 not available")
    v = Jupiter(files[0], pv=[300, 300, 0, 0])
    subs, pubs = [], []
    v.control.on("mqtt_subscribe", subs.append)
    v.control.on("mqtt_publish", lambda t, p: pubs.append(p.decode("latin1") if isinstance(p, bytes) else p))
    try:
        v.run(130, until=lambda: bool(subs))
        assert subs
        v.run(20)
        ask_jupiter(v, subs[0], pubs)
        report = next(p for p in reversed(pubs) if p.startswith("inv:"))
        mppt = dict(kv.split("=", 1) for kv in report.split("mppt:")[1].split("bms:")[0].strip(",").split(","))
        bms = dict(kv.split("=", 1) for kv in report.split("bms:")[1].split(","))
        assert v.bms.answers > 0
        assert int(bms["b_cur"]) > 50 and abs(int(bms["b_vol"]) / 100 - v.pack.voltage) < 0.1
        assert int(mppt["b_cur"]) > 50 and abs(int(mppt["b_vol"]) / 10 - v.pack.voltage) < 0.2
        assert abs(int(mppt["b_cur"]) - int(bms["b_cur"])) <= 2                  # inverter idle
    finally:
        v.close()


@pytest.mark.firmware
@pytest.mark.parametrize("bms_version", ["37", "38"])
def test_jupiter_c_plus_with_its_bms_firmware(bms_version):
    """Jupiter C Plus: control V143 and the real BMS (V37, V38) on one CAN bus;
    the BMS answers the control's broadcast and its readings reach cd=14."""
    from marsemu.plant.jupiter import Jupiter
    if not EXTRA:
        pytest.skip("set MARSEMU_ARCHIVE to a firmware archive with JPLS-8H")
    ctl = sorted(glob.glob(f"{EXTRA}/**/JPLS-8H/143/*.bin", recursive=True))
    bms = sorted(glob.glob(f"{EXTRA}/**/JPLS-8H/{bms_version}/*.bin", recursive=True))
    if not ctl or not bms:
        pytest.skip(f"Jupiter C Plus JPLS-8H V143 / V{bms_version} not available")
    v = Jupiter(ctl[0], bms[0], pv=[300, 300, 0, 0])
    subs, pubs, frames = [], [], []
    v.control.on("mqtt_subscribe", subs.append)
    v.control.on("mqtt_publish", lambda t, p: pubs.append(p.decode("latin1") if isinstance(p, bytes) else p))
    v.bus.monitors.append(lambda f: frames.append(f.ident) if f.sender is v.bms_can else None)
    try:
        v.run(130, until=lambda: bool(subs))
        assert subs
        v.run(20)
        ask_jupiter(v, subs[0], pubs)
        assert 0x1801AA01 in frames and 0x1821AA01 in frames
        report = next(p for p in reversed(pubs) if p.startswith("inv:"))
        mppt = dict(kv.split("=", 1) for kv in report.split("mppt:")[1].split("bms:")[0].strip(",").split(","))
        bms = dict(kv.split("=", 1) for kv in report.split("bms:")[1].split(","))
        assert bms["c_vol"] == "584" and bms["b_cap"] == "2560"                  # the real BMS, not the model
        assert abs(int(bms["b_vol"]) / 100 - v.pack.voltage) < 0.1
        assert abs(int(bms["b_cur"]) - int(mppt["b_cur"])) <= 2 and int(bms["b_cur"]) > 50
        assert v.status()["mos"] == {"charge": True, "discharge": True, "precharge": False}
        assert v.micro.bms_flags == 3 and v.micro.limits()[0] > 0               # limits from the real BMS
    finally:
        v.close()


#: what the controls send the MPPT (node 0x21): the PV limit command's body
#: (<mode, limit W, charge voltage 0.1 V[, ?]>), and the C Plus's start frame
MPPT_COMMANDS = {
    "venusd": {"limit": struct.pack("<HHHH", 0, 2650, 576, 0x1919), "start": None},
    "cplus": {"limit": struct.pack("<HHH", 0, 2000, 571), "start": bytes.fromhex("0000000001")},
}


@pytest.mark.firmware
@pytest.mark.parametrize("path,version,commands,seconds", [
    ("VNSD-0/MPPT/104", 104, "venusd", 14), ("VNSD-0/MPPT/1025", 1025, "venusd", 14),
    ("JPLS-8H/213", 213, "cplus", 26), ("JPLS-8H/217", 217, "cplus", 26)])
def test_mppt_firmware_finds_the_maximum_power_point(path, version, commands, seconds):
    """The MPPT board (F28035) on its own, sent what the control sends: it
    answers the version query and the status poll, and its tracker takes the
    strings from open circuit to their maximum power point (the C Plus's
    after its start delay of about 15 s)."""
    from marsemu.plant.mppt import MpptPlant
    if not EXTRA:
        pytest.skip("set MARSEMU_ARCHIVE to a firmware archive")
    files = sorted(glob.glob(f"{EXTRA}/**/{path}/*.bin", recursive=True))
    if not files:
        pytest.skip(f"{path} not in the archive")
    e = Emulator(files[0])
    assert e.profile.name == "mppt"
    m = e.machine
    plant = MpptPlant(e, [400, 300, 0, 0], voc=48.0, v_bat=53.0)
    can, clk = m.get("ECANA"), m.clock
    sent = []
    can.tx_listeners.append(lambda i, d, x: sent.append((i, d)))
    cmd = MPPT_COMMANDS[commands]

    def every(period, fn, start):
        def tick():
            fn()
            clk.after(int(period * clk.hz), tick, "ctl")
        clk.at(int(start * clk.hz), tick, "ctl")

    def limit():
        # the head and the body a frame time apart, as on the bus (the
        # firmware's mailbox would be overwritten otherwise)
        can.inject(0x00012102, b"\x01\0\0\0", True)
        clk.after(int(0.0005 * clk.hz), lambda: can.inject(0x01012102, cmd["limit"], True), "ctl")
    every(0.5, lambda: can.inject(0x00012103, bytes(4), True), 0.2)
    every(5.0, limit, 0.5)
    if cmd["start"]:
        every(3.25, lambda: can.inject(0x00012101, cmd["start"], True), 0.8)
    clk.at(int(0.4 * clk.hz), lambda: can.inject(0x000121CB, bytes(4), True), "ctl")
    e.run(seconds)
    st = plant.status()
    assert m.reset_count == 1 and not m.fault
    assert m.strict and [v for v in m.violations() if not v["note"]] == []
    ver = [d for i, d in sent if i == 0x012101CB]
    assert ver and struct.unpack_from("<H", ver[0], 2)[0] == version
    # the status block: a header frame with the number of data frames, then the frames
    heads = [d for i, d in sent if i == 0x00210103]
    assert heads and heads[-1][:2] == b"\x07\x00"
    assert st["pv_w"][0] > 390 and st["pv_w"][1] > 290, st                  # 400 W and 300 W strings
    assert 37 < st["pv_v"][0] < 41                                           # the curve's maximum is at 39 V
    assert st["dc_w"] > 650


@pytest.mark.firmware
def test_venus_d_with_its_mppt_firmware_charges_from_pv():
    """Venus D: control 151, BMS 118 and the MPPT board's firmware (104), each
    in its own process: the control commands the MPPT, which harvests the
    string and charges the pack."""
    from marsemu.plant.venusd import VenusD
    if not EXTRA:
        pytest.skip("set MARSEMU_ARCHIVE to a firmware archive")
    ctl = sorted(glob.glob(f"{EXTRA}/**/VNSD-0/Control/151/*.bin", recursive=True))
    bms = sorted(glob.glob(f"{EXTRA}/**/VNSD-0/BMS/118/*.bin", recursive=True))
    mppt = sorted(glob.glob(f"{EXTRA}/**/VNSD-0/MPPT/104/*.bin", recursive=True))
    if not ctl or not bms or not mppt:
        pytest.skip("Venus D control 151 / BMS 118 / MPPT 104 not in the archive")
    v = VenusD(ctl[0], bms[0], mppt=mppt[0], pv=[500, 0, 0, 0])
    try:
        v.run(40, until=lambda: sum(v.mppt.pv_w) > 480)
        assert sum(v.mppt.pv_w) > 480, f"MPPT harvests {v.mppt.pv_w} of 500 W"
        v.run(5)
        assert v.mppt.version == 104 and v.mppt.polls > 10 and v.mppt.limit_w
        assert v.pack.current_a > 5, "the PV should charge the pack"
        assert v.mppt.pv_v[0] < 45                                           # off open circuit (48 V)
    finally:
        v.close()
    found = [x for x in v.sim.violations() if x["mcu"] == "mppt"]
    assert found and all(x["note"] for x in found)                             # (16-bit accesses to the eCAN)


#: an inverter board ("micro") image to test instead of the archive's Micro 116, and the
#: SoC (whole percent) below which it should stop discharging with the backup function off
MICRO = os.environ.get("MARSEMU_MICRO", "")
MICRO_FLOOR = int(os.environ.get("MARSEMU_MICRO_FLOOR", "12"))


def _e3_micro_image():
    imgs = sorted(glob.glob(f"{EXTRA}/**/VNSE3-0/Micro/119/*.bin", recursive=True)) if EXTRA else []
    if not imgs:
        pytest.skip("Venus E 3.0 Micro 119 not in the archive (MARSEMU_ARCHIVE)")
    return imgs[0]


def _micro_image():
    if MICRO:
        return MICRO
    imgs = sorted(glob.glob(f"{EXTRA}/**/VNSD-0/Micro/116/*.bin", recursive=True)) if EXTRA else []
    if not imgs:
        pytest.skip("Venus D Micro 116 (MARSEMU_ARCHIVE) or MARSEMU_MICRO needed")
    return imgs[0]


class _MicroBench:
    """The micro firmware on its board model, with the control's and the BMS's
    frames played to it: BMS frames 1 ms apart every 0.5 s, then the power
    command."""

    def __init__(self, path=None, **spec):
        from marsemu.plant.micro import MicroBoardSpec, MicroPlant, board_io
        image = open(path or _micro_image(), "rb").read()
        self.emu = Emulator(image, profile="aux-g4")
        self.pack = type("Pack", (), {"voltage": 52.8})()
        self.plant = MicroPlant(self.emu, self.pack, MicroBoardSpec(**spec), io=board_io(image))
        self.m = self.emu.machine
        self.can = self.m.bus.get("FDCAN1")
        self.telemetry = {}
        self.can.tx_listeners.append(
            lambda i, d, x: self.telemetry.__setitem__(i >> 24, d) if (i & 0xFFFF) == 0x0110 else None)
        self.soc = 500
        self.max_soc = 0
        self.power = 0
        self.backup = None

    def run(self, seconds):
        end = self.emu.time + seconds
        while self.emu.time < end:
            for ident, data in ((0x1801AA01, struct.pack("<HhhH", 5280, -100, 250, self.soc)),
                                (0x1803AA01, struct.pack("<HHHBB", 568, 500, 500, 3, 0)),
                                (0x1804AA01, struct.pack("<HHHBB", 0, 0, self.max_soc, 0, 0))):
                self.can.inject(ident, data, True)
                self.emu.run(0.001)
            if self.backup is not None:
                self.can.inject(0x00014102, bytes([self.backup]), True)
                self.emu.run(0.002)
            self.can.inject(0x00014101, struct.pack("<i", self.power), True)
            self.emu.run(0.005)
            self.can.inject(0x00014110, b"", True)
            self.emu.run(0.49)

    def trip(self, name):
        """Between two interrupts: a trip that comes within the control loop's is reported without what tripped
        (see :mod:`marsemu.plant.protection`)."""
        for _ in range(100):
            if not self.m.nvic.active:
                break
            self.emu.run(3e-6)
        assert not self.m.nvic.active
        self.plant.override(name)

    def block(self):
        return b"".join(self.telemetry.get(k, bytes(8)) for k in range(1, 7))

    def state(self):
        return self.m.read(0x200002A8, 1)[0]


@pytest.mark.firmware
def test_venus_d_micro_firmware_feeds_the_grid_and_charges_from_it():
    """The inverter board's firmware on its board model: it soft-starts the LLC,
    closes both grid relays, feeds the power the control asks for and takes
    power from the grid to charge, measuring what the model delivers."""
    b = _MicroBench()
    b.run(3)
    assert b.state() == 0xCA, "standby after boot"
    b.power = 1000
    b.run(10)
    st = b.plant.status()
    assert b.state() == 0xCE and st["grid_relays"] == [1, 1], st
    assert 420 < st["vbus"] < 460, "the LLC holds the bus at about 8.3 x the battery"
    grid_w = struct.unpack_from("<h", b.block(), 0x18)[0]
    assert 950 < grid_w < 1050, f"firmware's grid power {grid_w}"
    assert 900 < st["ac_w"] < 1050, f"delivered {st['ac_w']} W"
    grid_v, grid_hz = struct.unpack_from("<HH", b.block(), 0x10)
    assert 2290 <= grid_v <= 2320 and grid_hz == 500, "grid voltage (0.1 V) and frequency (0.1 Hz)"
    b.power = -800
    b.run(8)
    st = b.plant.status()
    assert st["ac_w"] < -650 and st["bat_w"] > 600, st
    assert [f for f in b.m.violations() if not f["note"]] == []


@pytest.mark.firmware
def test_venus_d_micro_firmware_keeps_the_backup_output_up_without_grid():
    """Backup on: with the grid gone the firmware opens the grid relay and runs
    the backup output from the battery at 230 V."""
    b = _MicroBench(eps_load_w=300.0)
    b.backup = 1
    b.run(3)
    b.power = 500
    b.run(9)
    assert b.plant.status()["eps_relay"] == 1, "the backup port follows the grid while connected"
    b.plant.set_grid(present=False)
    b.run(4)
    st = b.plant.status()
    assert st["grid_relays"][1] == 0 and st["eps_relay"] == 1, st
    eps_v = struct.unpack("<f", bytes(b.m.read(0x200018BC, 4)))[0]
    assert 225 < eps_v < 236, f"backup voltage {eps_v}"
    assert 280 < st["eps_w"] < 320 and st["bat_w"] < -290, st


@pytest.mark.firmware
def test_venus_d_micro_firmware_stops_at_its_discharge_floor():
    """Backup off: the grid-connection supervisor stops discharging once the BMS's
    SoC, cut to whole percent, falls below the floor (12 in Micro 116, from
    its EEPROM defaults; MARSEMU_MICRO_FLOOR for other builds)."""
    b = _MicroBench()
    b.soc = MICRO_FLOOR * 10 + 35
    b.run(3)
    b.power = 500
    b.run(9)
    assert b.state() == 0xCE and b.block()[2] == 1
    b.soc = MICRO_FLOOR * 10 + 5
    b.run(3)
    assert b.state() == 0xCE, "still above the floor"
    b.soc = MICRO_FLOOR * 10 - 5
    b.run(3)
    assert b.block()[2] == 0 and b.state() == 0xCA, "the grid-connection permit is withdrawn"
    assert abs(b.plant.status()["ac_w"]) < 1


@pytest.mark.firmware
def test_venus_d_with_its_micro_firmware_on_can():
    """Venus D: control 151, BMS 118 and the inverter board's firmware on its
    board model, each in its own process: the control reads the micro's
    version and telemetry, and the micro the BMS's limits."""
    from marsemu.plant.venusd import VenusD
    if not EXTRA:
        pytest.skip("set MARSEMU_ARCHIVE to a firmware archive")
    ctl = sorted(glob.glob(f"{EXTRA}/**/VNSD-0/Control/151/*.bin", recursive=True))
    bms = sorted(glob.glob(f"{EXTRA}/**/VNSD-0/BMS/118/*.bin", recursive=True))
    if not ctl or not bms:
        pytest.skip("Venus D control 151 / BMS 118 not in the archive")
    v = VenusD(ctl[0], bms[0], micro=_micro_image())
    try:
        mi = v.micro
        v.run(20, until=lambda: mi.version is not None and mi.telemetry_raw)
        assert mi.version, "no version reply from the micro"
        assert struct.unpack_from("<H", mi.telemetry_raw, 0x10)[0] in range(2290, 2320), "grid voltage"
        assert struct.unpack_from("<h", mi.telemetry_raw, 0x24)[0] > 0, "discharge limit from the BMS"
        assert (mi.err1, mi.err2) == (0, 0)
        # every charge MOSFET open and a charger still delivering: the board measures the raised terminals
        from types import SimpleNamespace
        n = len(v.packs)
        v.mos_all = lambda: [{"charge": False, "discharge": True}] * n
        v.dc_sources.append(SimpleNamespace(step=lambda now, dt: None, dc_power=300.0))
        v.run(5)
        assert v.battery_voltage() > v.pack.voltage + 2
        measured = struct.unpack_from("<H", mi.telemetry_raw, 0x1E)[0] / 10
        assert abs(measured - v.battery_voltage()) < 0.5, (measured, v.battery_voltage(), v.pack.voltage)
    finally:
        v.close()
    assert _found(v) == []


@pytest.mark.firmware
def test_venus_e3_micro_firmware_feeds_the_grid_and_charges_from_it():
    """The Venus E 3.0's inverter board, the Venus D's design with its own
    sensor scales: what it reports has to match what the model delivers."""
    from marsemu.plant.micro import IO_E3
    b = _MicroBench(_e3_micro_image())
    assert b.plant.io is IO_E3
    b.run(3)
    b.power = 1000
    b.run(10)
    st = b.plant.status()
    assert st["grid_relays"] == [1, 1] and 420 < st["vbus"] < 460, st
    assert 900 < st["ac_w"] < 1050, st
    grid_v, grid_hz = struct.unpack_from("<HH", b.block(), 0x10)
    assert 2290 <= grid_v <= 2320 and grid_hz == 500
    grid_w, _, dc_w, bat_v = struct.unpack_from("<hhhH", b.block(), 0x18)
    assert abs(grid_w - 1000) < 50, f"firmware's grid power {grid_w}"
    assert abs(dc_w - st["bat_w"]) < 80 and abs(bat_v - 528) <= 3, f"battery {dc_w} W, {bat_v / 10} V, model {st}"
    b.power = -800
    b.run(8)
    st = b.plant.status()
    assert st["ac_w"] < -650 and st["bat_w"] > 600, st
    assert [f for f in b.m.violations() if not f["note"]] == []


@pytest.mark.firmware
def test_venus_e3_with_its_micro_firmware_on_can():
    """Venus E 3.0: control 151, its BMS and the inverter board's firmware."""
    from marsemu.plant.venus3 import VenusE3
    ctl, bms = _venus3_images()
    v = VenusE3(ctl, bms, micro=_e3_micro_image())
    try:
        mi = v.micro
        v.run(20, until=lambda: mi.version is not None and mi.telemetry_raw)
        assert mi.version == 119
        assert struct.unpack_from("<H", mi.telemetry_raw, 0x10)[0] in range(2290, 2320), "grid voltage"
        assert (mi.err1, mi.err2) == (0, 0)
    finally:
        v.close()
    assert _found(v) == []


@pytest.mark.firmware
def test_venus_d_micro_firmware_resets_a_hardware_trip_and_starts_again():
    """A trip switches the power stage off at once and stays latched.  The
    firmware reports it, waits 60 s in standby, resets the latch with PB3 and
    feeds again."""
    b = _MicroBench()
    b.run(3)
    b.power = 1000
    b.run(10)
    assert b.state() == 0xCE and b.plant.status()["ac_w"] > 900
    b.trip("grid_overcurrent")
    st = b.plant.status()
    assert not st["bridge"] and st["llc_drive"] == [0, 0], "off before the firmware knows"
    b.run(2)
    assert b.state() == 0xCA and struct.unpack_from("<I", b.block(), 8)[0] == 0
    assert struct.unpack_from("<I", b.block(), 12)[0] == 0x12, "hardware protection, grid over-current"
    b.run(50)
    assert b.plant.latch.latched == ["grid_overcurrent"] and abs(b.plant.status()["ac_w"]) < 1
    b.run(25)
    assert b.plant.status()["protection"] == {"tripped": [], "trips": 1, "resets": 1}
    assert b.state() == 0xCE and b.plant.status()["ac_w"] > 900, b.plant.status()


@pytest.mark.firmware
@pytest.mark.parametrize("name,bit", [("bus_overvoltage", 0x01), ("battery_overcurrent", 0x08)])
def test_venus_e3_micro_firmware_tells_the_hardware_trips_apart(name, bit):
    b = _MicroBench(_e3_micro_image())
    b.run(3)
    b.power = 1000
    b.run(10)
    assert b.plant.bridge_on()
    b.trip(name)
    b.run(1)
    assert struct.unpack_from("<I", b.block(), 12)[0] == 0x10 | bit


HMA_LAYOUT = {"pv_v1": ("ADC2", 5), "pv_i1": ("ADC2", 12), "out_i0": ("ADC1", 1), "out_i1": ("ADC1", 2)}
HMJ_LAYOUT = {"pv_v1": ("ADC1", 2), "pv_i1": ("ADC1", 1), "out_i0": ("ADC2", 5), "out_i1": ("ADC2", 12)}
B2500_LAYOUTS = {
    # build: (channels that differ between builds, ADC DMA buffers, PV current mA/count)
    # HMJ moves PV2 and the output currents to the other ADC
    "HMA-1/V232": (HMA_LAYOUT, (0x20007E78, 0x20007E98), 8.25),
    "HMJ-2/V118": (HMJ_LAYOUT, (0x20007D7C, 0x20007D9C), 8.25),
    "HMJ-1/V112": (HMJ_LAYOUT, (0x20007D18, 0x20007D38), 8.25),
    # old layout: 8 mA/count up to V214 and from V241; V119 keeps side 2 at other offsets
    "HMA-1/V255": (HMA_LAYOUT, (0x20002C24, 0x20002C44), 8.0),
    "HMA-1/V119": (HMA_LAYOUT, (0x20002C74, 0x20002C94), 8.0),
}
#: builds with CT meter support (the others only run timers)
B2500_CT = ("HMA-1/V232", "HMJ-2/V118")


@pytest.mark.firmware
@pytest.mark.parametrize("build", sorted(B2500_LAYOUTS))
def test_b2500_adc_layout_found_in_the_image(build):
    from marsemu.analysis.b2500 import find_adc_slots
    files = sorted(glob.glob(f"{FW}/{build}/*.bin"))
    if not files:
        pytest.skip(f"B2500 {build} not available")
    _, buffers, ma = B2500_LAYOUTS[build]
    scales = {}
    slots = find_adc_slots(open(files[-1], "rb").read(), 0x08000000, buffers, scales)
    assert sorted(slots.values()) == sorted(["pv_v0", "pv_v1", "pv_i0", "pv_i1", "out_v0", "out_v1", "out_i0", "out_i1"])
    assert scales == {"pv_i0": ma, "pv_i1": ma}


@pytest.mark.firmware
@pytest.mark.parametrize("build", B2500_CT)
def test_b2500_steers_against_the_ct_and_charges_from_pv(build):
    """B2500: firmware + SH367309, PV converters, outputs and microinverters."""
    from marsemu.plant.b2500 import B2500
    from marsemu.plant.venus3_cli import CtMeter, House
    files = sorted(glob.glob(f"{FW}/{build}/*.bin"))
    if not files:
        pytest.skip(f"B2500 {build} not available")
    v = B2500(files[0], pv=[300, 300])
    house = House({"A": 200.0})
    v.sim.tickers.append(lambda now, dt: setattr(house, "battery_w", v.ac_power))
    v.control.fc41d.net.udp_handler = CtMeter(v.control, house, "112233445566")
    subs = []
    v.control.on("mqtt_subscribe", subs.append)
    try:
        v.run(60, until=lambda: bool(subs))
        assert subs
        v.run(2)
        v.control.mqtt_inject(subs[0], "cd=27,meter=3,mac=112233445566")
        v.run(2)
        v.control.mqtt_inject(subs[0], "cd=18,md=1")
        v.run(150, until=lambda: abs(house.grid()["A"]) < 10 and v.ac_power > 150 and sum(v.plant.status()["pv_w"]) > 580)
        st = v.status()
        assert abs(house.grid()["A"]) < 10, f"grid not balanced: {house.grid()} {st}"
        assert sum(st["pv_w"]) > 580, "MPPT at the maximum power point"
        assert v.pack.current_a > 0, "PV surplus should charge the battery"
        assert all(30 < x < 40 for x in st["out_v"]), "microinverters near the synthetic panel's MPP (35.2 V)"
        for sig, pin in B2500_LAYOUTS[build][0].items():
            assert v.plant.layout[sig] == pin, f"{sig} channel"
    finally:
        v.close()


@pytest.mark.firmware
@pytest.mark.parametrize("build", ["HMA-1/V119", "HMA-1/V255", "HMA-1/V232", "HMJ-2/V118"])
def test_b2500_v2_timers_soc_and_pv(build):
    """B2500 v2, old and new layout: the firmware writes its own defaults over
    the seeded record (timer 1: 800 W all day), takes the pack's SOC from it and
    delivers the timer's power; PV is measured at the board's scale, which is not each build's."""
    from marsemu.fc41d.module import Fc41dConfig
    from marsemu.plant.b2500 import B2500
    from marsemu.plant.battery import LfpPack
    files = sorted(glob.glob(f"{FW}/{build}/*.bin"))
    if not files:
        pytest.skip(f"B2500 {build} not available")
    v = B2500(files[-1], pv=[0, 0], pack=LfpPack(cells_n=14, capacity_ah=50.0, soc=0.37),
              # V119 misses GOT_IP if it comes just before AT+QBLEINIT (docs/devices.md), as it does after 1000 ms
              control_kwargs={"fc41d": Fc41dConfig(dhcp_ms=1400)} if build == "HMA-1/V119" else None)
    subs, last = [], {}
    v.control.on("mqtt_subscribe", subs.append)
    v.control.on("mqtt_publish", lambda t, p: last.update(
        dict(kv.split("=", 1) for kv in p.decode("latin1").split(",") if "=" in kv)) if b"pe=" in p else None)

    def ask():
        """The firmware drops a request that arrives while it sends a command to the module: ask again, as an app does."""
        last.clear()
        for _ in range(3):
            v.control.mqtt_inject(subs[0], "cd=1")
            v.run(3)
            if last:
                break
    try:
        v.run(90)
        assert subs and v.control.machine.reset_count == 1
        ask()
        assert last.get("pe") == "37", "SOC from the seeded record"
        assert last.get("do") == "100" and last.get("h1") == "800", "the firmware's own defaults"
        st = v.status()
        assert all(abs(w - 400) < 5 for w in st["out_w"]), "800 W timer: both inverters at their limit"
        assert all(abs(int(last[g]) - w) < 15 for g, w in zip(("g1", "g2"), st["out_w"])), "firmware measures the outputs"
        if build != "HMA-1/V119":                       # V119 only polls the extension packs
            bus = st["bus"]                             # status broadcast on the extension-pack bus (UART5)
            assert bus["soc"] == 37 and bus["direction"] == "discharging"
            assert abs(bus["pack_mv"] / 1000 - st["pack_v"]) < 0.15 and len(bus["cells_mv"]) == 14
            assert abs(-bus["current_ma"] / 1000 - (-st["i_a"])) < 1.0
        # PV: the old layout charges first (factory setting)
        v.set_pv([300, 200])
        v.run(60)
        ask()
        st = v.status()
        ratio = B2500_LAYOUTS[build][2] / v.plant.pv_i_ma[0]        # these builds count on 8.0 mA per step, the board has 8.25
        assert all(abs(int(last[k]) - w * ratio) < 6 for k, w in zip(("w1", "w2"), st["pv_w"]))
        if build in ("HMA-1/V119", "HMA-1/V255"):
            assert v.pack.current_a > 5
    finally:
        v.close()


@pytest.mark.firmware
@pytest.mark.parametrize("build", ["HMA-1/V224", "HMA-1/V232", "HMJ-2/V118"])
def test_b2500_uses_output_1_alone(build):
    """Its enable pin, reference and sensors are those of the output that the firmware calls 1."""
    from marsemu.plant.b2500 import B2500
    from marsemu.plant.battery import LfpPack
    files = sorted(glob.glob(f"{FW}/{build}/*.bin"))
    if not files:
        pytest.skip(f"B2500 {build} not available")
    v = B2500(files[-1], inverter_w=(100, 180), pack=LfpPack(cells_n=14, capacity_ah=50.0, soc=0.6))
    subs, last = [], {}
    v.control.on("mqtt_subscribe", subs.append)
    v.control.on("mqtt_publish", lambda t, p: last.update(
        dict(kv.split("=", 1) for kv in p.decode("latin1").split(",") if "=" in kv)) if b"pe=" in p else None)
    try:
        v.run(30, until=lambda: bool(subs))
        v.run(5)
        for _ in range(12):                            # a request that arrives during a command is lost: ask again
            v.control.mqtt_inject(subs[0], "cd=29,single_mode=1")
            v.run(3)
            last.clear()
            v.control.mqtt_inject(subs[0], "cd=1")
            v.run(3)
            if last.get("o2") == "0" and int(last["g1"]) > 90:
                break
        assert last["o1"] == "1" and last["o2"] == "0"
        assert v.status()["out_on"] == [True, False]
        assert v.status()["out_w"] == [pytest.approx(100, abs=3), 0]
        assert abs(int(last["g1"]) - 100) < 5 and last["g2"] == "0"
    finally:
        v.close()


@pytest.mark.firmware
@pytest.mark.parametrize("build", ["HMA-1/V232", "HMB-1/V144"])
def test_b2500_extension_pack_on_the_bus(build):
    """An emulated extension pack answers the main unit on UART5: the firmware
    reports it connected, averages the SOC and adds its energy, and shows its
    voltage and current in cd=26 (V2)."""
    from marsemu.plant.b2500 import B2500
    from marsemu.plant.battery import LfpPack
    files = sorted(glob.glob(f"{FW}/{build}/*.bin"))
    if not files:
        pytest.skip(f"B2500 {build} not available")
    mk = lambda soc: LfpPack(cells_n=14, capacity_ah=50.0, soc=soc)
    v = B2500(files[-1], pack=mk(0.5), extension_packs=[mk(0.7)])
    subs, reports = [], []
    v.control.on("mqtt_subscribe", subs.append)
    v.control.on("mqtt_publish", lambda t, p: reports.append(
        dict(kv.split("=", 1) for kv in p.decode("latin1").split(",") if "=" in kv)))
    try:
        v.run(60)
        for cmd in ("cd=1", "cd=26"):
            v.control.mqtt_inject(subs[0], cmd)
            v.run(3)
        one = next(r for r in reports if "pe" in r)
        assert one["b1"] == "1" and one["pe"] == "60" and one["kn"] == str(224 * (5 + 7))
        if build == "HMA-1/V232":
            ext = next(r for r in reports if "sv" in r and "bb" in r)
            pack = v.plant.ext_packs[0]
            assert abs(int(ext["sv"]) / 1000 - pack.voltage) < 0.1
            assert abs(int(ext["sc"]) / 1000 - abs(pack.current_a)) < 1.0
        assert v.plant.ext[0].answered > 10
    finally:
        v.close()


@pytest.mark.firmware
def test_b2500_v1_switched_outputs_and_pass_through():
    """HMB V144 (B2500 v1): settings record seeded with the factory defaults and
    the pack's SOC; outputs are switches, PV2 can pass straight through."""
    from marsemu.plant.b2500 import B2500
    from marsemu.plant.battery import LfpPack
    files = sorted(glob.glob(f"{FW}/HMB-1/V144/*.bin"))
    if not files:
        pytest.skip("B2500 HMB-1 V144 not available")
    v = B2500(files[0], pv=[0, 0], pack=LfpPack(cells_n=14, capacity_ah=50.0, soc=0.6))
    subs, last = [], {}
    v.control.on("mqtt_subscribe", subs.append)
    v.control.on("mqtt_publish", lambda t, p: last.update(
        dict(kv.split("=", 1) for kv in p.decode("latin1").split(",") if "=" in kv)) if b"pe=" in p else None)
    try:
        v.run(60, until=lambda: bool(subs))
        assert subs
        v.run(2)
        v.control.mqtt_inject(subs[0], "cd=4,md=3")          # both outputs on
        v.run(80)
        v.control.mqtt_inject(subs[0], "cd=1")
        v.run(3)
        assert last.get("pe") == "60", "SOC from the seeded record"
        st = v.status()
        assert all(abs(w - 400) < 5 for w in st["out_w"]), "battery switched onto both outputs, inverters at their limit"
        assert abs(int(last["g1"]) - st["out_w"][0]) < 15, "firmware measures output 1"
        assert v.pack.current_a < -15
        # PV above the output threshold: battery off, PV2 straight through to output 2
        v.set_pv([0, 300])
        v.run(80)
        v.control.mqtt_inject(subs[0], "cd=1")
        v.run(3)
        st = v.status()
        assert last.get("p2") == "2", "PV2 in pass-through (factory default charging mode)"
        assert st["out_w"][0] == 0 and st["out_w"][1] > 290
    finally:
        v.close()


@pytest.mark.firmware
@pytest.mark.parametrize("model,port", [("VNSE3-0", "USART2"), ("VNSD-0", "USART2"), ("VNSA-0", "USART1")])
def test_venus_modbus_tcp_reaches_the_rs485_slave(model, port):
    """The control firmware's Modbus RTU slave, served as Modbus TCP: read the
    model string and the slave address, switch RS485 control on and read it back."""
    import socket
    import struct
    import threading
    from marsemu.modbus import ModbusGateway
    if not EXTRA:
        pytest.skip("set MARSEMU_ARCHIVE to a firmware archive")
    files = sorted(glob.glob(f"{EXTRA}/**/{model}/Control/151/*.bin", recursive=True))
    if not files:
        pytest.skip(f"{model} control 151 not in the archive")
    emu = Emulator(files[0])
    gw = ModbusGateway(emu, port=0, host="127.0.0.1")
    assert gw.uart.name == port
    answers = []

    def client():
        with socket.create_connection(("127.0.0.1", gw.port), timeout=60) as s:
            for tid, pdu in ((1, struct.pack(">BHH", 3, 31000, 10)), (2, struct.pack(">BHH", 3, 41100, 1)),
                             (3, struct.pack(">BHH", 6, 42000, 0x55AA)), (4, struct.pack(">BHH", 3, 42000, 1))):
                s.sendall(struct.pack(">HHHB", tid, 0, len(pdu) + 1, 1) + pdu)
                _, _, length, _ = struct.unpack(">HHHB", s.recv(7))
                answers.append(s.recv(length - 1))
    t = threading.Thread(target=client, daemon=True)
    emu.run(seconds=15)                     # boot; the slave answers once its RS485 task runs
    t.start()
    emu.run(seconds=30, until=lambda: len(answers) == 4)
    t.join(5)
    gw.close()
    assert len(answers) == 4, answers
    assert answers[0][:2] == bytes([3, 20]) and answers[0][2:].rstrip(b"\0") == model.encode()
    assert answers[1] == bytes([3, 2, 0, 1]), "slave address 1"
    assert answers[2] == struct.pack(">BHH", 6, 42000, 0x55AA)
    assert answers[3] == bytes([3, 2, 0x55, 0xAA])


def _venus_whole(kind, soc):
    """A whole Venus E 3.0 or D (151) with distinct images found in the archive."""
    from marsemu.plant.battery import LfpPack
    from marsemu.plant.venus3 import VenusE3
    from marsemu.plant.venusd import VenusD
    if kind == "e3":
        ctl, bms = _venus3_images()
        return VenusE3(ctl, bms, pack=LfpPack(soc=soc))
    if not EXTRA:
        pytest.skip("set MARSEMU_ARCHIVE to a firmware archive")
    ctl = sorted(glob.glob(f"{EXTRA}/**/VNSD-0/Control/151/*.bin", recursive=True))
    bms = sorted(glob.glob(f"{EXTRA}/**/VNSD-0/BMS/118/*.bin", recursive=True))
    if not ctl or not bms:
        pytest.skip("Venus D control 151 / BMS 118 not in the archive")
    return VenusD(ctl[0], bms[0], pack=LfpPack(soc=soc, capacity_ah=100.0))


def _ct_reply(f, grid, polls, extra=None, ct_mac="112233445566"):
    """A CT002 relay reply to the poll fields ``f`` for per-phase ``grid``."""
    from marsemu.plant.venus3_cli import ct_payload
    reply = ["HME-4", ct_mac, f[0], f[1]] + [str(round(grid[p])) for p in "ABC"]
    reply += [str(round(sum(grid.values()))), "1", "1", "1", "0", "-50", str(polls % 256)] + ["0"] * 10
    for i, v in (extra or {}).items():
        reply[i] = v
    return ct_payload(reply)


@pytest.mark.firmware
@pytest.mark.parametrize("kind", ["e3", "d"])
def test_venus_stops_charging_while_the_ct_reports_another_battery_discharging(kind):
    """Cross-talk: a charging Venus (151) drops to 0 W as soon as the CT reply
    carries a non-zero *_dchrg_power (here A_dchrg_power, field 20, while it
    sits on phase C), and resumes when the field is 0 again.  A CT002
    emulator that reports a full battery's PV passthrough there makes its
    other batteries switch on and off (AstraMeter issue #763)."""
    from marsemu import House, connect_house, configure_self_consumption
    from marsemu.plant.venus3_cli import ct_fields
    v = _venus_whole(kind, 0.5)
    house = House({"A": 0.0, "B": 0.0, "C": -800.0})
    window = [None]
    polls = [0]

    def meter(data, addr):
        polls[0] += 1
        f = ct_fields(data)
        on = window[0] is not None and window[0][0] <= v.time < window[0][1]
        return _ct_reply(f, house.grid(), polls[0], {20: "300"} if on else None)
    connect_house(v, house, meter=meter, phase="C")
    configure_self_consumption(v)
    try:
        v.run(150, until=lambda: v.ac_power < -700 and abs(house.grid()["C"]) < 50)
        assert v.ac_power < -700, f"never charged from the export: {v.status()}"
        t = v.time
        window[0] = (t + 1, t + 21)
        v.run(12)
        assert abs(v.ac_power) < 20, f"still charging with A_dchrg_power set: {v.ac_power:.0f} W"
        v.run(25, until=lambda: v.ac_power < -700)
        assert v.ac_power < -700, f"did not resume after the field cleared: {v.ac_power:.0f} W"
    finally:
        v.close()


@pytest.mark.firmware
@pytest.mark.parametrize("soc,detects", [(0.66, False), (0.85, True)])
def test_venus3_skips_phase_detection_below_its_backup_soc(soc, detects):
    """Venus E 3.0 (151) with the depth of discharge at 30 (cut-off 70 %):
    below the cut-off it never runs its phase detection, keeps polling the CT
    as phase 0 (inspection) and does not charge even from an export; above
    it, it finds its phase and charges (AstraMeter issue #703)."""
    from marsemu import House, connect_house
    v = _venus_whole("e3", soc)
    house = House({"A": 0.0, "B": -800.0, "C": 0.0})
    meter = connect_house(v, house, phase="B")
    subs = []
    v.control.on("mqtt_subscribe", subs.append)
    try:
        v.run(60, until=lambda: bool(subs))
        assert subs
        for cmd in ("cd=56,dod=30", "cd=2,md=0", "cd=18,meter=3,mac=112233445566"):
            v.run(2)
            v.control.mqtt_inject(subs[0], cmd)
        v.run(120, until=lambda: v.ac_power < -700)
        phase = next(iter(meter.reports.values()), ("", ""))[0]
        if detects:
            assert phase == "B" and v.ac_power < -700, f"phase {phase!r}, {v.status()}"
        else:
            assert phase == "0", f"left inspection: phase {phase!r}"
            assert abs(v.ac_power) < 20, f"charged below the cut-off: {v.status()}"
    finally:
        v.close()


@pytest.mark.firmware
def test_two_b2500_detecting_at_once_both_give_up_until_rearmed_one_by_one():
    """Two B2500 HMJ-2 (116) on phases A and C behind one CT, both given the
    CT at the same moment (as when both are switched to self-adaptation at
    once): their phase probes overlap, each sees two phases move, and both
    are stuck in phase 0 in their polls, not steering.  Selecting the meter
    again, one battery at a time, lets each find its phase (AstraMeter issue
    #559).  Runs both devices on one timeline (run_together)."""
    from marsemu import B2500, House, connect_house, run_together
    from marsemu.fc41d.module import Fc41dConfig
    from marsemu.plant.venus3_cli import ct_fields
    files = sorted(glob.glob(f"{FW}/HMJ-2/V116/*.bin"))
    if not files:
        pytest.skip("B2500 HMJ-2 V116 not available")
    ct = "02b25060e884"

    def ident(n):
        return {"uid": bytes([0x40 + n] * 12),
                "fc41d": Fc41dConfig(wifi_mac=f"c8:47:8c:00:{n:02x}:01", ip=f"192.168.1.{50 + n}")}
    left = B2500(files[0], inverter_w=[300, 300], control_kwargs=ident(1))
    right = B2500(files[0], inverter_w=[300, 300], control_kwargs=ident(2))
    house = House({"A": 300.0, "B": 0.0, "C": 300.0})
    phases, polls = {}, [0]

    def meter(data, addr):                     # one CT for both, relaying the grid
        f = ct_fields(data)
        polls[0] += 1
        phases[addr[0]] = f[4]
        return _ct_reply(f, house.grid(), polls[0], ct_mac=ct)
    topics = {}
    for name, dev, phase in (("L", left, "A"), ("R", right, "C")):
        connect_house(dev, house, meter=meter, phase=phase, name=name)
        dev.control.on("mqtt_subscribe", lambda t, name=name: topics.setdefault(name, t))

    def send(name, payload):
        (left if name == "L" else right).control.mqtt_inject(topics[name], payload)
    devices = [left, right]

    def at(t):                                  # run until emulated time t
        run_together(devices, t - left.time)
    try:
        at(30)
        assert len(topics) == 2
        send("L", f"cd=27,meter=3,mac={ct}")    # both at once
        send("R", f"cd=27,meter=3,mac={ct}")
        at(32)
        send("L", "cd=18,md=1")
        send("R", "cd=18,md=1")
        at(150)
        # stuck: still phase 0 two minutes on (each either holds its probe
        # output or has switched off, depending on how the probes overlapped)
        assert phases == {"192.168.1.51": "0", "192.168.1.52": "0"}, phases
        for name, t in (("L", 150), ("R", 300)):  # one at a time
            send(name, "cd=27,meter=0")
            at(t + 3)
            send(name, f"cd=27,meter=3,mac={ct}")
            at(t + 5)
            send(name, "cd=18,md=1")
            at(t + 150)
        assert phases == {"192.168.1.51": "A", "192.168.1.52": "C"}, phases
        assert abs(sum(house.grid().values())) < 60, f"house not covered: {house.grid()}"
    finally:
        for d in devices:
            d.close()


@pytest.mark.firmware
def test_b2500_holds_its_output_while_a_detecting_battery_reports_discharge():
    """B2500 HMJ-2 (116): while the CT reply's x_dchrg_power (field 19, the
    batteries still detecting their phase) is non-zero, it does not raise its
    output however much import the reply shows; the per-phase *_dchrg_power
    fields have no such effect.  A neighbour stuck mid-probe at full output
    therefore freezes it until that probe times out."""
    from marsemu import B2500, House, connect_house, configure_self_consumption
    from marsemu.plant.venus3_cli import ct_fields
    files = sorted(glob.glob(f"{FW}/HMJ-2/V116/*.bin"))
    if not files:
        pytest.skip("B2500 HMJ-2 V116 not available")
    b = B2500(files[0])
    house = House({"A": 400.0})
    override = {}
    polls = [0]

    def meter(data, addr):
        polls[0] += 1
        f = ct_fields(data)
        g = dict(house.grid())
        if override.get("grid") is not None:
            g["A"] = override["grid"]
        return _ct_reply(f, g, polls[0], override.get("fields"))
    connect_house(b, house, meter=meter)
    configure_self_consumption(b)
    try:
        b.run(100)
        settled = 0                 # past its phase detection, which may fail once and run again
        while settled < 3 and b.time < 260:
            b.run(10)
            settled = settled + 1 if abs(house.grid()["A"]) < 15 else 0
        assert abs(house.grid()["A"]) < 15, f"never covered the load: {b.status()}"
        steady = b.ac_power
        # a reply that keeps asking for 100 W more, with a detecting battery discharging
        override.update(grid=100.0, fields={19: "800"})
        b.run(40)
        assert abs(b.ac_power - steady) < 20, f"raised its output to {b.ac_power:.0f} W"
        override["fields"] = {20: "1000", 21: "800"}    # per-phase discharge: no hold
        b.run(40)
        assert b.ac_power > steady + 200, f"held at {b.ac_power:.0f} W without x_dchrg"
    finally:
        b.close()


@pytest.mark.firmware
def test_ui_session_b2500_steers_and_logs_every_bus():
    """The dashboard's session around a B2500: the firmware steers the grid to
    about 0 W, and every bus the dashboard draws shows up in its log."""
    import time
    from marsemu.ui.session import B2500Session
    files = sorted(glob.glob(f"{FW}/HMJ-2/V116/*.bin"))
    if not files:
        pytest.skip("B2500 HMJ-2 V116 not available")
    s = B2500Session(files[0], pv=(300, 280), load=420, speed=0)
    s.start()
    try:
        deadline = time.time() + 600
        # the phase detection may fail once (the firmware loses a module message and with it
        # the meter for 15 s); the setup then selects the mode again
        settled = 0
        while (t := s.read()["snapshot"]["t"]) < 240 and settled < 10 and time.time() < deadline:
            if s.read()["snapshot"]["error"]:
                break
            settled = settled + 1 if t > 80 and abs(s.read()["snapshot"]["grid"]) < 60 else 0
            time.sleep(0.5)
        r = s.read()
    finally:
        s.stop()
    snap = r["snapshot"]
    assert snap["error"] is None
    assert snap["version"] == "116" and snap["device_type"] == "HMJ-2"
    assert abs(snap["grid"]) < 60, snap["grid"]
    assert {"USART1", "RF", "MQTT", "I2C2", "UART5"} <= {e["ch"] for e in r["events"]}
    assert snap["mcu"]["regs"]["TIM8_CCR3"] and snap["mcu"]["irqs"]
    assert len(r["history"]) > 100


@pytest.mark.firmware
def test_ui_session_venus_mini_steers_and_logs_its_uarts():
    """The dashboard's session around a Venus E Mini: the setup, the phase
    detection and the regulation run, and both internal UARTs show up."""
    import time
    from marsemu.ui.session import VenusMiniSession
    s = VenusMiniSession(_mini_image(), load=500, soc=60, speed=0, poll_s=10)
    s.start()
    try:
        deadline = time.time() + 600
        while (n := s.read()["snapshot"])["t"] < 90 and not n["error"] and time.time() < deadline:
            if abs(n["grid"]) < 60 and n["ac"] > 400:       # it regulates; the rest is there by then
                break
            time.sleep(0.5)
        r = s.read()
    finally:
        s.stop()
    snap = r["snapshot"]
    assert snap["error"] is None and snap["model"] == "Venus E Mini"
    assert snap["version"] == "309" and snap["device_type"] == "VNSEMINI-0"
    assert abs(snap["grid"]) < 60 and snap["ac"] > 400, (snap["grid"], snap["ac"])
    assert snap["bms"]["soc"] is not None and snap["inverter"]["meter_ok"]
    assert {"UART4", "UART5", "USART2", "RF", "MQTT"} <= {e["ch"] for e in r["events"]}
    assert snap["can"]["by_dir"]["control→dcdc"] > 50


UI_SESSIONS = [
    ("venusd-module", "VNSD-0/Control/151", "VNSD-0/BMS/118"),
    ("venusd", "VNSD-0/Control/151", "VNSD-0/BMS/118"),
    ("venusa", "VNSA-0/Control/151", "VNSA-0/BMS/115"),
    ("jupiter-cplus", "JPLS-8H/143", "JPLS-8H/37"),
    ("jupiter-bms-model", "JPLS-8H/143", None),
]


@pytest.mark.firmware
@pytest.mark.parametrize("name,control,bms", UI_SESSIONS, ids=[u[0] for u in UI_SESSIONS])
def test_ui_session_steers(name, control, bms):
    """The dashboard's sessions for the Venus D and A and the Jupiter: the
    firmware steers the grid to about 0 W and the CAN bus is decoded."""
    import time
    from marsemu.ui import session as S
    if not EXTRA:
        pytest.skip("set MARSEMU_ARCHIVE to a firmware archive")
    ctl = sorted(glob.glob(f"{EXTRA}/**/{control}/*.bin", recursive=True))
    bmi = sorted(glob.glob(f"{EXTRA}/**/{bms}/*.bin", recursive=True)) if bms else [None]
    if not ctl or not bmi:
        pytest.skip(f"{control} / {bms} not in the archive")
    module = None
    if name.endswith("-module"):                # the Wi-Fi module runs its own firmware too
        packages = sorted(glob.glob(f"{EXTRA}/**/{control.split('/')[0]}/FC41D/*/*.rbl", recursive=True))
        if not packages:
            pytest.skip("no FC41D package in the archive")
        module = packages[-1]
    cls = {"venusd": S.VenusDSession, "venusa": S.VenusASession}.get(name.split("-")[0], S.JupiterSession)
    s = cls(ctl[0], bms=bmi[0], pv=(300, 300, 0, 0), load=500, speed=0, fc41d_firmware=module)
    s.start()
    try:
        deadline = time.time() + 900
        end = 160 if cls is S.JupiterSession else 90         # a Jupiter is online after about 90 s
        while (n := s.read()["snapshot"])["t"] < end and not n["error"] and time.time() < deadline:
            time.sleep(0.5)
        r = s.read()
    finally:
        s.stop()
    snap = r["snapshot"]
    assert snap["error"] is None and snap["version"]
    assert abs(snap["grid"]) < 60, snap["grid"]
    assert snap["mppt"]["dc"] > 0
    dirs = snap["can"]["by_dir"]
    assert dirs.get("control→inverter") and dirs.get("BMS→control") and dirs.get("control→MPPT")
    assert snap["bms"]["real"] == (bms is not None)
    assert bool(snap["fc41d"]["real"]) == (module is not None)


@pytest.mark.firmware
def test_ui_ct_session_answers_batteries():
    """The CT meter's own firmware answers the virtual batteries' polls,
    counting them per phase, with the grid its clamps measure through the
    metering chip: 600 W of house over three phases, 300 W from each battery."""
    import time
    from marsemu.ui.session import CtSession
    if not EXTRA:
        pytest.skip("set MARSEMU_ARCHIVE to a firmware archive")
    files = sorted(glob.glob(f"{EXTRA}/**/HME-4/124/*.bin", recursive=True))
    if not files:
        pytest.skip("CT002 HME-4 V124 not in the archive")
    s = CtSession(files[0], batteries=2, battery_w=300, load=600, speed=0)
    s.start()
    try:
        deadline = time.time() + 300
        while (n := s.read()["snapshot"])["t"] < 30 and not n["error"] and time.time() < deadline:
            time.sleep(0.5)
        snap = s.read()["snapshot"]
    finally:
        s.stop()
    assert snap["meter"]["replies"] >= 5
    assert [b["replies"] > 0 for b in snap["batteries"]] == [True, True]
    assert snap["meter"]["last"][8:10] == ["1", "1"]          # one battery on phase A, one on B
    assert snap["meter"]["clamps"] == {"A": -100.0, "B": -100.0, "C": 200.0}
    assert [int(v) for v in snap["meter"]["last"][4:8]] == [-100, -100, 200, 0]


@pytest.mark.firmware
def test_ui_ct003_session_reads_the_p1_meter():
    """The CT003 is a P1 reader: once its P1 line idles high it reads the
    utility meter's telegrams on USART3 and answers the batteries with them."""
    import time
    from marsemu.ui.session import CtSession
    if not EXTRA:
        pytest.skip("set MARSEMU_ARCHIVE to a firmware archive")
    files = sorted(glob.glob(f"{EXTRA}/**/HME-3/122/*.bin", recursive=True))
    if not files:
        pytest.skip("CT003 HME-3 V122 not in the archive")
    s = CtSession(files[0], batteries=2, battery_w=300, load=600, speed=0)
    s.start()
    try:
        deadline = time.time() + 300
        while (n := s.read()["snapshot"])["t"] < 30 and not n["error"] and time.time() < deadline:
            time.sleep(0.5)
        snap = s.read()["snapshot"]
    finally:
        s.stop()
    assert snap["meter"]["type"] == "HME-3" and snap["meter"]["source"] == "p1"
    assert snap["meter"]["last"][0] == "HME-3" and len(snap["meter"]["last"]) == 28
    assert [int(v) for v in snap["meter"]["last"][4:8]] == [-100, -100, 200, 0]


def _frame(cmd: int, payload: bytes = b"") -> bytes:
    body = bytes([0x73, 4 + len(payload) + 1, 0x23, cmd]) + payload
    x = 0
    for b in body:
        x ^= b
    return body + bytes([x])


def _venus3_ble_session(online=False, **kw):
    """A dashboard Venus E 3.0 session with its Bluetooth on a WebSocket, once
    the firmware advertises (with ``online``: once its MQTT session is up,
    the device fully booted); returns (session, server)."""
    import time
    from marsemu.blews import serve_ble_ws
    from marsemu.ui import session as S
    ctl, bms = _venus3_images()
    s = S.VenusE3Session(ctl, bms=bms, speed=0, **kw)
    s.start()
    srv = serve_ble_ws(lambda: s.emu, 0)
    deadline = time.time() + 600
    while time.time() < deadline:
        mod = s.emu.fc41d
        if mod.ble_adv and mod.ble_name and (
                not online or any(m.connected for m in mod.mqtt.values())):
            return s, srv
        time.sleep(0.5)
    srv.shutdown()
    s.stop()
    pytest.fail("the firmware never started advertising")


@pytest.mark.firmware
def test_venus3_answers_over_the_ble_websocket():
    """A WebSocket central (what hmjs' emulator transport is) reaches the
    control firmware: the device announces its advertised name, and a device
    info request comes back as one notification with a valid checksum."""
    import json
    from test_blews import Client
    s, srv = _venus3_ble_session(online=True)
    try:
        c = Client(srv.server_address[1])
        info, kind = c.recv()
        assert kind == 1
        info = json.loads(info)
        assert info["name"].startswith("MST_VNSE3_") and info["advertising"]
        # the first write, straight after connecting: the module holds it
        # until the firmware has taken the connection up (BLE_SETTLE_S)
        c.s.settimeout(10)
        c.send(_frame(0x04, b"\x01"))
        reply, kind = c.recv()
        while kind != 2:
            reply, kind = c.recv()
        assert reply[0] == 0x73 and reply[2] == 0x23 and reply[3] == 0x04
        assert b"type=VNSE3-0" in reply and b"dev_ver=151" in reply, reply
        x = 0
        for b in reply[:-1]:
            x ^= b
        assert x == reply[-1], reply.hex()
        c.close()
    finally:
        srv.shutdown()
        s.stop()


@pytest.mark.firmware
def test_hmjs_demo_reads_and_sets_the_emulated_venus3():
    """The hmjs demo in a browser, as "Open in hmjs" on the dashboard opens
    it: it finds the device, shows what the plant shows and its DoD setting
    reaches the firmware. Needs HMJS_DEMO (a built demo: hmjs/demo/dist) and
    Node with Playwright."""
    import functools
    import http.server
    import json
    import shutil
    import subprocess
    import threading
    demo = os.environ.get("HMJS_DEMO")
    if not demo or not os.path.isfile(os.path.join(demo, "index.html")):
        pytest.skip("set HMJS_DEMO to a built hmjs demo (hmjs/demo/dist)")
    node = shutil.which("node")
    if not node or subprocess.run([node, "-e", "require('playwright')"], capture_output=True).returncode:
        pytest.skip("needs Node with Playwright")
    web = http.server.ThreadingHTTPServer(
        ("127.0.0.1", 0), functools.partial(http.server.SimpleHTTPRequestHandler, directory=demo))
    threading.Thread(target=web.serve_forever, daemon=True).start()
    # as a user would, once the device has booted: while it brings up Wi-Fi
    # and MQTT, the firmware drops some of what arrives over Bluetooth
    s, srv = _venus3_ble_session(online=True, soc=63, load=437)
    try:
        script = os.path.join(os.path.dirname(__file__), "e2e", "hmjs_demo.cjs")
        r = subprocess.run([node, script, f"http://127.0.0.1:{web.server_address[1]}/",
                            f"ws://127.0.0.1:{srv.server_address[1]}/"],
                           capture_output=True, text=True, timeout=300)
        assert r.returncode == 0, r.stderr
        ui = json.loads(r.stdout.strip().splitlines()[-1])
        snap = s.read()["snapshot"]
    finally:
        srv.shutdown()
        s.stop()
        web.shutdown()
    assert "Venus E 3.0" in ui["device"]
    assert not ui["errors"], ui["errors"]
    assert abs(float(ui["soc"].split()[0]) - snap["pack"]["soc"]) < 3, (ui, snap["pack"])
    cells = [int(v) for v in ui["cells"].replace("mV", "").split(",")]
    assert len(cells) == 16 and all(3000 < v < 3600 for v in cells)
    assert ui["dod"] == "80 %"


@pytest.mark.firmware
def test_venus3_as_a_ble_peripheral():
    """The emulated Venus E 3.0 as a Bluetooth LE peripheral (Bumble, on an
    in-memory link): a central scans, finds the name the firmware set,
    connects, finds its service and gets its device info as a notification."""
    pytest.importorskip("bumble")
    import asyncio
    from bumble.controller import Controller
    from bumble.core import UUID
    from bumble.device import Device, Peer
    from bumble.hci import Address
    from bumble.host import Host
    from bumble.link import LocalLink
    from bumble.transport.common import AsyncPipeSink
    from marsemu.bleperiph import BlePeripheral
    from test_bleperiph import scan
    ctl, bms = _venus3_images()
    from marsemu.ui import session as S
    import time
    s = S.VenusE3Session(ctl, bms=bms, speed=0)
    s.start()
    deadline = time.time() + 600
    while not any(m.connected for m in s.emu.fc41d.mqtt.values()) and time.time() < deadline:
        time.sleep(0.5)                     # booted, as in the browser test
    link = LocalLink()
    p = BlePeripheral(s.emu, None, link=link).start()

    async def phone():
        c = Controller("phone", link=link)
        central = Device(name="phone", address=Address("F0:F0:F0:F0:F0:F0"), host=Host(c, AsyncPipeSink(c)))
        await central.power_on()
        address, name = await scan(central, 600)
        conn = await central.connect(address)
        peer = Peer(conn)
        await peer.request_mtu(247)
        await peer.discover_services()
        await peer.discover_characteristics()
        (ff01,) = peer.get_characteristics_by_uuid(UUID("FF01"))
        (ff02,) = peer.get_characteristics_by_uuid(UUID("FF02"))
        got = asyncio.Queue()
        await peer.subscribe(ff02, lambda v: got.put_nowait(bytes(v)))
        await ff01.write_value(_frame(0x04, b"\x01"))
        reply = await asyncio.wait_for(got.get(), 30)
        await conn.disconnect()
        return name, reply

    try:
        name, reply = asyncio.run_coroutine_threadsafe(phone(), p.loop).result(900)
    finally:
        p.close()
        s.stop()
    assert name.startswith("MST_VNSE3_")
    assert reply[3] == 0x04 and b"type=VNSE3-0" in reply and b"dev_ver=151" in reply, reply


@pytest.mark.firmware
def test_venus3_through_the_corebluetooth_peripheral():
    """The CoreBluetooth peripheral with the Venus E 3.0 firmware, macOS
    played by the stand-in of test_bleperiph_macos: the firmware's GATT
    setup and name reach "macOS", and a central's device info request comes
    back as a notification."""
    import time
    from types import SimpleNamespace
    from marsemu.bleperiph_macos import CoreBluetoothPeripheral
    from marsemu.ui import session as S
    from test_bleperiph_macos import MANAGERS, Central, fake_cb, until
    ctl, bms = _venus3_images()
    s = S.VenusE3Session(ctl, bms=bms, speed=0)
    s.start()
    deadline = time.time() + 600
    while not any(m.connected for m in s.emu.fc41d.mqtt.values()) and time.time() < deadline:
        time.sleep(0.5)
    MANAGERS.clear()
    p = CoreBluetoothPeripheral(SimpleNamespace(fc41d=s.emu.fc41d), cb=fake_cb()).start()
    mgr = MANAGERS[0]
    try:
        assert until(lambda: mgr.advertising, 10)
        assert mgr.adverts[-1]["kCBAdvDataLocalName"].startswith("MST_VNSE3_")
        phone = Central("F00D")
        mgr.subscribe(phone, "FF02")
        mgr.write(phone, "FF01", _frame(0x04, b"\x01"))
        assert until(lambda: mgr.sent, 30), "no notification"
        uuid, reply = mgr.sent[0]
    finally:
        p.close()
        s.stop()
    assert uuid == "FF02"
    assert reply[3] == 0x04 and b"type=VNSE3-0" in reply, reply


@pytest.mark.firmware
def test_hmi_connects_to_the_grid_and_feeds_in():
    """The Saturn M firmware observes the plant's grid (230 V, 50 Hz on the ADC
    and ECAP1), closes its relay and tracks the strings' maximum power points;
    its own report has the grid as the plant makes it."""
    files = sorted(glob.glob(f"{EXTRA}/**/HMI-1/Control/132/*.bin", recursive=True)) if EXTRA else []
    if not files:
        pytest.skip("HMI-1 132 (MARSEMU_ARCHIVE) needed")
    from marsemu.plant.hmi import Hmi
    h = Hmi(files[0], pv=[300.0, 250.0])
    subs, pubs = [], []
    h.control.on("mqtt_subscribe", subs.append)
    h.control.on("mqtt_publish", lambda t, p: pubs.append(p.decode("latin1")))
    h.run(120, until=lambda: h.plant.relay)
    assert h.plant.relay, f"relay still open after {h.time:.0f} s"
    h.run(10)
    e0 = [f.energy for f in h.plant.inputs]
    h.run(10)
    pv = [(f.energy - e) / 10 for f, e in zip(h.plant.inputs, e0)]
    # the firmware's MPPT works both strings (not yet at their maximum: see docs/devices.md)
    assert pv[0] > 0.5 * 300 and pv[1] > 0.3 * 250, pv
    # a message that arrives within some 20 ms of its first own one (cd=54, 1 s after it subscribed) makes it deaf
    # for good, whatever the instructions take (docs/internals.md)
    h.run(30, until=lambda: pubs)
    assert pubs
    h.run(1)
    # the start time of the firmware's receive timeout is never initialised: with the random RAM of strict
    # mode it drops the first message after power-on (docs/internals.md)
    for _ in range(2):
        h.control.mqtt_inject(subs[0], "cd=1")
        h.run(2)
    r = dict(kv.split("=", 1) for kv in pubs[-1].split(",") if "=" in kv)
    assert abs(int(r["grd_v"]) - 2300) < 30 and abs(int(r["grd_f"]) - 5000) < 10
    assert r["rel_s"] == "1"
    assert h.control.machine.strict and h.control.machine.violations() == []


@pytest.mark.firmware
def test_venus_d_serves_modbus_tcp_over_its_ethernet_chip():
    """Control 149 brings up the CH395 and answers Modbus TCP on socket 0, also after a reconnect."""
    import select
    import socket
    import struct

    from marsemu.plant.venusd import VenusD
    ctl = sorted(glob.glob(f"{EXTRA}/**/VNSD-0/Control/149/*.bin", recursive=True))
    bms = sorted(glob.glob(f"{EXTRA}/**/VNSD-0/BMS/118/*.bin", recursive=True))
    if not ctl or not bms:
        pytest.skip("Venus D control 149 / BMS 118 not in the archive")
    v = VenusD(ctl[0], bms[0], ch395=True)

    def read(sock, reg):
        sock.sendall(struct.pack(">HHHBBHH", 1, 0, 6, 1, 3, reg, 1))
        reply = []

        def answered():
            if not reply and select.select([sock], [], [], 0)[0]:
                reply.append(sock.recv(64))
            return bool(reply)

        v.run(10, until=answered)
        assert reply and reply[0][7] == 3, f"no answer for register {reg}: {reply}"
        return struct.unpack(">H", reply[0][9:11])[0]

    try:
        v.run(40)
        assert not v.ch395.unknown, "commands the model does not know"
        for _ in range(2):                       # the second round reconnects
            with socket.create_connection(("127.0.0.1", v.ch395.host_port)) as sock:
                assert read(sock, 30200) == 149
            v.run(1)
    finally:
        v.close()
    with pytest.raises(OSError):                 # closing the device releases the port
        socket.create_connection(("127.0.0.1", v.ch395.host_port), timeout=1)
