"""Run the HMA pass-through decision in stock firmware with controlled inputs.

The focused tests supply RAM inputs and time for individual decisions.
The two boot tests use only sunlight, inverter loads and MQTT. In both cases
the plant sees GPIO, never the state number or the settings.
"""
import hashlib
import os
from pathlib import Path

import pytest

from marsemu import B2500, House, connect_house
from marsemu.fc41d.net import Network
from marsemu.plant.battery import LfpPack

pytestmark = pytest.mark.firmware

# Image, SHA-256, dispatch entry and exit, RAM shift, PV/output/direct switch routines.
IMAGES = [
    pytest.param(("V230/20250805102235318781332.bin",
                  "73d8f642a08dfed39b4f64090fb85d81498ca91f812fb22de657dcafd95a1a3f",
                  0x0801E264, 0x0801EF6E, 12, (0x08029E24, 0x08016C9C, 0x08029EA4)), id="V230.7"),
    pytest.param(("V232/20250811142555618dc1427.bin",
                  "c7e818e2b0008533c19ae286f5d023e207e840ae7e2f6e171fe9cda22531eb2c",
                  0x0801E530, 0x0801F244, 0, (0x0802A230, 0x08016EE8, 0x0802A2B0)), id="V232.2"),
]

CONVERTERS = 0xC0C0  # PB6, PB7, PB14, PB15
BOTH = 0x3000
FIRST = 0x2000


@pytest.fixture(params=IMAGES)
def firmware(request):
    name, digest, start, end, shift, routines = request.param
    path = Path(os.environ.get("MARSEMU_FIRMWARE", "firmware")) / "HMA-1" / name
    if not path.is_file():
        pytest.skip(f"missing {path}")
    image = path.read_bytes()
    assert hashlib.sha256(image).hexdigest() == digest, f"unexpected image at {path}"
    return image, start, end, shift, routines


@pytest.fixture
def board(firmware):
    image, start, end, shift, routines = firmware
    device = B2500(image, direct_pv=True, control_kwargs=dict(strict=True, strict_seed=42, network=Network()))
    try:
        m = device.control.machine
        m.bus.get("RCC").write32(0x18, 8)  # GPIOB clock
        gb = m.bus.get("GPIOB")
        gb.write32(0, 0x33333333)
        gb.write32(4, 0x33333333)
        m.add_code_hook(end, lambda cpu: cpu.stop("done"))
        yield device, start, end, shift, routines
    finally:
        device.close()


def test_stock_switch_channel_order(board):
    """Call each stock switch routine by channel, independently of the state machine."""
    device, _, end, _, routines = board
    m = device.control.machine
    gb = device.plant.gpiob
    gb.write32(12, 0)
    for routine, pins in zip(routines, ((6, 7), (15, 14), (13, 12))):
        for channel, pin in enumerate(pins):
            for enabled in (1, 0):
                m.set_reg("r0", channel)
                m.set_reg("r1", enabled)
                m.set_reg("lr", end | 1)
                m.set_reg("pc", routine | 1)
                assert m.run(cycles=30000) == "done"
                assert gb.regs[12] == enabled << pin
                assert not m.violations()


@pytest.fixture
def stock(board):
    device, start, _, shift, _ = board
    m = device.control.machine
    gb = device.plant.gpiob
    gb.write32(12, CONVERTERS)
    cfg, pack, pv = 0x20008AA3 - shift, 0x2000ABEF - shift, 0x2000D43B - shift
    m.write(0x20007800, bytes(0x8000))
    m.write(cfg + 12, bytes([4]))  # start in normal converter operation

    def dispatch(ms, *, split=False, tc_dis=False, fktc=False, full=True, soc=100, mv=(35000, 35000)):
        m.write(cfg + 108, bytes([split]))
        m.write(cfg + 110, bytes([tc_dis]))
        m.write(cfg + 128, bytes([fktc]))
        m.write(pack + 1, bytes([8 if full else 0]))
        m.write(pack + 83, soc.to_bytes(2, "little"))
        for offset, voltage in zip((50, 122), mv):
            m.write(pv + offset, voltage.to_bytes(4, "little"))
        m.write(0x20007872, (ms & 0xFFFF).to_bytes(2, "little"))
        m.set_reg("pc", start | 1)
        assert m.run(cycles=30000) == "done"
        assert not m.violations()
        pins = gb.regs[12] & (CONVERTERS | BOTH)
        if not pins & CONVERTERS:
            # The isolated dispatch has no PWM setup for normal operation.
            device.plant._read_refs()
            assert device.plant.status()["direct_on"] == [bool(pins & FIRST), bool(pins & 0x1000)]
            assert not m.violations()
        return m.read(cfg + 12, 1)[0], pins

    return dispatch


@pytest.mark.parametrize("split, switches", [(False, BOTH), (True, FIRST)])
@pytest.mark.parametrize("setting, blocked", [("tc_dis", 0), ("fktc", 12)])
def test_stock_switch_off_and_requalify(stock, split, switches, setting, blocked):
    def tick(ms, **settings):
        return stock(ms, split=split, **settings)

    assert tick(1) == tick(10000) == (4, CONVERTERS)
    assert tick(10001) == tick(10002) == tick(40001) == (1, 0)
    assert tick(40002) == (2, switches)
    assert tick(40003, **{setting: True}) == (blocked, 0)
    assert tick(40004) == tick(40005) == (0, 0)
    assert tick(50005) == tick(50006) == (1, 0)
    assert tick(80007) == (2, switches)  # across a 16-bit timer wrap


@pytest.mark.parametrize("soc", [35, 100])
def test_stock_soc_alone_does_not_qualify(stock, soc):
    for ms in (1, 10001, 10002, 40002):
        assert stock(ms, full=False, soc=soc) == (4, CONVERTERS)


@pytest.mark.parametrize("split, mv, switches", [
    (False, (0, 35000), BOTH),
    (False, (35000, 0), BOTH),
    (True, (0, 35000), 0),
    (True, (35000, 0), FIRST),
    (False, (9000, 9000), 0),
    (False, (61000, 61000), 0),
])
def test_stock_panel_qualification(stock, split, mv, switches):
    trace = [stock(ms, split=split, mv=mv) for ms in (1, 10001, 10002, 13003, 40002)]
    assert trace[:3] == [(4, CONVERTERS), (1, 0), (1, 0)]
    if switches:
        assert trace[3:] == [(1, 0), (2, switches)]
    else:
        assert trace[3:] == [(3, 0), (1, 0)]


def test_stock_full_flag_cannot_hold_pass_through_below_100(stock):
    # The flag starts the change, then a different check reads the numeric SOC.
    assert stock(1, soc=76) == (4, CONVERTERS)
    assert stock(10001, soc=76) == (1, 0)
    assert stock(10002, soc=76) == (0, 0)


def test_stock_pass_through_ends_when_soc_falls(stock):
    assert stock(1) == (4, CONVERTERS)
    assert stock(10001) == stock(10002) == (1, 0)
    assert stock(40002) == (2, BOTH)
    assert stock(40003, full=False) == (2, BOTH)
    assert stock(40004, full=False, soc=99) == (0, 0)


def test_stock_pass_through_from_boot(firmware):
    """No CPU hooks, register writes or injected pack flags. Let the pack reach full under charge."""
    image = firmware[0]
    device = B2500(image, pv=[300, 300], inverter_w=[100, 180], direct_pv=True,
                   pack=LfpPack(cells_n=14, capacity_ah=50, soc=1),
                   control_kwargs=dict(strict=True, strict_seed=42, network=Network()))
    try:
        connect_house(device, House({"A": 400}))
        topics = []
        device.control.on("mqtt_subscribe", topics.append)
        m = device.control.machine
        # Sample before each command. Allow for the pack to fill, the
        # qualification delay and the inverter trackers to start drawing.
        commands = {32: "cd=31,touchuan_disa=0", 145: "cd=31,touchuan_disa=1"}
        states = {}
        for sec in range(1, 150):
            device.run(1)
            states[sec] = device.status()
            if sec in commands:
                assert topics and device.control.mqtt_inject(topics[0], commands[sec])
        assert states[32]["direct_on"] == [False, False]
        assert states[145]["direct_on"] == [True, True]
        assert all(w > 0 for w in states[145]["direct_w"])
        assert states[149]["direct_on"] == [False, False]
        assert states[149]["direct_w"] == [0, 0]
        assert not any(s["afe_trips"] for s in states.values())
        assert not m.fault and m.reset_count == 1
        assert not [v for v in m.violations() if not v["note"]]
    finally:
        device.close()


def test_stock_pass_through_lasts_while_the_panels_give_enough(firmware):
    """The firmware watches the output current (a timeout, set to 30 s here) and the PV power (90 s)."""
    device = B2500(firmware[0], pv=[500, 500], inverter_w=[450, 450], direct_pv=True,
                   pack=LfpPack(cells_n=14, capacity_ah=50, soc=1), control_kwargs=dict(network=Network()))
    try:
        topics = []
        device.control.on("mqtt_subscribe", topics.append)
        device.run(32)
        for command in ("cd=23,id=65535,s=30", "cd=31,touchuan_disa=0") * 2:
            assert device.control.mqtt_inject(topics[0], command)
            device.run(2)
        device.run(180, until=lambda: all(device.status()["direct_on"]))
        for _ in range(100):
            device.run(1)
            assert device.status()["direct_on"] == [True, True], device.time
        assert device.status()["direct_w"] == [pytest.approx(450, abs=10)] * 2, "800 W are set"
        device.plant.set_pv([150, 150])
        start = device.time
        device.run(150, until=lambda: not any(device.status()["direct_on"]))
        assert 85 < device.time - start < 110
        device.run(40)
        s = device.status()
        assert s["out_on"] == [True, True] and sum(s["out_w"]) > 300, "the battery takes over"
    finally:
        device.close()
