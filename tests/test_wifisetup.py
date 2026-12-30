import pytest

from marsemu.update import app_frame
from marsemu.wifisetup import WifiSetup
from test_fc41d import BLE_SERVICE, module

PRESET = b"AT+QSTAAPINFODEF=Preset,12345678\r\n"


def device(new=True, **cfg):
    """A device that gives the module a preset network, and what a phone sends it."""
    m, f, u = module(ble_rx_mode="raw", **cfg)
    setup, got = WifiSetup(f, new), []
    write = f._ble_deliver

    def deliver(data, uuid):
        got.append(bytes(data))
        write(data, uuid)
    f._ble_deliver = deliver
    for cmd in (*BLE_SERVICE, PRESET.strip()):
        f.on_tx(cmd + b"\r\n")
        m.advance(0.05)
    return m, f, setup, got


def test_a_new_device_gets_the_network_over_bluetooth():
    m, f, setup, got = device()
    m.advance(9)
    assert got == [app_frame(0x05, b"EmuNet<.,.>emulator")] and setup.pending
    f.on_tx(b"AT+QSTAAPINFODEF=EmuNet,emulator\r\n")
    m.advance(4)
    assert f.got_ip and not f.ble_connected and not setup.pending
    f.on_tx(PRESET)                             # the owner's choice from now on
    m.advance(30)
    assert len(got) == 1 and not f.got_ip


@pytest.mark.parametrize("new,cfg", [(False, {}), (True, {"wifi_provisioned": False})])
def test_a_device_in_use_or_without_wifi_is_left_alone(new, cfg):
    m, f, setup, got = device(new, **cfg)
    m.advance(30)
    assert not got and not f.ble_connected and not f.got_ip


def test_somebody_elses_phone_comes_first():
    m, f, setup, got = device()
    f.ble_connect()
    m.advance(30)
    assert not got and f.ble_connected and not setup.pending


def test_a_device_that_does_not_take_it_is_asked_once():
    m, f, setup, got = device()
    m.advance(60)
    assert len(got) == 1 and not f.ble_connected and not setup.pending
