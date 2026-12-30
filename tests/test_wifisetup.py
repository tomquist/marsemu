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
        assert uuid == "ff01"
        u.rx.clear()
        write(data, uuid)
        assert bytes(data) in u.rx, "the MCU gets it"
        got.append(bytes(data))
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


def test_the_setup_does_not_use_somebody_elses_connection():
    m, f, setup, got = device()
    while not f.ble_connected:
        m.advance(0.1)
    f.on_tx(b"AT+QBLEDISCONN\r\n")
    assert not f.ble_connected and setup.pending
    f.ble_connect()                             # another phone
    m.advance(30)
    assert f.ble_connected and not got and not setup.pending


def test_the_setup_tries_again_when_the_connection_is_lost_before_the_command():
    m, f, setup, got = device()
    while not f.ble_connected:
        m.advance(0.1)
    f.ble_disconnect()
    f.on_tx(b"AT+QBLEADVSTART\r\n")
    m.advance(10)
    assert len(got) == 1
