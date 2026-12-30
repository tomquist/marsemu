"""The FC41D's own firmware on the emulated BK7231N, one run per package.

Needs the packages (``.rbl``) of a firmware archive, so it only
runs with ``MARSEMU_ARCHIVE=... pytest -m firmware``.  The test plays the MCU.
"""
import glob
import hashlib
import os
import re
import socket
import time

import pytest

from marsemu.core.machine import Machine
from marsemu.fc41d.firmware import SERVER_KEY, Fc41dFirmware, UnsupportedModuleFirmware, load_image, server_certificate
from marsemu.fc41d.module import Fc41d, Fc41dConfig, cert_checksum
from marsemu.fc41d.net import Network
from marsemu.periph import n32g45x

pytestmark = pytest.mark.firmware
EXTRA = os.environ.get("MARSEMU_ARCHIVE", "")
BLE_SERVICE = [b"AT+QBLEINIT=2", b"AT+QBLENAME=MST_TEST", b"AT+QBLEGATTSSRV=ff00", b"AT+QBLEGATTSCHAR=ff01",
               b"AT+QBLEGATTSCHAR=ff02", b"AT+QBLEADVSTART"]


def packages():
    """The archive's packages for the FC41D, each once: [(version, path)]."""
    seen = {}
    for path in sorted(glob.glob(f"{EXTRA}/**/*.rbl", recursive=True)) if EXTRA else []:
        data = open(path, "rb").read()
        try:
            load_image(data)
        except UnsupportedModuleFirmware:              # another module's (SMR-0)
            continue
        seen.setdefault(hashlib.sha256(data).digest(), (os.path.basename(os.path.dirname(path)), path))
    return sorted(seen.values()) or [("none", None)]


@pytest.fixture(params=packages(), ids=lambda p: p[0])
def package(request):
    if request.param[1] is None:
        pytest.skip("set MARSEMU_ARCHIVE to a firmware archive")
    return open(request.param[1], "rb").read()


class Mcu:
    """What the module is soldered to: a UART and a clock."""
    name = "TEST"

    def __init__(self, image, net=None, state_dir=None, **cfg):
        self.m = Machine()
        n32g45x.build(self.m)
        self.rx = bytearray()
        self.events = []
        self.f = Fc41dFirmware(self.m, net or Network(), Fc41dConfig(**cfg), image, state_dir)
        self.f.attach(self)
        for name in ("mqtt_publish", "mqtt_subscribe", "mqtt_message", "ble_notify", "ble_state", "ble_adv", "http",
                     "tcp_send", "wifi"):
            self.f.on(name, lambda *a, name=name: self.events.append((name,) + a))
        self.f.power_on()

    def inject(self, data):
        self.rx += data

    def wait(self, what, seconds=10.0):
        """Run until the module has sent ``what`` (bytes), or ``what()`` is true."""
        done = what if callable(what) else lambda: what in self.rx
        clock, end = self.m.clock, self.m.clock.seconds + seconds
        while not done():
            assert clock.seconds < end, f"no {what} after {seconds} s: {bytes(self.rx[-300:])}"
            self.m.advance(0.001)
        return self

    def run(self, seconds):
        end = self.m.clock.seconds + seconds
        return self.wait(lambda: self.m.clock.seconds >= end, seconds + 1)

    def ask(self, line, answer=b"OK\r\n", seconds=10.0):
        self.rx.clear()
        self.f.on_tx(line + b"\r\n")
        self.wait(answer, seconds)
        return bytes(self.rx)

    def online(self):
        return self.wait(lambda: self.f.got_ip and self.f.booted, 15).run(0.3)

    def upload(self, kind, data):
        self.ask(b'AT+QSSLCERT="%s",2,%d' % (kind, len(data)), b"CONNECT")
        self.rx.clear()
        self.f.on_tx(data)
        self.wait(b"OK\r\n")

    def mqtt(self, host=b"broker.example.com"):
        for kind, data in ((b"CA", server_certificate("a CA")), (b"User Cert", server_certificate("a device")),
                           (b"User Key", SERVER_KEY)):
            self.upload(kind, data.encode())
        self.ask(b'AT+QSSLCFG="verify",0,2')
        self.ask(b'AT+QMTCFG="ssl",0,1,0')
        self.ask(b'AT+QMTOPEN=0,"%s",8883' % host, b"+QMTOPEN: 0,0", 20)
        self.ask(b'AT+QMTCONN=0,"client"', b"+QMTCONN: 0,0,0")
        self.ask(b'AT+QMTSUB=0,1,"dev/ctrl",0', b"+QMTSUB: 0,1,0,0")


def has(t, ca):
    answer = t.ask(b"AT+QSSLCERT?")
    if b'"CA",1\r\n' not in answer:            # the 2024 build gives no checksums
        assert f'"CA",1,{cert_checksum(ca):x}\r\n'.encode() in answer


def test_joins_and_talks_mqtt_over_tls(package):
    t = Mcu(package).online()
    assert b"+QGETIP:ip:192.168.1.50" in t.ask(b"AT+QGETIP=station")
    assert b":" + t.f.cfg.version.encode() + b"\r\n" in t.ask(b"AT+QVERSION")
    t.mqtt()
    has(t, server_certificate("a CA").encode())
    assert ("mqtt_subscribe", "dev/ctrl") in t.events
    t.rx.clear()
    t.f.mqtt_deliver("dev/ctrl", b"cd=1")
    assert ("mqtt_message", "dev/ctrl", b"cd=1") in t.events
    t.wait(b"cd=1")
    t.f.on_tx(b'AT+QMTPUB=0,0,0,0,"dev/state",5,"hello"\r\n')
    t.wait(lambda: ("mqtt_publish", "dev/state", b"hello") in t.events)


def test_http_and_udp(package):
    net = Network(sockets="real")
    net.add_http_rule("getDate", 200, b"_2026_01_02")
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.bind(("127.0.0.1", 0))
    with s:
        port = s.getsockname()[1]
        net.listen_offset = 20000
        t = Mcu(package, net).online()
        t.ask(b'AT+QHTTPCFG="url","http://www.example.com/getDate?x=1"')
        t.ask(b"AT+QHTTPGET=60", b"+QHTTPGET: 0,200,11", 20)
        assert b"_2026_01_02" in t.ask(b"AT+QHTTPREAD=60", b"+QHTTPREAD: 0")
        t.ask(b'AT+QIOPEN=0,"UDP SERVICE","192.168.1.50",0,12345,1', b"+QIOPEN: 0,0")
        s.sendto(b"ping-from-outside", ("127.0.0.1", 32345))
        s.settimeout(0.2)
        end = time.monotonic() + 5
        while b"ping-from-outside" not in t.rx and time.monotonic() < end:
            t.run(0.02)
        assert b"ping-from-outside" in t.rx and port


def test_a_meter_answers_a_broadcast_poll(package):
    net = Network()
    net.udp_handler = lambda s, data, dest: net.udp_reply(s, b"answer to " + data, dest)
    t = Mcu(package, net).online()
    t.ask(b'AT+QIOPEN=1,"UDP SERVICE","192.168.1.255",12345,22222,1', b"+QIOPEN: 1,0")
    for poll in (b"poll1", b"poll2"):
        t.f.on_tx(b'AT+QISEND=1,5,"%s","192.168.1.255",12345\r\n' % poll)
        t.wait(b"answer to " + poll)


def test_bluetooth(package):
    t = Mcu(package).wait(b"ready").run(0.5)
    for line in BLE_SERVICE:
        t.ask(line)
    t.wait(lambda: t.f.ble_adv)
    t.f.ble_connect()
    t.wait(lambda: ("ble_state", "connected") in t.events)
    t.f.ble_write(b"\x73\x06\x23\x01\x02\x55")
    t.wait(b"\x73\x06\x23\x01\x02\x55")
    t.ask(b"AT+QBLETRANMODE=ff02")
    t.f.on_tx(b"\x73\x05\x23\x01\x54")
    t.wait(lambda: ("ble_notify", "ff02", b"\x73\x05\x23\x01\x54") in t.events)
    t.f.ble_disconnect()
    t.wait(lambda: ("ble_state", "disconnected") in t.events)
    t.wait(lambda: t.f.ble_adv)


def test_bluetooth_clients_come_and_go(package):
    t = Mcu(package).wait(b"ready").run(0.5)
    t.f.ble_connect()                           # too early, and off again
    t.f.ble_disconnect()
    assert not t.f.ble_connected
    for line in BLE_SERVICE:
        t.ask(line)
    t.wait(lambda: t.f.ble_adv)
    for text in (b"first", b"second"):          # the next one comes at once
        t.rx.clear()
        t.f.ble_connect()
        t.f.ble_write(text)
        t.wait(text)
        t.f.ble_disconnect()
    t.f.ble_connect()
    t.f.ble_write(b"third")
    t.wait(b"third")
    t.f.ble_write(bytes(600))                   # no phone could: only a warning
    t.f.ble_write(b"x", "abcd")
    t.events.clear()
    t.f.on_tx(b"AT+QRST\r\n")
    t.wait(lambda: ("ble_state", "disconnected") in t.events, 2)
    assert not t.f.chip.ble.central.connected


def test_networks_and_secrets(package, tmp_path):
    lines = []
    t = Mcu(package, state_dir=str(tmp_path), password="")      # an open one
    t.f.on("at_rx", lines.append)
    t.online()
    t.upload(b"User Key", SERVER_KEY.encode())
    t.ask(b"AT+QSSLCERT?")
    assert not any(part in "\n".join(lines) for part in SERVER_KEY.split("\n")[1:3])
    t.ask(b"AT+QSTAAPINFO=never,a,b,c,", b"ERROR")
    assert t.f.cfg.ssid == t.f.ap.ssid == "EmuNet"
    name = "Büro \u2603"
    t.ask(f"AT+QSTAAPINFODEF={name},päss wörd".encode())
    assert t.f.stored == (name, "päss wörd")
    t.wait(lambda: not t.f.got_ip, 10).run(15)
    assert not t.f.got_ip                       # there is no such network
    t.f.save()
    t = Mcu(package, state_dir=str(tmp_path), ssid=name, password="päss wörd").online()
    t.f.save()
    t = Mcu(package, state_dir=str(tmp_path), wifi_provisioned=False).run(8)
    assert not t.f.wifi_up


def test_another_package_takes_over_the_state(package, tmp_path):
    others = [open(p, "rb").read() for _, p in packages()]
    t = Mcu(others[others.index(package) - 1], state_dir=str(tmp_path)).online()
    t.f.save()
    t = Mcu(package, state_dir=str(tmp_path)).online()
    t.f.save()
    (tmp_path / "fc41d-firmware.json").write_text("")
    Mcu(package, state_dir=str(tmp_path)).online()


def test_reconnects_restarts_and_remembers(package, tmp_path):
    t = Mcu(package, state_dir=str(tmp_path)).online()
    t.upload(b"CA", b"kept across power cycles")
    t.f.wifi_disconnect()
    t.wait(b"WLAN_DISCONNECTED", 30)
    assert not t.f.got_ip
    t.f.wifi_restore()
    t.wait(lambda: t.f.got_ip, 60)
    t.rx.clear()
    t.f.on_tx(b"AT+QRST\r\n")
    t.wait(b"ready", 15)
    t.wait(lambda: t.f.got_ip, 15).run(1.0)
    t.f.power_off()
    t.rx.clear()
    t.f.power_on()
    t.wait(b"GOT_IP", 15)
    assert b"ready" in t.rx                     # a B2500 misses an address that comes before it
    t.f.save()
    t = Mcu(package, state_dir=str(tmp_path), ssid="ignored").online()
    has(t, b"kept across power cycles")


def test_updates_itself(package, tmp_path):
    """The newest package installs; a signed one where the firmware knows those
    (an older one stores it as it is, and the bootloader does not take it)."""
    signs = b"QLSECFOTA" in load_image(package)
    new = [d for d in (open(p, "rb").read() for _, p in packages()) if signs or not d.startswith(b"QLSECFOTA")][-1]
    net = Network()
    net.add_http_rule("module.rbl", 200, new)
    t = Mcu(package, net, state_dir=str(tmp_path)).online()
    t.rx.clear()
    t.f.on_tx(b'AT+QWLANOTA="http://fw.example.com/module.rbl"\r\n')
    t.wait(lambda: t.f.chip.updated is not None, 90)
    assert t.f.chip.updated == load_image(new)
    t.wait(b"ready", 15).online()
    want = t.ask(b"AT+QVERSION")
    t.f.save()
    assert Mcu(package, state_dir=str(tmp_path)).online().ask(b"AT+QVERSION") == want


def test_keeps_real_time(package):
    """Idle and connected, the module's share of a virtual second is small."""
    t = Mcu(package).online()
    t0 = time.process_time()
    t.run(10)
    assert time.process_time() - t0 < 5.0


#: what the device firmwares send, and what they ask for
CONVERSATION = [
    b"AT", b"AT+QVERSION", b"AT+QWLMAC", b"AT+QSTAST", b"AT+QGETWIFISTATE", b"AT+QGETIP=station", b"AT+QSTAAPINFODEF?",
    b"AT+QWSCAN", b"AT+QTIME", b"AT+QNTP", b'AT+QPING="192.168.1.1"', b"AT+QPING=192.168.1.1", b"AT+QNOSUCH", b"AT+QSETBAUD?",
    b"AT+QBLENAME?", b"AT+QBLENAME=X", b"AT+QBLENAME?", b"AT+QBLEADDR?", b"AT+QBLESTAT", b"AT+QBLEINIT=2", b"AT+QBLEINIT?",
    b"AT+QBLEGATTSSRV=ff00", b"AT+QBLEGATTSCHAR=ff02", b"AT+QBLEADVSTART", b"AT+QBLESTAT", b"AT+QBLEGATTSNTFY=ff02,1,61",
    b"AT+QBLEADVSTOP", b"AT+QBLEDEINIT", b'AT+QSSLCERT="CA",2,5', b"abcde", b'AT+QSSLCERT="CA",1', b"AT+QSSLCERT?",
    b'AT+QSSLCERT="CA",0', b'AT+QSSLCERT="CA",1', b'AT+QSSLCFG="version",0', b'AT+QSSLCFG="ciphersuite",0',
    b'AT+QSSLCFG="ciphersuite",0,0x0005', b'AT+QSSLCFG="ciphersuite",0',
    b'AT+QSSLCFG="ciphersuite",0,0xffff', b'AT+QSSLCFG="verify",0,2', b'AT+QSSLCFG="verify",0',
    b'AT+QMTCFG="ssl",0', b'AT+QMTCFG="ssl",0,1,0', b'AT+QMTCFG="ssl",0', b'AT+QMTCFG="keepalive",0',
    b'AT+QMTCFG="keepalive",0,060', b'AT+QMTCFG="keepalive",0', b'AT+QMTCFG="version",0', b'AT+QMTCFG="datatype",0',
    b'AT+QMTCFG="session",0', b'AT+QMTCFG="timeout",0', b'AT+QMTCFG="will",0', "mqtt", b"AT+QMTOPEN?", b"AT+QMTCONN?",
    b'AT+QMTOPEN=0,"h",8883', b'AT+QMTSUB=0,1,"a/b",1', b'AT+QMTPUB=0,1,1,0,"t",2,"xy"', b'AT+QMTPUB=0,0,0,0,"t",2,"xy"',
    b'AT+QMTUNS=0,2,"a/b"', b"AT+QMTDISC=0", b"AT+QMTCLOSE=0", b"AT+QMTCONN?",
    b'AT+QHTTPCFG="url","http://www.example.com/getDate?x=1"', b'AT+QHTTPCFG="url"', b"AT+QHTTPGET=60", b"AT+QHTTPREAD=60",
    b"AT+QHTTPPOST=5,60,60", b"hello", b"AT+QHTTPREAD=60", b"AT+QHTTPREAD=60", b'AT+QHTTPCFG="response/output",1',
    b"AT+QHTTPGET=60",
    b'AT+QICFG="accept/mode"', b'AT+QICFG="transpktsize"', b'AT+QICFG="udp/broadcast"',
    b'AT+QIOPEN=1,"UDP SERVICE","192.168.1.255",12345,22222,0', b"AT+QISTATE?", b"AT+QISTATE=1",
    b'AT+QISEND=1,5,"poll1","192.168.1.255",12345', b"AT+QIRD=1,0", b"AT+QIRD=1,5", b"AT+QIRD=1,1500", b"AT+QISEND=1,0",
    b"AT+QICLOSE=1", b"AT+QICLOSE=1", b'AT+QIOPEN=1,"UDP SERVICE","192.168.1.255",12345,22222,1',
    b'AT+QISEND=1,5,"poll1","192.168.1.255",12345', b"AT+QIRD=1,0", b"AT+QIRD=1,5", b"AT+QICLOSE=1",
    b'AT+QIOPEN=1,"UDP SERVICE","192.168.1.255",12345,22222,2', b'AT+QIOPEN=3,"UDP","192.168.1.9",9,0,1',
    b'AT+QISEND=3,2,"hi"', b"AT+QICLOSE=3", b'AT+QIOPEN=2,"TCP LISTENER","192.168.1.50",0,80,0', b"AT+QISTATE?",
    b"AT+QICLOSE=2", b'AT+QIOPEN=2,"TCP","192.168.1.250",81,0,0', b"AT+QISTATE?",
    b'AT+QWLANOTA="http://fw.example.com/none.rbl"', b"AT+QWLANOTA=",
    "mqtt", b"AT+QSTASTOP", b"AT+QGETWIFISTATE", b"AT+QGETIP=station", b"AT+QSTAST", b"AT+QMTCONN?", b"AT+QTIME",
    b'AT+QIOPEN=2,"TCP","192.168.1.250",81,0,0', b"AT+QSTAAPINFODEF=EmuNet,emulator", b"AT+QMTCONN?",
]


class Model(Mcu):
    """The behavioural model in the module's place."""

    def __init__(self, version, net):
        self.m = Machine()
        n32g45x.build(self.m)
        self.rx = bytearray()
        self.f = Fc41d(self.m, net, Fc41dConfig(version=version))
        self.f.attach(self)
        self.f.power_on()


def test_the_model_answers_byte_for_byte_the_same(package):
    def lan():
        net = Network()
        net.udp_handler = lambda s, data, dest: net.udp_reply(s, b"answer to " + data, dest)
        net.add_http_rule("getDate", 200, b"_2026_01_02")
        net.add_http_rule("none", 404, b"")
        return net
    real = Mcu(package, lan()).online()
    if real.f.libretiny:
        pytest.skip("not the maker's firmware")
    model = Model(real.f.cfg.version, lan()).online()
    different = []
    for line in CONVERSATION:
        said = []
        for t in real, model:
            t.rx.clear()
            if line == "mqtt":
                t.mqtt()
            else:
                t.f.on_tx(line + b"\r\n" * line.startswith(b"AT"))
            slow = line != "mqtt" and line.split(b"=")[0] in (
                b"AT+QPING", b"AT+QHTTPGET", b"AT+QIOPEN", b"AT+QHTTPPOST", b"hello", b"AT+QTIME", b"AT+QWSCAN", b"AT+QSTAAPINFODEF")
            t.run(6 if slow and b"INFO" in line else 4 if slow and b"PING" in line else 1.6 if slow else 0.5)
            said.append(re.sub(rb"QTIME:\d+|\d{4}/\d\d/\d\d,[\d:]{8}|(?<=time=)\d+|(\+QSTASTAT:WLAN_DISCONNECTED\r\n)+",
                               lambda f: b"" if f.group().isdigit() else f.group()[:6], bytes(t.rx).lstrip(b"\r\n" if line == "mqtt" else b"")))
        if said[0] != said[1]:
            different.append((line, *said))
    assert not different, "\n".join(map(str, different))
    ready = []
    for t in real, model:                       # a restart: nothing is heard until it is ready
        t.rx.clear()
        t.f.on_tx(b"AT+QRST\r\n")
        for n in range(80):
            t.run(0.01)
            if b"ready" in t.rx:
                break
            if n < 55:
                t.f.on_tx(b"AT\r\n")
        ready.append(n * 0.01)
        assert t.rx.count(b"OK\r\n") == 1 and b"ready" in t.rx
        t.rx.clear()
        t.run(0.1).ask(b"AT+QBLENAME?", b"+QBLENAME:X")
    assert ready[0] == pytest.approx(ready[1], abs=0.05)
