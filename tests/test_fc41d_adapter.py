"""What surrounds the FC41D's own firmware: its flash, updates, bus and the servers' ends (no firmware needed)."""
import argparse
import socket
import ssl
import struct
import time

import pytest
from test_bk7231n import arm, make_rbl

from marsemu.bk7231n.chip import APP_BASE, DOWNLOAD_PARTITION, Bk7231n, factory_data, find_idle_loop
from marsemu.bk7231n.lan import ACK, FIN, RST, TcpConnection
from marsemu.bk7231n.services import HttpServer, MqttServer, Stream, ca_certificate, server_certificate
from marsemu.cli import image_info
from marsemu.core.machine import Machine
from marsemu.fc41d.firmware import Fc41dFirmware, UnsupportedModuleFirmware, image_version, load_image, with_checksum
from marsemu.fc41d.module import Fc41dConfig, MqttSession, cert_checksum
from marsemu.fc41d.net import Network
from marsemu.fc41d.options import add_network_options, module_port, network_config
from marsemu.periph import n32g45x


def image(name=b"FC41DTEST_HM.bin", size=0x11000):
    out = bytearray(b"\0" * size)
    out[:0x20] = arm(*[0xEAFFFFFE] * 8)                # b .
    text = b"\0" + name + b"\0Feb  3 2025\0\0" + b"14:05:29\0"
    out[0x1000:0x1000 + len(text)] = text
    return bytes(out)


def test_images_are_told_apart(tmp_path):
    assert image_version(image()) == "FC41DTEST_HM.bin_202502031405"
    assert image_version(b"nothing") == ""
    assert image_version(image().replace(b"Feb  3", b"Feb 31")) == "FC41DTEST_HM.bin"             # no such day
    assert load_image(make_rbl(image())) == image()
    # an ESPHome build says which firmware it stands in for
    assert image_version(image(b"LibreTiny v1\0FC41DX_HM.bin_202409090159")) == "FC41DX_HM.bin_202409090159"
    with pytest.raises(UnsupportedModuleFirmware, match="ota.rbl"):
        load_image(b"UF2\n" + bytes(508))
    cortex_m = struct.pack("<II", 0x28054800, 0x02054501) + bytes(0x20000)
    with pytest.raises(UnsupportedModuleFirmware, match="Cortex-M"):
        load_image(make_rbl(cortex_m))
    with pytest.raises(UnsupportedModuleFirmware, match="cannot read"):
        load_image(make_rbl(image())[:-16])
    for name, data in (("ok.rbl", image()), ("other.rbl", cortex_m)):
        (tmp_path / name).write_bytes(make_rbl(data))
    assert image_info(str(tmp_path / "ok.rbl"))["version"] == "FC41DTEST_HM.bin_202502031405"
    assert image_info(str(tmp_path / "other.rbl"))["supported"] is False


def test_the_dashboard_offers_module_firmware(tmp_path):
    from marsemu.ui.server import UiApp
    (tmp_path / "module.rbl").write_bytes(make_rbl(image()))
    (tmp_path / "other.rbl").write_bytes(make_rbl(struct.pack("<II", 0x28054800, 0x02054501) + bytes(0x20000)))
    roles = {i["name"]: (i["role"], i["supported"]) for i in UiApp(str(tmp_path)).images()}
    assert roles == {"module.rbl": ("fc41d", False), "other.rbl": ("device", False)}


def test_certificates_get_the_claimed_checksum():
    for want in (0, 0x7B67, 0xFFFF):
        data = with_checksum(server_certificate("x").encode(), want)
        assert cert_checksum(data) == want and data.startswith(b"-----BEGIN")


def test_factory_data_has_both_addresses():
    d = factory_data("02:00:00:00:00:0a", "02-00-00-00-00-0b")
    assert struct.unpack_from("<II", d) == (0x564C54, len(d) - 8)
    assert bytes.fromhex("02000000000a") in d and bytes.fromhex("02000000000b") in d


def test_the_bus_has_no_aborts():
    """Reads of nothing give 0; writes to nothing and to the flash are lost."""
    c = Bk7231n()
    c.load_app(arm(0xE3A00000,                         # r0 = 0
                   0xE3A01055, 0xE5801014,             # flash[0x14] = 0x55
                   0xE5902014,                         # r2 = flash[0x14]
                   0xE3A034EA, 0xE5831008, 0xE5934008,  # r3 = 0xEA000000: write, read r4
                   0xE2855001, 0xEAFFFFF6))
    before = c.m.code[0x14:0x18]
    c.m.reset()
    c.m.run(cycles=20000)
    assert c.m.fault is None and c.m.reg("R5") > 100
    assert c.m.code[0x14:0x18] == before
    assert (c.m.reg("R2"), c.m.reg("R4")) == (struct.unpack("<I", before)[0], 0)


@pytest.mark.parametrize("native", [True, False])
def test_time_is_counted_with_and_without_the_c_helper(native, monkeypatch):
    from marsemu.bk7231n import machine
    if native and machine.ON_BLOCK is None:
        pytest.skip("installed without a C compiler")
    if not native:
        monkeypatch.setattr(machine, "ON_BLOCK", None)
    c = Bk7231n()
    c.load_app(arm(0xE2855001, 0xE2866001, 0xEAFFFFFC))    # r5 += 1, r6 += 1, loop
    c.m.reset()
    seen = []
    c.m.clock.after_ms(1, lambda: seen.append(c.m.reg("R5")))
    c.m.run(seconds=0.002)
    loops = c.m.clock.hz * 0.001 / c.m.cpi / 3
    assert seen and abs(seen[0] - loops) < 3
    assert abs(c.m.reg("R5") - 2 * loops) < 5 and abs(c.m.clock.seconds - 0.002) < 1e-6


@pytest.mark.parametrize("native", [True, False])
def test_an_interrupt_is_taken_in_a_short_unmasked_window(native, monkeypatch):
    """Firmware unmasks for a few instructions and masks again before it sleeps."""
    from marsemu.bk7231n import machine
    if native and machine.ON_BLOCK is None:
        pytest.skip("installed without a C compiler")
    if not native:
        monkeypatch.setattr(machine, "ON_BLOCK", None)
    c = Bk7231n()
    window = [0xE321F01F] + [0xE1A00000] * 10 + [0xE321F0DF] + [0xE1A00000] * 500 + [0xEAFFFDFE]
    c.load_app(arm(*window))    # unmask, 10 nops, mask, 500 nops, loop
    c.m.reset()
    c.m.run(cycles=100)
    c.m.fiq_line = True
    entries = c.m.fiq_entries
    c.m.run(cycles=2500)        # two turns
    assert c.m.fiq_entries > entries


def test_a_write_to_the_flash_leaves_no_trace():
    c = Bk7231n()
    # r0 = 0; store r1-r4 there at once, then one more word, loop
    c.load_app(arm(0xE3A00000, 0xE880001E, 0xE5801020, 0xEAFFFFFB))
    before = c.m.code.raw
    c.m.reset()
    c.m.run(cycles=200)
    assert c.m.code.raw == before


def test_another_application_does_not_inherit_the_idle_loop():
    c = Bk7231n()
    c.load_app(arm(0xE2855001, 0xEAFFFFFD))
    c.m.set_idle_loop(APP_BASE)
    c.load_app(arm(0xE2855001, 0xEAFFFFFD))     # none in this one
    c.m.reset()
    c.m.run(cycles=60_000)
    assert c.m.reg("R5") > 10_000


def test_a_damaged_package_can_be_downloaded_again():
    c = Bk7231n()
    at, _ = DOWNLOAD_PARTITION
    package = make_rbl(image())
    c.m.flash[at:at + len(package) // 2] = package[:len(package) // 2]
    c.power_on()
    assert c.updated is None
    c.m.flash[at:at + len(package)] = package
    c.power_on()
    assert c.updated == image()


class FakeLan:
    def __init__(self):
        self.connections, self.sent, self.timers = {}, [], []

    def send_tcp(self, local, port, seq, ack, flags, data, opts):
        self.sent.append((seq, flags, bytes(data)))

    def after_ms(self, ms, fn):
        self.timers.append(fn)
        return type("Timer", (), {"cancel": lambda self: None})()


def opened(window=1000):
    lan = FakeLan()
    c = TcpConnection(lan, "example.com", (b"\1\2\3\4", 80), 5000)
    lan.connections[c.local, c.port] = c
    c.accept()
    c.receive(1, 0x1001, ACK, window, b"", None)
    c.rcv_nxt = 1
    lan.sent.clear()
    return lan, c


def test_tcp_waits_for_a_closed_window():
    lan, c = opened(window=0)
    c.send(b"x")
    for _ in range(30):
        lan.timers.pop()()
        c.receive(1, 0x1001, ACK, 0, b"", None)     # still no room
    assert c.state == "open"
    c.receive(1, 0x1001, ACK, 1000, b"", None)
    c.receive(1, 0x1002, ACK, 1000, b"", None)
    assert not c.out
    c.send(b"y")
    while c.state == "open":                        # nobody there any more
        lan.timers.pop()()
    assert lan.sent[-1][1] & RST and not lan.connections


def test_tcp_forgets_a_connection_it_closed_first():
    lan, c = opened()
    c.close()
    c.receive(1, 0x1002, ACK, 1000, b"", None)
    assert lan.connections
    c.receive(1, 0x1002, ACK | FIN, 1000, b"", None)
    assert not lan.connections


def test_the_idle_loop_is_found_by_the_tasks_name():
    code = bytearray(0x1000)
    code[0x400:0x400 + 28] = arm(0xE92D4010, 0xE3A00000, 0xE1A00000, 0xE1A00000, 0xEAFFFFFC, 0xE92D4010, 0xEAFFFFFD)
    code[0x800:0x808] = struct.pack("<II", APP_BASE + 0x900, APP_BASE + 0x400)
    for name in (b"idle\0", b"IDLE\0"):
        code[0x900:0x905] = name
        assert find_idle_loop(bytes(code)) == APP_BASE + 0x408
    code[0x900:0x905] = b"xxxx\0"
    assert find_idle_loop(bytes(code)) is None


def test_the_cpu_wakes_the_bluetooth_core():
    c = Bk7231n()
    c.power_on()
    ip, wake = c.ble.ip.base, c.sctrl.base + c.sctrl.BLE_WAKE
    c.m.bus.write(ip + 0x34, 32000)                     # a second
    c.m.bus.write(ip + 0x30, 7)
    assert c.ble.asleep
    start = c.ble.now()
    c.m.bus.write(wake, 1 << 27)
    while c.ble.asleep:
        c.m.clock.cycles = c.m.clock.next_deadline()
        c.m.clock.run_due()
    assert c.ble.now() - start < 2000                   # not the whole second
    assert c.m.bus.read(ip + 0x38) <= 3


def test_an_adc_calibration_is_over_at_once():
    c = Bk7231n()
    c.power_on()
    reg = next(p for p in vars(c).values() if getattr(p, "name", "") == "SARADC").base + 8
    c.m.bus.write(reg, 0x101)
    assert c.m.bus.read(reg) == 1


def test_the_retention_register_tells_a_watchdog_reset():
    c = Bk7231n()
    reg = c.sctrl.base + c.sctrl.RETENTION
    c.power_on()
    assert c.m.bus.read(reg) == 0
    c.m.bus.write(reg, 0x1234)
    c.m.last_reset = "watchdog"
    c.m.reset()
    assert c.m.bus.read(reg) == 0x11234
    c.m.bus.write(reg, 0x11234)                        # write 1 to clear
    assert c.m.bus.read(reg) == 0x1234


def test_the_bootloader_installs_a_download_once():
    c = Bk7231n()
    c.load_app(image())
    c.power_on()
    assert c.updated is None
    new = image(b"FC41DNEW.bin")
    at = DOWNLOAD_PARTITION[0]
    pkg = make_rbl(new)
    c.m.flash[at:at + len(pkg)] = pkg
    c.m.reset()
    assert c.updated == new and bytes(c.m.code[APP_BASE:APP_BASE + len(new)]) == new
    c.updated = None
    c.m.reset()
    assert c.updated is None
    c.m.flash[at:at + 0x60] = make_rbl(image(b"FC41DBAD.bin"))[:0x60]        # the rest does not match
    c.m.reset()
    assert c.updated is None


# ------------------------------------------------------------------ the servers' ends
class Conn:
    host, local = "broker.example.com", (b"\n\0\0\1", 8883)

    def __init__(self):
        self.out, self.closed = bytearray(), False

    def send(self, data):
        self.out += data

    def close(self):
        self.closed = True

    abort = close


class Module:
    """The parts of the adapter the servers use."""

    def __init__(self, **net):
        self.net, self.cfg = Network(**net), Fc41dConfig(http_ms=0)
        self.net.module = self
        self.brokers, self.events, self.published = {}, [], []

    def emit(self, *event):
        self.events.append(event[0])

    def post(self, fn):
        fn()

    def later(self, ms, fn, name=""):
        fn()

    def mqtt_published(self, sess, topic, payload, qos, retain):
        self.published.append((topic, payload, qos, retain))


def test_tls_ends_here_with_a_certificate_for_the_asked_name():
    conn = Conn()
    stream, got = Stream(conn), []
    stream.on_data = got.append
    ctx = ssl.create_default_context(cadata=server_certificate(conn.host))
    ctx.verify_flags |= ssl.VERIFY_X509_PARTIAL_CHAIN   # trust it without its issuer (the default from Python 3.13)
    inp, out = ssl.MemoryBIO(), ssl.MemoryBIO()
    client = ctx.wrap_bio(inp, out, server_hostname=conn.host)
    for _ in range(6):
        try:
            client.do_handshake()
        except ssl.SSLWantReadError:
            pass
        conn.on_data(out.read()) if out.pending else None
        inp.write(bytes(conn.out))
        conn.out.clear()
    client.write(b"hello")
    conn.on_data(out.read())
    assert got == [b"hello"]
    stream.send(b"world")
    inp.write(bytes(conn.out))
    assert client.read() == b"world"


def test_the_servers_certificates_have_an_issuer():
    ctx = ssl.create_default_context(cadata=ca_certificate())
    ctx.verify_flags &= ~ssl.VERIFY_X509_STRICT         # wants key identifiers, which mbedTLS does without
    inp, out = ssl.MemoryBIO(), ssl.MemoryBIO()
    conn = Conn()
    Stream(conn)
    client = ctx.wrap_bio(inp, out, server_hostname=conn.host)
    for _ in range(6):
        try:
            client.do_handshake()
        except ssl.SSLWantReadError:
            pass
        conn.on_data(out.read()) if out.pending else None
        inp.write(bytes(conn.out))
        conn.out.clear()
    assert dict(x[0] for x in client.getpeercert()["issuer"])["commonName"] == "marsemu CA"


def module(name=b"FC41DTEST_HM.bin", **kw):
    m = Machine()
    n32g45x.build(m)
    return Fc41dFirmware(m, Network(), Fc41dConfig(), image(name), **kw)


def test_firmware_that_checks_the_servers_gets_their_ca():
    f = module(b"LibreTiny v1")
    f.powered = True
    sent = []
    f.chip.uart1.inject = sent.append
    f.chip.m.clock.at = lambda at, fn, name="": fn()
    ca = ca_certificate().encode()
    for size, want in ((len(ca) + 40, ca + b"\n" * 40), (len(ca) - 1, b"x" * (len(ca) - 1))):
        sent.clear()
        f._replace_ca(size)
        for part in (b"x" * 100, b"x" * (size - 100), b"AT\r\n"):
            f.on_tx(part)
        assert b"".join(sent) == want + b"AT\r\n"


def test_a_port_of_the_module_is_reachable_from_outside():
    f = module()
    f.powered = True
    f.ip, conn = "192.168.1.50", Conn()
    conn.closed = False
    conn.close = lambda: setattr(conn, "closed", True)
    f.lan.connect = lambda port: conn if port == 6053 else None
    type(f).got_ip.fset(f, True) if isinstance(getattr(type(f), "got_ip", None), property) else setattr(f, "got_ip", True)
    port = f.forward(6053)

    def until(cond):
        end = time.time() + 5
        while not cond():
            assert time.time() < end
            f.m.advance(0.001)
            time.sleep(0.001)
    with socket.create_connection(("127.0.0.1", port)) as s:
        s.sendall(b"hello")
        until(lambda: bytes(conn.out) == b"hello")
        conn.on_data(b"world")
        assert s.recv(10) == b"world"
    until(lambda: conn.closed)
    f.close_forwards()
    with pytest.raises(OSError):
        socket.create_connection(("127.0.0.1", port), timeout=1)


@pytest.mark.parametrize("answer", [b"OK\r\n", b"ERROR\r\n"])
def test_an_upload_that_ends_early_leaves_the_next_commands_alone(answer):
    f = module(b"LibreTiny v1")
    f.powered = True
    sent = []
    f.chip.uart1.inject = sent.append
    f.chip.m.clock.at = lambda at, fn, name="": fn()

    def says(data):
        for line in data.splitlines():
            f._line[:] = line
            f._line_done()
    f.on_tx(b'AT+QSSLCERT="CA",2,2000\r\n')
    says(b"CONNECT\r\n")
    f.on_tx(b"x" * 200)
    says(answer)
    sent.clear()
    f.on_tx(b"AT+QMTOPEN?\r\n")
    assert b"".join(sent) == b"AT+QMTOPEN?\r\n" and f.raw_wait is None


def test_the_network_is_the_asked_one_whatever_the_module_is_set_to():
    f = module()
    f.command("AT+QSTAAPINFODEF=Elsewhere,12345678")
    f._network_set(True)
    assert f.ap.ssid == f.cfg.ssid == Fc41dConfig.ssid and f.stored == ("Elsewhere", "12345678")


def test_network_options():
    parser = argparse.ArgumentParser()
    add_network_options(parser)
    assert network_config(parser.parse_args([])) == {"ssid": Fc41dConfig.ssid, "password": Fc41dConfig.password}
    asked = network_config(parser.parse_args(["--ssid", "MyNetwork"]))
    assert Fc41dConfig(**asked).ssid == "MyNetwork"


def test_a_client_that_connects_while_the_ports_close_is_let_go():
    f = module()
    port = f.forward(6053)
    with f._clients_lock:                       # the accepting thread is about to register it
        s = socket.create_connection(("127.0.0.1", port))
        time.sleep(0.1)
        servers, f._forwards = f._forwards, []
    s.settimeout(5)
    assert s.recv(10) == b"" and not f._clients
    s.close()
    for server in servers:
        server.close()


def test_connected_clients_are_let_go_with_the_ports():
    f = module()
    f.powered = f.got_ip = True
    conn = Conn()
    conn.close = lambda: None
    f.lan.connect = lambda port: conn
    port = f.forward(6053)
    with socket.create_connection(("127.0.0.1", port)) as s:
        s.settimeout(5)
        end = time.time() + 5
        while getattr(conn, "on_data", None) is None and time.time() < end:
            f.m.advance(0.001)
        conn.on_data(b"hello")
        assert s.recv(10) == b"hello"
        f.close_forwards()
        assert s.recv(10) == b""


def test_module_port_option():
    assert module_port("6053") == ("127.0.0.1", 6053, 6053)
    assert module_port("16053:6053") == ("127.0.0.1", 16053, 6053)
    assert module_port("0.0.0.0:16053:6053") == ("0.0.0.0", 16053, 6053)
    assert module_port("[::1]:1:2") == ("::1", 1, 2)
    for bad in ("x", "0", "70000", "1:x"):
        with pytest.raises(ValueError):
            module_port(bad)


def mqtt(kind, body):
    return bytes([kind, len(body)]) + body


def test_mqtt_server():
    conn, mod = Conn(), Module()
    s = MqttSession(0, conn.host, 8883)
    mod.brokers[0] = server = MqttServer(mod, s, Stream(conn))
    mod.net._later = lambda ms, fn: fn()
    hello = mqtt(0x10, b"\0\4MQTT\4\2\0\x3c\0\2id")
    for b in hello:                                    # in the smallest pieces
        conn.on_data(bytes([b]))
    assert conn.out == b"\x20\2\0\0" and s.connected and s.client_id == "id"
    conn.out.clear()
    conn.on_data(mqtt(0x82, b"\0\1\0\3a/b\1") + mqtt(0x32, b"\0\1t\0\7hey") + b"\xc0\0")
    assert conn.out == b"\x90\3\0\1\1" + b"\x40\2\0\7" + b"\xd0\0"
    assert s.subs == ["a/b"] and mod.published == [("t", b"hey", 1, 0)]
    conn.out.clear()
    server.publish("a/b", b"x" * 200, 0)
    assert conn.out[:3] == b"\x30\xcd\x01" and conn.out.endswith(b"x" * 200)
    conn.on_data(mqtt(0x82, b"\0\2\0\x50a"))             # a string longer than its packet
    assert conn.closed


def test_http_server():
    conn, mod = Conn(), Module()
    conn.host, conn.local = "www.example.com", (b"\n\0\0\1", 80)
    mod.net.add_http_rule("file", 200, b"0123456789")
    HttpServer(mod, Stream(conn))
    conn.on_data(b"GET /file HTTP/1.1\r\nHost: www.example.com\r\nRange: byt")
    assert not conn.out
    conn.on_data(b"es=4-6\r\n\r\nPOST /x HTTP/1.1\r\nContent-Length: 2\r\n\r\nhi")
    first, second = bytes(conn.out).split(b"HTTP/1.1 ")[1:]
    assert first.startswith(b"206") and b"Content-Range: bytes 4-6/10\r\n" in first and first.endswith(b"\r\n\r\n456")
    assert second.startswith(b"404")
    assert not conn.closed
    conn.on_data(b"nonsense\r\n\r\n")
    assert conn.closed


def test_a_connection_number_in_use_keeps_its_connection():
    from marsemu.fc41d.firmware import Fc41dFirmware
    f = Fc41dFirmware.__new__(Fc41dFirmware)
    f.sockets, f._tcp_of, f.emit = {}, {}, lambda *a: None
    f.see_QIOPEN(["0", '"TCP"', '"192.0.2.1"', "80", "0", "1"])
    first = f.sockets[0]
    f._tcp_of[0] = object()
    f.see_QIOPEN(["0", '"TCP"', '"192.0.2.2"', "81", "0", "1"])
    assert f.sockets[0] is first
    del f._tcp_of[0]                            # closed, or it never opened
    f.see_QIOPEN(["0", '"TCP"', '"192.0.2.2"', "81", "0", "1"])
    assert f.sockets[0].port == 81
    f.see_QIOPEN(["1", '"UDP SERVICE"', '"192.0.2.1"', "0", "9000", "1"])
    f.sockets[1].conn = object()
    f.see_QIOPEN(["1", '"UDP SERVICE"', '"192.0.2.1"', "0", "9001", "1"])
    assert f.sockets[1].local_port == 9000


@pytest.mark.parametrize("record,stored", [({}, None), ({"new": False}, ("EmuNet", "emulator"))])
def test_a_stored_network_is_kept_also_when_it_is_the_default(tmp_path, record, stored):
    import json
    from types import SimpleNamespace
    from marsemu.emulator import Emulator
    path = tmp_path / "fc41d.json"
    path.write_text(json.dumps({"ssid": "EmuNet", "password": "emulator", **record}))
    cfg = Fc41dConfig(ssid="Other", password="other-network")
    before = cfg.stored
    Emulator._read_module_state(SimpleNamespace(_paths=lambda: (None, str(path))), cfg)
    assert cfg.stored == (stored or before)
