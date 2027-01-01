"""FC41D AT engine tests (no firmware needed)."""
import pytest

from marsemu.core.machine import Machine
from marsemu.fc41d.module import Fc41d, Fc41dConfig, split_args, topic_matches
from marsemu.fc41d.net import Network
from marsemu.periph import n32g45x


class FakeUart:
    def __init__(self):
        self.rx = bytearray()

    def inject(self, data):
        self.rx.extend(data)

    name = "FAKE"


def module(**cfg):
    m = Machine()
    n32g45x.build(m)
    f = Fc41d(m, Network(), Fc41dConfig(reply_ms=0, **cfg))
    u = FakeUart()
    f.attach(u)
    return m, f, u


def test_split_args_and_topics():
    assert split_args('0,"a,b",3') == ["0", '"a,b"', "3"]
    assert topic_matches("a/+/c", "a/b/c")
    assert topic_matches("a/#", "a/b/c")
    assert not topic_matches("a/+", "a/b/c")


def test_basic_commands():
    m, f, u = module()
    f.on_tx(b"AT+QVERSION\r\n")
    assert b"+QVERSION:FC41DAAR18A04M02_HM.bin_202409090159\r\n" in u.rx and u.rx.endswith(b"OK\r\n")
    u.rx.clear()
    f.on_tx(b"AT+QBLEADDR?\r\n")
    assert b"+QBLEADDR:" in u.rx


def test_mqtt_flow_and_inline_publish():
    m, f, u = module()
    f.got_ip = True
    pubs = []
    f.on("mqtt_publish", lambda t, p: pubs.append((t, p)))
    f.on_tx(b'AT+QMTOPEN=0,"broker",8883\r\n')
    m.advance(0.5)
    assert b"+QMTOPEN: 0,0" in u.rx
    f.on_tx(b'AT+QMTCONN=0,"client"\r\n')
    m.advance(0.5)
    assert b"+QMTCONN: 0,0,0" in u.rx
    f.on_tx(b'AT+QMTSUB=0,1,"x/App/1/ctrl",0\r\n')
    m.advance(0.1)
    # payload containing commas, quotes and CR/LF is length-delimited
    payload = b'a=1,b="2"\r\nc=3'
    f.on_tx(b'AT+QMTPUB=0,0,0,0,"x/device/1/ctrl",%d,"' % len(payload) + payload + b'"\r\n')
    assert pubs == [("x/device/1/ctrl", payload)]
    u.rx.clear()
    commands = []
    f.on("mqtt_message", lambda t, p: commands.append((t, p)))
    assert f.mqtt_deliver("x/App/1/ctrl", b"cd=1") and not f.mqtt_deliver("other", b"x")
    m.advance(0.1)
    assert b'+QMTRECV: 0,0,"x/App/1/ctrl",4,"cd=1"' in u.rx and commands == [("x/App/1/ctrl", b"cd=1")]


def test_after_a_reset_only_bytes_on_the_line_are_waited_for():
    m = Machine()
    n32g45x.build(m)
    f, u = Fc41d(m, Network(), Fc41dConfig()), FakeUart()
    f.attach(u)
    f.send(b"x" * 2000, 0)                                  # 174 ms at 115200 baud
    f._mqtt_recv_next_ms = 8000.0                           # messages waited, too
    f.reset_state()
    f.send_after_reply(b"URC", 0)
    m.advance(0.170)
    assert b"URC" not in u.rx
    m.advance(0.02)
    assert b"URC" in u.rx and f._mqtt_recv_next_ms == 0


def test_output_that_a_reset_discards_holds_nothing_up():
    m = Machine()
    n32g45x.build(m)
    f, u = Fc41d(m, Network(), Fc41dConfig()), FakeUart()
    f.attach(u)
    f.send(b"x" * 65536)
    f.reset_state()
    f.on_tx(b"AT\r\n")
    m.advance(0.5)
    assert b"OK" in u.rx and b"x" not in u.rx



def test_qmtrecv_msgid_is_zero_for_qos0_and_counts_for_qos1():
    """A QoS-0 message has no packet identifier: the FC41D reports msgid 0, and
    the CT00x firmwares drop a +QMTRECV with any other msgid."""
    m, f, u = module()
    f.got_ip = True
    f.on_tx(b'AT+QMTOPEN=0,"broker",8883\r\n')
    m.advance(0.5)
    f.on_tx(b'AT+QMTCONN=0,"client"\r\n')
    m.advance(0.5)
    f.on_tx(b'AT+QMTSUB=0,1,"q0",0\r\n')
    f.on_tx(b'AT+QMTSUB=0,2,"q1",1\r\n')
    m.advance(0.1)
    u.rx.clear()
    for topic in ("q0", "q0", "q1", "q1"):
        assert f.mqtt_deliver(topic, b"x")
    m.advance(5)
    assert bytes(u.rx).count(b'+QMTRECV: 0,0,"q0",1,"x"') == 2
    assert b'+QMTRECV: 0,1,"q1",1,"x"' in u.rx
    assert b'+QMTRECV: 0,2,"q1",1,"x"' in u.rx


def test_udp_send_with_trailing_address():
    m, f, u = module()
    f.got_ip = True
    sent = []
    f.on("tcp_send", lambda sid, d, extra: sent.append((sid, d, extra)))
    f.on_tx(b'AT+QIOPEN=1,"UDP SERVICE","192.168.1.50",12345,10000,1\r\n')
    data = b"\x01\x02hello|x\x03"
    f.on_tx(b'AT+QISEND=1,%d,"' % len(data) + data + b'","192.168.1.255",12345\r\n')
    assert sent == [(1, data, ["192.168.1.255", "12345"])]


def test_udp_service_buffer_read_gives_the_sender():
    """A UDP service socket in buffer access mode (the Venus E Mini's CT002
    socket) reads one datagram at a time, with the address it came from:
    ``+QIRD: <len>,"<remote IP>",<remote port>`` (FC41D AT manual)."""
    m, f, u = module()
    f.got_ip = True
    f.on_tx(b'AT+QIOPEN=1,"UDP SERVICE","192.168.1.50",12345,22222,0\r\n')
    f.socket_received(1, b"first", ("192.168.1.77", 12345))
    f.socket_received(1, b"second!", ("192.168.1.78", 12345))
    assert b'+QIURC: "recv",1' in u.rx
    u.rx.clear()
    f.on_tx(b"AT+QIRD=1,0\r\n")
    assert b"+QIRD: 12,0,12" in u.rx
    u.rx.clear()
    f.on_tx(b"AT+QIRD=1,1500\r\n")
    assert bytes(u.rx) == b'+QIRD: 5,"192.168.1.77",12345\r\nfirst\r\nOK\r\n'
    u.rx.clear()
    f.on_tx(b"AT+QIRD=1,1500\r\n")
    assert bytes(u.rx).startswith(b'+QIRD: 7,"192.168.1.78",12345\r\nsecond!')
    u.rx.clear()
    f.on_tx(b"AT+QIRD=1,0\r\n")
    assert b"+QIRD: 12,12,0" in u.rx


BLE_SERVICE = [b"AT+QBLEINIT=2", b"AT+QBLEGATTSSRV=ff00", b"AT+QBLEGATTSCHAR=ff01", b"AT+QBLEGATTSCHAR=ff02",
               b"AT+QBLEADVSTART"]


def test_ble_notify_takes_hex_digits():
    m, f, u = module()
    got = []
    f.on("ble_notify", lambda uuid, d: got.append(d))
    for cmd in BLE_SERVICE:
        f.on_tx(cmd + b"\r\n")
    f.ble_connect()
    assert b"ERROR" not in u.rx
    f.on_tx(b"AT+QBLEGATTSNTFY=ff02,3,730102\r\n")
    f.on_tx(b"AT+QBLEGATTSNTFY=ff02,3,\x00\x01\x02\r\n")
    assert got == [b"\x73\x01\x02"] and u.rx.count(b"ERROR") == 1
    f.on_tx(b"AT+QBLEGATTSNTFY=ff02,1_2_3\r\n")                # without a length: the text itself
    assert got[1:] == [b"1_2_3"] and u.rx.count(b"ERROR") == 1


#: commands in turn and whether the module takes them, as its own firmware answered (FC41D 202512040635)
SEQUENCES = {
    "unknown": [(b"AT", 1), (b"AT+QNOSUCH", 0), (b"AT+QNOSUCH?", 0), (b"ATE0", 0), (b"AT+QVERSION", 1),
                (b"AT+QVERSION=1", 0), (b"AT+QGETIP", 0), (b"AT+QGETIP=station", 1), (b"AT+QBLESTAT?", 0)],
    "mqtt": [(b'AT+QMTPUB=0,0,0,0,"t",1,"x"', 0), (b'AT+QMTSUB=0,1,"t",0', 0), (b'AT+QMTCONN=0,"c"', 0),
             (b"AT+QMTDISC=0", 0), (b"AT+QMTCLOSE=0", 0), (b'AT+QMTOPEN=6,"h",8883', 0), (b'AT+QMTOPEN=0,"h",8883', 1),
             (b'AT+QMTSUB=0,1,"t",0', 0), (b'AT+QMTCONN=0,"c"', 1), (b'AT+QMTCONN=0,"c"', 0),
             (b'AT+QMTSUB=0,1,"t",0', 1), (b'AT+QMTSUB=0,0,"t",0', 0), (b'AT+QMTSUB=0,1,"t",3', 0),
             (b'AT+QMTPUB=0,0,0,0,"t",1500,"%s"' % (b"x" * 1500), 1),
             (b'AT+QMTPUB=0,0,0,0,"t",1501,"%s"' % (b"x" * 1501), 0), (b'AT+QMTPUB=0,0,0,0,"t",0,""', 0),
             (b'AT+QMTPUB=0,0,0,0,"t"', 0), (b'AT+QMTPUB=0,0,0,0,"t",5', 0),
             (b'AT+QMTPUB=0,0,0,0,"t",3,"hello"', 0), (b'AT+QMTPUB=0,0,1,0,"t",1,"x"', 0),
             (b'AT+QMTPUB=0,1,1,0,"t",1,"x"', 1), (b'AT+QMTPUB=0,5,0,0,"t",1,"x"', 0), (b"AT+QMTCLOSE=0", 1),
             (b"AT+QMTCLOSE=0", 0)],
    "options": [(b'AT+QMTCFG="nosuch",0,1', 0), (b'AT+QMTCFG="version",0,9', 0), (b'AT+QMTCFG="version",0,3', 1),
                (b'AT+QMTCFG="keepalive",0,3600', 1), (b'AT+QMTCFG="keepalive",0,3601', 0),
                (b'AT+QMTCFG="ssl",0,0', 1), (b'AT+QMTCFG="ssl",0,1', 0), (b'AT+QMTCFG="ssl",0,1,0', 1),
                (b'AT+QMTCFG="ssl",0,1,6', 0), (b'AT+QSSLCFG="ciphersuite",0,0xffff', 1),
                (b'AT+QSSLCFG="ciphersuite",0,5', 0), (b'AT+QSSLCFG="verify",0,2', 1), (b'AT+QSSLCFG="verify",6,2', 0),
                (b'AT+QSSLCERT="nosuch",2,10', 0), (b"AT+QURCCFG=1", 1), (b"AT+QURCCFG=7", 0),
                (b'AT+QMTCFG="KEEPALIVE",0,060', 1), (b'AT+QMTCFG="timeout",0,5,3,0', 1),
                (b'AT+QMTCFG="timeout",0,61', 0), (b'AT+QMTCFG="will",0,0', 1), (b'AT+QMTCFG="will",0,1', 0),
                (b'AT+QMTCFG="will",0,1,0,0,"t","m"', 1), (b'AT+QSSLCFG="ciphersuite",0,0x0005', 1),
                (b'AT+QSSLCFG="ciphersuite",0,65535', 0), (b'AT+QSSLCFG="ciphersuite",0,0x1234', 0),
                (b'AT+QSSLCERT="CA",1', 1), (b'AT+QICFG="accept/mode"', 1), (b'AT+QICFG="accept/mode",5', 0),
                (b'AT+QICFG="transpktsize",1024', 1), (b'AT+QICFG="nosuch",1', 0),
                (b"AT+QSETBAUD=115200", 1), (b"AT+QSETBAUD=2400", 1), (b"AT+QSETBAUD=123", 0), (b"AT+QSTADHCP=1", 1), (b"AT+QSTADHCP=9", 0)],
    "sockets": [(b'AT+QIOPEN=11,"UDP SERVICE","127.0.0.1",0,1,0', 1), (b'AT+QIOPEN=12,"UDP SERVICE","127.0.0.1",0,1,0', 0),
                (b'AT+QISEND=11,3,"hello","192.168.1.9",9', 0), (b'AT+QISEND=11,9,"hello","192.168.1.9",9', 0),
                (b"AT+QIRD=1,0", 0), (b'AT+QISEND=1,1,"x","192.168.1.9",9', 0), (b"AT+QICLOSE=1", 0),
                (b'AT+QIOPEN=1,"NOSUCH","127.0.0.1",0,1,0', 0), (b'AT+QIOPEN=1,"UDP SERVICE","127.0.0.1",0,1,0', 1),
                (b'AT+QISEND=1,1460,"%s","192.168.1.9",9' % (b"x" * 1460), 1),
                (b'AT+QISEND=1,1461,"%s","192.168.1.9",9' % (b"x" * 1461), 0), (b"AT+QICLOSE=1", 1),
                (b'AT+QIOPEN=1,"UDP SERVICE","127.0.0.1",0,1,0', 1), (b"AT+QISEND=1,5", 0),
                (b'AT+QISEND=1,5,"hello"', 0), (b"AT+QISEND=1,0", 1), (b"AT+QICLOSE=1", 1),
                (b"AT+QICLOSE=1", 0), (b"AT+QHTTPGET=60", 0), (b"AT+QHTTPREAD=60", 0),
                (b"AT+QHTTPPOST=5,120,120", 0)],
    "roles": [(b"AT+QBLEINIT=0", 0), (b"AT+QBLEINIT=4", 0), (b"AT+QBLEINIT=1", 1), (b"AT+QBLEGATTSSRV=ff00", 0),
              (b"AT+QBLEADVPARAM=150,150", 0), (b"AT+QBLEDEINIT", 1), (b"AT+QBLEINIT=3", 1),
              (b"AT+QBLEGATTSSRV=ff00", 0)],
    "ble": [(b"AT+QBLENAME=X", 1), (b"AT+QBLEADVSTART", 0), (b"AT+QBLEGATTSSRV=ff00", 0),
            (b"AT+QBLEADVPARAM=150,150", 0), (b"AT+QBLEINIT=2", 1), (b"AT+QBLEINIT=2", 0), (b"AT+QBLEADVSTART", 0),
            (b"AT+QBLEADVPARAM=150,150", 1), (b"AT+QBLEADVPARAM=1,1", 0), (b"AT+QBLEGATTSCHAR=ff02", 0),
            (b"AT+QBLEGATTSSRV=ff00", 1), (b"AT+QBLEGATTSCHAR=ff02", 1), (b"AT+QBLETRANMODE=ff02", 0),
            (b"AT+QBLEADVSTART", 1), (b"AT+QBLEADVSTART", 0), (b"AT+QBLEGATTSNTFY=ff02,1,61", 0),
            (b"AT+QBLEDISCONN", 0), (b"AT+QBLEADVSTOP", 1), (b"AT+QBLEADVSTOP", 0), (b"AT+QBLEDEINIT", 1),
            (b"AT+QBLEDEINIT", 0)],
    "wifi": [(b"AT+QSTAAPINFODEF=net,1234567", 0), (b"AT+QSTAAPINFODEF=net,12345678", 1), (b"AT+QSTASTOP", 1),
             (b"AT+QGETWIFISTATE", 0), (b"AT+QSTAST", 1), (b"AT+QGETIP=station", 1), (b'AT+QHTTPCFG="url","http://h/"', 1),
             (b"AT+QHTTPGET=60", 0)],
}


@pytest.mark.parametrize("name", SEQUENCES)
def test_the_module_rejects_what_its_own_firmware_rejects(name):
    m, f, u = module()
    f.wifi_up = f.got_ip = True
    for i, (cmd, taken) in enumerate(SEQUENCES[name]):
        u.rx.clear()
        f.on_tx(cmd + b"\r\n")
        m.advance(0.3)
        assert (b"OK\r\n" in u.rx, b"ERROR\r\n" in u.rx) == (bool(taken), not taken), (i, cmd[:60], bytes(u.rx[:80]))


def _advertise(m, f):
    for cmd in BLE_SERVICE:
        f.on_tx(cmd + b"\r\n")
        m.advance(0.05)
    assert f.ble_adv


def _ask(m, u, cmd, answer, seconds=0.5):
    u.rx.clear()
    m.fc41d_test.on_tx(cmd + b"\r\n")
    m.advance(seconds)
    assert answer in u.rx, (cmd, bytes(u.rx))


MQTT_OPEN = b'AT+QMTOPEN=0,"h",8883'
UDP_OPEN = b'AT+QIOPEN=2,"UDP SERVICE","127.0.0.1",0,1,1'


@pytest.mark.parametrize("cut", [b"AT+QMTDISC=0", b"AT+QSTASTOP", b"AT+QSTAAPINFODEF=EmuNet,emulator", "peer"])
def test_what_was_cut_off_can_be_opened_again(cut):
    m, f, u = module(wifi_connect_ms=100, version="FC41D.bin_202512040635")
    m.fc41d_test = f
    f.wifi_up = f.got_ip = True
    _ask(m, u, MQTT_OPEN, b"+QMTOPEN: 0,0")
    _ask(m, u, b'AT+QMTCONN=0,"c"', b"+QMTCONN: 0,0,0")
    _ask(m, u, UDP_OPEN, b"+QIOPEN: 2,0")
    if cut == "peer":
        old = f.sockets[2]
        f.socket_closed(2, old)
        _ask(m, u, UDP_OPEN, b"+QIOPEN: 2,0")
        f.socket_closed(2, old)                                 # late, of the connection before
        assert 2 in f.sockets
        return
    _ask(m, u, cut, b"OK", 1.5)
    if cut != b"AT+QMTDISC=0":
        assert b'+QIURC: "closed",2' in u.rx
        assert b"+QMTSTAT" not in u.rx                          # of its MQTT connection the module does not speak
        if cut == b"AT+QSTASTOP":
            _ask(m, u, UDP_OPEN, b"+QIOPEN: 2,558")
            _ask(m, u, MQTT_OPEN, b"+QMTOPEN: 0, 2")
            _ask(m, u, b"AT+QSTAAPINFODEF=EmuNet,emulator", b"GOT_IP", 1.5)
        _ask(m, u, UDP_OPEN, b"+QIOPEN: 2,0")
        _ask(m, u, b"AT+QMTCLOSE=0", b"+QMTCLOSE: 0,0", 11)
    _ask(m, u, MQTT_OPEN, b"+QMTOPEN: 0,0")
    _ask(m, u, b'AT+QMTCONN=0,"c"', b"+QMTCONN: 0,0,0")


@pytest.mark.parametrize("rc,answer", [(5, b"+QMTCONN: 0,0,5"), (-1, b"+QMTCONN: 0,2")])
def test_a_refused_login_closes_the_connection(rc, answer):
    m, f, u = module()
    m.fc41d_test = f
    f.wifi_up = f.got_ip = True
    connect, f.net.mqtt_connect = f.net.mqtt_connect, lambda s, cb: cb(rc)
    _ask(m, u, MQTT_OPEN, b"+QMTOPEN: 0,0")
    _ask(m, u, b'AT+QMTCONN=0,"c"', answer)
    assert b"+QMTSTAT: 0," in u.rx
    f.net.mqtt_connect = connect
    _ask(m, u, b"AT+QMTCLOSE=0", b"ERROR")
    _ask(m, u, MQTT_OPEN, b"+QMTOPEN: 0,0")
    _ask(m, u, b'AT+QMTCONN=0,"c"', b"+QMTCONN: 0,0,0")


@pytest.mark.parametrize("last", [MQTT_OPEN, b'AT+QMTCONN=0,"c"'])
def test_losing_the_network_ends_what_is_under_way(last):
    m, f, u = module()
    m.fc41d_test = f
    f.wifi_up = f.got_ip = True
    if last != MQTT_OPEN:
        _ask(m, u, MQTT_OPEN, b"+QMTOPEN: 0,0")
    _ask(m, u, last, b"OK", 0.001)
    f.wifi_disconnect()
    m.advance(1)
    assert not f.mqtt[0].open and not f.mqtt[0].connected and b": 0,0" not in u.rx
    f.wifi_restore()
    m.advance(8)
    _ask(m, u, MQTT_OPEN, b"+QMTOPEN: 0,0")
    _ask(m, u, b'AT+QMTCONN=0,"c"', b"+QMTCONN: 0,0,0")


def test_closing_ends_a_login_that_is_under_way():
    m, f, u = module()
    m.fc41d_test = f
    f.wifi_up = f.got_ip = True
    _ask(m, u, MQTT_OPEN, b"OK", 0.001)
    _ask(m, u, MQTT_OPEN, b"+QMTOPEN: 0, 2", 0.001)             # while the first is under way
    m.advance(0.5)
    _ask(m, u, b'AT+QMTCONN=0,"c"', b"OK", 0.001)
    _ask(m, u, b"AT+QMTCLOSE=0", b"+QMTCLOSE: 0,0")
    assert b"+QMTCONN" not in u.rx
    _ask(m, u, MQTT_OPEN, b"+QMTOPEN: 0,0")
    _ask(m, u, b'AT+QMTCONN=0,"c"', b"+QMTCONN: 0,0,0")


@pytest.mark.parametrize("build,state,start", [("202409090159", b":DISCONNECTED", b"OK"),
                                               ("202512040635", b":ADVERTISING", b"ERROR")])
def test_the_module_advertises_again_when_the_phone_has_gone(build, state, start):
    m, f, u = module(version="FC41DAAR18A04M02_HM.bin_" + build)
    m.fc41d_test = f
    for cmd in BLE_SERVICE:
        _ask(m, u, cmd, b"OK")
    f.ble_connect()
    _ask(m, u, b"AT+QBLEADVSTART", b"ERROR")
    f.ble_disconnect()
    assert f.ble_adv
    _ask(m, u, b"AT+QBLESTAT", state)
    _ask(m, u, b"AT+QBLEADVSTART", start)
    _ask(m, u, b"AT+QBLESTAT", b":ADVERTISING")
    _ask(m, u, b"AT+QBLEADVSTART", b"ERROR")


PUBLISH = b'AT+QMTPUB=0,0,0,0,"t",2,"xy"'


def _online(m, f, u, *setup):
    m.fc41d_test = f
    f.wifi_up = f.got_ip = True
    for cmd in setup:
        _ask(m, u, cmd, b"OK")
    _ask(m, u, MQTT_OPEN, b"+QMTOPEN: 0,0")
    _ask(m, u, b'AT+QMTCONN=0,"c"', b"+QMTCONN: 0,0,0")


@pytest.mark.parametrize("build,told", [("202409090159", False), ("202501211626", True)])
def test_a_lost_network_leaves_the_mqtt_connection_open(build, told):
    """As the module's own firmware does it: it takes on what the MCU publishes, and it is lost."""
    m, f, u = module(version="FC41D.bin_" + build)
    published = []
    f.on("mqtt_publish", lambda t, p: published.append(p))
    _online(m, f, u)
    f.wifi_disconnect()
    u.rx.clear()
    m.advance(3)
    assert b"QMT" not in u.rx
    _ask(m, u, PUBLISH, b"+QMTPUB: 0,0,0")
    _ask(m, u, b"AT+QMTCONN?", b"+QMTCONN: 0,3\r\nOK")
    _ask(m, u, MQTT_OPEN, b"+QMTOPEN: 0, 2\r\nOK")
    assert not f.mqtt_deliver("t", b"x") and not published
    f.wifi_restore()
    u.rx.clear()
    m.advance(8)
    assert b"GOT_IP" in u.rx and (b"+QMTSTAT: 0,1" in u.rx) == told
    _ask(m, u, PUBLISH, b"ERROR" if told else b"+QMTPUB: 0,0,0")
    assert not published
    if not told:
        m.advance(260)                      # two keepalive times (120 s), and what it takes to give up
        assert b"+QMTCONN: 0,1" in u.rx and b"+QMTSTAT: 0,2" in u.rx
    _online(m, f, u)
    _ask(m, u, PUBLISH, b"+QMTPUB: 0,0,0")
    assert published == [b"xy"]


def test_closing_a_connection_that_lost_its_network_takes_a_while():
    m, f, u = module()
    _online(m, f, u, b'AT+QMTCFG="keepalive",0,10')
    f.wifi_disconnect()
    _ask(m, u, b"AT+QMTCLOSE=0", b"OK", 5)
    assert b"QMTCLOSE" not in u.rx
    m.advance(30)
    assert b"+QMTCLOSE: 0,0" in u.rx and b"QMTSTAT" not in u.rx and b"QMTCONN" not in u.rx
    _ask(m, u, b"AT+QMTOPEN?", b"OK")
    assert b"+QMTOPEN" not in u.rx


def test_joining_the_same_network_again_changes_nothing():
    m, f, u = module(wifi_connect_ms=100)
    m.fc41d_test = f
    f.wifi_up = f.got_ip = True
    _ask(m, u, b"AT+QSTAAPINFODEF=EmuNet,emulator", b"WLAN_DISCONNECTED", 2)
    assert f.got_ip
    _ask(m, u, b"AT+QSTAAPINFODEF=EmuNet,emulator", b"OK", 2)
    assert b"QSTASTAT" not in u.rx
    _ask(m, u, b"AT+QSTAAPINFO=EmuNet,emulator", b"ERROR")


@pytest.mark.parametrize("build,package,answer,version", [
    ("202409090159", "plain", b"OK", "new"), ("202409090159", "signed", b"OK", ""), ("202409090159", "junk", b"OK", ""),
    ("202409090159", "none", b"ERROR", ""), ("202512040647", "plain", b"ERROR", ""),
    ("202512040647", "signed", b"OK", "new"), ("202512040647", "junk", b"ERROR", ""),
    ("202512040647", "none", b"ERROR", "")])
def test_the_module_updates_itself(build, package, answer, version, monkeypatch):
    from marsemu.fc41d import firmware

    def load(data):
        if b"junk" in data:
            raise firmware.UnsupportedModuleFirmware("junk")
        return data
    monkeypatch.setattr(firmware, "load_image", load)
    monkeypatch.setattr(firmware, "image_version", lambda image: "FC41D.bin_202601010000")
    m, f, u = module(version="FC41D.bin_" + build)
    m.fc41d_test = f
    f.wifi_up = f.got_ip = True
    data = {"plain": b"RBL" * 50000, "signed": b"QLSECFOTA" * 20000, "junk": b"junk"}.get(package, b"")
    f.net.add_http_rule("module", 200 if data else 404, data)
    f.on_tx(b"AT+QWLANOTA=http://h/module.rbl\r\nAT+QBLENAME=X\r\n")
    m.advance(0.2)
    assert u.rx == b"" and f.ble_name == "Quec_BT"             # it takes no command meanwhile
    m.advance(8)
    assert u.rx.startswith(answer + b"\r\n") and (b"ready" in u.rx) == (answer == b"OK")
    assert f.cfg.version[-12:] == ("202601010000" if version else build) and f.cfg.updated[-12:] == f.cfg.version[-12:] * bool(version)
    assert (f.ble_name == "X") == (answer == b"ERROR")


def test_a_signed_build_without_a_date_takes_the_next_one(monkeypatch):
    from marsemu.fc41d import firmware
    versions = ["FC41D.bin_custom", "FC41D.bin_202601010000"]
    monkeypatch.setattr(firmware, "load_image", lambda data: data)
    monkeypatch.setattr(firmware, "image_version", lambda image: versions.pop(0))
    m, f, u = module(version="FC41D.bin_202512040635")
    m.fc41d_test = f
    f.net.add_http_rule("module", 200, b"QLSECFOTA" * 2000)
    for version in list(versions):
        f.wifi_up = f.got_ip = True
        f.on_tx(b"AT+QWLANOTA=http://h/module.rbl\r\n")
        m.advance(8)
        assert f.cfg.version == f.cfg.updated == version


def test_an_updated_module_stays_updated(tmp_path):
    import struct
    from marsemu.emulator import Emulator
    image = tmp_path / "fw.bin"
    image.write_bytes(struct.pack("<II", 0x20001000, 0x08007811) + bytes(0x4000))
    def boot():
        return Emulator(str(image), profile="b2500-v3", state_dir=str(tmp_path / "state"))
    e = boot()
    e.fc41d.cfg.version = e.fc41d.cfg.updated = "FC41D.bin_202601010000"
    e.fc41d.cfg.ble_name = "MST"
    e.save_state()
    e = boot()
    assert e.fc41d.cfg.version == "FC41D.bin_202601010000"
    e.save_state()
    e = boot()
    assert e.fc41d.cfg.version == "FC41D.bin_202601010000" and e.fc41d.ble_name == "MST"


def test_a_connection_that_failed_leaves_its_number_free():
    m, f, u = module()
    m.fc41d_test = f
    f.got_ip = True
    for _ in range(2):
        _ask(m, u, b'AT+QIOPEN=1,"TCP","192.168.1.99",80,0,0', b"+QIOPEN: 1,551")
    _ask(m, u, b"AT+QICLOSE=1", b"ERROR")


def test_an_open_connection_is_not_opened_again():
    m, f, u = module()
    f.got_ip = True
    for answer in (b"+QMTOPEN: 0,0", b"+QMTOPEN: 0, 2"):
        f.on_tx(b'AT+QMTOPEN=0,"h",8883\r\n')
        m.advance(0.3)
        assert answer in u.rx
    for answer in (b"+QIOPEN: 1,0", b"+QIOPEN: 1,553"):
        f.on_tx(b'AT+QIOPEN=1,"UDP SERVICE","127.0.0.1",0,1,0\r\n')
        m.advance(0.3)
        assert answer in u.rx



def test_ble_writes_wait_until_the_connection_settles():
    """A central's first writes reach the firmware BLE_SETTLE_S after it
    connects, in order, as a phone's do; later ones go straight through."""
    from marsemu.fc41d.module import BLE_SETTLE_S
    m, f, u = module(ble_rx_mode="raw")
    _advertise(m, f)
    f.ble_connect()
    m.advance(0.1)
    assert b"+QBLESTAT:CONNECTED\r\n+QBLEMTU:<512>\r\n" in u.rx
    u.rx.clear()
    f.ble_write(b"\x01")
    f.ble_write(b"\x02")
    assert u.rx == b""
    m.advance(BLE_SETTLE_S + 0.01)
    assert bytes(u.rx) == b"\x01\x02"
    f.ble_write(b"\x03")
    assert bytes(u.rx) == b"\x01\x02\x03"
    # a disconnect drops what is still held
    f.ble_disconnect()
    f.ble_connect()
    f.ble_write(b"\x04")
    f.ble_disconnect()
    u.rx.clear()
    m.advance(BLE_SETTLE_S + 0.01)
    assert b"\x04" not in u.rx

def test_cert_upload():
    m, f, u = module()
    f.on_tx(b'AT+QSSLCERT="CA",2,5\r\n')
    assert b"CONNECT" in u.rx
    f.on_tx(b"ABCDE")
    assert f.certs["CA"] == b"ABCDE"
    u.rx.clear()
    f.on_tx(b"AT+QSSLCERT?\r\n")
    # module build 202409090159: no checksums, all three lines in one block
    assert bytes(u.rx).startswith(b'+QSSLCERT: "CA",1\r\n+QSSLCERT: "User Cert",0\r\n+QSSLCERT: "User Key",0\r\n')
    u.rx.clear()
    f.cfg.version = "FC41DAAR18A04M02_HM.bin_202503010000"
    f.cfg.preloaded_certs["User Key"] = "236f"
    f.on_tx(b"AT+QSSLCERT?\r\n")
    assert b'+QSSLCERT: "CA",1,' in u.rx and b'+QSSLCERT: "User Key",1,236f\r\n' in u.rx


def test_spi_nor_flash():
    from marsemu.periph.n32g45x import SpiNorFlash
    m = Machine()
    n32g45x.build(m)
    fl = SpiNorFlash(m, size=1 << 16)

    def tx(*bs):
        out = [fl.xfer(b) for b in bs]
        fl._end()
        return out
    assert tx(0x9F, 0, 0, 0)[1:] == [0xEF, 0x40, 0x16]
    tx(0x06)
    tx(0x02, 0, 0x10, 0, 1, 2, 3)
    assert tx(0x03, 0, 0x10, 0, 0, 0, 0)[4:] == [1, 2, 3]
    tx(0x06)
    tx(0x20, 0, 0x10, 0)
    assert tx(0x03, 0, 0x10, 0, 0)[4] == 0xFF


def test_mqtt_messages_at_the_same_instant_reach_the_mcu_one_after_the_other():
    m, f, u = module()
    f.got_ip = True
    f.on_tx(b'AT+QMTOPEN=0,"broker",8883\r\n')
    m.advance(0.5)
    f.on_tx(b'AT+QMTCONN=0,"client"\r\n')
    m.advance(0.5)
    f.on_tx(b'AT+QMTSUB=0,1,"x/App/1/ctrl",0\r\n')
    m.advance(0.1)
    u.rx.clear()
    assert f.mqtt_deliver("x/App/1/ctrl", b"cd=2,md=0")
    assert f.mqtt_deliver("x/App/1/ctrl", b"cd=56,dod=30")
    m.advance(0.1)
    assert b"cd=2,md=0" in u.rx and b"cd=56" not in u.rx
    m.advance(0.2)
    assert b'"cd=56,dod=30"' in u.rx


def test_mqtt_message_waits_for_a_command_reply_to_leave_the_uart():
    """A real module holds URCs while it answers a command: glued to the reply,
    the firmwares parse the reply and drop the +QMTRECV."""
    m = Machine()
    n32g45x.build(m)
    f = Fc41d(m, Network(), Fc41dConfig(reply_ms=3))
    log = []

    class TimedUart(FakeUart):
        def inject(self, data):
            log.append((m.clock.seconds * 1000.0, bytes(data)))
    f.attach(TimedUart())
    f.got_ip = True
    for cmd in (b'AT+QMTOPEN=0,"broker",8883\r\n', b'AT+QMTCONN=0,"client"\r\n',
                b'AT+QMTSUB=0,1,"x/App/1/ctrl",0\r\n'):
        f.on_tx(cmd)
        m.advance(0.5)
    log.clear()
    f.on_tx(b"AT+QVERSION\r\n")                       # its reply is due in 3 ms
    assert f.mqtt_deliver("x/App/1/ctrl", b"cd=14")   # and so would the message be
    m.advance(0.2)
    reply_end = max(t + len(d) * 10_000 / 115200 for t, d in log if b"QMTRECV" not in d)
    (t_recv,) = [t for t, d in log if b"+QMTRECV" in d]
    assert t_recv >= reply_end + f.cfg.urc_gap_ms - 0.01


def test_a_message_waits_for_a_long_answer_without_a_reply_delay_too():
    m = Machine()
    n32g45x.build(m)
    f, u = Fc41d(m, Network(), Fc41dConfig(reply_ms=0)), FakeUart()
    f.attach(u)
    f.send(b"x" * 2000)
    f.send(b"OK")
    assert len(u.rx) == 2002
    f.send_after_reply(b"message", 0)
    line = 2002 * 10_000 / 115200
    m.advance((line + f.cfg.urc_gap_ms - 1) / 1000)
    assert len(u.rx) == 2002
    m.advance(0.002)
    assert u.rx.endswith(b"message")


def test_waiting_messages_keep_their_order_and_a_closed_socket_gives_none():
    m = Machine()
    n32g45x.build(m)
    f, u = Fc41d(m, Network(), Fc41dConfig()), FakeUart()
    f.attach(u)
    f.got_ip = True
    f.on_tx(b'AT+QIOPEN=1,"UDP SERVICE","127.0.0.1",0,12345,1\r\n')
    m.advance(0.1)
    old = f.sockets[1]
    u.rx.clear()
    f.send(b"x" * 1000)
    f.socket_received(1, b"stale", ("1.2.3.4", 5))
    for i in range(5):
        f.send_after_reply(b"<%d>" % i, 3)
        m.advance(0.001)
    f.on_tx(b"AT+QICLOSE=1\r\n")
    f.on_tx(b'AT+QIOPEN=1,"UDP SERVICE","127.0.0.1",0,12345,1\r\n')
    f.socket_received(1, b"fresh", ("1.2.3.4", 5))
    m.advance(1)
    assert f.sockets[1] is not old and b"stale" not in u.rx and b"fresh" in u.rx
    assert [bytes(u.rx).index(b"<%d>" % i) for i in range(5)] == sorted(bytes(u.rx).index(b"<%d>" % i) for i in range(5))
    f.send(b"x" * 1000)
    f.send_after_reply(b"lost", 0)
    m.advance(0.005)
    f.reset_state()
    f.send_after_reply(b"after", 0)
    m.advance(1)
    assert b"lost" not in u.rx and u.rx.endswith(b"after")


class _Broker:
    """A minimal MQTT 3.1.1 broker on localhost: CONNACKs every CONNECT and,
    like mosquitto, closes an older connection that has the same client ID."""

    def __init__(self):
        import socket
        import threading
        self.srv = socket.socket()
        self.srv.bind(("127.0.0.1", 0))
        self.srv.listen()
        self.port = self.srv.getsockname()[1]
        self.by_client = {}
        self.connects = 0
        threading.Thread(target=self._accept, daemon=True).start()

    def _accept(self):
        import threading
        while True:
            try:
                c, _ = self.srv.accept()
            except OSError:
                return
            threading.Thread(target=self._serve, args=(c,), daemon=True).start()

    def _serve(self, c):
        try:
            data = c.recv(4096)
            if not data or data[0] >> 4 != 1:
                return
            # fixed header (1 byte type, 1 byte length for short packets),
            # protocol name, level, flags, keepalive, then the client ID
            i = 2 + 2 + data[3] + 4
            cid = data[i + 2:i + 2 + int.from_bytes(data[i:i + 2], "big")]
            old = self.by_client.get(cid)
            self.by_client[cid] = c
            if old is not None:
                import socket
                old.shutdown(socket.SHUT_RDWR)
                old.close()
            self.connects += 1
            c.sendall(b"\x20\x02\x00\x00")
            while c.recv(4096):
                pass
        except OSError:
            pass

    def close(self):
        self.srv.close()
        for c in self.by_client.values():
            c.close()


def _wait_for(m, u, text, seconds=5.0):
    import time
    end = time.time() + seconds
    while time.time() < end:
        m.advance(0.01)
        if text in u.rx:
            return True
        time.sleep(0.005)
    return False


def test_broker_connect_is_answered_after_the_modelled_connect_time():
    """A local broker answers within a millisecond; the module still takes
    its usual connect time, as B2500 (HMJ) firmware misses a +QMTCONN that
    comes sooner and starts the connection over."""
    b = _Broker()
    try:
        m = Machine()
        n32g45x.build(m)
        f = Fc41d(m, Network(mqtt="broker", broker=("127.0.0.1", b.port), mqtt_connect_ms=150),
                  Fc41dConfig(reply_ms=0))
        u = FakeUart()
        f.attach(u)
        f.got_ip = True
        f.on_tx(b'AT+QMTOPEN=0,"broker",8883\r\n')
        m.advance(0.5)
        t0 = m.clock.seconds
        f.on_tx(b'AT+QMTCONN=0,"client"\r\n')
        assert _wait_for(m, u, b"+QMTCONN: 0,0,0")
        assert m.clock.seconds - t0 >= 0.15
    finally:
        b.close()


def test_broker_reconnect_does_not_drop_the_new_connection():
    """Connecting a session again replaces its broker connection; the broker
    closing the old one for the shared client ID is no connection loss."""
    b = _Broker()
    try:
        m = Machine()
        n32g45x.build(m)
        f = Fc41d(m, Network(mqtt="broker", broker=("127.0.0.1", b.port), mqtt_connect_ms=0),
                  Fc41dConfig(reply_ms=0))
        u = FakeUart()
        f.attach(u)
        f.got_ip = True
        f.on_tx(b'AT+QMTOPEN=0,"broker",8883\r\n')
        m.advance(0.5)
        f.on_tx(b'AT+QMTCONN=0,"client"\r\n')
        assert _wait_for(m, u, b"+QMTCONN: 0,0,0")
        f.on_tx(b'AT+QMTCLOSE=0\r\nAT+QMTOPEN=0,"broker",8883\r\n')
        m.advance(0.5)
        u.rx.clear()
        f.on_tx(b'AT+QMTCONN=0,"client"\r\n')
        assert _wait_for(m, u, b"+QMTCONN: 0,0,0")
        assert not _wait_for(m, u, b"+QMTSTAT", 0.5)
        assert b.connects == 2
        assert f.mqtt[0].connected
    finally:
        b.close()


def test_module_power_pin():
    """The Venus E Mini switches the module's power with PA1: low turns the
    module off (connections drop, no answers), high boots it afresh, so its
    Wi-Fi comes up and is announced again after the MCU restarts."""
    m, f, u = module()
    gpio = m.bus.get("GPIOA")
    f.power_from_gpio(gpio, 1)
    f.power_on()
    m.advance(5.0)
    assert f.got_ip and b"+QSTASTAT:GOT_IP" in u.rx
    f.on_tx(b'AT+QMTOPEN=0,"broker",8883\r\n')
    m.advance(0.5)
    assert f.mqtt[0].open
    u.rx.clear()
    # the MCU makes PA1 an output; it is low already, so only the mode changes
    gpio.write32(0x00, (gpio.regs[0x00] & ~0xF0) | 0x20)
    assert not f.powered and not f.got_ip and not f.mqtt
    f.on_tx(b"AT+QVERSION\r\n")
    m.advance(5.0)
    assert u.rx == b""                                         # off: no answer, no URC
    gpio.write32(0x10, 1 << 1)                                 # PA1 high
    assert f.powered
    m.advance(5.0)
    assert b"ready" in u.rx and b"+QSTASTAT:GOT_IP" in u.rx
    f.on_tx(b"AT+QVERSION\r\n")
    assert b"+QVERSION:" in u.rx
    # held low across an MCU reset: the reset releases the pin (pulled up), the module boots
    gpio.write32(0x14, 1 << 1)
    assert not f.powered
    gpio.reset()
    assert f.powered


def test_spi_nor_flash_saves_only_after_a_change(tmp_path):
    from marsemu.periph.n32g45x import SpiNorFlash
    m = Machine()
    n32g45x.build(m)
    path = tmp_path / "spi.bin"
    fl = SpiNorFlash(m, size=1 << 12, path=str(path))
    fl.save()
    assert not path.exists()
    for cmd in ((0x06,), (0x02, 0, 0, 0, 7)):
        for b in cmd:
            fl.xfer(b)
        fl._end()
    fl.save()
    assert path.read_bytes()[0] == 7


def _qspi():
    from marsemu.core.machine import Machine
    from marsemu.periph import n32g45x
    m = Machine(flash_size=1 << 16, sram_size=1 << 16)
    n32g45x.build(m)
    flash = n32g45x.attach_qspi_flash(m, size=1 << 16)
    return m, m.bus.get("QSPI"), flash


def _standard(q, *words):
    q.write32(0x00, 0x0307)
    q.write32(0x08, 1)
    for w in words:
        q.write32(0x60, w)
    q.read32(0x28)
    return [q.read32(0x60) for _ in words]


def _enhanced(q, tmod, ctrl1=0):
    q.write32(0x00, 0x00800307 | tmod)
    q.write32(0x04, ctrl1)
    q.write32(0x08, 1)


def test_qspi_program_read_and_xip():
    m, q, flash = _qspi()
    _standard(q, 0x06)
    _standard(q, 0x01, 0x02, 0x02)  # quad enable
    assert _standard(q, 0x35, 0)[1] == 0x02
    _standard(q, 0x06)
    _enhanced(q, 0x0400)
    for w in (0x32, 0x1234, 0xA5, 0x5A):
        q.write32(0x60, w)
        assert q.read32(0x28) & 0x2  # polling between bytes keeps the frame open
    _standard(q, 0x05, 0)  # reconfiguration ends the page program
    assert flash.mem[0x1234:0x1236] == b"\xa5\x5a"
    assert m.read(0x90001234, 2) == b"\xa5\x5a"
    _enhanced(q, 0x0800, ctrl1=2)
    q.write32(0x60, 0x6B)
    q.write32(0x60, 0x1234)
    assert [q.read32(0x60) for _ in range(3)] == [0xA5, 0x5A, 0xFF]


def test_qspi_sector_erase_needs_write_enable():
    m, q, flash = _qspi()
    flash.mem[0x2000] = 0
    flash.on_change(0x2000, 1)
    _standard(q, 0x20, 0x00, 0x20, 0x00)
    assert flash.mem[0x2000] == 0
    _standard(q, 0x06)
    _standard(q, 0x20, 0x00, 0x20, 0x00)
    assert flash.mem[0x2000] == 0xFF and m.read(0x90002000, 1) == b"\xff"


def test_qspi_warns_once_about_unknown_commands(caplog):
    _, q, _ = _qspi()
    _standard(q, 0x77)
    _standard(q, 0x77)
    assert caplog.text.count("unknown flash command 0x77") == 1


def test_qspi_flash_is_kept_in_the_state_dir(tmp_path):
    from marsemu.periph.n32g45x import attach_qspi_flash
    from marsemu.core.machine import Machine
    from marsemu.periph import n32g45x
    path = str(tmp_path / "qspiflash.bin")
    m, q, flash = _qspi()
    flash.path = path
    _standard(q, 0x06)
    _standard(q, 0x02, 0x00, 0x00, 0x10, 0x42)
    flash.save()
    m2 = Machine(flash_size=1 << 16, sram_size=1 << 16)
    n32g45x.build(m2)
    attach_qspi_flash(m2, path=path, size=1 << 16)
    assert m2.read(0x90000010, 1) == b"\x42"


def test_spi_nor_flash_stays_busy_for_the_configured_time():
    from marsemu.periph.n32g45x import SpiNorFlash
    m = Machine()
    n32g45x.build(m)
    fl = SpiNorFlash(m, size=1 << 16)
    fl.erase_ms, fl.program_ms = 40.0, 2.0

    def tx(*bs):
        out = [fl.xfer(b) for b in bs]
        fl._end()
        return out

    def busy():
        return tx(0x05, 0)[1] & 1

    tx(0x06)
    tx(0x02, 0, 0x10, 0, 1, 2, 3)
    assert busy()
    assert tx(0x03, 0, 0x10, 0, 0)[4] == 0xFF  # reads are not answered while busy
    tx(0x06)                                   # and write enable is ignored
    m.advance(0.003)
    assert not busy()
    assert tx(0x03, 0, 0x10, 0, 0, 0, 0)[4:] == [1, 2, 3]
    tx(0x20, 0, 0x10, 0)                       # so this erase does nothing
    assert tx(0x03, 0, 0x10, 0, 0)[4] == 1
    tx(0x06)
    tx(0x20, 0, 0x10, 0)
    m.advance(0.039)
    assert busy()
    m.advance(0.002)
    assert not busy()
    assert tx(0x03, 0, 0x10, 0, 0)[4] == 0xFF
    tx(0x06)
    tx(0xC7)                                   # chip erase takes erase_ms too
    assert busy()


def test_a_phone_notices_when_the_module_restarts_or_goes_off():
    m, f, u = module()
    states = []
    f.on("ble_state", states.append)
    _advertise(m, f)
    f.ble_connect()
    f.power_off()
    assert states == ["connected", "disconnected"] and not f.ble_connected
    f.ble_connect()
    f.ble_write(b"lost")                        # nobody is there
    assert states == ["connected", "disconnected"] and not f.ble_connected
    f.power_on()
    m.advance(1)
    _advertise(m, f)
    f.ble_connect()
    f.on_tx(b"AT+QRST\r\n")
    m.advance(0.2)
    assert states == ["connected", "disconnected"] * 2


def test_a_module_that_starts_hears_nothing():
    m, f, u = module()
    m.fc41d_test = f
    f.on_tx(b"AT+QBLEINIT=2\r\n")
    u.rx.clear()
    f.on_tx(b"AT+QRST\r\nAT\r\n")                # what follows at once is lost too
    assert u.rx == b"OK\r\n"
    for _ in range(12):
        m.advance(0.05)
        f.on_tx(b"AT\r\n")
    assert u.rx == b"OK\r\n"
    m.advance(0.1)
    assert u.rx == b"OK\r\n\r\nready\r\n"
    _ask(m, u, b"AT+QBLEINIT=2", b"OK")
    _ask(m, u, b"AT+QBLENAME?", b"+QBLENAME:Quec_BT")
    _ask(m, u, b"AT+QBLENAME=MST", b"OK")
    f.power_off()
    f.power_on()
    m.advance(1)
    _ask(m, u, b"AT+QBLENAME?", b"+QBLENAME:MST")               # it keeps that


def test_only_the_network_that_is_there_can_be_joined():
    """The replies are those of the module's own firmware."""
    m, f, u = module(wifi_connect_ms=100, version="FC41DAAR18A04M02_HM.bin_202409090159")
    m.fc41d_test = f
    _ask(m, u, b"AT+QSTAAPINFO?", b"ERROR")
    _ask(m, u, b"AT+QSTAAPINFODEF=EmuNet,wrongpass1", b"OK", 20)
    assert b"QSTASTAT" not in u.rx and not f.wifi_up            # it does not say what is wrong
    _ask(m, u, b"AT+QSTAST", b"STATION_DOWN")
    _ask(m, u, b"AT+QSTAAPINFODEF?", b'+QSTAAPINFODEF: "EmuNet","wrongpass1"')
    _ask(m, u, b"AT+QSTAAPINFO=NoSuchNet,emulator", b"OK", 14)
    assert u.rx.count(b"+QSTASTAT:SCAN_NO_AP") == 3 and not f.wifi_up
    _ask(m, u, b"AT+QSTAAPINFO=EmuNet,emulator", b"+QSTASTAT:GOT_IP", 1.5)
    assert f.stored == ("EmuNet", "wrongpass1")                 # after a restart it is back to that
    f.power_off()
    f.power_on()
    m.advance(30)
    assert not f.wifi_up


def test_a_second_loss_does_not_hide_the_dead_connection():
    """As measured with the module's own firmware 202409090159: the ping decides, however often the network goes."""
    for losses in (1, 2, 3):
        m, f, u = module(version="FC41DAAR18A04M02_HM.bin_202409090159")
        m.fc41d_test = f
        f.stored = ("EmuNet", "emulator")
        f.power_on()
        m.advance(5)
        _ask(m, u, b'AT+QMTCFG="keepalive",0,20', b"OK")
        _ask(m, u, b'AT+QMTOPEN=0,"broker",8883', b"+QMTOPEN: 0,0")
        _ask(m, u, b'AT+QMTCONN=0,"client"', b"+QMTCONN: 0,0,0")
        for _ in range(losses):
            f.wifi_disconnect()
            u.rx.clear()
            m.advance(2)
            assert u.rx.count(b"SCAN_NO_AP") == 1
            f.wifi_restore()
            m.advance(8)
            assert f.got_ip and b"+QMT" not in u.rx
        if losses == 2:                     # closing it is as quick as ever
            _ask(m, u, b"AT+QMTCLOSE=0", b"+QMTCLOSE: 0,0", 0.1)
            continue
        u.rx.clear()
        m.advance(41 - 10 * losses)
        assert u.rx.endswith(b"\r\n+QMTCONN: 0,1\r\n\r\n+QMTSTAT: 0,2\r\n")       # at once: the network is there
        _ask(m, u, b'AT+QMTOPEN=0,"broker",8883', b"+QMTOPEN: 0,0")


def test_a_version_without_a_date_is_not_taken_for_a_new_one():
    for version, build in (("FC41DTEST_HM.bin", ""), ("FC41DAAR18A04M02_HM.bin_202409090159", "202409090159")):
        _, f, _ = module(version=version)
        assert f.build == build and f.build < "202506"


def test_an_update_that_makes_no_sense_is_answered():
    import time
    m, f, u = module()
    m.fc41d_test = f
    f.got_ip = True
    f.net.http_mode = "real"
    f.on_tx(b"AT+QWLANOTA=nowhere\r\n")
    end = time.time() + 5
    while b"ERROR" not in u.rx and time.time() < end:
        time.sleep(0.01)
        m.advance(0.1)
    assert b"ERROR" in u.rx
    _ask(m, u, b"AT", b"OK")


def test_the_network_comes_back():
    m, f, u = module(wifi_connect_ms=100, boot_ms=10)
    f.power_on()
    m.advance(5)
    assert f.got_ip
    for _ in range(2):
        f.wifi_disconnect()
        f.wifi_restore()
        f.wifi_disconnect()
        u.rx.clear()
        m.advance(20)
        assert not f.wifi_up and u.rx.count(b"SCAN_NO_AP") == 3
        f.wifi_restore()
        m.advance(8)
        assert f.got_ip


def test_no_scan_report_after_the_mcu_stopped_looking():
    m, f, u = module(wifi_connect_ms=100, boot_ms=10)
    f.cfg.reply_ms = Fc41dConfig.reply_ms
    f.power_on()
    m.advance(5)
    f.urc = lambda text, *a, real=f.urc, **k: (real(text, *a, **k), "SCAN_NO_AP" in text and f.on_tx(b"AT+QSTASTOP\r\n"))
    f.wifi_disconnect()
    m.advance(20)
    assert b"OK" in u.rx and b"SCAN_NO_AP" not in u.rx


def test_a_certificate_takes_the_module_as_long_as_its_flash():
    """About 97 ms to delete one or to get ready for one, as the module's own firmware takes: an
    MCU that is answered sooner sends its next certificate at another moment."""
    m, f, u = module()
    f.cfg.reply_ms = Fc41dConfig.reply_ms
    for command, answer in ((b'AT+QSSLCERT="CA",0', b"OK"), (b'AT+QSSLCERT="CA",2,5', b"CONNECT")):
        u.rx.clear()
        f.on_tx(command + b"\r\n")
        m.advance(0.090)
        assert answer not in u.rx
        m.advance(0.015)
        assert answer in u.rx
    f.on_tx(b"abcde")
    m.advance(0.01)
    assert f.certs["CA"] == b"abcde" and u.rx.endswith(b"abcdeOK\r\n")


def test_a_phone_waits_until_the_device_advertises():
    m, f, u = module(ble_rx_mode="raw")
    f.ble_write(b"early")
    m.advance(5)
    assert not f.ble_connected and not u.rx
    _advertise(m, f)
    u.rx.clear()
    m.advance(3)
    assert f.ble_connected and bytes(u.rx).endswith(b"early")
    f.ble_disconnect()
    f.on_tx(b"AT+QBLEADVSTOP\r\n")
    m.advance(0.1)
    f.ble_connect()
    f.ble_disconnect()                                          # gave up
    f.on_tx(b"AT+QBLEADVSTART\r\n")
    m.advance(3)
    assert not f.ble_connected


def test_a_phone_writes_only_to_what_the_device_offers():
    m, f, u = module(ble_rx_mode="raw")
    _advertise(m, f)
    f.ble_connect()
    m.advance(2)
    u.rx.clear()
    f.ble_write(b"lost", "abcd")
    assert not u.rx


def test_no_address_after_the_network_has_gone():
    m, f, u = module(wifi_connect_ms=100, boot_ms=10)
    f.power_on()
    m.advance(0.5)
    assert f.wifi_up and not f.got_ip
    f.wifi_disconnect()
    u.rx.clear()
    m.advance(5)
    assert not f.got_ip and b"GOT_IP" not in u.rx


def test_every_rejection_is_reported():
    m, f, u = module()
    seen = []
    f.on("at_error", lambda line, why: seen.append(line))
    lines = ["AT+QNOSUCH", "AT+QNOSUCH", "ATX", "AT+QVERSION=1"]
    for line in lines:
        f.on_tx(line.encode() + b"\r\n")
    assert seen == lines and u.rx.count(b"ERROR") == 4


def test_a_characteristic_is_named_without_quotes():
    """As with the module's own firmware."""
    m, f, u = module(ble_rx_mode="raw")
    m.fc41d_test = f
    got = []
    f.on("ble_notify", lambda uuid, data: got.append(data))
    _advertise(m, f)
    f.ble_connect()
    uuid = f.ble_chars[-1].encode()
    for args in (b"%s,hello", b"%s,5,68656c6c6f"):
        _ask(m, u, b"AT+QBLEGATTSNTFY=" + args % uuid, b"OK")
        _ask(m, u, b"AT+QBLEGATTSNTFY=" + args % (b'"%s"' % uuid), b"ERROR")
    assert got == [b"hello"] * 2


@pytest.mark.parametrize("err", [0, 566])
def test_a_connection_made_after_the_network_has_gone_is_dropped(err):
    m, f, u = module()
    m.fc41d_test = f
    f.wifi_up = f.got_ip = True
    pending, closed = [], []
    f.net.socket_open = lambda s, cb: pending.append(cb)
    f.net.socket_close = closed.append
    _ask(m, u, b'AT+QIOPEN=1,"TCP","192.168.1.9",80,0,1', b"OK")
    f.wifi_disconnect()
    m.advance(0.1)
    u.rx.clear()
    closed.clear()
    pending[0](err)
    m.advance(0.5)
    assert b"QIOPEN" not in u.rx and len(closed) == 1 and 1 not in f.sockets


def test_an_http_body_does_not_split_a_reply():
    m, f, u = module(http_ms=300)
    f.cfg.reply_ms = 5
    f.wifi_up = f.got_ip = True
    f.certs["CA"] = b"c" * 1000
    f.net.http = lambda method, url, headers, body, cb: cb(200, b"body")
    for line in (b'AT+QHTTPCFG="response/output",1', b'AT+QHTTPCFG="url","http://h/x"', b"AT+QHTTPGET=60"):
        f.on_tx(line + b"\r\n")
        m.advance(0.02)
    u.rx.clear()
    m.advance(0.27)
    f.on_tx(b'AT+QSSLCERT="CA",1\r\n')
    m.advance(1)
    rx = bytes(u.rx)
    assert rx.index(b"c" * 1000) < rx.index(b"OK") < rx.index(b"+QHTTPURC")


def test_a_wifi_network_with_other_than_ascii_characters():
    name, password = "B\u00fcro \u2603", "gr\u00fc\u00df-gott"
    m, f, u = module(ssid=name, password=password)
    f.on_tx(f"AT+QSTAAPINFODEF={name},{password}\r\n".encode())
    m.advance(10)
    assert f.got_ip and f.cfg.stored == (name, password)
    u.rx.clear()
    f.on_tx(b"AT+QSTAAPINFODEF?\r\n")
    assert f'"{name}"'.encode() in u.rx
    f.on_tx("AT+QSTAAPINFODEF=EmuNet,\u00fc\u00fc\u00fc\u00fc\r\n".encode())      # 8 bytes: long enough
    assert f.cfg.stored == ("EmuNet", "\u00fc" * 4)


def test_the_dashboard_logs_the_answers_and_changes_none():
    from unittest.mock import MagicMock
    from marsemu.ui.session import DeviceSession
    script = (b"AT+QVERSION\r\n", b"AT+QMTOPEN=0,\"broker\",8883\r\n", b"AT+QSSLCERT=\"CA\",2,3\r\n", b"abc",
              b"AT+QWLANOTA=\"http://x/y\"\r\n")
    answers, logged = [], []
    for watched in (False, True):
        m, f, u = module()
        f.got_ip = True
        if watched:
            session = MagicMock()
            session.emu.fc41d = f
            session._log = lambda ch, way, text: logged.append(text)
            DeviceSession._hook_module(session)
        for data in script:
            f.on_tx(data)
            m.advance(0.5)
        answers.append(bytes(u.rx))
    assert answers[0] == answers[1] and b"CONNECT" in answers[0]
    assert "CONNECT" in logged and any("QMTOPEN: 0,0" in text for text in logged)
