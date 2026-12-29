"""FC41D AT engine tests (no firmware needed)."""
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
    assert b"+QVERSION: FC41DAAR18A04M02_HM.bin_202409090159" in u.rx and u.rx.endswith(b"OK\r\n")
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
    assert bytes(u.rx) == b'\r\n+QIRD: 5,"192.168.1.77",12345\r\nfirst\r\nOK\r\n'
    u.rx.clear()
    f.on_tx(b"AT+QIRD=1,1500\r\n")
    assert bytes(u.rx).startswith(b'\r\n+QIRD: 7,"192.168.1.78",12345\r\nsecond!')
    u.rx.clear()
    f.on_tx(b"AT+QIRD=1,0\r\n")
    assert b"+QIRD: 12,12,0" in u.rx


def test_ble_notify_hex_and_raw():
    m, f, u = module()
    got = []
    f.on("ble_notify", lambda uuid, d: got.append(d))
    f.on_tx(b"AT+QBLEGATTSNTFY=ff02,3,730102\r\n")
    f.on_tx(b"AT+QBLEGATTSNTFY=ff02,3,\x00\x01\x02\r\n")
    assert got == [b"\x73\x01\x02", b"\x00\x01\x02"]



def test_ble_writes_wait_until_the_connection_settles():
    """A central's first writes reach the firmware BLE_SETTLE_S after it
    connects, in order, as a phone's do; later ones go straight through."""
    from marsemu.fc41d.module import BLE_SETTLE_S
    m, f, u = module(ble_rx_mode="raw")
    f.ble_connect()
    assert b"+QBLESTAT:CONNECTED" in u.rx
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
    assert bytes(u.rx).startswith(b'\r\n+QSSLCERT: "CA",1\r\n+QSSLCERT: "User Cert",0\r\n+QSSLCERT: "User Key",0\r\n')
    u.rx.clear()
    f.cfg.version = "FC41DAAR18A04M02_HM.bin_202503010000"
    f.cfg.preloaded_certs["User Key"] = "236f"
    f.on_tx(b"AT+QSSLCERT?\r\n")
    assert b'+QSSLCERT: "CA",1,' in u.rx and b'+QSSLCERT: "User Key",1,236f\r\n' in u.rx


def test_wifi_autojoin_waits_for_idle():
    m, f, u = module(wifi_connect_ms=100, wifi_idle_ms=500)
    f.power_on()
    for _ in range(5):  # MCU busy: a command every 200 ms
        f.on_tx(b"AT\r\n")
        m.advance(0.2)
    assert not f.wifi_up
    m.advance(1.0)
    assert f.wifi_up and b"+QSTASTAT:WLAN_CONNECTED" in u.rx


def test_a_join_held_back_until_asked_has_its_address_at_once():
    m, f, u = module(wifi_connect_ms=100, wifi_idle_ms=500)
    f.power_on()
    for _ in range(5):
        f.on_tx(b"AT\r\n")
        m.advance(0.2)
    while not f.wifi_up:                        # a B2500 (V226.5) polls like this,
        f.on_tx(b"AT+QSTAST\r\n")
        m.advance(0.01)
    assert f.got_ip                             # and opens MQTT at the first STATION_UP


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
    f.ble_connect()
    f.power_off()
    assert states == ["connected", "disconnected"] and not f.ble_connected
    f.ble_connect()
    f.ble_write(b"lost")                        # nobody is there
    assert states == ["connected", "disconnected"] and not f.ble_connected
    f.power_on()
    f.ble_connect()
    f.on_tx(b"AT+QRST\r\n")
    m.advance(0.2)
    assert states == ["connected", "disconnected"] * 2
