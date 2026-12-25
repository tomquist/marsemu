"""The FC41D's Bluetooth LE core and the central that talks to it (no firmware needed).

``Driver`` stands in for the module's link-layer driver: it fills the exchange
memory the way the hardware expects it.  The processor does not run.
"""
import struct

import pytest

from marsemu.bk7231n.aes import AES
from marsemu.bk7231n.ble import EM_BASE, FIQ_BTDM, HALF_SLOT, INT_CRYPT, INT_FIFO, INT_FINE, INT_SLEEP, BleCore
from marsemu.bk7231n.chip import Bk7231n

IP, LE = 0x900000, 0x900800
STATUS, ACK, ENABLE, FIFO = IP + 0x1C, IP + 0x20, IP + 0x18, IP + 0x24
ADDRESS = bytes.fromhex("49000042478c")                 # least significant byte first
TABLE, CS, TX, RX, BUF, LIST = 0x40, 0x100, 0x200, 0x300, 0x1000, 0x500
NAME = b"\x02\x01\x06\x08\x09HM_TEST"


class Driver:
    def __init__(self):
        self.chip = Bk7231n()
        self.m = self.chip.m
        self.core = self.chip.ble
        self.central = self.core.central
        self.entry = 0
        self.rx = 0
        self.w(IP + 0x2C, TABLE // 4)
        self.w(LE + 0x90, 7 << 8)
        self.w(LE + 0x28, RX // 4)
        self.w(ENABLE, INT_FIFO)
        for i in range(6):
            self.em(RX + 28 * i, "<14H", (RX + 28 * ((i + 1) % 6)) // 4, *[0] * 9, BUF + 0x100 * i, *[0] * 3)

    def w(self, addr, v):
        self.m.bus.write(addr, v)

    def r(self, addr):
        return self.m.bus.read(addr)

    def em(self, off, fmt, *values):
        self.m.write(EM_BASE + off, struct.pack(fmt, *values))

    def half(self, off):
        return struct.unpack("<H", self.m.read(EM_BASE + off, 2))[0]

    def advance(self, seconds):
        clock = self.m.clock
        end = clock.cycles + int(seconds * clock.hz)
        while clock.next_deadline() is not None and clock.next_deadline() <= end:
            clock.cycles = max(clock.cycles, clock.next_deadline())
            clock.run_due()
        clock.cycles = end

    def line(self):
        return bool(self.chip.icu.level >> FIQ_BTDM & 1)

    def push(self, at, window=None):
        """Program the activity of the control structure for time ``at`` (half microseconds)."""
        i, self.entry = self.entry, (self.entry + 1) % 4
        slot = at // HALF_SLOT
        self.em(TABLE + 16 * i, "<5H", 2 | 1 << 3, slot & 0xFFFF, slot >> 16, 624 - at % HALF_SLOT, CS // 4)
        if window is not None:
            self.em(CS + 0x1E, "<H", window)
        self.w(IP + 0x100, 1 << 31 | i)
        return i

    def event(self):
        """Read the end of an activity as the interrupt handler does: status, then acknowledge."""
        assert self.r(STATUS) & INT_FIFO and self.line()
        v = self.r(FIFO)
        self.w(ACK, INT_FIFO)
        assert v & 0x8002 == 0x8002 and self.half(TABLE + 16 * (v >> 24 & 0xF)) >> 3 & 7 == 3
        return v & 0x1C

    def advertise(self, filter_policy=0, at=None):
        self.em(CS, "<HH", 4, 3 << 8)
        self.m.write(EM_BASE + CS + 8, ADDRESS)
        self.em(CS + 0x16, "<H", filter_policy << 8)
        self.em(CS + 0x24, "<H", TX // 4)
        self.em(CS + 0x36, "<H", 7 << 5)
        self.em(TX, "<3H", (TX + 16) // 4, (6 + len(NAME)) << 8, 0x2000)
        self.em(TX + 16, "<3H", 0, (6 + 3) << 8 | 4, 0x2100)
        self.m.write(EM_BASE + 0x2000, NAME)
        self.m.write(EM_BASE + 0x2100, b"\x02\x0a\x04")
        self.push(self.core.now() + 1000 if at is None else at)
        self.advance(0.01)
        return self.event()

    def packet(self):
        """The next filled receive descriptor: (header, sync time stamp, payload); releases it."""
        d = RX + 28 * self.rx
        f = struct.unpack("<14H", self.m.read(EM_BASE + d, 28))
        if not f[0] >> 15:
            return None
        self.rx = (self.rx + 1) % 6
        self.em(d, "<H", f[0] & 0x7FFF)
        assert f[1] == 0 and f[6] >> 11 == 3                # no error; the activity's label
        return f[2], (f[4] | f[5] << 16) * HALF_SLOT + 624 - (f[6] & 0x3FF), self.m.read(EM_BASE + f[10], f[2] >> 8)

    def connect(self):
        self.central.connect()
        assert self.advertise() == 1 << 4
        self.request = self.packet()
        # the link: a ring of two transmit descriptors, both free
        self.em(CS, "<HH", 3, 3 << 8)
        self.em(TX, "<3H", 0x8000 | (TX + 16) // 4, 0, 0)
        self.em(TX + 16, "<3H", 0x8000 | TX // 4, 0, 0)
        self.em(CS + 0x24, "<H", TX // 4)
        _, sync, body = self.request
        size, offset, interval = struct.unpack_from("<BHH", body, 19)
        start = sync - 2 * 47 + 16 * (10 + len(body))
        self.anchor = start + 2500 * (1 + offset) + 1250 * size
        self.interval = interval * 2500

    def connection_event(self, window=1000):
        """One event at the expected anchor (window: microseconds); returns the flags and the packets."""
        self.push(self.anchor - window, window)
        self.advance((self.anchor - self.core.now()) / 2e6 + 0.02)
        self.anchor += self.interval
        flags, got = self.event(), []
        while (p := self.packet()) is not None:
            got.append(p)
        return flags, got


@pytest.fixture
def d():
    return Driver()


def test_reset_values_and_self_clearing_bits(d):
    assert d.r(IP + 4) == d.r(LE + 4) == 0x0A000F00
    d.w(IP, 0xF0000000)
    d.w(LE, 0xF3000100)
    assert d.r(IP) == 0 and d.r(LE) == 0x100
    assert not d.r(STATUS) and not d.line()


def test_clock_is_latched_and_can_be_set(d):
    d.advance(0.0100001)                                    # 32 half slots, 0.2 half microseconds
    assert d.r(IP + 0xF8) == 0
    d.w(IP + 0xF8, 1 << 31)
    assert (d.r(IP + 0xF8), d.r(IP + 0xFC)) == (32, 624)
    d.advance(0.0001)
    assert d.r(IP + 0xFC) == 624
    d.w(IP + 0xF8, 1 << 31)
    assert (d.r(IP + 0xF8), d.r(IP + 0xFC)) == (32, 424)
    d.w(IP + 0xF8, 1 << 30 | 0xFFFFFFF)
    d.advance(HALF_SLOT / 2e6)
    d.w(IP + 0xF8, 1 << 31)
    assert d.r(IP + 0xF8) == 0                              # 28 bits


def test_timer_fires_once_and_at_once_if_late(d):
    d.w(IP + 0xE4, 32)
    d.advance(0.02)
    assert not d.r(STATUS)                                  # not enabled
    d.w(ENABLE, INT_FINE)
    d.advance(0.0001)
    assert d.r(STATUS) == INT_FINE and d.line()             # late
    d.w(ACK, INT_FINE)
    d.advance(0.1)
    assert not d.r(STATUS) and not d.line()
    d.w(IP + 0xE4, (d.core.now() // HALF_SLOT) + 32)
    d.advance(0.0095)
    assert not d.r(STATUS)
    d.advance(0.001)
    assert d.r(STATUS) == INT_FINE


def test_sleep_wakes_up(d):
    d.w(ENABLE, INT_SLEEP)
    d.w(IP + 0x34, 320)
    d.w(IP + 0x30, 7)
    assert d.r(IP + 0x30) >> 15 & 1
    d.advance(0.0099)
    assert not d.r(STATUS)
    d.advance(0.0002)
    assert d.r(STATUS) == INT_SLEEP and d.r(IP + 0x38) == 320 and not d.r(IP + 0x30) >> 15 & 1


def test_aes_is_little_endian(d):
    key, block = bytes(range(16)), bytes(range(0x20, 0x30))
    d.w(ENABLE, INT_CRYPT)
    for i in range(4):
        d.w(IP + 0xB4 + 4 * i, int.from_bytes(key[4 * i:4 * i + 4], "little"))
    d.m.write(EM_BASE + 0x130, block)
    d.w(IP + 0xC4, 0x130 // 4)
    d.w(IP + 0xB0, 1)
    d.advance(0.0001)
    assert d.r(STATUS) == INT_CRYPT and not d.r(IP + 0xB0) & 1
    assert d.m.read(EM_BASE + 0x140, 16)[::-1] == AES(key[::-1]).encrypt(block[::-1])


def test_advertising_is_seen_and_ends(d):
    c, seen = d.central, []
    c.on_advertising = seen.append
    assert d.advertise() == 0
    assert c.advertising and c.name == "HM_TEST" and c.address == "8c:47:42:00:00:49"
    assert c.adv_data == NAME and c.scan_rsp == b"\x02\x0a\x04"
    for _ in range(3):
        d.advance(0.09)
        d.advertise()
    d.advance(0.15)
    assert c.advertising
    d.advance(0.3)                                          # silence
    assert not c.advertising and seen == [True, False]


def test_aborted_advertising_ends_with_the_programmed_event(d):
    d.advertise()
    d.w(LE, 1 << 25)                                        # nothing is programmed: no effect on what follows
    d.advertise()
    assert d.central.advertising
    d.push(d.core.now() + 2000)
    d.w(LE, 1 << 25)
    d.advance(0.01)
    d.event()
    assert not d.central.advertising


def test_connection_request(d):
    d.connect()
    header, sync, body = d.request
    assert header & 0xF == 5 and header >> 8 == len(body) == 34
    assert body[6:12] == ADDRESS and body[:6] == bytes.fromhex("c0de4d415253")[::-1] and header >> 6 & 1
    size, offset, interval, latency, timeout = struct.unpack_from("<B4H", body, 19)
    assert 6 <= interval <= 3200 and 10 <= timeout <= 3200 and timeout * 8 > interval * 2 * (latency + 1)
    assert 5 <= body[33] & 0x1F <= 16
    assert d.central.connected and not d.central.advertising


def test_filter_policy(d):
    d.central.connect()
    assert d.advertise(filter_policy=2) == 0 and d.packet() is None
    d.w(LE + 0x130, 1 << 16 | LIST // 4)
    d.m.write(EM_BASE + LIST, b"\x02\xc0" + bytes.fromhex("c0de4d415253")[::-1])
    assert d.advertise(filter_policy=2) == 1 << 4
    assert d.central.connected


def test_connection_events(d):
    d.connect()
    anchor = d.anchor
    d.em(TX, "<3H", (TX + 16) // 4, 9 << 8 | 3, 0x3000)     # queued: a length response
    d.m.write(EM_BASE + 0x3000, b"\x15" + struct.pack("<4H", 251, 2120, 251, 2120))
    flags, got = d.connection_event()
    assert flags == 1 << 4 | 1 << 3
    assert d.half(TX) >> 15 and d.half(CS + 0x24) == (TX + 16) // 4
    assert got[0][1] - 2 * 47 == anchor                     # the time stamp the driver tracks the peer with
    assert [p[2][0] for p in got[:3]] == [0x08, 0x0C, 0x14] and all(p[0] & 3 == 3 for p in got[:3])
    assert got[3][0] & 3 == 2 and got[3][2][4] == 0x02      # exchange MTU
    # an idle event is one empty packet
    flags, got = d.connection_event()
    assert flags == 1 << 4 and [(p[0], p[2]) for p in got] == [(1, b"")]


def test_packet_without_a_buffer_is_repeated(d):
    d.connect()
    for i in range(6):
        d.em(RX + 28 * i + 0x14, "<H", 0)
    flags, got = d.connection_event()
    assert flags == 1 << 4 and [p[2] for p in got] == [b""] and d.central.next_pdu()[1][0] == 0x08
    for i in range(6):
        d.em(RX + 28 * i + 0x14, "<H", BUF + 0x100 * i)
    assert d.connection_event()[1][0][2][0] == 0x08


def test_disconnection_has_an_event_of_its_own(d):
    d.connect()
    d.central.disconnect()
    assert [p[2][0] for p in d.connection_event()[1]] == [0x08, 0x0C, 0x14, 3] and d.central.connected
    assert [p[2] for p in d.connection_event()[1]] == [b"\x02\x13"] and not d.central.connected


def test_connection_request_without_a_buffer_is_repeated(d):
    d.em(RX + 0x14, "<H", 0)
    d.central.connect()
    assert d.advertise() == 1 << 4 and not d.central.connected
    assert d.half(RX) >> 15 and d.half(RX + 2) == 4         # an error, for the driver to release
    d.em(RX, "<H", d.half(RX) & 0x7FFF)
    assert d.advertise() == 1 << 4 and d.central.connected


def test_missed_window_and_supervision_timeout(d):
    gone = []
    d.central.on_disconnect = lambda: gone.append(d.central.disconnect_reason)
    d.connect()
    d.connection_event()
    d.anchor += 6000                                        # listens too late
    assert d.connection_event() == (0, [])
    d.advance(3.5)
    assert not gone
    d.advance(1)
    assert gone == [0x08] and not d.central.connected


@pytest.mark.parametrize("reset", [lambda d: d.m.reset(), lambda d: d.w(IP, 1 << 31)], ids=["chip", "core"])
def test_reset_drops_programmed_activities(d, reset):
    d.push(d.core.now() + 1000)
    d.advance(0.01)
    d.push(d.core.now() + 100000)
    assert d.line()
    reset(d)
    assert not d.line()
    d.advance(0.1)
    assert not d.core.fifo and not d.core.int_raw


class Server:
    """A peripheral's GATT server, directly behind the central's packets."""
    TABLE = [(1, "2800", b"\x00\x18"), (2, "2803", struct.pack("<BHH", 2, 3, 0x2A00)), (3, "2a00", b""),
             (16, "2800", b"\x00\xff"), (17, "2803", struct.pack("<BHH", 0x04, 18, 0xFF01)), (18, "ff01", b""),
             (19, "2803", struct.pack("<BHH", 0x10, 20, 0xFF02)), (20, "ff02", b""), (21, "2902", b""),
             (22, "2803", struct.pack("<BHH", 0x28, 23, 0xFF06)), (23, "ff06", b""), (24, "2902", b"")]

    def __init__(self, central, mtu=247):
        self.c, self.mtu = central, mtu
        self.control, self.writes, self.confirmed, self.longest = [], [], 0, 0
        self.pending = b""
        central.connected = True
        central.established(0)

    def l2cap(self, cid, sdu, size=251):
        frame = struct.pack("<HH", len(sdu), cid) + sdu
        for i in range(0, len(frame), size):
            self.c.packet((1 if i else 2, frame[i:i + size]))

    def run(self):
        while (pdu := self.c.next_pdu()) is not None:
            self.c.acknowledged()
            llid, data = pdu
            self.longest = max(self.longest, len(data))
            if llid == 3:
                self.control.append(data)
                if data[0] == 0x14:
                    self.c.packet((3, b"\x15" + struct.pack("<4H", 100, 2120, 100, 2120)))
                continue
            self.pending = data if llid == 2 else self.pending + data
            n, cid = struct.unpack_from("<HH", self.pending)
            if len(self.pending) == n + 4 and cid == 4:
                rsp = self.att(self.pending[4:])
                if rsp is not None:
                    self.l2cap(4, rsp)

    def att(self, p):
        op = p[0]
        if op == 0x02:
            return struct.pack("<BH", 3, self.mtu)
        if op in (0x08, 0x10):
            start, end, kind = struct.unpack_from("<3H", p, 1)
            found = [(i, h, v) for i, (h, k, v) in enumerate(self.TABLE) if start <= h <= end and k == f"{kind:04x}"]
            if not found:
                return struct.pack("<BBHB", 1, op, start, 0x0A)
            i, h, v = found[0]                              # one at a time: the client has to come back
            if op == 0x08:
                return struct.pack("<BBH", 9, 2 + len(v), h) + v
            last = next((a[0] - 1 for a in self.TABLE[i + 1:] if a[1] == "2800"), 0xFFFF)
            return struct.pack("<BBHH", 0x11, 4 + len(v), h, last) + v
        if op == 0x04:
            start, end = struct.unpack_from("<2H", p, 1)
            found = [(h, k) for h, k, _ in self.TABLE if start <= h <= end]
            return b"\x05\x01" + struct.pack("<HH", found[0][0], int(found[0][1], 16)) if found else \
                struct.pack("<BBHB", 1, op, start, 0x0A)
        if op in (0x12, 0x52):
            self.writes.append((op, struct.unpack_from("<H", p, 1)[0], p[3:]))
            return b"\x13" if op == 0x12 else None
        if op == 0x1E:
            self.confirmed += 1
            return None
        return struct.pack("<BBHB", 1, op, 0, 6)


def test_gatt_client(d):
    c, ready, notes = d.central, [], []
    c.on_ready = lambda: ready.append(True)
    c.on_notify = lambda uuid, data: notes.append((uuid, data))
    c.write("FF01", b"early")
    s = Server(c)
    s.run()
    assert ready and c.ready and c.mtu == 247
    assert c.services == [("1800", [("2a00", 3, 2)]),
                          ("ff00", [("ff01", 18, 0x04), ("ff02", 20, 0x10), ("ff06", 23, 0x28)])]
    # switched on: notifications of one, indications of the other; then what was waiting
    assert s.writes == [(0x12, 21, b"\1\0"), (0x12, 24, b"\2\0"), (0x52, 18, b"early")]
    s.writes.clear()
    data = bytes(range(244))
    c.write("0000ff01-0000-1000-8000-00805f9b34fb", data)
    c.write("ff06", b"with response")
    c.write("ff01", b"next")
    s.run()
    assert s.writes == [(0x52, 18, data), (0x12, 23, b"with response"), (0x52, 18, b"next")]
    assert s.longest == 100                                 # what the peer can receive
    s.l2cap(4, b"\x1b\x14\x00" + data, 27)
    s.l2cap(4, b"\x1d\x17\x00now")
    s.run()
    assert notes == [("ff02", data), ("ff06", b"now")] and s.confirmed == 1
    with pytest.raises(ValueError):
        c.write("ff01", bytes(245))
    with pytest.raises(KeyError):
        c.write("ff09", b"")


def test_subscribe_only_to(d):
    d.central.subscribe = {"ff06"}
    s = Server(d.central)
    s.run()
    assert d.central.ready and [w[1] for w in s.writes] == [24]


def test_link_layer_and_signalling_requests(d):
    c = d.central
    s = Server(c)
    s.run()
    assert [p[0] for p in s.control] == [0x08, 0x0C, 0x14]
    s.control.clear()
    for pdu in (b"\x0e" + bytes(8), b"\x12", b"\x16\x01\x01", b"\x0c\x09\x00\x00\x00\x00", b"\x30"):
        c.packet((3, pdu))
    s.run()
    assert [p[0] for p in s.control] == [0x09, 0x13, 0x18, 0x07] and s.control[-1][1] == 0x30
    s.control.clear()
    s.l2cap(5, struct.pack("<BBH4H", 0x12, 7, 8, 40, 80, 2, 500))
    llid, rsp = c.next_pdu()
    assert (llid, rsp) == (2, struct.pack("<HHBBHH", 6, 5, 0x13, 7, 2, 0))
    s.run()
    op, size, offset, interval, latency, timeout, instant = struct.unpack("<BB5H", s.control[0])
    assert (op, interval, latency, timeout) == (0, 80, 2, 500)
    # the new interval counts from the instant on
    old, first = c.interval * 2500, c.arrival(0, 1 << 60)
    at = c.arrival(first + (instant - 1) * old, 1 << 60)
    assert c.counter == instant - 1 and c.interval == old // 2500
    assert c.arrival(at + 1, 1 << 60) == at + old + offset * 2500 + size * 1250 and c.interval == 80


def test_parameter_update_behind_a_long_queue(d):
    c = d.central
    Server(c).run()
    for _ in range(40):
        c.write("ff01", bytes(100))
    assert c.update_parameters(40, 0, 500) and not c.update_parameters(80, 0, 500)
    c.packet((3, b"\x0f" + struct.pack("<4H", 80, 80, 0, 500) + bytes(15)))
    first, interval = c.arrival(0, 1 << 60), c.interval * 2500
    c.arrival(first + 20 * interval, 1 << 60)
    sent = []
    while (pdu := c.next_pdu()) is not None:
        sent.append(pdu)
        c.acknowledged()
    update, reject = [p for llid, p in sent if llid == 3]
    # the instant lies ahead of the event the packet goes out in, not of the one it was queued in
    assert c.counter == 20 and struct.unpack_from("<H", update, 10)[0] == 26 and reject == b"\x11\x0f\x2a"
    c.arrival(first + 26 * interval + 1, 1 << 60)
    assert c.interval == 40


def test_disconnect_from_both_ends(d):
    c, gone = d.central, []
    c.on_disconnect = lambda: gone.append(c.disconnect_reason)
    s = Server(c)
    s.run()
    c.disconnect()
    assert c.connected
    s.run()
    assert s.control[-1] == b"\x02\x13" and gone == [0x16] and not c.connected
    Server(c)
    c.packet((3, b"\x02\x13"))
    assert gone == [0x16, 0x13] and not c.connected
