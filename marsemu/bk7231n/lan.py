"""The network behind the emulated access point: a small user-mode IP stack.

It answers what the module's own stack (lwIP) asks a home network for: ARP,
DHCP, DNS, ping and NTP, and hands UDP datagrams and TCP connections to
whoever subscribes (see ``bridge``).  Every host name resolves to an address
of its own out of 198.18.0.0/15 (reserved for tests), so a connection still
knows the name it was made for.
"""
from __future__ import annotations

import datetime as _dt
import logging
import struct
from typing import Callable, Dict, Optional, Tuple

from .wifi_ap import BROADCAST, AccessPoint

log = logging.getLogger("fc41d.lan")

SYN, FIN, RST, PSH, ACK = 2, 1, 4, 8, 16
WINDOW = 32768
#: A router checks that an address is free before it offers it. Without the wait
#: the module reports its address before its "ready", where a B2500 misses it
#: and restarts the module for ever.
OFFER_MS = 1000
POOL = 0xC6120000


def ip_bytes(text: str) -> bytes:
    return bytes(int(x) for x in text.split("."))


def ip_text(b: bytes) -> str:
    return ".".join(map(str, b))


def checksum(data: bytes) -> int:
    if len(data) & 1:
        data += b"\0"
    s = sum(struct.unpack(f">{len(data) // 2}H", data))
    while s >> 16:
        s = (s & 0xFFFF) + (s >> 16)
    return ~s & 0xFFFF


class TcpConnection:
    """One TCP connection with the module.  Nothing is lost on the emulated link
    but what a sleeping module misses, so loss recovery is go-back-N on a timer."""

    def __init__(self, lan: "Lan", host: str, local: Tuple[bytes, int], port: int):
        self.lan, self.host, self.local, self.port = lan, host, local, port
        self.on_open: Callable[[], None] = lambda: None
        self.on_data: Callable[[bytes], None] = lambda data: None
        #: the module closed its side, or the connection was reset
        self.on_close: Callable[[], None] = lambda: None
        self.state = "new"
        self.snd_una = self.snd_nxt = 0x1000
        self.rcv_nxt = 0
        self.mss, self.window = 536, 0
        self.out = bytearray()                  # from snd_una on
        self.closing = self.fin_sent = self.peer_closed = False
        self._timer = None
        self._idle_tries = 0

    # --------------------------------------------------------- application side
    def accept(self) -> None:
        if self.state == "new":
            self.state = "syn-received"
            self._segment(SYN | ACK, self.snd_una)
            self.snd_nxt = self.snd_una + 1
            self._arm()

    def refuse(self) -> None:
        if self.state != "closed":
            self._segment(RST | ACK, self.snd_nxt)
            self._drop(notify=False)

    abort = refuse

    def send(self, data: bytes) -> None:
        if self.state != "closed" and not self.closing:
            self.out += data
            self._push()

    def close(self) -> None:
        """Close our side once everything queued has been delivered."""
        if self.state != "closed" and not self.closing:
            self.closing = True
            self._push()

    # ------------------------------------------------------------------ wire
    def _segment(self, flags: int, seq: int, data: bytes = b"") -> None:
        opts = b"\x02\x04\x05\xb4" if flags & SYN else b""
        self.lan.send_tcp(self.local, self.port, seq & 0xFFFFFFFF, self.rcv_nxt, flags, data, opts)

    def _push(self) -> None:
        if self.state != "open":
            return
        while True:
            at = self.snd_nxt - self.snd_una
            n = min(len(self.out) - at, self.mss, self.window - at)
            if n <= 0:
                break
            self._segment(ACK | PSH, self.snd_nxt, bytes(self.out[at:at + n]))
            self.snd_nxt += n
        if self.closing and not self.fin_sent and self.snd_nxt - self.snd_una == len(self.out):
            self._segment(ACK | FIN, self.snd_nxt)
            self.snd_nxt += 1
            self.fin_sent = True
        if self.snd_nxt != self.snd_una or self.out:
            self._arm()

    def _arm(self) -> None:
        if self._timer is None:
            self._timer = self.lan.after_ms(1500, self._timeout)

    def _timeout(self) -> None:
        self._timer = None
        if self.state == "closed" or self.snd_una == self.snd_nxt and not self.out:
            return
        self._idle_tries += 1
        if self._idle_tries > 8:
            self._segment(RST | ACK, self.snd_nxt)
            self._drop()
        elif self.state == "syn-received":
            self._segment(SYN | ACK, self.snd_una)
            self._arm()
        elif self.state == "syn-sent":
            self._segment(SYN, self.snd_una)
            self._arm()
        else:
            self.snd_nxt, self.fin_sent = self.snd_una, False
            if not self.window:
                self.window = 1                 # probe a closed window
            self._push()

    def _drop(self, notify: bool = True) -> None:
        if self.state != "closed":
            self.state = "closed"
            self.lan.connections.pop((self.local, self.port), None)
            if self._timer is not None:
                self._timer.cancel()
            if notify and not self.peer_closed:
                self.on_close()

    def receive(self, seq: int, ack: int, flags: int, window: int, data: bytes, mss: Optional[int]) -> None:
        if flags & RST:
            self._drop()
            return
        if mss:
            self.mss = min(mss, 1460)
        if self.state == "syn-sent":
            if flags & (SYN | ACK) == SYN | ACK:
                self.rcv_nxt = seq + 1 & 0xFFFFFFFF
                self.snd_una = self.snd_nxt
                self.window, self.state = window, "open"
                self._segment(ACK, self.snd_nxt)
                self.on_open()
                self._push()
            return
        if flags & SYN:
            if self.state == "syn-received":
                self._segment(SYN | ACK, self.snd_una)
            return
        if flags & ACK:
            self.window = window
            self._idle_tries = 0                # it is there, even if it cannot take more
            n = ack - self.snd_una & 0xFFFFFFFF
            if self.state == "syn-received" and n == 1:
                self.snd_una += 1
                n = 0
                self.state = "open"
                self.on_open()
            if 0 < n <= self.snd_nxt - self.snd_una:
                fin_acked = self.fin_sent and n == self.snd_nxt - self.snd_una
                del self.out[:n]
                self.snd_una += n
                if fin_acked and self.peer_closed:
                    self._drop(notify=False)
                    return
        if self.state != "open":
            return
        fin = bool(flags & FIN)
        if data or fin:
            skip = self.rcv_nxt - seq & 0xFFFFFFFF
            if skip <= len(data) and not self.peer_closed:
                data = data[skip:]
                self.rcv_nxt = self.rcv_nxt + len(data) + fin & 0xFFFFFFFF
                self._segment(ACK, self.snd_nxt)
                if data:
                    self.on_data(data)
                if fin:
                    self.peer_closed = True
                    self.on_close()
                    self.close()
            else:
                self._segment(ACK, self.snd_nxt)
        if self.peer_closed and self.fin_sent and self.snd_una == self.snd_nxt:
            self._drop(notify=False)
            return
        self._push()


class Lan:
    def __init__(self, ap: AccessPoint, ip: str = "192.168.1.50", gateway: str = "192.168.1.1",
                 netmask: str = "255.255.255.0", dns: str = "", now: Callable[[], _dt.datetime] = None):
        self.ap = ap
        self.ip, self.gateway, self.netmask = ip_bytes(ip), ip_bytes(gateway), ip_bytes(netmask)
        self.dns = ip_bytes(dns) if dns else self.gateway
        self.mac = b"\x02" + ap.bssid[1:5] + b"\x01"
        #: UTC, for NTP
        self.now = now or (lambda: _dt.datetime.now(_dt.timezone.utc))
        #: (module's port, (address, port) it wrote to, datagram)
        self.on_udp: Callable[[int, Tuple[str, int], bytes], None] = lambda port, dest, data: None
        #: a new connection: accept() or refuse() it, now or later
        self.on_tcp: Callable[[TcpConnection], None] = lambda conn: conn.refuse()
        #: DHCP has given the module its address
        self.on_lease: Callable[[], None] = lambda: None
        #: name -> False: the name does not exist
        self.resolvable: Callable[[str], bool] = lambda name: True
        self.connections: Dict[Tuple[Tuple[bytes, int], int], TcpConnection] = {}
        self.names: Dict[str, bytes] = {}
        self._ident = 0
        self._port = 40000
        ap.on_ethernet = self._ethernet

    def after_ms(self, ms: float, fn: Callable[[], None]):
        return self.ap.mac.m.clock.after_ms(ms, fn, "lan")

    def reset(self) -> None:
        """The module is gone: so are its connections."""
        for c in list(self.connections.values()):
            c._drop()

    def host_of(self, ip: bytes) -> str:
        for name, addr in self.names.items():
            if addr == ip:
                return name
        return ip_text(ip)

    def address_of(self, name: str) -> bytes:
        name = name.lower().rstrip(".")
        if name not in self.names:
            self.names[name] = struct.pack(">I", POOL + 1 + len(self.names))
        return self.names[name]

    # -------------------------------------------------------------- sending
    def _ip(self, src: bytes, dst: bytes, proto: int, payload: bytes) -> bool:
        if len(payload) > 1480:
            log.warning("a %d byte packet does not fit the emulated network", len(payload))
            return False
        self._ident = self._ident + 1 & 0xFFFF
        h = struct.pack(">BBHHHBBH", 0x45, 0, 20 + len(payload), self._ident, 0x4000, 64, proto, 0) + src + dst
        h = h[:10] + struct.pack(">H", checksum(h)) + h[12:]
        to = BROADCAST if dst == b"\xff" * 4 else self.ap.sta
        return to is not None and self.ap.send(to, self.mac, 0x0800, h + payload)

    def _pseudo(self, src: bytes, dst: bytes, proto: int, n: int) -> bytes:
        return src + dst + struct.pack(">BBH", 0, proto, n)

    def send_udp(self, src: Tuple[str, int], port: int, data: bytes, dst: Optional[bytes] = None) -> bool:
        """A datagram for the module's UDP ``port`` from ``src``."""
        a, d = ip_bytes(src[0]), dst or self.ip
        u = struct.pack(">HHHH", src[1], port, 8 + len(data), 0) + data
        ck = checksum(self._pseudo(a, d, 17, len(u)) + u) or 0xFFFF
        return self._ip(a, d, 17, u[:6] + struct.pack(">H", ck) + data)

    def send_tcp(self, src: Tuple[bytes, int], port: int, seq: int, ack: int, flags: int, data: bytes, opts: bytes) -> None:
        t = struct.pack(">HHIIBBHHH", src[1], port, seq, ack if flags & ACK else 0, (20 + len(opts)) << 2, flags,
                        WINDOW, 0, 0) + opts + data
        ck = checksum(self._pseudo(src[0], self.ip, 6, len(t)) + t)
        self._ip(src[0], self.ip, 6, t[:16] + struct.pack(">H", ck) + t[18:])

    def connect(self, port: int, src_ip: str = "") -> TcpConnection:
        """Open a connection to a port the module listens on."""
        self._port = 40000 + (self._port - 39999) % 20000
        local = (ip_bytes(src_ip) if src_ip else self.gateway, self._port)
        c = self.connections[local, port] = TcpConnection(self, ip_text(local[0]), local, port)
        c.state = "syn-sent"
        c._segment(SYN, c.snd_una)
        c.snd_nxt = c.snd_una + 1
        c._arm()
        return c

    # ------------------------------------------------------------- receiving
    def _ethernet(self, dst: bytes, src: bytes, ethertype: int, p: bytes) -> None:
        if ethertype == 0x0806 and len(p) >= 28:
            self._arp(p)
        elif ethertype == 0x0800 and len(p) >= 20:
            hl, total = (p[0] & 15) * 4, struct.unpack_from(">H", p, 2)[0]
            if struct.unpack_from(">H", p, 6)[0] & 0x3FFF:
                log.warning("fragmented packet from the module dropped")
                return
            body = p[hl:total]
            {1: self._icmp, 6: self._tcp, 17: self._udp}.get(p[9], lambda *a: None)(p[12:16], p[16:20], body)

    def _arp(self, p: bytes) -> None:
        op, sender, target = struct.unpack_from(">H", p, 6)[0], p[8:18], p[24:28]
        # the gateway answers for the whole network, but not for the module's own
        # address, which it probes before it uses it
        if op == 1 and target != self.ip and target != sender[6:]:
            self.ap.send(sender[:6], self.mac, 0x0806, p[:6] + b"\0\2" + self.mac + target + sender)

    def _icmp(self, src: bytes, dst: bytes, p: bytes) -> None:
        if len(p) >= 8 and p[0] == 8:
            r = b"\0\0\0\0" + p[4:]
            self._ip(dst, src, 1, r[:2] + struct.pack(">H", checksum(r)) + r[4:])

    def _udp(self, src: bytes, dst: bytes, p: bytes) -> None:
        if len(p) < 8:
            return
        sport, dport, n = struct.unpack_from(">HHH", p)
        data = p[8:n]
        if dport == 67:
            if data[240:243] == b"\x35\x01\x01":        # a DISCOVER
                self.after_ms(OFFER_MS, lambda: self._dhcp(data))
            else:
                self._dhcp(data)
        elif dport == 53:
            answer = self._dns(data)
            if answer:
                self.send_udp((ip_text(dst), 53), sport, answer)
        elif dport == 123 and len(data) >= 48:
            t = int((self.now() - _dt.datetime(1900, 1, 1, tzinfo=_dt.timezone.utc)).total_seconds() * 2 ** 32)
            stamp = struct.pack(">Q", t)
            self.send_udp((ip_text(dst), 123), sport, b"\x24\x02\x06\xec" + bytes(8) + b"LOCL" + stamp + data[40:48]
                          + stamp + stamp)
        else:
            self.on_udp(sport, (self.host_of(dst), dport), data)

    def _dhcp(self, p: bytes) -> None:
        if len(p) < 241 or p[0] != 1:
            return
        opts, i = {}, 240
        while i + 1 < len(p) and p[i] != 255:
            if p[i] == 0:
                i += 1
                continue
            opts[p[i]] = p[i + 2:i + 2 + p[i + 1]]
            i += 2 + p[i + 1]
        kind = opts.get(53, b"\0")[0]
        if kind not in (1, 3):
            return
        wanted = opts.get(50) or p[12:16]
        reply = 2 if kind == 1 else 5 if wanted == self.ip else 6
        o = bytes([53, 1, reply, 54, 4]) + self.gateway
        if reply != 6:
            o += b"\x33\x04" + struct.pack(">I", 86400) + b"\x01\x04" + self.netmask + b"\x03\x04" + self.gateway \
                + b"\x06\x04" + self.dns
        yi = self.ip if reply != 6 else bytes(4)
        r = b"\x02" + p[1:4] + p[4:8] + p[8:12] + bytes(4) + yi + self.gateway + bytes(4) + p[28:44] + bytes(192) \
            + b"\x63\x82\x53\x63" + o + b"\xff"
        self.send_udp((ip_text(self.gateway), 67), 68, r.ljust(300, b"\0"), b"\xff" * 4)
        if reply == 5:
            self.on_lease()

    def _dns(self, q: bytes) -> bytes:
        try:
            labels, i = [], 12
            while q[i]:
                labels.append(q[i + 1:i + 1 + q[i]].decode("latin1"))
                i += 1 + q[i]
            qtype = struct.unpack_from(">H", q, i + 1)[0]
        except (IndexError, struct.error):
            return b""
        name = ".".join(labels)
        known = self.resolvable(name)
        answers = b""
        if known and qtype == 1:
            answers = b"\xc0\x0c\0\1\0\1" + struct.pack(">IH", 300, 4) + self.address_of(name)
        return q[:2] + struct.pack(">HHHHH", 0x8180 | (0 if known else 3), 1, bool(answers), 0, 0) + q[12:i + 5] + answers

    def _tcp(self, src: bytes, dst: bytes, p: bytes) -> None:
        if len(p) < 20:
            return
        sport, dport, seq, ack, off, flags, window = struct.unpack_from(">HHIIBBH", p)
        off = (off >> 4) * 4
        mss, i = None, 20
        while i < off and p[i]:
            if p[i] == 1:
                i += 1
                continue
            if p[i] == 2:
                mss = struct.unpack_from(">H", p, i + 2)[0]
            i += max(2, p[i + 1])
        key = ((dst, dport), sport)
        c = self.connections.get(key)
        if c is not None and flags & (SYN | ACK) == SYN and c.state == "open":
            c._drop()                           # the module reuses the port: the old one is dead
            c = None
        if c is None:
            if flags & RST:
                return
            c = TcpConnection(self, self.host_of(dst), key[0], sport)
            c.rcv_nxt = seq + len(p) - off + bool(flags & (SYN | FIN)) & 0xFFFFFFFF
            if flags & (SYN | ACK) != SYN:
                c.snd_nxt = ack
                c._segment(RST | ACK, ack)
                return
            self.connections[key] = c
            c.mss, c.window = min(mss or 536, 1460), window
            self.on_tcp(c)
        elif c.state != "new":
            c.receive(seq, ack, flags, window, p[off:], mss)
