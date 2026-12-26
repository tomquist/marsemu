"""The access point the emulated module joins: 802.11 management, WPA2-PSK, bridging.

One network, one station.  The station's firmware does its half for real: it
scans, authenticates, associates and runs the 4-way handshake, so a wrong
password fails the way it does on a real network.
"""
from __future__ import annotations

import hashlib
import hmac
import logging
import random
import struct
from collections import deque
from typing import Callable, Deque, List, Optional, Tuple

from .aes import key_wrap

log = logging.getLogger("fc41d.ap")

BROADCAST = b"\xff" * 6
EAPOL = 0x888E
SNAP = b"\xaa\xaa\x03\0\0\0"
RSN_IE = bytes.fromhex("30140100000fac040100000fac040100000fac020000")
RATES = b"\x01\x08\x82\x84\x8b\x96\x0c\x12\x18\x24"
EXT_RATES = b"\x32\x04\x30\x48\x60\x6c"
BEACON_TU = 100

KEY_V2, KEY_PAIRWISE, KEY_INSTALL, KEY_ACK, KEY_MIC, KEY_SECURE, KEY_ENC = 2, 8, 0x40, 0x80, 0x100, 0x200, 0x1000


def mac_bytes(text: str) -> bytes:
    return bytes.fromhex(text.replace(":", "").replace("-", ""))


def _prf(key: bytes, label: bytes, data: bytes, n: int) -> bytes:
    out = b""
    i = 0
    while len(out) < n:
        out += hmac.new(key, label + b"\0" + data + bytes([i]), hashlib.sha1).digest()
        i += 1
    return out[:n]


def elements(data: bytes) -> dict:
    """The information elements of a management frame, first of each ID."""
    out, i = {}, 0
    while i + 2 <= len(data) and i + 2 + data[i + 1] <= len(data):
        out.setdefault(data[i], data[i + 2:i + 2 + data[i + 1]])
        i += 2 + data[i + 1]
    return out


class AccessPoint:
    def __init__(self, ssid: str, password: str, bssid: str = "aa:bb:cc:dd:ee:ff", channel: int = 6, rssi: int = -52):
        self.bssid = mac_bytes(bssid)
        self.channel, self.rssi = channel, rssi
        self.mac = None
        self.enabled = True
        #: called with (destination, source, EtherType, payload) of every frame the station sends
        self.on_ethernet: Optional[Callable[[bytes, bytes, int, bytes], None]] = None
        #: called with "associated", "ready" (keys agreed) or "gone"
        self.on_state: Callable[[str], None] = lambda state: None
        self.sta: Optional[bytes] = None
        # not secret, and the same in every run: so is what the module does then
        self._rng = random.Random(ssid)
        self.gtk = self._rng.randbytes(16)
        self._pmk: Optional[bytes] = None
        self.configure(ssid, password)
        self._seq = 0
        self._forget()

    def configure(self, ssid: str, password: str) -> None:
        """Name and password of the network (an empty password: an open one)."""
        if (ssid, password) != (getattr(self, "ssid", None), getattr(self, "password", None)):
            self.ssid, self.password = ssid, password
            self._pmk = None

    def attach(self, mac) -> None:
        self.mac = mac
        mac.air = self
        mac.m.clock.after_ms(BEACON_TU * 1.024, self._beacon, "beacon")

    # ------------------------------------------------------------- transmit
    def _header(self, fc0: int, fc1: int, a1: bytes, a2: bytes, a3: bytes) -> bytes:
        self._seq = self._seq + 1 & 0xFFF
        return bytes([fc0, fc1, 0, 0]) + a1 + a2 + a3 + struct.pack("<H", self._seq << 4)

    def _mgmt(self, subtype: int, to: bytes, body: bytes) -> None:
        self.mac.deliver(self._header(subtype << 4, 0, to, self.bssid, self.bssid) + body, rssi=self.rssi)

    def _info(self, probe: bool) -> bytes:
        ssid = self.ssid.encode("utf-8", "surrogateescape")
        cap = 0x0401 | (0x10 if self.password else 0)
        out = struct.pack("<QHH", self.mac.tsf(), BEACON_TU, cap) + bytes([0, len(ssid)]) + ssid + RATES
        out += bytes([3, 1, self.channel])
        if not probe:
            out += bytes([5, 4, 0, 1, 0, 2 if self._sleeping else 0])
        return out + b"\x2a\x01\x00" + EXT_RATES + (RSN_IE if self.password else b"")

    def _beacon(self) -> None:
        self.mac.m.clock.after_ms(BEACON_TU * 1.024, self._beacon, "beacon")
        if self.enabled and self.mac.state == 3:
            self._mgmt(8, BROADCAST, self._info(False))

    def send(self, dst: bytes, src: bytes, ethertype: int, payload: bytes) -> bool:
        """Bridge an Ethernet frame to the station."""
        if self.sta is None or not self.ready:
            return False
        self._data(dst, src, ethertype, payload)
        return True

    def _data(self, dst: bytes, src: bytes, ethertype: int, payload: bytes) -> None:
        key = None
        fc1, crypt = 0x02, b""
        if self.tk is not None:
            group = dst[0] & 1
            self.pn += 1
            pn = self.pn
            crypt = bytes([pn & 0xFF, pn >> 8 & 0xFF, 0, 0x60 if group else 0x20]) + struct.pack("<I", pn >> 16)
            key = self.gtk if group else self.tk
            fc1 |= 0x40
        frame = self._header(0x08, fc1, dst, self.bssid, src) + crypt + SNAP + struct.pack(">H", ethertype) + payload
        if self.ps:
            self._sleeping.append((frame, key))
        else:
            self.mac.deliver(frame, key, self.rssi)

    # -------------------------------------------------------------- receive
    def transmit(self, mac, frame: bytes, key: Optional[bytes]) -> bool:
        """A frame from the station; returns whether it was acknowledged."""
        fc0, fc1 = frame[0], frame[1]
        ra = frame[4:10]
        kind, sub = fc0 >> 2 & 3, fc0 >> 4
        if ra != self.bssid and not ra[0] & 1 or not self.enabled:
            return False
        sender = frame[10:16]
        if kind == 1:
            if sub == 10 and self._sleeping:    # PS-Poll
                self._release(1)
            return True
        if len(frame) < 24:
            return True
        if sender == self.sta:
            asleep = bool(fc1 & 0x10)
            if self.ps and not asleep:
                self.ps = False
                self._release(len(self._sleeping))
            self.ps = asleep
        if kind == 0:
            self._management(sub, sender, frame[24:])
        elif kind == 2 and not sub & 4:
            at = 26 if sub & 8 else 24
            if sender != self.sta:
                self._mgmt(12, sender, struct.pack("<H", 7))   # class 3 frame from a stranger
                return True
            if fc1 & 0x40:
                if key is None or key != self.tk:
                    log.warning("frame encrypted with a key that is not the session's")
                    return True
                at += 8
            elif self.tk is not None and frame[at + 6:at + 8] != b"\x88\x8e":
                return True                     # unprotected data on a protected network
            if frame[at:at + 6] == SNAP:
                self._ethernet(frame[16:22], sender, struct.unpack_from(">H", frame, at + 6)[0], frame[at + 8:])
        return True

    def _release(self, n: int) -> None:
        for _ in range(min(n, len(self._sleeping))):
            frame, key = self._sleeping.popleft()
            if self._sleeping:
                frame = bytes([frame[0], frame[1] | 0x20]) + frame[2:]
            self.mac.deliver(frame, key, self.rssi)

    def _management(self, sub: int, sender: bytes, body: bytes) -> None:
        if sub == 4:
            ssid = elements(body).get(0, b"")
            if ssid in (b"", self.ssid.encode("utf-8", "surrogateescape")):
                self._mgmt(5, sender, self._info(True))
        elif sub == 11:
            alg, seq, _ = struct.unpack_from("<HHH", body)
            self._mgmt(11, sender, struct.pack("<HHH", alg, seq + 1, 0 if alg == 0 else 13))
            if alg == 0:
                self.lost()
        elif sub in (0, 2):
            ies = elements(body[4 if sub == 0 else 10:])
            ok = ies.get(0) == self.ssid.encode("utf-8", "surrogateescape") and bool(self.password) == (0x30 in ies)
            self._mgmt(1 if sub == 0 else 3, sender,
                       struct.pack("<HHH", 0x0401 | (0x10 if self.password else 0), 0 if ok else 1, 0xC001)
                       + RATES + EXT_RATES)
            if ok:
                self._associated(sender)
        elif sub in (10, 12) and sender == self.sta:
            self.lost()

    # ------------------------------------------------------------- session
    def _forget(self) -> None:
        self.sta = None
        self.tk: Optional[bytes] = None
        self.ready = False
        self.pn = 0
        self.ps = False
        self._sleeping: Deque[Tuple[bytes, Optional[bytes]]] = deque()
        self._replay = 0
        self._ptk = b""
        self._step = 0
        self._session = getattr(self, "_session", 0) + 1

    def lost(self) -> None:
        """The station left, or is off."""
        if self.sta is not None:
            self._forget()
            self.on_state("gone")

    def disconnect(self, reason: int = 1) -> None:
        """Throw the station out (it may come back)."""
        if self.sta is not None and self.mac is not None:
            self._mgmt(12, self.sta, struct.pack("<H", reason))
            self.lost()

    def _associated(self, sta: bytes) -> None:
        self._forget()
        self.sta = sta
        self.on_state("associated")
        if self.password:
            self._anonce = self._rng.randbytes(32)
            self.mac.m.clock.after_ms(5, lambda s=self._session: self._message(s, 1, 4), "eapol")
        else:
            self._up()

    def _up(self) -> None:
        self.ready = True
        self.on_state("ready")

    def _ethernet(self, dst: bytes, src: bytes, ethertype: int, payload: bytes) -> None:
        if ethertype == EAPOL:
            self._eapol(payload)
        elif self.ready and self.on_ethernet is not None:
            self.on_ethernet(dst, src, ethertype, payload)

    # --------------------------------------------------- the 4-way handshake
    def _message(self, session: int, n: int, tries: int) -> None:
        """Send message 1 or 3, again every second until it is answered."""
        if session != self._session or self._step > n:
            return
        if not tries:
            log.warning("the module's 4-way handshake failed: wrong password for %r?", self.ssid)
            self.disconnect(15)
            return
        self._replay += 1
        if n == 1:
            self._step = 1
            info, data = KEY_V2 | KEY_PAIRWISE | KEY_ACK, b""
        else:
            self._step = 3
            info = KEY_V2 | KEY_PAIRWISE | KEY_INSTALL | KEY_ACK | KEY_MIC | KEY_SECURE | KEY_ENC
            data = RSN_IE + b"\xdd\x16\0\x0f\xac\x01\x01\0" + self.gtk
            data += b"\xdd" + bytes(-len(data) - 1 & 7) if len(data) & 7 else b""
            data = key_wrap(self._ptk[16:32], data)
        body = struct.pack(">BHHQ", 2, info, 16, self._replay) + self._anonce + bytes(16)
        body += struct.pack("<Q", self.pn) + bytes(8)
        tail = struct.pack(">H", len(data)) + data
        head = struct.pack(">BBH", 2, 3, len(body) + 16 + len(tail))
        mic = bytes(16)
        if info & KEY_MIC:
            mic = hmac.new(self._ptk[:16], head + body + mic + tail, hashlib.sha1).digest()[:16]
        self._data(self.sta, self.bssid, EAPOL, head + body + mic + tail)
        self.mac.m.clock.after_ms(1000, lambda: self._message(session, n, tries - 1), "eapol")

    def _eapol(self, p: bytes) -> None:
        if len(p) < 99 or p[1] != 3 or not self.password:
            return
        p = p[:4 + struct.unpack_from(">H", p, 2)[0]]
        info = struct.unpack_from(">H", p, 5)[0]
        if not info & KEY_MIC or info & KEY_ACK:
            return
        if self._step == 1:
            if self._pmk is None:
                self._pmk = hashlib.pbkdf2_hmac("sha1", self.password.encode("utf-8", "surrogateescape"),
                                                self.ssid.encode("utf-8", "surrogateescape"), 4096, 32)
            snonce = p[17:49]
            pair = min(self.bssid, self.sta) + max(self.bssid, self.sta)
            nonces = min(self._anonce, snonce) + max(self._anonce, snonce)
            ptk = _prf(self._pmk, b"Pairwise key expansion", pair + nonces, 48)
            if self._mic_ok(ptk, p):
                self._ptk = ptk
                self._step = 2
                self._message(self._session, 3, 4)
        elif self._step == 3 and self._mic_ok(self._ptk, p):
            self._step = 4
            self.tk = self._ptk[32:48]
            self._up()

    @staticmethod
    def _mic_ok(ptk: bytes, p: bytes) -> bool:
        want = hmac.new(ptk[:16], p[:81] + bytes(16) + p[97:], hashlib.sha1).digest()[:16]
        return hmac.compare_digest(want, p[81:97])
