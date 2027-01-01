"""Emulated Quectel FC41D Wi-Fi/BLE module (Hame "HM" AT firmware flavour).

The MCU firmware talks to the FC41D over a UART with Quectel AT commands.
This class sits on that UART and answers like the module would, while the
"outside world" (Wi-Fi, BLE central, MQTT broker, HTTP servers, sockets) is
provided by :class:`marsemu.fc41d.net.Network`.

Everything the firmware does through the module is recorded in
:attr:`Fc41d.log` and reported through listener callbacks so scripts and the
CLI can observe and drive the device.
"""
from __future__ import annotations

import binascii
import logging
import queue
import random
import re
import time
from contextlib import contextmanager
from dataclasses import dataclass, field
from typing import Callable, Dict, List, Optional, Tuple

from ..periph.n32g45x import UartDevice
from .net import Network

log = logging.getLogger("fc41d")
atlog = logging.getLogger("fc41d.at")


def topic_matches(pattern: str, topic: str) -> bool:
    p = pattern.split("/")
    t = topic.split("/")
    for i, part in enumerate(p):
        if part == "#":
            return True
        if i >= len(t):
            return False
        if part != "+" and part != t[i]:
            return False
    return len(p) == len(t)


def cert_checksum(data: bytes) -> int:
    """16-bit checksum the Hame FC41D firmware reports for stored certificates:
    the sum of their bytes (as its own firmware answers in emulation)."""
    return sum(data) & 0xFFFF


def split_args(s: str) -> List[str]:
    """Split an AT argument list on commas, honouring double quotes."""
    out, cur, q = [], [], False
    for ch in s:
        if ch == '"':
            q = not q
            cur.append(ch)
        elif ch == "," and not q:
            out.append("".join(cur))
            cur = []
        else:
            cur.append(ch)
    out.append("".join(cur))
    return [a.strip() for a in out]


def unq(s: str) -> str:
    s = s.strip()
    return s[1:-1] if len(s) >= 2 and s[0] == '"' and s[-1] == '"' else s


#: module builds that answer AT+QSSLCERT? without a checksum
#: every build advertises again by itself when the phone has gone, but these report DISCONNECTED then, and
#: take an AT+QBLEADVSTART (202501211626 and later report ADVERTISING and reject it)
DISCONNECTED_BUILDS = ("202406141323", "202409090159")
OLD_CERT_FORMAT_BUILDS = ("202406141323", "202409090159", "202501211626")
#: virtual seconds between a central connecting and its first write reaching
#: the firmware: a phone discovers the services and enables notifications
#: first, which takes about this long. Firmware drops a write that comes too
#: soon after the connection event: the Venus E 3.0 one within 0.45 s.
BLE_SETTLE_S = 1.0
#: from the first advertisement to the connection of a phone that waits (0.3 s with the module's own firmware)
BLE_CONNECT_MS = 300.0


@dataclass
class Fc41dConfig:
    version: str = "FC41DAAR18A04M02_HM.bin_202409090159"
    wifi_mac: str = "c8:47:8c:00:00:01"
    ble_mac: str = "c8:47:8c:00:00:02"
    #: the Wi-Fi network that is there.  A module with other settings does not get in
    ssid: str = "EmuNet"
    password: str = "emulator"
    #: network and password that the MCU stored in the module; None: marsemu stores those of the network
    #: that is there, as the app would have (``wifi_provisioned``)
    stored: Optional[Tuple[str, str]] = None
    rssi: int = -48
    ip: str = "192.168.1.50"
    gateway: str = "192.168.1.1"
    netmask: str = "255.255.255.0"
    dns: str = "192.168.1.1"
    #: module has stored Wi-Fi credentials and auto-joins after boot
    wifi_provisioned: bool = True
    #: Wi-Fi association delay after boot / AT+QSTAAPINFO
    wifi_connect_ms: int = 1500
    #: from there to the address (as with the module's own firmware)
    dhcp_ms: int = 1000
    echo: bool = False
    #: the version the module has updated itself to (AT+QWLANOTA); kept in the state directory
    updated: str = ""
    #: whether the firmware it updated itself to takes signed packages only (None: told from the version)
    signs: Optional[bool] = None
    #: the name the MCU has given it (AT+QBLENAME); kept in the state directory
    ble_name: str = "Quec_BT"
    #: BSSID reported by AT+QGETWIFISTATE (devices report it as wifi_mac)
    bssid: str = "02:00:00:00:00:01"
    #: how long the module takes to answer a command
    reply_ms: float = 3.0
    #: shortest gap between two +QMTRECV URCs: messages that arrive at the
    #: same instant (two injects in one go) reach the MCU one after the
    #: other, as they would through a broker; back to back on the UART the
    #: firmwares keep only the first
    mqtt_recv_gap_ms: float = 200.0
    #: a URC waits until the reply to a command has left the UART, plus this
    #: gap, as on a real module (URCs are held while a command executes);
    #: glued to a reply, the firmwares parse the reply and drop the URC
    urc_gap_ms: float = 6.0
    #: delay of the +QHTTPGET/+QHTTPPOST result after OK (a network round trip)
    http_ms: float = 300.0
    #: vary the network round trips (HTTP results, answers of the modelled meter) at
    #: random with this seed; None: always the same
    latency_seed: Optional[int] = None
    #: "ready" banner after power-on / AT+QRST
    boot_banner: str = "ready"
    #: from there to the banner; until then the module takes no command (as with its own firmware)
    boot_ms: int = 620
    #: answer AT+QSSLCERT? with "<kind>",<exists>,<checksum>; None: by module
    #: version (the CT00x firmwares expect no checksum from module builds
    #: 202406141323 and 202409090159 and one from later builds)
    cert_checksum: Optional[bool] = None
    #: certificates the module claims to hold from the factory (kind ->
    #: checksum shown by AT+QSSLCERT?), for firmwares that only verify them
    preloaded_certs: Dict[str, str] = field(default_factory=dict)
    #: how BLE writes from the phone are delivered: "raw" (Hame transparent
    #: mode, AT+QBLETRANMODE) or "urc" (+QBLEGATTSWRITE style)
    ble_rx_mode: str = "raw"


@dataclass
class MqttSession:
    idx: int
    host: str = ""
    port: int = 0
    open: bool = False
    connected: bool = False
    #: an open or a connect is under way; counts up when the network cuts it off
    opening: bool = False
    epoch: int = 0
    client_id: str = ""
    user: str = ""
    password: str = ""
    subs: List[str] = field(default_factory=list)
    #: QoS each topic filter in ``subs`` was subscribed with
    sub_qos: Dict[str, int] = field(default_factory=dict)
    cfg: Dict[str, List[str]] = field(default_factory=dict)
    conn: object = None
    #: the broker connection being made or in use (net.mqtt_connect)
    client: object = None
    msgid: int = 0
    #: the network is gone, and the module has not noticed what that means for this connection
    lost: bool = False
    #: when the broker was heard last, s
    heard: float = 0.0


@dataclass
class Socket:
    sid: int
    kind: str
    host: str
    port: int
    local_port: int
    mode: int
    conn: object = None
    rxbuf: bytearray = field(default_factory=bytearray)
    #: a UDP service socket in buffer access mode keeps whole datagrams with their sender
    datagrams: list = field(default_factory=list)
    rx_total: int = 0
    tx_total: int = 0
    #: closed by the MCU: what it received is not reported any more
    dropped: bool = False


class Rejected(ValueError):
    """The module answers this command with ERROR."""


def need(ok: object, why: str) -> None:
    if not ok:
        raise Rejected(why)


def number(text: str, low: int, high: int, what: str) -> int:
    """An argument that the module takes from ``low`` to ``high`` only."""
    try:
        n = int(text)
    except ValueError:
        n = low - 1
    need(low <= n <= high, f"{what} {text!r} is not {low} to {high}")
    return n


#: What the module rejects was measured with its own firmware (FC41D 202409090159, 202501211626, 202506241541,
#: 202512040635 and 202512040647, the same in all but where noted) on the emulated BK7231N, not on a device.
#: MQTT connections and SSL contexts are 0 to 5, sockets 0 to 11.
MAX_ID, MAX_SOCKET = 5, 11
#: longest payload of AT+QMTPUB and of AT+QISEND (UDP)
MQTT_MAX, SEND_MAX = 1500, 1460
#: command -> the forms the module knows, where it does not know all that the handler does
FORMS = {"QVERSION": "exec", "QGETIP": "set", "QWLMAC": "exec", "QSTAST": "exec", "QGETWIFISTATE": "exec query",
         "QSTAAPINFO": "set", "QSTAAPINFODEF": "set query", "QSTADHCP": "set", "QWSCAN": "exec query", "QNTP": "exec",
         "QTIME": "exec", "QPING": "exec set", "QWLANOTA": "set", "HMIOPEN": "set",
         "QBLEADDR": "query", "QBLENAME": "set query", "QBLESTAT": "exec", "QBLETRANMODE": "set",
         "QBLEINIT": "set query", "QBLEADVPARAM": "set", "QBLEGATTSSRV": "set", "QBLEGATTSCHAR": "set",
         "QBLEGATTSNTFY": "set", "QMTCFG": "set", "QMTOPEN": "set query", "QMTCONN": "set query", "QMTSUB": "set",
         "QMTUNS": "set", "QMTPUB": "set", "QMTDISC": "set", "QMTCLOSE": "set", "QSSLCFG": "set",
         "QSSLCERT": "set query", "QHTTPCFG": "set", "QHTTPPOST": "set", "QICFG": "set", "QIOPEN": "set", "QISEND": "set",
         "QIRD": "set", "QICLOSE": "set", "QURCCFG": "set"}
#: option -> ranges of its values (after the connection or context); the module ignores the case of the name
MQTT_OPTIONS = {"datatype": (), "keepalive": ((1, 3600),), "session": ((0, 1),), "version": ((3, 4),),
                "ssl": ((0, 1), (0, MAX_ID)), "timeout": ((1, 60), (1, 10), (0, 1)), "will": ((0, 1), (0, 2), (0, 1))}
SSL_OPTIONS = {"version": (0, 4), "verify": (0, 2), "ciphersuite": None, "sni": (0, 1)}
SOCKET_OPTIONS = {"accept/mode": (0, 1, 0), "udp/broadcast": (0, 1, 0), "transpktsize": (1, 1460, 1024),
                  "transwaittm": (0, 20, 0)}            # lowest, highest, default
CIPHER_SUITES = {0x0004, 0x0005, 0x002F, 0x0035, 0x003C, 0x003D, 0x009C, 0x009D, 0xC007, 0xC009, 0xC00A, 0xC011,
                 0xC013, 0xC014, 0xC023, 0xC024, 0xC027, 0xC028, 0xC02B, 0xC02C, 0xC02F, 0xC030, 0xFFFF}


class Fc41d(UartDevice):
    """AT command engine of the FC41D."""

    PROMPT_CMDS = ("AT+QBLEGATTSNTFY=", "AT+QISEND=", "AT+QMTPUB=")

    def __init__(self, machine, network: Optional[Network] = None, config: Optional[Fc41dConfig] = None):
        self.m = machine
        self.cfg = config or Fc41dConfig()
        self._extra_ms = 0.0
        self._sent_end_ms = 0.0     # when the bytes handed to the UART have left
        self._latency = random.Random(self.cfg.latency_seed)
        self.net = network or Network()
        self.net.attach(self)
        self.uart = None
        self.buf = bytearray()
        self._skip_lf = False
        self.raw_wait: Optional[Tuple[int, Callable[[bytes], None]]] = None
        #: how much of that was echoed; None: this one is not
        self._raw_echoed: Optional[int] = None
        self.events: "queue.Queue[Callable[[], None]]" = queue.Queue()
        self.listeners: Dict[str, List[Callable]] = {}
        self.transcript: List[Tuple[float, str, bytes]] = []
        self.keep_transcript = True
        self.echo = self.cfg.echo
        #: False while the MCU holds the module's power/enable line low (see
        #: :meth:`power_off`); it then neither answers nor sends anything
        self.powered = True
        #: network and password in the module's flash
        self.stored: Optional[Tuple[str, str]] = \
            (self.cfg.stored or (self.cfg.ssid, self.cfg.password)) if self.cfg.wifi_provisioned else None
        if self.stored and self.cfg.stored is None:
            logging.getLogger("marsemu.setup").info("the Wi-Fi module knows the network %r already, as after the "
                                                    "setup with the app", self.cfg.ssid)
        #: the access point is gone (:meth:`wifi_disconnect`)
        self.ap_down = False
        #: a phone waits for the device to advertise, and what it wants to write then
        self.ble_wanted = False
        self._ble_waiting: List[Tuple[bytes, str]] = []
        self._unknown: set = set()
        self.reset_state()
        machine.slice_hooks.append(self._drain_events)

    # ------------------------------------------------------------------ state
    def later(self, ms: float, fn: Callable[[], None], name: str = "fc41d") -> None:
        """Schedule ``fn`` unless the module is reset (AT+QRST) in between."""
        epoch = self.epoch

        def run():
            if epoch == self.epoch:
                fn()
        self.m.clock.after_ms(ms, run, name)

    def reset_state(self) -> None:
        self.epoch = getattr(self, "epoch", 0) + 1
        self._out_end_ms = self._sent_end_ms    # when the output so far has left; what was queued is discarded
        self._mqtt_recv_next_ms = 0.0
        self._results: List[Tuple[bytes, Optional[Callable[[], bool]]]] = []     # see send_after_reply
        self.wifi_up = False
        self.got_ip = False
        self._ap_lost = False       # the access point went, not the module
        self._busy = False          # it loads an update, and takes no command
        self._starting = False      # it starts, and what the MCU sends is lost
        #: the network a command of the MCU has brought it into
        self._told: Optional[Tuple[str, str]] = None
        self.ble_init = 0
        self.ble_name = self.cfg.ble_name       # (kept without power too)
        self.ble_adv = False
        self.ble_connected = False
        #: the phone has gone, and the module says so (see DISCONNECTED_BUILDS)
        self.ble_left = False
        self.ble_connect_t = 0.0
        self._ble_held: List[Tuple[bytes, str]] = []
        self.ble_services: List[str] = []
        self.ble_chars: List[str] = []
        self.ble_tran_uuid: Optional[str] = None
        self.mqtt: Dict[int, MqttSession] = {}
        self.sockets: Dict[int, Socket] = {}
        self.http_cfg: Dict[str, object] = {"headers": {}, "url": "", "output": 0}
        self.http_resp: Optional[bytes] = None
        self.socket_cfg: Dict[str, int] = {}
        self.ssl_cfg: Dict[Tuple[str, int], str] = {}
        self.certs: Dict[str, bytes] = getattr(self, "certs", {})  # persisted by the module (flash)
        self.urc_cfg: List[str] = []
        self.booted = False
        self.boot_t = self.m.clock.seconds
        self._join = self._link = 0
        #: the network the module is in or tries to join
        self.joining: Optional[Tuple[str, str]] = self.stored

    # ---------------------------------------------------------------- events
    def on(self, event: str, fn: Callable) -> None:
        """Subscribe to module events.

        Events: ``at`` (line), ``at_error`` (line, reason), ``mqtt_publish`` (topic, payload), ``mqtt_subscribe``
        (topic), ``mqtt_message`` (topic, payload; one for the MCU),
        ``mqtt_connect`` (session), ``ble_notify`` (uuid, data),
        ``ble_name`` (name), ``http`` (method, url, body), ``tcp_send`` (sid, data),
        ``ota`` (url), ``wifi_config`` (args)."""
        self.listeners.setdefault(event, []).append(fn)

    def emit(self, event: str, *args) -> None:
        for fn in self.listeners.get(event, []):
            try:
                fn(*args)
            except Exception:  # pragma: no cover - user callbacks
                log.exception("listener for %s failed", event)

    def post(self, fn: Callable[[], None]) -> None:
        """Thread-safe: run ``fn`` on the emulation thread (used by network threads)."""
        self.events.put(fn)
        self.m.wake()

    def _drain_events(self) -> None:
        if self.events.empty():
            return
        while True:
            try:
                fn = self.events.get_nowait()
            except queue.Empty:
                return
            fn()

    # ------------------------------------------------------------- uart side
    def attach(self, uart) -> None:
        self.uart = uart

    def send(self, data: bytes, delay_ms: Optional[float] = None) -> None:
        """Queue bytes from the module to the MCU."""
        if self.uart is None or not self.powered:
            return
        now_ms, length = self.m.clock.seconds * 1000.0, len(data) * self._byte_ms()
        d = max(delay_ms or 0.0, 0.0)
        if delay_ms is None:
            d = self.cfg.reply_ms + self._extra_ms
            if self.cfg.reply_ms:                   # commands are answered one after the other
                d = max(d, self._out_end_ms - now_ms)
            # an unsolicited result waits for it (send_after_reply)
            self._out_end_ms = max(self._out_end_ms, now_ms + d) + length
        if self.keep_transcript:
            self.transcript.append((self.m.clock.seconds, "<", bytes(data)))

        epoch = self.epoch

        def go():
            if epoch == self.epoch:  # a module reset discards queued output
                self._sent_end_ms = max(self._sent_end_ms, self.m.clock.seconds * 1000.0) + length
                self._out_end_ms = max(self._out_end_ms, self._sent_end_ms)
                self.uart.inject(data)
        if d <= 0:
            go()
        else:
            self.m.clock.after_ms(d, go, "fc41d-tx")

    def _byte_ms(self) -> float:
        bc = getattr(self.uart, "byte_cycles", None)
        return bc() * 1000.0 / self.m.clock.hz if bc else 10_000 / 115200

    def send_after_reply(self, data: bytes, delay_ms: float, valid: Optional[Callable[[], bool]] = None) -> None:
        """Send an unsolicited result after ``delay_ms``, but not before the
        output already queued (a command's reply) has left the UART plus
        ``urc_gap_ms``, nor before the results that wait for that already.  It is
        dropped if ``valid`` says no by then."""
        epoch = self.epoch

        def due():
            if epoch == self.epoch:
                self._results.append((data, valid))
                if len(self._results) == 1:
                    go()

        def go():
            while epoch == self.epoch and self._results:
                wait = self._out_end_ms + self.cfg.urc_gap_ms - self.m.clock.seconds * 1000.0
                if wait > 0:
                    self.m.clock.after_ms(wait, go, "fc41d-urc")
                    return
                result, ok = self._results[0]
                if ok is None or ok():
                    self.send(result, 0)
                if epoch == self.epoch:
                    self._results.pop(0)
        self.m.clock.after_ms(max(delay_ms, 0.0), due, "fc41d-urc")

    def round_trip_ms(self, ms: float) -> float:
        """How long a round trip that usually takes ``ms`` takes this time (the spread is a guess)."""
        return ms if self.cfg.latency_seed is None else ms * self._latency.uniform(0.3, 4.0)

    def line(self, text: str, delay_ms: Optional[float] = None, blank: bool = False) -> None:
        """A line of a reply; ``blank``: with an empty line before it, as the module sends results and CONNECT."""
        atlog.debug("<< %s", text)
        self.send((b"\r\n" if blank else b"") + text.encode("latin1") + b"\r\n", delay_ms)

    def ok(self, delay_ms: Optional[float] = None) -> None:
        self.line("OK", delay_ms)

    def error(self, delay_ms: Optional[float] = None) -> None:
        self.line("ERROR", delay_ms)

    def urc(self, text: str, delay_ms: float = 0.0, blank: bool = True,
            valid: Optional[Callable[[], bool]] = None) -> None:
        delay = (delay_ms or self.cfg.reply_ms) + self._extra_ms
        if self.cfg.reply_ms:
            atlog.debug("<< %s", text)
            self.send_after_reply((b"\r\n" if blank else b"") + text.encode("latin1") + b"\r\n", delay, valid)
        else:
            self.line(text, delay, blank)

    def on_tx(self, data: bytes) -> None:
        if not self.powered:
            return
        if self.keep_transcript:
            t = self.m.clock.seconds
            if self.transcript and self.transcript[-1][1] == ">" and t - self.transcript[-1][0] < 0.002 \
                    and not self.transcript[-1][2].endswith(b"\n"):
                self.transcript[-1] = (self.transcript[-1][0], ">", self.transcript[-1][2] + bytes(data))
            else:
                self.transcript.append((t, ">", bytes(data)))
            if len(self.transcript) > 20000:
                del self.transcript[:10000]
        if self._starting:
            return
        if self.echo and self.raw_wait is None:
            self.send(data, 0.1)
        self.buf.extend(data)
        self._parse()

    def _parse(self) -> None:
        while self.buf and not self._busy:
            if self._skip_lf:
                # the LF of the CR LF that ended the previous command line
                self._skip_lf = False
                if self.buf[:1] == b"\n":
                    del self.buf[:1]
                    continue
            if self.raw_wait is not None:
                n, cb = self.raw_wait
                if self._raw_echoed is not None:
                    new = bytes(self.buf[self._raw_echoed:n])
                    self._raw_echoed += len(new)
                    self.send(new, 0.1)
                if len(self.buf) < n:
                    return
                self._raw_echoed = None
                chunk = bytes(self.buf[:n])
                del self.buf[:n]
                self.raw_wait = None
                cb(chunk)
                continue
            # skip stray line terminators / garbage before "AT"
            while self.buf and self.buf[:1] in (b"\r", b"\n", b"\0", b" "):
                del self.buf[:1]
            if not self.buf:
                return
            if self.buf[:2].upper() != b"AT" and len(self.buf) >= 2:
                # not a command: data in transparent mode or noise
                i = self.buf.find(b"AT")
                junk = bytes(self.buf[: i if i >= 0 else len(self.buf)])
                del self.buf[: len(junk)]
                if junk.strip():
                    self.emit("raw", junk)
                    log.debug("ignoring non-AT bytes from MCU: %r", junk[:40])
                continue
            # commands with inline length-prefixed payloads
            head = bytes(self.buf[:24]).upper()
            handled = False
            for pfx in self.PROMPT_CMDS:
                if head.startswith(pfx.encode()):
                    r = self._parse_inline(pfx)
                    if r is None:
                        return  # need more bytes
                    handled = True
                    break
            if handled:
                continue
            end = -1
            for i, b in enumerate(self.buf):
                if b in (13, 10):
                    end = i
                    break
            if end < 0:
                if len(self.buf) > 4096:
                    self.buf.clear()
                return
            line = bytes(self.buf[:end]).decode("latin1")
            self._skip_lf = self.buf[end] == 13
            del self.buf[: end + 1]
            self.command(line)

    def _parse_inline(self, pfx: str) -> Optional[bool]:
        """Parse ``AT+X=a,b,...,<len>,<payload>`` where payload may be binary."""
        buf = bytes(self.buf)
        nfields = {"AT+QBLEGATTSNTFY=": 2, "AT+QISEND=": 2, "AT+QMTPUB=": 6}[pfx]
        pos = len(pfx)
        fields = []
        inq = False
        start = pos
        while len(fields) < nfields:
            if pos >= len(buf):
                return None
            ch = buf[pos]
            if ch == 34:
                inq = not inq
            elif ch in (13, 10) and not inq:
                # no payload: plain command (e.g. AT+QISEND=0,0 query)
                fields.append(buf[start:pos].decode("latin1"))
                line = buf[:pos].decode("latin1")
                del self.buf[: pos + 1]
                self.command(line)
                return True
            elif ch == 44 and not inq:
                fields.append(buf[start:pos].decode("latin1"))
                start = pos + 1
            pos += 1
        try:
            n = int(fields[-1])
        except ValueError:
            # unexpected syntax: fall back to line mode
            end = buf.find(b"\r")
            if end < 0:
                return None
            del self.buf[: end + 1]
            self.command(buf[:end].decode("latin1"))
            return True
        quoted = pos < len(buf) and buf[pos] == 34
        if pos >= len(buf):
            return None
        if pfx == "AT+QBLEGATTSNTFY=" and not quoted:
            # payload is 2*<n> hex digits; the module rejects <n> bytes as they are
            if len(buf) < pos + min(2 * n, n + 1):
                return None
            hexpart = buf[pos:pos + 2 * n]
            if len(hexpart) == 2 * n and all(c in b"0123456789abcdefABCDEF" for c in hexpart) and \
                    (len(buf) == pos + 2 * n or buf[pos + 2 * n] in (13, 10)):
                if len(buf) == pos + 2 * n:
                    return None
                rest = pos + 2 * n
                while rest < len(buf) and buf[rest] in (13, 10):
                    rest += 1
                del self.buf[:rest]
                header = fields                         # it takes no quotes here
                self.emit("at", pfx + ",".join(fields) + f",<{n} bytes hex>")
                with self._rejecting(pfx + ",".join(fields)):
                    self.inline_QBLEGATTSNTFY(header, bytes.fromhex(hexpart.decode()))
                return True
        if quoted:
            # payload is quoted: take <n> bytes after the quote; a mismatch is rejected below
            if len(buf) < pos + 1 + n + 1:
                return None
            payload = buf[pos + 1: pos + 1 + n]
            rest = pos + 1 + n
            if buf[rest:rest + 1] != b'"':
                eol = buf.find(b"\r", pos + 1)
                if eol < 0:
                    return None
                q = buf.find(b'"', pos + 1, eol)
                if q < 0:
                    q = eol - 1
                payload = buf[pos + 1:q]
                rest = q
            rest += 1
        else:
            if len(buf) < pos + n:
                return None
            payload = buf[pos:pos + n]
            rest = pos + n
        # trailing arguments after the payload (e.g. ,"ip",port for UDP)
        eol = rest
        while eol < len(buf) and buf[eol] not in (13, 10):
            eol += 1
        if eol >= len(buf):
            return None
        extra = buf[rest:eol].decode("latin1").lstrip(",")
        rest = eol
        while rest < len(buf) and buf[rest] in (13, 10):
            rest += 1
        del self.buf[:rest]
        header = [unq(f) for f in fields] + ([unq(a) for a in split_args(extra)] if extra else [])
        atlog.debug(">> %s<%d bytes>", pfx + ",".join(fields), len(payload))
        self.emit("at", pfx + ",".join(fields) + f",<{len(payload)} bytes>")
        with self._rejecting(pfx + ",".join(fields)), self._answering(pfx[3:-1]):
            need(pfx != "AT+QBLEGATTSNTFY=", "not two hex digits for each byte")
            need(len(payload) == n, f"{len(payload)} bytes instead of {n}")
            getattr(self, "inline_" + pfx[3:-1])(header, payload)
        return True

    # ------------------------------------------------------------- commands
    def command(self, line: str) -> None:
        line = line.strip()
        if not line:
            return
        atlog.debug(">> %s", line)
        self.emit("at", line)
        up = line.upper()
        if up == "AT":
            self.ok()
            return
        m = re.match(r"AT\+([A-Z0-9_]+)(=\?|\?|=(.*))?$", line, re.I | re.S)
        if not m:
            with self._rejecting(line):
                raise Rejected("no AT command")
            return
        name = m.group(1).upper()
        if m.group(2) == "=?":
            mode, args = "test", []
        elif m.group(2) == "?":
            mode, args = "query", []
        elif m.group(2):
            mode, args = "set", split_args(m.group(3))
        else:
            mode, args = "exec", []
        fn = getattr(self, "at_" + name, None)
        if fn is None:
            if name not in self._unknown:
                self._unknown.add(name)
                log.warning("AT+%s: the module does not know it, or this model does not (--fc41d-firmware runs the "
                            "module's own firmware) -> ERROR", name)
            with self._rejecting(line):
                raise Rejected("unknown")
            return
        with self._rejecting(line), self._answering(name if mode != "query" or name == "QWSCAN" else ""):
            need(mode in FORMS.get(name, mode), "no such form of the command")
            fn(mode, args)

    @contextmanager
    def _rejecting(self, line: str):
        """Answers ERROR to what the handler refuses."""
        try:
            yield
        except (IndexError, ValueError) as e:
            self.raw_wait = self._raw_echoed = None
            (log.info if isinstance(e, Rejected) else log.warning)("module rejects %s: %s", line[:100], e)
            self.emit("at_error", line, str(e))
            self.error()

    #: ms from the end of a command to its reply, where it is not about ``reply_ms``: measured with the
    #: module's own firmware (FC41D 202512040635) on the emulated BK7231N, not on a device
    SLOW_REPLIES = {"QMTPUB": 36.0, "QBLENAME": 56.0, "QIOPEN": 8.5, "QBLEADVSTART": 8.5, "QMTSUB": 7.5,
                    "QMTCONN": 6.5, "QISEND": 5.5, "QHTTPGET": 5.5, "QMTOPEN": 5.0, "QWSCAN": 1330.0,
                    "QBLEDEINIT": 199.0, "QSTAAPINFODEF": 113.0, "QSTAAPINFO": 13.0, "QSOFTAP": 1450.0,
                    "a certificate in its flash": 97.0}         # stored or deleted

    @contextmanager
    def _answering(self, name: str):
        """What is sent in here answers the command ``name``."""
        if self.cfg.reply_ms:
            self._extra_ms = max(0.0, self.SLOW_REPLIES.get(name, 0.0) - self.cfg.reply_ms)
        try:
            yield
        finally:
            self._extra_ms = 0.0

    # ---- system --------------------------------------------------------
    def power_on(self) -> None:
        """Module powered up (MCU toggled its enable/reset line, or at start)."""
        self.powered = True
        self.buf.clear()
        self.raw_wait = self._raw_echoed = None
        self._restart()
        self._starting = True
        self.later(self.cfg.boot_ms, self._started, "fc41d-start")
        self.booted = True
        if self.stored:                             # it looks for the network before it is ready
            self.later(min(self.cfg.boot_ms, 300) + self.cfg.wifi_connect_ms, lambda: self._try_join(0), "wifi")

    def _started(self) -> None:
        self._starting = False
        if self.cfg.boot_banner:
            self.urc(self.cfg.boot_banner, 0.0)

    #: ms between two reports that the network is not there, as the module's own firmware sends them
    SCAN_MS = 6250.0
    #: ms from the loss of the network until it is found if it is back, and from there to the report that it is not
    FOUND_MS, NOT_FOUND_MS = 700.0, 720.0

    def _try_join(self, join: int) -> None:
        if join != self._join or self.wifi_up or not self.joining:
            return
        ssid, password = self.joining
        if self.ap_down or ssid != self.cfg.ssid:
            if not self.ap_down:
                log.warning("the module looks for the Wi-Fi network %r, but there is only %r (--ssid)", ssid, self.cfg.ssid)
            def looks() -> bool:
                return bool(join == self._join and self.joining and not self.wifi_up)
            self.later(self.NOT_FOUND_MS, lambda: looks() and self.urc("+QSTASTAT:SCAN_NO_AP", blank=False, valid=looks), "wifi")
            self.later(self.SCAN_MS, lambda: self._try_join(join), "wifi")
        elif password != self.cfg.password:         # the module says nothing about that
            log.warning("the module has another password than the Wi-Fi network %r (--wifi-password)", ssid)
        else:
            self._associated()

    def wifi_restore(self) -> None:
        """The access point is back; the module finds it the next time it looks."""
        self.ap_down = False

    def _associated(self) -> None:
        self.wifi_up = True
        self.urc("+QSTASTAT:WLAN_CONNECTED", blank=False)
        self.emit("wifi", "connected")
        # (202409090159 finds out by its keepalive only, and every build if the MCU has left the network)
        if self._ap_lost and self.build >= "202501":
            for s in list(self.mqtt.values()):
                if s.lost:
                    self._mqtt_drop(s, 1)
        self._link += 1
        link = self._link
        self.later(self.cfg.dhcp_ms, lambda: self.wifi_up and link == self._link and self._got_ip(), "dhcp")

    def _got_ip(self) -> None:
        self.got_ip = True
        self.urc("+QSTASTAT:GOT_IP", blank=False)
        self.emit("wifi", "got_ip")

    def wifi_disconnect(self) -> None:
        """Simulate losing the access point, until :meth:`wifi_restore`."""
        self.ap_down = True
        if self.wifi_up:
            self._leave()
            self._ap_lost = True
            join = self._join
            self.later(self.FOUND_MS, lambda: self._try_join(join), "wifi")

    def _leave(self) -> None:
        self.wifi_up = self.got_ip = self._ap_lost = False
        self.urc("+QSTASTAT:WLAN_DISCONNECTED", blank=False)
        for sid in list(self.sockets):
            self.socket_closed(sid)
        for s in list(self.mqtt.values()):
            if s.lost:                      # since an earlier time; its clock goes on
                continue
            s.epoch += 1                    # what is under way ends without success
            if s.connected:
                self.net.mqtt_close(s)
                self._mqtt_lost(s)
            elif s.open:
                self.net.mqtt_close(s)
                self._mqtt_drop(s, 1)
            elif s.opening:
                s.opening = False
                self.urc(f"+QMTOPEN: {s.idx},-1")

    def power_off(self) -> None:
        """The MCU cut the module's power (or held its enable line low): its
        connections drop, and it stays silent until :meth:`power_on`."""
        if not self.powered:
            return
        log.info("module powered off by the MCU")
        for s in self.mqtt.values():
            self.net.mqtt_close(s)
        self.powered = False
        self._restart()
        self.emit("wifi", "off")

    def _restart(self) -> None:
        """All of the module's state is lost; a connected phone notices."""
        linked = self.ble_connected
        self.reset_state()
        if linked:
            self.emit("ble_state", "disconnected")

    def power_from_gpio(self, gpio, pin: int) -> None:
        """Let the MCU switch the module's power with a GPIO (``gpio`` a GPIO
        peripheral with ``drive_watchers``): while it drives the pin low the
        module is off, and it boots afresh when the pin goes high again.  A
        released pin counts as high (the module's enable is pulled up), so a
        reset of the MCU alone leaves the module running until the firmware
        drives the pin low itself."""
        state = {"on": gpio.driven(pin) != 0}
        name = f"P{getattr(gpio, 'port', '?')}{pin}"

        def changed(level: Optional[int]) -> None:
            on = level != 0
            if on == state["on"]:
                return
            state["on"] = on
            if on:
                log.info("MCU powers the module up (%s high)", name)
                self.power_on()
            else:
                self.power_off()
        gpio.drive_watchers.append((pin, changed))

    def at_QRST(self, mode, args):
        self.ok()
        self._reboot()

    def at_QVERSION(self, mode, args):
        self.line(f"+QVERSION:{self.cfg.version}")
        self.ok()

    def at_QECHO(self, mode, args):
        self.echo = args and args[0] == "1"
        self.ok()

    def at_QURCCFG(self, mode, args):
        number(args[0], 0, 1, "setting")
        self.urc_cfg = args
        self.ok()

    def at_QWLMAC(self, mode, args):
        self.line(f"+QWLMAC:{self.cfg.wifi_mac}")
        self.ok()

    def at_QGETIP(self, mode, args):
        need(args == ["station"], "no such interface")
        c = self.cfg
        ip, gate, mask, dns = (c.ip, c.gateway, c.netmask, c.dns) if self.got_ip else ["0.0.0.0"] * 4
        self.line(f"+QGETIP:ip:{ip},gate:{gate},mask:{mask},dns:{dns}")
        self.ok()

    @property
    def build(self) -> str:
        """When the module's firmware was built: ``202409090159``; empty, as if before all others, if its
        version does not say."""
        date = self.cfg.version[-12:]
        return date if date.isdecimal() else ""

    def at_QWLANOTA(self, mode, args):
        url = unq(args[0])
        need(url, "no address")
        log.warning("firmware asked the module to OTA-update itself from %s", url)
        self.emit("ota", url)
        need(self.got_ip, "no network")
        self._busy, epoch = True, self.epoch
        self.net.http("GET", url, {}, b"", lambda status, data: self.post(
            lambda: epoch == self.epoch and self._update(status, data)))

    def _update(self, status: Optional[int], data: bytes) -> None:
        """What the module does with a package, as its own firmware does it: from 2025-06 on it takes only signed
        ones (``QLSECFOTA``), and says so; before, it takes whatever it gets and restarts, but its bootloader
        does not install a signed one."""
        from .firmware import UnsupportedModuleFirmware, image_version, load_image
        signed = data.startswith(b"QLSECFOTA")
        signs = self.build >= "202506" if self.cfg.signs is None else self.cfg.signs
        try:
            version = image_version(load_image(data)) if status == 200 and signed == signs else ""
        except UnsupportedModuleFirmware:
            version = ""
        taken = status == 200 and bool(data) and (bool(version) or not signs)

        def done() -> None:
            self._busy = False
            if not taken:
                log.warning("the module does not take the update: %s", f"HTTP {status}" if status != 200 else
                            "the package is not signed" if not signed else "it is no firmware for it")
                self.error()
                self._parse()
                return
            self.ok()
            if version:
                log.info("the module updates itself to %s", version)
                self.cfg.version = self.cfg.updated = version
                self.cfg.signs = signed                     # the version need not say when it was built
            else:
                log.warning("the module restarts without the update: it cannot be installed")
            self._reboot()
        self.later(320 + (len(data) / 71.5 if status == 200 else 0), done, "ota")       # about 70 kB/s

    def _reboot(self) -> None:
        for s in self.mqtt.values():
            self.net.mqtt_close(s)
        self._starting = True
        self.buf.clear()
        self.m.clock.after_ms(20, self.power_on, "fc41d-reset")

    def at_QSETBAUD(self, mode, args):
        if mode == "set":
            m = re.match(r"\d+", args[0])
            need(m and 2400 <= int(m.group()) <= 2_000_000, "no such baud rate")
        elif mode == "query":
            self.send(b"baud=115200 \n")
        self.ok()

    def at_QSETBAND(self, mode, args):
        if mode == "query":
            self.send(b"band=115200 \n")
            self.ok()
        else:
            self.at_QSETBAUD(mode, args)

    def at_QSTASTOP(self, mode, args):
        self._join += 1                                 # one that is under way ends too
        self.joining = self._told = None
        self.ok()
        if self.wifi_up:
            self._leave()

    def at_QSTAAPINFO(self, mode, args, keep=False):
        need(mode == "set", "only with a network")
        need(args[0] and len(args) <= 2, "bad arguments")
        need(len(args) < 2 or 8 <= len(unq(args[1])) <= 64, "a Wi-Fi password has 8 to 64 characters")
        # (the command is Latin-1 text here, one character per byte)
        ssid, password = unq(args[0]), unq(args[1]) if len(args) > 1 else ""
        network = tuple(x.encode("latin1").decode("utf-8", "surrogateescape") for x in (ssid, password))
        if self.wifi_up and network == self._told:      # it is in there already, and stays
            need(keep, "joined already")
            self.ok()
            return
        self.joining = self._told = network
        self.emit("wifi_config", *self.joining)
        log.info("firmware configured Wi-Fi: ssid=%r", self.joining[0])
        self.ok()
        if self.wifi_up:
            self._leave()
        self._join += 1
        join = self._join
        self.later(self.cfg.wifi_connect_ms, lambda: self._try_join(join), "wifi")

    def at_QSTAAPINFODEF(self, mode, args):
        if mode != "set":
            if self.stored:
                ssid, password = (x.encode("utf-8", "surrogateescape").decode("latin1") for x in self.stored)
                hidden = self.build >= "202506"         # (202501211626 shows it)
                self.line(f'+QSTAAPINFODEF: "{ssid}","{"********" if hidden else password}"')
                self.send(b"\r\n")
            self.ok()
            return
        self.at_QSTAAPINFO(mode, args, keep=True)
        self.stored = self.cfg.stored = self.joining    # it keeps this one over a restart

    def at_QSTAST(self, mode, args):
        self.line("+QSTAST:" + ("STATION_UP" if self.wifi_up else "STATION_DOWN"))
        self.ok()

    def at_QGETWIFISTATE(self, mode, args):
        if self.wifi_up:
            # the Hame module firmware answers in key=value form (not the
            # manual's positional one); the device firmwares look for "ssid="
            # and "rssi=", and keep asking every 80 ms when they don't find them
            self.line(f"+QGETWIFISTATE:ssid={self.cfg.ssid},bssid={self.cfg.bssid},rssi={self.cfg.rssi},channel=6,"
                      f"cipher_type={'CCMP' if self.cfg.password else 'OPEN'}")
        else:
            raise Rejected("not connected")
        self.ok()

    def at_QWSCAN(self, mode, args):
        if not self.ap_down:
            self.line(f'+QWSCAN:"{self.cfg.ssid}",{"WPA2_AES_PSK" if self.cfg.password else "OPEN"},'
                      f'{100 + self.cfg.rssi},{self.cfg.bssid},6')
        self.ok()

    def at_QSTADHCP(self, mode, args):
        number(args[0], 0, 1, "setting")
        need(len(args) == 1, "too many arguments")
        self.ok()

    at_QSTADHCPDEF = at_QSTADHCP

    def at_QSOFTAP(self, mode, args):
        self.ok()

    at_QSOFTAPSTOP = at_QSOFTAP

    def at_QPING(self, mode, args):
        if not args:
            return                                      # the module gives no answer at all
        need(len(args[0]) > 2 and args[0][0] == args[0][-1] == '"', "the address is not in quotes")
        self.ok()
        host = unq(args[0])
        if not self.got_ip:
            self.urc("ping: unknown host", 5, blank=False)
            return
        ip = host if re.fullmatch(r"\d+\.\d+\.\d+\.\d+", host) else "198.18.0.1"      # as with its own firmware
        for k in range(4):
            self.later(5 + 980 * k, lambda k=k: self.urc(f"60 bytes from {ip} icmp_seq={k} ttl=64 time=0 ticks",
                                                         blank=False), "ping")

    def at_QNTP(self, mode, args):
        need(self.got_ip, "no network")
        self.ok()
        self.urc(time.strftime('+QNTP: 0,"%Y/%m/%d,%H:%M:%S"', time.gmtime(time.time() + 8 * 3600)), 35)

    def at_QTIME(self, mode, args):
        need(self.got_ip, "no network")
        self.ok()
        self.urc(f"+QTIME:{int(time.time())}", blank=False)

    # ---- BLE -----------------------------------------------------------
    def at_QBLEINIT(self, mode, args):
        if mode == "query":
            self.line(f"+QBLEINIT:{self.ble_init}")
            self.ok()
            return
        need(not self.ble_init, "BLE is initialized already")
        self.ble_init = number(args[0], 1, 3, "role")
        self.ok()

    def at_QBLEDEINIT(self, mode, args):
        need(self.ble_init, "BLE is not initialized")
        self.ble_init, self.ble_services, self.ble_chars = 0, [], []
        self.ble_tran_uuid, self.ble_left = None, False
        advertised, self.ble_adv = self.ble_adv, False
        self.ok()
        if self.ble_connected:
            self.ble_disconnect()
        if advertised:
            self.emit("ble_adv", False)

    def at_QBLEADDR(self, mode, args):
        self.line(f"+QBLEADDR:{self.cfg.ble_mac}")
        self.ok()

    def at_QBLENAME(self, mode, args):
        if mode == "query":
            self.line(f"+QBLENAME:{self.ble_name}")
            self.ok()
            return
        self.ble_name = self.cfg.ble_name = unq(",".join(args))
        log.info("BLE name: %s", self.ble_name)
        self.emit("ble_name", self.ble_name)
        self.ok()

    def at_QBLEGATTSSRV(self, mode, args):
        need(self.ble_init == 2, "BLE is not initialized for this")
        need(unq(args[0]).lower() not in map(str.lower, self.ble_services), "the service exists already")
        self.ble_services.append(unq(args[0]))
        self.ok()

    def at_QBLEGATTSCHAR(self, mode, args):
        need(self.ble_services, "no service")
        # a characteristic that exists already: the 2512 builds reject it, 202409090159 does not
        if unq(args[0]).lower() not in map(str.lower, self.ble_chars):
            self.ble_chars.append(unq(args[0]))
        self.ok()

    def at_QBLEADVPARAM(self, mode, args):
        need(self.ble_init == 2, "BLE is not initialized for this")
        for a in args[:2]:
            number(a, 32, 16384, "advertising interval")
        self.ok()

    def at_QBLEADVDATA(self, mode, args):
        self.ok()

    def at_QBLEADVSTART(self, mode, args):
        need(self.ble_services, "no service")
        need((not self.ble_adv or self.ble_left) and not self.ble_connected, "advertising already, or connected")
        self.ble_adv, self.ble_left = True, False
        self.ok()
        self.emit("ble_adv", True)
        self.later(BLE_CONNECT_MS, lambda: self.ble_wanted and self.ble_connect(), "ble-connect")

    def at_QBLEADVSTOP(self, mode, args):
        need(self.ble_adv and not self.ble_connected, "not advertising")
        self.ble_adv = self.ble_left = False
        self.ok()
        self.emit("ble_adv", False)

    def at_QBLETRANMODE(self, mode, args):
        need(self.ble_adv or self.ble_connected, "not advertising")
        need(unq(args[0]).lower() in map(str.lower, self.ble_chars), "no such characteristic")
        self.ble_tran_uuid = unq(args[0])
        self.ok()

    def at_QBLESTAT(self, mode, args):
        if self.ble_connected:
            st = "CONNECTED"
        elif self.ble_left:
            st = "DISCONNECTED"
        elif self.ble_adv:
            st = "ADVERTISING"
        elif self.ble_init:
            st = "INIT"
        else:
            st = "NOINIT"
        self.line(f"+QBLESTAT:{st}")
        self.ok()

    def at_QBLEDISCONN(self, mode, args):
        need(self.ble_connected, "no phone is connected")
        self.ok()
        self.ble_disconnect()

    def at_QBLECFGMTU(self, mode, args):
        # not once accepted: neither before nor after a connection, nor as a query
        raise Rejected("not available")

    def at_QBLEGATTSNTFY(self, mode, args):
        # without a length the module notifies the text as it is
        need(len(args) == 2 and args[1], "no data")
        self.inline_QBLEGATTSNTFY([args[0]], args[1].encode("latin1"))

    def inline_QBLEGATTSNTFY(self, header, payload: bytes):
        uuid = header[0]
        need(self.ble_connected, "no phone is connected")
        need(uuid.lower() in map(str.lower, self.ble_chars), "no such characteristic")
        self.emit("ble_notify", uuid, payload)
        self.ok()

    # driven by the outside world
    def ble_connect(self) -> None:
        """A phone connects; it waits if the device does not advertise yet."""
        if self.ble_connected:
            return
        if not self.powered:
            log.info("no BLE connection: the module is off")
            return
        if not self.ble_adv:
            log.info("the device does not advertise: the phone waits for it")
            self.ble_wanted = True
            return
        self.ble_wanted = False
        self.ble_connected = True
        self.ble_connect_t = self.m.clock.seconds
        self.urc("+QBLESTAT:CONNECTED", blank=False)
        # what a phone does next, as the module's own firmware passes it on: it agrees on the longest
        # packet, and subscribes to the notifications
        for _ in range(2):
            self.urc("+QBLEMTU:<512>", 30, blank=False, valid=lambda: self.ble_connected)
        if self.cfg.ble_rx_mode != "urc" and self.cfg.reply_ms:
            self.send_after_reply(b"\x01\x00", 200, lambda: self.ble_connected)
        self.emit("ble_state", "connected")
        waiting, self._ble_waiting = self._ble_waiting, []
        for data, uuid in waiting:
            self.ble_write(data, uuid)

    def ble_disconnect(self) -> None:
        self.ble_wanted, self._ble_waiting = False, []
        if not self.ble_connected:
            return
        self.ble_connected = False
        self._ble_held = []
        self.ble_left = self.ble_adv and self.cfg.version.endswith(DISCONNECTED_BUILDS)
        self.urc("+QBLESTAT:DISCONNECTED", blank=False)
        self.emit("ble_state", "disconnected")

    def ble_write(self, data: bytes, uuid: str = "ff01") -> None:
        """The phone writes ``data`` to the GATT characteristic."""
        if not self.ble_connected:
            self.ble_connect()
        if not self.ble_connected:
            if self.ble_wanted:
                self._ble_waiting.append((bytes(data), uuid))
            return
        wait = self.ble_connect_t + BLE_SETTLE_S - self.m.clock.seconds
        if wait > 0 or self._ble_held:
            # too soon after connecting: hold it, and what follows, in order
            if not self._ble_held:
                self.later(max(wait, 0.0) * 1000.0, self._ble_release, "ble-settle")
            self._ble_held.append((bytes(data), uuid))
            return
        self._ble_deliver(data, uuid)

    def _ble_release(self) -> None:
        held, self._ble_held = self._ble_held, []
        if self.ble_connected:
            for data, uuid in held:
                self._ble_deliver(data, uuid)

    def _ble_deliver(self, data: bytes, uuid: str) -> None:
        if uuid.lower() not in map(str.lower, self.ble_chars):
            log.warning("the device has no BLE characteristic %s: the phone cannot write to it", uuid)
            return
        if self.cfg.ble_rx_mode == "urc":
            self.send(f"\r\n+QBLEGATTSWRITE: {uuid},{len(data)},".encode() + data + b"\r\n")
        else:
            self.send(bytes(data))

    # ---- SSL -----------------------------------------------------------
    def cert_checksums(self) -> bool:
        if self.cfg.cert_checksum is not None:
            return self.cfg.cert_checksum
        return not self.cfg.version.endswith(OLD_CERT_FORMAT_BUILDS)

    def at_QSSLCERT(self, mode, args):
        if mode == "query":
            # one block, lines separated by a single CRLF: the CT00x firmwares
            # compare the whole reply with a string
            lines = []
            for kind in ("CA", "User Cert", "User Key"):
                data = self.certs.get(kind)
                claim = self.cfg.preloaded_certs.get(kind)
                if self.cert_checksums():
                    # a 16-bit checksum that firmwares compare with the value of their own certificate
                    ck = claim if data is None and claim else (f"{cert_checksum(data):x}" if data else "0")
                    lines.append(f'+QSSLCERT: "{kind}",{1 if data or claim else 0},{ck}')
                else:
                    lines.append(f'+QSSLCERT: "{kind}",{1 if data or claim else 0}')
            atlog.debug("<< %s", lines)
            self.send(("\r\n".join(lines) + "\r\n").encode("latin1"))
            self.ok()
            return
        kind = unq(args[0])
        need(kind in ("CA", "User Cert", "User Key"), "no such certificate")
        op = int(args[1])
        if op == 0:
            self.certs.pop(kind, None)
            with self._answering("a certificate in its flash"):
                self.ok()
        elif op == 1:
            data = self.certs.get(kind)
            self.line(f'+QSSLCERT: "{kind}",{len(data or b"")}')
            if data:
                self.send(data)
            self.ok()
        elif op == 2:
            n = int(args[2])
            with self._answering("a certificate in its flash"):
                self.line("CONNECT", blank=True)

            def got(data: bytes):
                self.certs[kind] = data
                log.info("firmware uploaded SSL %s (%d bytes)", kind, len(data))
                self.emit("cert", kind, data)
                self.ok()
            self.raw_wait, self._raw_echoed = (n, got), 0       # (the module echoes an upload)
        else:
            self.error()

    def at_QSSLCFG(self, mode, args):
        key = unq(args[0]).lower()
        need(key in SSL_OPTIONS, "no such option")
        number(args[1], 0, MAX_ID, "context")
        if len(args) > 2:
            if key == "ciphersuite":
                need(args[2].startswith("0x") and int(args[2], 16) in CIPHER_SUITES, "no such cipher suite")
            else:
                number(args[2], *SSL_OPTIONS[key], what=key)
            self.ssl_cfg[(key, int(args[1]))] = args[2].upper() if key == "ciphersuite" else str(int(args[2]))
        else:
            default = {"version": "4", "ciphersuite": "0XFFFF"}.get(key, "0")
            self.line(f'+QSSLCFG: "{key}",{int(args[1])},{self.ssl_cfg.get((key, int(args[1])), default)}')
        self.ok()

    # ---- MQTT ----------------------------------------------------------
    def _sess(self, idx) -> MqttSession:
        idx = number(idx, 0, MAX_ID, "connection")
        if idx not in self.mqtt:
            self.mqtt[idx] = MqttSession(idx)
        return self.mqtt[idx]

    def at_QMTCFG(self, mode, args):
        if mode == "set":
            key = unq(args[0]).lower()
            need(key in MQTT_OPTIONS, "no such option")
            s = self._sess(args[1])
            if len(args) > 2:
                for value, (low, high) in zip(args[2:], MQTT_OPTIONS[key]):
                    number(value, low, high, key)
                need(len(args) >= {"ssl": 4, "will": 7}.get(key, 0) or args[2] == "0", "too few arguments")
                s.cfg[key] = args[2:]
            else:
                default = {"keepalive": ["120"], "version": ["4"], "timeout": ["5", "3", "1"]}.get(key, ["0"])
                value = [str(int(x)) if x.isdigit() else x for x in s.cfg.get(key, default)]
                self.line(f'+QMTCFG: "{key}",{s.idx},{",".join(value)}')
        self.ok()

    def at_QMTOPEN(self, mode, args):
        if mode == "query":
            for s in self.mqtt.values():
                if s.open:
                    self.line(f'+QMTOPEN: {s.idx},"{s.host}",{s.port}')
            self.ok()
            return
        s = self._sess(args[0])
        host, port = unq(args[1]), number(args[2], 1, 65535, "port")
        if s.open or s.opening:
            self.line(f"+QMTOPEN: {s.idx}, 2")       # as the module writes it: the connection is in use
            self.ok()
            return
        s.host, s.port = host, port
        self.ok()
        if not self.got_ip:
            self.urc(f"+QMTOPEN: {s.idx},-1", 100)
            return
        log.info("MQTT open #%d %s:%d", s.idx, s.host, s.port)
        s.opening = True
        epoch = s.epoch
        self.net.mqtt_open(s, lambda rc: s.epoch == epoch and self._mqtt_opened(s, rc))

    def _mqtt_opened(self, s: MqttSession, rc: int) -> None:
        s.opening, s.open = False, rc == 0
        self.urc(f"+QMTOPEN: {s.idx},{rc}", 30)

    def at_QMTCONN(self, mode, args):
        if mode == "query":
            for s in self.mqtt.values():
                if s.open:
                    self.line(f"+QMTCONN: {s.idx},{3 if s.connected else 1}")
            self.ok()
            return
        s = self._sess(args[0])
        need(s.open and not s.connected and not s.lost, "connected already" if s.open else "not open")
        s.client_id = unq(args[1])
        s.user = unq(args[2]) if len(args) > 2 else ""
        s.password = unq(args[3]) if len(args) > 3 else ""
        self.ok()
        log.info("MQTT connect #%d client_id=%s user=%s", s.idx, s.client_id, s.user)
        epoch = s.epoch
        self.net.mqtt_connect(s, lambda rc: s.epoch == epoch and self._mqtt_connected(s, rc))

    def _mqtt_connected(self, s: MqttSession, rc: int) -> None:
        s.connected, s.heard = rc == 0, self.m.clock.seconds
        if rc == 0:
            self.urc(f"+QMTCONN: {s.idx},0,0", 20)
            self.emit("mqtt_connect", s)
        elif rc < 0:
            self.urc(f"+QMTCONN: {s.idx},2", 20)
        else:
            self.urc(f"+QMTCONN: {s.idx},0,{rc}", 20)
        if rc:                              # the connection is closed, and can be opened again
            s.open = False
            self.net.mqtt_close(s)
            self.urc(f"+QMTSTAT: {s.idx},{1 if rc < 0 else 4}", 25)

    def at_QMTSUB(self, mode, args):
        s = self._sess(args[0])
        need(s.connected, "not connected")
        msgid = number(args[1], 1, 65535, "message id")
        topics = [unq(args[i]) for i in range(2, len(args), 2)]
        qos = [number(args[i], 0, 2, "QoS") for i in range(3, len(args), 2)]
        need(topics and len(topics) == len(qos), "topics and QoS don't match")
        self.ok()
        if s.lost:
            return
        s.heard = self.m.clock.seconds
        for t in topics:
            if t not in s.subs:
                s.subs.append(t)
            s.sub_qos[t] = qos[0] if qos else 0
            log.info("MQTT subscribe #%d %s", s.idx, t)
            self.emit("mqtt_subscribe", t)
            self.net.mqtt_subscribe(s, t, qos[0] if qos else 0)
        self.urc(f"+QMTSUB: {s.idx},{msgid},0,{qos[0] if qos else 0}", 20)

    def at_QMTUNS(self, mode, args):
        s = self._sess(args[0])
        need(s.connected, "not connected")
        msgid = number(args[1], 1, 65535, "message id")
        if s.lost:
            self.ok()
            return
        for a in args[2:]:
            t = unq(a)
            if t in s.subs:
                s.subs.remove(t)
            s.sub_qos.pop(t, None)
            self.net.mqtt_unsubscribe(s, t)
        self.ok()
        self.urc(f"+QMTUNS: {s.idx},{msgid},0", 20)

    def at_QMTPUB(self, mode, args):
        raise Rejected("no payload")        # the module has no prompt for it

    def inline_QMTPUB(self, header, payload: bytes):
        s = self._sess(header[0])
        need(s.connected, "not connected")
        qos, retain = number(header[2], 0, 2, "QoS"), number(header[3], 0, 1, "retain")
        msgid = number(header[1], *((1, 65535) if qos else (0, 0)), what=f"with QoS {qos} the message id")
        need(1 <= len(payload) <= MQTT_MAX, f"{len(payload)} bytes are not 1 to {MQTT_MAX}")
        topic = unq(header[4])
        self.ok()
        if s.lost:
            log.info("MQTT publish #%d %s: lost with the network", s.idx, topic)
            if not qos:                     # nobody acknowledges that, so it went well
                self.urc(f"+QMTPUB: {s.idx},{msgid},0", 10)
            return
        log.info("MQTT publish #%d %s (%d bytes)", s.idx, topic, len(payload))
        self.emit("mqtt_publish", topic, payload)
        if s.connected:
            self.net.mqtt_publish(s, topic, payload, qos, retain)
            self.urc(f"+QMTPUB: {s.idx},{msgid},0", 10)
            if self.net.mqtt_mode == "offline" and any(topic_matches(p, topic) for p in s.subs):
                # an MQTT 3.1.1 broker delivers a message to every matching
                # subscription, the publisher's own included; Venus firmware
                # publishes to its own ctrl topic and treats the echo as
                # proof that the connection works
                self.later(60, lambda: s.connected and self.mqtt_deliver(topic, payload, s.idx))
        else:
            self.urc(f"+QMTPUB: {s.idx},{msgid},2", 10)

    def at_QMTDISC(self, mode, args):
        s = self._sess(args[0])
        need(s.connected, "not connected")
        self.ok()
        self._mqtt_end(s, "QMTDISC")

    def at_QMTCLOSE(self, mode, args):
        s = self._sess(args[0])
        if s.opening:                       # no effect: the open goes on
            self.ok()
            return
        need(s.open, "not open")
        self.ok()
        self._mqtt_end(s, "QMTCLOSE")

    def at_QMTRECV(self, mode, args):
        self.ok()

    def mqtt_deliver(self, topic: str, payload: bytes, idx: Optional[int] = None) -> bool:
        """Deliver a message from the broker to the MCU (+QMTRECV URC), at
        least ``mqtt_recv_gap_ms`` after the previous one."""
        delivered = False
        now_ms = self.m.clock.seconds * 1000.0
        at_ms = max(now_ms, self._mqtt_recv_next_ms)
        for s in self.mqtt.values():
            if idx is not None and s.idx != idx:
                continue
            if not s.connected or s.lost:
                continue
            s.heard = self.m.clock.seconds
            matches = [p for p in s.subs if topic_matches(p, topic)]
            if matches:
                # A QoS-0 message has no packet identifier: the FC41D reports
                # msgid 0, and the CT00x firmwares accept nothing else.
                if max(s.sub_qos.get(p, 0) for p in matches) > 0:
                    s.msgid = s.msgid % 65535 + 1
                    msgid = s.msgid
                else:
                    msgid = 0
                txt = payload.decode("latin1")
                self.send_after_reply(f'\r\n+QMTRECV: {s.idx},{msgid},"{topic}",{len(payload)},"{txt}"\r\n'.encode("latin1"),
                                      at_ms - now_ms + self.cfg.reply_ms)
                at_ms += self.cfg.mqtt_recv_gap_ms
                delivered = True
        if delivered:
            self._mqtt_recv_next_ms = at_ms
            self.emit("mqtt_message", topic, payload)
        else:
            log.info("MQTT message for %s dropped (not subscribed/connected)", topic)
        return delivered

    def _mqtt_lost(self, s: MqttSession) -> None:
        """The network is gone.  The module still calls the connection open and takes what the MCU publishes,
        until the access point is back (builds of 2025) or a ping has got no answer for a keepalive time."""
        if s.lost:
            return
        s.lost = True
        now, keepalive, epoch = self.m.clock.seconds, int((s.cfg.get("keepalive") or ["120"])[0]), s.epoch
        heard = now - (now - s.heard) % keepalive           # the last ping that was answered

        def unanswered() -> None:
            if s.lost and s.epoch == epoch:
                s.connected = False
                self.urc(f"+QMTCONN: {s.idx},1")
                self.later(0.0 if self.got_ip else self.GIVE_UP_MS,
                           lambda: s.lost and s.epoch == epoch and self._mqtt_drop(s, 2), "mqtt")
        self.later((heard + 2 * keepalive - now) * 1000.0, unanswered, "mqtt")

    #: ms the module tries to reach a broker that does not answer, before it gives up
    GIVE_UP_MS = 10_300.0

    def _mqtt_end(self, s: MqttSession, command: str) -> None:
        """The MCU closes the connection."""
        if s.lost and not self.got_ip:      # the module says goodbye, and waits in vain
            s.epoch += 1
            epoch = s.epoch
            self.later(self.GIVE_UP_MS, lambda: s.epoch == epoch and self._mqtt_ended(s, command), "mqtt")
            return
        self.net.mqtt_close(s)
        self._mqtt_ended(s, command)

    def _mqtt_ended(self, s: MqttSession, command: str) -> None:
        s.connected = s.open = s.lost = False
        s.epoch += 1                        # also ends a connect that is under way
        self.urc(f"+{command}: {s.idx},0", 10)

    def _mqtt_drop(self, s: MqttSession, reason: int) -> None:
        s.connected = s.open = s.lost = False
        s.epoch += 1
        self.urc(f"+QMTSTAT: {s.idx},{reason}")

    # ---- HTTP ----------------------------------------------------------
    def at_QHTTPCFG(self, mode, args):
        if mode == "set":
            key = unq(args[0])
            if key == "url":
                if len(args) > 1:
                    self.http_cfg["url"] = unq(",".join(args[1:]))
                elif self.http_cfg["url"]:
                    self.line(f'+QHTTPCFG: "url","{self.http_cfg["url"]}"')
            elif key == "header":
                if len(args) > 2:
                    self.http_cfg["headers"][unq(args[1])] = unq(",".join(args[2:]))
                elif len(args) == 2:
                    self.http_cfg["headers"].pop(unq(args[1]), None)
            elif key == "response/output" and len(args) > 1:
                self.http_cfg["output"] = int(args[1])
            else:
                self.http_cfg[key] = args[1:]
        self.ok()

    def at_QHTTPGET(self, mode, args):
        url = self.http_cfg["url"]
        need(url, "no URL")
        need(self.got_ip, "no network")
        if args:
            number(args[0], 1, 65535, "time")
        self.ok()
        self._http("GET", url, b"")

    def at_QHTTPPOST(self, mode, args):
        n = int(args[0])
        url = self.http_cfg["url"]
        need(url, "no URL")
        self.line("CONNECT", blank=True)

        def got(body: bytes):
            self.ok()
            self._http("POST", url, body)
        self.raw_wait = (n, got)

    def _http(self, method: str, url: str, body: bytes) -> None:
        log.info("HTTP %s %s (%d bytes body)", method, url, len(body))
        self.emit("http", method, url, body)
        if not self.got_ip:
            self.urc(f"+QHTTP{method}: 1", 50)
            return

        def done(status: Optional[int], data: bytes):
            if status is None:
                self.urc(f"+QHTTP{method}: 4", 10)
                return
            self.http_resp = data
            if self.http_cfg.get("output") == 1:
                self.http_resp = None               # it is output already
                wait = self.round_trip_ms(self.cfg.http_ms)
                self.urc(f"+QHTTP{method}: 0,{status},{len(data)}", wait)
                body = f'\r\n+QHTTPURC: "recv",{len(data)}\r\n'.encode() + data + b"\r\n"
                # (not into the reply to a command)
                (self.send_after_reply if self.cfg.reply_ms else self.send)(body, wait)
            else:
                self.urc(f"+QHTTP{method}: 0,{status},{len(data)}", self.round_trip_ms(self.cfg.http_ms))
        self.net.http(method, url, dict(self.http_cfg["headers"]), body, lambda st, d: self.post(lambda: done(st, d)))

    def at_QHTTPREAD(self, mode, args):
        need(self.http_resp, "nothing to read")
        data, self.http_resp = self.http_resp, None
        self.line("CONNECT", blank=True)
        self.send(data)
        self.ok()
        self.urc("+QHTTPREAD: 0", 5)

    # ---- TCP/UDP sockets ----------------------------------------------
    def at_QICFG(self, mode, args):
        key = unq(args[0]).lower()
        need(key in SOCKET_OPTIONS, "no such option")
        low, high, default = SOCKET_OPTIONS[key]
        if len(args) > 1:
            self.socket_cfg[key] = number(args[1], low, high, key)
        else:
            self.line(f'+QICFG: "{key}",{self.socket_cfg.get(key, default)}')
        self.ok()

    def at_QIOPEN(self, mode, args):
        sid = number(args[0], 0, MAX_SOCKET, "connection")
        kind = unq(args[1]).upper()
        need(kind in ("TCP", "UDP", "TCP LISTENER", "UDP SERVICE"), "no such service")
        host = unq(args[2]) if len(args) > 2 else ""
        port = int(args[3]) if len(args) > 3 and args[3] else 0
        lport = int(args[4]) if len(args) > 4 and args[4] else 0
        amode = int(args[5]) if len(args) > 5 and args[5] else 0
        if kind == "TCP" and amode == 2:
            log.warning("AT+QIOPEN: this model has no transparent mode (--fc41d-firmware runs the module's own firmware)")
        need(amode in (0, 1), "no such access mode")
        sock = Socket(sid, kind, host, port, lport, amode)
        if sid in self.sockets:
            self.ok()
            self.urc(f"+QIOPEN: {sid},553", 20)
            return
        self.ok()
        if not self.got_ip:
            self.urc(f"+QIOPEN: {sid},558", 50)
            return
        self.sockets[sid] = sock
        log.info("socket %d open %s %s:%d (local %d, mode %d)", sid, kind, host, port, lport, amode)
        self.emit("tcp_open", sock)

        def opened(err: int) -> None:
            if self.sockets.get(sid) is not sock:       # closed in the meantime
                self.net.socket_close(sock)
                return
            if err:
                del self.sockets[sid]                   # the connection number is free again
            self.urc(f"+QIOPEN: {sid},{err}", 20)
        self.net.socket_open(sock, opened)

    def at_QISTATE(self, mode, args):
        need(len(args) < 2 and (mode != "set" or int(args[0]) in self.sockets), "not open")
        for s in self.sockets.values():
            if mode == "set" and s.sid != int(args[0]):
                continue
            state = 3 if s.kind == "TCP LISTENER" else 2 if s.conn is not None or s.kind != "TCP" else 0
            host = self.cfg.ip if s.kind == "UDP SERVICE" else s.host
            self.line(f'+QISTATE: {s.sid},"{s.kind}","{host}",{s.port},{s.local_port},{state}')
        self.ok()

    def at_QISEND(self, mode, args):
        # AT+QISEND=<id>,0: query
        sid = int(args[0])
        s = self.sockets.get(sid)
        need(s, "not open")
        if len(args) >= 2 and args[1] == "0":
            tx = s.tx_total
            self.line(f"+QISEND: {tx},{tx},0")
            self.ok()
            return
        raise Rejected("no data")           # the module has no prompt for it

    def inline_QISEND(self, header, payload: bytes):
        sid = int(header[0])
        s = self.sockets.get(sid)
        need(s, "not open")
        need(1 <= len(payload) <= SEND_MAX, f"{len(payload)} bytes are not 1 to {SEND_MAX}")
        need(s.kind != "UDP SERVICE" or len(header) > 3, "no destination")
        s.tx_total += len(payload)
        self.emit("tcp_send", sid, payload, header[2:])
        log.info("socket %d send %d bytes%s", sid, len(payload), f" to {header[2]}:{header[3]}" if len(header) > 3 else "")
        self.net.socket_send(s, payload, header[2:] if len(header) > 2 else None)
        self.line(f"+QISEND: {len(payload)}")
        self.ok()

    def at_QIRD(self, mode, args):
        sid = int(args[0])
        n = int(args[1]) if len(args) > 1 else 1500
        s = self.sockets.get(sid)
        if s is None:
            self.error()
            return
        if n == 0:
            self.line(f"+QIRD: {s.rx_total},{s.rx_total - len(s.rxbuf)},{len(s.rxbuf)}")
            self.ok()
            return
        need(s.mode == 0, "what it receives is output already")
        if s.kind == "UDP SERVICE" and s.datagrams:
            # one datagram per read, with the address it came from; what does not fit is lost
            data, addr = s.datagrams.pop(0)
            del s.rxbuf[:len(data)]
            data = data[:n]
            head = f'+QIRD: {len(data)},"{addr[0]}",{addr[1]}' if addr else f"+QIRD: {len(data)}"
            self.send(f"{head}\r\n".encode() + data + b"\r\nOK\r\n")
            return
        data = bytes(s.rxbuf[:n])
        del s.rxbuf[:n]
        self.send(f"+QIRD: {len(data)}\r\n".encode() + data + (b"\r\n" if data else b"") + b"OK\r\n")

    def at_QICLOSE(self, mode, args):
        sid = int(args[0])
        need(sid in self.sockets, "not open")
        sock = self.sockets.pop(sid)
        sock.dropped = True
        self.net.socket_close(sock)
        self.ok()
        self.urc(f'+QIURC: "closed",{sid}')

    def socket_received(self, sid: int, data: bytes, addr: Optional[Tuple[str, int]] = None) -> None:
        s = self.sockets.get(sid)
        if s is None:
            return
        s.rx_total += len(data)
        if addr and addr[0].endswith(".255"):       # (marsemu's meter answers from where the poll was sent to)
            addr = (self.cfg.gateway, addr[1])
        if s.mode == 1:
            hdr = f'+QIURC: "recv",{sid},{len(data)}'
            if s.kind == "UDP SERVICE" and addr:
                hdr += f',"{addr[0]}",{addr[1]}'
            urc = f"\r\n{hdr}\r\n".encode() + data + b"\r\n"
            if self.cfg.reply_ms:
                self.send_after_reply(urc, self.cfg.reply_ms, lambda: not s.dropped)
            else:
                self.send(urc)
        else:
            s.rxbuf.extend(data)
            if s.kind == "UDP SERVICE":
                s.datagrams.append((bytes(data), addr))
            self.urc(f'+QIURC: "recv",{sid}')

    def socket_closed(self, sid: int, sock: Optional[Socket] = None) -> None:
        """The peer closed the connection, or the network is gone (``sock``: only if it is still this one)."""
        s = self.sockets.get(sid)
        if s is not None and (sock is None or sock is s):
            del self.sockets[sid]
            self.net.socket_close(s)
            self.urc(f'+QIURC: "closed",{sid}')

    # ---- Hame extension -------------------------------------------------
    def at_HMIOPEN(self, mode, args):
        need(args == ["1"], "bad arguments")
        self.ok()
        self.urc("+HMIOPEN SUCCESS ", 50)

    # ------------------------------------------------------------- utilities
    def dump_transcript(self, limit: int = 0) -> str:
        out = []
        items = self.transcript[-limit:] if limit else self.transcript
        for t, d, data in items:
            txt = data.decode("latin1")
            if any(ord(c) < 9 or 13 < ord(c) < 32 or ord(c) > 126 for c in txt):
                txt = "hex:" + binascii.hexlify(data).decode()
            out.append(f"{t:9.3f} {d} {txt!r}")
        return "\n".join(out)
