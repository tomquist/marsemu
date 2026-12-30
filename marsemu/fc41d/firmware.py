"""The FC41D as the module's own firmware runs it.

:class:`Fc41dFirmware` takes the place of the behavioural model
(:class:`marsemu.fc41d.module.Fc41d`): an emulated BK7231N executes the
unmodified AT firmware from a ``.rbl`` package, and its UART is wired to the
MCU's.  Firmware for the module by others that speaks the same AT commands, such as
the ESPHome-based marsmod, runs the same way.  What the outside world sees of a module (its MQTT sessions, sockets,
BLE name, certificates, events) is read off the AT conversation and the
emulated radio, so scripts, the CLI and the UI work the same with either.
"""
from __future__ import annotations

import hashlib
import json
import logging
import os
import re
import socket
import threading
from datetime import datetime, timedelta
from typing import Dict, List, Optional, Set, Tuple

from ..bk7231n import rbl
from ..bk7231n.chip import DOWNLOAD_PARTITION, RF_PARTITION, Bk7231n, factory_data
from ..bk7231n.lan import Lan, TcpConnection
from ..bk7231n.services import SERVER_KEY, HttpServer, MqttServer, Stream, ca_certificate, server_certificate
from ..bk7231n.wifi_ap import AccessPoint
from .module import BLE_SETTLE_S, Fc41d, MqttSession, Socket, atlog, cert_checksum, topic_matches, unq

log = logging.getLogger("fc41d")


class UnsupportedModuleFirmware(ValueError):
    pass


def load_image(data: bytes) -> bytes:
    """The BK7231N application in ``data``: an .rbl package, or an image out of one."""
    if data[:4] == b"UF2\n":
        raise UnsupportedModuleFirmware("this is a UF2 file: take the image_bk7231n_app.ota.rbl that the same build made")
    if rbl.is_rbl(data):
        try:
            data = rbl.unpack(data).image
        except rbl.RblError as e:
            raise UnsupportedModuleFirmware(f"cannot read the module firmware: {e}") from None
    # an ARM image starts with its vector table: eight branches or PC loads
    if len(data) < 0x10000 or any(data[i + 3] not in (0xEA, 0xE5) for i in range(0, 0x20, 4)):
        what = " (it is for a Cortex-M chip)" if data[3:4] == b"\x28" else ""
        raise UnsupportedModuleFirmware(f"this is not a firmware for the FC41D's BK7231N{what}")
    return data


def is_libretiny(image: bytes) -> bool:
    """Whether the image is an Arduino or ESPHome build (LibreTiny), not Quectel's firmware."""
    return b"LibreTiny" in image


def image_version(image: bytes) -> str:
    """What the image answers to AT+QVERSION: its name and when it was compiled."""
    if is_libretiny(image):                     # what it wants to be taken for
        name = re.search(rb"FC41D\w+\.bin_\d{12}", image)
        return name.group().decode() if name else ""
    name = re.search(rb"FC41D\w+\.bin", image)
    if not name:
        return ""
    # the compiler's __DATE__ and __TIME__; the module rounds to the minute
    day = re.search(rb"\0([A-Z][a-z]{2} [ \d]\d 20\d\d)\0", image)
    at = re.search(rb"\0(\d\d:\d\d:\d\d)\0", image[name.end():name.end() + 0x400])
    if not day or not at:
        return name.group().decode()
    try:
        built = datetime.strptime(f"{day.group(1).decode()} {at.group(1).decode()}", "%b %d %Y %H:%M:%S")
    except ValueError:                          # no such date
        return name.group().decode()
    return f"{name.group().decode()}_{built + timedelta(seconds=30):%Y%m%d%H%M}"


def with_checksum(data: bytes, want: int) -> bytes:
    """``data`` with a line of padding that gives it the 16-bit checksum ``want``."""
    data += b"\n"
    missing = (want - cert_checksum(data)) & 0xFFFF
    if missing < 0x20:
        missing += 0x10000
    n = -(-missing // 0x7E)
    low, extra = divmod(missing, n)
    return data + bytes([low + 1] * extra + [low] * (n - extra))


class Fc41dFirmware(Fc41d):
    #: how far (virtual ms) the two processors run apart
    STEP_MS = 1.0

    def __init__(self, machine, network, config, image: bytes, state_dir: Optional[str] = None):
        image = load_image(image)
        self.chip: Optional[Bk7231n] = None
        self.brokers: Dict[int, MqttServer] = {}
        super().__init__(machine, network, config)
        self.powered = False
        self.state_dir = state_dir
        self.image, self.image_id = image, hashlib.sha256(image).hexdigest()
        #: what the module's flash was last set up with (see :meth:`_provision`)
        self._setup: List = []
        self._has_network = False
        self.chip = chip = Bk7231n()
        self.ap = AccessPoint(self.cfg.ssid, self.cfg.password, bssid=self.cfg.bssid, rssi=self.cfg.rssi)
        self.ap.attach(chip.wifi)
        self.lan = Lan(self.ap, ip=self.cfg.ip, gateway=self.cfg.gateway, netmask=self.cfg.netmask, dns=self.cfg.dns)
        self.ap.on_state = self._wifi_state
        self.lan.on_lease = self._leased
        self.lan.on_tcp = self._tcp
        self.lan.on_udp = self._udp
        #: UDP peers on this computer, which the module sees behind its gateway
        self._nat: Dict[int, Tuple[str, int]] = {}
        self._forwards: List[socket.socket] = []
        self._clients: Set[socket.socket] = set()
        self._clients_lock = threading.Lock()
        chip.uart1.on_tx = self._chip_tx
        chip.uart2.on_tx = self._chip_log
        chip.m.reset_hooks.append(self._chip_reset)
        self._load()
        chip.load_app(chip.updated or image)
        self._firmware_changed()
        ble = chip.ble.central
        ble.on_notify = lambda uuid, data: self.emit("ble_notify", uuid, bytes(data))
        ble.on_advertising = self._ble_advertising
        ble.on_ready = self._ble_ready
        # what the apps do: the module passes each of these requests on to the MCU
        ble.subscribe = {"ff02"}
        ble.on_disconnect = self._ble_lost
        self._offset = 0
        self._ticking = 0

    def _firmware_changed(self) -> None:
        app = self.chip.updated or self.image
        #: an ESPHome build: it has its own Wi-Fi settings, and checks the servers' certificates
        self.libretiny = is_libretiny(app)
        self.cfg.version = image_version(app) or self.cfg.version

    # ----------------------------------------------------------- the module's flash
    def _path(self, name: str) -> Optional[str]:
        return os.path.join(self.state_dir, name) if self.state_dir else None

    def _load(self) -> None:
        flash = self.chip.m.flash
        path, info = self._path("fc41d-flash.bin"), self._path("fc41d-firmware.json")
        if path and os.path.exists(path) and os.path.exists(info):
            data, app = open(path, "rb").read(), self._path("fc41d-app.bin")
            try:
                st = json.load(open(info))
                setup, package = st["setup"], bytes.fromhex(st["package"])
                if len(data) != len(flash):
                    raise ValueError(f"{path} has {len(data)} bytes")
            except (ValueError, KeyError, TypeError) as e:
                log.warning("the module's saved state is damaged, it starts as a new one: %s", e)
            else:
                flash[:] = data
                self._has_network = bool(setup and setup[0])
                if st.get("image") == self.image_id:
                    # an update the module made stays, until another firmware is given
                    self._setup, self.chip.package = setup, package
                    if st.get("updated") and os.path.exists(app):
                        self.chip.updated = open(app, "rb").read()
                else:
                    # another firmware may store the network differently, and an
                    # update meant for the previous one is not installed over it
                    at, size = DOWNLOAD_PARTITION
                    flash[at:at + size] = b"\xff" * size
        data = factory_data(self.cfg.wifi_mac, self.cfg.ble_mac)
        flash[RF_PARTITION:RF_PARTITION + len(data)] = data

    def save(self) -> None:
        path = self._path("fc41d-flash.bin")
        if path is None:
            return
        os.makedirs(self.state_dir, exist_ok=True)

        def write(name: str, data: bytes) -> None:
            with open(self._path(name + ".new"), "wb") as f:
                f.write(data)
            os.replace(self._path(name + ".new"), self._path(name))
        write("fc41d-flash.bin", self.chip.m.flash.raw)
        if self.chip.updated:
            write("fc41d-app.bin", self.chip.updated)
        write("fc41d-firmware.json", json.dumps(
            {"image": self.image_id, "updated": bool(self.chip.updated), "package": self.chip.package.hex(),
             "setup": self._setup}).encode())

    def _provision(self) -> None:
        """Do to a module fresh from the factory what the device's app and the
        device maker did: store the Wi-Fi network and the certificates, with the
        module's own AT commands, before the MCU is there."""
        if self.libretiny:
            return                              # its settings are part of the build
        c = self.cfg
        want = list(self.stored) if self.stored else None
        claims = sorted(c.preloaded_certs.items())
        if self._setup == [want, [list(x) for x in claims]]:
            return
        chip = self.chip
        if want is None and (self._has_network or self._setup and self._setup[0]):
            log.info("module back to its state from the factory, without a network")
            flash, data = chip.m.flash, factory_data(c.wifi_mac, c.ble_mac)
            flash[:] = b"\xff" * len(flash)
            flash[RF_PARTITION:RF_PARTITION + len(data)] = data
        self._setup, self._has_network = [], False
        failed = []
        out = bytearray()
        forward, chip.uart1.on_tx = chip.uart1.on_tx, out.extend

        def ask(what: str, data: bytes, answer: bytes, seconds: float = 5.0) -> None:
            out.clear()
            if data:
                chip.uart1.inject(data)
            chip.m.run(seconds=seconds, until=lambda: answer in out or b"ERROR" in out)
            if answer not in out:
                failed.append(data)
                log.warning("setting up the module: no %s to %s", answer.decode(), what)
        try:
            chip.power_on()
            ask("power", b"", b"ready")
            chip.m.run(seconds=0.5)
            for kind, claim in claims:
                pem = SERVER_KEY if kind == "User Key" else server_certificate("marsemu module")
                data = with_checksum(pem.encode(), int(claim, 16))
                ask(kind, b'AT+QSSLCERT="%s",0\r\n' % kind.encode(), b"OK")
                ask(kind, b'AT+QSSLCERT="%s",2,%d\r\n' % (kind.encode(), len(data)), b"CONNECT")
                ask(kind, data, b"OK")
            if want:                            # last: the module starts to look for it at once
                line = f"AT+QSTAAPINFODEF={want[0]}" + (f",{want[1]}" if want[1] else "")
                ask("the Wi-Fi network", line.encode("utf-8", "surrogateescape") + b"\r\n", b"OK")
            chip.m.run(seconds=1.0)             # let it finish writing
        finally:
            chip.uart1.on_tx = forward
        if not failed:                          # (else it is tried again at the next start)
            self._setup = [want, [list(x) for x in claims]]
            log.info("module set up for the network %r", want[0] if want else None)

    # ------------------------------------------------------------- co-simulation
    def reset_state(self) -> None:
        super().reset_state()
        self.ble_settled = False
        #: network the MCU is setting, and whether to keep it: valid once the module says OK
        self._new_network: Optional[Tuple[str, str, bool]] = None
        #: certificate whose text the module is repeating: not for the log
        self._secret: Optional[str] = None
        self._line = bytearray()
        self._chunk = bytearray()
        self._chunk_t = 0
        self._upload: Optional[Tuple[str, int]] = None
        #: what the module gets of the CA certificate the MCU is sending
        self._other_ca = b""
        self._tcp_of: Dict[int, TcpConnection] = {}

    def power_on(self) -> None:
        if self.powered:
            return
        self._provision()
        self.powered = True
        chip = self.chip
        self._offset = 0
        chip.power_on()
        self._offset = chip.m.clock.cycles - self.m.clock.cycles * chip.m.clock.hz // self.m.clock.hz
        self._ticking += 1
        self._tick(self._ticking)

    def power_off(self) -> None:
        if not self.powered:
            return
        log.info("module powered off by the MCU")
        self.powered = False
        self._ticking += 1
        self._chip_reset()
        self.emit("wifi", "off")

    def _tick(self, run: int) -> None:
        if run != self._ticking:
            return
        self.m.clock.after_ms(self.STEP_MS, lambda: self._tick(run), "fc41d-cpu")
        chip = self.chip.m
        behind = self._chip_time() - chip.clock.cycles
        if behind > 0:
            chip.run(cycles=behind)
            if chip.fault:
                log.error("the module's firmware crashed (%s); its watchdog resets it", chip.fault)
                chip.fault, chip.last_reset = None, "watchdog"
                chip.reset()
        self._deliver()

    def _chip_time(self) -> int:
        """Now, on the module's clock."""
        return self.m.clock.cycles * self.chip.m.clock.hz // self.m.clock.hz + self._offset

    def _chip_reset(self) -> None:
        """The module restarts: its connections are gone."""
        log.debug("module reset (%s)", self.chip.m.last_reset)
        if self.chip.updated:
            self._firmware_changed()
        self.chip.ble.central.link_lost()
        for b in list(self.brokers.values()):
            b._closed()
        for s in self.sockets.values():
            self.net.socket_close(s)
        self.sockets.clear()
        self.lan.reset()
        self.ap.lost()
        self.brokers.clear()
        self.buf.clear()
        self.raw_wait = None
        self.reset_state()

    # ------------------------------------------------------------------- UART
    def on_tx(self, data: bytes) -> None:
        """The MCU sends."""
        if not self.powered:
            return
        data = sent = bytes(data)
        if self._other_ca:
            n = len(data)
            sent, self._other_ca = self._other_ca[:n] + data[len(self._other_ca):], self._other_ca[n:]
        self.chip.m.clock.at(self._chip_time(), lambda: self.chip.uart1.inject(sent), "uart1-in")
        super().on_tx(data)

    def _chip_tx(self, data: bytes) -> None:
        """The module sends a byte."""
        if not self._chunk:
            self._chunk_t = self.chip.m.clock.cycles
        self._chunk += data
        self._line += data
        if data == b"\n":
            self._line_done()
        elif len(self._line) > 4096:
            self._line.clear()

    def _deliver(self) -> None:
        """Hand what the module sent in the last step to the MCU, each byte with
        the same delay, so the gaps between bytes stay what they were."""
        if self._chunk:
            data, self._chunk = bytes(self._chunk), bytearray()
            at = (self._chunk_t - self._offset) * self.m.clock.hz // self.chip.m.clock.hz
            if self.uart is not None:
                self.m.clock.at(at + self.m.clock.ms_to_cycles(self.STEP_MS), lambda: self.uart.inject(data),
                                "fc41d-tx")
            if self.keep_transcript:
                last = self.transcript[-1] if self.transcript else None
                t = self._chunk_t_s = at / self.m.clock.hz
                if last and last[1] == "<" and t - last[0] < 1.0 and not last[2].endswith(b"\n"):
                    self.transcript[-1] = (last[0], "<", last[2] + data)
                else:
                    self.transcript.append((t, "<", data))

    def _chip_log(self, data: bytes) -> None:
        self._log_line = getattr(self, "_log_line", bytearray()) + data
        if data == b"\n":
            text = self._log_line.decode("latin1").strip()
            self._log_line = bytearray()
            if text:
                log.debug("module: %s", text)
                self.emit("module_log", text)

    # the model's answers are not sent: the firmware gives its own
    def send(self, data: bytes, delay_ms=None) -> None:
        pass

    def line(self, text: str, delay_ms=None, blank=False) -> None:
        """Called with every line the module sends."""

    # --------------------------------------------------- following the conversation
    def command(self, line: str) -> None:
        network = re.match(r"\s*AT\+QSTAAPINFO(DEF)?=(?!\?)([^,\r\n]*),?([^\r\n]*)", line, re.I)
        line = line.strip()
        if not line:
            return
        atlog.debug(">> %s", line)
        self.emit("at", line)
        if network and not self.libretiny:
            # taken literally, as the module does: blanks, quotes, any encoding
            ssid, password = (x.encode("latin1").decode("utf-8", "surrogateescape") for x in network.group(2, 3))
            self._new_network = ssid, password, bool(network.group(1))
            return
        m = re.match(r"AT\+([A-Z0-9_]+)=(?!\?)(.*)$", line, re.I | re.S)
        fn = getattr(self, "see_" + m.group(1).upper(), None) if m else None
        if fn is not None:
            from .module import split_args
            try:
                fn(split_args(m.group(2)))
            except (IndexError, ValueError):
                pass                            # the module answers that itself

    def _nothing(self, header, payload: bytes) -> None:
        pass

    inline_QBLEGATTSNTFY = inline_QISEND = inline_QMTPUB = inline_QSSLSEND = _nothing

    def _network_set(self, ok: bool) -> None:
        (ssid, password, keep), self._new_network = self._new_network, None
        if not ok:
            return
        self.joining = ssid, password
        if self.joining != (self.cfg.ssid, self.cfg.password):
            log.warning("the module is to join the Wi-Fi network %r, but there is only %r%s (--ssid, --wifi-password)",
                        ssid, self.cfg.ssid, " with another password" if ssid == self.cfg.ssid else "")
        if keep:
            self.stored = self.cfg.stored = self.joining
            self._setup = [[ssid, password]] + (self._setup[1:] or [[]])
        log.info("firmware configured Wi-Fi: ssid=%r", ssid)
        self.emit("wifi_config", ssid, password)

    def see_QBLENAME(self, a):
        self.ble_name = unq(",".join(a))
        log.info("BLE name: %s", self.ble_name)
        self.emit("ble_name", self.ble_name)

    def see_QBLEINIT(self, a):
        self.ble_init = int(a[0])

    def see_QBLEGATTSSRV(self, a):
        self.ble_services.append(unq(a[0]))

    def see_QBLEGATTSCHAR(self, a):
        self.ble_chars.append(unq(a[0]))

    def see_QBLETRANMODE(self, a):
        self.ble_tran_uuid = unq(a[0])

    def see_QSSLCERT(self, a):
        kind, op = unq(a[0]), int(a[1])
        if op == 0:
            self.certs.pop(kind, None)
        elif op == 1:
            self._secret = kind                 # reads it back
        elif op == 2:
            self._upload = (kind, int(a[2]))

    def see_QMTCFG(self, a):
        if len(a) >= 2:
            self._sess(a[1]).cfg[unq(a[0])] = a[2:]

    def see_QMTOPEN(self, a):
        s = self._sess(a[0])
        s.host, s.port = unq(a[1]), int(a[2])

    def see_QHTTPCFG(self, a):
        if unq(a[0]) == "url" and len(a) > 1:
            self.http_cfg["url"] = unq(",".join(a[1:]))

    def see_QWLANOTA(self, a):
        url = unq(a[0])
        log.warning("firmware asked the module to OTA-update itself from %s", url)
        self.emit("ota", url)

    def see_QIOPEN(self, a):
        num = [int(x) if x.isdigit() else 0 for x in a[3:6]] + [0, 0, 0]
        s = Socket(int(a[0]), unq(a[1]).upper(), unq(a[2]) if len(a) > 2 else "", *num[:3])
        old = self.sockets.get(s.sid)
        if old is not None and (s.sid in self._tcp_of or old.kind != "TCP" and old.conn is not None):
            return                              # still open: the module refuses, and keeps the old one
        self.sockets[s.sid] = s
        self.emit("tcp_open", s)

    def see_QICLOSE(self, a):
        s = self.sockets.pop(int(a[0]), None)
        if s:
            self.net.socket_close(s)
            self._tcp_of.pop(s.sid, None)

    def _line_done(self) -> None:
        text = self._line.decode("latin1").strip()
        self._line.clear()
        if not text:
            return
        if self._secret is not None:
            if text not in ("OK", "ERROR"):
                return
            self._secret = None
        if self._new_network and text in ("OK", "ERROR"):
            self._network_set(text == "OK")
        atlog.debug("<< %s", text)
        self.line(text)
        self.emit("at_rx", text)
        if text == "ready":
            self.booted = True
        elif self._upload and text in ("CONNECT", "ERROR"):
            (kind, n), self._upload = self._upload, None
            if text == "CONNECT":
                if not self.libretiny:
                    self._secret = kind         # the module repeats what it gets
                elif kind == "CA":
                    self._replace_ca(n)
                self.raw_wait = (n, lambda data: self._uploaded(kind, data))
        elif text in ("OK", "ERROR"):
            if self.raw_wait is not None:       # the module no longer waits for the rest
                self.raw_wait = None
                self.buf.clear()
            self._other_ca = b""
        elif text.startswith("+QVERSION:"):
            self.cfg.version = text[10:].strip()
        elif m := re.match(r"\+QIOPEN: ?(\d+),0$", text):
            s = self.sockets.get(int(m.group(1)))
            if s and s.kind in ("UDP SERVICE", "TCP LISTENER"):
                self.net.socket_open(s, lambda err: None)

    def _replace_ca(self, n: int) -> None:
        """ESPHome's TLS accepts only servers that the uploaded CA vouches for, and the
        emulated ones have no certificate from the vendor's: give it theirs."""
        ca = ca_certificate().encode()
        if len(ca) > n:
            log.warning("the module gets the MCU's own CA certificate: it will refuse the emulated servers")
            return
        log.info("the module gets marsemu's CA certificate instead of the MCU's")
        self._other_ca = ca + b"\n" * (n - len(ca))

    def _uploaded(self, kind: str, data: bytes) -> None:
        self.certs[kind] = data
        log.info("firmware uploaded SSL %s (%d bytes)", kind, len(data))
        self.emit("cert", kind, data)

    # ------------------------------------------------------------------- Wi-Fi
    def _wifi_state(self, state: str) -> None:
        up = state == "ready"
        if up and not self.wifi_up:
            self.wifi_up = True
            self.emit("wifi", "connected")
        elif not up and self.wifi_up:
            self.wifi_up = self.got_ip = False

    def _leased(self) -> None:
        self.got_ip = True
        self.emit("wifi", "got_ip")

    def wifi_disconnect(self) -> None:
        self.ap.disconnect()
        self.ap.enabled = False
        self.lan.reset()

    def wifi_restore(self) -> None:
        """The access point is back; the module finds it again by itself."""
        self.ap.enabled = True

    # -------------------------------------------------------------- connections
    def forward(self, port: int, local_port: int = 0, host: str = "127.0.0.1") -> int:
        """Make a TCP port of the module (6053: ESPHome's API) reachable on this
        computer; returns the port there."""
        server = socket.create_server((host, local_port), family=socket.AF_INET6 if ":" in host else socket.AF_INET)
        self._forwards.append(server)

        def run() -> None:
            while True:
                try:
                    client, _ = server.accept()
                except OSError:
                    return
                with self._clients_lock:
                    if server not in self._forwards:        # closed meanwhile
                        client.close()
                        return
                    self._clients.add(client)
                self.post(lambda c=client: self._outside_client(c, port))
        threading.Thread(target=run, daemon=True).start()
        log.info("the module's port %d is on %s:%d", port, host, server.getsockname()[1])
        return server.getsockname()[1]

    def close_forwards(self) -> None:
        with self._clients_lock:
            servers, self._forwards = self._forwards, []
            clients = list(self._clients)
        for server in servers:
            try:
                server.shutdown(socket.SHUT_RDWR)       # wakes the thread that waits in accept()
            except OSError:                             # not on every system
                pass
            server.close()
        for client in clients:
            self._close_client(client)

    def _close_client(self, client: socket.socket) -> None:
        self._clients.discard(client)
        try:
            client.shutdown(socket.SHUT_RDWR)           # wakes the thread that waits in recv()
        except OSError:
            pass
        client.close()

    def _outside_client(self, client: socket.socket, port: int) -> None:
        if not self.powered or not self.got_ip:
            self._close_client(client)
            return
        client.settimeout(2)            # the emulation waits for a client that does not read
        conn = self.lan.connect(port)

        def closed() -> None:
            self._close_client(client)

        def data(chunk: bytes) -> None:
            try:
                client.sendall(chunk)
            except OSError:                     # gone, or it does not read
                closed()
                conn.close()

        def run() -> None:
            while True:
                try:
                    chunk = client.recv(4096)
                except TimeoutError:
                    continue
                except OSError:
                    chunk = b""
                if not chunk:
                    self.post(conn.close)
                    return
                self.post(lambda c=chunk: conn.send(c))
        conn.on_data, conn.on_close = data, closed
        threading.Thread(target=run, daemon=True).start()

    def _tcp(self, conn: TcpConnection) -> None:
        host, port = conn.host, conn.local[1]
        for s in self.mqtt.values():
            if s.host.lower() == host and s.port == port and s.idx not in self.brokers:
                self._mqtt_incoming(s, conn)
                return
        for k in self.sockets.values():
            if k.kind == "TCP" and k.host.lower() == host and k.port == port and k.sid not in self._tcp_of:
                self._socket_incoming(k, conn)
                return
        stream = Stream(conn)

        def first(data: bytes) -> None:
            if data[:1] == b"\x10":
                s = MqttSession(100 + port, host, port)
                self.mqtt[s.idx] = s
                self.brokers[s.idx] = MqttServer(self, s, stream)
            else:
                HttpServer(self, stream)
            stream.on_data(data)
        stream.on_data = first
        conn.accept()

    def _mqtt_incoming(self, s: MqttSession, conn: TcpConnection) -> None:
        self.brokers[s.idx] = server = MqttServer(self, s, Stream(conn))
        log.info("MQTT open #%d %s:%d", s.idx, s.host, s.port)

        def opened(rc: int) -> None:
            if not server.current:
                return
            s.open = rc == 0
            if s.open:
                conn.accept()
            else:
                del self.brokers[s.idx]
                conn.refuse()
        self.net.mqtt_open(s, opened)

    def mqtt_published(self, s: MqttSession, topic: str, payload: bytes, qos: int, retain: int) -> None:
        log.info("MQTT publish #%d %s (%d bytes)", s.idx, topic, len(payload))
        self.emit("mqtt_publish", topic, payload)
        self.net.mqtt_publish(s, topic, payload, qos, retain)
        if self.net.mqtt_mode == "offline" and any(topic_matches(p, topic) for p in s.subs):
            self.later(60, lambda: s.connected and self.mqtt_deliver(topic, payload, s.idx))

    def mqtt_deliver(self, topic: str, payload: bytes, idx: Optional[int] = None) -> bool:
        delivered = False
        now = self.m.clock.seconds * 1000.0
        at = max(now, self._mqtt_recv_next_ms)
        for s in self.mqtt.values():
            server = self.brokers.get(s.idx)
            if idx is not None and s.idx != idx or not s.connected or server is None:
                continue
            matches = [p for p in s.subs if topic_matches(p, topic)]
            if matches:
                qos = max(s.sub_qos.get(p, 0) for p in matches)
                self.later(max(at - now, 0.0) + 0.1,
                           lambda server=server, qos=qos: server.current and server.publish(topic, bytes(payload), qos),
                           "mqtt")
                at += self.cfg.mqtt_recv_gap_ms
                delivered = True
        if delivered:
            self._mqtt_recv_next_ms = at
            self.emit("mqtt_message", topic, payload)
        else:
            log.info("MQTT message for %s dropped (not subscribed/connected)", topic)
        return delivered

    def _mqtt_drop(self, s: MqttSession, reason: int) -> None:
        s.connected = s.open = False
        server = self.brokers.get(s.idx)
        if server is not None:
            server.stream.close()

    def _socket_incoming(self, s: Socket, conn: TcpConnection) -> None:
        self._tcp_of[s.sid] = conn

        def opened(err: int) -> None:
            if self._tcp_of.get(s.sid) is not conn:
                return
            if err:
                del self._tcp_of[s.sid]
                conn.refuse()
            else:
                conn.accept()

        def data(chunk: bytes) -> None:
            s.tx_total += len(chunk)
            self.emit("tcp_send", s.sid, chunk, [])
            self.net.socket_send(s, chunk, None)

        def closed() -> None:
            if self._tcp_of.get(s.sid) is conn:
                del self._tcp_of[s.sid]
                self.net.socket_close(s)
        conn.on_data, conn.on_close = data, closed
        self.net.socket_open(s, opened)

    def _udp(self, port: int, dest: Tuple[str, int], data: bytes) -> None:
        socks = [s for s in self.sockets.values() if s.kind.startswith("UDP")]
        s = next((s for s in socks if s.local_port == port), None) or \
            next((s for s in socks if not s.local_port and s.port == dest[1]), None)
        if s is None:
            if dest[0].startswith("224."):      # mDNS: nobody else is on this network
                return
            log.info("datagram from the module's port %d to %s:%d dropped", port, *dest)
            return
        s.local_port = s.local_port or port
        s.tx_total += len(data)
        if dest[0] == self.cfg.gateway:
            dest = self._nat.get(dest[1], dest)
        extra = [dest[0], str(dest[1])]
        self.emit("tcp_send", s.sid, data, extra)
        self.net.socket_send(s, data, extra)

    def socket_received(self, sid: int, data: bytes, addr: Optional[Tuple[str, int]] = None) -> None:
        s = self.sockets.get(sid)
        if s is None:
            return
        s.rx_total += len(data)
        if not s.kind.startswith("UDP"):
            conn = self._tcp_of.get(sid)
            if conn is not None:
                conn.send(data)
            return
        host, port = (addr or (s.host, s.port))[:2]
        # no datagram comes from the module itself, from a name, or from the broadcast
        # address (marsemu's meter answers from where the poll was sent to)
        if (host.startswith("127.") or host == self.cfg.ip or host.endswith(".255")
                or not re.fullmatch(r"\d+\.\d+\.\d+\.\d+", host)):
            self._nat[port] = (host, port)
            host = self.cfg.gateway
        self.lan.send_udp((host, port), s.local_port, data)

    def socket_closed(self, sid: int, sock: Optional[Socket] = None) -> None:
        conn = self._tcp_of.pop(sid, None)
        if conn is not None:
            conn.close()

    # --------------------------------------------------------------------- BLE
    def _ble_advertising(self, on: bool) -> None:
        if on != self.ble_adv:
            self.ble_adv = on
            self.emit("ble_adv", on)

    def ble_connect(self) -> None:
        self.ble_connected = True
        self.ble_connect_t = self.m.clock.seconds
        self.chip.ble.central.connect()

    def _ble_ready(self) -> None:
        self.ble_connected = True
        self.emit("ble_state", "connected")
        self.ble_settled = False
        self._ble_link = link = object()
        self.later(BLE_SETTLE_S * 1000.0, lambda: self._ble_link is link and self._ble_release(), "ble-settle")

    def _ble_release(self) -> None:
        self.ble_settled = True
        super()._ble_release()

    def ble_disconnect(self) -> None:
        central = self.chip.ble.central
        self.ble_settled, self._ble_link, self._ble_held = False, None, []
        central.disconnect()
        if not central.connected:               # it never was
            self._ble_lost()

    def _ble_lost(self) -> None:
        self.ble_settled, self._ble_link = False, None
        if self.ble_connected:
            # (a client may be waiting for its turn already)
            self.ble_connected = self.chip.ble.central.wanted
            if not self.ble_connected:
                self._ble_held = []
            self.emit("ble_state", "disconnected")

    def ble_write(self, data: bytes, uuid: str = "ff01") -> None:
        if not self.ble_connected:
            self.ble_connect()
        if not self.ble_settled:
            self._ble_held.append((bytes(data), uuid))
        else:
            self._ble_deliver(data, uuid)

    def _ble_deliver(self, data: bytes, uuid: str) -> None:
        try:
            self.chip.ble.central.write(uuid, bytes(data))
        except (KeyError, ValueError) as e:     # nor could a phone
            log.warning("BLE write dropped: %s", e)
