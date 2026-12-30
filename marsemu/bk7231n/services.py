"""The servers behind the emulated network: MQTT, HTTP and plain sockets.

The module's firmware opens real TCP connections and speaks real TLS, MQTT
and HTTP.  Those end here, and what they carry goes through the same
:class:`marsemu.fc41d.net.Network` that serves the behavioural module model,
so offline, broker and cloud operation work alike with both.
"""
from __future__ import annotations

import base64
import hashlib
import logging
import os
import ssl
import struct
import tempfile
from functools import lru_cache
from typing import Callable, Dict, List, Optional, Tuple

log = logging.getLogger("fc41d.net")

#: RSA key of the emulated servers, made for this purpose (no secret: it protects
#: nothing but the emulator's own connections)
SERVER_KEY = """\
-----BEGIN PRIVATE KEY-----
MIIEvgIBADANBgkqhkiG9w0BAQEFAASCBKgwggSkAgEAAoIBAQDLWbe4U1ko5TaV
l1U2uf6L7neaJ8gRnw7eblP7O9eYnjmJSFYlGoNe4xUU+WjdIRn1G0JPgTb27HG9
4pKKFarvOgsVTa06o4ZmwEotoAWjx8w2KdCvi+fqCG0HCxH4LxsmQVBpuiD45A0c
R5Z5KOsO/zYM2NyVAJJOHMx5bgUOlAhqG8mXxmmCxFrsBAOzAExkhhAs2k00PXSu
jQdFjLpbOGkuyOjPlVRIZ7kXQ1zIaCHVcFikqZ80ciqv4VDWXX0RvI9em3Ybrbnj
mvxDBqQvhQz6i3YC/BifqxUG25VmFK14jR/Dr9SstMAC2Ud0DkaWTCSJ4RbFcGQU
8ncu9iE3AgMBAAECggEACykwcTh540m5VjqJHcjVlL6Q5/AZBgaR3Vl22IovShwd
ElDbEYxD+5hBFvadb82aTB6j5BM2fhT6JS7jVhrcV+b6pr+tq1NAVDFnoNtwk82q
gqqG3quyHeE6grFz2ghT2CSrkjH6D08M/Slcs+ewBxGw2MGqUa9HWGwyONP2CRez
0Xd7X+PXckn9RUy+vyLlT0e3skEjviKCN9nsaH1vzcgf1ES29Obt1NmQa6iFhUsu
0x2DahopqJbUhI+lYs+iQYT/YwLF0+CA9rTB3MU5zobLNGN3phtVuw8czOTanOMr
WZDCFg4gU0gcw3ROnq78upeyjQ1Br6VRtReP2xrHCQKBgQDtr88OMIHWaZOMz6Op
mUU/dQaoMq+BqRnDj3ohIX0KzxVmE2hAZW8vjbnu8Zm+MNtA8EGwNyvyrLBDlXEn
is4n5dE40xVDM8kV4hqmq0XajtXdSy/wStkgS5+SrV6fmibL4Zx6yDcxwl6BO8pT
5Oo1bsH2UEwPFTEI/chBdpR2iwKBgQDbBKbGH6ew6NW9AmXmYsbnfMTewzw7Z2Tb
3oMdxEbkn/+Y0lFpUFKAaZZtLsbJYOma6dr+tq8nh8s37M5lC7f3W6gWtF1byFdO
upBzF0jA0fZybgvhRlYU+2C1zik6R+xw3+HLbXib+5mj8Qs+yXUZy8VQHrGEUJgU
iAWhx9oBhQKBgQCYhQYyrsHCGoFKDDuTKv0amTeqWsvwQdh8eub9t4WLmBK9K5rs
J6rPMvyq7XGgb61h4Enmj6Ct2k5JL+4qV5GuXHSDKEAunV5dondDmAf9FUb697JN
WVo2tRAyiPl9JOfcUGufBjcUwQrvlrRgXTZFD0t7iU8lJo4OnPsRtsvRvQKBgQCa
gZCJaiFpewf1m7B5M6uv+GQF5mMiYRFUzodew21jsb+ldpF6IvDgqBw3j+0qeVSz
NVCJqiSsVW62WDdOL1MrjBxrT/ggXJfC8XgfyQhJBpW+KgX1eSIXETMrbnHFLKIP
CtGGKgcQuxCrB8vwEjyq4waiO9TtS9HNghu/Ana35QKBgHPNcxLccX+izaVziJ4W
Og7cyVVRal0eHAvF9nFsJz+W3bC4P2iGwifsmDABueCKNwNRN3svNpuZ0HpG7wyE
/9Hc7Wt+PwOsf/qCbBzGdXv8PtuBaegB6HQ5V0Jl3EUZx5DrzHoQPBTOjn8UH6aJ
5MLCPgZT8aRfjONKlzlvnO+m
-----END PRIVATE KEY-----
"""


def _der(tag: int, *parts: bytes) -> bytes:
    body = b"".join(parts)
    n = len(body)
    size = bytes([n]) if n < 128 else bytes([0x80 | (n.bit_length() + 7) // 8]) + n.to_bytes((n.bit_length() + 7) // 8, "big")
    return bytes([tag]) + size + body


def _der_int(v: int) -> bytes:
    return _der(2, v.to_bytes(v.bit_length() // 8 + 1, "big"))


def _der_children(data: bytes) -> List[bytes]:
    out, i = [], 0
    while i < len(data):
        n, i = data[i + 1], i + 2
        if n & 0x80:
            k = n & 0x7F
            n, i = int.from_bytes(data[i:i + k], "big"), i + k
        out.append(data[i:i + n])
        i += n
    return out


CA_NAME = "marsemu CA"


def _certificate(subject: str, issuer: str, extension: bytes) -> str:
    """A certificate for the servers' key, signed with that same key, as PEM."""
    pkcs8 = base64.b64decode("".join(SERVER_KEY.split("\n")[1:-2]))
    rsa = _der_children(_der_children(_der_children(pkcs8)[0])[2])[0]
    n, e, d = (int.from_bytes(x, "big") for x in _der_children(rsa)[1:4])
    null = b"\5\0"
    sha256_rsa = _der(0x30, _der(6, bytes.fromhex("2a864886f70d01010b")), null)

    def name(text: str) -> bytes:
        return _der(0x30, _der(0x31, _der(0x30, _der(6, b"\x55\x04\x03"), _der(12, text.encode()[:64]))))
    valid = _der(0x30, _der(0x17, b"200101000000Z"), _der(0x17, b"491231235959Z"))
    public = _der(0x30, _der(0x30, _der(6, bytes.fromhex("2a864886f70d010101")), null),
                  _der(3, b"\0", _der(0x30, _der_int(n), _der_int(e))))
    ext = _der(0xA3, _der(0x30, extension))
    serial = int.from_bytes(hashlib.sha256(subject.encode()).digest()[:8], "big") | 1
    body = _der(0x30, _der(0xA0, _der_int(2)), _der_int(serial), sha256_rsa, name(issuer), valid, name(subject),
                public, ext)
    info = _der(0x30, _der(0x30, _der(6, bytes.fromhex("608648016503040201")), null),
                _der(4, hashlib.sha256(body).digest()))
    size = (n.bit_length() + 7) // 8
    padded = b"\0\1" + b"\xff" * (size - 3 - len(info)) + b"\0" + info
    signature = pow(int.from_bytes(padded, "big"), d, n).to_bytes(size, "big")
    text = base64.encodebytes(_der(0x30, body, sha256_rsa, _der(3, b"\0", signature))).decode().replace("\n", "")
    lines = [text[i:i + 64] for i in range(0, len(text), 64)]
    return "\n".join(["-----BEGIN CERTIFICATE-----", *lines, "-----END CERTIFICATE-----", ""])


@lru_cache(maxsize=None)
def server_certificate(host: str) -> str:
    """A certificate for ``host`` from :func:`ca_certificate`, as PEM.  Quectel's firmware
    takes any issuer, but where the device switches SNI on, it checks the name."""
    names = _der(0x30, _der(0x82, host.encode()))
    return _certificate(host, CA_NAME, _der(0x30, _der(6, b"\x55\x1d\x11"), _der(4, names)))


@lru_cache(maxsize=None)
def ca_certificate() -> str:
    """The issuer of the emulated servers' certificates, for a module that checks it."""
    ca = _der(0x30, _der(1, b"\xff"))
    return _certificate(CA_NAME, CA_NAME, _der(0x30, _der(6, b"\x55\x1d\x13"), _der(1, b"\xff"), _der(4, ca)))


@lru_cache(maxsize=None)
def _server_context(host: str) -> ssl.SSLContext:
    ctx = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
    ctx.maximum_version = ssl.TLSVersion.TLSv1_2
    # Key exchange with the server's fixed key first: an ephemeral one is random,
    # and the module's computing time, and so the whole run, would depend on it.
    ctx.options |= ssl.OP_CIPHER_SERVER_PREFERENCE
    ctx.set_ciphers("AES128-GCM-SHA256:AES128-SHA256:AES128-SHA:ECDHE+AESGCM")
    fd, path = tempfile.mkstemp(suffix=".pem")
    try:
        with os.fdopen(fd, "w") as f:
            f.write(SERVER_KEY + server_certificate(host))
        ctx.load_cert_chain(path)
    finally:
        os.unlink(path)
    return ctx


class Stream:
    """The bytes of a TCP connection, with TLS taken off if the module starts it."""

    def __init__(self, conn):
        self.conn = conn
        self.on_data: Callable[[bytes], None] = lambda data: None
        self.on_close: Callable[[], None] = lambda: None
        self.tls: Optional[ssl.SSLObject] = None
        self._first = True
        self._up = False
        self._pending: List[bytes] = []
        conn.on_data = self._data
        conn.on_close = lambda: self.on_close()

    def _data(self, data: bytes) -> None:
        if self._first:
            self._first = False
            if data[0] == 0x16:
                self._in, self._out = ssl.MemoryBIO(), ssl.MemoryBIO()
                self.tls = _server_context(self.conn.host).wrap_bio(self._in, self._out, server_side=True)
        if self.tls is None:
            self.on_data(data)
            return
        self._in.write(data)
        plain = b""
        try:
            if not self._up:
                self.tls.do_handshake()
                self._up = True
                log.debug("TLS with the module: %s", self.tls.cipher())
            while True:
                chunk = self.tls.read(16384)
                if not chunk:
                    break
                plain += chunk
        except ssl.SSLWantReadError:
            pass
        except ssl.SSLError as e:
            log.warning("TLS connection of the module to %s:%d failed: %s", self.conn.host, self.conn.local[1], e)
            self._flush()
            self.close()
            return
        self._flush()
        if plain:
            self.on_data(plain)

    def _flush(self) -> None:
        if self._out.pending:
            self.conn.send(self._out.read())

    def send(self, data: bytes) -> None:
        if self.tls is None:
            self.conn.send(data)
        elif self._up:
            self.tls.write(data)
            self._flush()

    def close(self) -> None:
        self.conn.close()


# ------------------------------------------------------------------------- MQTT
def _length(n: int) -> bytes:
    out = bytearray()
    while True:
        n, b = n >> 7, n & 0x7F
        out.append(b | (0x80 if n else 0))
        if not n:
            return bytes(out)


def _string(p: bytes, at: int) -> Tuple[bytes, int]:
    n = struct.unpack_from(">H", p, at)[0]
    if at + 2 + n > len(p):
        raise ValueError("string runs past the packet")
    return p[at + 2:at + 2 + n], at + 2 + n


class MqttServer:
    """The broker's end of one MQTT 3.1/3.1.1 connection of the module."""

    def __init__(self, module, sess, stream: Stream):
        self.module, self.sess, self.stream = module, sess, stream
        self.buf = bytearray()
        self.pid = 0
        stream.on_data = self._data
        stream.on_close = self._closed

    @property
    def current(self) -> bool:
        return self.module.brokers.get(self.sess.idx) is self

    def _data(self, data: bytes) -> None:
        self.buf += data
        while len(self.buf) >= 2:
            n = shift = 0
            i = 1
            while True:
                if i >= len(self.buf):
                    return
                b = self.buf[i]
                n |= (b & 0x7F) << shift
                shift += 7
                i += 1
                if not b & 0x80:
                    break
                if shift > 21:
                    self.stream.close()
                    return
            if len(self.buf) < i + n:
                return
            head, body = self.buf[0], bytes(self.buf[i:i + n])
            del self.buf[:i + n]
            try:
                self._packet(head, body)
            except (ValueError, struct.error, IndexError) as e:
                log.warning("malformed MQTT packet %02x from the module: %s", head, e)
                self.stream.close()
                return

    def _reply(self, head: int, body: bytes) -> None:
        self.stream.send(bytes([head]) + _length(len(body)) + body)

    def _packet(self, head: int, p: bytes) -> None:
        kind = head >> 4
        mod, sess, net = self.module, self.sess, self.module.net
        if kind == 1:
            self._connect(p)
        elif kind == 3:
            topic, at = _string(p, 0)
            qos = head >> 1 & 3
            if qos:
                self._reply(0x40 if qos == 1 else 0x50, p[at:at + 2])
                at += 2
            mod.mqtt_published(sess, topic.decode("utf-8", "replace"), p[at:], qos, head & 1)
        elif kind == 6:
            self._reply(0x70, p[:2])
        elif kind == 8:
            at, granted = 2, b""
            while at < len(p):
                topic, at = _string(p, at)
                qos, name = min(p[at], 1), topic.decode("utf-8", "replace")
                at += 1
                granted += bytes([qos])
                if name not in sess.subs:
                    sess.subs.append(name)
                sess.sub_qos[name] = qos
                log.info("MQTT subscribe #%d %s", sess.idx, name)
                net.mqtt_subscribe(sess, name, qos)
                mod.emit("mqtt_subscribe", name)
            self._reply(0x90, p[:2] + granted)
        elif kind == 10:
            at = 2
            while at < len(p):
                topic, at = _string(p, at)
                name = topic.decode("utf-8", "replace")
                if name in sess.subs:
                    sess.subs.remove(name)
                sess.sub_qos.pop(name, None)
                net.mqtt_unsubscribe(sess, name)
            self._reply(0xB0, p[:2])
        elif kind == 12:
            self._reply(0xD0, b"")
        elif kind == 14:
            self._closed()
            self.stream.close()                 # the module waits for this

    def _connect(self, p: bytes) -> None:
        sess, mod = self.sess, self.module
        _name, at = _string(p, 0)
        flags = p[at + 1]
        keepalive = struct.unpack_from(">H", p, at + 2)[0]
        client_id, at = _string(p, at + 4)
        if flags & 4:
            _topic, at = _string(p, at)
            _message, at = _string(p, at)
        user = password = b""
        if flags & 0x80:
            user, at = _string(p, at)
        if flags & 0x40:
            password, at = _string(p, at)
        sess.client_id = client_id.decode("utf-8", "replace")
        sess.user, sess.password = user.decode("utf-8", "replace"), password.decode("latin1")
        sess.cfg["keepalive"] = [str(keepalive)]
        sess.subs, sess.sub_qos = [], {}
        log.info("MQTT connect #%d client_id=%s user=%s", sess.idx, sess.client_id, sess.user)

        def done(rc: int) -> None:
            if not self.current:
                return
            if rc < 0:                          # no server there
                self.stream.close()
                return
            self._reply(0x20, bytes([0, rc]))
            sess.connected = rc == 0
            if rc:
                self.stream.close()
            else:
                mod.emit("mqtt_connect", sess)
        mod.net.mqtt_connect(sess, done)

    def publish(self, topic: str, payload: bytes, qos: int) -> None:
        body = struct.pack(">H", len(topic.encode())) + topic.encode()
        if qos:
            self.pid = self.pid % 65535 + 1
            body += struct.pack(">H", self.pid)
        self._reply(0x30 | qos << 1, body + payload)

    def _closed(self) -> None:
        if self.current:
            del self.module.brokers[self.sess.idx]
            self.sess.connected = self.sess.open = False
            self.module.net.mqtt_close(self.sess)


# ------------------------------------------------------------------------- HTTP
REASONS = {200: "OK", 204: "No Content", 206: "Partial Content", 301: "Moved Permanently", 302: "Found",
           400: "Bad Request", 401: "Unauthorized", 403: "Forbidden", 404: "Not Found",
           500: "Internal Server Error", 502: "Bad Gateway", 503: "Service Unavailable"}


class HttpServer:
    """The server's end of an HTTP/1.1 connection of the module."""

    def __init__(self, module, stream: Stream):
        self.module, self.stream = module, stream
        self.buf = bytearray()
        self.busy = False
        stream.on_data = self._data

    def _data(self, data: bytes) -> None:
        self.buf += data
        self._next()

    def _next(self) -> None:
        if self.busy:
            return
        end = self.buf.find(b"\r\n\r\n")
        if end < 0:
            if len(self.buf) > 65536:
                self.stream.close()
            return
        lines = bytes(self.buf[:end]).decode("latin1").split("\r\n")
        headers: Dict[str, str] = {}
        for ln in lines[1:]:
            k, _, v = ln.partition(":")
            headers[k.strip()] = v.strip()
        low = {k.lower(): v for k, v in headers.items()}
        parts = lines[0].split()
        try:
            n = int(low.get("content-length", 0))
            method, target = parts[0].upper(), parts[1]
        except (ValueError, IndexError):
            log.warning("bad HTTP request from the module: %r", lines[0][:80])
            self.stream.close()
            return
        if len(self.buf) < end + 4 + n:
            return
        body = bytes(self.buf[end + 4:end + 4 + n])
        del self.buf[:end + 4 + n]
        conn = self.stream.conn
        if "://" in target:
            url = target
        else:
            tls = self.stream.tls is not None
            port = conn.local[1]
            host = low.get("host") or conn.host
            if ":" not in host and port != (443 if tls else 80):
                host += f":{port}"
            url = f"{'https' if tls else 'http'}://{host}{target}"
        passed = {k: v for k, v in headers.items() if k.lower() not in ("host", "connection", "content-length")}
        self.busy = True
        log.info("HTTP %s %s (%d bytes body)", method, url, len(body))
        mod = self.module
        mod.emit("http", method, url, body)

        def answer(status: Optional[int], data: bytes) -> None:
            self.busy = False
            if status is None:
                conn.abort()
                return
            part = low.get("range", "")
            extra = ""
            if status == 200 and part.startswith("bytes="):
                first, _, last = part[6:].partition("-")
                if first.isdigit() and int(first) < len(data):
                    a, b = int(first), min(int(last) if last.isdigit() else len(data) - 1, len(data) - 1)
                    extra = f"Content-Range: bytes {a}-{b}/{len(data)}\r\n"
                    status, data = 206, data[a:b + 1]
            head = (f"HTTP/1.1 {status} {REASONS.get(status, 'Status')}\r\nContent-Type: text/plain\r\n{extra}"
                    f"Content-Length: {len(data)}\r\nConnection: keep-alive\r\n\r\n").encode()
            self.stream.send(head + (b"" if method == "HEAD" else data))
            if low.get("connection", "").lower() == "close":
                self.stream.close()
            else:
                self._next()
        mod.net.http(method, url, passed, body,
                     lambda st, d: mod.post(lambda: mod.later(mod.cfg.http_ms, lambda: answer(st, d), "http")))
