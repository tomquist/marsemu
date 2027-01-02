"""Minimal model of the WCH CH395 SPI Ethernet chip (Venus D control, SPI2).

Wiring seen by the firmware (Control 149 family): SPI2 on PB13/14/15, chip
select PB12, reset PD9 (output, low = reset), INT# PD8 (input, active low,
polled by the firmware, no ISR).

Modelled: the SPI command framing (CS low, command byte, parameters, then
dummy-clocked reply bytes), the interrupt registers with INT# driving, a
successful DHCP with a fixed address, and socket 0 as a TCP server that is
bridged to a host TCP port.  Sockets 1 and 2 accept every command but have no
network side.  Host sockets are non-blocking and are serviced from an emulator
clock event, so nothing outside the emulator thread touches emulator state.

Chip semantics taken from the WCH datasheet / public CH395 library docs:
GET_GLOB_INT_STATUS_ALL (0x19) returns 2 bytes and releases INT#; the socket
bits in it stay set until the socket's own status is read with 0x30.
Assumptions are marked "ASSUMPTION" below.
"""
import logging
import socket
from typing import Callable, Dict, List, Optional

from .n32g45x import SpiDevice

log = logging.getLogger("marsemu.ch395")

# commands (value: number of parameter bytes before the reply / payload)
CMD_GET_IC_VER = 0x01
CMD_CHECK_EXIST = 0x06
CMD_GET_GLOB_INT_ALL = 0x19
CMD_GET_PHY_STATUS = 0x26
CMD_INIT_BASIC = 0x27
CMD_GET_CMD_STATUS = 0x2C
CMD_CLEAR_RECV_BUF = 0x2E
CMD_GET_SOCKET_INT = 0x30
CMD_SET_DES_IP = 0x31
CMD_SET_DES_PORT = 0x32
CMD_SET_SOUR_PORT = 0x33
CMD_SET_PROTO = 0x34
CMD_OPEN = 0x35
CMD_TCP_LISTEN = 0x36
CMD_TCP_CONNECT = 0x37
CMD_TCP_DISCONNECT = 0x38
CMD_SEND_DATA = 0x39
CMD_GET_RECV_LEN = 0x3B
CMD_GET_RECV_DATA = 0x3C
CMD_CLOSE = 0x3D
CMD_INIT_FULL = 0x41
CMD_GET_DHCP = 0x42
CMD_GET_IP_INF = 0x43
CMD_SET_KEEPLIVE = 0x59

NPARAMS: Dict[int, int] = {
    CMD_CHECK_EXIST: 1, CMD_CLEAR_RECV_BUF: 1, CMD_GET_SOCKET_INT: 1,
    CMD_SET_DES_IP: 5, CMD_SET_DES_PORT: 3, CMD_SET_SOUR_PORT: 3, CMD_SET_PROTO: 2,
    CMD_OPEN: 1, CMD_TCP_LISTEN: 1, CMD_TCP_CONNECT: 1, CMD_TCP_DISCONNECT: 1,
    CMD_SEND_DATA: 3, CMD_GET_RECV_LEN: 1, CMD_GET_RECV_DATA: 3, CMD_CLOSE: 1,
    CMD_INIT_FULL: 1, CMD_SET_KEEPLIVE: 2,
    # 0x52/0x53: sent by RS485_Modbus_RegisterMap_Init (index, offset, length); accepted, no effect
    0x52: 3, 0x53: 3,
}

# global interrupt bits (firmware use; socket n = 0x10 << n)
GINT_PHY = 0x04
GINT_DHCP = 0x08
# socket interrupt bits
SINT_SENBUF_FREE = 0x01
SINT_RECV = 0x04
SINT_CONNECT = 0x08
SINT_DISCONNECT = 0x10
SINT_TIMEOUT = 0x40

PHY_100M_FULL = 0x08
IC_VERSION = 0x4B  # ASSUMPTION: the version byte the firmware's self-test expects


class _Socket:
    def __init__(self) -> None:
        self.reset()

    def reset(self) -> None:
        self.proto = 0
        self.sport = 0
        self.opened = False
        self.listening = False
        self.sint = 0
        self.rx = bytearray()
        self.conn: Optional[socket.socket] = None


class Ch395(SpiDevice):
    """CH395 on an SPI bus; see the module docstring."""

    POLL_MS = 1.0
    PHY_DELAY_MS = 20.0       # ASSUMPTION: PHY link-up shortly after the init command
    DHCP_DELAY_MS = 100.0     # ASSUMPTION: DHCP lease takes ~100 ms
    SEND_DONE_MS = 1.0        # ASSUMPTION: send completes ~1 ms after the data was handed over
    IP_INFO = bytes([192, 168, 1, 50, 192, 168, 1, 1, 255, 255, 255, 0, 192, 168, 1, 1, 8, 8, 8, 8])

    def __init__(self, machine, spi=None, cs=("GPIOB", 12), rst=("GPIOD", 9), intn=("GPIOD", 8),
                 host: str = "127.0.0.1", host_port: int = 0, bridge_socket: int = 0):
        self.m = machine
        self.clock = machine.clock
        self.cs_gpio = machine.bus.get(cs[0])
        self.cs_pin = cs[1]
        self.int_gpio = machine.bus.get(intn[0])
        self.int_pin = intn[1]
        self.bridge_socket = bridge_socket
        self.socks: List[_Socket] = [_Socket() for _ in range(8)]
        self.gen = 0
        self.int_level = 1
        self.glob = 0                 # non-socket global interrupt bits
        self.dhcp_ok = False
        self.link_up = False
        self.selected = False
        self.cmd: Optional[int] = None
        self.params = bytearray()
        self.resp = bytearray()
        self.rpos = 0
        self.txdata = bytearray()
        self.unknown: List[int] = []
        self.log: List[str] = []
        self.on_event: Optional[Callable[[str], None]] = None
        # host side
        self.listener = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.listener.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.listener.bind((host, host_port))
        self.listener.listen(4)
        self.listener.setblocking(False)
        self.host_port = self.listener.getsockname()[1]
        # wiring
        self.cs_gpio.watchers.append(self._cs_watch)
        self.cs_gpio.board(self.cs_pin, low=False)
        machine.bus.get(rst[0]).drive_watchers.append((rst[1], self._rst_changed))
        self.in_reset = (machine.bus.get(rst[0]).driven(rst[1]) == 0)
        if spi is not None:
            spi.device = self
        self._drive_int()
        self._schedule_poll()

    # ------------------------------------------------------------------ wiring
    def close(self) -> None:
        self.gen += 1
        for s in self.socks:
            self._drop_conn(s)
        try:
            self.listener.close()
        except OSError:
            pass

    def _rst_changed(self, level: Optional[int]) -> None:
        if level == 0:
            self.in_reset = True
            self._chip_reset()
        else:
            self.in_reset = False

    def _chip_reset(self) -> None:
        self.gen += 1
        for s in self.socks:
            self._drop_conn(s)
            s.reset()
        self.glob = 0
        self.dhcp_ok = False
        self.link_up = False
        self.cmd = None
        self._drive_int()
        self._schedule_poll()

    def _drive_int(self) -> None:
        pending = bool(self.glob) or any(s.sint for s in self.socks)
        level = 0 if pending and not self.in_reset else 1
        if level != self.int_level:
            self.int_level = level
        self.int_gpio.set_input(self.int_pin, level)

    def _cs_watch(self, pin: int, level: int) -> None:
        if pin != self.cs_pin:
            return
        if level == 0:
            self.selected = True
            self.cmd = None
            self.params = bytearray()
            self.resp = bytearray()
            self.rpos = 0
            self.txdata = bytearray()
        else:
            if self.selected:
                self._finish()
            self.selected = False

    # ------------------------------------------------------------------ SPI
    def xfer(self, b: int) -> int:
        if not self.selected or self.in_reset:
            return 0xFF
        if self.cmd is None:
            self.cmd = b
            if b not in NPARAMS and b not in (CMD_GET_IC_VER, CMD_GET_GLOB_INT_ALL, CMD_GET_PHY_STATUS,
                                              CMD_INIT_BASIC, CMD_GET_CMD_STATUS, CMD_GET_DHCP, CMD_GET_IP_INF):
                self.unknown.append(b)
                log.warning("CH395: unknown command 0x%02x", b)
            if NPARAMS.get(b, 0) == 0:
                self._exec()
            return 0xFF
        need = NPARAMS.get(self.cmd, 0)
        if len(self.params) < need:
            self.params.append(b)
            if len(self.params) == need:
                self._exec()
            return 0xFF
        if self.cmd == CMD_SEND_DATA:
            self.txdata.append(b)
            return 0xFF
        if self.rpos < len(self.resp):
            out = self.resp[self.rpos]
            self.rpos += 1
            return out
        return 0x00

    def _sock(self, n: int) -> _Socket:
        return self.socks[n & 7]

    def _exec(self) -> None:
        c, p = self.cmd, self.params
        if c == CMD_GET_IC_VER:
            self.resp = bytearray([IC_VERSION])
        elif c == CMD_CHECK_EXIST:
            self.resp = bytearray([(~p[0]) & 0xFF])
        elif c == CMD_INIT_BASIC:
            self.link_up = False
            self.dhcp_ok = False
        elif c == CMD_GET_CMD_STATUS:
            self.resp = bytearray([0x00])  # success, never busy
        elif c == CMD_INIT_FULL:
            gen = self.gen
            self.clock.after_ms(self.PHY_DELAY_MS, lambda: self._phy_up(gen), "ch395-phy")
            self.clock.after_ms(self.DHCP_DELAY_MS, lambda: self._dhcp_done(gen), "ch395-dhcp")
        elif c == CMD_GET_GLOB_INT_ALL:
            word = self.glob
            for n, s in enumerate(self.socks):
                if s.sint:
                    word |= 0x10 << n
            self.resp = bytearray([word & 0xFF, word >> 8])
            self.glob = 0   # reading releases the global (non-socket) bits; socket bits follow 0x30
        elif c == CMD_GET_PHY_STATUS:
            self.resp = bytearray([PHY_100M_FULL if self.link_up else 0x01])
        elif c == CMD_GET_DHCP:
            self.resp = bytearray([0x00 if self.dhcp_ok else 0x01])
        elif c == CMD_GET_IP_INF:
            self.resp = bytearray(self.IP_INFO)
        elif c == CMD_GET_SOCKET_INT:
            s = self._sock(p[0])
            self.resp = bytearray([s.sint])
            s.sint = 0
        elif c == CMD_SET_SOUR_PORT:
            self._sock(p[0]).sport = p[1] | (p[2] << 8)
        elif c == CMD_SET_PROTO:
            self._sock(p[0]).proto = p[1]
        elif c == CMD_OPEN:
            self._sock(p[0]).opened = True
        elif c == CMD_TCP_LISTEN:
            self._sock(p[0]).listening = True
        elif c in (CMD_TCP_DISCONNECT, CMD_CLOSE):
            s = self._sock(p[0])
            self._drop_conn(s)
            s.listening = False
            if c == CMD_CLOSE:
                s.opened = False
        elif c == CMD_CLEAR_RECV_BUF:
            self._sock(p[0]).rx.clear()
        elif c == CMD_GET_RECV_LEN:
            n = len(self._sock(p[0]).rx)
            self.resp = bytearray([n & 0xFF, (n >> 8) & 0xFF])
        elif c == CMD_GET_RECV_DATA:
            s = self._sock(p[0])
            n = p[1] | (p[2] << 8)
            chunk = bytes(s.rx[:n])
            del s.rx[:n]
            self.resp = bytearray(chunk.ljust(n, b"\x00"))
        # 0x31/0x32/0x37/0x59 and SEND_DATA (committed at CS release): accepted, no effect

    def _finish(self) -> None:
        if self.cmd == CMD_SEND_DATA and len(self.params) == 3:
            n = self.params[1] | (self.params[2] << 8)
            self._send(self._sock(self.params[0]), self.params[0], bytes(self.txdata[:n]))
        self.cmd = None
        self._drive_int()

    # ------------------------------------------------------------------ timed events
    def _phy_up(self, gen: int) -> None:
        if gen != self.gen:
            return
        self.link_up = True
        self.glob |= GINT_PHY
        self._drive_int()

    def _dhcp_done(self, gen: int) -> None:
        if gen != self.gen:
            return
        self.dhcp_ok = True
        self.glob |= GINT_DHCP
        self._drive_int()

    def _send(self, s: _Socket, n: int, data: bytes) -> None:
        if n == self.bridge_socket and s.conn is not None:
            try:
                s.conn.setblocking(True)
                s.conn.settimeout(2.0)
                s.conn.sendall(data)
                s.conn.setblocking(False)
            except OSError:
                self._peer_closed(s)
                return
        gen = self.gen

        def done() -> None:
            if gen == self.gen:
                s.sint |= SINT_SENBUF_FREE   # ASSUMPTION: "send buffer free / send ok" is raised on bit 0x01
                self._drive_int()
        self.clock.after_ms(self.SEND_DONE_MS, done, "ch395-sent")

    # ------------------------------------------------------------------ host bridge
    def _schedule_poll(self) -> None:
        gen = self.gen
        self.clock.after_ms(self.POLL_MS, lambda: self._poll(gen), "ch395-poll")

    def _drop_conn(self, s: _Socket) -> None:
        if s.conn is not None:
            try:
                s.conn.close()
            except OSError:
                pass
            s.conn = None

    def _peer_closed(self, s: _Socket) -> None:
        self._drop_conn(s)
        s.listening = False
        s.sint |= SINT_DISCONNECT

    def _poll(self, gen: int) -> None:
        if gen != self.gen:
            return
        self._schedule_poll()
        s = self.socks[self.bridge_socket]
        if s.conn is None and s.listening and s.opened:
            try:
                conn, _ = self.listener.accept()
            except (BlockingIOError, OSError):
                conn = None
            if conn is not None:
                conn.setblocking(False)
                conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                s.conn = conn
                s.listening = False
                s.sint |= SINT_CONNECT
        if s.conn is not None:
            try:
                data = s.conn.recv(1024)
            except BlockingIOError:
                data = None
            except OSError:
                data = b""
            if data == b"":
                self._peer_closed(s)
            elif data:
                s.rx.extend(data)
                s.sint |= SINT_RECV
        self._drive_int()
