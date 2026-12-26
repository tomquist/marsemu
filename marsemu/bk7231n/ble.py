"""BK7231N Bluetooth LE: the link-layer core and a central (a phone) talking to it.

The controller is a RivieraWaves BLE 5 core.  Its driver programs *activities*
(an advertising event, a connection event) into an exchange table in the
exchange memory, each with a start time and a control structure that points to
transmit and receive descriptors.  The core runs them in order and reports each
end through a FIFO and one interrupt.

This is a model at packet level.  An event's packets are exchanged at one point
in time, shortly after the real ones would have been on the air, and answered
by :class:`Central` instead of a radio.  Everything one event produced
(received and sent packets, end of the event) is reported by a single
interrupt, so an idle connection costs the CPU one wake-up per interval.

Times are counted in half microseconds, as the hardware does: a "half slot" of
the native clock is 625 of them.
"""
from __future__ import annotations

import logging
import random
import struct
from collections import deque
from typing import Callable, Deque, Dict, List, Optional, Set, Tuple

from .aes import AES
from .soc import Icu, Periph

log = logging.getLogger("fc41d.ble")

#: everything arrives on the shared line; line 30 is only for errors of the LE half
FIQ_BTDM = 29
EM_BASE = 0x910000
HALF_SLOT = 625
#: twice a cycle of the 32 kHz clock that counts the sleep
SLEEP_CYCLES_2 = 125
CLKN_MASK = 0xFFFFFFF
IP_VERSION = 0x0A000F00

INT_CLKN, INT_SLEEP, INT_CRYPT, INT_SW, INT_FINE, INT_TIMER1, INT_TIMER2, INT_FIFO = (
    1 << 0, 1 << 1, 1 << 2, 1 << 3, 1 << 4, 1 << 5, 1 << 6, 1 << 15)
ACT_FLAG, ACT_RX, ACT_TX, ACT_END = 1 << 15, 1 << 4, 1 << 3, 1 << 1

# exchange table entry: mode "LE", status "event over"
ET_BLE, ET_DONE = 2, 3
# control structure
CS_CNTL, CS_LINK, CS_BDADDR, CS_FILTER, CS_RXWIN, CS_TXDESC, CS_CHMAP2 = 0x00, 0x02, 0x08, 0x16, 0x1E, 0x24, 0x36
FMT_SLAVE, FMT_ADV, FMT_ADV_HDC = 3, 4, 5
DONE = 1 << 15                                  # first half word of a descriptor
LEN_ERR = 1 << 2                                # second half word of a receive descriptor: status

ADV_IND, SCAN_RSP, CONNECT_IND, ADV_SCAN_IND = 0, 4, 5, 6
LLID_CONT, LLID_START, LLID_CONTROL = 1, 2, 3

BASE_UUID = "00001000800000805f9b34fb"


def airtime(length: int) -> int:
    """Half microseconds a packet with ``length`` payload bytes takes at 1 Mbit/s."""
    return (1 + 4 + 2 + length + 3) * 16


class BleIp(Periph):
    """Core clock, timers, interrupts, activity scheduler, AES (0x900000)."""
    CONTROL, VERSION, INT_ENABLE, INT_STATUS, INT_ACK, ACT_FIFO = 0x00, 0x04, 0x18, 0x1C, 0x20, 0x24
    ET_PTR, SLEEP_CTRL, SLEEP_TIME, SLEEP_STAT = 0x2C, 0x30, 0x34, 0x38
    RADIO, AES_CTRL, AES_KEY, AES_PTR = 0x70, 0xB0, 0xB4, 0xC4
    FINE_TARGET, TARGET1, TARGET1_FINE, TARGET2, TARGET2_FINE = 0xE4, 0xE8, 0xEC, 0xF0, 0xF4
    SLOT_CLOCK, FINE_COUNT, SCHEDULE = 0xF8, 0xFC, 0x100

    def __init__(self, m, core: "BleCore"):
        super().__init__(m, "BLEIP", 0x900000, reset={self.VERSION: IP_VERSION, self.INT_ENABLE: 0x8003})
        self.core = core

    def read32(self, off):
        core = self.core
        if off == self.CONTROL:                 # resets and the software interrupt request finish at once
            return self.r(off) & 0x07FFFFFF
        if off == self.INT_STATUS:
            return core.int_raw & self.r(self.INT_ENABLE)
        if off == self.ACT_FIFO:
            return core.fifo.popleft() if core.fifo else 0
        if off == self.SLEEP_CTRL:
            return self.r(off) & ~(1 << 15) | core.asleep << 15
        if off == self.RADIO:                   # the radio's serial port has finished
            return self.r(off) & ~1 | 2
        if off in (self.AES_CTRL, self.SCHEDULE):
            return self.r(off) & 0x7FFFFFFE
        return self.r(off)

    def write32(self, off, v):
        core = self.core
        if off == self.VERSION:
            return
        self.regs[off] = v
        if off == self.CONTROL:
            if v >> 31:
                core.stop()
            if v >> 27 & 1:
                core.raise_int(INT_SW)
        elif off == self.INT_ENABLE:
            core.arm_timers()
            core.update()
        elif off == self.INT_ACK:
            core.acknowledge(v)
        elif off == self.SCHEDULE:
            if v >> 31:
                core.push(v & 0xF)
        elif off == self.SLOT_CLOCK:
            if v >> 30 & 1:
                core.set_clock(v & CLKN_MASK)
            if v >> 31:                         # latch both parts of the time
                now = core.now()
                self.regs[off] = core.clkn(now)
                self.regs[self.FINE_COUNT] = HALF_SLOT - 1 - now % HALF_SLOT
        elif off == self.FINE_TARGET:
            core.set_timer(INT_FINE)
        elif off in (self.TARGET1, self.TARGET1_FINE):
            core.set_timer(INT_TIMER1)
        elif off in (self.TARGET2, self.TARGET2_FINE):
            core.set_timer(INT_TIMER2)
        elif off == self.AES_CTRL:
            if v & 1:
                core.encrypt()
        elif off == self.SLEEP_CTRL:
            if v >> 2 & 1:
                core.sleep()


class BleRegs(Periph):
    """The LE half (0x900800): descriptors in use, lists, radio timing."""
    CONTROL, VERSION, RX_DESC, RADIO, RX_DELAY = 0x00, 0x04, 0x28, 0x70, 0x90
    LIST = 0x130

    def __init__(self, m, core: "BleCore"):
        super().__init__(m, "BLECORE", 0x900800, reset={self.VERSION: IP_VERSION})
        self.core = core

    def read32(self, off):
        if off == self.CONTROL:
            return self.r(off) & 0x00FFFFFF
        if off == self.RADIO:
            return self.r(off) & ~1 | 2
        return self.r(off)

    def write32(self, off, v):
        if off == self.VERSION:
            return
        self.regs[off] = v
        if off == self.CONTROL and v >> 25 & 1:
            self.core.abort_advertising()


class Activity:
    __slots__ = ("entry", "start", "cs", "format", "at")

    def __init__(self, entry: int, start: int, cs: int, fmt: int):
        self.entry, self.start, self.cs, self.format = entry, start, cs, fmt
        #: when the peer's first packet arrives (connection events)
        self.at: Optional[int] = None


class BleCore:
    """The controller; :attr:`central` is the other end of the air."""
    #: how late the CPU may program an event and still have it run
    LATE = 2500
    #: how far a peer's packet may be outside the receive window
    SLACK = 64
    #: packets each side may send in one connection event
    PACKETS = 6

    def __init__(self, machine, icu: Icu):
        self.m = machine
        self.icu = icu
        self._cycles = machine.clock.hz / 2_000_000
        self.ip = machine.bus.attach(BleIp(machine, self))
        self.regs = machine.bus.attach(BleRegs(machine, self))
        self.events_run = 0
        self._timers: Dict[int, object] = {}
        self._run_event = self._sleep_event = self._aes_event = None
        self.reset()
        self.central = Central(self)
        machine.reset_hooks.append(self.reset)

    def reset(self) -> None:
        self._armed = 0                         # timers whose target has not been reached
        self.clock_offset = 0
        self.asleep = False
        for ev in (*self._timers.values(), self._sleep_event):
            if ev is not None:
                ev.cancel()
        self._timers.clear()
        self._sleep_event = None
        self.stop()

    def stop(self) -> None:
        """The driver's reset of the core, when Bluetooth is switched on (again): what was programmed is forgotten."""
        self.int_raw = 0
        self.fifo: Deque[int] = deque()
        self.queue: Deque[Activity] = deque()
        self.adv_abort = False
        for ev in (self._run_event, self._aes_event):
            if ev is not None:
                ev.cancel()
        self._run_event = self._aes_event = None
        self.update()

    # ----------------------------------------------------------------- time
    def now(self) -> int:
        return int(self.m.now / self._cycles)

    def at(self, when: int, fn: Callable[[], None], name: str):
        # (rounded up: the event must not see a time before its own)
        return self.m.clock.at(int(when * self._cycles) + 1, fn, name)

    def clkn(self, t: int) -> int:
        return (t // HALF_SLOT + self.clock_offset) & CLKN_MASK

    def set_clock(self, value: int) -> None:
        self.clock_offset = (value - self.now() // HALF_SLOT) & CLKN_MASK

    def absolute(self, clkn: int, fine: int) -> int:
        """The time nearest to now at which the native clock reads ``clkn``."""
        slot = self.now() // HALF_SLOT
        d = (clkn - slot - self.clock_offset) & CLKN_MASK
        if d > CLKN_MASK >> 1:
            d -= CLKN_MASK + 1
        return (slot + d) * HALF_SLOT + fine

    # ------------------------------------------------------ exchange memory
    def r16(self, off: int) -> int:
        return int.from_bytes(self.m.read(EM_BASE + off, 2), "little")

    def w16(self, off: int, v: int) -> None:
        self.m.write(EM_BASE + off, (v & 0xFFFF).to_bytes(2, "little"))

    def read(self, off: int, n: int) -> bytes:
        return self.m.read(EM_BASE + (off & 0xFFFF), n)

    # ----------------------------------------------------------- interrupts
    def update(self) -> None:
        self.icu.set(FIQ_BTDM, bool(self.int_raw & self.ip.r(BleIp.INT_ENABLE)))

    def raise_int(self, bits: int) -> None:
        self.int_raw |= bits
        self.update()

    def acknowledge(self, bits: int) -> None:
        self.int_raw &= ~bits
        if self.fifo:                           # one interrupt per entry
            self.int_raw |= INT_FIFO
        self.update()

    # --------------------------------------------------------------- timers
    def set_timer(self, bit: int) -> None:
        self._armed |= bit
        self.arm_timers()

    def arm_timers(self) -> None:
        ip = self.ip
        enabled = ip.r(BleIp.INT_ENABLE)
        for bit, slot, fine in ((INT_FINE, BleIp.FINE_TARGET, None),
                                (INT_TIMER1, BleIp.TARGET1, BleIp.TARGET1_FINE),
                                (INT_TIMER2, BleIp.TARGET2, BleIp.TARGET2_FINE)):
            ev = self._timers.pop(bit, None)
            if ev is not None:
                ev.cancel()
            if self._armed & enabled & bit:
                # a target that has passed fires at once: the driver looks at the clock itself
                t = self.absolute(ip.r(slot) & CLKN_MASK, 0 if fine is None else HALF_SLOT - 1 - (ip.r(fine) & 0x3FF))
                self._timers[bit] = self.at(max(t, self.now()), lambda b=bit: self._timer(b), "ble-timer")
        if enabled & INT_CLKN and INT_CLKN not in self._timers:
            self._clock_tick()
        elif not enabled & INT_CLKN and INT_CLKN in self._timers:
            self._timers.pop(INT_CLKN).cancel()

    def _timer(self, bit: int) -> None:
        self._timers.pop(bit, None)
        self._armed &= ~bit
        self.raise_int(bit)

    def _clock_tick(self) -> None:
        """The native clock's interrupt: every half slot, or at a pattern of the low clock bits."""
        en = self.ip.r(BleIp.INT_ENABLE)
        mask, value = (1 << (en >> 28 & 7)) - 1, en >> 24 & 0xF
        slot = self.now() // HALF_SLOT + 1
        slot += (value - slot - self.clock_offset) & mask

        def tick():
            self._timers.pop(INT_CLKN, None)
            self.raise_int(INT_CLKN)
            if self.ip.r(BleIp.INT_ENABLE) & INT_CLKN:
                self._clock_tick()
        self._timers[INT_CLKN] = self.at(slot * HALF_SLOT, tick, "ble-clkn")

    def sleep(self) -> None:
        """Deep sleep for a number of 32 kHz cycles.

        The native clock is not stopped here, so the correction the driver
        works out afterwards is not applied either.
        """
        if self.asleep:
            return
        self.asleep = True
        self._slept_at = self.now()
        self._sleep_event = self.at(self._slept_at + max(1, self.ip.r(BleIp.SLEEP_TIME) * SLEEP_CYCLES_2 // 2), self._woken,
                                    "ble-sleep")

    def wake(self) -> None:
        """The CPU ends the sleep before its time (it has something for the core to do)."""
        if self.asleep:
            self._sleep_event.cancel()
            self._sleep_event = self.at(self.now() + SLEEP_CYCLES_2, self._woken, "ble-sleep")

    def _woken(self) -> None:
        self.asleep = False
        self.ip.regs[BleIp.SLEEP_STAT] = max(1, (self.now() - self._slept_at) * 2 // SLEEP_CYCLES_2)
        self.ip.clr_bits(BleIp.SLEEP_CTRL, 7)
        self.raise_int(INT_SLEEP)

    # ------------------------------------------------------------------ AES
    def encrypt(self) -> None:
        """One AES-128 block; key and data are little endian, as everywhere in Bluetooth."""
        ip = self.ip
        ptr = (ip.r(BleIp.AES_PTR) & 0x3FFF) << 2
        aes = AES(struct.pack("<4I", *(ip.r(BleIp.AES_KEY + 4 * i) for i in range(4)))[::-1])
        block = self.read(ptr, 16)[::-1]
        out = aes.decrypt(block) if ip.r(BleIp.AES_CTRL) & 2 else aes.encrypt(block)
        self.m.write(EM_BASE + ptr + 16, out[::-1])
        self._aes_event = self.at(self.now() + 20, lambda: self.raise_int(INT_CRYPT), "ble-aes")

    # ----------------------------------------------------------- activities
    def push(self, entry: int) -> None:
        """The driver has filled an exchange table entry; entries run in the order they were pushed."""
        et = ((self.ip.r(BleIp.ET_PTR) & 0x3FFF) << 2) + 16 * entry
        ctl, lo, hi, fine, cs = struct.unpack("<5H", self.read(et, 10))
        if ctl & 7 != ET_BLE:
            log.warning("exchange table entry %d has unknown mode %d", entry, ctl & 7)
            return
        cs = (cs & 0x7FFF) << 2
        start = self.absolute((hi << 16 | lo) & CLKN_MASK, HALF_SLOT - 1 - (fine & 0x3FF))
        self.queue.append(Activity(entry, start, cs, self.r16(cs + CS_CNTL) & 0x1F))
        if self._run_event is None:
            self._next()

    def _next(self) -> None:
        if not self.queue:
            return
        a = self.queue[0]
        now = self.now()
        if a.format == FMT_SLAVE:
            win = self.r16(a.cs + CS_RXWIN)
            win = (win & 0x7FFF) * (HALF_SLOT if win >> 15 else 2)
            a.at = self.central.arrival(a.start - self.SLACK, a.start + win + self.SLACK)
            if a.at is not None and a.at + self.LATE < now:
                a.at = None
            end = a.start + win if a.at is None else a.at + 2 * airtime(27)
        elif a.format in (FMT_ADV, FMT_ADV_HDC):
            # per channel: the packet, a scan request, its response
            channels = bin(self.r16(a.cs + CS_CHMAP2) >> 5 & 7).count("1") or 1
            end = max(a.start, now) + channels * (2 * airtime(37) + airtime(12))
        else:
            end = max(a.start, now) + 4 * HALF_SLOT
        self._run_event = self.at(max(end, now), self._run, "ble-event")

    def _run(self) -> None:
        self._run_event = None
        a = self.queue.popleft()
        flags = ACT_END
        if a.format == FMT_SLAVE:
            if a.at is not None:
                flags |= self._connection_event(a)
        elif a.format in (FMT_ADV, FMT_ADV_HDC):
            flags |= self._advertising_event(a)
        self.events_run += 1
        self._report(a, flags)
        self._next()

    def _report(self, a: Activity, flags: int) -> None:
        et = ((self.ip.r(BleIp.ET_PTR) & 0x3FFF) << 2) + 16 * a.entry
        self.w16(et, self.r16(et) & ~0x38 | ET_DONE << 3)
        self.fifo.append(ACT_FLAG | a.entry << 28 | a.entry << 24 | flags)
        self.raise_int(INT_FIFO)

    # -- advertising
    def abort_advertising(self) -> None:
        """The driver stops advertising; an event that is already programmed still ends as usual, as the last one."""
        self.adv_abort = any(a.format in (FMT_ADV, FMT_ADV_HDC) for a in self.queue)

    def _advertising_event(self, a: Activity) -> int:
        cs = a.cs
        first = (self.r16(cs + CS_TXDESC) & 0x3FFF) << 2
        nxt, header, ptr = struct.unpack("<3H", self.read(first, 6))
        kind = header & 0xF
        address = self.read(cs + CS_BDADDR, 6)
        data = self.read(ptr, max(0, (header >> 8) - 6))
        rsp = b""
        if kind in (ADV_IND, ADV_SCAN_IND) and nxt & 0x3FFF:
            _, h2, p2 = struct.unpack("<3H", self.read((nxt & 0x3FFF) << 2, 6))
            if h2 & 0xF == SCAN_RSP:
                rsp = self.read(p2, max(0, (h2 >> 8) - 6))
        self.w16(first, nxt | DONE)
        last, self.adv_abort = self.adv_abort, False
        request = self.central.advertisement(kind, address, header >> 6 & 1, data, rsp, last)
        if request is None or not self._accepts(cs, request):
            return 0
        sync = self.now() - airtime(len(request))
        tx_add = self.central.random_address
        rx_header = len(request) << 8 | (header >> 6 & 1) << 7 | tx_add << 6 | CONNECT_IND
        if not self._receive(cs, sync, rx_header, request, 39):
            # No data buffer, as after a connection that ended in a burst: the driver looks for one when it releases
            # the descriptor, so it has to get it, marked as an error. The central tries again at the next event.
            return ACT_RX if self._receive(cs, sync, CONNECT_IND, b"", 39, LEN_ERR) else 0
        self.central.established(self.now())
        return ACT_RX

    def _accepts(self, cs: int, request: bytes) -> bool:
        """The advertiser's filter policy: does it take connection requests from everyone?"""
        if not self.r16(cs + CS_FILTER) >> 8 & 2:
            return True
        ctl = self.regs.r(BleRegs.LIST)
        for i in range(ctl >> 16 & 0xFF):
            entry = self.read(((ctl & 0x3FFF) << 2) + 12 * i, 8)
            info = entry[0] | entry[1] << 8
            if info >> 15 and info & 2 and info >> 14 & 1 == self.central.random_address and entry[2:] == request[:6]:
                return True
        return False

    # -- connection
    def _connection_event(self, a: Activity) -> int:
        cs, sync, peer = a.cs, a.at, self.central
        flags = 0
        pdu = peer.next_pdu()
        for _ in range(self.PACKETS):
            llid, payload = pdu or (LLID_CONT, b"")
            stored = self._receive(cs, sync, len(payload) << 8 | llid, payload, peer.channel())
            if not stored:
                # no data buffer: the packet is not acknowledged and the central repeats it. The driver still gets
                # a descriptor (without data), at whose release it looks for a new buffer.
                if not self._receive(cs, sync, LLID_CONT, b"", peer.channel()):
                    break
            flags |= ACT_RX
            if pdu is not None and stored:
                peer.acknowledged()
            sent = self._transmit(cs)
            if sent is not None:
                flags |= ACT_TX
            peer.packet(sent)
            if not stored or not peer.connected:
                break
            sync += airtime(len(payload)) + airtime(len(sent[1]) if sent else 0) + 600
            pdu = peer.next_pdu()
            if pdu is None and not self._pending(cs):
                break
            if pdu is not None and pdu[0] == LLID_CONTROL and pdu[1][0] == LL_TERMINATE_IND:
                # The driver sees all packets of an event at once here and would drop the data in front of the
                # end of the connection; over the air it has long taken them.
                break
        return flags

    def _pending(self, cs: int) -> bool:
        return not self.r16((self.r16(cs + CS_TXDESC) & 0x3FFF) << 2) & DONE

    def _transmit(self, cs: int) -> Optional[Tuple[int, bytes]]:
        ptr = (self.r16(cs + CS_TXDESC) & 0x3FFF) << 2
        nxt, header, data = struct.unpack("<3H", self.read(ptr, 6))
        if nxt & DONE or not ptr:
            return None
        payload = self.read(data, header >> 8)
        self.w16(ptr, nxt | DONE)
        self.w16(cs + CS_TXDESC, nxt & 0x3FFF)
        return header & 3, payload

    def _receive(self, cs: int, start: int, header: int, payload: bytes, channel: int, status: int = 0) -> bool:
        """One packet into the next receive descriptor. ``start`` is when it began on the air."""
        rx = (self.regs.r(BleRegs.RX_DESC) & 0x3FFF) << 2
        ctl = self.r16(rx)
        ptr = self.r16(rx + 0x14)
        if ctl & DONE or payload and not ptr:
            return False
        if payload:
            self.m.write(EM_BASE + ptr, payload)
        # the time stamp is taken when the access address has been received, behind the radio's delay
        sync = start + 2 * (40 + (self.regs.r(BleRegs.RX_DELAY) >> 8 & 0x7F))
        clkn = self.clkn(sync)
        label = self.r16(cs + CS_LINK) >> 8 & 0x1F
        rssi = 2 * (self.central.rssi + 118) & 0xFF
        self.m.write(EM_BASE + rx, struct.pack("<9H", ctl | DONE, status, header, channel << 8 | rssi, clkn & 0xFFFF,
                                               clkn >> 16, label << 11 | (HALF_SLOT - 1 - sync % HALF_SLOT), 0, 0))
        self.regs.regs[BleRegs.RX_DESC] = ctl & 0x3FFF
        return True


# ---------------------------------------------------------------------- the other end
(LL_CONNECTION_UPDATE_IND, LL_CHANNEL_MAP_IND, LL_TERMINATE_IND, LL_ENC_REQ, LL_ENC_RSP, LL_START_ENC_REQ,
 LL_START_ENC_RSP, LL_UNKNOWN_RSP, LL_FEATURE_REQ, LL_FEATURE_RSP, LL_PAUSE_ENC_REQ, LL_PAUSE_ENC_RSP, LL_VERSION_IND,
 LL_REJECT_IND, LL_PERIPHERAL_FEATURE_REQ, LL_CONNECTION_PARAM_REQ, LL_CONNECTION_PARAM_RSP, LL_REJECT_EXT_IND,
 LL_PING_REQ, LL_PING_RSP, LL_LENGTH_REQ, LL_LENGTH_RSP, LL_PHY_REQ, LL_PHY_RSP, LL_PHY_UPDATE_IND) = range(0x19)
CID_ATT, CID_SIGNALLING, CID_SECURITY = 4, 5, 6
PROP_READ, PROP_WRITE_CMD, PROP_WRITE, PROP_NOTIFY, PROP_INDICATE = 0x02, 0x04, 0x08, 0x10, 0x20


def normalize_uuid(uuid: str) -> str:
    u = uuid.lower().replace("-", "")
    if len(u) == 32 and u.endswith(BASE_UUID) and u.startswith("0000"):
        return u[4:8]
    return u


def _uuid(raw: bytes) -> str:
    return normalize_uuid(raw[::-1].hex())


class Central:
    """A phone: sees the advertising, connects, discovers the GATT services,
    subscribes to every characteristic that notifies, then writes and listens.

    To be used from the emulator's thread; the callbacks run inside it.
    """
    #: connection interval (1.25 ms units), supervision timeout (10 ms units)
    INTERVAL, TIMEOUT = 24, 400
    #: transmit window of the first event: size and offset (1.25 ms units)
    WINDOW, OFFSET = 2, 6
    MAX_OCTETS, MTU = 251, 512
    #: features: LE encryption, connection parameters request, extended reject, ping, data length extension
    FEATURES = 0x37

    def __init__(self, core: BleCore, address: str = "c0:de:4d:41:52:53", seed: int = 0xB1E):
        self.core = core
        self._address = bytes.fromhex(address.replace(":", ""))[::-1]
        #: the central's address is a static random one, as a phone's would be
        self.random_address = int(self._address[5] >> 6 == 3)
        self._rng = random.Random(seed)
        self.rssi = -50
        #: characteristics whose notifications to switch on; None: all. The module reports each of these writes.
        self.subscribe: Optional[Set[str]] = None
        # callbacks
        self.on_ready: Optional[Callable[[], None]] = None
        self.on_notify: Optional[Callable[[str, bytes], None]] = None
        self.on_disconnect: Optional[Callable[[], None]] = None
        self.on_advertising: Optional[Callable[[bool], None]] = None
        # the advertiser
        self.advertising = False
        self.address = ""
        self.adv_data = self.scan_rsp = b""
        self.connectable = False
        self._adv_seen = self._adv_gap = 0
        self._adv_event = None
        # the link
        self._wanted = False
        self.connected = False
        self._supervision = None
        self._queue: Deque[Tuple[str, bytes]] = deque()
        self.disconnect_reason: Optional[int] = None
        self._clear()

    def _clear(self) -> None:
        self.ready = False
        self.mtu = 23
        self.services: List[Tuple[str, List[Tuple[str, int, int]]]] = []
        self.interval, self.latency, self.timeout = self.INTERVAL, 0, self.TIMEOUT
        self.counter = 0
        self._anchor = 0
        self._last_rx = 0
        #: new connection parameters: the event they start at (0x10000: the peer has not been told yet), then
        #: transmit window size and offset, interval, latency, timeout
        self._update: Optional[Tuple[int, int, int, int, int, int]] = None
        self._tx: Deque[Tuple[int, bytes]] = deque()
        self._tx_octets = 27
        self._l2cap = b""
        self._att: Deque[Tuple[bytes, Optional[Callable[[bytes], None]]]] = deque()
        self._att_wait: Optional[Callable[[bytes], None]] = None
        self._closing = False
        self._version_sent = False
        self._ranges: List[Tuple[int, int, str]] = []
        self._chars: List[Tuple[int, int, int, str]] = []
        self._hop = 0

    # ------------------------------------------------------------------ API
    @property
    def name(self) -> str:
        for kind in (9, 8):
            for data in (self.adv_data, self.scan_rsp):
                i = 0
                while i + 1 < len(data) and data[i]:
                    if data[i + 1] == kind:
                        return data[i + 2:i + 1 + data[i]].decode("utf-8", "replace")
                    i += 1 + data[i]
        return ""

    def connect(self) -> None:
        """Connect to the advertiser at its next connectable advertising event."""
        self._wanted = not self.connected or self._closing

    @property
    def wanted(self) -> bool:
        """Waiting for a chance to connect."""
        return self._wanted

    def link_lost(self) -> None:
        """The peripheral is gone (what the supervision timeout would find later)."""
        if self.connected:
            self._closed(0x08)

    def disconnect(self) -> None:
        self._wanted = False
        self._queue.clear()
        if self.connected and not self._closing:
            self._closing = True
            self._control(LL_TERMINATE_IND, b"\x13")

    def write(self, uuid: str, data: bytes) -> None:
        """Write a characteristic; waits in a queue until the services are known."""
        data = bytes(data)
        if self.ready:
            self._write(normalize_uuid(uuid), data)
        else:
            self._queue.append((normalize_uuid(uuid), data))

    def characteristic(self, uuid: str) -> Optional[Tuple[str, int, int]]:
        for _, chars in self.services:
            for c in chars:
                if c[0] == uuid:
                    return c
        return None

    def _write(self, uuid: str, data: bytes) -> None:
        c = self.characteristic(uuid)
        if c is None:
            raise KeyError(f"no characteristic {uuid}")
        if len(data) > self.mtu - 3:
            raise ValueError(f"{len(data)} bytes do not fit into a write (at most {self.mtu - 3})")
        if c[2] & PROP_WRITE_CMD:
            self._request(struct.pack("<BH", 0x52, c[1]) + data, None)
        else:
            self._request(struct.pack("<BH", 0x12, c[1]) + data, lambda rsp: self._written(uuid, rsp))

    @staticmethod
    def _written(uuid: str, rsp: bytes) -> None:
        if rsp[:1] != b"\x13":
            log.warning("write to %s refused: %s", uuid, rsp.hex())

    # ---------------------------------------------------------- advertising
    def advertisement(self, kind: int, address: bytes, random_address: int, data: bytes, rsp: bytes,
                      last: bool) -> Optional[bytes]:
        """One advertising event; returns a connection request to answer it with."""
        now = self.core.now()
        self.adv_data, self.scan_rsp = data, rsp
        self.address = address[::-1].hex(":")
        self.connectable = kind == ADV_IND
        # the end of advertising is a silence: a few times the interval seen, before that the longest there is
        known, self._adv_gap = self._adv_gap, max(now - self._adv_seen, 200_000) if self.advertising else 7_000_000
        self._adv_seen = now
        if last:                                # the driver ended advertising with this event
            self._set_advertising(False)
            return None
        self._set_advertising(True)
        if self._adv_event is None or self._adv_gap < known / 2:
            self._watch_advertising()
        if not (self._wanted and self.connectable) or self.connected:
            return None
        r = self._rng
        self._clear()
        self._hop = r.randrange(5, 17)
        return self._address + address + struct.pack(
            "<I", 0x50655DA8 ^ r.getrandbits(5) << 8) + r.getrandbits(24).to_bytes(3, "little") + struct.pack(
            "<BHHHH", self.WINDOW, self.OFFSET, self.interval, self.latency, self.timeout) + b"\xff\xff\xff\xff\x1f" + (
            bytes((self._hop | 5 << 5,)))

    def _watch_advertising(self) -> None:
        def check():
            self._adv_event = None
            if self.core.now() - self._adv_seen >= 3 * self._adv_gap:
                self._set_advertising(False)
            elif self.advertising:
                self._watch_advertising()
        if self._adv_event is not None:
            self._adv_event.cancel()
        self._adv_event = self.core.at(self._adv_seen + 3 * self._adv_gap, check, "ble-adv-watch")

    def _set_advertising(self, on: bool) -> None:
        if on != self.advertising:
            self.advertising = on
            if self.on_advertising is not None:
                self.on_advertising(on)

    def established(self, now: int) -> None:
        """The advertiser has received the connection request that ended just now."""
        self._wanted = False
        self.connected = True
        self.disconnect_reason = None
        # the first packet, in the middle of the transmit window
        self._anchor = now + 2500 * (1 + self.OFFSET) + 1250 * self.WINDOW
        self._last_rx = now
        self._watch_link()
        self._set_advertising(False)
        self._control(LL_FEATURE_REQ, self.FEATURES.to_bytes(8, "little"))
        self._version()
        self._control(LL_LENGTH_REQ, struct.pack("<4H", self.MAX_OCTETS, 2120, self.MAX_OCTETS, 2120))
        self._request(struct.pack("<BH", 0x02, self.MTU), self._mtu_exchanged)

    # ------------------------------------------------------------- the link
    def arrival(self, earliest: int, latest: int) -> Optional[int]:
        """When the central's packet arrives inside the peripheral's receive window."""
        if not self.connected:
            return None
        while self._anchor < earliest:
            self.counter = self.counter + 1 & 0xFFFF
            self._anchor += self.interval * 2500
            if self._update is not None and self._update[0] == self.counter:
                _, size, offset, self.interval, self.latency, self.timeout = self._update
                self._anchor += offset * 2500 + size * 1250
                self._update = None
        if self._anchor > latest:
            log.debug("connection event %d missed: packet at %d, window %d-%d", self.counter, self._anchor, earliest,
                      latest)
            return None
        return self._anchor

    def channel(self) -> int:
        return (self.counter + 1) * self._hop % 37

    def _watch_link(self) -> None:
        def check():
            self._supervision = None
            if not self.connected:
                return
            if self.core.now() - self._last_rx >= self.timeout * 20_000:
                self._closed(0x08)
            else:
                self._watch_link()
        if self._supervision is not None:
            self._supervision.cancel()
        self._supervision = self.core.at(self._last_rx + self.timeout * 20_000, check, "ble-supervision")

    def _closed(self, reason: int) -> None:
        self.connected = self.ready = False
        self.disconnect_reason = reason
        self._tx.clear()
        self._att.clear()
        self._queue.clear()
        if self._supervision is not None:
            self._supervision.cancel()
            self._supervision = None
        if self.on_disconnect is not None:
            self.on_disconnect()

    def next_pdu(self) -> Optional[Tuple[int, bytes]]:
        """The packet to send next; it stays the next one until :meth:`acknowledged`."""
        if not self._tx:
            return None
        llid, payload = self._tx[0]
        if llid == LLID_CONTROL and payload[0] == LL_CONNECTION_UPDATE_IND:
            # The instant counts from when the packet goes out, not from when it was queued behind others:
            # a peer that hears of an instant in the past gives up the connection.
            instant = self.counter + 6 + 2 * self.latency & 0xFFFF
            self._tx[0] = llid, payload[:-2] + struct.pack("<H", instant)
        return self._tx[0]

    def acknowledged(self) -> None:
        llid, payload = self._tx.popleft()
        if llid == LLID_CONTROL and payload[0] == LL_TERMINATE_IND:
            self._closed(0x16)
        elif llid == LLID_CONTROL and payload[0] == LL_CONNECTION_UPDATE_IND:
            self._update = (struct.unpack("<H", payload[-2:])[0], *self._update[1:])

    def packet(self, pdu: Optional[Tuple[int, bytes]]) -> None:
        """The peripheral's answer (None: an empty packet)."""
        if not self.connected:
            return
        self._last_rx = self.core.now()
        if pdu is None or not pdu[1]:
            return
        llid, payload = pdu
        if llid == LLID_CONTROL:
            self._control_pdu(payload[0], payload[1:])
            return
        if llid == LLID_START:
            self._l2cap = b""
        self._l2cap += payload
        if len(self._l2cap) >= 4:
            n, cid = struct.unpack_from("<HH", self._l2cap)
            if len(self._l2cap) >= 4 + n:
                sdu, self._l2cap = self._l2cap[4:4 + n], b""
                self._sdu(cid, sdu)

    # -- control procedures
    def _control(self, opcode: int, data: bytes = b"") -> None:
        self._tx.append((LLID_CONTROL, bytes((opcode,)) + data))

    def _version(self) -> None:
        if not self._version_sent:
            self._version_sent = True
            self._control(LL_VERSION_IND, struct.pack("<BHH", 9, 0x000F, 1))    # 5.0

    def _control_pdu(self, op: int, data: bytes) -> None:
        if op == LL_TERMINATE_IND:
            self._closed(data[0] if data else 0x13)
        elif op == LL_VERSION_IND:
            self._version()
        elif op == LL_PERIPHERAL_FEATURE_REQ:
            self._control(LL_FEATURE_RSP, self.FEATURES.to_bytes(8, "little"))
        elif op == LL_PING_REQ:
            self._control(LL_PING_RSP)
        elif op in (LL_LENGTH_REQ, LL_LENGTH_RSP):
            self._tx_octets = min(self.MAX_OCTETS, max(27, struct.unpack_from("<H", data)[0]))
            if op == LL_LENGTH_REQ:
                self._control(LL_LENGTH_RSP, struct.pack("<4H", self.MAX_OCTETS, 2120, self.MAX_OCTETS, 2120))
        elif op == LL_CONNECTION_PARAM_REQ:
            low, high, latency, timeout = struct.unpack_from("<4H", data)
            if not self.update_parameters(high, latency, timeout):
                self._control(LL_REJECT_EXT_IND, bytes((op, 0x2A)))     # collision with the running update
        elif op == LL_PHY_REQ:                  # no change: everything stays at 1 Mbit/s
            self._control(LL_PHY_UPDATE_IND, b"\0\0\0\0")
        elif (op in (LL_ENC_REQ, LL_PAUSE_ENC_REQ, LL_CONNECTION_UPDATE_IND, LL_CHANNEL_MAP_IND)
              or op > LL_PHY_UPDATE_IND):       # requests only a central may send, and unknown ones
            self._control(LL_UNKNOWN_RSP, bytes((op,)))

    def update_parameters(self, interval: int, latency: int, timeout: int) -> bool:
        """Change the connection parameters (units: 1.25 ms, events, 10 ms); False while another change is running."""
        if not self.connected or self._update is not None:
            return False
        self._update = (0x10000, 1, 0, interval, latency, timeout)
        self._control(LL_CONNECTION_UPDATE_IND, struct.pack("<B5H", 1, 0, interval, latency, timeout, 0))
        return True

    # -- L2CAP
    def _send(self, cid: int, sdu: bytes) -> None:
        frame = struct.pack("<HH", len(sdu), cid) + sdu
        for i in range(0, len(frame), self._tx_octets):
            self._tx.append((LLID_CONT if i else LLID_START, frame[i:i + self._tx_octets]))

    def _sdu(self, cid: int, sdu: bytes) -> None:
        if not sdu:
            return
        if cid == CID_ATT:
            self._att_pdu(sdu)
        elif cid == CID_SIGNALLING:
            code, ident = sdu[0], sdu[1]
            if code == 0x12:                    # connection parameter update request
                _, high, latency, timeout = struct.unpack_from("<4H", sdu, 4)
                self._send(cid, struct.pack("<BBHH", 0x13, ident, 2, self._update is not None))
                self.update_parameters(high, latency, timeout)
            elif code not in (0x01, 0x13):
                self._send(cid, struct.pack("<BBHH", 0x01, ident, 2, 0))
        elif cid == CID_SECURITY and sdu[0] in (0x01, 0x0B):
            self._send(cid, b"\x05\x05")        # pairing failed: not supported

    # -- attribute protocol
    def _request(self, pdu: bytes, done: Optional[Callable[[bytes], None]]) -> None:
        self._att.append((pdu, done))
        self._pump()

    def _pump(self) -> None:
        while self._att and self._att_wait is None:
            pdu, self._att_wait = self._att.popleft()
            self._send(CID_ATT, pdu)

    def _att_pdu(self, pdu: bytes) -> None:
        op = pdu[0]
        if op in (0x1B, 0x1D):
            handle = struct.unpack_from("<H", pdu, 1)[0]
            if op == 0x1D:
                self._send(CID_ATT, b"\x1e")
            uuid = next((c[0] for _, chars in self.services for c in chars if c[1] == handle), f"#{handle:04x}")
            if self.on_notify is not None:
                self.on_notify(uuid, pdu[3:])
        elif op == 0x02:
            self._send(CID_ATT, struct.pack("<BH", 0x03, self.MTU))
        elif op & 1:                            # a response
            done, self._att_wait = self._att_wait, None
            if done is not None:
                done(pdu)
            self._pump()
        elif not op & 0x40:                     # a request: this end has no attributes
            self._send(CID_ATT, struct.pack("<BBHB", 0x01, op, 1, 0x0A))

    def _mtu_exchanged(self, rsp: bytes) -> None:
        if rsp[0] == 0x03:
            self.mtu = max(23, min(self.MTU, struct.unpack_from("<H", rsp, 1)[0]))
        self._find_services(1)

    def _find_services(self, start: int) -> None:
        def found(rsp):
            end = 0xFFFF
            if rsp[0] == 0x11:
                n = rsp[1]
                for i in range(2, len(rsp) - n + 1, n):
                    first, end = struct.unpack_from("<HH", rsp, i)
                    self._ranges.append((first, end, _uuid(rsp[i + 4:i + n])))
            if end < 0xFFFF:
                self._find_services(end + 1)
            else:
                self._find_characteristics(1)
        self._request(struct.pack("<BHHH", 0x10, start, 0xFFFF, 0x2800), found)

    def _find_characteristics(self, start: int) -> None:
        def found(rsp):
            last = 0xFFFF
            if rsp[0] == 0x09:
                n = rsp[1]
                for i in range(2, len(rsp) - n + 1, n):
                    last, props, value = struct.unpack_from("<HBH", rsp, i)
                    self._chars.append((last, props, value, _uuid(rsp[i + 5:i + n])))
            if last < 0xFFFF:
                self._find_characteristics(last + 1)
            else:
                self._subscribe()
        self._request(struct.pack("<BHHH", 0x08, start, 0xFFFF, 0x2803), found)

    def _subscribe(self) -> None:
        """Look for the client configuration descriptors and switch notifications (or indications) on."""
        self.services = [(uuid, [(c[3], c[2], c[1]) for c in self._chars if first <= c[0] <= end])
                         for first, end, uuid in self._ranges]
        ends = [c[0] - 1 for c in self._chars[1:]] + [0xFFFF]
        for (_, props, value, uuid), end in zip(self._chars, ends):
            if props & (PROP_NOTIFY | PROP_INDICATE) and (self.subscribe is None or uuid in self.subscribe):
                end = min([end] + [r[1] for r in self._ranges if r[0] <= value <= r[1]])
                if end > value:
                    self._find_descriptor(value + 1, end, 1 if props & PROP_NOTIFY else 2)
        # goes out behind everything queued above: a request every server answers
        self._request(struct.pack("<BH", 0x0A, 1), lambda rsp: self._discovered())

    def _find_descriptor(self, start: int, end: int, value: int) -> None:
        def found(rsp):
            if rsp[0] == 0x05:
                n = 4 if rsp[1] == 1 else 18
                for i in range(2, len(rsp) - n + 1, n):
                    if _uuid(rsp[i + 2:i + n]) == "2902":
                        handle = struct.unpack_from("<H", rsp, i)[0]
                        # in front of what is queued: the sequence ends with "ready"
                        self._att.appendleft((struct.pack("<BHH", 0x12, handle, value), lambda rsp: None))
        self._request(struct.pack("<BHH", 0x04, start, end), found)

    def _discovered(self) -> None:
        self.ready = True
        if self.on_ready is not None:
            self.on_ready()
        while self._queue and self.ready:
            uuid, data = self._queue.popleft()
            try:
                self._write(uuid, data)
            except (KeyError, ValueError) as e:
                log.warning("queued write dropped: %s", e)
