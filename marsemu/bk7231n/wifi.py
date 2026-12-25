"""BK7231N Wi-Fi MAC: the registers, key RAM and descriptor DMA the LMAC drives.

The MAC is modelled at the level its driver sees it: queues of transmit
descriptors go out as whole 802.11 frames, received frames fill the receive
descriptor ring, the absolute timers and the state machine raise their
interrupts.  There is no radio below it.  :attr:`WifiMac.air` (see
``wifi_ap``) gets every transmitted frame and answers with frames of its own
through :meth:`WifiMac.deliver`.

Frames on the "air" are not encrypted: they carry the key the descriptor or
the sender selected, and a receiver accepts a protected frame only if its key
RAM holds the same key.
"""
from __future__ import annotations

import logging
import struct
from collections import deque
from typing import Deque, List, Optional, Tuple

from .soc import Icu, Periph

log = logging.getLogger("fc41d.wifi")

FIQ_RX_TIMER, FIQ_RX_MISC, FIQ_RX, FIQ_TX, FIQ_PROT, FIQ_GENERAL = 17, 18, 19, 20, 21, 22

GEN_IDLE, GEN_ABS_TIMER = 1 << 2, 1 << 3
INT_RX_DMA = 1 << 17
INT_MASTER = 1 << 31
TX_INTS = 0x1F << 6
STATE_IDLE, STATE_DOZE, STATE_ACTIVE = 0, 2, 3

CIPHER_NONE, CIPHER_WEP, CIPHER_TKIP, CIPHER_CCMP = 0, 1, 2, 3

# transmit header descriptor
THD_NEXT, THD_NEXT_MPDU, THD_PBD, THD_START, THD_END, THD_POLICY = 0x04, 0x08, 0x0C, 0x10, 0x14, 0x24
THD_MACCTRL2, THD_STATUS = 0x38, 0x3C
TX_DONE, TX_OK, TX_RETRY_LIMIT, TX_BA = 1 << 31, 1 << 23, 1 << 16, 1 << 18
# receive header descriptor
RHD_NEXT, RHD_PBD = 0x04, 0x08
RX_DONE, RX_OK, RX_GROUP, RX_VEC2 = 1 << 14, 1 << 13, 1 << 10, 1
RX_CCMP_OK, RX_CCMP_FAIL, RX_NULL_KEY = 7 << 2, 2 << 2, 4 << 2
RX_KEY_VALID, RX_KEY_SHIFT = 1 << 25, 15

BROADCAST = b"\xff" * 6


class MacPl(Periph):
    """The half of the MAC in the platform clock domain: interrupts, DMA (0xC0008000)."""
    DOZE2, RESET = 0x48, 0x50
    GEN_STATUS, GEN_ACK, GEN_ENABLE = 0x6C, 0x70, 0x74
    INT_STATUS, INT_ACK, INT_ENABLE = 0x78, 0x7C, 0x80
    TIMER_SET, TIMER_CLEAR, TIMER_MASK = 0x84, 0x88, 0x8C
    TSF_LO, TSF_HI, AIRTIME = 0xA4, 0xA8, 0x168
    DMA_SET, DMA_CLEAR, DMA_STATUS = 0x180, 0x184, 0x188
    TX_HEAD, RHD_HEAD, RBD_HEAD = 0x198, 0x1B8, 0x1BC
    TX_CURRENT, RHD_CURRENT, RBD_CURRENT = 0x524, 0x548, 0x54C

    def __init__(self, m, mac: "WifiMac"):
        super().__init__(m, "MACPL", 0xC0008000, 0x1000)
        self.mac = mac

    def read32(self, off):
        mac = self.mac
        if off == self.RESET:
            return 0
        if off == self.GEN_STATUS:
            return mac.gen_status()
        if off == self.INT_STATUS:
            return mac.int_status
        if off in (self.TIMER_SET, self.TIMER_CLEAR):
            return mac.timer_events
        if off == self.TSF_LO:
            return mac.tsf() & 0xFFFFFFFF
        if off == self.TSF_HI:
            return mac.tsf() >> 32 & 0xFFFFFFFF
        if off == self.AIRTIME:                 # computed at once
            return 1 << 30 | mac.airtime_us(self.r(0x160) & 0xFFFFF)
        if off == self.DMA_STATUS:
            return mac.dma_state()
        if self.TX_CURRENT <= off < self.TX_CURRENT + 20:
            return mac.tx_current[(off - self.TX_CURRENT) // 4]
        if off == self.RHD_CURRENT:
            return mac.rhd
        if off == self.RBD_CURRENT:
            return mac.rbd
        if off in (self.DMA_SET, self.DMA_CLEAR, self.GEN_ACK, self.INT_ACK):
            return 0
        return self.r(off)

    def write32(self, off, v):
        mac = self.mac
        if off == self.RESET:
            if v & 1:
                mac.soft_reset()
        elif off == self.GEN_ACK:
            mac.gen_events &= ~v
            mac.update()
        elif off == self.INT_ACK:
            mac.int_status &= ~v
            mac.update()
        elif off == self.INT_STATUS:            # writing it sets events
            mac.int_status |= v
            mac.update()
        elif off == self.GEN_STATUS:
            mac.gen_events |= v & ~GEN_ABS_TIMER
            mac.update()
        elif off == self.TIMER_SET:
            mac.timer_events |= v
            mac.update()
        elif off == self.TIMER_CLEAR:
            mac.timer_events &= ~v
            mac.update()
        elif off == self.TSF_LO:
            mac.set_tsf(mac.tsf() & ~0xFFFFFFFF | v)
        elif off == self.TSF_HI:
            mac.set_tsf(mac.tsf() & 0xFFFFFFFF | v << 32)
        elif off == self.DMA_SET:
            mac.dma_control(v)
        elif off == self.DMA_CLEAR:
            mac.halted &= ~(v >> 15 & 0x1F)
            for q in range(5):
                mac.kick(q)
        else:
            self.regs[off] = v
            if off in (self.GEN_ENABLE, self.INT_ENABLE, self.TIMER_MASK):
                mac.update()


class MacCore(Periph):
    """The half in the MAC core clock domain: addresses, state, keys, timers (0xC0000000)."""
    ADDR_LO, ADDR_HI, BSSID_LO, BSSID_HI = 0x10, 0x14, 0x20, 0x24
    STATE, CTRL1, RX_CTRL = 0x38, 0x4C, 0x60
    KEY, KEY_ADDR, KEY_ADDR_HI, KEY_CTRL = 0xAC, 0xBC, 0xC0, 0xC4
    COUNT1, COUNT2, COUNT2_HI, ABS_TIMER = 0x11C, 0x120, 0x124, 0x128

    def __init__(self, m, mac: "WifiMac"):
        super().__init__(m, "MACCORE", 0xC0000000, 0x1000, reset={0x04: 0x000055FB, 0x08: 0x00000A05})
        self.mac = mac

    def read32(self, off):
        mac = self.mac
        if off == self.COUNT2 or off == self.COUNT1:
            return mac.time() & 0xFFFFFFFF
        if off == self.COUNT2_HI:
            return mac.time() >> 32 & 0xFFFF
        if off == self.STATE:
            return mac.state << 4 | mac.state
        return self.r(off)

    def write32(self, off, v):
        mac = self.mac
        if off == self.STATE:
            mac.set_state(v >> 4 & 0xF)
        elif off == self.KEY_CTRL:
            mac.key_command(v)
        else:
            self.regs[off] = v
            if self.ABS_TIMER <= off < self.ABS_TIMER + 40:
                mac.arm((off - self.ABS_TIMER) // 4, v)
            elif off == self.CTRL1 and v & 0x2000:
                mac.keys = [None] * 64
                self.regs[off] = v & ~0x3000


class WifiMac:
    def __init__(self, m, icu: Icu):
        self.m = m
        self.icu = icu
        #: what the station talks to: ``air.transmit(mac, frame, key) -> acknowledged``
        self.air = None
        self.pl = m.bus.attach(MacPl(m, self))
        self.core = m.bus.attach(MacCore(m, self))
        self.frames_sent = self.frames_received = self.frames_missed = 0
        self._timers = [None] * 10
        m.reset_hooks.append(self.reset)
        self.reset()

    def reset(self) -> None:
        self.keys: List[Optional[Tuple[bytes, int, bytes]]] = [None] * 64
        self.gen_events = self.int_status = self.timer_events = 0
        self.tsf_offset = 0
        for i, ev in enumerate(self._timers):
            if ev is not None:
                ev.cancel()
            self._timers[i] = None
        self.state = STATE_IDLE
        self._reset_dma()

    def _reset_dma(self) -> None:
        self.tx_current = [0] * 5
        self.tx_pending: List[int] = [0] * 5        # descriptor to send next
        self.tx_busy = [False] * 5
        self.halted = 0
        self.epoch = getattr(self, "epoch", 0) + 1
        self.rhd = self.rbd = 0
        self.rhd_used = self.rbd_used = True        # the current one is done, its successor unknown
        self.rx_queue: Deque[Tuple[float, bytes, Optional[bytes], int]] = deque()
        self.rx_event = None

    def soft_reset(self) -> None:
        self._reset_dma()
        self.state = STATE_IDLE
        self.gen_events = self.int_status = 0
        self.update()

    # ------------------------------------------------------------------ time
    def time(self) -> int:
        """The free-running microsecond counter."""
        m = self.m
        return m.now * 1_000_000 // m.clock.hz

    def tsf(self) -> int:
        return self.time() + self.tsf_offset & 0xFFFFFFFFFFFFFFFF

    def set_tsf(self, v: int) -> None:
        self.tsf_offset = v - self.time()

    def arm(self, i: int, when: int) -> None:
        if self._timers[i] is not None:
            self._timers[i].cancel()
        dt = when - self.time() & 0xFFFFFFFF
        if dt >= 1 << 31:
            # already past: the counter matches again in over an hour.  A timer that
            # is a hair late (the firmware took an interrupt meanwhile) still fires.
            if dt < (1 << 32) - 10_000:
                self._timers[i] = None
                return
            dt = 0

        def fire():
            self._timers[i] = None
            self.timer_events |= 1 << i
            self.update()
        self._timers[i] = self.pl.after_us(dt + 1, fire, f"mac-timer{i}")

    @staticmethod
    def airtime_us(n: int) -> int:
        return 60 + n * 8 // 24

    # ------------------------------------------------------------ interrupts
    def gen_status(self) -> int:
        return self.gen_events | (GEN_ABS_TIMER if self.timer_events & self.pl.r(MacPl.TIMER_MASK) else 0)

    def update(self) -> None:
        pl = self.pl
        gen_en, int_en = pl.r(MacPl.GEN_ENABLE), pl.r(MacPl.INT_ENABLE)
        self.icu.set(FIQ_GENERAL, bool(gen_en & INT_MASTER and self.gen_status() & gen_en & ~INT_MASTER))
        act = self.int_status & int_en if int_en & INT_MASTER else 0
        self.icu.set(FIQ_TX, bool(act & TX_INTS))
        self.icu.set(FIQ_RX, bool(act & INT_RX_DMA))

    def set_state(self, state: int) -> None:
        if state == STATE_IDLE and self.state != STATE_IDLE:
            self.gen_events |= GEN_IDLE
        self.state = state
        self.update()
        if state == STATE_ACTIVE:
            for q in range(5):
                self.kick(q)
            self._pump_rx()

    # -------------------------------------------------------------- key RAM
    def key_command(self, v: int) -> None:
        core = self.core
        i = v >> 16 & 0x3F
        addr = struct.pack("<IH", core.r(core.KEY_ADDR), core.r(core.KEY_ADDR_HI) & 0xFFFF)
        if v & 1 << 30:                         # write
            key = struct.pack("<4I", *(core.r(core.KEY + 4 * k) for k in range(4)))
            self.keys[i] = (addr, v >> 8 & 7, key)
        elif v & 1 << 31:                       # read
            a, cipher, key = self.keys[i] or (BROADCAST, 0, bytes(16))
            v = v & ~0x700 | cipher << 8
            for k, w in enumerate(struct.unpack("<4I", key)):
                core.regs[core.KEY + 4 * k] = w
            core.regs[core.KEY_ADDR], core.regs[core.KEY_ADDR_HI] = struct.unpack("<IH", a)
        elif v & 1 << 29:                       # search
            i = self.find_station(addr)
            v = v & ~(0x3FF << 16 | 1 << 28) | (1 << 28 if i is None else i << 16)
        core.regs[core.KEY_CTRL] = v & ~(7 << 29)

    def find_station(self, addr: bytes) -> Optional[int]:
        for i in range(24, 64):
            e = self.keys[i]
            if e and e[0] == addr:
                return i
        return None

    # -------------------------------------------------------------- transmit
    # hardware queues: 0-3 the access categories, 4 beacons
    @staticmethod
    def _bit(q: int) -> int:                    # position in the DMA registers
        return 0 if q == 4 else q + 1

    def dma_control(self, v: int) -> None:
        m = self.m
        for q in range(5):
            b = self._bit(q)
            if v >> 15 & 1 << b:
                self.halted |= 1 << b
            if v & 1 << 8 + b:                  # new head
                self.tx_pending[q] = self.pl.r(MacPl.TX_HEAD + 4 * b)
                self.tx_current[b] = self.tx_pending[q]
                self.kick(q)
            elif v & 1 << b:                    # new tail: the last descriptor got a successor
                if not self.tx_pending[q] and self.tx_current[b]:
                    self.tx_pending[q] = m.r32(self.tx_current[b] + THD_NEXT)
                self.kick(q)
        if v & 1 << 26:
            self.rhd, self.rhd_used = self.pl.r(MacPl.RHD_HEAD), False
        if v & 1 << 27:
            self.rbd, self.rbd_used = self.pl.r(MacPl.RBD_HEAD), False
        if v & 0xF << 24:
            self._pump_rx()

    def dma_state(self) -> int:
        return sum(2 << 4 * self._bit(q) for q in range(5) if self.tx_busy[q])

    def kick(self, q: int) -> None:
        thd = self.tx_pending[q]
        if self.tx_busy[q] or not thd or self.halted >> self._bit(q) & 1 or self.state != STATE_ACTIVE:
            return
        self.tx_busy[q] = True
        self.tx_pending[q] = 0
        self.tx_current[self._bit(q)] = thd
        frame = self._gather(thd)
        epoch = self.epoch
        self.pl.after_us(50 + self.airtime_us(len(frame)), lambda: epoch == self.epoch and self._sent(q, thd, frame),
                         "mac-tx")

    def _gather(self, thd: int) -> bytes:
        """The frame a header descriptor describes: its own buffer, then the payload descriptors'."""
        m = self.m
        out = bytearray()
        start, end = struct.unpack("<II", m.read(thd + THD_START, 8))
        if start and end >= start:
            out += m.read(start, end - start + 1)
        pbd = m.r32(thd + THD_PBD)
        while pbd and len(out) < 4096:
            _, nxt, start, end, ctl = struct.unpack("<5I", m.read(pbd, 20))
            if start and end >= start:
                out += m.read(start, end - start + 1)
            m.w32(pbd + 0x10, ctl | 1 << 31)
            pbd = nxt
        return bytes(out)

    def _sent(self, q: int, thd: int, frame: bytes) -> None:
        m = self.m
        self.tx_busy[q] = False
        self.frames_sent += 1
        key = None
        if len(frame) >= 24 and frame[1] & 0x40:
            policy = m.r32(thd + THD_POLICY)
            entry = self.keys[m.r32(policy + 0x0C) & 0x3F] if policy else None
            key = entry[2] if entry and entry[1] == CIPHER_CCMP else b""
        acked = True
        if self.air is not None and len(frame) >= 10:
            acked = self.air.transmit(self, frame, key)
        elif len(frame) >= 10:
            acked = bool(frame[4] & 1)
        m.w32(thd + THD_STATUS, TX_DONE | (TX_OK if acked else TX_RETRY_LIMIT))
        self.int_status |= 1 << q + 6
        self.tx_pending[q] = self.tx_pending[q] or m.r32(thd + THD_NEXT)
        self.update()
        self.kick(q)

    # --------------------------------------------------------------- receive
    def deliver(self, frame: bytes, key: Optional[bytes] = None, rssi: int = -45, delay_us: float = 0) -> None:
        """A frame for the station: queued, received once it is listening.

        ``key`` is the CCMP key of a protected frame (whose header is followed by the
        8-byte CCMP header, as on the air, but whose body is not encrypted)."""
        now = self.time() / 1e6
        if frame[0] == 0x80 and (self.state != STATE_ACTIVE or not self.rhd):
            return                              # nobody repeats a beacon
        while self.rx_queue and now - self.rx_queue[0][0] > 2.0:
            self.rx_queue.popleft()
            self.frames_missed += 1
        self.rx_queue.append((now, bytes(frame), key, rssi))
        if self.rx_event is None:
            self._schedule_rx(delay_us)

    def _schedule_rx(self, extra: float = 0) -> None:
        def go():
            self.rx_event = None
            self._pump_rx()
        self.rx_event = self.pl.after_us(extra + 30 + self.airtime_us(len(self.rx_queue[0][1])), go, "mac-rx")

    def _pump_rx(self) -> None:
        if self.rx_event is not None or not self.rx_queue or self.state != STATE_ACTIVE:
            return
        _, frame, key, rssi = self.rx_queue[0]
        if not self._wanted(frame) or self._store(frame, key, rssi):
            self.rx_queue.popleft()
            if self.rx_queue:
                self._schedule_rx()

    def _wanted(self, frame: bytes) -> bool:
        core = self.core
        ctl = core.r(core.RX_CTRL)
        me = struct.pack("<IH", core.r(core.ADDR_LO), core.r(core.ADDR_HI) & 0xFFFF)
        ra = frame[4:10]
        kind, sub = frame[0] >> 2 & 3, frame[0] >> 4
        if ra[0] & 1:
            if not ctl & (0x08 if ra == BROADCAST else 0x04):
                return False
        elif ra != me and not ctl & 0x40:
            return False
        if kind == 0:
            return bool(ctl & {8: 0x2400, 5: 0x200, 4: 0x100}.get(sub, 0x8000))
        if kind == 2:
            return bool(ctl & (0x04000000 if sub & 8 else 0x01000000))
        return True

    def _advance(self) -> bool:
        """Step to usable descriptors; the hardware stays on the last one until it gets a successor."""
        m = self.m
        if self.rhd and self.rhd_used:
            nxt = m.r32(self.rhd + RHD_NEXT)
            if nxt:
                self.rhd, self.rhd_used = nxt, False
        if self.rbd and self.rbd_used:
            nxt = m.r32(self.rbd + 4)
            if nxt:
                self.rbd, self.rbd_used = nxt, False
        return bool(self.rhd and self.rbd) and not self.rhd_used and not self.rbd_used

    def _store(self, frame: bytes, key: Optional[bytes], rssi: int) -> bool:
        m = self.m
        if not self._advance():
            return False
        # enough payload buffers for the whole frame?
        need, bufs, pbd = len(frame), [], self.rbd
        while need > 0:
            if not pbd:
                return False
            _, nxt, start, end = struct.unpack("<4I", m.read(pbd, 16))
            n = min(need, end - start + 1)
            bufs.append((pbd, start, n))
            need -= n
            pbd = nxt
        at = 0
        for i, (pbd, start, n) in enumerate(bufs):
            m.write(start, frame[at:at + n])
            m.write(pbd + 0x10, struct.pack("<H", 2 | (i == len(bufs) - 1)))
            at += n
        rhd = self.rhd
        status = RX_DONE | RX_OK | RX_VEC2
        if frame[4] & 1:
            status |= RX_GROUP
        sta = self.find_station(frame[10:16])
        if sta is not None:
            status |= RX_KEY_VALID | sta << RX_KEY_SHIFT
        if frame[1] & 0x40:
            status |= self._decrypt_status(frame, key, sta)
        core = self.core
        if frame[0] == 0x80 and frame[16:22] == struct.pack("<IH", core.r(core.BSSID_LO), core.r(core.BSSID_HI) & 0xFFFF) \
                and not core.r(core.CTRL1) & 1 << 25:
            self.set_tsf(struct.unpack_from("<Q", frame, 24)[0] + self.airtime_us(len(frame)))
        tsf = self.tsf()
        n = len(frame)
        m.w32(rhd + RHD_PBD, bufs[0][0])
        m.write(rhd + 0x1C, struct.pack("<HH2I6I", n, 0, tsf & 0xFFFFFFFF, tsf >> 32, n | 0xC << 12, 0,
                                        (rssi & 0xFF) * 0x01010101, 0, 0, 0))
        m.w32(rhd + 0x40, status)
        self.rhd_used = self.rbd_used = True
        self.rbd = bufs[-1][0]
        self._advance()
        self.frames_received += 1
        self.int_status |= INT_RX_DMA
        self.update()
        return True

    def _decrypt_status(self, frame: bytes, key: Optional[bytes], sta: Optional[int]) -> int:
        entry = None
        if frame[4] & 1:                        # group key: by key ID, per virtual interface
            hdr = 26 if frame[0] & 0x80 else 24
            kid = frame[hdr + 3] >> 6
            for vif in range(6):
                e = self.keys[4 * vif + kid]
                if e and e[2] == key:
                    entry = e
                    break
                entry = entry or e
        elif sta is not None:
            entry = self.keys[sta]
        if entry is None or entry[1] == CIPHER_NONE:
            return RX_NULL_KEY
        return RX_CCMP_OK if key is not None and entry[2] == key else RX_CCMP_FAIL
