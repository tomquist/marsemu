"""Venus E Mini: the real control firmware with the inverter and DC/DC boards
(models, or their own firmware) and a battery model.

The Mini (VNSEMINI-0) has three boards.  The control board ("PMU", N32G45x
running uC/OS-III, FC41D on USART2) runs the Wi-Fi/MQTT/BLE side, the meter
poll, the battery management (SOC, protections) and the operating modes; it
talks to the other two over UARTs, not CAN:

=========  ======  ======  ======  ===========================================
board      addr    UART    baud    here
=========  ======  ======  ======  ===========================================
control    0x80    -       -       real firmware (``venus-mini`` profile)
inverter   0x81    UART4   19200   :class:`MiniInverter`, its protocol and
                                   regulator, or :class:`FirmwareInverter`
DC/DC      0x82    UART5   115200  :class:`MiniDcdc`, the battery side: cell
                                   voltages, current, temperatures, or
                                   :class:`FirmwareDcdc`
=========  ======  ======  ======  ===========================================

With both boards' images (``micro``, ``dcdc``) they run their firmware on
:mod:`~marsemu.plant.miniboards`, at 0.1 to 0.2x real time; the protocol models
run at 1.2x.

(Baud rates from the firmware's BRR with APB1 at 36 MHz, HCLK/4.)

The battery is two LFP cells in series (3.2 V, 314 Ah, 2009 Wh: the
firmware's rated capacity); the DC/DC boosts it to the inverter's DC bus.

Frames (both links)::

    aa | src | dst | length (2 bytes, big endian, whole frame) | cmd | payload | CRC-16/MODBUS (little endian)

Payload fields are big endian.  The control polls; a board answers with the
same command.  What is known, from the control firmware's request builders
and reply handlers (Control 309) and the inverter firmware (Micro 270):

Inverter (0x81)

* ``0x01`` status, 80 bytes: word 0 grid state (``gs``), words 2..13 six
  32-bit fault and warning bitfields (``e1``..``e6``; Micro 270 keeps them at
  ``0x20001428``..``0x2000143c`` and never sets ``e1`` or ``e5``; the model
  reports no faults), word 16 firmware version (``inv``),
  word 38 a state the control watches, word 39 device state (``dev_sta``:
  0 standby, 1 charging, 2 discharging).
* ``0x02`` realtime, 82 bytes: word 0 grid frequency (0.01 Hz), word 1 grid
  voltage (0.1 V) - the control counts the grid as present above 40 Hz and
  80 V -, word 3 AC power (W, + = into the grid; ``gp``), words 10/11 the same
  as a 32-bit value (``ig``), word 14 backup-socket power (``lp``).
* ``0x40``..``0x46`` read and ``0x60``..``0x66`` write the inverter's
  parameter blocks (68, 52, 116, 94, 102, 60 bytes); a write is answered with
  the block as stored.  Block 0x40 words 4..6 are ``cd=54``'s values: Micro
  270 stores the first two and does not use them, and takes the third as
  the power to return to when its over-frequency derating ends (LFSM-O: from
  50.2 Hz, tripping at 52 and 48 Hz, ``0x08018884``) - not modelled, the
  emulated grid stays at 50 Hz.  Block 0x40 word 31 (``gps``, ``cd=57``'s first
  value) sets the inverter's discharge limit, 0 = 800 W and 1 = 1250 W (the
  app calls it 1500 W); block 0x41 word 3 (``ogpc``, ``cd=57``'s second
  value) its grid-charge limit, 0 = 1250 W and 1 = 800 W (Micro 270,
  ``0x08011e30``).
* ``0x21`` (20 bytes, every 0.6 s): word 0 the grid power the battery is to
  cover (W, + = import, the meter's reading on the battery's phase), word 9
  1 while the meter reading is valid.
* ``0x72`` (16 bytes): word 0 mode, word 1 power.  Mode 0: the inverter
  regulates the grid power of ``0x21`` itself (self-consumption); mode 1:
  charge at the power; mode 2: discharge at the power (phase detection,
  backup/UPS mode, the forced charge below 5 % SOC, schedules).
* ``0x70``/``0x71``: settings, answered with 4/10 bytes.

DC/DC (0x82)

* ``0x80`` realtime, 40 bytes: +0x02 pack voltage (u32, mV), +0x06/+0x0a pack
  current (i32, mA, + = charging; a coarse and a fine sensor, the control uses
  the fine one below 70 A), +0x0e/+0x10 the two cell voltages (mV),
  +0x12/+0x14 the two cell temperatures, +0x1a..+0x1e board temperatures
  (0.1 degC), +0x24 firmware version (``dcdc``).
* ``0x81``/``0x91`` read/write a 68-byte parameter block (current-sensor
  zero calibration among others).
* ``0x90`` (12 bytes): word 0 converter on, word 1 discharge allowed (cleared
  below the depth of discharge, when word 5 is set), word 2 charge allowed,
  word 3 the charge power limit (W; the lower of a temperature derating and a
  pack-voltage taper, 1500 W at 6.9 V falling linearly towards 0 at 7.2 V,
  300 W at least; control ``0x080168f4``), word 4 the discharge power limit
  (1500 W).

The inverter's self-consumption regulator follows Micro 270
(``0x080180fc``): discharging, its power grows by half the grid import per
reading and stops at 0 and at the feed-in limit; charging, the charge power
grows by half the export.  It turns to charging when it sits at its floor with
more than 15 W exported for three readings, and back when the charge power is
0 with more than 20 W imported for three readings.
"""
from __future__ import annotations

import logging
import os
import struct
from dataclasses import dataclass
from typing import Callable, Dict, List, Optional

from ..periph.n32g45x import UartDevice
from .battery import LfpPack
from .cosim import CoSim
from .protection import TripFaults
from .venus3 import PowerStage

log = logging.getLogger(__name__)

SYNC = 0xAA
CONTROL, INVERTER, DCDC = 0x80, 0x81, 0x82
#: board -> the control's UART it hangs on
UART_OF = {INVERTER: "UART4", DCDC: "UART5"}
#: the board's answer follows the request after this long (ms)
REPLY_DELAY_MS = 3.0

#: reply payload lengths the control's handlers read
INV_STATUS_LEN, INV_REALTIME_LEN = 80, 82
INV_BLOCKS = {0x40: 68, 0x41: 52, 0x43: 116, 0x44: 94, 0x45: 102, 0x46: 60}
DCDC_REALTIME_LEN, DCDC_PARAMS_LEN = 40, 68

INVERTER_VERSION = 270      # Micro 270
DCDC_VERSION = 268          # the DC/DC version offered with Micro 270
#: the battery: two LFP cells of 314 Ah in series
CELLS, CAPACITY_AH = 2, 314.0
CELL_R_OHM = 0.00025
#: the cells' rise at the end of charge (see Cell.charge_knee_v)
CELL_CHARGE_KNEE_V = 0.25


def crc16(data: bytes) -> int:
    """CRC-16/MODBUS (poly 0xA001 reflected, init 0xFFFF)."""
    crc = 0xFFFF
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = (crc >> 1) ^ 0xA001 if crc & 1 else crc >> 1
    return crc


def frame(src: int, dst: int, cmd: int, payload: bytes = b"") -> bytes:
    body = bytes([SYNC, src, dst]) + struct.pack(">H", 8 + len(payload)) + bytes([cmd]) + payload
    return body + struct.pack("<H", crc16(body))


class FrameParser:
    """Splits a byte stream into checked frames ``(src, dst, cmd, payload)``."""

    MAX = 1100

    def __init__(self):
        self.buf = bytearray()
        self.bad = 0

    def feed(self, data: bytes):
        buf = self.buf
        buf.extend(data)
        while True:
            i = buf.find(bytes([SYNC]))
            if i < 0:
                buf.clear()
                return
            del buf[:i]
            if len(buf) < 5:
                return
            n = struct.unpack_from(">H", buf, 3)[0]
            if not 8 <= n <= self.MAX:
                del buf[0]
                continue
            if len(buf) < n:
                return
            f = bytes(buf[:n])
            if crc16(f[:-2]) != struct.unpack_from("<H", f, n - 2)[0]:
                self.bad += 1
                del buf[0]
                continue
            del buf[:n]
            yield f[1], f[2], f[5], f[6:-2]


#: The control's resting-voltage tables (Control 309, at 0x08030656): the mean
#: cell voltage (mV) at 100, 99, ..., 0 % SOC, at 0, 20 and 30 degC.  The
#: control picks or interpolates them by its hottest cell's temperature and
#: estimates its starting SOC from them; the Mini's cells take them as their
#: open-circuit voltage, so that estimate matches the pack's SOC.  Copied from
#: the firmware with the maintainer's permission.
MINI_OCV_TEMPS = (0.0, 20.0, 30.0)
MINI_OCV_MV = (
    (3380, 3334, 3333, 3332, 3331, 3330, 3330, 3329, 3328, 3327, 3326, 3325, 3324, 3323, 3322, 3322, 3321, 3320, 3319,
     3318, 3317, 3316, 3315, 3314, 3314, 3313, 3312, 3311, 3310, 3309, 3308, 3307, 3306, 3305, 3305, 3304, 3303, 3302,
     3301, 3300, 3299, 3298, 3297, 3297, 3296, 3295, 3294, 3293, 3292, 3291, 3290, 3289, 3289, 3288, 3287, 3286, 3285,
     3284, 3283, 3282, 3281, 3281, 3280, 3279, 3278, 3277, 3274, 3272, 3269, 3267, 3264, 3261, 3259, 3256, 3253, 3249,
     3246, 3243, 3239, 3235, 3231, 3227, 3223, 3219, 3215, 3210, 3205, 3200, 3195, 3190, 3184, 3178, 3172, 3166, 3160,
     3150, 3108, 3060, 2992, 2897, 2787),
    (3380, 3334, 3333, 3333, 3332, 3331, 3330, 3330, 3329, 3328, 3327, 3327, 3326, 3325, 3324, 3324, 3323, 3322, 3321,
     3321, 3320, 3319, 3318, 3318, 3317, 3316, 3315, 3315, 3314, 3313, 3312, 3312, 3311, 3310, 3309, 3309, 3308, 3307,
     3306, 3306, 3305, 3304, 3303, 3303, 3302, 3301, 3300, 3300, 3299, 3298, 3297, 3297, 3296, 3295, 3294, 3294, 3293,
     3292, 3291, 3291, 3290, 3289, 3288, 3288, 3287, 3286, 3285, 3283, 3280, 3278, 3275, 3272, 3269, 3266, 3262, 3259,
     3255, 3251, 3248, 3244, 3240, 3235, 3231, 3227, 3223, 3219, 3215, 3211, 3207, 3203, 3199, 3195, 3191, 3188, 3184,
     3178, 3139, 3095, 3032, 2948, 2838),
    (3360, 3333, 3332, 3332, 3331, 3330, 3330, 3329, 3328, 3328, 3327, 3326, 3325, 3325, 3324, 3323, 3323, 3322, 3321,
     3321, 3320, 3319, 3319, 3318, 3317, 3317, 3316, 3315, 3314, 3314, 3313, 3312, 3312, 3311, 3310, 3310, 3309, 3308,
     3308, 3307, 3306, 3305, 3305, 3304, 3303, 3303, 3302, 3301, 3301, 3300, 3299, 3299, 3298, 3297, 3297, 3296, 3295,
     3294, 3294, 3293, 3292, 3292, 3291, 3290, 3290, 3289, 3287, 3285, 3283, 3280, 3277, 3274, 3271, 3267, 3264, 3260,
     3256, 3252, 3248, 3244, 3240, 3236, 3232, 3228, 3228, 3219, 3215, 3211, 3207, 3203, 3200, 3196, 3192, 3189, 3186,
     3180, 3141, 3097, 3035, 2950, 2840),
)


def mini_ocv(soc: float, temp_c: float) -> float:
    """Open-circuit voltage (V) of a Mini cell at ``soc`` (0..1) and ``temp_c``,
    from :data:`MINI_OCV_MV`: linear in SOC between the 1 % points and in
    temperature between the tables (held at the 0 and 30 degC ones outside)."""
    t = min(MINI_OCV_TEMPS[-1], max(MINI_OCV_TEMPS[0], temp_c))
    k = 1 if t <= MINI_OCV_TEMPS[1] else 2
    t0, t1 = MINI_OCV_TEMPS[k - 1], MINI_OCV_TEMPS[k]
    w = (t - t0) / (t1 - t0)
    x = (1.0 - min(1.0, max(0.0, soc))) * 100.0        # table index: 0 = 100 %
    i = min(99, int(x))
    f = x - i

    def at(row):
        return row[i] + (row[i + 1] - row[i]) * f
    return ((1 - w) * at(MINI_OCV_MV[k - 1]) + w * at(MINI_OCV_MV[k])) / 1000.0


def mini_stage(ambient_c: float = 25.0) -> PowerStage:
    """Power-stage dynamics of the Mini (estimates: 800 W slew, 2 s grid
    connect, about 6 % conversion losses at full power through the DC/DC
    from 6.4 V)."""
    return PowerStage(slew_w_per_s=800.0, start_delay_s=2.0, loss_fixed_w=10.0, loss_quadratic=4e-5,
                      standby_w=4.0, ambient_c=ambient_c)


def ntc_raw(temp_c: float) -> int:
    """The cell temperature reading the control converts to ``temp_c``: its
    conversion (Control 309, ``0x0802272c``) is the identity up to 30.0 degC
    and 0.9 x raw + 30 above (0.1 degC).  Below 0 degC it is taken to stay the
    identity (the field is signed; only 0..409.5 was measured)."""
    t10 = temp_c * 10.0
    return int(round(t10 if t10 <= 300 else (t10 - 30) / 0.9))


class MiniBoard(UartDevice):
    """A board on one of the control's UARTs: answers the control's requests."""

    addr = 0
    name = "board"

    def __init__(self, emu):
        self.emu = emu
        self.parser = FrameParser()
        #: (time, cmd, payload hex) of the last requests
        self.log: List[tuple] = []
        self.requests: Dict[int, int] = {}
        u = emu.machine.bus.get(UART_OF[self.addr])
        u.device = self
        self.attach(u)
        emu.taps.pop(u.name, None)

    def on_tx(self, data: bytes) -> None:
        for src, dst, cmd, payload in self.parser.feed(data):
            if src != CONTROL or dst != self.addr:
                continue
            self.requests[cmd] = self.requests.get(cmd, 0) + 1
            self.log.append((round(self.emu.time, 3), cmd, payload.hex()))
            if len(self.log) > 500:
                del self.log[:250]
            reply = self.handle(cmd, payload)
            if reply is not None:
                f = frame(self.addr, CONTROL, cmd, reply)
                self.emu.machine.clock.after_ms(REPLY_DELAY_MS, lambda f=f: self.uart.inject(f), f"{self.name}-reply")

    def handle(self, cmd: int, payload: bytes) -> Optional[bytes]:
        raise NotImplementedError


@dataclass
class MiniLimits:
    """Inverter limits (W)."""

    #: grid-charge limits by ``ogpc`` (block 0x41 word 3): 0 -> 1250 W, 1 -> 800 W
    charge_w: tuple = (1250.0, 800.0)
    #: discharge (feed-in) limits by ``gps`` (block 0x40 word 31): 0 -> 800 W, 1 -> 1250 W
    feed_in_w: tuple = (800.0, 1250.0)


class MiniInverter(MiniBoard):
    """The inverter board: its protocol, regulator and power stage."""

    addr = INVERTER
    name = "inverter"

    def __init__(self, emu, sim: CoSim, stage: Optional[PowerStage] = None, limits: Optional[MiniLimits] = None,
                 version: int = INVERTER_VERSION):
        super().__init__(emu)
        self.sim = sim
        self.stage = stage or mini_stage()
        self.limits = limits or MiniLimits()
        self.version = version
        self.blocks: Dict[int, bytearray] = {c: bytearray(n) for c, n in INV_BLOCKS.items()}
        self.mode = 0
        self.mode_power = 0
        self.grid_import = 0         # from 0x21 word 0
        self.meter_ok = False        # 0x21 word 9
        self.mode_seen = False
        # regulator (Micro 270): discharging state with a power that may dip to -20 W
        self.charging_state = False
        self.discharge_ref = -20.0
        self.charge_ref = 0.0
        self._switch = 0
        # power stage
        self.reference = 0.0         # + = into the grid
        self.ac_power = 0.0
        self.dc_power = 0.0          # + = into the battery
        self.connected = False
        self._connect_at: Optional[float] = None
        #: whether the battery side takes part, for a power (W, + = discharge)
        self.enabled: Callable[[float], bool] = lambda w: True
        #: whether the battery side can carry a power at all (its switches and cells)
        self.conducts: Callable[[float], bool] = lambda w: True
        #: the battery side's power limits, applied to the target (W, + = discharge)
        self.dc_limit: Callable[[float], float] = lambda w: w
        self.temp_c = self.stage.ambient_c
        self.on_reference: List[Callable[[float, float], None]] = []

    # ------------------------------------------------------------- protocol
    def feed_in_limit(self) -> float:
        gps = struct.unpack_from(">H", self.blocks[0x40], 62)[0]
        return self.limits.feed_in_w[1 if gps == 1 else 0]

    def charge_limit(self) -> float:
        ogpc = struct.unpack_from(">H", self.blocks[0x41], 6)[0]
        return self.limits.charge_w[1 if ogpc == 1 else 0]

    def handle(self, cmd: int, p: bytes) -> Optional[bytes]:
        if cmd == 0x01:
            return self.status()
        if cmd == 0x02:
            return self.realtime()
        if cmd in INV_BLOCKS:
            return bytes(self.blocks[cmd])
        if cmd - 0x20 in INV_BLOCKS:
            blk = self.blocks[cmd - 0x20]
            blk[:] = p[:len(blk)].ljust(len(blk), b"\0")
            return bytes(blk)
        if cmd == 0x21:
            w = struct.unpack(">10h", p[:20].ljust(20, b"\0"))
            self.grid_import, self.meter_ok = w[0], bool(w[9])
            if not self.meter_ok:
                # no valid reading: Micro 270 drops to idle, in its charging state at 0 W
                self.charging_state, self.charge_ref, self.discharge_ref, self._switch = True, 0.0, -20.0, 0
            self._regulate()
            return b""
        if cmd == 0x72:
            self.mode, self.mode_power = struct.unpack(">HH", p[:4].ljust(4, b"\0"))
            self.mode_seen = True
            return p[:14].ljust(14, b"\0")
        if cmd == 0x70:
            return p[:4].ljust(4, b"\0")
        if cmd == 0x71:
            return p[:10].ljust(10, b"\0")
        return None                       # 0xa0..0xa3, 0xb0: firmware update, not modelled

    def _regulate(self) -> None:
        """One step of the self-consumption regulator per meter reading."""
        if self.mode != 0 or not self.meter_ok:
            return
        g = self.grid_import
        if self.charging_state:
            self.charge_ref = max(0.0, min(self.charge_limit(), self.charge_ref - g / 2))
            self._switch = self._switch + 1 if (self.charge_ref == 0 and g > 20) else 0
            if self._switch >= 3:
                self.charging_state, self._switch, self.discharge_ref = False, 0, -20.0
        else:
            self.discharge_ref = max(-20.0, min(self.feed_in_limit(), self.discharge_ref + g / 2 - 2))
            self._switch = self._switch + 1 if (self.discharge_ref == -20 and g < -15) else 0
            if self._switch >= 3:
                self.charging_state, self._switch, self.charge_ref = True, 0, 0.0

    def target(self) -> float:
        if self.mode == 1:
            ref = -min(float(self.mode_power), self.charge_limit())
        elif self.mode == 2:
            ref = min(float(self.mode_power), self.feed_in_limit())
        elif self.meter_ok:
            ref = -self.charge_ref if self.charging_state else self.discharge_ref
        else:
            ref = 0.0
        return ref

    # ------------------------------------------------------------- dynamics
    def step(self, now: float, dt: float) -> None:
        st = self.stage
        target = self.target()
        target = self.dc_limit(target) if self.enabled(target) else 0.0
        if target != self.reference:
            for cb in self.on_reference:
                cb(self.target(), target)
        self.reference = target
        if abs(target) < st.deadband_w:
            target = 0.0
        if target != 0.0 and not self.connected:
            if self._connect_at is None:
                self._connect_at = now + st.start_delay_s
            if now >= self._connect_at:
                self.connected, self._connect_at = True, None
        elif target == 0.0:
            self._connect_at = None
        goal = target if self.connected else 0.0
        step = st.slew_w_per_s * dt
        self.ac_power += max(-step, min(step, goal - self.ac_power))
        if not self.conducts(self.ac_power):          # no battery behind it: the power ends at once
            self.ac_power, self.connected, self._connect_at = 0.0, False, None
        losses = st.standby_w + (st.loss_fixed_w + st.loss_quadratic * self.ac_power ** 2 if self.connected else 0.0)
        self.dc_power = -self.ac_power - losses
        self.temp_c += dt * (st.ambient_c + losses * 0.05 - self.temp_c) / 300.0

    # ------------------------------------------------------------- replies
    def device_state(self) -> int:
        if self.ac_power > 5:
            return 2
        if self.ac_power < -5:
            return 1
        return 0

    def status(self) -> bytes:
        b = bytearray(INV_STATUS_LEN)
        struct.pack_into(">H", b, 0, 5)                # gs: 5 on real units
        struct.pack_into(">H", b, 32, self.version)
        struct.pack_into(">hh", b, 34, int(self.temp_c * 10), int(self.temp_c * 10))
        struct.pack_into(">H", b, 78, self.device_state())
        return bytes(b)

    def realtime(self) -> bytes:
        st = self.stage
        b = bytearray(INV_REALTIME_LEN)
        ac = int(round(self.ac_power))
        struct.pack_into(">HH", b, 0, int(st.grid_hz * 100), int(st.grid_v * 10))
        struct.pack_into(">h", b, 6, ac)
        struct.pack_into(">i", b, 20, ac)
        return bytes(b)


class MiniDcdc(MiniBoard):
    """The DC/DC board: measures the battery for the control's BMS."""

    addr = DCDC
    name = "dcdc"

    def __init__(self, emu, pack: LfpPack, version: int = DCDC_VERSION, ambient_c: float = 25.0):
        super().__init__(emu)
        self.pack = pack
        self.version = version
        self.params = bytearray(DCDC_PARAMS_LEN)
        self.switches = (0, 0, 0)
        self.values = (0, 0, 0)
        self.board_temp_c = ambient_c
        #: offset of the current sensors, mA (the control calibrates it out)
        self.current_offset_ma = 0

    @property
    def on(self) -> bool:
        return bool(self.switches[0])

    @property
    def discharge_allowed(self) -> bool:
        """0x90 word 1: the control clears it below its depth of discharge."""
        return bool(self.switches[1])

    @property
    def charge_allowed(self) -> bool:
        """0x90 word 2."""
        return bool(self.switches[2])

    def limit(self, watts: float) -> float:
        """Clamp a power (W, + = discharge) to the 0x90 limits: word 3 the
        charge power, which the control tapers from 1500 W to 300 W while a
        cell is above 3.45 V, word 4 the discharge power."""
        charge_w, discharge_w = self.values[0], self.values[1]
        if watts < 0 and charge_w:
            return max(watts, -float(charge_w))
        if watts > 0 and discharge_w:
            return min(watts, float(discharge_w))
        return watts

    def handle(self, cmd: int, p: bytes) -> Optional[bytes]:
        if cmd == 0x80:
            return self.realtime()
        if cmd == 0x81:
            return bytes(self.params)
        if cmd == 0x91:
            self.params[:] = p[:DCDC_PARAMS_LEN].ljust(DCDC_PARAMS_LEN, b"\0")
            return bytes(self.params)
        if cmd == 0x90:
            w = struct.unpack(">6H", p[:12].ljust(12, b"\0"))
            self.switches, self.values = w[:3], w[3:]
            return b""
        return None

    def realtime(self) -> bytes:
        p = self.pack
        cells = [int(round(v * 1000)) for v in p.cell_voltages[:2]] + [0, 0]
        ma = int(round(p.current_a * 1000)) + self.current_offset_ma
        b = bytearray(DCDC_REALTIME_LEN)
        struct.pack_into(">I", b, 2, cells[0] + cells[1])
        struct.pack_into(">ii", b, 6, ma, ma)
        struct.pack_into(">HH", b, 14, cells[0], cells[1])
        raw = ntc_raw(p.temp_c)
        struct.pack_into(">hh", b, 18, raw, raw)    # read as signed
        t10 = int(round(self.board_temp_c * 10))
        struct.pack_into(">hhh", b, 26, t10, t10, t10)
        struct.pack_into(">H", b, 36, self.version)
        return bytes(b)


class _FirmwareBoard(UartDevice):
    """A board that runs its own firmware: passes the control's bytes on to it
    and the answers back, and reads both for the attributes the dashboard and
    the status displays use."""

    addr = 0
    name = "board"
    #: the board's UART towards the control
    uart_name = ""

    def __init__(self, emu):
        self.emu = emu
        self.log: List[tuple] = []
        self.requests: Dict[int, int] = {}
        self.replies = 0
        self._to_board, self._from_board = FrameParser(), FrameParser()
        #: called with (cmd, payload) of every answer
        self.on_reply: List[Callable[[int, bytes], None]] = []
        self.mcu = None
        u = emu.machine.bus.get(UART_OF[self.addr])
        u.device = self
        self.attach(u)
        emu.taps.pop(u.name, None)

    def on_tx(self, data: bytes) -> None:
        self.mcu.receive(self.uart_name, self.emu.time, data)
        for src, dst, cmd, payload in self._to_board.feed(data):
            if src == CONTROL and dst == self.addr:
                self.requests[cmd] = self.requests.get(cmd, 0) + 1
                self.log.append((round(self.emu.time, 3), cmd, payload.hex()))
                if len(self.log) > 500:
                    del self.log[:250]
                self.handle(cmd, payload)

    def from_board(self, t: float, data: bytes) -> None:
        clock = self.emu.machine.clock
        when = int(t * clock.hz)
        if when <= clock.cycles:
            self.uart.inject(data)
        else:
            clock.at(when, lambda: self.uart.inject(data), f"{self.name}-tx")
        for src, dst, cmd, payload in self._from_board.feed(data):
            if src == self.addr and dst == CONTROL:
                self.replies += 1
                self.answered(cmd, payload)
                for fn in self.on_reply:
                    fn(cmd, payload)

    def handle(self, cmd: int, p: bytes) -> None:
        """A request went by; the firmware answers it."""

    def answered(self, cmd: int, p: bytes) -> None:
        """An answer went by."""


class FirmwareInverter(_FirmwareBoard):
    """The inverter board running its firmware (see :mod:`~marsemu.plant.miniboards`),
    with the attributes of :class:`MiniInverter`."""

    addr = INVERTER
    name = "inverter"
    uart_name = "UART5"

    def __init__(self, emu, limits: Optional[MiniLimits] = None):
        super().__init__(emu)
        self.limits = limits or MiniLimits()
        self.blocks: Dict[int, bytearray] = {c: bytearray(n) for c, n in INV_BLOCKS.items()}
        self.version = 0
        self.mode = self.mode_power = self.grid_import = 0
        self.meter_ok = self.mode_seen = False
        self.state = 0                       # 1 charging, 2 discharging, as the firmware reports it
        self.faults = (0,) * 6
        self.reference = self.ac_power = self.dc_power = 0.0
        self.connected = False
        self.temp_c = 25.0
        self.on_reference: List[Callable[[float, float], None]] = []

    feed_in_limit = MiniInverter.feed_in_limit
    charge_limit = MiniInverter.charge_limit

    @property
    def charging_state(self) -> bool:
        return self.state == 1

    def handle(self, cmd: int, p: bytes) -> None:
        if cmd - 0x20 in INV_BLOCKS and 0x60 <= cmd:
            n = INV_BLOCKS[cmd - 0x20]
            self.blocks[cmd - 0x20][:] = p[:n].ljust(n, b"\0")
        elif cmd == 0x21:
            w = struct.unpack(">10h", p[:20].ljust(20, b"\0"))
            self.grid_import, self.meter_ok = w[0], bool(w[9])
        elif cmd == 0x72:
            self.mode, self.mode_power = struct.unpack(">HH", p[:4].ljust(4, b"\0"))
            self.mode_seen = True

    def answered(self, cmd: int, p: bytes) -> None:
        if cmd in INV_BLOCKS and len(p) >= INV_BLOCKS[cmd]:
            self.blocks[cmd][:] = p[:INV_BLOCKS[cmd]]
        elif cmd == 0x01 and len(p) >= INV_STATUS_LEN:
            self.faults = struct.unpack_from(">6I", p, 4)
            self.version = struct.unpack_from(">H", p, 32)[0]
            self.state = struct.unpack_from(">H", p, 78)[0]


class FirmwareDcdc(_FirmwareBoard):
    """The DC/DC board running its firmware, with the attributes of :class:`MiniDcdc`."""

    addr = DCDC
    name = "dcdc"
    uart_name = "USART3"

    def __init__(self, emu, ambient_c: float = 25.0):
        super().__init__(emu)
        self.version = 0
        self.switches = self.values = (0, 0, 0)
        self.board_temp_c = ambient_c
        self.faults = 0

    on = MiniDcdc.on
    discharge_allowed = MiniDcdc.discharge_allowed
    charge_allowed = MiniDcdc.charge_allowed

    def handle(self, cmd: int, p: bytes) -> None:
        if cmd == 0x90:
            w = struct.unpack(">6H", p[:12].ljust(12, b"\0"))
            self.switches, self.values = w[:3], w[3:]

    def answered(self, cmd: int, p: bytes) -> None:
        if cmd == 0x80 and len(p) >= DCDC_REALTIME_LEN:
            self.faults = struct.unpack_from(">H", p, 32)[0]
            self.version = struct.unpack_from(">H", p, 36)[0]


#: the boards' comparators: name -> (board, pin, comparator)
MINI_TRIPS = {"inverter_overcurrent": ("inverter", "PC1", 3), "inverter_bus_overvoltage": ("inverter", "PA3", 2),
              "dcdc_bus_overvoltage": ("dcdc", "PC1", 3), "dcdc_pa1": ("dcdc", "PA1", 1)}


class MiniPower(TripFaults):
    """Both boards with their firmware on one DC bus: starts them (each in
    its own process unless ``parallel`` is off), carries bytes and board
    states between them each slice, and applies the battery current."""

    def __init__(self, control, sim: CoSim, pack: LfpPack, inverter_image, dcdc_image, *, stage: PowerStage,
                 limits: Optional[MiniLimits] = None, parallel: bool = True, spec=None,
                 eeprom_path: Optional[str] = None, inverter_kwargs: Optional[dict] = None,
                 dcdc_kwargs: Optional[dict] = None):
        from .miniboards import MiniPowerSpec, build_dcdc, build_inverter
        from .remote import RemoteUartMcu
        self.pack, self.stage = pack, stage
        self.spec = spec or MiniPowerSpec(grid_v=stage.grid_v, grid_hz=stage.grid_hz, ambient_c=stage.ambient_c)
        self.inverter = FirmwareInverter(control, limits)
        self.dcdc = FirmwareDcdc(control, stage.ambient_c)
        self._grid = {}
        self._trips: Dict[str, list] = {"inverter": [], "dcdc": []}
        self._mean = [0.0, 0.0]            # s, battery J since the last mean

        def image(x):
            return open(x, "rb").read() if isinstance(x, (str, os.PathLike)) else bytes(x)
        self.dcdc.mcu = RemoteUartMcu(
            "dcdc", build_dcdc, (image(dcdc_image), {"profile": "aux-g4", **(dcdc_kwargs or {})}, self.spec),
            {"USART3": self.dcdc.from_board, "UART5": lambda t, d: self.inverter.mcu.receive("USART1", t, d)},
            state=self._dcdc_state, parallel=parallel)
        self.inverter.mcu = RemoteUartMcu(
            "inverter", build_inverter, (image(inverter_image), {"profile": "aux-g4", **(inverter_kwargs or {})},
                                         self.spec, eeprom_path),
            {"UART5": self.inverter.from_board, "USART1": lambda t, d: self.dcdc.mcu.receive("UART5", t, d)},
            state=self._inverter_state, parallel=parallel)
        self.conv = {"hz": 0.0, "bat": 0.0, "bus": 0.0}
        self.inv = {"vbus": 0.0, "i_bat": 0.0, "discharge": 1, "off_grid": 1, "p_grid": 0.0, "p_load": 0.0,
                    "relays": [0, 0, 0], "bypass": 0, "bridge": False, "seconds": 0.0}
        sim.add_remote(self.dcdc.mcu)
        sim.add_remote(self.inverter.mcu)

    def set_grid(self, v: Optional[float] = None, hz: Optional[float] = None, present: Optional[bool] = None,
                 load_w: Optional[float] = None) -> None:
        """Change the grid's voltage or frequency, switch it off and on, or
        set the load on the backup socket."""
        for name, x in (("grid_v", v), ("grid_hz", hz), ("grid_present", present), ("load_w", load_w)):
            if x is not None:
                self._grid[name] = x
                setattr(self.spec, name, x)

    TRIPS = tuple(MINI_TRIPS)

    def _trip(self, name: str, value: Optional[str]) -> None:
        board, pin, _ = MINI_TRIPS[name]
        self._trips[board].append((pin, value))

    def _take_trips(self, board: str) -> list:
        trips, self._trips[board] = self._trips[board], []
        return trips

    def _dcdc_state(self) -> dict:
        p = self.pack
        return {"cells_v": p.cell_voltages[:2], "cell_temp_c": p.temp_c, "vbus": self.inv["vbus"],
                "i_bat": self.inv["i_bat"], "discharge": self.inv["discharge"], "off_grid": self.inv["off_grid"],
                "board_temp_c": self.dcdc.board_temp_c, "trips": self._take_trips("dcdc")}

    def _inverter_state(self) -> dict:
        p = self.pack
        r = sum(c.r_ohm for c in p.cells)
        grid, self._grid = self._grid, {}
        return {"converter": self.conv, "vbat": p.voltage - p.current_a * r, "rbat": r, "temp_c": self.inverter.temp_c, "grid": grid,
                "trips": self._take_trips("inverter")}

    def step(self, now: float, dt: float) -> None:
        self.conv, self.inv = self.dcdc.mcu.report, self.inverter.mcu.report
        inv, r = self.inverter, self.inv
        self.pack.step(dt, r["i_bat"])
        inv.ac_power = r["p_grid"] + r["p_load"] if r["relays"][2] else 0.0
        # the battery current ripples at twice the grid's frequency: its mean over a grid period
        m = self._mean
        m[0] += dt
        m[1] += r["i_bat"] * self.pack.voltage * dt
        if m[0] * self.spec.grid_hz >= 0.999:
            inv.dc_power = m[1] / m[0]
            self._mean = [0.0, 0.0]
        inv.connected = all(r["relays"])
        if inv.reference != inv.ac_power:
            inv.reference = inv.ac_power
            for cb in inv.on_reference:
                cb(inv.ac_power, inv.ac_power)
        losses = max(0.0, -inv.dc_power - inv.ac_power)
        ambient = self.stage.ambient_c
        inv.temp_c += dt * (ambient + losses * self.spec.heat_k_per_w - inv.temp_c) / 300.0
        self.dcdc.board_temp_c += dt * (ambient + losses * self.spec.heat_k_per_w - self.dcdc.board_temp_c) / 300.0

    def status(self) -> dict:
        r = self.inv
        rises = {"inverter": r.get("comp"), "dcdc": self.conv.get("comp")}
        return {"vbus": round(r["vbus"], 1), "relays": r["relays"], "off_grid": bool(r["off_grid"]),
                "backup_w": round(r["p_load"], 1), "grid_w": round(r["p_grid"], 1),
                "llc_khz": round(self.conv["hz"] / 1000, 1),
                "llc_drive": [round(self.conv["bat"], 2), round(self.conv["bus"], 2)],
                "faults": [f"{x:x}" for x in self.inverter.faults] + [f"{self.dcdc.faults:x}"],
                # how often each comparator tripped
                "protection": {name: rises[board][k - 1] if rises[board] else 0
                               for name, (board, _, k) in MINI_TRIPS.items()}}


class VenusMini:
    """A Venus E Mini on one timeline: control firmware, inverter, DC/DC and
    battery models.  ``control_kwargs`` go to the control's
    :class:`~marsemu.emulator.Emulator` (network, state_dir, ...).

    ``micro`` and ``dcdc``: the inverter's and the DC/DC's firmware images (a
    path or bytes; both or neither, they share the DC bus), run on
    :mod:`~marsemu.plant.miniboards` instead of the protocol models;
    ``board_kwargs`` go to :class:`MiniPower` (``parallel``, ``spec``,
    ``eeprom_path``, ...)."""

    CAPACITY_AH = CAPACITY_AH
    CELLS = CELLS
    #: the Mini answers two-digit commands only (``cd=01``, ``cd=02``)
    TWO_DIGIT_COMMANDS = True

    def __init__(self, control, *, pack: Optional[LfpPack] = None, stage: Optional[PowerStage] = None,
                 limits: Optional[MiniLimits] = None, control_kwargs: Optional[dict] = None,
                 slice_s: Optional[float] = None, realtime: bool = False, micro=None, dcdc=None,
                 board_kwargs: Optional[dict] = None, **_ignored):
        from .. import emulator
        from ..emulator import Emulator
        if (micro is None) != (dcdc is None):
            raise ValueError("the Mini's inverter and DC/DC firmware run together: give both images or neither")
        if slice_s is None:
            slice_s = 0.005 if micro is None else 0.002
        self.sim = CoSim(slice_s=slice_s, realtime=realtime)
        self.pack = pack or LfpPack(cells_n=CELLS, capacity_ah=CAPACITY_AH)
        if self.pack.runaway is None:
            self.pack.runaway = True
        self.sim.add_battery(self.pack)
        if all(c.r_ohm == 0.0008 for c in self.pack.cells) and self.pack.capacity_ah == CAPACITY_AH:
            # two large cells (unless given their own): lower resistance than
            # the 100 Ah default, about 12 kg
            for c in self.pack.cells:
                c.r_ohm, c.rc_r = CELL_R_OHM, c.rc_r * 100.0 / CAPACITY_AH
            self.pack.thermal_mass_j_per_k = 12_000.0
        if self.pack.capacity_ah == CAPACITY_AH and all(c.ocv_curve is None for c in self.pack.cells):
            # the Mini's cells rest at the voltages the control's SOC tables give
            for c in self.pack.cells:
                c.ocv_curve = lambda soc, pack=self.pack: mini_ocv(soc, pack.temp_c)
                # the tables end at a full cell's resting 3.38 V; under charge
                # it rises past the control's 3.45 V cut-off
                c.charge_knee_v = CELL_CHARGE_KNEE_V
        kw = dict(control_kwargs or {})
        kw.setdefault("profile", "venus-mini")
        self.control = Emulator(control, **kw)
        self.sim.add_emulator(self.control)
        stage = stage or mini_stage(self.pack.ambient_c)
        #: both boards' firmware on the power-stage model, or None with the protocol models
        self.power: Optional[MiniPower] = None
        if micro is not None:
            boards = dict(board_kwargs or {})
            for k in ("inverter_kwargs", "dcdc_kwargs"):        # as strict as the control board
                boards[k] = emulator.board_kwargs(control_kwargs, boards.get(k), "aux-g4")
            self.power = MiniPower(self.control, self.sim, self.pack, micro, dcdc, stage=stage, limits=limits, **boards)
            self.micro = self.inverter = self.power.inverter
            self.dcdc = self.power.dcdc
        else:
            self.micro = self.inverter = MiniInverter(self.control, self.sim, stage, limits)
            self.dcdc = MiniDcdc(self.control, self.pack, ambient_c=stage.ambient_c)
            self.inverter.enabled = self._battery_allows
            self.inverter.conducts = self._battery_conducts
            self.inverter.dc_limit = self.dcdc.limit
        #: the control's own view, from its last ``cd=01`` report (SOC in %, battery W)
        self.reported: Dict[str, float] = {}
        self.control.on("mqtt_publish", self._note_report)
        self.sim.tickers.append(self.power.step if self.power else self._tick)
        self._acc = 0.0

    def _note_report(self, topic: str, payload) -> None:
        text = bytes(payload).decode("latin1", "replace")
        if not text.startswith("gp="):
            return
        f = dict(kv.split("=", 1) for kv in text.split(",") if "=" in kv)
        try:
            self.reported.update(soc=int(f["soc"]) / 10.0, battery_w=float(f["dpt"]), t=self.sim.now)
        except (KeyError, ValueError):
            pass

    #: the DC bus is this many times the battery (estimated, see :mod:`~marsemu.plant.miniboards`), and
    #: below 360 V the inverter's firmware stops feeding in.  When it starts again is not known: 10 V up
    BUS_RATIO, BUS_LOW_V, BUS_RELEASE_V = 60.0, 360.0, 370.0
    _bus_low = False

    def _battery_allows(self, t: float) -> bool:
        """The DC/DC carries ``t`` W (+ = discharge) while the control has it on
        and allows the direction (0x90 words 1 and 2: the control's BMS clears
        them at its depth of discharge and at the end of charge), and the bus
        and the cells are within their limits."""
        bus = self.BUS_RATIO * self.pack.voltage
        self._bus_low = bus < (self.BUS_RELEASE_V if self._bus_low else self.BUS_LOW_V)
        if t > 0 and (not self.dcdc.discharge_allowed or self._bus_low or self.pack.min_cell_v() <= 2.5):
            return False
        if t < 0 and (not self.dcdc.charge_allowed or self.pack.max_cell_v() >= 3.65):
            return False
        return self._battery_conducts(t)

    def _battery_conducts(self, t: float) -> bool:
        """The DC/DC is on, and the cells give (``t`` > 0 W) or take (< 0) current."""
        return self.dcdc.on and (t <= 0 or self.pack.can_discharge) and (t >= 0 or self.pack.can_charge)

    def _tick(self, now: float, dt: float) -> None:
        self._acc += dt
        if self._acc >= 0.01:
            dt, self._acc = self._acc, 0.0
            self.inverter.step(now, dt)
            self.pack.step(dt, self.pack.current_for_power(self.inverter.dc_power))

    def run(self, seconds: float, until=None) -> None:
        self.sim.run(seconds, until)

    def close(self) -> None:
        self.sim.close()
        self.control.save_state()

    @property
    def time(self) -> float:
        return self.sim.now

    @property
    def ac_power(self) -> float:
        """AC power, W, + = into the house/grid (discharging)."""
        return self.inverter.ac_power

    @property
    def soc(self) -> float:
        return self.pack.soc

    def status(self) -> dict:
        inv = self.inverter
        soc = self.reported.get("soc")
        extra = self.power.status() if self.power else {}
        return {
            "t": round(self.sim.now, 3), "ac_w": round(inv.ac_power, 1), "ref_w": round(inv.reference, 1),
            "dc_w": round(inv.dc_power, 1), "soc": round(self.pack.soc * 100, 2), "bms_soc": soc,
            "pack_v": round(self.pack.voltage, 3), "i_a": round(self.pack.current_a, 2),
            "cells_v": [round(v, 3) for v in self.pack.cell_voltages],
            "limits": [round(inv.feed_in_limit()), -round(inv.charge_limit())], "connected": inv.connected,
            "mode": inv.mode, "mode_w": inv.mode_power, "grid_import_w": inv.grid_import, "meter_ok": inv.meter_ok,
            "dcdc_on": self.dcdc.on, "temp_c": round(self.pack.temp_c, 1), **extra,
            **self.sim.battery_status(), **self.sim.health(),
        }


__all__ = ["VenusMini", "MiniPower", "FirmwareInverter", "FirmwareDcdc", "mini_stage", "mini_ocv", "MiniInverter", "MiniDcdc", "MiniLimits", "FrameParser", "frame", "crc16", "ntc_raw"]
