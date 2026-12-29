"""SH367309 battery front end (5-16 cell monitor and protector) on I2C, as used
by the B2500, in its acquisition mode (MODE pin high).  Rules, registers and
formulas are from the public datasheet (Chinese, preliminary V0.9A).

Slave address 0x1A (0x34 write / 0x35 read).  CRC-8, polynomial 0x07, initial
value 0, over every byte on the wire after START, addresses included::

    write:  S 34 reg value crc P                     (one byte; NACKed on a bad CRC)
    read:   S 34 reg len  Sr 35 data… crc P          (crc over 34 reg len 35 data…)
    reset:  S 34 EA C0 crc P

EEPROM 0x00-0x19 holds the configuration (0x19, a trim value, is read-only), RAM
0x40-0x72 the status and the measurements (16-bit big endian, signed).  Scales:

* cells 0x4E.. (CELL1 near VSS): mV = raw * 5 / 32
* temperatures 0x46/0x48/0x4A: raw = 32768 * Rt / (Rt + Rref), Rref = 6.8 kΩ + 0.05 kΩ * TR
* current 0x4C (VADC, 10 Hz) mA = 200 * raw / (26837 * Rsense),
  0x6E (CADC, 4 Hz, only with CONF CADCON) mA = 200 * raw / (21470 * Rsense); negative = discharge
* BFLAG2 VADC_FLG / CADC_FLG: a conversion ended; reading the register clears them
* BSTATUS3 bit 6 DSGING / bit 7 CHGING: current flowing beyond the state
  detection voltage (CHS, 200 uV to 2 mV across Rsense) for two cycles; the B2500
  counts its SOC only while one of them is set

EEPROM (:attr:`Sh367309.eeprom`): writes program it, a reset loads it into the
registers the chip works with (:attr:`Sh367309.regs`).  In strict mode a write only
counts while VPRO has had its 8 V for 10 ms (the FETs are open and the protections
off meanwhile, and the chip resets when the voltage goes), 35 ms after the write
before it and before the voltage goes, and has no effect before that reset;
otherwise every write is carried out and works at once, but is lost at the next
reset if it came without VPRO on a board that has been seen to use it.

Balancing (:meth:`Sh367309.balancing`): with SCONF1 BAL set, the cells whose bits
are set in BALANCEH/BALANCEL (cells 16-9 / 8-1), for at most a minute after a bit was
last set; with BAL clear, the chip picks the cells above BALV itself.  Neither
while a temperature protection or PF is in force.  Odd and even cells take turns,
400 ms each, and the voltages are only measured in between.

Protections (:meth:`Sh367309.cycle`): cell over- and under-voltage, charge and discharge
over- and under-temperature, two discharge over-currents, short circuit, charge
over-current and the secondary over-voltage (PF), with the thresholds and delays of
the EEPROM bytes 0x00-0x18.  A trip opens its FET whatever CONF asks for, sets its
BSTATUS1/2 bit until it is released and its BFLAG1/2 bit until that is written 0.  PF
opens both, stops the measurements and ends only with a reset; it is not watched
for 8 minutes after one.  Also: no charging below L0V, pre-charge, the watchdog,
IDLE and SLEEP, and the CTL pin.  Simplified:

* everything is evaluated once per 100 ms cycle, so shorter delays last one cycle
* whether a load or a charger is connected (DSGD, CHGD) is only known if somebody
  sets :attr:`Sh367309.load` and :attr:`Sh367309.charger`; without, over-currents are
  released by the timer (SCONF2 OCRA) or the 0-1-0 sequence on CONF's OCRC bit
* temperatures are converted ten times a second instead of once; no noise, tolerances or offsets
* not modelled: open wires (they set PF too), ship and power-down mode (the
  latter belongs to the chip's stand-alone mode), the LDOs
"""
from __future__ import annotations

import json
import logging
import os
import struct
from typing import Callable, Dict, List, Optional, Set, Tuple

from .n32g45x import I2cDevice
from .sh36735 import crc8_07

log = logging.getLogger(__name__)

ADDR = 0x1A
CONF, BALANCEH, BALANCEL, BSTATUS1, BSTATUS2, BSTATUS3 = 0x40, 0x41, 0x42, 0x43, 0x44, 0x45
TEMP1, CUR, CELL1, CADCD, BFLAG1, BFLAG2, RSTSTAT = 0x46, 0x4C, 0x4E, 0x6E, 0x70, 0x71, 0x72

#: EEPROM defaults: 14 cells LFP-like thresholds (the firmware rewrites what it wants)
DEFAULT_EEPROM = bytes([
    0x7E, 0x00, 0xF3, 0x34, 0xF2, 0xB0, 0x5A, 0x6E, 0xA8, 0x00, 0x00, 0xE6,
    0x84, 0x84, 0x83, 0x84, 0x52, 0x3A, 0x45, 0xC7, 0xBE, 0x30, 0x3A, 0xC7,
    0xBE, 0x28,
])

# delay codes, s, and sense voltages, mV, of the EEPROM's 4-bit fields
VOLTAGE_T = (0.1, 0.2, 0.3, 0.4, 0.6, 0.8, 1, 2, 3, 4, 6, 8, 10, 20, 30, 40)
OCD1_T = (0.05, 0.1, 0.2, 0.4, 0.6, 0.8, 1, 2, 4, 6, 8, 10, 15, 20, 30, 40)
OCD2_T = OCC_T = (0.01, 0.02, 0.04, 0.06, 0.08, 0.1, 0.2, 0.4, 0.6, 0.8, 1, 2, 4, 8, 10, 20)
OCD1_MV = OCC_MV = (20, 30, 40, 50, 60, 70, 80, 90, 100, 110, 120, 130, 140, 160, 180, 200)
OCD2_MV = (30, 40, 50, 60, 70, 80, 90, 100, 120, 140, 160, 180, 200, 300, 400, 500)
SC_MV = (50, 80, 110, 140, 170, 200, 230, 260, 290, 320, 350, 400, 500, 600, 800, 1000)
TEMP_T = 2.0
#: charge/discharge state detection (CHS), mV; load release (LDRT), secondary over-voltage (PFT), watchdog, s
CHS_MV = (0.2, 0.5, 1.0, 2.0)
LDRT_S, PFT_S, WDT_S = (0.1, 0.5, 1.0, 2.0), (8.0, 16.0, 32.0, 64.0), (32.0, 16.0, 8.0, 4.0)
#: a charger that is gone releases OCC, one that comes ends SLEEP, s
CHARGER_S = 0.5
#: TWI silent and FETs open after a reset, and then no PF, s
WARM_UP_S, PF_HOLD_S = 0.25, 480.0
#: current that ends IDLE, mV across the sense resistor
IDLE_MV = 1.4
#: strict mode: VPRO's lead, the pauses after an EEPROM and a RAM write, the bus time-out with a byte's margin, s
VPRO_S, EEPROM_S, RAM_S, TIMEOUT_S = 0.010, 0.035, 0.001, 0.026
#: writes per EEPROM byte the chip is specified for
ENDURANCE = 100
#: internal balancing resistance (typical, 120-400) and each cell's share of the
#: time: odd cells 400 ms, even cells 400 ms, with a 100 ms measurement before each
BALANCE_OHM, BALANCE_DUTY, BALANCE_S = 260.0, 0.4, 60.0

#: protection -> (status register, its bit, flag register, its bit)
PROTECTIONS = {
    "OV": (BSTATUS1, 0x01, BFLAG1, 0x01), "UV": (BSTATUS1, 0x02, BFLAG1, 0x02),
    "OCD1": (BSTATUS1, 0x04, BFLAG1, 0x04), "OCD2": (BSTATUS1, 0x08, BFLAG1, 0x04),
    "OCC": (BSTATUS1, 0x10, BFLAG1, 0x10), "SC": (BSTATUS1, 0x20, BFLAG1, 0x20),
    "UTC": (BSTATUS2, 0x01, BFLAG2, 0x01), "OTC": (BSTATUS2, 0x02, BFLAG2, 0x02),
    "UTD": (BSTATUS2, 0x04, BFLAG2, 0x04), "OTD": (BSTATUS2, 0x08, BFLAG2, 0x08),
    "PF": (BSTATUS1, 0x40, BFLAG1, 0x40), "WDT": (BSTATUS1, 0x80, BFLAG1, 0x80),
}
CURRENT_TRIPS = {"OCD1", "OCD2", "SC", "OCC"}
#: what opens the charge FET but gives way to a discharge current (SCONF1 ENMOS)
CHARGE_TRIPS = {"OV", "OTC", "UTC"}
DISCHARGE_TRIPS = {"UV", "OTD", "UTD"}
TEMPERATURE_TRIPS = {"OTC", "UTC", "OTD", "UTD"}


class Sh367309(I2cDevice):
    address = ADDR

    #: length of a voltage/current measurement cycle, s
    CYCLE_S = 0.1

    def __init__(self, eeprom: bytes = DEFAULT_EEPROM, protection: bool = True, machine=None,
                 path: Optional[str] = None):
        """``machine``: gives the time and, in strict mode, takes the violations;
        ``path``: file that keeps the EEPROM (see :meth:`save`)."""
        #: 0x00-0x18 can be written, 0x19 is the trimmed reference resistor
        self.eeprom = bytearray(eeprom[:0x1A].ljust(0x1A, b"\0"))
        #: how often each EEPROM byte was written
        self.wear = [0] * 0x19
        self.machine = machine
        self.path = path
        #: VPRO was on for an EEPROM write: a write without it is known to be in vain
        self._vpro_used = False
        if path:
            self._load()
        self.regs = bytearray(0x80)
        #: called after a RAM/EEPROM register write: fn(reg, value)
        self.write_hook: Optional[Callable[[int, int], None]] = None
        #: called when the ALARM pin gives its 1 ms low pulse: fn(cause)
        self.alarm: Optional[Callable[[str], None]] = None
        self.wire: List[int] = []
        self.reading = False
        self._out: List[int] = []
        self.reads: Dict[int, int] = {}
        self.writes: Dict[int, int] = {}
        self.bad_crc = 0
        #: fault injection: "nack" (does not answer) or "bad_crc" (every read ends in a wrong CRC).
        #: The chip itself goes on measuring and protecting
        self.fail: Optional[str] = None
        #: level of the CTL pin: low opens the FETs that SCONF2 CTLC selects
        self.ctl = True
        #: whether a load / a charger is connected (pins DSGD, CHGD); None: not known
        self.load: Optional[bool] = None
        self.charger: Optional[bool] = None
        #: the programming voltage is on the VPRO pin (see :meth:`set_vpro`)
        self.vpro = False
        self._vpro_t = 0.0
        #: across the sense resistor while charging, mV: CUR ends at 244 mV, the thresholds go higher
        self._sense_mv = 0.0
        #: cell voltages that wait for the next conversion, mV
        self._cells: Optional[List[float]] = None
        #: evaluate the protections in :meth:`cycle`
        self.protection = protection
        #: the protections in force (names of :data:`PROTECTIONS`)
        self.trips: Set[str] = set()
        #: "run", "idle" or "sleep"
        self.state = "run"
        # strict mode's bus: last byte, start of the transfer, end of the write before, given up
        self._byte_t: Optional[float] = None
        self._warm_until = 0.0
        #: the EEPROM byte that is being programmed: when that ends, register, value before
        self._burning: Optional[Tuple[float, int, int]] = None
        self._start_t = self._busy_t = 0.0
        self._timed_out = False
        self._reset()
        self._warm = self._pf_hold = 0.0             # has been on the battery for long
        self._update_fets()

    # -- measurements
    @property
    def _measuring(self) -> bool:
        return self.state == "run" and not self._warm and "PF" not in self.trips and not self._programming()

    def set16(self, reg: int, value: int) -> None:
        struct.pack_into(">h", self.regs, reg, max(-32768, min(32767, int(round(value)))))

    def set_cells_mv(self, mv: List[float]) -> None:
        self._cells = mv
        if self._measuring and not self._balance_cycles:
            self._convert_cells()

    def _convert_cells(self) -> None:
        mv, self._cells = self._cells, None
        for i in range(16):
            self.set16(CELL1 + 2 * i, (mv[i] if i < len(mv) else 0.0) * 32 / 5)

    def rref_kohm(self) -> float:
        return 6.8 + 0.05 * (self.regs[0x19] & 0x7F)

    def set_ntc_kohm(self, k: int, r_kohm: float) -> None:
        if self._measuring:
            self.set16(TEMP1 + 2 * k, 32768 * r_kohm / (r_kohm + self.rref_kohm()))

    def set_current(self, amps: float, rsense_ohm: float) -> None:
        self._sense_mv = amps * rsense_ohm * 1000
        if self._measuring:
            self.set16(CUR, self._sense_mv * 26837 / 200)
        if self._direction() != self._dir:           # a new one has to last (see cycle)
            self._dir = 0
        self._update_fets()

    def _direction(self) -> int:
        """BSTATUS3 CHGING or DSGING, as the current is now."""
        limit = CHS_MV[self.regs[0x10] >> 6]
        return 0x80 if self._sense_mv > limit else 0x40 if self._sense_mv < -limit else 0

    def fets(self) -> int:
        """BSTATUS3 bits: 1 discharge FET, 2 charge FET."""
        return self.regs[BSTATUS3] & 3

    # -- protection
    def cycle(self, dt: float = CYCLE_S) -> None:
        """One measurement cycle of the chip itself: check the measured values in
        the registers against the balancing voltage and the protection thresholds."""
        if self._warm:
            self._warm = max(0.0, self._warm - dt)
            self._update_fets()
            return
        if self._programming():
            self._update_fets()
            return
        r = self.regs
        self._pf_hold = max(0.0, self._pf_hold - dt)
        self._charger_t = self._charger_t + dt if self.charger else 0.0
        if self.state == "sleep":
            if self._charger_t >= CHARGER_S - 1e-6:
                self._wake("charger")
            return
        self._watchdog(dt)
        new = self._direction()
        self._dir_t = (self._dir_t if new == self._dir_new else 0.0) + dt if new and not self._dir else 0.0
        self._dir_new = new
        if self._dir_t >= 2 * self.CYCLE_S - 1e-6:
            self._dir = new
        if self.state == "idle" and abs(self._sense_mv) > IDLE_MV:
            self._wake("current")
        if self.state == "run":
            self._voltages(dt)
        if self.protection:
            self._currents(dt)
        if r[CONF] & 0x01 and self.state == "run":
            self._idle()
        self._update_fets()

    def _voltages(self, dt: float) -> None:
        """What rests on the cells and temperatures: balancing and the protections that IDLE stops."""
        r = self.regs
        get = lambda reg: struct.unpack_from(">h", r, reg)[0]
        if self._measuring:
            self._cadc_t = self._cadc_t + dt if r[CONF] & 0x08 else 0.0
            cadc = self._cadc_t >= 0.25 - 1e-6
            if cadc:
                self._cadc_t -= 0.25
                self.set16(CADCD, self._sense_mv * 21470 / 200)
            if not self._balance_cycles and self._cells is not None:
                self._convert_cells()
            self.tick(not self._balance_cycles, cadc)
        cells = [get(CELL1 + 2 * k) * 5 / 32 for k in range(self.cells_n)]
        self._auto_balance = sum(1 << k for k, mv in enumerate(cells) if mv > r[8] * 20)
        # 400 ms of balancing between two measurements
        self._balance_cycles = (self._balance_cycles or 5) - 1 if self.balancing() else 0
        if r[BALANCEH] | r[BALANCEL]:
            self._balance_t += dt
            if self._balance_t > BALANCE_S:
                r[BALANCEH] = r[BALANCEL] = 0
        if not self.protection:
            return
        hi, lo = max(cells), min(cells)
        # temperatures as 512 * Rt / (Rt + Rref), falling with the temperature
        t = [get(TEMP1 + 2 * k) / 64 for k in range(3)]
        hot, cold = min(t), max(t) - 256
        self._check("OV", dt, hi > ((r[2] & 3) << 8 | r[3]) * 5, VOLTAGE_T[r[2] >> 4],
                    hi < ((r[4] & 3) << 8 | r[5]) * 5, 2 * self.CYCLE_S)
        self._check("UV", dt, lo < r[6] * 20, VOLTAGE_T[r[4] >> 4],
                    lo > r[7] * 20 and not (r[1] & 0x01 and self.load), 2 * self.CYCLE_S)          # SCONF2 EUVR
        self._check("OTC", dt, hot < r[0x11], TEMP_T, hot > r[0x12], TEMP_T)
        self._check("UTC", dt, cold > r[0x13], TEMP_T, cold < r[0x14], TEMP_T)
        self._check("OTD", dt, hot < r[0x15], TEMP_T, hot > r[0x16], TEMP_T)
        self._check("UTD", dt, cold > r[0x17], TEMP_T, cold < r[0x18], TEMP_T)
        # SCONF2 DIS_PF
        self._check("PF", dt, not r[1] & 0x10 and not self._pf_hold and hi > r[0x0B] * 20, PFT_S[r[0x10] & 3], False, 0)
        # SCONF2 E0VB, SCONF1 ENPCH
        self._low = self._timed("L0V", dt, self._low, bool(r[1] & 0x80) and lo < (r[0x0A] & 0x7F) * 20,
                                10 * self.CYCLE_S, 0.0)
        self._pre = self._timed("PCHG", dt, self._pre, bool(r[0] & 0x80) and "UV" in self.trips and lo < r[9] * 20, 1.0,
                                2 * self.CYCLE_S)

    def _currents(self, dt: float) -> None:
        r = self.regs
        discharge = -self._sense_mv
        auto, t_auto = bool(r[1] & 0x02), 8 << (r[0x10] >> 2 & 3)
        self._check("OCD1", dt, discharge > OCD1_MV[r[0x0C] >> 4], OCD1_T[r[0x0C] & 15], auto, t_auto)
        self._check("OCD2", dt, discharge > OCD2_MV[r[0x0D] >> 4], OCD2_T[r[0x0D] & 15], auto, t_auto)
        self._check("SC", dt, discharge > SC_MV[r[0x0E] >> 4], 0.0, auto, t_auto)
        self._check("OCC", dt, -discharge > OCC_MV[r[0x0F] >> 4], OCC_T[r[0x0F] & 15], auto, t_auto)
        for name, there, trips, t_gone in (("load gone", self.load, {"OCD1", "OCD2", "SC"}, LDRT_S[r[2] >> 2 & 3]),
                                           ("charger gone", self.charger, {"OCC"}, CHARGER_S)):
            if self._timed(name, dt, False, there is False and bool(trips & self.trips), t_gone, 0.0):
                self._release(trips)

    @property
    def cells_n(self) -> int:
        n = self.regs[0] & 0x0F
        return n if n >= 5 else 16

    def balancing(self) -> int:
        """The cells being discharged, bit n = cell n + 1."""
        if not self._measuring or self.trips & TEMPERATURE_TRIPS:
            return 0
        r = self.regs
        return r[BALANCEH] << 8 | r[BALANCEL] if r[0] & 0x10 else self._auto_balance

    def _timed(self, name: str, dt: float, active: bool, on: bool, t_on: float, t_off: float,
               off: Optional[bool] = None) -> bool:
        """``active``, or its opposite once ``on`` (``off``, by default not ``on``) has lasted ``t_on`` (``t_off``)."""
        if not ((not on if off is None else off) if active else on):
            self._timers.pop(name, None)
            return active
        t = self._timers[name] = self._timers.get(name, 0.0) + dt
        if t < (t_off if active else t_on) - 1e-6:
            return active
        del self._timers[name]
        return not active

    def _check(self, name: str, dt: float, trip: bool, t_trip: float, release: bool, t_release: float) -> None:
        active = name in self.trips
        if self._timed(name, dt, active, trip, t_trip, t_release, release) != active:
            if active:
                self._release({name})
            else:
                self._trip(name)

    def _trip(self, name: str) -> None:
        status, bit, flag, flag_bit = PROTECTIONS[name]
        self.trips.add(name)
        self.regs[status] |= bit
        self.regs[flag] |= flag_bit
        log.warning("SH367309: %s", "watchdog" if name == "WDT" else f"{name} protection")
        self._pulse(name)

    def _release(self, names: Set[str]) -> None:
        for name in names & self.trips:
            status, bit, _, _ = PROTECTIONS[name]
            self.trips.discard(name)
            self._timers.pop(name, None)
            self.regs[status] &= ~bit
            log.info("SH367309: %s released", name)

    def _pulse(self, cause: str) -> None:
        if self.alarm:
            self.alarm(cause)

    def _watchdog(self, dt: float) -> None:
        """CONF ENWDT: without a valid transfer for RSTSTAT's time, the FETs open until WDT_FLG is written 0."""
        r = self.regs
        self._wdt_t = self._wdt_t + dt if r[CONF] & 0x04 and "WDT" not in self.trips else 0.0
        if self._wdt_t >= WDT_S[r[RSTSTAT] & 3] - 1e-6:
            r[BALANCEH] = r[BALANCEL] = 0
            self._trip("WDT")

    # -- low power
    def _idle(self) -> None:
        """CONF IDLE: only while nothing is wrong or about to be, and without current."""
        if self.trips - {"WDT"} or self._low or self._pre:
            self.regs[CONF] &= ~0x01
        elif not self._timers and abs(self._sense_mv) < IDLE_MV:
            self._doze("idle")

    def _doze(self, state: str) -> None:
        self.state = state
        self.regs[BALANCEH] = self.regs[BALANCEL] = 0

    def _wake(self, cause: str) -> None:
        self.state = "run"
        self.regs[CONF] &= ~0x03
        self.regs[BFLAG2] |= 0x40                    # WAKE_FLG
        self._update_fets()
        if cause != "start":
            self._pulse(cause)

    # -- strict mode
    @property
    def strict(self) -> bool:
        return self.machine is not None and self.machine.strict

    def _refuse(self, key: str, text: str, note: bool = False) -> None:
        self.machine.violation("front end", key, f"SH367309: {text}", note=note)

    def _now(self) -> float:
        return self.machine.clock.seconds

    def clocked(self, hz: float) -> None:
        """Strict mode: the master's SCL frequency."""
        if not 9_500 < hz < 105_000:
            self._refuse("SCL", f"read or written with an SCL of {hz / 1000:.3g} kHz, specified are 10 to 100")

    def _late(self) -> bool:
        """Strict mode: SCL was held low for so long that the chip has given up the transfer."""
        if not self.strict or self._byte_t is None:
            return False
        now = self._now()
        if not self._timed_out and now - self._byte_t > TIMEOUT_S:
            self._timed_out = True
            self._refuse("time-out", "a transfer stood still for more than 25 ms: the chip has given it up")
        self._byte_t = now
        return self._timed_out

    # -- EEPROM
    def set_vpro(self, on: bool) -> None:
        """The programming voltage comes to the VPRO pin or goes."""
        if on == self.vpro:
            return
        if self.strict:
            was = self._programming()
            self.vpro, self._vpro_t = on, self._now()
            if was:
                self._cut_short("VPRO taken away")
                self._reset()
                self._after_vpro = True
            self._update_fets()
        self.vpro = on

    def _programming(self) -> bool:
        """Strict mode: the EEPROM can be written; the FETs are open and the protections off."""
        return self.vpro and self.strict and self._now() - self._vpro_t >= VPRO_S

    def _cut_short(self, how: str) -> None:
        """Strict mode: VPRO goes or a reset comes; a byte still being programmed keeps its old value (what
        the chip leaves there is not specified)."""
        if self._burning and self.strict and self._now() < self._burning[0]:
            _, reg, self.eeprom[reg] = self._burning
            self._refuse("cut short", f"{how} less than 35 ms after EEPROM register 0x{reg:02x} was written: not "
                         "programmed yet")
        self._burning = None

    def _program(self, reg: int, value: int) -> None:
        if self.strict and not self._programming():
            # HMJ-2 110 and 116 set DIS_PF this way at every start, right after they programmed or
            # checked the rest, and never look whether it worked: they run with PF on
            note = reg == 1 and value == self.eeprom[1] | 0x10
            self._refuse("VPRO DIS_PF" if note else "VPRO", f"EEPROM register 0x{reg:02x} written without the "
                         "programming voltage on VPRO for 10 ms: it keeps its value", note)
            self.regs[BSTATUS3] |= 0x10              # EEPR_WR
            return
        self.regs[BSTATUS3] &= ~0x10
        self._vpro_used |= self.vpro
        if self.strict:
            self._burning = self._now() + EEPROM_S, reg, self.eeprom[reg]
            self._busy_t = self._burning[0]
        if self.vpro or not self._vpro_used:
            self.eeprom[reg] = value
            self.wear[reg] += 1
        if not self.strict:
            self.regs[reg] = value
        elif self.wear[reg] > ENDURANCE:
            self._refuse("wear", f"EEPROM register 0x{reg:02x} written more than {ENDURANCE} times, as often as the "
                         "chip is specified for")

    def _load(self) -> None:
        try:
            with open(self.path) as f:
                saved = json.load(f)
            data, wear = bytes.fromhex(saved["eeprom"]), [int(n) for n in saved["writes"]]
            if len(data) != len(self.eeprom) or len(wear) != len(self.wear):
                raise ValueError("wrong size")
            self.eeprom[:], self.wear, self._vpro_used = data, wear, bool(saved["vpro"])
        except FileNotFoundError:
            pass
        except (OSError, ValueError, KeyError, TypeError) as e:
            log.warning("ignoring %s: %s", self.path, e)

    def save(self) -> None:
        """Write the EEPROM to :attr:`path`."""
        if self.path:
            tmp = self.path + ".tmp"
            with open(tmp, "w") as f:
                json.dump({"eeprom": self.eeprom.hex(), "writes": self.wear, "vpro": self._vpro_used}, f)
            os.replace(tmp, self.path)

    # -- I2C
    def start(self, read: bool) -> bool:
        late = read and self._late()
        if self.fail == "nack" or late:
            self.wire = []
            self.reading = False
            return False
        if self.strict:
            self._byte_t = self._start_t = self._now()
            self._timed_out = False
            if self._warm and self._start_t < self._warm_until:
                # many HMA and all HMB builds do so once, right when they take VPRO away, and go on without an answer
                self._refuse("warm-up VPRO" if self._after_vpro else "warm-up",
                             "addressed while it starts, up to 250 ms after a reset: no answer", self._after_vpro)
                return False
        if self.state != "run":
            self._wake("start")
        if read:
            if len(self.wire) == 3:
                self.reading = True
                reg, n = self.wire[1], self.wire[2]
                self._prepare_read(reg, n)
            else:
                self._out = []
                if self.strict:
                    self._refuse("read", "read without a register and a length before it")
            self.wire.append(ADDR << 1 | 1)
        else:
            self.wire = [ADDR << 1]
            self.reading = False
        return True

    def write(self, b: int) -> bool:
        if self._late():
            return False
        if self.reading:
            return True
        w = self.wire
        w.append(b)
        if len(w) == 4:
            if crc8_07(w[:3]) != b:
                self.bad_crc += 1
                if self.strict:
                    self._refuse("CRC", f"register 0x{w[1]:02x} written with a wrong checksum: not acknowledged")
                return False
            self._wdt_t = 0.0
            if w[1] == 0xEA and w[2] == 0xC0:
                self.soft_reset()
            elif self.strict and self._start_t < self._busy_t:
                self._refuse("pause", f"register 0x{w[1]:02x} written too soon after the write before it (35 ms after "
                             "the EEPROM, 1 ms after the RAM): lost")
                return False
            else:
                self._write(w[1], w[2])
                if self.strict and w[1] >= CONF:
                    self._busy_t = self._now() + RAM_S
        elif len(w) > 4 and self.strict:
            self._refuse("length", "more than one value in a write: not acknowledged")
            return False
        return True

    def read(self) -> int:
        return self._out.pop(0) if self._out and not self._late() else 0xFF

    def stop(self) -> None:
        self.reading = False
        self._byte_t = None

    def _prepare_read(self, reg: int, n: int) -> None:
        self.reads[reg] = self.reads.get(reg, 0) + 1
        self._wdt_t = 0.0
        data = [self.eeprom[r] if r <= 0x19 else self.regs[r] if 0x40 <= r <= 0x72 else 0xFF
                for r in range(reg, reg + n)]
        if reg <= BFLAG2 < reg + n:
            self.regs[BFLAG2] &= ~0x30                # VADC/CADC flags clear on read
        crc = crc8_07(self.wire[:3] + [ADDR << 1 | 1] + data)
        self._out = data + [crc ^ 0xFF if self.fail == "bad_crc" else crc]

    def _write(self, reg: int, value: int) -> None:
        r = self.regs
        self.writes[reg] = self.writes.get(reg, 0) + 1
        if reg <= 0x18:
            self._program(reg, value)
        elif reg == CONF:
            if r[CONF] & 0x80 and not value & 0x80:  # OCRC 0-1-0
                self._release(CURRENT_TRIPS)
            r[CONF] = value
            if value & 0x02:
                if "PF" in self.trips or self.charger:
                    r[CONF] &= ~0x02
                else:
                    self._doze("sleep")
        elif reg in (BALANCEH, BALANCEL):
            r[reg] = value
            if value:
                self._balance_t = 0.0
                if self.strict and not r[0] & 0x10:
                    self._refuse("BAL", "cells to balance selected while SCONF1 BAL is 0: the chip selects them itself")
        elif reg == BFLAG1:
            r[reg] &= value                          # write-0-to-clear
            if not value & 0x80:
                self._release({"WDT"})
        elif reg == BFLAG2:
            r[reg] &= value | 0x30                   # the conversion flags are read-only
        elif reg == RSTSTAT:
            r[reg] = value & 0x03                    # the watchdog's time
        else:
            if self.strict:
                self._refuse("read-only", f"register 0x{reg:02x} written, which cannot be")
            return
        self._update_fets()
        if self.write_hook:
            self.write_hook(reg, value)

    def _update_fets(self) -> None:
        r, t = self.regs, self.trips
        c = r[CONF]
        ctl = 0 if self.ctl else r[1] >> 2 & 3                                   # SCONF2 CTLC
        both = bool(t & CURRENT_TRIPS) and bool(r[0] & 0x20)                     # SCONF1 OCPM
        off = both or bool(t & {"PF", "WDT"}) or bool(self._warm) or self.state == "sleep" or self._programming()
        no_dsg = off or ctl & 2 or bool(t & (DISCHARGE_TRIPS | {"OCD1", "OCD2", "SC"}))
        # SCONF2 UV_OP: an under-voltage opens the charge FET too, unless there is a charger
        no_charge = off or ctl & 1 or "OCC" in t or self._low or ("UV" in t and r[1] & 0x20 and self.charger is False)
        hold = bool(t & CHARGE_TRIPS)
        forced = r[0] & 0x40 and self._dir == 0x40                               # SCONF1 ENMOS
        st = r[BSTATUS3] & 0x10 | self._dir | (8 if self._low else 0)
        pre = c & 0x40 and self._pre and not no_charge and not hold              # keeps the charge FET open
        st |= 1 if c & 0x20 and not no_dsg else 0
        st |= 2 if c & 0x10 and not no_charge and (not hold or forced) and not pre else 0
        st |= 4 if pre else 0
        r[BSTATUS3] = st

    def soft_reset(self) -> None:
        self._cut_short("soft reset")
        self._reset()

    def _reset(self) -> None:
        """Load the EEPROM and start over: nothing in force, FETs open and no measurements until the warm-up is over."""
        self._release(set(self.trips))
        self._timers: Dict[str, float] = {}
        self._dir = self._dir_new = 0
        self._dir_t = self._wdt_t = self._cadc_t = self._charger_t = self._balance_t = 0.0
        self._auto_balance = 0
        #: cycles until the voltages are measured again, while balancing
        self._balance_cycles = 0
        #: L0V keeps the charge FET open; the pre-charge FET stands in for it
        self._low = self._pre = False
        self.state = "run"
        self.regs[:] = self.eeprom.ljust(0x80, b"\0")
        self.regs[CONF] = 0x70                       # FETs on, CADC and watchdog off
        self.regs[BFLAG2] = 0x80                     # RST_FLG
        self._warm, self._pf_hold = WARM_UP_S, PF_HOLD_S
        #: strict mode: this start comes from VPRO going, not from a command
        self._after_vpro = False
        self._warm_until = self._now() + WARM_UP_S if self.machine else 0.0
        self._update_fets()

    def tick(self, vadc: bool = True, cadc: bool = True) -> None:
        """Conversions are done: voltages and temperatures (10 Hz), CADC current (4 Hz)."""
        for done, flag in ((vadc, 0x10), (cadc, 0x20)):
            if done:
                self.regs[BFLAG2] |= flag
                self._pulse("VADC" if flag == 0x10 else "CADC")


__all__ = ["Sh367309", "ADDR"]
