"""SH367309 battery front end (5-16 cell monitor and protector) on I2C, as used
by the B2500.

Slave address 0x1A (0x34 write / 0x35 read).  CRC-8, polynomial 0x07, initial
value 0, over every byte on the wire after START, addresses included::

    write:  S 34 reg value crc P                     (one byte; NACKed on a bad CRC)
    read:   S 34 reg len  Sr 35 data… crc P          (crc over 34 reg len 35 data…)
    reset:  S 34 EA C0 crc P

EEPROM 0x00-0x19 holds the configuration, RAM 0x40-0x72 the status and the
measurements (16-bit big endian, signed).  Scales from the datasheet:

* cells 0x4E.. (CELL1 near VSS): mV = raw * 5 / 32
* temperatures 0x46/0x48/0x4A: raw = 32768 * Rt / (Rt + Rref), Rref = 6.8 kΩ + 0.05 kΩ * TR
* current 0x4C (VADC, 10 Hz) mA = 200 * raw / (26837 * Rsense),
  0x6E (CADC, 4 Hz) mA = 200 * raw / (21470 * Rsense); negative = discharge
* BSTATUS3 bit 6 DSGING / bit 7 CHGING: current flowing beyond the state
  detection voltage (200 uV across Rsense by default); the B2500 counts its
  SOC only while one of them is set

Balancing (:meth:`Sh367309.balancing`): with SCONF1 BAL set, the cells whose bits
are set in BALANCEH/BALANCEL (cells 16-9 / 8-1), for at most a minute after a bit was
last set; with BAL clear, the chip picks the cells above BALV itself.  Neither
while a temperature protection is in force.  Odd and even cells take turns.

Protections (:meth:`Sh367309.cycle`; registers and formulas from the public
datasheet, preliminary V0.9A): cell over- and under-voltage, charge and discharge
over- and under-temperature, two discharge over-currents, short circuit and
charge over-current, with the thresholds and delays of the EEPROM bytes 0x00-0x18.
A trip opens its FET whatever CONF asks for, sets its BSTATUS1/2 bit until it is
released and its BFLAG1/2 bit until that is written 0.  Simplified:

* everything is evaluated once per 100 ms cycle, so shorter delays last one cycle
* over-currents are released by the timer (SCONF2 OCRA) or the 0-1-0 sequence on
  CONF's OCRC bit, not by unplugging the load or charger; EUVR and UV_OP (release
  of an under-voltage with the load, charge FET on an under-voltage) are ignored
* EEPROM bytes count as soon as they are written, not after the next soft reset
* not modelled: secondary over-voltage and open wires (PF), the watchdog (ENWDT),
  L0V, pre-charge, power-down, IDLE and SLEEP
"""
from __future__ import annotations

import logging
import struct
from typing import Callable, Dict, List, Optional, Set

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
}
CURRENT_TRIPS = {"OCD1", "OCD2", "SC", "OCC"}
#: what opens the charge FET but gives way to a discharge current (SCONF1 ENMOS)
CHARGE_TRIPS = {"OV", "OTC", "UTC"}
DISCHARGE_TRIPS = {"UV", "OTD", "UTD"}


class Sh367309(I2cDevice):
    address = ADDR

    #: length of a voltage/current measurement cycle, s
    CYCLE_S = 0.1

    def __init__(self, eeprom: bytes = DEFAULT_EEPROM, protection: bool = True):
        self.regs = bytearray(0x80)
        self.regs[:len(eeprom)] = eeprom
        self.regs[CONF] = 0x70
        self.regs[BFLAG2] = 0x80                     # RST_FLG
        #: called before status or measurement registers are read: fn(chip)
        self.measure: Optional[Callable[["Sh367309"], None]] = None
        #: called after a RAM/EEPROM register write: fn(reg, value)
        self.write_hook: Optional[Callable[[int, int], None]] = None
        self.wire: List[int] = []
        self.reading = False
        self._out: List[int] = []
        self.reads: Dict[int, int] = {}
        self.writes: Dict[int, int] = {}
        self.bad_crc = 0
        #: fault injection: "nack" (does not answer) or "bad_crc" (every read ends in a wrong CRC).
        #: The chip itself goes on measuring and protecting
        self.fail: Optional[str] = None
        #: charge/discharge state detection voltage across the sense resistor, V
        self.state_v = 200e-6
        self._dir = 0
        #: across the sense resistor while charging, mV: CUR ends at 244 mV, the thresholds go higher
        self._sense_mv = 0.0
        #: evaluate the protections in :meth:`cycle`
        self.protection = protection
        #: the protections in force (names of :data:`PROTECTIONS`)
        self.trips: Set[str] = set()
        self._timers: Dict[str, float] = {}
        self._ocrc = False
        self._auto_balance = 0
        self._balance_t = 0.0
        self._update_fets()                          # CONF resets with both FETs on

    # -- measurements
    def set16(self, reg: int, value: int) -> None:
        struct.pack_into(">h", self.regs, reg, max(-32768, min(32767, int(round(value)))))

    def set_cells_mv(self, mv: List[float]) -> None:
        for i in range(16):
            self.set16(CELL1 + 2 * i, (mv[i] if i < len(mv) else 0.0) * 32 / 5)

    def rref_kohm(self) -> float:
        return 6.8 + 0.05 * (self.regs[0x19] & 0x7F)

    def set_ntc_kohm(self, k: int, r_kohm: float) -> None:
        self.set16(TEMP1 + 2 * k, 32768 * r_kohm / (r_kohm + self.rref_kohm()))

    def set_current(self, amps: float, rsense_ohm: float) -> None:
        self.set16(CUR, amps * 1000 * 26837 * rsense_ohm / 200)
        self.set16(CADCD, amps * 1000 * 21470 * rsense_ohm / 200)
        v = amps * rsense_ohm
        self._sense_mv = v * 1000
        self._dir = 0x80 if v > self.state_v else 0x40 if v < -self.state_v else 0
        self._update_fets()

    def fets(self) -> int:
        """BSTATUS3 bits: 1 discharge FET, 2 charge FET."""
        return self.regs[BSTATUS3] & 3

    # -- protection
    def cycle(self, dt: float = CYCLE_S) -> None:
        """One measurement cycle of the chip itself: check the measured values in
        the registers against the balancing voltage and the protection thresholds."""
        r = self.regs
        get = lambda reg: struct.unpack_from(">h", r, reg)[0]
        n = r[0] & 0x0F
        cells = [get(CELL1 + 2 * k) * 5 / 32 for k in range(n if n >= 5 else 16)]
        self._auto_balance = sum(1 << k for k, mv in enumerate(cells) if mv > r[8] * 20)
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
        discharge = -self._sense_mv
        auto, t_auto = bool(r[1] & 0x02), 8 << (r[0x10] >> 2 & 3)

        self._check("OV", dt, hi > ((r[2] & 3) << 8 | r[3]) * 5, VOLTAGE_T[r[2] >> 4],
                    hi < ((r[4] & 3) << 8 | r[5]) * 5, 2 * self.CYCLE_S)
        self._check("UV", dt, lo < r[6] * 20, VOLTAGE_T[r[4] >> 4], lo > r[7] * 20, 2 * self.CYCLE_S)
        self._check("OTC", dt, hot < r[0x11], TEMP_T, hot > r[0x12], TEMP_T)
        self._check("UTC", dt, cold > r[0x13], TEMP_T, cold < r[0x14], TEMP_T)
        self._check("OTD", dt, hot < r[0x15], TEMP_T, hot > r[0x16], TEMP_T)
        self._check("UTD", dt, cold > r[0x17], TEMP_T, cold < r[0x18], TEMP_T)
        self._check("OCD1", dt, discharge > OCD1_MV[r[0x0C] >> 4], OCD1_T[r[0x0C] & 15], auto, t_auto)
        self._check("OCD2", dt, discharge > OCD2_MV[r[0x0D] >> 4], OCD2_T[r[0x0D] & 15], auto, t_auto)
        self._check("SC", dt, discharge > SC_MV[r[0x0E] >> 4], 0.0, auto, t_auto)
        self._check("OCC", dt, -discharge > OCC_MV[r[0x0F] >> 4], OCC_T[r[0x0F] & 15], auto, t_auto)
        self._update_fets()

    def balancing(self) -> int:
        """The cells being discharged, bit n = cell n + 1."""
        if self.trips & {"OTC", "UTC", "OTD", "UTD"}:
            return 0
        r = self.regs
        return r[BALANCEH] << 8 | r[BALANCEL] if r[0] & 0x10 else self._auto_balance

    def _check(self, name: str, dt: float, trip: bool, t_trip: float, release: bool, t_release: float) -> None:
        active = name in self.trips
        if not (release if active else trip):
            self._timers.pop(name, None)
            return
        t = self._timers[name] = self._timers.get(name, 0.0) + dt
        if t < (t_release if active else t_trip) - 1e-6:
            return
        del self._timers[name]
        if active:
            self._release({name})
            return
        status, bit, flag, flag_bit = PROTECTIONS[name]
        self.trips.add(name)
        self.regs[status] |= bit
        self.regs[flag] |= flag_bit
        log.warning("SH367309: %s protection", name)

    def _release(self, names: Set[str]) -> None:
        for name in names & self.trips:
            status, bit, _, _ = PROTECTIONS[name]
            self.trips.discard(name)
            self._timers.pop(name, None)
            self.regs[status] &= ~bit
            log.info("SH367309: %s protection released", name)

    # -- I2C
    def start(self, read: bool) -> bool:
        if self.fail == "nack":
            self.wire = []
            self.reading = False
            return False
        if read:
            if len(self.wire) == 3:
                self.reading = True
                reg, n = self.wire[1], self.wire[2]
                self._prepare_read(reg, n)
            self.wire.append(ADDR << 1 | 1)
        else:
            self.wire = [ADDR << 1]
            self.reading = False
        return True

    def write(self, b: int) -> bool:
        if self.reading:
            return True
        w = self.wire
        w.append(b)
        if len(w) == 4:
            if crc8_07(w[:3]) != b:
                self.bad_crc += 1
                return False
            if w[1] == 0xEA and w[2] == 0xC0:
                self.soft_reset()
            else:
                self._write(w[1], w[2])
        return True

    def read(self) -> int:
        return self._out.pop(0) if self._out else 0xFF

    def stop(self) -> None:
        self.reading = False

    def _prepare_read(self, reg: int, n: int) -> None:
        self.reads[reg] = self.reads.get(reg, 0) + 1
        if self.measure and reg + n > BSTATUS1:      # the status too: BSTATUS3 has the current's direction
            self.measure(self)
        data = [self.regs[r] if (r <= 0x19 or 0x40 <= r <= 0x72) else 0xFF for r in range(reg, reg + n)]
        if reg <= BFLAG2 < reg + n:
            self.regs[BFLAG2] &= ~0x30                # VADC/CADC flags clear on read
        crc = crc8_07(self.wire[:3] + [ADDR << 1 | 1] + data)
        self._out = data + [crc ^ 0xFF if self.fail == "bad_crc" else crc]

    def _write(self, reg: int, value: int) -> None:
        self.writes[reg] = self.writes.get(reg, 0) + 1
        if reg <= 0x18:
            self.regs[reg] = value
        elif reg == CONF:
            self.regs[CONF] = value & 0x7F           # OCRC reads back as written minus the strobe
            if self._ocrc and not value & 0x80:      # OCRC 0-1-0
                self._release(CURRENT_TRIPS)
            self._ocrc = bool(value & 0x80)
            self._update_fets()
        elif reg in (BALANCEH, BALANCEL):
            self.regs[reg] = value
            if value:
                self._balance_t = 0.0
        elif reg in (BFLAG1, BFLAG2, RSTSTAT):
            self.regs[reg] &= value                  # write-0-to-clear
        else:
            return
        if self.write_hook:
            self.write_hook(reg, value)

    def _update_fets(self) -> None:
        c, t = self.regs[CONF], self.trips
        both = bool(t & CURRENT_TRIPS) and bool(self.regs[0] & 0x20)            # SCONF1 OCPM
        no_dsg = both or bool(t & (DISCHARGE_TRIPS | {"OCD1", "OCD2", "SC"}))
        forced = self.regs[0] & 0x40 and self._dir == 0x40                       # SCONF1 ENMOS
        no_chg = both or "OCC" in t or bool(t & CHARGE_TRIPS) and not forced
        st = self.regs[BSTATUS3] & ~0xC7
        st |= (1 if c & 0x20 and not no_dsg else 0) | (2 if c & 0x10 and not no_chg else 0) | (4 if c & 0x40 and self.regs[0] & 0x80 else 0) | self._dir
        self.regs[BSTATUS3] = st

    def soft_reset(self) -> None:
        self._release(set(self.trips))
        self._timers.clear()
        self._ocrc = False
        self.regs[CONF] = 0x70
        self.regs[BALANCEH] = self.regs[BALANCEL] = 0
        self.regs[BFLAG1] = 0
        self.regs[BFLAG2] = 0x80
        self._update_fets()

    def tick(self) -> None:
        """A measurement cycle completed (VADC 10 Hz)."""
        self.regs[BFLAG2] |= 0x30
        self._update_fets()


__all__ = ["Sh367309", "ADDR"]
