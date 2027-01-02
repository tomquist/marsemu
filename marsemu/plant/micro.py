"""The Venus D inverter board ("micro", STM32G474), with its real firmware.

The board sits between the battery stack and the house: an LLC converter
couples the ~51 V battery to a ~440 V DC bus, a full bridge with an LC
filter couples the bus to the grid (two relays in series) and to the backup
(EPS) output (its own relay).  The firmware (VNSD-0 Micro 115/116 and builds
derived from it) runs the bridge's current loop and the grid supervision at
28 kHz from CCM RAM, the LLC from HRTIM timer B's interrupt, and talks to the
control board on FDCAN1 as CAN node ``0x41`` (see :mod:`marsemu.plant.venus3`
for the protocol).

This module is the hardware around the MCU as the firmware sees it.  Every
row below was read from the firmware's own peripheral set-up (traced in the
emulator) and from its conversion code (VNSD-0 Micro 116, addresses
for that image); see ``docs/venusd-micro.md`` for the evidence:

=====================  ============  ===========================================
signal                 ADC (IN)      scaling in the firmware
=====================  ============  ===========================================
grid voltage           ADC1 IN3      (raw - ADC1 IN14) x 0.21606445 V
inverter-side voltage  ADC1 IN4      (raw - ADC1 IN14) x 0.21606445 V
mid-rail reference 1   ADC1 IN14     raw x 3.0 / 4096 V
bridge current         ADC3 IN2      (raw - ADC3 IN6) x 0.0146484375 A ("grid current")
backup (EPS) current   ADC3 IN3      (raw - ADC3 IN6) x -0.0152 A
mid-rail reference 3   ADC3 IN6
DC bus voltage         ADC4 IN1      raw x 0.152893 V
backup (EPS) voltage   ADC4 IN2      (raw - ADC4 IN16) x 0.21606445 V
mid-rail reference 4   ADC4 IN16
battery current        ADC4 IN11     (raw - ADC4 IN16) x 0.0700547 A
battery voltage        ADC5 IN12     differential: (raw / 2048 - 1) x 3.0 / 0.031636 V
battery voltage 2      ADC5 IN9      same scaling ("bat_cur_df" in the firmware's dump)
NTC battery side       ADC2 IN1      the firmware's table 2 (``0x20000170``)
NTC inverter           ADC2 IN5      the firmware's table 1 (``0x20000088``)
AC current offset ref  ADC2 IN11     (raw - ADC1 IN14) x 0.00345285 A
AC voltage offset ref  ADC2 IN13     (raw - ADC1 IN14) x 0.00467623 V
NTC MPPT / DC-DC       ADC2 IN12     the firmware's table 1
=====================  ============  ===========================================

ADC1, 3, 4 and 5 convert on HRTIM ADC trigger 1 (master compare 1, once per
master period: 28 kHz) into DMA1 channels 1, 3, 4, 5; ADC1's transfer
complete interrupt runs the control loop.  ADC2 converts continuously
into DMA1 channel 2.

=====================  ===========================================================
output                 here
=====================  ===========================================================
inverter bridge        HRTIM timers A (PA8/PA9), E (PC8) and F (PC6): period
                       48572 (28 kHz), up-down counting.  The modulation routine
                       writes TIMA CMP2 / TIMF CMP2 for the positive half wave and
                       TIMA CMP4 / TIME CMP2 for the negative one, as
                       48572 - |m x 48572| -+ 680 (0xFFFE = leg off)
LLC                    HRTIM timer B sets the switching period (``PERBR``, 4317 -
                       10793 ticks at 680 MHz: 157 - 63 kHz) and resets timers C
                       (PB12/PB13, battery side) and D (PB14/PB15, bus side), the
                       two bridges; their compare 1-4 place the edges (0xFFFE = off)
grid relays            PD15 and PD7, switched as a pair (both must be closed)
backup relay           PD3
fault latch reset      PB3 (high until PB1 reads 1)
battery aux supply     PD2
status LED             PA10
EEPROM write protect   PC12 (low while writing)
bridge current limit   PA1 and PB0: comparators 1 and 4 cut a period short, see
                       :class:`~marsemu.plant.protection.BridgeLimit`
hardware protection    PB1: the protection latch's status, 1 = no fault (the
                       standby state checks it before every start); PC2/PE7 (grid
                       over-current), PE10 (bus over-voltage), PA4 (battery
                       over-current): rising edge = trip.  Tripped by hand only,
                       see :mod:`~marsemu.plant.protection`
zero crossings         a comparator into TIM20 channel 1 (TISEL 3, 1 MHz, both
                       edges): the firmware measures the half-period
                       from it
settings               24Cxx EEPROM at 0x50 on I2C1 (PA15/PB9), 16-bit
                       addresses, written byte by byte with read-back
=====================  ===========================================================

The plant is averaged over a switching period and stepped once per ADC
trigger: the bridge puts ``(d_pos - d_neg) x Vbus`` on the filter inductor,
whose current is what ADC3 IN2 measures; behind it the inverter-side node is
held by the grid while both grid relays are closed and is otherwise the
filter capacitor; the backup port hangs off that node through its relay
(supplied by the grid or, in island mode, by the bridge alone).  With its
switches off the bridge's body diodes rectify the node into the bus.  The bus
capacitor sits between the bridge and the LLC.  The LLC is a resonant tank
seen through the first-harmonic approximation: the driving bridge's side
sees the other side's voltage times the tank gain at the switching frequency
(and its duty), through a small resistance; a bridge that is not driven
rectifies through its body diodes.  Inductance, capacitances, the turns ratio,
the tank and the losses are estimates (the firmware expects the bus at about
8.2-8.45 x the battery voltage).
"""
from __future__ import annotations

import logging
import math
import struct
from dataclasses import dataclass
from typing import Dict, List, Optional, Sequence

from ..wiring import wire
from .cosim import EmulatorCanNode
from .protection import BridgeLimit, TripFaults, TripLatch
from .remote import RemoteMcu

log = logging.getLogger(__name__)

# ---------------------------------------------------------------- firmware scaling (Micro 116)
V_AC_PER_COUNT = 0.21606445          # grid, inverter-side and backup voltage
I_GRID_PER_COUNT = 0.0146484375      # bridge (inductor) current, the firmware's "grid current"
I_EPS_PER_COUNT = -0.0152            # backup current (the sensor is wired the other way round)
VBUS_PER_COUNT = 0.152893            # DC bus
IBAT_PER_COUNT = 0.0700547           # battery current
VBAT_DIV = 0.031636                  # battery voltage divider (differential channel)
VREF_ADC = 3.0                       # the firmware's ADC full scale (VREFBUF)
REF = 2048                           # mid-rail reference channels
NTC_TABLE1 = 0x20000088              # int16 per degC from -10 degC (.data, after scatter-load)
NTC_TABLE2 = 0x20000170
NTC_TABLE_LEN = 0x74

# ADC channels: (ADC, IN)
CH_GRID_V = ("ADC1", 3)
CH_OUT_V = ("ADC1", 4)
CH_REF1 = ("ADC1", 14)
CH_GRID_I = ("ADC3", 2)
CH_EPS_I = ("ADC3", 3)
CH_REF3 = ("ADC3", 6)
CH_VBUS = ("ADC4", 1)
CH_EPS_V = ("ADC4", 2)
CH_REF4 = ("ADC4", 16)
CH_BAT_I = ("ADC4", 11)
CH_BAT_V = ("ADC5", 12)
CH_BAT_V2 = ("ADC5", 9)
CH_NTC_BAT = ("ADC2", 1)
CH_NTC_INV = ("ADC2", 5)
CH_IAC_REF = ("ADC2", 11)
CH_VAC_REF = ("ADC2", 13)
CH_NTC_DCDC = ("ADC2", 12)

# GPIO
RELAY_GRID = ("D", 15)               # "grid-tie relay"
RELAY_GRID2 = ("D", 7)               # "grid relay"
RELAY_EPS = ("D", 3)                 # "off-grid relay"
FAULT_RESET = ("B", 3)
AUX_BAT = ("D", 2)
LED = ("A", 10)
#: the hardware protection's trip lines (EXTI, rising edge = trip).  The names are the
#: firmware's own (IO_FAULT_IGRID_1, _IGRID_2, _VBUS, _IBAT_1).  PA1, its IBAT_2, is not
#: here: the firmware makes it an analog input soon after the start, which has no edges
FAULT_INPUTS = {"grid_overcurrent": ("C", 2), "grid_overcurrent2": ("E", 7), "bus_overvoltage": ("E", 10),
                "battery_overcurrent": ("A", 4)}
#: the hardware protection latch's status: 1 = no fault (0 makes the standby state log
#: event 0x36 and pulse the latch reset PB3, CCM code at 0x10003600)
FAULT_LATCH_OK = ("B", 1)

# HRTIM
INV_PERIOD = 48572
#: HRTIM output enable bits (OENR): TA1 0, TA2 1, TC1 4, TC2 5, TD1 6, TD2 7, TE1 8, TF1 10
OUT_INV = 0x003 | 0x100 | 0x400
OUT_LLC_C = 0x030
OUT_LLC_D = 0x0C0
OFF = 0xFFFE
HRTIM_DEAD = 0x118                   # the LLC's dead time, ticks (TIMB ISR)

EEPROM_ADDR = 0x50
EEPROM_SIZE = 65536
TWO_PI = 2 * math.pi
SQRT2 = math.sqrt(2)


@dataclass(frozen=True)
class MicroIo:
    """What differs between the boards of one design: sensor scalings, where
    the battery is measured, the NTC tables' addresses.  Defaults: Venus D."""

    name: str = "VNSD-0"
    grid_a_per_count: float = I_GRID_PER_COUNT
    eps_a_per_count: float = I_EPS_PER_COUNT
    vbus_per_count: float = VBUS_PER_COUNT
    #: battery current on ADC4 IN11, against that ADC's reference
    bat_a_per_count: float = IBAT_PER_COUNT
    #: battery voltage on ADC5 IN12, a differential channel around 2048
    bat_v_per_count: float = VREF_ADC / VBAT_DIV / REF
    #: ADC5 IN9, differential: battery current with this scale, or None where it
    #: measures the battery voltage again
    bat_a2_per_count: Optional[float] = None
    ntc_table1: int = NTC_TABLE1
    ntc_table2: int = NTC_TABLE2
    #: ADC2 input of the battery side's NTC (table 2), None: not fitted
    ntc_bat_in: Optional[int] = CH_NTC_BAT[1]


IO_D = MicroIo()
#: Venus E 3.0 (VNSE3-0 Micro 116, 117, 119, 1210): the same design at 30 kHz
IO_E3 = MicroIo("VNSE3-0", grid_a_per_count=0.018310547, eps_a_per_count=-0.017, vbus_per_count=0.1527099,
                bat_a_per_count=0.11909299 / 2, bat_v_per_count=0.05553481, bat_a2_per_count=0.11909299,
                ntc_table1=0x20000090, ntc_table2=0x20000178, ntc_bat_in=None)


def board_io(image: bytes) -> MicroIo:
    """The board an inverter image is for: only the Venus D's converts the
    battery voltage with a divider of its own (a float constant)."""
    return IO_D if struct.pack("<f", VBAT_DIV) in image else IO_E3


def _clip(x: float) -> int:
    return 0 if x < 0 else 4095 if x > 4095 else int(x)


@dataclass
class MicroBoardSpec:
    """The analog side (estimates unless noted)."""

    grid_v: float = 230.0
    grid_hz: float = 50.0
    grid_present: bool = True
    l_h: float = 1.2e-3              # bridge-to-node inductance
    r_ohm: float = 0.12              # inductor, relay and bridge resistance
    c_out_f: float = 4.7e-6          # filter capacitor at the inverter-side node
    c_bus_f: float = 1.0e-3          # DC bus capacitance
    llc_ratio: float = 8.3           # bus / battery at unity tank gain (firmware: 8.2-8.45)
    #: tank resonance: the firmware's soft start ramps the duty at its longest switching
    #: period (10793 ticks, 63 kHz) and then expects the bus at >= 8 x Vbat, i.e. unity
    #: gain there; above it the gain falls, which is how it regulates the bus down
    llc_fr_hz: float = 63.0e3
    llc_ln: float = 5.0              # Lm / Lr
    llc_q: float = 0.25              # tank quality factor at full load
    llc_r_ohm: float = 1.0           # tank output resistance referred to the bus
    llc_efficiency: float = 0.965
    aux_w: float = 8.0               # board supply from the battery
    eps_load_w: float = 0.0          # resistive load on the backup output at grid_v
    temp_c: float = 30.0             # NTCs
    #: which LLC bridge sits on the battery side: "C" (TIMC, PB12/13) or "D" (TIMD, PB14/15);
    #: C: it is the one the firmware drives to charge the bus from the battery at start-up
    llc_battery_side: str = "C"


class Llc:
    """The LLC converter: first-harmonic model of the resonant tank driven by
    whichever bridge switches."""

    def __init__(self, hrtim, spec: MicroBoardSpec):
        self.hrtim = hrtim
        self.spec = spec
        self.f = 0.0
        self.gain = 0.0
        self.drive = (0.0, 0.0)        # (battery side, bus side) drive 0..1
        self.enabled = True            # False: switched off by the protection latch

    def _bridge(self, key: str, per: int) -> float:
        """Drive of a timer's bridge: the share of each half period its two
        outputs conduct (1 = full square wave, 0 = off)."""
        u = self.hrtim.units[key]
        c1, c2, c3, c4 = (u.compare(n) for n in (1, 2, 3, 4))
        if c1 >= OFF or c2 >= OFF or not per:
            return 0.0
        half = per / 2.0
        w1 = max(0.0, min(c3, per) - c1)
        w2 = max(0.0, min(c4, per) - c2)
        return max(0.0, min(1.0, (w1 + w2) / 2.0 / (half - HRTIM_DEAD)))

    def tank_gain(self, f: float) -> float:
        """Voltage gain of the LLC tank (FHA) at switching frequency ``f``."""
        s = self.spec
        if f <= 0:
            return 0.0
        fn = f / s.llc_fr_hz
        ln, q = s.llc_ln, s.llc_q
        re = (ln + 1) * fn * fn - 1
        im = (fn * fn - 1) * fn * q * ln
        return ln * fn * fn / math.sqrt(re * re + im * im)

    def update(self) -> None:
        h = self.hrtim
        units = h.units
        per = units["B"].period_ticks()
        tick_hz = h.m.clock.hz * 32.0 / (1 << units["B"].ckpsc())
        self.f = tick_hz / per if per else 0.0
        bat_key = self.spec.llc_battery_side
        bus_key = "C" if bat_key == "D" else "D"
        out = h.outputs if self.enabled else 0
        on = {"C": bool(out & OUT_LLC_C), "D": bool(out & OUT_LLC_D)}
        bat = self._bridge(bat_key, per) if on[bat_key] else 0.0
        bus = self._bridge(bus_key, per) if on[bus_key] else 0.0
        self.drive = (bat, bus)
        self.gain = self.tank_gain(self.f)

    def currents(self, vbat: float, vbus: float):
        """(current into the bus, current out of the battery) for this step."""
        s = self.spec
        bat_drive, bus_drive = self.drive
        n = s.llc_ratio
        r = s.llc_r_ohm
        i_bus = 0.0
        if bat_drive > 0 and bat_drive >= bus_drive:
            # battery bridge drives: the bus side sees n x G x Vbat (fundamental share of the duty)
            target = n * self.gain * math.sin(math.pi / 2 * bat_drive) * vbat
            i_bus = (target - vbus) / r
            if bus_drive == 0 and i_bus < 0:
                i_bus = 0.0                     # rectified by the bus bridge's diodes
        elif bus_drive > 0:
            # bus bridge drives: the battery side sees Vbus x G / n
            target = vbus * self.gain * math.sin(math.pi / 2 * bus_drive) / n
            i_bat = (target - vbat) / (r / (n * n))
            if bat_drive == 0 and i_bat < 0:
                i_bat = 0.0
            i_bus = -i_bat / n
        p_bus = i_bus * vbus
        eff = s.llc_efficiency
        p_bat = p_bus / eff if p_bus > 0 else p_bus * eff
        return i_bus, (p_bat / vbat if vbat > 1 else 0.0)


class MicroPlant(TripFaults):
    """The inverter board around the STM32G474 (see the module doc).

    ``pack`` is anything with ``voltage`` (the battery terminals); the charge
    the board moves is collected in :attr:`bat_ah` / :attr:`bat_s` for the
    device to apply (:meth:`take_battery`)."""

    def __init__(self, emu, pack, spec: Optional[MicroBoardSpec] = None, llc_irq_divider: int = 30,
                 eeprom_path: Optional[str] = None, io: MicroIo = IO_D):
        from ..periph.n32g45x import I2cEeprom
        self.emu = emu
        self.io = io
        self.m = m = emu.machine
        self.pack = pack
        self.spec = spec or MicroBoardSpec()
        self.hrtim = m.hrtim
        self._hz = m.clock.hz
        bus = m.bus
        self.gpio = {p: bus.get(f"GPIO{p}") for p in "ABCDE"}
        self.adc = {n: bus.get(n) for n in ("ADC1", "ADC2", "ADC3", "ADC4", "ADC5")}
        self.zero_cross = bus.get("TIM20")
        self.eeprom = I2cEeprom(EEPROM_ADDR, EEPROM_SIZE, 2, EEPROM_SIZE, eeprom_path, m.clock)
        bus.get("I2C1").devices[EEPROM_ADDR] = self.eeprom
        if eeprom_path:
            emu.persist.append(self.eeprom)
        wire(m, "inverter")
        self.gpio["A"].set_input(1, 0)
        for port, pin in (RELAY_GRID, RELAY_GRID2, RELAY_EPS):
            self.gpio[port].board(pin)
        self.latch = TripLatch(bus, FAULT_INPUTS, FAULT_LATCH_OK, FAULT_RESET, self._latch_changed)
        #: COMP3 is the zero-crossing detector, see _on_trigger
        bus.get("COMP").elsewhere.add(3)
        self.limit = BridgeLimit(m, 0x003)
        self.llc = Llc(self.hrtim, self.spec)
        self.hrtim.units["B"].divider = llc_irq_divider
        # state
        self.theta = 0.0
        self.v_grid = 0.0
        self.i = 0.0                 # inductor current, + = out of the bridge
        self.v_node = 0.0            # inverter-side node (filter capacitor)
        self.vbus = 0.0
        self.i_eps = 0.0
        self.i_bat = 0.0             # + = into the battery
        self.p_ac_avg = 0.0          # into the grid, W
        self.p_eps_avg = 0.0         # into the backup load, W
        self.p_bat_avg = 0.0         # into the battery, W
        self._acc = [0.0, 0.0, 0.0, 0]
        self.bat_ah = 0.0
        self.bat_s = 0.0
        self.samples = 0
        self._vbat = float(pack.voltage)
        self._ntc_raw = None
        self._v = {n: a.values for n, a in self.adc.items()}
        for name, ch in (CH_REF1, CH_REF3, CH_REF4, CH_IAC_REF, CH_VAC_REF):
            self._v[name][ch] = REF
        self._v["ADC5"][CH_BAT_V[1]] = self._diff(self._vbat)
        self._v["ADC5"][CH_BAT_V2[1]] = REF if io.bat_a2_per_count else self._diff(self._vbat)
        self.hrtim.adc_listeners.insert(0, self._on_trigger)
        self.hrtim.active = True

    # -- helpers
    def _diff(self, v: float) -> int:
        return _clip(REF + v / self.io.bat_v_per_count)

    def _pin(self, pp) -> int:
        return self.gpio[pp[0]].level_on(pp[1])

    def grid_relays_closed(self) -> bool:
        return bool(self._pin(RELAY_GRID) and self._pin(RELAY_GRID2))

    def eps_relay_closed(self) -> bool:
        return bool(self._pin(RELAY_EPS))

    def bridge_on(self) -> bool:
        return (self.hrtim.outputs & OUT_INV) == OUT_INV and not self.latch.latched

    TRIPS = tuple(FAULT_INPUTS)

    def _trip(self, name: str, value: Optional[str]) -> None:
        self.latch.set(name, value)

    def _latch_changed(self) -> None:
        self.llc.enabled = not self.latch.latched
        self.llc.update()

    def duty(self):
        """(positive, negative) duty of the bridge's legs (0..1)."""
        a = self.hrtim.units["A"]
        per = a.period_ticks() or INV_PERIOD
        c2, c4 = a.compare(2), a.compare(4)
        dp = (per - c2) / per if c2 < per else 0.0
        dn = (per - c4) / per if c4 < per else 0.0
        return max(0.0, dp), max(0.0, dn)

    def _ntc_tables(self):
        m = self.m
        out = []
        for base in (self.io.ntc_table1, self.io.ntc_table2):
            raw = bytes(m.read(base, 2 * NTC_TABLE_LEN))
            out.append(struct.unpack("<%dh" % NTC_TABLE_LEN, raw))
        return out

    def ntc_raw(self, table: Sequence[int], temp_c: float) -> int:
        """ADC code that the firmware's table turns into ``temp_c`` (index i = i - 10 degC)."""
        x = max(0.0, min(len(table) - 1.001, temp_c + 10.0))
        i = int(x)
        return int(round(table[i] + (table[i + 1] - table[i]) * (x - i)))

    def set_temp(self, c: float) -> None:
        self.spec.temp_c = c
        self._ntc_raw = None

    def set_grid(self, v: Optional[float] = None, hz: Optional[float] = None, present: Optional[bool] = None,
                 eps_load_w: Optional[float] = None) -> None:
        s = self.spec
        if v is not None:
            s.grid_v = v
        if hz is not None:
            s.grid_hz = hz
        if present is not None:
            s.grid_present = present
        if eps_load_w is not None:
            s.eps_load_w = eps_load_w

    def _refresh_ntc(self) -> None:
        t1, t2 = self._ntc_tables()
        if t1[0] == t1[-1]:                  # .data not copied to RAM yet
            return
        c = self.spec.temp_c
        a2 = self._v["ADC2"]
        if self.io.ntc_bat_in is not None:
            a2[self.io.ntc_bat_in] = self.ntc_raw(t2, c)
        a2[CH_NTC_INV[1]] = self.ntc_raw(t1, c)
        a2[CH_NTC_DCDC[1]] = self.ntc_raw(t1, c)
        self._ntc_raw = True

    # -- one sample (28 kHz)
    def _on_trigger(self, trg: int) -> None:
        if trg != 1:
            return
        s = self.spec
        units = self.hrtim.units
        ts = units["M"].period_cycles() / self._hz or 1 / 28000.0
        self.samples += 1
        if self.samples & 3 == 1:
            # the LLC's compares change from its own interrupt; ~7 kHz is plenty for the
            # bus capacitor's time constant
            self.llc.update()
            if self.samples % 280 == 1:
                self._vbat = float(self.pack.voltage)
                if self._ntc_raw is None:
                    self._refresh_ntc()
        vbat = self._vbat

        # grid and zero crossings
        old = self.theta
        theta = old + TWO_PI * s.grid_hz * ts
        if s.grid_present and (theta >= math.pi > old or theta >= TWO_PI):
            self.zero_cross.capture(1)
        wrapped = theta >= TWO_PI
        theta %= TWO_PI
        self.theta = theta
        v_grid = SQRT2 * s.grid_v * math.sin(theta) if s.grid_present else 0.0
        self.v_grid = v_grid

        # bridge, filter inductor and the inverter-side node
        vbus = self.vbus
        grid = self.grid_relays_closed() and s.grid_present
        eps = self.eps_relay_closed()
        i = self.i
        v_node = v_grid if grid else self.v_node
        # the backup port hangs off the inverter-side node through its relay: fed by the
        # grid while the grid relays are closed, by the bridge alone otherwise
        i_load = v_node * s.eps_load_w / (s.grid_v * s.grid_v) if eps and s.eps_load_w > 0 else 0.0
        if self.bridge_on() and vbus > 1.0:
            dp, dn = self.duty()
            v_br = (dp - dn) * vbus
            i0 = i
            i += (v_br - v_node - s.r_ohm * i) * ts / s.l_h
            limit = self.limit.apply(i, self.io.grid_a_per_count)
            if limit is not None:
                # leg A is off for the rest of the period: the current goes on through the other
                # leg and a diode, without the bus (not below that: then the grid drives it)
                v_cut = (limit - i0) * s.l_h / ts + v_node + s.r_ohm * i0
                v_br = max(v_cut, min(v_br, 0.0)) if i > 0 else min(v_cut, max(v_br, 0.0))
                i = i0 + (v_br - v_node - s.r_ohm * i0) * ts / s.l_h
        else:
            # switches off: the body diodes rectify the node into the bus once its
            # voltage exceeds the bus; otherwise they block and the inductor's
            # current dies out within a switching period
            over = abs(v_node) - vbus
            if over > 0:
                v_br = math.copysign(vbus, v_node)
                i += (v_br - v_node - s.r_ohm * i) * ts / s.l_h
                if i * v_node > 0:          # the diodes conduct one way only
                    i = 0.0
            else:
                v_br = v_node
                i = 0.0
            self.limit.idle(i, self.io.grid_a_per_count)
        if not grid:
            v_node += (i - i_load) * ts / s.c_out_f
        self.i = i
        self.v_node = v_node
        self.i_eps = i_load
        i_grid = i - i_load if grid else 0.0                    # into the grid
        i_dc = v_br * i / vbus if vbus > 1.0 else 0.0          # out of the bus

        # LLC and bus
        i_llc, i_bat_out = self.llc.currents(vbat, vbus)
        vbus = max(0.0, vbus + (i_llc - i_dc) * ts / s.c_bus_f)
        self.vbus = vbus
        aux = s.aux_w / vbat if vbat > 1 else 0.0
        ibat = -i_bat_out - aux                                 # + = into the battery
        self.i_bat = ibat
        self.bat_ah += ibat * ts / 3600.0
        self.bat_s += ts
        # powers: means over whole grid periods (a low-pass would show the 100 Hz ripple
        # at whatever phase it is read)
        acc = self._acc
        acc[0] += v_grid * i_grid
        acc[1] += v_node * self.i_eps
        acc[2] += vbat * ibat
        acc[3] += 1
        if wrapped or acc[3] >= 1400:          # one period, or 50 ms without a grid
            n = acc[3]
            self.p_ac_avg, self.p_eps_avg, self.p_bat_avg = acc[0] / n, acc[1] / n, acc[2] / n
            self._acc = [0.0, 0.0, 0.0, 0]

        # sensors (see the module doc for the channels and their scaling)
        a = self._v
        a["ADC1"][CH_GRID_V[1]] = _clip(REF + v_grid / V_AC_PER_COUNT)
        a["ADC1"][CH_OUT_V[1]] = _clip(REF + v_node / V_AC_PER_COUNT)
        a["ADC3"][CH_GRID_I[1]] = _clip(REF + i / self.io.grid_a_per_count)
        a["ADC3"][CH_EPS_I[1]] = _clip(REF + self.i_eps / self.io.eps_a_per_count)
        a["ADC4"][CH_VBUS[1]] = _clip(vbus / self.io.vbus_per_count)
        a["ADC4"][CH_EPS_V[1]] = _clip(REF + (v_node if eps else 0.0) / V_AC_PER_COUNT)
        a["ADC4"][CH_BAT_I[1]] = _clip(REF + ibat / self.io.bat_a_per_count)
        d = self._diff(vbat)
        a["ADC5"][CH_BAT_V[1]] = d
        a2 = self.io.bat_a2_per_count
        a["ADC5"][CH_BAT_V2[1]] = _clip(REF + ibat / a2) if a2 else d

    def take_battery(self):
        """(seconds, mean current into the battery, A) since the last call."""
        s, ah = self.bat_s, self.bat_ah
        self.bat_ah = self.bat_s = 0.0
        return s, (ah * 3600.0 / s if s > 0 else 0.0)

    def status(self) -> dict:
        dp, dn = self.duty()
        return {"ac_w": round(self.p_ac_avg, 1), "eps_w": round(self.p_eps_avg, 1),
                "bat_w": round(self.p_bat_avg, 1), "vbus": round(self.vbus, 1), "vbat": round(self._vbat, 2),
                "grid_relays": [self._pin(RELAY_GRID2), self._pin(RELAY_GRID)], "eps_relay": self._pin(RELAY_EPS),
                "bridge": self.bridge_on(), "duty": [round(dp, 3), round(dn, 3)],
                "llc_khz": round(self.llc.f / 1000, 1), "llc_drive": [round(x, 2) for x in self.llc.drive],
                "i_peak_a": round(abs(self.i), 2), "limited": self.limit.cuts, "protection": self.latch.status()}


# ------------------------------------------------------------------ on a CAN bus
MICRO_ADDR = 0x41


class _MicroSync:
    """State from the device to the micro's process and back (see remote.RemoteMcu)."""

    def __init__(self, plant: MicroPlant):
        self.plant = plant

    def apply(self, state) -> None:
        v_bat, grid, trips = state
        self.plant.pack.voltage = v_bat
        if grid is not None:
            self.plant.set_grid(**grid)
        for name, value in trips:
            self.plant.override(name, value)

    def report(self):
        s, i = self.plant.take_battery()
        return {**self.plant.status(), "bat_s": s, "bat_i": i, "ac_avg": self.plant.p_ac_avg}


class _PackTerminals:
    """The battery terminals as the micro's process sees them (a voltage the parent updates)."""

    def __init__(self, voltage: float):
        self.voltage = voltage


def _build_micro(image, kwargs, v_bat, spec, llc_irq_divider, eeprom_path):
    from ..emulator import Emulator
    emu = Emulator(image, **kwargs)
    plant = MicroPlant(emu, _PackTerminals(v_bat), spec, llc_irq_divider=llc_irq_divider, eeprom_path=eeprom_path,
                       io=board_io(image))
    return emu, _MicroSync(plant)


class _MicroView(TripFaults):
    """What the device models, the CLI and the dashboard read from the inverter
    board: the attributes of :class:`~marsemu.plant.venus3.VenusMicro`.  The
    control's commands, the BMS frames and the micro's own telemetry are decoded
    from the bus; power and DC flows come from the board model."""

    name = "micro"

    def _init_view(self, pack, spec: MicroBoardSpec):
        self.pack = pack
        self.board = spec
        self.version: Optional[int] = None
        self.reference = 0.0
        self.work_mode = 0
        self.standby_latch = 0
        self.backup_flag = 0
        self.battery_mode = 1
        self.charge_limit_w = 2500
        self.discharge_limit_w = 2500
        self.max_soc = 100
        self.cutoff_soc = 12
        self.connected = False
        self.err1 = self.err2 = self.warn1 = 0
        self.temp_llc = self.temp_inv = spec.temp_c
        self.telemetry_raw = b""
        self.bms_seen = -1e9
        self.bms_v = self.bms_i = self.bms_chg_v = self.bms_chg_i = self.bms_dis_i = 0.0
        self.bms_soc = 50.0
        self.bms_flags = self.bms_sleep = self.bms_protect = 0
        self.ac_power = 0.0           # into the grid, W
        self.dc_power = 0.0           # into the battery, W (last step)
        self.log: List[tuple] = []
        self.on_reference: List = []
        self._tm_frames: Dict[int, bytes] = {}
        self._bat_s = 0.0
        self._bat_as = 0.0
        self._grid_dirty = True
        self._trips: List[tuple] = []       # for the board's process
        self.board_status: dict = {}

    # -- inputs
    def set_grid(self, v: Optional[float] = None, hz: Optional[float] = None, present: Optional[bool] = None,
                 eps_load_w: Optional[float] = None) -> None:
        s = self.board
        if v is not None:
            s.grid_v = v
        if hz is not None:
            s.grid_hz = hz
        if present is not None:
            s.grid_present = present
        if eps_load_w is not None:
            s.eps_load_w = eps_load_w
        self._grid_dirty = True

    TRIPS = MicroPlant.TRIPS

    def _trip(self, name: str, value: Optional[str]) -> None:
        self._trips.append((name, value))

    def _trip_state(self) -> List[tuple]:
        trips, self._trips = self._trips, []
        return trips

    def _grid_state(self):
        if not self._grid_dirty:
            return None
        self._grid_dirty = False
        s = self.board
        return {"v": s.grid_v, "hz": s.grid_hz, "present": s.grid_present, "eps_load_w": s.eps_load_w}

    # -- the BMS limits the firmware works with (for status displays)
    def limits(self):
        v = self.pack.voltage
        dis = min(self.discharge_limit_w, 2500.0, self.bms_dis_i * v) if self.bms_flags & 2 else 0.0
        chg = min(self.charge_limit_w, 2500.0, self.bms_chg_i * v) if self.bms_flags & 1 else 0.0
        return max(0.0, dis), -max(0.0, chg)

    # -- bus
    def _watch(self, f) -> None:
        if not f.ext:
            return
        ident = f.ident
        if (ident & 0x1FF0FF00) == 0x1800AA00 and ident & 0xFF == 0x01:
            self._bms_frame(ident, f.data)
            return
        func, idx = ident & 0xFF, ident >> 24
        src = (ident >> 16) & 0xFF
        if src == MICRO_ADDR:
            self._reply(func, idx, f.data)
            return
        if (ident & 0xF000) != 0x4000 or ((ident >> 8) & 0xF) not in (0, 1):
            return
        d = f.data + bytes(8)
        u = struct.unpack_from("<i", d)[0]
        self.log.append((round(f.t, 3), func, f.data.hex()))
        del self.log[:-200]
        if func == 0x01:
            self.reference = float(u)
            for cb in self.on_reference:
                cb(float(u), float(u))
        elif func == 0x02:
            self.backup_flag = d[0]
        elif func == 0x03 and u < 0x9C5:
            self.discharge_limit_w = u
        elif func == 0x04 and u < 0x9C5:
            self.charge_limit_w = u
        elif func == 0x06:
            self.standby_latch = 1

    def _reply(self, func: int, idx: int, data: bytes) -> None:
        if func == 0xCB and idx == 1 and len(data) >= 4:
            self.version = struct.unpack_from("<H", data, 2)[0]
        elif func == 0x10 and idx >= 1:
            self._tm_frames[idx] = data
            if idx == 6:
                raw = b"".join(self._tm_frames.get(k, bytes(8)) for k in range(1, 7))
                self._tm_frames.clear()
                self._telemetry_block(raw)

    def _telemetry_block(self, b: bytes) -> None:
        """The telemetry block (built at 0x08005560): 48 bytes, see docs/venusd-micro.md."""
        self.telemetry_raw = b
        self.connected = bool(b[2])
        self.backup_flag = b[3]
        self.warn1, self.err1, self.err2 = struct.unpack_from("<III", b, 4)
        self.temp_inv, self.temp_llc = (x / 10.0 for x in struct.unpack_from("<hh", b, 0x20))

    def _bms_frame(self, ident: int, data: bytes) -> None:
        d = data + bytes(8)
        pf = (ident & 0xFFFFF) >> 16
        if pf == 1:
            v, i, _t, soc = struct.unpack_from("<HhhH", d)
            self.bms_v, self.bms_i, self.bms_soc = v / 100.0, i / 10.0, soc / 10.0
            self.bms_seen = 0.0
        elif pf == 2:
            self.bms_sleep = d[7]
        elif pf == 3:
            cv, ci, di = struct.unpack_from("<HHH", d)
            self.bms_chg_v, self.bms_chg_i, self.bms_dis_i = cv / 10.0, ci / 10.0, di / 10.0
            self.bms_flags = d[6]
        elif pf == 4:
            self.bms_protect = struct.unpack_from("<I", d)[0]

    def _battery(self, seconds: float, amps: float) -> None:
        self._bat_s += seconds
        self._bat_as += amps * seconds

    def step(self, now: float, dt: float) -> None:
        """Power moved into the battery since the last step (the device applies it to the pack)."""
        i = self._bat_as / self._bat_s if self._bat_s > 0 else 0.0
        self._bat_s = self._bat_as = 0.0
        self.dc_power = i * self.pack.voltage


def firmware_micro(sim, bus, image, pack, *, spec: Optional[MicroBoardSpec] = None, parallel: bool = True,
                   kwargs: Optional[dict] = None, llc_irq_divider: int = 30, eeprom_path: Optional[str] = None):
    """Attach the inverter board with its firmware ``image`` to ``bus``: in its
    own process (``parallel``) or in this one.  Returns the CAN node, which has
    the attributes of :class:`~marsemu.plant.venus3.VenusMicro` (``ac_power``,
    ``dc_power``, ``reference``, ``limits()``, ``step``, ...)."""
    kwargs = {"profile": "aux-g4", **(kwargs or {})}
    if isinstance(image, str):
        image = open(image, "rb").read()
    spec = spec or MicroBoardSpec()
    if parallel:
        node = bus.attach(ProcessMicro(image, kwargs, pack, spec, llc_irq_divider, eeprom_path))
        sim.add_remote(node)
    else:
        node = bus.attach(LocalMicro(image, kwargs, pack, spec, llc_irq_divider, eeprom_path))
        sim.add_emulator(node.emu, "micro")
    bus.monitors.append(node._watch)
    return node


class ProcessMicro(RemoteMcu, _MicroView):
    """The micro firmware and board model in a child process."""

    def __init__(self, image, kwargs, pack, spec, llc_irq_divider, eeprom_path):
        self._init_view(pack, spec)
        RemoteMcu.__init__(self, "micro", _build_micro,
                           (image, kwargs, float(pack.voltage), spec, llc_irq_divider, eeprom_path), "FDCAN1",
                           state=lambda: (float(self.pack.voltage), self._grid_state(), self._trip_state()), keep_spacing=True)
        self.name = "micro"

    def finish(self) -> None:
        super().finish()
        r = self.report
        if r:
            self._battery(r["bat_s"], r["bat_i"])
            self.ac_power = r["ac_avg"]
            self.board_status = r


class LocalMicro(EmulatorCanNode, _MicroView):
    """The micro firmware and board model in this process (``parallel=False``)."""

    def __init__(self, image, kwargs, pack, spec, llc_irq_divider, eeprom_path):
        from ..emulator import Emulator
        self._init_view(pack, spec)
        self.emu = Emulator(image, **kwargs)
        self.plant = MicroPlant(self.emu, pack, spec, llc_irq_divider=llc_irq_divider, eeprom_path=eeprom_path,
                                io=board_io(image))
        EmulatorCanNode.__init__(self, self.emu, "FDCAN1", "micro")

    def _trip(self, name: str, value: Optional[str]) -> None:
        self.plant.override(name, value)

    #: shortest gap between two frames on the bus (an extended frame with 8 bytes at 500 kbit/s)
    FRAME_S = 260e-6

    def deliver(self, f) -> None:
        """Frames reach the controller one at a time, as on the bus: the firmware takes
        one frame per receive interrupt and the FIFO only flags new arrivals, so frames
        handed over together (from another MCU's slice) must not arrive at once."""
        m = self.emu.machine
        hz = m.clock.hz
        when = max(int(f.t * hz), m.clock.cycles, getattr(self, "_rx_free", 0))
        self._rx_free = when + int(self.FRAME_S * hz)
        if when <= m.clock.cycles:
            self._inject(f)
        else:
            m.clock.at(when, lambda: self._inject(f), "can-rx")

    def step(self, now: float, dt: float) -> None:
        self._battery(*self.plant.take_battery())
        self.ac_power = self.plant.p_ac_avg
        self.board_status = self.plant.status()
        _MicroView.step(self, now, dt)


__all__ = ["MicroBoardSpec", "MicroPlant", "MicroIo", "IO_D", "IO_E3", "board_io", "Llc", "firmware_micro", "ProcessMicro", "LocalMicro"]
