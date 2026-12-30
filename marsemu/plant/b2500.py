"""B2500 (HMA/HMJ, hardware v2): one N32G452 runs everything, so the power
stage is modelled at the level of its ADC inputs and its analog references.

Read from the firmware (HMA V232):

* Battery: SH367309 front end on I2C2 (14 LFP cells), see
  :mod:`marsemu.periph.sh367309`.  CADC current 12 mA per count.
* Two identical sides, each a PV input and an output to a microinverter.
  ADC1 (DMA, ch 1 2 3 6 7) and ADC2 (DMA, ch 5 4 12 8 9):

  ======================  =========  =========  ================================
  quantity                side 1     side 2     scale
  ======================  =========  =========  ================================
  PV voltage              ADC1 ch3   ADC2 ch5   25 mV/count + 32 mV
  PV current              ADC2 ch4   ADC2 ch12  8.25 mA/count (8.0: V119-V214, V241-V255)
  output voltage          ADC1 ch6   ADC1 ch7   25 mV/count + 32 mV
  output current          ADC1 ch1   ADC1 ch2   5.9 mA/count above a zero
                                                point (~610 counts, calibrated)
  heatsink NTC            ADC2 ch8   ADC2 ch9   table, 3129 counts = 25 degC
  ======================  =========  =========  ================================

* The PV converters are analog controllers whose references are filtered
  PWM (36 kHz): the PV voltage setpoint (MPPT) ``CCR = 4374 - 0.062 * mV``
  (TIM8 CH3 / TIM2 CH4) and a current limit ``CCR = 4224 - 0.2793 * mA``
  (TIM8 CH4 / TIM2 CH3).  Those lines hold for the firmware's auto-reload value
  of 3999 (PWM mode 1, active high); what the controllers see is the duty cycle.
  It ends at 100 %: a CCR above 4000, as the firmware writes for a limit of 0 A
  (4224), leaves 0.8 A.
* The outputs are current sources whose reference is the DAC, in the units of
  the current-sense ADC: ``DAC = zero + (mA - 5) / 5.9``; 0xFFA switches the
  output off.  The firmware either steps that current to reach a power target
  or makes it follow a synthetic PV curve (MPP at 35.2 V), so that the
  microinverter's own MPP tracker settles at the wanted power; the inverter is
  modelled with a perturb-and-observe tracker for that reason.

The SH367309's FETs gate the main pack by the sign of its current: with the
charge FET open it can still discharge and the other way round, through the
body diode of the open FET (assumed: the usual back-to-back pair).  With no
pack to take or supply the power, the PV converters back off to what the
outputs use, and the outputs get what the PV leaves.  The MCU stays powered
whatever the FETs do; how the real board feeds it then is not known.
"""
from __future__ import annotations

import json
import logging
import math
import os
from typing import Dict, List, Optional, Sequence, Tuple, Union

from ..periph.ds1302 import Ds1302
from ..periph.sh367309 import BALANCE_DUTY, BALANCE_OHM, BSTATUS1, BSTATUS3, Sh367309
from .battery import LfpPack, TemperatureLimits

log = logging.getLogger(__name__)

#: SH367309 sense resistor implied by the firmware's 12 mA per CADC count
RSENSE_OHM = 200.0 / (21470 * 12.0)
#: PA8 switches the front end's EEPROM programming voltage: HMA, HMB and HMJ builds raise it for these writes only
VPRO_PIN = 8
#: the clock chip's CE, SCLK and I/O on GPIOB, from the firmware's driver; the board has test points for all three
DS1302_PINS = 3, 5, 4
#: output current sensor zero point (ADC counts, firmware default 610/614)
OUT_ZERO = 610


#: ADC channels of HMA V232 (HMJ-2 V118 moves PV2 and the output currents)
HMA_LAYOUT = {
    "pv_v0": ("ADC1", 3), "pv_i0": ("ADC2", 4), "pv_v1": ("ADC2", 5), "pv_i1": ("ADC2", 12),
    "out_v0": ("ADC1", 6), "out_i0": ("ADC1", 1), "out_v1": ("ADC1", 7), "out_i1": ("ADC1", 2),
}


#: HMJ boards have PV 2 and the output currents on the respective other ADC
HMJ_LAYOUT = {**HMA_LAYOUT, "pv_v1": ("ADC1", 2), "pv_i1": ("ADC1", 1), "out_i0": ("ADC2", 5), "out_i1": ("ADC2", 12)}


#: B2500 v1 (HMB V121-V144): no output voltage channels; output current 31 mA/count, PV current 8 mA/count
HMB_LAYOUT = {
    "pv_v0": ("ADC1", 3), "pv_i0": ("ADC2", 4), "pv_v1": ("ADC2", 5), "pv_i1": ("ADC2", 12),
    "out_i0": ("ADC1", 1), "out_i1": ("ADC1", 2),
}


#: the heatsink NTCs, on the same channels in every build
HEATSINK_LAYOUT = {"heatsink0": ("ADC2", 8), "heatsink1": ("ADC2", 9)}

#: what a broken or shorted battery NTC looks like to the front end, kOhm
NTC_FAULT_KOHM = {"open": 1e6, "short": 0.0}


def v_to_adc(volts: float) -> int:
    return max(0, min(4095, int(round((volts * 1000 - 32) / 25))))


def pv_i_to_adc(amps: float, ma_per_count: float = 8.25) -> int:
    return max(0, min(4095, int(round(amps * 1000 / ma_per_count))))


def out_i_to_adc(amps: float, ma_per_count: float = 5.9) -> int:
    off = 5 if ma_per_count == 5.9 else 0
    return max(0, min(4095, int(round(OUT_ZERO + (amps * 1000 - off) / ma_per_count))))


def heatsink_adc(temp_c: float) -> int:
    """NTC 10 kOhm (B 3950) to ground against 3.09 kOhm (fits the firmware's table)."""
    r = 10.0 * math.exp(3950 * (1 / (temp_c + 273.15) - 1 / 298.15))
    return int(round(4096 * r / (r + 3.09)))


def afe_ntc_kohm(temp_c: float) -> float:
    return 10.0 * math.exp(3435 * (1 / (temp_c + 273.15) - 1 / 298.15))


class PvArray:
    """A PV string with an exponential I-V curve, scaled to a peak power."""

    def __init__(self, peak_w: float = 0.0, voc: float = 45.0):
        self.voc = voc
        self.a = 0.075 * voc
        self._norm = 1.0 / (math.exp(voc / self.a) - 1)
        vs = [voc * k / 400 for k in range(401)]
        self._pmax_unit, self.vmp = max((v * self._shape(v), v) for v in vs)
        self.set_peak(peak_w)

    def _shape(self, v: float) -> float:
        return max(0.0, 1.0 - (math.exp(v / self.a) - 1) * self._norm)

    def set_peak(self, peak_w: float) -> None:
        self.peak_w = max(0.0, peak_w)
        self.isc = self.peak_w / self._pmax_unit

    def current(self, v: float) -> float:
        return self.isc * self._shape(v) if v < self.voc else 0.0

    def backed_off(self, v: float, p_max: float) -> Tuple[float, float]:
        """The operating point above ``v`` and the MPP where the array gives ``p_max``."""
        lo, hi = max(v, self.vmp), self.voc
        for _ in range(30):
            mid = (lo + hi) / 2
            if mid * self.current(mid) > p_max:
                lo = mid
            else:
                hi = mid
        return hi, self.current(hi)

    def voltage_for(self, i: float) -> float:
        """Voltage where the curve delivers ``i`` (bisection)."""
        lo, hi = 0.0, self.voc
        for _ in range(30):
            mid = (lo + hi) / 2
            if self.current(mid) > i:
                lo = mid
            else:
                hi = mid
        return (lo + hi) / 2


class PvConverter:
    """PV input: regulates the PV voltage to the PWM setpoint under the PWM current limit."""

    def __init__(self, array: PvArray, efficiency: float = 0.97, tau_s: float = 0.02):
        self.array = array
        self.efficiency = efficiency
        self.tau = tau_s
        self.v = 0.0
        self.i = 0.0
        self.v_ref = 0.0
        self.i_lim = 0.0
        self.enabled = False

    def set_refs(self, ccr_v: float, ccr_i: float) -> None:
        """The references as duty cycles in counts of 4000."""
        self.v_ref = max(0.0, (4374 - ccr_v) * 500 / 31 / 1000)
        self.i_lim = max(0.0, (4224 - ccr_i) / 0.2793 / 1000)

    def step(self, dt: float, v_batt: float) -> None:
        arr = self.array
        if arr.isc <= 0:
            tv, ti = 0.0, 0.0
        elif not self.enabled or self.v_ref >= arr.voc:
            tv, ti = arr.voc, 0.0
        else:
            tv = self.v_ref
            ti = arr.current(tv)
            # the current limit is on the battery side: past it the converter
            # backs off towards open circuit
            p_max = self.i_lim * v_batt / self.efficiency
            if tv * ti > p_max:
                tv, ti = arr.backed_off(tv, p_max)
        k = 1 - math.exp(-dt / self.tau)
        self.v += (tv - self.v) * k
        self.i += (ti - self.i) * k


    def curtail(self, dc_w: float) -> None:
        """The bus takes no more than ``dc_w`` from this converter."""
        if self.dc_power > dc_w:
            self.v, self.i = self.array.backed_off(self.v, dc_w / self.efficiency)

    @property
    def power(self) -> float:
        return self.v * self.i

    @property
    def dc_power(self) -> float:
        """Into the battery bus, W."""
        return self.power * self.efficiency


class MicroInverterInput:
    """One DC input of a microinverter: an MPP tracker on its input voltage
    (a sweep of the whole range at start-up, and every ``rescan_s`` if set,
    then perturb-and-observe on the power averaged over each step), a cap on
    its DC power, and a dropout below ``drop_w``.  With a cap of 0, or
    :attr:`connected` False, nothing hangs on the output."""

    def __init__(self, max_w: float = 400.0, v_min: float = 16.0, v_max: float = 58.0,
                 step_v: float = 0.5, period_s: float = 0.5, scan_step_v: float = 1.0,
                 rescan_s: Optional[float] = None, efficiency: float = 0.955):
        self.max_w = max_w
        #: False: the input is unplugged (or the inverter has lost its grid)
        self.connected = True
        self.v_min = v_min
        self.v_max = v_max
        self.step_v = step_v
        self.period = period_s
        self.scan_step = scan_step_v
        self.rescan_s = rescan_s
        self.efficiency = efficiency
        self.v_set = v_max
        #: seconds of input voltage before the inverter connects
        self.start_s = 10.0
        #: below this DC power for ``drop_s`` the inverter disconnects (and later
        #: restarts with a fresh sweep); an assumption, not measured
        self.drop_w = 10.0
        self.drop_s = 10.0
        self._low_s = 0.0
        self.dir = -1.0
        self.p_prev = 0.0
        self.p_dc = 0.0
        self._t = 0.0
        self._e = 0.0
        self._offered = 0.0
        self._since_scan = 0.0
        self.scanning = False
        self._best = (0.0, v_max)

    @property
    def takes_power(self) -> bool:
        return self.connected and self.max_w > 0

    def starved(self, dt: float, p_dc: float) -> bool:
        """True once the input power has been below ``drop_w`` for ``drop_s``
        (an inverter whose own cap is that low lives with less)."""
        low = p_dc < min(self.drop_w, 0.5 * self.max_w)
        self._low_s = self._low_s + dt if low and not self.scanning else 0.0
        if self._low_s >= self.drop_s:
            self._low_s = 0.0
            return True
        return False

    def start(self, v_open: float) -> None:
        """Input voltage appeared: sweep down from the open-circuit voltage."""
        self._low_s = 0.0
        self.v_set = min(self.v_max, v_open)
        self.scanning = True
        self._best = (0.0, self.v_set)
        self._t = self._e = self._offered = self._since_scan = 0.0

    def track(self, dt: float, p_dc: float, offered: Optional[float] = None) -> None:
        """``p_dc``: what the inverter takes, W; ``offered``: what the source would
        give at this voltage, if that is more."""
        self.p_dc = p_dc
        self._t += dt
        self._e += p_dc * dt
        self._offered += (p_dc if offered is None else offered) * dt
        self._since_scan += dt
        if self._t < self.period:
            return
        p, offered = self._e / self._t, self._offered / self._t
        self._t = self._e = self._offered = 0.0
        if self.scanning:
            if p > self._best[0]:
                self._best = (p, self.v_set)
            if self.v_set - self.scan_step >= self.v_min:
                self.v_set -= self.scan_step
                return
            self.scanning = False
            self.v_set = self._best[1]
            self.p_prev, self.dir = 0.0, 1.0
            self._since_scan = 0.0
            return
        if self.rescan_s and self._since_scan >= self.rescan_s:
            self.start(self.v_max)
            return
        if offered > self.max_w:
            self.v_set -= self.step_v                # limit: move off the MPP
            self.dir = -1.0
        else:
            if p <= self.p_prev:
                self.dir = -self.dir
            self.v_set += self.dir * self.step_v
        self.v_set = min(self.v_max, max(self.v_min, self.v_set))
        self.p_prev = p

    @property
    def ac_power(self) -> float:
        return self.p_dc * self.efficiency


class OutputStage:
    """B2500 output: a current source (DAC reference) into the inverter input.

    ``offset_a`` is the current loop's offset (DAC against current-sense amplifier;
    an estimate).  The firmware computes the DAC value rounding down, so with an
    exact loop the measured current settles one count below the target.  The
    old-layout builds wait for the measured current to reach their 2 A start
    current without a margin (the new-layout builds aim 70 mA above it), and
    stay at 2 A unless the loop errs on the high side."""

    def __init__(self, inverter: MicroInverterInput, v_max: float = 60.0, slew_a_per_s: float = 40.0,
                 efficiency: float = 0.97, offset_a: float = 0.01):
        self.inv = inverter
        self.offset_a = offset_a
        self.v_max = v_max
        self.slew = slew_a_per_s
        self.efficiency = efficiency
        self.i_lim = 0.0
        self.i = 0.0
        self.v = 0.0
        self.enabled = False
        self.powered_s = 0.0

    @property
    def demand(self) -> float:
        """The most it would take from the battery bus now, W."""
        if not self.enabled or not self.inv.takes_power:
            return 0.0
        return min(self.i_lim * self.v_max, self.inv.max_w) / self.efficiency

    def set_dac(self, dac: int, zero: int = OUT_ZERO) -> None:
        self.i_lim = max(0.0, ((dac - zero) * 5.9 + 5) / 1000 + self.offset_a)

    def step(self, dt: float, dc_max: float = math.inf) -> None:
        """``dc_max``: what the battery bus can supply, W."""
        inv = self.inv
        if not self.enabled or dc_max <= 0:
            self.powered_s = 0.0
            self.i = 0.0
            self.v *= math.exp(-dt / 0.5)             # input capacitors discharge
            inv.track(dt, 0.0)
            return
        if not inv.takes_power:
            self.powered_s = 0.0
            self.v, self.i = self.v_max, 0.0
            inv.track(dt, 0.0)
            return
        if self.powered_s < inv.start_s <= self.powered_s + dt:
            # connects: tracking starts from the open-circuit voltage downwards
            inv.start(self.v_max)
        self.powered_s += dt
        if self.powered_s < inv.start_s:
            # the inverter waits before it starts drawing power
            source, v = 0.0, self.v_max
        else:
            # CC/CV source: up to the current limit below v_max, tailing off above
            v = min(inv.v_set, self.v_max)
            source = self.i_lim * max(0.0, min(1.0, 1.0 - (inv.v_set - self.v_max) / 2))
        d = self.slew * dt
        self.i += max(-d, min(d, source - self.i))
        self.v = v
        if v > 0:
            # the inverter takes no more than its limit, whatever the source could give
            self.i = min(self.i, dc_max * self.efficiency / v, inv.max_w / v)
        inv.track(dt, self.v * self.i, min(v * source, dc_max * self.efficiency))
        if self.powered_s >= inv.start_s and inv.starved(dt, self.v * self.i):
            self.powered_s = 0.0                      # disconnected: restart sequence

    @property
    def power(self) -> float:
        return self.v * self.i

    @property
    def dc_power(self) -> float:
        """Taken from the battery bus, W (negative)."""
        return -self.power / self.efficiency


class SwitchedOutput:
    """B2500 v1 (HMB) output: no converter, just switches.  The battery
    (PB15 output 1 / PB14 output 2) or, on output 2, the PV2 panel in
    pass-through mode (PB12) is connected straight to the microinverter.
    HMA and HMJ have such a path for each panel, next to their converters
    (:attr:`B2500Plant.direct`); ``battery_on`` stays False there."""

    def __init__(self, inverter: MicroInverterInput, ramp_w_per_s: float = 50.0):
        self.inv = inverter
        self.ramp = ramp_w_per_s
        self.battery_on = False
        self.passthrough: Optional[PvArray] = None

        self.i_lim = 0.0
        self.v = 0.0
        self.i = 0.0
        self.p = 0.0
        self.powered_s = 0.0
        self._source = None

    @property
    def enabled(self) -> bool:
        """The firmware has connected the battery or a panel to it."""
        return self.battery_on or self.passthrough is not None

    @property
    def demand(self) -> float:
        """The most it would take from the battery bus now, W."""
        panel = self.passthrough is not None and self.passthrough.isc > 0
        return self.inv.max_w if self.battery_on and not panel and self.inv.takes_power else 0.0

    def set_dac(self, dac: int, zero: int = OUT_ZERO) -> None:
        pass

    def disconnect(self) -> None:
        """Hand the inverter back to its output converter without ticking it twice."""
        self._source = None
        self.p = self.i = self.v = self.powered_s = 0.0

    def step(self, dt: float, v_batt: float = 0.0, dc_max: float = math.inf) -> None:
        """``dc_max``: what the battery bus can supply, W (pass-through does not use it)."""
        inv = self.inv
        arr = self.passthrough if self.passthrough is not None and self.passthrough.isc > 0 else None
        source = "pv" if arr is not None else ("battery" if self.battery_on and dc_max > 0 else None)
        if source != self._source:
            self._source = source
            self.powered_s = 0.0
            self.p = 0.0
        if source is None:
            self.i = self.p = 0.0
            self.v *= math.exp(-dt / 0.5)
            inv.track(dt, 0.0)
            return
        if not inv.takes_power:
            self.powered_s = 0.0
            self.v = arr.voc if arr is not None else v_batt
            self.i = self.p = 0.0
            inv.track(dt, 0.0)
            return
        if self.powered_s < inv.start_s <= self.powered_s + dt:
            inv.start(arr.voc if arr is not None else inv.v_max)
        self.powered_s += dt
        limited = False
        if source == "pv":
            if self.powered_s < inv.start_s:
                self.v, self.i = arr.voc, 0.0
            else:
                self.v = min(inv.v_set, arr.voc)
                self.i = arr.current(self.v)
                limited = self.v * self.i > inv.max_w
                if limited:                           # takes less than the panel has: its voltage rises
                    self.v, self.i = arr.backed_off(self.v, inv.max_w)
            self.p = self.v * self.i
        else:
            # a battery is a stiff source: the inverter simply ramps to its limit
            self.v = v_batt
            target = inv.max_w if self.powered_s >= inv.start_s else 0.0
            self.p += max(-self.ramp * dt * 4, min(self.ramp * dt, target - self.p))
            self.p = min(self.p, dc_max)
            self.i = self.p / v_batt if v_batt else 0.0
        inv.p_dc = self.p
        if source == "pv" and (inv.scanning or not limited):   # at its limit it has nothing to look for
            inv.track(dt, self.p)

    @property
    def power(self) -> float:
        return self.p

    @property
    def dc_power(self) -> float:
        """Taken from the battery, W (negative); pass-through power does not touch it."""
        return -self.p if self._source == "battery" else 0.0


class ExtensionPack:
    """An extension battery pack on the B2500's UART5 bus: it answers the main
    unit's poll for its index (1 or 2) from its own pack model.  The power it
    carries is shared out by :class:`B2500Plant` (packs in parallel on the bus).

    Its own protection stops the discharge at ``CUT_LOW_V`` and the charge at
    ``CUT_HIGH_V`` of any cell, until the cell is back at the release voltage, and
    outside the :class:`~.battery.TemperatureLimits`.  The limits of a real
    extension pack are not known: the voltages are close to where HMJ-2 116 stops
    the main pack."""

    REPLY_MS = 20.0
    CUT_LOW_V, RELEASE_LOW_V = 2.60, 3.00
    CUT_HIGH_V, RELEASE_HIGH_V = 3.65, 3.45

    def __init__(self, emu, index: int, pack: LfpPack, uart: str = "UART5"):
        from ..b2500bus import FrameParser
        self.emu, self.index, self.pack = emu, index, pack
        self.uart = emu.machine.bus.get(uart)
        self.uart.line_baud = 9600
        self.parser = FrameParser()
        self.answered = 0
        #: False: unplugged; it neither answers nor carries current
        self.connected = True
        #: what the pack allows: bit 0 discharge, bit 1 charge
        self.fets = 3
        self._volts = 3
        self.temperature = TemperatureLimits()
        self.protect()
        self.uart.tx_listeners.append(self._on_tx)

    def protect(self) -> None:
        lo, hi = self.pack.min_cell_v(), self.pack.max_cell_v()
        if lo < self.CUT_LOW_V:
            self._volts &= ~1
        elif lo > self.RELEASE_LOW_V:
            self._volts |= 1
        if hi > self.CUT_HIGH_V:
            self._volts &= ~2
        elif hi < self.RELEASE_HIGH_V:
            self._volts |= 2
        t = self.temperature
        t.update(self.pack.temp_c)
        self.fets = self._volts & (t.discharge | t.charge << 1)

    def _on_tx(self, data: bytes) -> None:
        for f in self.parser.feed(data):
            if f[3] == 0x30 + self.index and len(f) == 14:
                self.emu.machine.clock.after_ms(self.REPLY_MS, self._reply, "ext-pack")
            elif f[3] == 0x35 + self.index and len(f) >= 8:
                self.emu.machine.clock.after_ms(self.REPLY_MS, lambda req=f: self._link(req), "ext-pack")

    def _link(self, request: bytes) -> None:
        from ..b2500bus import link_reply
        if not self.connected:
            return
        self.uart.inject(link_reply(request, self.pack.current_a * 1000, self.fets))

    def _reply(self) -> None:
        from ..b2500bus import pack_reply
        if not self.connected:
            return
        p = self.pack
        v = p.voltage
        self.uart.inject(pack_reply(self.index, [c * 1000 for c in p.cell_voltages], v * 1000, p.current_a * 1000,
                                    v * p.current_a, [p.temp_c] * 5, p.soc * 100, self.fets))
        self.answered += 1


#: board -> (ADC channel of each signal, PV current scale in mA per count).  The channels are what every
#: published build for the board reads.  The scale is not certain: HMA builds up to V214 and from V241 on count
#: with 8.0, the others with 8.25, on the same board
BOARDS = {"HMB": (HMB_LAYOUT, 8.0), "HMA": (HMA_LAYOUT, 8.25), "HMJ": (HMJ_LAYOUT, 8.25)}


def board_of_type(device_type: str) -> str:
    """The board of a device type.  HMD is taken for an HMB and the others (HMF, HMK) for an HMA, as the
    firmware for those lists them too; their boards were not seen."""
    family = device_type[:3].upper()
    return family if family in BOARDS else "HMB" if family == "HMD" else "HMA"


class BoardStore:
    """Keeps which board a device has in its state directory: an update does not change it."""

    def __init__(self, path: str):
        self.path, self.board = path, None

    def load(self) -> Optional[str]:
        try:
            with open(self.path) as f:
                board = json.load(f)["board"]
            if board in BOARDS:
                return board
            raise ValueError(f"no board {board!r}")
        except FileNotFoundError:
            return None
        except (OSError, ValueError, KeyError, TypeError) as e:
            log.warning("ignoring %s: %s", self.path, e)
            return None

    def save(self) -> None:
        if self.board is None:
            return
        tmp = self.path + ".tmp"
        with open(tmp, "w") as f:
            json.dump({"board": self.board}, f)
        os.replace(tmp, self.path)


class PackStore:
    """Keeps the packs (charge and polarisation per cell, temperature, counters)
    in the state directory, next to the flash the firmware's settings are in."""

    def __init__(self, path: str, packs: Sequence[LfpPack]):
        self.path, self.packs = path, packs

    def load(self) -> bool:
        """Put the saved state into the packs; False if there is none for the main pack."""
        try:
            with open(self.path) as f:
                saved = json.load(f)["packs"]
            fits = [len(s["cells"]) == len(p.cells) for p, s in zip(self.packs, saved)]
            if not fits or not all(fits):
                raise ValueError("saved with other packs")
            values = [([[float(c[k]) for k in ("soc", "over", "v_rc")] for c in s["cells"]],
                       [float(s[k]) for k in ("temp_c", "charged_ah", "discharged_ah")]) for s in saved]
        except FileNotFoundError:
            return False
        except (OSError, ValueError, KeyError, TypeError) as e:
            log.warning("ignoring %s: %s", self.path, e)
            return False
        for p, (cells, totals) in zip(self.packs, values):
            for c, state in zip(p.cells, cells):
                c.soc, c.over, c.v_rc = state
            p.temp_c, p.charged_ah, p.discharged_ah = totals
            p.soc = p.mean_soc
        return True

    def save(self) -> None:
        packs = [{"temp_c": p.temp_c, "charged_ah": p.charged_ah, "discharged_ah": p.discharged_ah,
                  "cells": [{"soc": c.soc, "over": c.over, "v_rc": c.v_rc} for c in p.cells]} for p in self.packs]
        tmp = self.path + ".tmp"                    # a failed write leaves the state of the run before
        with open(tmp, "w") as f:
            json.dump({"packs": packs}, f, indent=1)
        os.replace(tmp, self.path)


class B2500Plant:
    """Everything around the MCU: battery + AFE, two PV inputs, two outputs.

    With a state directory the packs are saved with the flash; ``resume`` starts
    from the saved ones instead of the state ``pack`` and ``extension_packs`` have."""

    STANDBY_W = 4.0

    def __init__(self, emu, pack: Optional[LfpPack] = None, pv: Sequence[float] = (0.0, 0.0),
                 inverter_w: Sequence[float] = (400.0, 400.0), heatsink_c: Union[float, Sequence[float], None] = None,
                 extension_packs: Sequence[LfpPack] = (), afe_protection: bool = True, resume: bool = False,
                 direct_pv: bool = False):
        self.emu = emu
        m = emu.machine
        self.m = m
        #: ``HMB``, ``HMA`` or ``HMJ``: what the MCU's pins are wired to, whatever firmware runs
        self.board = self._choose_board()
        self.pack = pack or LfpPack(cells_n=14, capacity_ah=50.0, soc=0.5)
        #: extension packs on UART5, in parallel with the main pack on the battery bus
        self.ext_packs = list(extension_packs)[:2]
        for q in [self.pack] + self.ext_packs:
            if q.runaway is None:
                q.runaway = True
        resumed = False
        if getattr(emu, "state_dir", None):
            store = PackStore(os.path.join(emu.state_dir, "packs.json"), [self.pack] + self.ext_packs)
            resumed = resume and store.load()
            if resumed:
                log.info("packs resumed from %s at %.1f %%", store.path, self.pack.soc * 100)
            emu.persist.append(store)
        # the firmware keeps its SOC in its settings record.  A device that goes on from a run before has its
        # own, right or not: HMJ-2 116 does not store the SOC while it runs (seen over 400 s and 4 %), and it
        # clears the mark that the stored one is valid, so after a power cut it estimates from the cell voltage
        from ..profiles import set_b2500_soc, stored_b2500_record
        if resumed and stored_b2500_record(emu) and not getattr(emu, "v1_record", None):
            log.info("the settings record stays as the firmware left it: its SOC can differ from the packs'")
        elif not set_b2500_soc(emu, self.pack.soc * 100):
            log.warning("no settings record to put the pack's SOC in: the firmware starts from its own idea of it, "
                        "not from %.0f %%", self.pack.soc * 100)
        m.bus.get("UART5").line_baud = 9600             # the pack bus, on every version (see b2500bus)
        self.ext = [ExtensionPack(emu, k + 1, p) for k, p in enumerate(self.ext_packs)]
        state = getattr(emu, "state_dir", None)
        self.afe = Sh367309(protection=afe_protection, machine=m,
                            path=os.path.join(state, "afe.json") if state else None)
        if state:
            emu.persist.append(self.afe)
        m.bus.get("GPIOA").drive_watchers.append((VPRO_PIN, lambda level: self.afe.set_vpro(level == 1)))
        #: the clock chip; None on hardware v1, whose firmware (HMB) uses none
        self.clock_chip: Optional[Ds1302] = None
        if self.board != "HMB":
            self.clock_chip = Ds1302(m, path=os.path.join(state, "ds1302.json") if state else None)
            self.clock_chip.attach(m.bus.get("GPIOB"), *DS1302_PINS)
            if state:
                emu.persist.append(self.clock_chip)
        self._afe_t = 0.0
        #: balancing resistance, Ohm: the chip's internal one; whether the board adds
        #: external resistors (and more current) is not known
        self.bleed_ohm = BALANCE_OHM
        m.bus.get("I2C2").devices[self.afe.address] = self.afe
        self.arrays = [PvArray(p) for p in pv]
        self.pv = [PvConverter(a) for a in self.arrays]
        self.inverters = [MicroInverterInput(w) for w in inverter_w]
        #: B2500 v1 (HMB): switched outputs, no DAC, no output voltage sensing
        self.v1 = self.board == "HMB"
        #: PV1 to output 1 (PB13) and PV2 to output 2 (PB12), past the converters.  Each shares its
        #: inverter with the output stage of the same number; only one of the two advances it.
        if self.v1 and direct_pv:
            raise ValueError("v1 already models its single PV2 switch")
        self.direct = [SwitchedOutput(inv) for inv in self.inverters] if direct_pv else []
        if self.v1:
            self.out = [SwitchedOutput(inv) for inv in self.inverters]
        else:
            self.out = [OutputStage(inv) for inv in self.inverters]
        #: heatsink temperature, degC: one for both sides, (side 1, side 2), or None =
        #: the pack's ambient temperature.  It does not follow the load: the board's
        #: thermal resistance is not known
        self.heatsink_c = heatsink_c
        #: the faults in force, name -> value (see :meth:`override`)
        self.overrides: Dict[str, Union[float, str]] = {}
        self.adc = {}
        self._wire()
        self._refresh_adc()
        for name in ("ADC1", "ADC2"):
            m.bus.get(name).provider = self._sample
        self.tim8 = m.bus.get("TIM8")
        self.tim2 = m.bus.get("TIM2")
        self.dac = m.bus.get("DAC")
        self.gpiob = m.bus.get("GPIOB")
        self.dt = 0.01
        self._sense(self.afe)
        self._schedule()

    def _image_board(self) -> Optional[str]:
        """The board that the firmware is for; None if it reads no signals (V221.1, which HMJ V101 is too, only
        replaces the bootloader)."""
        from ..analysis.b2500 import board_family
        if self.emu.profile.name == "b2500-v1":
            return "HMB"
        return board_family(getattr(self.emu, "image", b""), self.emu.base)

    def _choose_board(self) -> str:
        """The board of the run before, else the one of the device type that was asked for, else the one that
        the firmware is for."""
        emu = self.emu
        want = getattr(emu, "device_type", None)
        want = want and board_of_type(want)
        fits = self._image_board()
        self._board_store = BoardStore(os.path.join(emu.state_dir, "board.json")) if getattr(emu, "state_dir", None) else None
        before = self._board_store.load() if self._board_store else None
        board = before or want or fits
        #: neither the user nor a firmware has told yet; the next one that runs does
        self._board_open = board is None
        if self._board_store:
            self._board_store.board = board
            emu.persist.append(self._board_store)
        if before and want and before != want:
            log.warning("the device in this state directory has an %s board and stays one: --device-type %s is for a "
                        "new device", before, emu.device_type)
        if board is None:
            log.warning("this firmware does not tell which board it is for: taken for an HMA until another one runs; "
                        "--device-type HMJ-2 makes it an HMJ")
        getattr(emu, "program_hooks", []).append(self._program_changed)
        self._warn_of_other_board(board, fits)
        return board or "HMA"

    @staticmethod
    def _warn_of_other_board(board: Optional[str], fits: Optional[str]) -> None:
        if board and fits and board != fits:
            log.warning("the firmware is for an %s board, but this is an %s: it reads some signals from the wrong pins",
                        fits, board)

    def _program_changed(self) -> None:
        """An update runs now.  The board stays, unless nothing has told yet which one it is."""
        fits = self._image_board()
        if self._board_open and fits:
            self._board_open, self.board = False, fits
            self._wire()
            if self._board_store:
                self._board_store.board = fits
        self._warn_of_other_board(None if self._board_open else self.board, fits)

    def _wire(self) -> None:
        #: signal -> (ADC, channel), and the PV current scale, mA per ADC count
        self.layout, scale = BOARDS[self.board]
        self.pv_i_ma = [scale, scale]

    # -- MCU side
    def _sample(self, adc: str, ch: int) -> Optional[int]:
        return self.adc.get((adc, ch))

    @property
    def heatsinks(self) -> Tuple[float, float]:
        """Temperature of each side's heatsink, degC."""
        t = self.pack.ambient_c if self.heatsink_c is None else self.heatsink_c
        return tuple(t) if isinstance(t, (tuple, list)) else (t, t)

    def _refresh_adc(self) -> None:
        pv, out = list(self.pv), list(self.out)
        for k, path in enumerate(self.direct):
            if path.enabled:            # one line from the panel to the inverter: both sides' sensors see it
                pv[k] = out[k] = path

        values = {
            "pv_v0": v_to_adc(pv[0].v), "pv_i0": pv_i_to_adc(pv[0].i, self.pv_i_ma[0]),
            "pv_v1": v_to_adc(pv[1].v), "pv_i1": pv_i_to_adc(pv[1].i, self.pv_i_ma[1]),
        }
        if self.v1:
            values.update(out_i0=out_i_to_adc(out[0].i, 31.0), out_i1=out_i_to_adc(out[1].i, 31.0))
        else:
            values.update(out_v0=v_to_adc(out[0].v), out_i0=out_i_to_adc(out[0].i),
                          out_v1=v_to_adc(out[1].v), out_i1=out_i_to_adc(out[1].i))
        values.update(zip(HEATSINK_LAYOUT, (heatsink_adc(t) for t in self.heatsinks)))
        values.update({sig: v for sig, v in self.overrides.items() if sig in values})
        self.adc = {pin: values[sig] for sig, pin in self.adc_layout.items()}

    @property
    def adc_layout(self) -> Dict[str, Tuple[str, int]]:
        """Signal -> (ADC, channel)."""
        return {**self.layout, **HEATSINK_LAYOUT}

    #: full scale of the references: the counts per PWM period the firmware uses (auto-reload 3999)
    PWM_COUNTS = 4000
    #: slowest PWM that the references' filters are taken to smooth, Hz (assumed; the firmware uses 36 kHz)
    PWM_MIN_HZ = 1000

    def _no_pwm(self, tim, outputs: int) -> Optional[str]:
        """Why channels 3 and 4 of ``tim`` give no references, or None."""
        r = tim.regs
        if not self.m.bus.gate.enabled(tim.name):
            return "no clock"
        if outputs and not tim.read32(0x44) & outputs:
            return "outputs off"
        if r.get(0x20, 0) >> 8 & 0x11 != 0x11:
            return "channels off"
        mode = r.get(0x1C, 0)
        if mode & 0x303:
            return "channels are inputs"
        if not mode & 0x40 or not mode & 0x4000:        # OCxMD 0-3; 4 and 5 force a level
            return "no PWM mode"
        if not mode & 0x2020:                           # both forced: the counter does not matter
            return None
        if not r.get(0x00, 0) & 1:
            return "counter off"
        if not tim._top():
            return "auto-reload is 0"
        hz = self.m.clock.hz / (tim.period() * (1 + tim.centre))
        return f"a PWM of {hz:.3g} Hz" if hz < self.PWM_MIN_HZ else None

    def _check_pins(self) -> None:
        """Strict mode: a converter gets its enable and its references only from pins and
        blocks that are set up; the registers behind them are not enough."""
        gb = self.gpiob
        pwm = [("TIM8", self._no_pwm(self.tim8, 0x8000)), ("TIM2", self._no_pwm(self.tim2, 0))]
        for k, c in enumerate(self.pv):
            if c.enabled and pwm[k][1]:
                self.m.violation("power stage", f"pv{k}", f"PV converter {k + 1} is on, but {pwm[k][0]} gives it no "
                                 f"references ({pwm[k][1]})")
                c.enabled = False
        pins = [(6, "PV converter 1"), (7, "PV converter 2"), (15, "output 1"), (14, "output 2")]
        for k, path in enumerate(self.direct):
            pins.append((13 - k, "direct PV"))
            if path.enabled and (self._pin(6 + k) or self._pin(15 - k)):
                self.m.violation("power stage", f"direct{k}", f"PV{k + 1} direct switch and converter both on")
        if not self.v1 and not self.direct:
            for k in range(2):
                if self._pin(13 - k):
                    self.m.violation("power stage", f"direct{k}", f"PB{13 - k} connects PV{k + 1} straight to output "
                                     f"{k + 1}; without direct_pv=True the panel gives nothing", note=True)
        for pin, what in pins + ([(12, "pass-through")] if self.v1 else []):
            if gb.pin_out(pin) and not self._pin(pin):
                self.m.violation("power stage", f"pb{pin}", f"PB{pin} ({what}) is set, but is no output")

    def _pin(self, pin: int) -> bool:
        """Whether the MCU switches on what hangs on PB``pin``."""
        gb = self.gpiob
        if self.m.strict and (not gb.mode(pin) & 3 or gb.mode(pin) & 8):      # an input, or driven by a peripheral
            return False
        return bool(gb.pin_out(pin))

    def _read_refs(self) -> None:
        t8, t2, full = self.tim8.pwm_duty, self.tim2.pwm_duty, self.PWM_COUNTS
        self.pv[0].set_refs(t8(3) * full, t8(4) * full)
        self.pv[1].set_refs(t2(4) * full, t2(3) * full)
        d = self.dac.regs
        en = d.get(0x00, 0)
        self.out[0].set_dac(d.get(0x2C, 0) if en & 1 else 0)         # DATO1, DATO2
        self.out[1].set_dac(d.get(0x30, 0) if en & 0x10000 else 0)
        for k in range(2):
            self.pv[k].enabled = self._pin(6 + k)       # PB6/PB7: PV converters
        if self.v1:
            self.out[0].battery_on = self._pin(15)      # PB15: battery to output 1
            self.out[1].battery_on = self._pin(14)      # PB14: battery to output 2
            self.out[1].passthrough = self.arrays[1] if self._pin(12) else None   # PB12: PV2 to output 2
        else:
            for k in range(2):
                self.out[k].enabled = self._pin(15 - k)     # PB15: output 1, PB14: output 2
        for k, path in enumerate(self.direct):              # PB13: PV1 to output 1, PB12: PV2 to output 2
            path.passthrough = self.arrays[k] if self._pin(13 - k) else None
        if self.m.strict:
            self._check_pins()

    def _sense(self, afe: Sh367309) -> None:
        ov = self.overrides
        afe.set_cells_mv([ov.get(f"cell{k}", v * 1000) for k, v in enumerate(self.pack.cell_voltages, 1)])
        for k in range(3):
            t = ov.get(f"ntc{k + 1}", self.pack.temp_c)
            afe.set_ntc_kohm(k, NTC_FAULT_KOHM[t] if t in NTC_FAULT_KOHM else afe_ntc_kohm(t))
        afe.set_current(ov.get("current", self.pack.current_a), RSENSE_OHM)

    # -- physics
    def _schedule(self) -> None:
        self.m.clock.after_ms(self.dt * 1000, self._tick, "b2500-plant")

    def _tick(self) -> None:
        self._schedule()
        dt = self.dt
        self._read_refs()
        vb = self.pack.voltage
        through = self.passthrough_on
        for k, path in enumerate(self.direct):
            if path.enabled:
                path.step(dt)
                # The same inverter can drop out on weak sunlight even
                # while the firmware keeps the direct switch closed.
                if path.powered_s >= path.inv.start_s and path.inv.starved(dt, path.power):
                    path.powered_s = 0.0
                self.pv[k].v, self.pv[k].i = path.v, 0.0
                stage = self.out[k]
                stage.i = stage.v = stage.powered_s = 0.0
            else:
                path.disconnect()
        for k, c in enumerate(self.pv):
            if self.direct and self.direct[k].enabled:
                continue
            if not (through and c is self.pv[1]):
                c.step(dt, vb)
        if through:
            self.pv[1].i = 0.0                        # the panel hangs on output 2, not on its converter
        solar = sum(c.dc_power for c in self.pv)
        # no pack to discharge: the outputs share what the PV leaves
        spare = math.inf if self._packs(charge=False) else max(0.0, solar - self.STANDBY_W)
        alive = 1e-6 if spare > 0 else 0.0
        # A bypassed stage neither draws nor reserves power from the bus.
        outputs = self.out
        if self.direct:
            outputs = [o for k, o in enumerate(self.out) if not self.direct[k].enabled]
        for k, o in enumerate(outputs):
            # an even share, and what the outputs after it cannot use; one that takes
            # nothing keeps its voltage as long as there is any PV
            rest = outputs[k + 1:]
            dc_max = max(spare / (1 + len(rest)), spare - sum(x.demand for x in rest), alive)
            o.step(dt, vb, dc_max) if self.v1 else o.step(dt, dc_max)
            spare += o.dc_power
        if through:
            self.pv[1].v = self.out[1].v              # one panel, one voltage
        used = self.STANDBY_W - sum(o.dc_power for o in self.out)
        if solar > used and not self._packs(charge=True):
            for c in self.pv:                         # no pack to charge: the converters back off to what is used
                c.curtail(c.dc_power * used / solar)
            solar = used
        p = solar - used
        # the packs that take part share the bus power by capacity (the main pack's share is what
        # its front end sees); currents between packs of different voltage are not modelled
        live = self._packs(charge=p > 0)
        total_ah = sum(q.capacity_ah for q in live)
        for q in [self.pack] + self.ext_packs:
            i = q.current_for_power(p * q.capacity_ah / total_ah) if any(q is x for x in live) else 0.0
            q.step(dt, i, self._bleed() if q is self.pack else None)
        for x in self.ext:
            x.protect()
        self._afe_t += dt
        if self._afe_t > self.afe.CYCLE_S - dt / 2:
            self._sense(self.afe)
            self.afe.cycle(self._afe_t)
            self._afe_t = 0.0
        self._refresh_adc()

    def _bleed(self) -> Optional[List[float]]:
        """The front end's balancing current out of each cell, A."""
        mask = self.afe.balancing()
        if not mask:
            return None
        return [v / self.bleed_ohm * BALANCE_DUTY if mask >> k & 1 else 0.0
                for k, v in enumerate(self.pack.cell_voltages)]

    def _packs(self, charge: bool) -> List[LfpPack]:
        """The packs current can flow into (``charge``) or out of: the main pack
        by its front end's FETs (BSTATUS3 bit 0 discharge, bit 1 charge), the
        extension packs by their own cell limits.  A completely empty or full
        pack drops out too."""
        bit = 2 if charge else 1
        gates = [(self.pack, self.afe.fets())] + [(x.pack, x.fets) for x in self.ext if x.connected]
        return [q for q, fets in gates if fets & bit and (q.can_charge if charge else q.can_discharge)]

    # -- faults
    def check_override(self, name: str, value) -> Tuple[str, Union[float, str, None]]:
        """The name and value :meth:`override` would use; ValueError if there is no such fault."""
        signals = [*self.adc_layout, *(f"cell{k + 1}" for k in range(len(self.pack.cells))), "ntc1", "ntc2", "ntc3",
                   "current"]
        words = {"afe": ("nack", "bad_crc"), "inverter1": ("off",), "inverter2": ("off",),
                 **{f"ext{x.index}": ("off",) for x in self.ext}}
        if name not in signals and name not in words:
            raise ValueError(f"unknown fault {name!r}; there are {', '.join([*signals, *words])}")
        if value is None or value is False or value in ("clear", ""):
            return name, None
        if name in words:
            value = words[name][0] if value is True else value
            if value not in words[name]:
                raise ValueError(f"{name}: expected {' or '.join(words[name])}, not {value!r}")
            return name, value
        if name.startswith("ntc") and isinstance(value, str) and value in NTC_FAULT_KOHM:
            return name, value
        lo, hi, unit = ((0, 4095, "ADC counts") if name in self.adc_layout else (0, 5000, "mV") if name.startswith("cell")
                        else (-50, 150, "degC, open or short") if name.startswith("ntc") else (-250, 250, "A"))
        try:
            v = math.nan if value is True else float(value)
        except (TypeError, ValueError, OverflowError):
            v = math.nan
        if not lo <= v <= hi:
            raise ValueError(f"{name}: expected {lo} to {hi} {unit}, not {value!r}")
        return name, int(v) if name in self.adc_layout else v

    def override(self, name: str, value=None) -> None:
        """Make a sensor or a part fail; ``value`` None makes it work again.
        Only what the firmware sees (or can reach) changes, not the pack behind it:
        to change that, set ``pack.cells[n].soc``, ``pack.temp_c`` or ``heatsink_c``.

        ===============================  =================================================
        ``pv_v0`` .. ``out_i1``,         ADC counts, 0-4095 (names of :attr:`adc_layout`;
        ``heatsink0``, ``heatsink1``     a broken heatsink NTC reads 4095, a shorted one 0)
        ``cell1`` ..                     cell voltage at the front end, mV
        ``ntc1`` .. ``ntc3``             battery temperature, degC, or ``"open"``, ``"short"``
        ``current``                      battery current at the front end, A (+ = charge)
        ``afe``                          ``"nack"``: silent, or ``"bad_crc"``
        ``ext1``, ``ext2``               ``"off"``: extension pack unplugged
        ``inverter1``, ``inverter2``     ``"off"``: nothing connected to the output
        ===============================  ================================================="""
        name, value = self.check_override(name, value)
        if value is None:
            self.overrides.pop(name, None)
        else:
            self.overrides[name] = value
        if name == "afe":
            self.afe.fail = value
        elif name.startswith("ext"):
            next(x for x in self.ext if x.index == int(name[3:])).connected = value is None
        elif name.startswith("inverter"):
            self.inverters[int(name[8:]) - 1].connected = value is None
        self._sense(self.afe)
        self._refresh_adc()

    # -- user side
    def set_pv(self, watts: Sequence[float]) -> None:
        for a, w in zip(self.arrays, watts):
            a.set_peak(w)

    @property
    def passthrough_on(self) -> bool:
        """v1: the PV2 panel is feeding output 2 directly (PB12), past its converter."""
        return self.v1 and self.out[1].passthrough is not None and self.arrays[1].isc > 0

    def _panel_loads(self):
        """What each panel feeds: its converter, or an output past it."""
        if self.direct:
            return [path if path.enabled else c for path, c in zip(self.direct, self.pv)]
        return [self.pv[0], self.out[1] if self.passthrough_on else self.pv[1]]

    @property
    def pv_power(self) -> List[float]:
        """What each panel gives, W, to its converter or directly to the inverter."""
        return [load.power for load in self._panel_loads()]

    @property
    def ac_power(self) -> float:
        return sum(inv.ac_power for inv in self.inverters)

    @property
    def pv_current(self) -> List[float]:
        """What each panel gives, A (see :attr:`pv_power`)."""
        return [load.i for load in self._panel_loads()]

    def status(self) -> dict:
        """The plant's truth, except ``adc`` and ``afe``: what the firmware can read.
        ``pv_on`` and ``out_on`` are the firmware's switches (PB6/7, PB15/14; v1: also PB12)."""
        layout = self.adc_layout
        return {
            "pv_w": [round(w, 1) for w in self.pv_power],
            "pv_v": [round(c.v, 2) for c in self.pv],
            "pv_a": [round(i, 3) for i in self.pv_current],
            "pv_on": [bool(c.enabled) for c in self.pv],
            "pv_ref_v": [round(c.v_ref, 2) for c in self.pv],
            "pv_ilim_a": [round(c.i_lim, 2) for c in self.pv],
            "out_w": [round(o.power, 1) for o in self.out],
            "out_v": [round(o.v, 2) for o in self.out],
            "out_a": [round(o.i, 3) for o in self.out],
            "out_on": [bool(o.enabled) for o in self.out],
            "out_i_lim": [round(o.i_lim, 2) for o in self.out],
            "inv_v": [round(i.v_set, 1) for i in self.inverters],
            "ac_w": round(self.ac_power, 1),
            "soc": round(self.pack.soc * 100, 2),
            "pack_v": round(self.pack.voltage, 2),
            "i_a": round(self.pack.current_a, 2),
            "cells_mv": [round(v * 1000, 1) for v in self.pack.cell_voltages],
            "heatsink_c": [round(t, 1) for t in self.heatsinks],
            "fets": self.afe.fets(),
            "afe_trips": sorted(self.afe.trips),
            "afe": {"bstatus": list(self.afe.regs[BSTATUS1:BSTATUS3 + 1]), "balance": self.afe.balancing(),
                    "bad_crc": self.afe.bad_crc},
            "adc": {sig: self.adc[pin] for sig, pin in layout.items()},
            "board": self.board,
            "adc_layout": {sig: f"{adc}:{ch}" for sig, (adc, ch) in layout.items()},
            **({"direct_on": [path.enabled for path in self.direct],
                "direct_w": [round(path.power, 1) for path in self.direct]} if self.direct else {}),
            **({"passthrough": self.passthrough_on} if self.v1 else {}),
            **({"faults": dict(self.overrides)} if self.overrides else {}),
            **({"ext": [{"soc": round(x.pack.soc * 100, 2), "pack_v": round(x.pack.voltage, 2),
                         "i_a": round(x.pack.current_a, 2), "fets": x.fets} for x in self.ext]} if self.ext else {}),
        }


class B2500:
    """A whole B2500 (hardware v2): its firmware on the emulated MCU, the
    plant around it and two microinverter inputs.  Same interface as the
    Venus boards (``sim``, ``control``, ``run``, ``status``, ...)."""

    CAPACITY_AH = 50.0
    CELLS = 14
    #: configure_self_consumption waits this long after the subscription: for
    #: 3 s after it subscribes the firmware (HMJ-2 110 and 116) holds an
    #: incoming command and then drops it, whatever it is (a cd=10 restart, or
    #: the cd=27 meter setting, which left HMJ-2 110 without a CT)
    SETUP_DELAY_S = 5.0

    def __init__(self, firmware, *, pack: Optional[LfpPack] = None, pv: Sequence[float] = (0.0, 0.0),
                 inverter_w: Sequence[float] = (400.0, 400.0), control_kwargs: Optional[dict] = None,
                 slice_s: float = 0.02, realtime: bool = False, extension_packs: Sequence = (),
                 afe_protection: bool = True, heatsink_c: Union[float, Sequence[float], None] = None,
                 resume: Optional[bool] = None, stage=None, parallel: bool = True, direct_pv: bool = False):
        """``extension_packs``: up to two :class:`LfpPack`, or a number (packs like the main one, same SOC).
        ``afe_protection``: the front end trips on its own thresholds (see :mod:`marsemu.periph.sh367309`).
        ``heatsink_c``: heatsink temperature, one or (side 1, side 2); default: the pack's ``ambient_c``.
        ``resume``: with a ``state_dir``, take the packs' charge and temperature from the run before
        (default: only if no ``pack`` is given).
        ``direct_pv``: HMA and HMJ can connect the panels straight to the outputs (PB13, PB12); see docs/devices.md.
        ``stage`` and ``parallel`` belong to the Venus boards and do nothing here."""
        from ..emulator import Emulator
        from .cosim import CoSim

        self.sim = CoSim(slice_s=slice_s, realtime=realtime)
        self.control = Emulator(firmware, **(control_kwargs or {}))
        self.sim.add_emulator(self.control)
        if isinstance(extension_packs, int):
            like = {"soc": 0.5} if pack is None else {"soc": pack.soc, "temp_c": pack.temp_c, "ambient_c": pack.ambient_c}
            extension_packs = [LfpPack(cells_n=self.CELLS, capacity_ah=self.CAPACITY_AH, **like)
                               for _ in range(extension_packs)]
        self.plant = B2500Plant(self.control, pack, list(pv) + [0.0] * (2 - len(pv)), inverter_w,
                                heatsink_c=heatsink_c, extension_packs=extension_packs, afe_protection=afe_protection,
                                resume=pack is None if resume is None else resume, direct_pv=direct_pv)
        self.pack = self.plant.pack
        self.sim.add_battery(self.pack, *(x.pack for x in self.plant.ext))
        from ..b2500bus import BusMonitor
        #: the battery status the firmware broadcasts on its extension-pack bus (UART5)
        self.bus = BusMonitor(self.control)

    def set_pv(self, watts: Sequence[float]) -> None:
        self.plant.set_pv(list(watts) + [0.0] * (2 - len(watts)))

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
        return self.plant.ac_power

    @property
    def soc(self) -> float:
        return self.pack.soc

    def status(self) -> dict:
        st = {"t": round(self.sim.now, 3), **self.plant.status(), "temp_c": round(self.pack.temp_c, 1),
              **self.sim.battery_status(), **self.sim.health()}
        if self.bus.status:
            st["bus"] = {k: v for k, v in self.bus.status.items() if k not in ("raw", "cmd", "len", "type")}
        return st


__all__ = ["B2500", "B2500Plant", "ExtensionPack", "SwitchedOutput", "PvArray", "PvConverter", "OutputStage", "MicroInverterInput"]
