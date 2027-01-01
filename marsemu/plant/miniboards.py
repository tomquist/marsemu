"""The Venus E Mini's inverter and DC/DC boards, with their real firmware.

Two STM32G474 boards share the DC bus between them: the DC/DC (VNSEMINI-0
DCDC 269) is an isolated resonant converter between the two-cell battery and
the bus, the inverter (VNSEMINI-0 Micro 270/276) a full bridge between the bus
and the grid and backup outputs.  This module is the hardware around both MCUs
as their firmware sees it: ADC inputs, the lines between the boards, the power
stage.  See ``docs/venusmini-boards.md`` for where each row comes from.

DC/DC board (sensor scalings from the firmware's conversions):

=====================  ============  ===========================================
signal                 ADC (IN)      scaling in the firmware
=====================  ============  ===========================================
DC bus voltage         ADC1 IN6      raw x 598.562 / 4096 V
battery voltage        ADC1 IN8      raw x 9.0 / 4096 V
battery current        ADC1 IN9      raw x 900 / 4096 - 450 A (+ = charging)
battery current, fine  ADC1 IN1      raw x 230 / 4096 - 115 A
cell 1 / cell 2        ADC2 IN17/13  raw x 1.07698 mV
cell NTCs              ADC2 IN3/4    10 kOhm NTC to ground, 10 kOhm pull-up
board NTCs             ADC2 IN5/11/12  100 kOhm NTC to ground, 30 kOhm pull-up
bus over-voltage       COMP3 (PC1)   against DAC3 (3695 counts: 540 V at IN6's scale)
unknown                COMP1 (PA1)   against DAC1 (2737 counts)
=====================  ============  ===========================================

* PC13 is a strap: the firmware stops at start-up unless it reads low.
* PA12 in: direction, high = discharge (battery to bus), low = charge; PB6
  in: low = on the grid, high = off-grid (which discharge permission counts).
* HRTIM timer A (PA8/PA9) drives the battery side's bridge, timer B
  (PA10/PA11) the bus side's.  Output 1 conducts from compare 1 to 2, output
  2 from compare 3 to 4 of a common period.  After a soft start (rising duty,
  then rising period) it runs at one fixed frequency near resonance: a
  "DC transformer" whose bus follows the battery voltage.
* USART3: the control (115200 baud); UART5: the inverter (19200 baud).

Inverter board:

=====================  ============  ===========================================
signal                 ADC (IN)      scaling in the firmware
=====================  ============  ===========================================
DC bus voltage         ADC1 IN8      raw x 567.0 / 4096 V
bridge current         ADC1 IN9      (raw - reference) x 26.4 / 2048 A
backup voltage         ADC1 IN1      (raw - reference) x 475.4 / 2048 V
DC part, current       ADC1 IN3      averaged, held at the reference here
backup current         ADC2 IN17     (raw - 2048) x 20.0 / 2048 A
DC part, voltage       ADC2 IN13     averaged, held at the reference here
relay midpoint         ADC2 IN3      (raw - reference) x 475.4 / 2048 V
bridge-side voltage    ADC2 IN4      (raw - reference) x 475.4 / 2048 V
grid voltage           ADC2 IN5      (raw - 2048) x 475.4 / 2048 V
board NTCs             ADC3 IN12/1   100 kOhm NTC to ground, 30 kOhm pull-up
bus over-voltage       COMP2 (PA3)   against DAC3 (3900 counts: 540 V at IN8's scale)
bridge over-current    COMP3 (PC1)   against DAC1 (2978 counts: 12.0 A at IN9's scale)
=====================  ============  ===========================================

The comparators trip from the model's own bus voltage and bridge current, as
that is what their thresholds fit.  COMP3 of the inverter switches the bridge
off itself, through the HRTIM's fault input 5, until the firmware enables the
outputs again, which it does every switching period: a current limit.  The
others only interrupt, and the firmware counts the edges.

(The references are the channels' own means while the board is idle.)

* HRTIM timers A and B are the bridge's two legs, counting up and down
  (19.2 kHz); one leg is held low and the other's upper switch conducts for
  ``PER - CMP1``.  The peak of timer A's count starts all three ADCs.
* TIM2 channel 3 captures the grid's rising zero crossings, channel 4 the
  bridge side's.
* PB13 and PB14 are two relays in series between the grid and the backup
  socket, PB15 one between the socket and the bridge (the firmware's relay
  self-test tells them apart).
* PA12 out: direction, PC8 out: off-grid, the DC/DC's PA12 and PB6; PC14
  closes once the bridge is on the grid.
* 24Cxx EEPROM at 0x57 on PC6/PC7 (bit-banged).
* UART5: the control; USART1: the DC/DC (both 19200 baud).

The bus voltage belongs to the inverter's plant, which steps the converter's
current with it; the DC/DC's process gets the slice's mean bus voltage and
battery current and says what its bridges do.  Turns ratio, resistances,
inductance and capacitances are estimates: the ratio of 60 puts the bus at the
360 V below which the inverter stops feeding in when the cells are at 3.0 V,
and just under the 430 V at which the DC/DC pauses when they are full.
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Dict, Optional, Tuple

from ..wiring import wire

TWO_PI = 2 * math.pi
SQRT2 = math.sqrt(2)

#: bus voltage per battery voltage at resonance
RATIO = 60.0
#: dead time between a DC/DC bridge's two outputs, HRTIM ticks (its compare values)
DCDC_DEAD = 190


def _clip(x: float) -> int:
    return 0 if x < 0 else 4095 if x > 4095 else int(x + 0.5)


@dataclass(frozen=True)
class Ntc:
    """A thermistor to ground under a pull-up: ``R = r25 * exp(a x + b x^2)``,
    x = 1/T - 1/298.15 K.  Fitted to temperatures the firmware reported for a
    sweep of ADC codes (within 0.1 K from -25 to 100 degC)."""

    r25: float
    a: float
    b: float
    pullup: float

    def raw(self, temp_c: float) -> int:
        x = 1.0 / (temp_c + 273.15) - 1.0 / 298.15
        r = self.r25 * math.exp(self.a * x + self.b * x * x)
        return _clip(4096.0 * r / (r + self.pullup))


CELL_NTC = Ntc(9984.0, 3336.6, -1.4773e5, 10e3)
BOARD_NTC = Ntc(99680.0, 3898.1, -1.9159e5, 30e3)


@dataclass
class MiniPowerSpec:
    """The power stage (estimates unless noted)."""

    grid_v: float = 230.0
    grid_hz: float = 50.0
    grid_present: bool = True
    load_w: float = 0.0              # resistive load on the backup socket at grid_v
    ambient_c: float = 25.0
    ratio: float = RATIO
    dcdc_r_ohm: float = 1.0          # converter resistance seen from the bus
    dcdc_fr_hz: float = 62e3         # resonance: the firmware settles at 66 kHz one way, 58 kHz the other
    dcdc_ln: float = 8.0             # Lm / Lr
    dcdc_q: float = 0.15             # tank quality factor
    dcdc_efficiency: float = 0.97
    aux_w: float = 4.0               # DC/DC board's supply, from the battery
    #: supplies and no-load losses on the DC bus: always, and while the bridge
    #: switches.  Before it charges, the inverter's regulator takes 20 W from the
    #: grid for some seconds with the DC/DC still set to discharge, which has
    #: to go somewhere, or the bus ends in its overvoltage protection
    bus_aux_w: float = 5.0
    bridge_idle_w: float = 20.0
    c_bus_f: float = 0.6e-3
    l_h: float = 2.0e-3
    r_ohm: float = 0.3
    c_out_f: float = 4.7e-6
    bleed_ohm: float = 20e3          # across the filter capacitor
    heat_k_per_w: float = 0.4        # board temperature rise per watt lost


class CompTrips:
    """Raises a comparator's input by hand.  A condition crosses the threshold once
    per switching period, as ripple and the current limit make it, for
    ``TRIP_S`` or until it is ended: the inverter's firmware takes five edges of
    the bus comparator for noise, and 200 of the current's for its normal limit."""

    TRIP_S = 0.02
    HZ = 19200

    def __init__(self, machine):
        self.m = machine
        self.comp = machine.bus.get("COMP")
        self._runs: Dict[str, int] = {}

    def set(self, pin: str, value: Optional[str]) -> None:
        run = self._runs[pin] = self._runs.get(pin, 0) + 1
        if value:
            self._pulse(pin, run, None if value == "hold" else int(self.TRIP_S * self.HZ))

    def _pulse(self, pin: str, run: int, left: Optional[int]) -> None:
        if self._runs[pin] != run or left == 0:
            return
        before, half = self.comp.inputs.get(pin), self.m.clock.hz // (2 * self.HZ)
        self.comp.drive(pin, 4095)

        def fall() -> None:
            if self.comp.inputs[pin] == 4095:           # else the model set it meanwhile
                self.comp.drive(pin, before or 0)
            self.m.clock.after(half, lambda: self._pulse(pin, run, left and left - 1), "comp-trip")
        self.m.clock.after(half, fall, "comp-trip")


class _Lines:
    """GPIO outputs by name."""

    def __init__(self, bus, pins: Dict[str, Tuple[str, int]]):
        self._pins = {n: (bus.get(f"GPIO{p}"), i) for n, (p, i) in pins.items()}
        for gpio, pin in self._pins.values():
            gpio.board(pin)

    def __getattr__(self, name: str) -> int:
        gpio, pin = self._pins[name]
        return gpio.level_on(pin)


# ===================================================================== DC/DC
class MiniDcdcPlant:
    """The hardware around the DC/DC board's MCU.

    ``apply`` takes ``cells_v``, ``cell_temp_c``, ``vbus``, ``i_bat``,
    ``discharge`` (PA12) and ``off_grid`` (PB6); ``report`` tells what the
    converter does (see :meth:`drive`)."""

    def __init__(self, emu, spec: Optional[MiniPowerSpec] = None):
        self.emu = emu
        self.spec = spec or MiniPowerSpec()
        self.m = m = emu.machine
        self.hrtim = m.hrtim
        self.a1 = m.bus.get("ADC1").values
        self.a2 = m.bus.get("ADC2").values
        self.gpio_a, self.gpio_b = m.bus.get("GPIOA"), m.bus.get("GPIOB")
        wire(m, "mini-dcdc")
        m.bus.get("GPIOC").set_input(13, 0)
        self.comp = m.bus.get("COMP")
        self.trips = CompTrips(m)
        self.board_temp_c = self.spec.ambient_c
        self.apply({"cells_v": [3.3, 3.3], "cell_temp_c": 25.0, "vbus": 0.0, "i_bat": 0.0,
                    "discharge": 1, "off_grid": 1})
        m.hrtim.active = True

    def apply(self, s: dict) -> None:
        a1, a2 = self.a1, self.a2
        c1, c2 = s["cells_v"]
        a1[6] = _clip(s["vbus"] * 4096 / 598.562)
        self.comp.drive("PC1", a1[6])
        a1[8] = _clip((c1 + c2) * 4096 / 9.0)
        a1[9] = _clip((s["i_bat"] + 450.0) * 4096 / 900.0)
        a1[1] = _clip((s["i_bat"] + 115.0) * 4096 / 230.0)
        a2[17], a2[13] = _clip(c1 * 1000 / 1.07698), _clip(c2 * 1000 / 1.07698)
        a2[3] = a2[4] = CELL_NTC.raw(s["cell_temp_c"])
        self.board_temp_c = s.get("board_temp_c", self.board_temp_c)
        a2[5] = a2[11] = a2[12] = BOARD_NTC.raw(self.board_temp_c)
        self.gpio_a.set_input(12, s["discharge"])
        self.gpio_b.set_input(6, s["off_grid"])
        for pin, value in s.get("trips", ()):
            self.trips.set(pin, value)

    def _bridge(self, key: str, outputs: int, per: int) -> float:
        """Share (0..1) of each half period the bridge's outputs conduct."""
        if self.hrtim.outputs & outputs != outputs or not per:
            return 0.0
        u = self.hrtim.units[key]
        c1, c2, c3, c4 = (min(u.compare(n), per) for n in (1, 2, 3, 4))
        return max(0.0, min(1.0, (max(0, c2 - c1) + max(0, c4 - c3)) / max(1, per - 2 * DCDC_DEAD)))

    def drive(self) -> dict:
        """What the two bridges do: switching frequency and the drive (0..1)
        of the battery side's and the bus side's."""
        b = self.hrtim.units["B"]
        per = b.period_ticks()
        f = self.m.clock.hz * 32.0 / (1 << b.ckpsc()) / per if per else 0.0
        return {"hz": f, "bat": self._bridge("A", 0x3, per), "bus": self._bridge("B", 0xC, per)}

    def report(self) -> dict:
        return {**self.drive(), "comp": list(self.comp.rises)}


def tank_gain(spec: MiniPowerSpec, f: float) -> float:
    """Voltage gain of the DC/DC's resonant tank (first-harmonic approximation)."""
    if f <= 0:
        return 0.0
    fn = f / spec.dcdc_fr_hz
    ln = spec.dcdc_ln
    return ln * fn * fn / math.hypot((ln + 1) * fn * fn - 1, (fn * fn - 1) * fn * spec.dcdc_q * ln)


def converter_currents(spec: MiniPowerSpec, gain: float, bat: float, bus: float,
                       vbat: float, rbat: float, vbus: float) -> Tuple[float, float]:
    """(current into the bus, current into the battery) of the DC/DC at bridge
    drives ``bat`` and ``bus``, with the battery as a source ``vbat`` behind
    ``rbat``.  The side that is driven harder feeds the other one, whose bridge
    only rectifies (it conducts one way).  A narrow duty limits the current, not
    the voltage the unloaded side is charged to: the firmware's start from the
    battery holds a tenth of the full duty until the bus has passed 150 V."""
    n = spec.ratio
    r = spec.dcdc_r_ohm + n * n * rbat
    if bat > 0 and bat >= bus:
        i = (n * gain * vbat - vbus) / r * bat * bat
        if i <= 0:
            return 0.0, 0.0
        return i, -i * vbus / spec.dcdc_efficiency / max(vbat - n * i * rbat, 1.0)
    if bus > 0:
        i = (vbus * gain - n * vbat) / r * bus * bus
        if i <= 0:
            return 0.0, 0.0
        return -i, i * vbus * spec.dcdc_efficiency / max(vbat + n * i * rbat, 1.0)
    return 0.0, 0.0


# ================================================================== inverter
class MiniInverterPlant:
    """The hardware around the inverter board's MCU, and the DC bus.

    ``apply`` takes ``converter`` (the DC/DC's report), ``vbat`` and
    ``rbat`` (the battery without the drop over its resistance, and that), ``temp_c`` and
    grid settings; ``report`` returns the means since the last one."""

    def __init__(self, emu, spec: Optional[MiniPowerSpec] = None, eeprom_path: Optional[str] = None):
        from ..periph.i2c_gpio import GpioI2cBus
        from ..periph.n32g45x import I2cEeprom
        self.emu = emu
        self.spec = spec or MiniPowerSpec()
        self.m = m = emu.machine
        bus = m.bus
        self.hrtim = m.hrtim
        self.v1, self.v2, self.v3 = (bus.get(f"ADC{k}").values for k in (1, 2, 3))
        self.comp = bus.get("COMP")
        self.trips = CompTrips(m)
        self.tim2 = bus.get("TIM2")
        self.tim2.external_cc = 1 << 3 | 1 << 4
        wire(m, "mini-inverter")
        self.lines = _Lines(bus, {"discharge": ("A", 12), "off_grid": ("C", 8), "relay_grid": ("B", 13),
                                  "relay_grid2": ("B", 14), "relay_inv": ("B", 15), "bypass": ("C", 14)})
        self.eeprom = I2cEeprom(0x57, 8192, 2, 32, eeprom_path, m.clock)
        gpio_c = bus.get("GPIOC")
        GpioI2cBus(gpio_c, 6, gpio_c, 7).devices[0x57] = self.eeprom
        if eeprom_path:
            emu.persist.append(self.eeprom)
        self.ts = 0.0
        self.theta = 0.0
        self.vbus = 0.0
        self.i = 0.0                       # bridge current, + = out of the bridge
        self.v_node = 0.0                  # behind the filter inductor
        self._node_peak = 0.0              # since the last zero crossing
        self.vbat, self.rbat = 6.6, 0.0005
        self.converter = {"hz": 0.0, "bat": 0.0, "bus": 0.0}
        self.gain = 0.0
        self.board_temp_c = self.spec.ambient_c
        self._sum = [0.0] * 5              # time, bus voltage, battery current, grid W, backup W
        self._cycle = [0.0, 0.0, 0.0]      # grid W s, backup W s, s in this grid period
        self.p_grid = self.p_load = 0.0    # means of the last grid period
        for ch in (9, 1, 3):
            self.v1[ch] = 2048
        for ch in (17, 13, 3, 4, 5):
            self.v2[ch] = 2048
        self.v3[12] = self.v3[1] = BOARD_NTC.raw(self.board_temp_c)
        self.comp.drive("PA3", 0)
        self.comp.drive("PC1", 2048)
        m.hrtim.adc_listeners.insert(0, self._sample)
        m.hrtim.active = True

    def apply(self, s: dict) -> None:
        self.converter = c = s["converter"]
        self.gain = tank_gain(self.spec, c["hz"])
        self.vbat, self.rbat = s["vbat"], s["rbat"]
        self.board_temp_c = s["temp_c"]
        self.v3[12] = self.v3[1] = BOARD_NTC.raw(self.board_temp_c)
        for k, v in (s.get("grid") or {}).items():
            setattr(self.spec, k, v)
        for pin, value in s.get("trips", ()):
            self.trips.set(pin, value)

    def bridge(self) -> Optional[float]:
        """Mean bridge voltage as a share of the bus voltage, None with the switches off."""
        out = self.hrtim.outputs
        if not (out & 0x3 and out & 0xC):
            return None
        a, b = self.hrtim.units["A"], self.hrtim.units["B"]
        per = a.period_ticks()
        if not per:
            return None
        da = 1.0 - min(1.0, a.compare(1) / per) if out & 0x1 else 0.0
        db = 1.0 - min(1.0, b.compare(1) / per) if out & 0x4 else 0.0
        return da - db

    def _sample(self, trg: int) -> None:
        """One switching period (19.2 kHz), at the ADC trigger."""
        if trg != 1:
            return
        s = self.spec
        ts = self.ts
        if not ts:
            ts = self.ts = self.hrtim.units["A"].period_cycles() / self.m.clock.hz
        # grid
        theta = self.theta + TWO_PI * s.grid_hz * ts
        wrapped = theta >= TWO_PI
        if wrapped:
            theta -= TWO_PI
            if s.grid_present:
                self.tim2.capture(3)
        self.theta = theta
        v_grid = SQRT2 * s.grid_v * math.sin(theta) if s.grid_present else 0.0
        ln = self.lines
        mid = ln.relay_grid
        grid = bool(mid and ln.relay_grid2)              # grid on the backup socket
        inv = bool(ln.relay_inv)                         # bridge on the backup socket
        vbus, i, v_node = self.vbus, self.i, self.v_node
        tied = grid and inv and s.grid_present
        if tied:
            v_node = v_grid
        v_load = v_grid if grid and s.grid_present else (v_node if inv else 0.0)
        i_load = v_load * s.load_w / (s.grid_v * s.grid_v)

        # bridge, inductor, filter capacitor: the trapezoidal rule, which neither makes
        # nor loses energy (the filter's resonance is not far below the switching
        # frequency); i_m is the step's mean current
        m = self.bridge()
        ka = 0.5 * ts / s.l_h
        r_l = s.load_w / (s.grid_v * s.grid_v) if inv else 0.0
        kb = 0.0 if tied else 0.5 * ts / s.c_out_f
        den = 1.0 + kb * (r_l + 1.0 / s.bleed_ohm)
        on = m is not None and vbus > 1.0
        if on:
            v_br = m * vbus
        elif abs(v_node) > vbus:                         # body diodes rectify into the bus
            v_br = math.copysign(vbus, v_node)
        else:
            v_br, i = 0.0, 0.0
        i_m = (i + ka * (v_br - v_node / den)) / (1.0 + ka * s.r_ohm + ka * kb / den) if on or v_br else 0.0
        if v_br and not on and i_m * v_node > 0:
            i_m = i = 0.0
        i = 2.0 * i_m - i
        if not tied:
            v_node = 2.0 * (v_node + kb * i_m) / den - v_node
        i_dc = v_br * i_m / vbus if vbus > 1.0 else 0.0
        if vbus > 60.0:
            i_dc += (s.bus_aux_w + (s.bridge_idle_w if on else 0.0)) / vbus
        self.i, self.v_node = i, v_node

        # converter and bus
        c = self.converter
        i_bus, i_bat = converter_currents(s, self.gain, c["bat"], c["bus"], self.vbat, self.rbat, vbus)
        i_bat -= s.aux_w / max(self.vbat, 1.0)
        vbus += (i_bus - i_dc) * ts / s.c_bus_f
        self.vbus = vbus = vbus if vbus > 0 else 0.0

        # bridge-side zero crossings
        if v_node < self._node_peak:
            self._node_peak = v_node
        elif v_node >= 0 and self._node_peak < -20.0:
            self.tim2.capture(4)
            self._node_peak = 0.0

        i_grid = (i if inv else 0.0) - i_load if grid and s.grid_present else 0.0
        acc = self._sum
        acc[0] += ts
        acc[1] += vbus * ts
        acc[2] += i_bat * ts
        cyc = self._cycle
        cyc[0] += v_grid * i_grid * ts
        cyc[1] += v_load * i_load * ts
        cyc[2] += ts
        if wrapped:
            self.p_grid, self.p_load = cyc[0] / cyc[2], cyc[1] / cyc[2]
            self._cycle = [0.0, 0.0, 0.0]

        v1, v2 = self.v1, self.v2
        v1[8] = _clip(vbus * 4096 / 567.0)
        v1[9] = _clip(2048 + i * 2048 / 26.4)
        self.comp.drive("PA3", v1[8])
        self.comp.drive("PC1", v1[9])
        k = 2048 / 475.4
        v1[1] = _clip(2048 + v_load * k)
        v2[17] = _clip(2048 + i_load * 2048 / 20.0)
        v2[3] = _clip(2048 + (v_grid if mid else 0.0) * k)
        v2[4] = _clip(2048 + v_node * k)
        v2[5] = _clip(2048 + v_grid * k)

    def report(self) -> dict:
        t, v, q = self._sum[:3]
        self._sum = [0.0] * 5
        ln = self.lines
        return {"seconds": t, "vbus": v / t if t else self.vbus, "i_bat": q / t if t else 0.0,
                "p_grid": self.p_grid, "p_load": self.p_load,
                "discharge": ln.discharge, "off_grid": ln.off_grid,
                "relays": [ln.relay_grid, ln.relay_grid2, ln.relay_inv], "bypass": ln.bypass,
                "bridge": self.bridge() is not None, "comp": list(self.comp.rises)}


# ============================================================ in their processes
def _board(image, kwargs):
    from ..analysis.idle import find_super_loop
    from ..emulator import Emulator
    from ..profiles import strip_header
    emu = Emulator(image, **kwargs)
    # both main loops only act on what their interrupts leave them
    loop = find_super_loop(strip_header(image), emu.base)
    if loop:
        emu.machine.set_idle_loop(loop)
    return emu


def build_dcdc(image, kwargs, spec):
    emu = _board(image, kwargs)
    return emu, MiniDcdcPlant(emu, spec)


def build_inverter(image, kwargs, spec, eeprom_path):
    emu = _board(image, kwargs)
    return emu, MiniInverterPlant(emu, spec, eeprom_path)


__all__ = ["CompTrips", "MiniPowerSpec", "MiniDcdcPlant", "MiniInverterPlant", "Ntc", "CELL_NTC", "BOARD_NTC", "tank_gain",
           "converter_currents"]
