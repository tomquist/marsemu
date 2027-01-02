"""Pin multiplexing: which pin carries which peripheral signal.

A peripheral model asks :class:`PinMux` (``machine.pins``) whether a signal gets to a
pin (:meth:`PinMux.out`) or from one (:meth:`PinMux.into`).  The answer is worked out
when the GPIO or remap registers changed and kept until they do again.  In strict mode
a signal without a pin neither leaves nor enters the chip and is listed (kind ``pins``);
with ``--lenient`` it is only logged.  A bare machine without :func:`attach` has no
``pins`` and connects everything.

Tables: N32G45x reference manual, tables 7-12 to 7-36 and the AFIO_RMP_CFG registers,
ADC inputs from the N32G452 datasheet's pin table; STM32G474 datasheet, tables 12 and 13,
STM32F070 datasheet, tables 10 to 14 (``data/pins_stm32.json``); TMS320F2803x reference
manual (SPRUI10), tables 1-59 to 1-62.

Signals and pins are strings: ``USART1_TX``, ``PA9``; ``SCITXDA``, ``GPIO29``.
"""
from __future__ import annotations

import json
import logging
import os
from functools import lru_cache
from typing import Dict, Iterable, List, NamedTuple, Optional, Tuple

log = logging.getLogger("emu.pins")

#: a pin that is set up later than the block that uses it: how long a model waits before it is a violation, ms
GRACE_MS = 100


class Found(NamedTuple):
    """Where a signal is: the pins it is connected to, why it is on none, remarks."""
    pins: Tuple[str, ...] = ()
    problem: str = ""
    remarks: Tuple[str, ...] = ()


class PinMux:
    """What all chips share; the subclasses know the registers."""

    #: what follows TX and RX in the name of a CAN signal
    CAN_END = ""

    def __init__(self, machine):
        self.m = machine
        self._out: Dict[str, bool] = {}
        self._in: Dict[str, bool] = {}
        self._groups: Dict[object, tuple] = {}
        #: pins that the answers so far depend on, by port
        self._watch: Dict[str, int] = {}
        #: raised whenever an answer may have changed
        self.version = 0
        #: signal -> the pins it was used on
        self.used: Dict[str, set] = {}
        #: signal -> pin as the board wires it, where known (see :mod:`marsemu.wiring`)
        self.board: Dict[str, str] = {}
        #: signal -> (what the check is about, its event)
        self._pending: Dict[str, tuple] = {}
        self._logged: set = set()

    # -- what the registers' models tell
    def changed(self, port: Optional[str] = None, mask: int = 0) -> None:
        """Pins of ``port`` (None: of any, or the remapping) have another function."""
        if port is None or self._watch.get(port, 0) & mask:
            self.version += 1
            self._out.clear()
            self._in.clear()
            self._groups.clear()

    # -- what the peripherals ask
    def out(self, signal: str) -> bool:
        """Whether the output ``signal``, which is in use, leaves the chip."""
        ok = self._out.get(signal)
        if ok is None:
            f = self._find(signal, False)
            if f.problem:
                self.report(signal, f"{signal} leaves the chip on no pin: {f.problem}")
            ok = self._out[signal] = not (f.problem and self.m.strict)
        return ok

    def into(self, signal: str, harmless: bool = False) -> bool:
        """Whether the input ``signal``, which somebody drives, enters the chip.  ``harmless``: the firmware may
        not care, so that it does not is only a note."""
        ok = self._in.get(signal)
        if ok is None:
            f = self._find(signal, True)
            if f.problem and self.m.strict:
                self._wait(signal, note=harmless)
            elif f.problem:
                self.report(signal, f"{signal} comes from no pin: {f.problem}")
            ok = self._in[signal] = not (f.problem and self.m.strict)
        return ok

    def pwm(self, signal: str) -> bool:
        """:meth:`out` for an output that runs by itself: firmware may start it before its pin is set up."""
        ok = self._out.get(signal)
        if ok is None:
            f = self._find(signal, False)
            if f.problem and self.m.strict:
                self._wait(signal, False)
            elif f.problem:
                self.report(signal, f"{signal} leaves the chip on no pin: {f.problem}")
            ok = self._out[signal] = not (f.problem and self.m.strict)
        return ok

    def can(self, name: str) -> bool:
        """Whether a CAN controller, which has a frame to send, is on the bus.  The frame waits for the pins."""
        return all([self.pwm(name + "TX" + self.CAN_END), self.into(name + "RX" + self.CAN_END)])

    def bus(self, *signals: str) -> bool:
        """Whether an open-drain bus (I2C: SCL, SDA) works: each line goes out and comes in."""
        ok = self._groups.get(signals)
        if ok is None:
            ok = self._groups[signals] = (all([self.out(s) for s in signals]) and all([self.into(s) for s in signals]),)
        return ok[0]

    def _find(self, signal: str, inward: bool) -> Found:
        f = self.find(signal, inward)
        if f.pins:
            self.used.setdefault(signal, set()).update(f.pins)
            want = self.board.get(signal)
            if want and want not in f.pins:
                self.report(f"{signal} wiring", f"{signal} is on {' and '.join(f.pins)}; shipped firmware has it on {want}, "
                            "so the board may not be connected there", note=True)
        for text in f.remarks:
            self.report(f"{signal} {text}", f"{signal}: {text}", note=True)
        return f

    def _wait(self, signal: str, inward: bool = True, note: bool = False) -> None:
        """A signal without a pin: a violation if the firmware does not set the pin up soon, nor turns an output off."""
        resets = self.m.reset_count

        def check():
            if self.m.reset_count != resets:        # a reset took the pins away since: look again
                (self._in if inward else self._out).pop(signal, None)
                self._groups.clear()
                return
            f = self.find(signal, inward)
            if f.problem:
                if inward or self.active(signal) is not None:
                    self.report(signal, f"{signal} {'comes from' if inward else 'leaves the chip on'} no pin: {f.problem}",
                                note=note)
                else:
                    self._out.pop(signal, None)     # ask again when it is on again
                    self._groups.clear()
            elif inward:
                self.report(f"{signal} late", f"{signal}: something came in before its pin was set up; it is lost", note=True)
        self._later(signal, resets, check)

    def _later(self, signal: str, about, check) -> None:
        """``check`` after the grace period.  One that waits stays if it is ``about`` the same, else it is replaced."""
        was = self._pending.get(signal)
        if was is not None:
            if was[0] == about:
                return
            was[1].cancel()

        def run():
            del self._pending[signal]
            check()
        self._pending[signal] = about, self.m.clock.after_ms(GRACE_MS, run, "pins")

    def report(self, key: str, text: str, note: bool = False) -> None:
        if self.m.strict:
            self.m.violation("pins", key, text, note=note)
        elif key not in self._logged:
            self._logged.add(key)
            log.info("%s", text)

    # -- what the chips define
    def signals(self) -> Iterable[str]:
        """All signals it knows."""
        raise NotImplementedError

    def find(self, signal: str, inward: bool) -> Found:
        """Where ``signal`` is now."""
        raise NotImplementedError

    def active(self, signal: str) -> Optional[bool]:
        """Whether its block uses the signal: as an input (True), an output (False), not at all (None)."""
        raise NotImplementedError

    def in_use(self) -> Dict[str, List[str]]:
        """Signal -> pins, for every block that is on, and what was used before."""
        out = {s: set(p) for s, p in self.used.items()}
        for s in self.signals():
            inward = self.active(s)
            if inward is not None:
                f = self.find(s, inward)
                if f.pins and not f.problem:
                    out.setdefault(s, set()).update(f.pins)
        return {s: sorted(p) for s, p in sorted(out.items())}


class CortexPins(PinMux):
    """The Cortex-M chips: signals ``<block>_<function>``, ports GPIOA to GPIOG."""

    #: ADC -> channel -> pin
    adc_pins: Dict[str, Dict[int, str]] = {}
    #: bits of the serial blocks' first control register: enable, transmitter, receiver
    UART_ON = (1 << 13, 1 << 3, 1 << 2)
    UART_CR1 = 0x0C

    def __init__(self, machine):
        super().__init__(machine)
        self.ports = {n[-1]: p for n, p in machine.bus.peripherals.items() if n.startswith("GPIO")}
        #: ADC -> version, its sequence, the channels whose pins the chip drives
        self._adc: Dict[str, tuple] = {}

    def port(self, pin: str):
        """(port model, number) of a pin; None for a port that the chip lacks."""
        p = self.ports.get(pin[1])
        if p is None:
            return None, 0
        n = int(pin[2:])
        self._watch[pin[1]] = self._watch.get(pin[1], 0) | 1 << n
        return p, n

    def active(self, signal):
        name, _, what = signal.partition("_")
        p = self.m.bus.peripherals.get("HRTIM_Common" if name == "HRTIM1" else name)
        gate = self.m.bus.gate
        if p is None or gate is not None and p.name in getattr(gate, "clocks", {}) and not gate.enabled(p.name):
            return None
        r = p.regs
        if name.startswith(("USART", "UART", "LPUART")):
            on, tx, rx = self.UART_ON
            v = r.get(self.UART_CR1, 0)
            if not v & on:
                return None
            return False if what == "TX" and v & tx else True if what == "RX" and v & rx else None
        if name == "HRTIM1":
            return False if what.startswith("CH") and p.outputs >> ("ABCDEF".index(what[2]) * 2 + int(what[3]) - 1) & 1 else None
        if name.startswith("TIM") and what[:2] == "CH":
            ch = int(what[2])
            if not r.get(0x20, 0) >> 4 * (ch - 1) + (2 if what.endswith("N") else 0) & 1:
                return None
            return bool(r.get(0x18 if ch < 3 else 0x1C, 0) >> (0 if ch & 1 else 8) & 3)
        if name.startswith("SPI"):
            if r.get(0x00, 0) & 0x44 != 0x44 or what == "NSS" and not r.get(0x04, 0) & 4:   # (NSS: SSOE only)
                return None
            return what == "MISO"
        if name.startswith("I2C"):
            return False if r.get(0x00, 0) & 1 and what in ("SCL", "SDA") else None
        if name.startswith("CAN"):
            return what == "RX" if not r.get(0x00, 0) & 3 else None
        if name.startswith("FDCAN"):
            return what == "RX" if what in ("RX", "TX") and not r.get(0x18, 1) & 1 else None
        return None

    def hrtim(self, bits: int) -> int:
        """The HRTIM outputs of ``bits`` (TA1, TA2, TB1 ...) that are on their pins."""
        was = self._groups.get("hrtim")
        if was is None or was[0] != bits:
            on = sum(1 << k for k in range(12) if bits >> k & 1 and self.pwm(f"HRTIM1_CH{'ABCDEF'[k >> 1]}{(k & 1) + 1}"))
            was = self._groups["hrtim"] = bits, on
        return was[1]

    def quad(self, name: str) -> bool:
        """Whether what a QSPI block sends gets to its flash: select, clock and the first data line."""
        return all([self.out(name + s) for s in ("_NSS", "_CLK", "_IO0")])

    # -- analog inputs and outputs
    def analog(self, adc, seq) -> Optional[Dict[int, int]]:
        """The pins of a conversion's channels.  Returns channel -> value for those that the chip itself drives."""
        was = self._adc.get(adc.name)
        if was is not None and was[0] == self.version and was[1] == seq:
            over = was[2]
        else:
            over = []
            for ch in dict.fromkeys(seq):
                pin = self.adc_pins.get(adc.name, {}).get(ch)
                if pin:
                    self.used.setdefault(f"{adc.name}_IN{ch}", set()).add(pin)
                    if self.analog_pin(pin, f"{adc.name}_IN{ch}") is not None and self.m.strict:
                        over.append((ch, *self.port(pin)))
            self._adc[adc.name] = self.version, list(seq), over
        return {ch: 4095 * p.pin_out(n) for ch, p, n in over} if over else None     # (the levels change)

    def analog_pin(self, pin: str, signal: str) -> Optional[int]:
        """Check a pin that ``signal`` needs as an analog one; the level that the port drives on it, if it does."""
        p, n = self.port(pin)
        if p is None:
            return None
        state = self.state(p, n)
        if state == "analog":
            return None
        where = self.where(p, n)
        if state == "output":
            self.report(signal, f"{signal} is analog, but {pin} is an output ({where}): the chip drives it")
            return p.pin_out(n)
        if state == "alternate":                # HMG-50 146 to 148: COMP5 on the pin of an HRTIM output
            self.report(signal, f"{signal}: {pin} belongs to another block ({where}); the manual wants it in analog mode", note=True)
            return None
        self.report(signal, f"{signal}: {pin} is a digital input ({where}); the manual wants it in analog mode", note=True)
        return None

    def check_analog(self, pin: str, signal: str) -> None:
        """:meth:`analog_pin` once the firmware had the time to set the pin up."""
        if self.m.strict:
            self._later(signal, pin, lambda: self.analog_pin(pin, signal))

    def state(self, p, n: int) -> str:
        """``analog``, ``input``, ``output`` or ``alternate``."""
        raise NotImplementedError

    def where(self, p, n: int) -> str:
        """The register that says so."""
        raise NotImplementedError


#: block -> ((register, lowest bit, width), ...) of its remap field, low part first, and value -> pins by function.
#: Where the manual contradicts itself: I2C2 and I2C3 at 3 after tables 7-29 and 7-30 and the datasheet (the register's text
#: swaps their pins), QSPI at 1 after table 7-36 and at 2 after the register's text.  What is not in the table is an
#: "unused combination".  RTS, CTS and CK of the serial blocks, ETR, BKIN and the comparators' outputs are left out: no
#: model uses them.
_A, _B = 0x04, 0x20
N32_REMAP = {
    "USART1": (((_A, 2, 1),), {0: "TX PA9 RX PA10", 1: "TX PB6 RX PB7"}),
    "USART2": (((_A, 3, 1), (_B, 19, 1)), {0: "TX PA2 RX PA3", 1: "TX PD5 RX PD6", 2: "TX PC8 RX PC9", 3: "TX PB4 RX PB5"}),
    "USART3": (((_A, 4, 2),), {0: "TX PB10 RX PB11", 1: "TX PC10 RX PC11", 3: "TX PD8 RX PD9"}),
    "UART4": (((_B, 20, 2),), {0: "TX PC10 RX PC11", 1: "TX PB2 RX PE7", 2: "TX PA13 RX PA14", 3: "TX PD0 RX PD1"}),
    "UART5": (((_B, 22, 2),), {0: "TX PC12 RX PD2", 1: "TX PB13 RX PB14", 2: "TX PE8 RX PE9", 3: "TX PB8 RX PB9"}),
    "UART6": (((_B, 24, 2),), {0: "TX PE2 RX PE3", 2: "TX PC0 RX PC1", 3: "TX PB0 RX PB1"}),
    "UART7": (((_B, 26, 2),), {0: "TX PC4 RX PC5", 1: "TX PC2 RX PC3", 3: "TX PG0 RX PG1"}),
    "I2C1": (((_A, 1, 1),), {0: "SCL PB6 SDA PB7", 1: "SCL PB8 SDA PB9"}),
    "I2C2": (((_B, 6, 2),), {0: "SCL PB10 SDA PB11", 1: "SCL PG2 SDA PG3", 3: "SCL PA4 SDA PA5"}),
    "I2C3": (((_B, 8, 2),), {0: "SCL PC0 SDA PC1", 2: "SCL PF4 SDA PF5", 3: "SCL PC4 SDA PC5"}),
    "I2C4": (((_B, 10, 2),), {0: "SCL PC6 SDA PC7", 1: "SCL PD14 SDA PD15", 3: "SCL PA9 SDA PA10"}),
    "SPI1": (((_A, 0, 1), (_B, 18, 1)), {
        0: "NSS PA4 SCK PA5 MISO PA6 MOSI PA7", 1: "NSS PA15 SCK PB3 MISO PB4 MOSI PB5",
        2: "NSS PB2 SCK PA5 MISO PA6 MOSI PA7", 3: "NSS PB2 SCK PE7 MISO PE8 MOSI PE9"}),
    "SPI2": (((_B, 12, 2),), {
        0: "NSS PB12 SCK PB13 MISO PB14 MOSI PB15", 1: "NSS PC6 SCK PC7 MISO PC8 MOSI PC9",
        3: "NSS PE10 SCK PE11 MISO PE12 MOSI PE13"}),
    "SPI3": (((_B, 14, 2),), {
        0: "NSS PA15 SCK PB3 MISO PB4 MOSI PB5", 1: "NSS PD2 SCK PC10 MISO PC11 MOSI PC12",
        2: "NSS PD8 SCK PD9 MISO PD11 MOSI PD12", 3: "NSS PC2 SCK PC3 MISO PA0 MOSI PA1"}),
    "QSPI": (((_B, 4, 2),), {
        0: "NSS PA4 CLK PA5 IO0 PA6 IO1 PA7 IO2 PC4 IO3 PC5", 1: "NSS PF0 CLK PF1 IO0 PF2 IO1 PF3 IO2 PF4 IO3 PF5",
        2: "NSS PF0 CLK PF1 IO0 PF2 IO1 PF3 IO2 PF4 IO3 PF5", 3: "NSS PC10 CLK PC11 IO0 PC12 IO1 PD0 IO2 PD1 IO3 PD2"}),
    "CAN1": (((_A, 13, 2),), {0: "RX PA11 TX PA12", 1: "RX PD8 TX PD9", 2: "RX PB8 TX PB9", 3: "RX PD0 TX PD1"}),
    "CAN2": (((_B, 1, 2),), {0: "RX PB12 TX PB13", 1: "RX PB5 TX PB6", 3: "RX PD10 TX PD11"}),
    "TIM1": (((_A, 6, 2),), {
        0: "CH1 PA8 CH2 PA9 CH3 PA10 CH4 PA11 CH1N PB13 CH2N PB14 CH3N PB15",
        1: "CH1 PA8 CH2 PA9 CH3 PA10 CH4 PA11 CH1N PA7 CH2N PB0 CH3N PB1",
        2: "CH1 PA8 CH2 PA9 CH3 PA10 CH4 PA11 CH1N PB13 CH2N PB14 CH3N PB15",
        3: "CH1 PE9 CH2 PE11 CH3 PE13 CH4 PE14 CH1N PE8 CH2N PE10 CH3N PE12"}),
    "TIM2": (((_A, 8, 2),), {
        0: "CH1 PA0 CH2 PA1 CH3 PA2 CH4 PA3", 1: "CH1 PA15 CH2 PB3 CH3 PA2 CH4 PA3",
        2: "CH1 PA0 CH2 PA1 CH3 PB10 CH4 PB11", 3: "CH1 PA15 CH2 PB3 CH3 PB10 CH4 PB11"}),
    "TIM3": (((_A, 10, 2),), {
        0: "CH1 PA6 CH2 PA7 CH3 PB0 CH4 PB1", 2: "CH1 PB4 CH2 PB5 CH3 PB0 CH4 PB1", 3: "CH1 PC6 CH2 PC7 CH3 PC8 CH4 PC9"}),
    "TIM4": (((_A, 12, 1),), {0: "CH1 PB6 CH2 PB7 CH3 PB8 CH4 PB9", 1: "CH1 PD12 CH2 PD13 CH3 PD14 CH4 PD15"}),
    # TIM5CH4_RMP = 1: CH4 measures the LSI, no pin
    "TIM5": (((_A, 16, 1),), {0: "CH1 PA0 CH2 PA1 CH3 PA2 CH4 PA3", 1: "CH1 PA0 CH2 PA1 CH3 PA2"}),
    "TIM8": (((_B, 30, 2),), {
        0: "CH1 PC6 CH2 PC7 CH3 PC8 CH4 PC9 CH1N PA7 CH2N PB0 CH3N PB1",
        1: "CH1 PC6 CH2 PC7 CH3 PC8 CH4 PC9 CH1N PA15 CH2N PC12 CH3N PD2",
        3: "CH1 PD14 CH2 PD15 CH3 PC8 CH4 PC9 CH1N PA15 CH2N PC12 CH3N PD2"}),
}
N32_REMAP = {b: (f, {v: dict(zip(t.split()[::2], t.split()[1::2])) for v, t in pins.items()})
             for b, (f, pins) in N32_REMAP.items()}
#: N32G452 datasheet, table 3-1; the pins of ADC3 and ADC4, which the N32G452 lacks, are not known
_N32_ADC12 = {6: "PC0", 7: "PC1", 8: "PC2", 9: "PC3", 10: "PF2", 11: "PA2"}
N32_ADC = {"ADC1": {1: "PA0", 2: "PA1", 3: "PA6", 4: "PA3", 5: "PF4", **_N32_ADC12},
           "ADC2": {1: "PA4", 2: "PA5", 3: "PB1", 4: "PA7", 5: "PC4", **_N32_ADC12, 12: "PC5", 13: "PB2"}}


class N32Pins(CortexPins):
    """N32G45x: a remap field moves a block's signals, the pin's mode has to fit their direction (7.2.5)."""

    adc_pins = N32_ADC
    #: inputs for which the manual allows an alternate output mode as well (tables 7-43 to 7-45, 7-48)
    BIDIRECTIONAL = ("MISO", "MOSI", "TX", "SDA", "SCL", "IO0", "IO1", "IO2", "IO3")

    def __init__(self, machine):
        super().__init__(machine)
        self.afio = machine.bus.get("AFIO")
        #: pin -> the signals that can be there
        self._shared: Dict[str, List[str]] = {}
        for block, (_, pins) in N32_REMAP.items():
            for where in pins.values():
                for what, pin in where.items():
                    if f"{block}_{what}" not in self._shared.setdefault(pin, []):
                        self._shared[pin].append(f"{block}_{what}")

    def signals(self):
        return sorted({s for at in self._shared.values() for s in at})

    def remap(self, block: str) -> Tuple[int, str]:
        v = shift = 0
        regs = []
        for reg, bit, width in N32_REMAP[block][0]:
            v |= (self.afio.regs.get(reg, 0) >> bit & (1 << width) - 1) << shift
            shift += width
            regs.append("AFIO_RMP_CFG" + ("3" if reg == _B else ""))
        return v, " and ".join(regs)

    def pin(self, signal: str) -> Tuple[Optional[str], str]:
        block, _, what = signal.partition("_")
        v, reg = self.remap(block)
        field = f"{reg}, {block}_RMP = {v}"
        return N32_REMAP[block][1].get(v, {}).get(what), field

    def state(self, p, n):
        mode = p.mode(n)
        return "analog" if mode == 0 else "input" if not mode & 3 else "alternate" if mode & 8 else "output"

    def where(self, p, n):
        return f"{p.name}.P{'L' if n < 8 else 'H'}_CFG"

    def find(self, signal, inward):
        pin, field = self.pin(signal)
        if pin is None:
            return Found(problem=f"{field} is an unused combination")
        p, n = self.port(pin)
        if p is None:
            return Found(problem=f"there is no {pin}")
        state, where, what = self.state(p, n), self.where(p, n), signal.partition("_")[2]
        if p.kept >> n & 1:
            return Found(problem=f"{pin} belongs to the debug port (AFIO_RMP_CFG.SW_JTAG_CFG)")
        remarks: List[str] = []
        if inward:
            if state == "analog":       # the Schmitt trigger is off, its output 0 (7.2.1, analog mode)
                return Found(problem=f"{pin} ({field}) is in analog mode ({where})")
            if state == "output" and not p.mode(n) & 4:
                return Found(problem=f"{pin} ({field}) is a general push-pull output, which drives it ({where})")
            if state != "input" and what not in self.BIDIRECTIONAL:
                # the input stage is on in the output modes, too (table 7-2)
                remarks.append(f"{pin} is in an output mode ({where}), the manual wants an input")
        else:
            if state != "alternate":
                return Found(problem=f"{pin} ({field}) is {dict(analog='in analog mode').get(state, 'a general ' + state)}"
                             f", not an alternate function output ({where})")
            if signal.startswith("I2C") and not p.mode(n) & 4:
                remarks.append(f"{pin} is push-pull ({where}), the manual wants an open drain")
            others = [s for s in self._shared[pin] if s != signal and self.pin(s)[0] == pin and self.active(s) is False]
            if others:
                remarks.append(f"{pin} is an output of {' and '.join(others)} too")
        return Found((pin,), remarks=tuple(remarks))


@lru_cache(None)
def _stm32(part: str) -> tuple:
    with open(os.path.join(os.path.dirname(__file__), "..", "data", "pins_stm32.json"), encoding="ascii") as f:
        d = json.load(f)[part]
    at: Dict[str, List[Tuple[str, int]]] = {}
    for pin, line in d["af"].items():
        for af, signal in enumerate(line.split()):
            if signal != "-":
                at.setdefault(signal, []).append((pin, af))
    return at, {a: {int(c): p for c, p in chans.items()} for a, chans in d["adc"].items()}


class Stm32Pins(CortexPins):
    """STM32G474 and F070: MODER and AFRL/AFRH connect a pin to one signal (RM0440, 9.3.2; RM0360, 8.3.2)."""

    UART_ON, UART_CR1 = (1, 1 << 3, 1 << 2), 0x00

    def __init__(self, machine, part: str):
        super().__init__(machine)
        self.at, self.adc_pins = _stm32(part)

    def signals(self):
        return sorted(self.at)

    def state(self, p, n):
        return ("input", "output", "alternate", "analog")[p.regs.get(0x00, 0) >> 2 * n & 3]

    def where(self, p, n):
        return f"{p.name}.MODER"

    def af(self, p, n: int) -> int:
        return p.regs.get(0x20 + 4 * (n >> 3), 0) >> 4 * (n & 7) & 0xF

    def find(self, signal, inward):
        pins, near = [], []
        for pin, af in self.at.get(signal, ()):
            p, n = self.port(pin)
            if p is None:
                continue
            state = self.state(p, n)
            if state == "alternate" and self.af(p, n) == af:
                pins.append(pin)
            elif self.af(p, n) == af and af or self.board.get(signal) == pin:
                near.append(f"{pin} is {'an ' if state != 'analog' else 'in '}{state}{' mode' if state == 'analog' else ''}"
                            f" with AF{self.af(p, n)}")
        if not pins:
            at = ", ".join(f"{pin} (AF{af})" for pin, af in self.at.get(signal, ()))
            return Found(problem=f"GPIOx.MODER and AFRL/AFRH connect none of {at or 'its pins'}"
                         + (f"; {' and '.join(near)}" if near else ""))
        if inward and len(pins) > 1:
            return Found(tuple(pins), remarks=(f"{' and '.join(pins)} are both its input: which one counts, the manual does "
                                               "not say",))
        return Found(tuple(pins))


#: SPRUI10, tables 1-60 and 1-61: the peripheral functions 1 to 3 of GPIO0 to GPIO44 ("-": reserved)
C2000_MUX = """EPWM1A - -|EPWM1B - COMP1OUT|EPWM2A - -|EPWM2B SPISOMIA COMP2OUT|EPWM3A - -|EPWM3B SPISIMOA ECAP1
EPWM4A EPWMSYNCI EPWMSYNCO|EPWM4B SCIRXDA -|EPWM5A - ADCSOCAO|EPWM5B LINTXA HRCAP1|EPWM6A - ADCSOCBO|EPWM6B LINRXA HRCAP2
TZ1 SCITXDA SPISIMOB|TZ2 - SPISOMIB|TZ3 LINTXA SPICLKB|TZ1 LINRXA SPISTEB|SPISIMOA - TZ2|SPISOMIA - TZ3
SPICLKA LINTXA XCLKOUT|SPISTEA LINRXA ECAP1|EQEP1A - COMP1OUT|EQEP1B - COMP2OUT|EQEP1S - LINTXA|EQEP1I - LINRXA
ECAP1 - SPISIMOB|- - SPISOMIB|HRCAP1 - SPICLKB|HRCAP2 - SPISTEB|SCIRXDA SDAA TZ2|SCITXDA SCLA TZ3|CANRXA - -|CANTXA - -
SDAA EPWMSYNCI ADCSOCAO|SCLA EPWMSYNCO ADCSOCBO|COMP2OUT - COMP3OUT|- - -|- - -|- - -|- - -|- - -|EPWM7A - -|EPWM7B - -
- - COMP1OUT|- - COMP2OUT|- - -"""
C2000_MUX = tuple(tuple(e.split()) for line in C2000_MUX.splitlines() for e in line.split("|"))
#: what a peripheral input reads without a pin, or with two (table 1-59); the others 1
C2000_DEFAULT_0 = ("EPWMSYNCI", "SPISTEA", "SPISTEB")


class C2000Pins(PinMux):
    """TMS320F2803x: GPAMUX1/2 and GPBMUX1 choose what each pin is (SPRUI10, 1.4.5)."""

    CAN_END = "A"

    def __init__(self, machine):
        super().__init__(machine)
        self.ports = machine.gpio
        raw = machine.pwm_outputs
        machine.pwm_outputs = lambda: self.outputs(raw())
        self.at: Dict[str, List[Tuple[int, int]]] = {}
        for n, funcs in enumerate(C2000_MUX):
            for k, signal in enumerate(funcs, 1):
                if signal != "-":
                    self.at.setdefault(signal, []).append((n, k))

    def signals(self):
        return sorted(self.at)

    def outputs(self, duties: list) -> list:
        """(duty A, duty B, outputs enabled) of ePWM1 to 7 as their pins have it."""
        return [(a if a and self.pwm(f"EPWM{k}A") else 0.0, b if b and self.pwm(f"EPWM{k}B") else 0.0, on)
                for k, (a, b, on) in enumerate(duties, 1)]

    @staticmethod
    def mux_reg(n: int) -> str:
        return ("GPAMUX1", "GPAMUX2", "GPBMUX1")[n >> 4]

    def find(self, signal, inward):
        mux = self.ports.mux
        pins = tuple(f"GPIO{n}" for n, k in self.at[signal] if mux[n >> 4] >> 2 * (n & 15) & 3 == k)
        if not pins:
            return Found(problem="none of " + ", ".join(f"GPIO{n} ({self.mux_reg(n)} = {k})" for n, k in self.at[signal])
                         + " is set to it")
        control = {"CANTXA": (0x2A, "CANTIOC.TXFUNC"), "CANRXA": (0x2C, "CANRIOC.RXFUNC")}.get(signal)
        if control and not self.m.peripherals["ECANA"].regs.get(control[0], 0) & 8:     # tables 14-28, 14-29
            return Found(problem=f"{control[1]} is not set")
        if inward and len(pins) > 1:
            return Found(problem=f"{' and '.join(pins)} are both its input, so it is connected to neither and reads "
                         f"{int(signal not in C2000_DEFAULT_0)} (SPRUI10, table 1-59)")
        return Found(pins)

    def active(self, signal):
        m = self.m
        if signal.startswith("EPWM") and signal[4].isdigit():
            e = m.epwm[int(signal[4])]
            return False if not e.stopped and e.block_duty(signal[5]) > 0 else None
        block, inward = {"SCITXDA": ("SCIA", False), "SCIRXDA": ("SCIA", True), "LINTXA": ("LINA", False),
                         "LINRXA": ("LINA", True), "SDAA": ("I2CA", False), "SCLA": ("I2CA", False),
                         "CANTXA": ("ECANA", False), "CANRXA": ("ECANA", True), "ECAP1": ("ECAP1", True)}.get(signal, (None, None))
        return None if block is None or m.peripherals[block].stopped else inward


def attach(machine) -> PinMux:
    """Give ``machine`` its ``pins`` (built, before it runs)."""
    if machine.pins is not None:
        return machine.pins
    if hasattr(machine, "gpio"):
        machine.pins = C2000Pins(machine)
    else:
        part = machine.bus.get("RCC").PART
        machine.pins = N32Pins(machine) if part == "n32g45x" else Stm32Pins(machine, part)
    if isinstance(machine.pins, CortexPins):
        for p in machine.pins.ports.values():
            p.find_outputs()
        if "AFIO" in machine.bus.peripherals:
            machine.bus.get("AFIO").settle()
    return machine.pins


__all__ = ["C2000Pins", "Found", "N32Pins", "PinMux", "Stm32Pins", "attach"]
