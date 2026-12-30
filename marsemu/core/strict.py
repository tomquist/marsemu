"""Strict mode: the emulated chip refuses what the real one refuses.

With ``--lenient`` (``Emulator(strict=False)``) a firmware gets as far as possible: memory
that does not exist reads as zero, peripherals work without their clock, serial
bytes wait until they are read.  A firmware can then run here and fail on the
device.  In strict mode, the default on N32G45x boards,

* an access to memory that is not there is a bus error, the SRAM has the size of
  the part and starts with random content, system memory is read-only and the
  flash keeps its content when it refuses a store or an erase;
* unaligned accesses that the CPU cannot do, FPU instructions while the CPACR leaves it off and
  system registers used by unprivileged code are faults;
* a peripheral whose clock is off, or whose reset bit stays set, ignores writes
  and reads as 0;
* the clock tree has to give the frequency marsemu runs at, within the chip's
  limits; the watchdog's settings, the RTC and the backup domain are write protected;
* the serial ports send only with their transmitter on, garble what goes over a
  line whose other end has another baud rate, and lose bytes that nobody reads;
* the B2500's front end programs its EEPROM only with its programming voltage on, and
  refuses what its datasheet does not allow on the bus;
* I2C and SPI need their set-up, and nobody answers for an I2C chip marsemu does not know;
* DMA channels, ADCs and the DAC do nothing without the mapping, the request bit,
  the clock or the trigger they need.

Each is an entry of :meth:`marsemu.core.machine.Machine.violations`; an access to
a peripheral without its clock is only a note there, as shipped firmware makes
some before it turns the clock on.  No entry does not prove that a firmware works on a device: see docs/internals.md for what
strict mode does not cover.  The C2000 boards (F2803x) have their own strict mode: :mod:`marsemu.c28x.strict`."""
from __future__ import annotations

import logging
import random
from typing import Dict, List, Optional, Tuple

from unicorn import UC_PROT_EXEC, UC_PROT_READ

from .bus import Peripheral

log = logging.getLogger("emu.strict")


def findings(machine) -> List[dict]:
    """What strict mode found on ``machine``; nothing if it runs without (some models note things then too)."""
    return machine.violations() if getattr(machine, "strict", False) else []


class NotSupported(ValueError):
    """Strict mode was asked for on a chip it does not know."""


AHBEN, APB2EN, APB1EN = 0x14, 0x18, 0x1C
#: enable register -> its reset register (AHB: only some blocks have a bit there)
RESET_OF = {AHBEN: 0x28, APB2EN: 0x0C, APB1EN: 0x10}

#: peripheral -> (enable register, bit): bits as in the vendor's n32g45x.h
CLOCKS: Dict[str, Tuple[int, int]] = {
    **{n: (AHBEN, b) for n, b in dict(DMA1=0, DMA2=1, CRC=6, SDIO=10, ADC1=12, ADC2=13, ADC3=14, ADC4=15,
                                      ETH=16, QSPI=17).items()},
    **{n: (APB2EN, b) for n, b in dict(AFIO=0, GPIOA=2, GPIOB=3, GPIOC=4, GPIOD=5, GPIOE=6, GPIOF=7, GPIOG=8,
                                       TIM1=11, SPI1=12, TIM8=13, USART1=14, DVP=16, UART6=17, UART7=18,
                                       I2C3=19, I2C4=20).items()},
    **{n: (APB1EN, b) for n, b in dict(TIM2=0, TIM3=1, TIM4=2, TIM5=3, TIM6=4, TIM7=5, COMP=6, TSC=10, WWDG=11,
                                       SPI2=14, SPI3=15, USART2=17, USART3=18, UART4=19, UART5=20, I2C1=21,
                                       I2C2=22, USB=23, CAN1=25, CAN2=26, BKP=27, PWR=28, DAC=29,
                                       OPAMP=31).items()},
}


#: blocks for which the vendor's header defines no reset bit
NO_RESET = {"DMA1", "DMA2", "CRC", "SDIO", "COMP", "OPAMP"}


class _ClockOff(Peripheral):
    """Stands in for a peripheral while its clock is off."""

    def __init__(self, p: Peripheral):
        super().__init__(p.m, p.name, p.base)
        self.p = p
        self.handled = True

    def reg_name(self, off):
        return self.p.reg_name(off)

    def _note(self, what: str, off: int) -> None:
        if self.m.running:
            self.m.violation("clock", f"{self.name} {what}", f"{self.name}: {what} with its clock off "
                             f"(first {self.reg_name(off)})", note=True)

    def read(self, off, size):
        self._note("read", off)
        return 0

    def write(self, off, size, value):
        self._note("written", off)

    def read32(self, off):
        return self.read(off, 4)

    def write32(self, off, value):
        self.write(off, 4, value)


class _InReset(_ClockOff):
    """Stands in for a peripheral while its reset bit is set."""

    def _note(self, what: str, off: int) -> None:
        if self.m.running:
            self.m.violation("clock", f"{self.name} reset", f"{self.name}: {what} while its reset bit is still set "
                             f"(first {self.reg_name(off)})")


class ClockGate:
    """Routes the CPU's accesses past the peripherals whose clock is off or that are held in reset."""

    def __init__(self, machine):
        self.m = machine
        self.rcc = machine.bus.get("RCC")
        self.off = {n: _ClockOff(machine.bus.get(n)) for n in CLOCKS if n in machine.bus.peripherals}
        self.held = {n: _InReset(p.p) for n, p in self.off.items() if n not in NO_RESET}
        self.rcc.watchers.append(self._written)

    def enabled(self, name: str) -> bool:
        reg, bit = CLOCKS[name]
        return bool(self.rcc.regs.get(reg, 0) >> bit & 1)

    def __call__(self, p: Peripheral) -> Peripheral:
        if p.name not in self.off:
            return p
        if not self.enabled(p.name):
            return self.off[p.name]
        reg, bit = CLOCKS[p.name]
        # the reset bits sit where the enable bits do
        return self.held[p.name] if p.name in self.held and self.rcc.regs.get(RESET_OF[reg], 0) >> bit & 1 else p

    def _written(self, off: Optional[int], old: int, new: int) -> None:
        """The RCC was written, or reset (``off`` None)."""
        from ..periph.n32g45x import reset_peripheral
        if off is None or off in RESET_OF:
            self.m.bus.forget_routes()
            return
        for en, rst in RESET_OF.items():
            if off == rst:
                self.m.bus.forget_routes()
                for name, (reg, bit) in CLOCKS.items():
                    if reg == en and new & ~old & 1 << bit and name in self.m.bus.peripherals \
                            and name not in NO_RESET:
                        reset_peripheral(self.m.bus.get(name))


def enable(machine, seed: int = 0) -> None:
    """Make ``machine`` (an N32G45x that has not run yet) strict."""
    m = machine
    m.strict = True
    m.write(m.sram_base, random.Random(seed).randbytes(m.sram_size))
    m.uc.mem_protect(0x1FFF0000, 0x10000, UC_PROT_READ | UC_PROT_EXEC)
    m.bus.gate = ClockGate(m)
    m.bus.get("RTC").power_on()
    m.nvic.arm_guard()
    if m.guard is None:
        log.warning("strict mode without the C extension core._guard (no C compiler at install time?): unaligned "
                    "accesses, a disabled FPU and unprivileged code are not checked")
    flash = m.bus.get("FLASH")
    # option bytes (0x1FFFF800), with OPTPG and OPTWRE set (vendor's n32g45x.h)
    m.option_store = lambda addr: (0x1FFFF800 <= addr < 0x1FFFF820 and
                                   flash.regs.get(0x10, 0) & 0x210 == 0x210)
    m.bus.forget_routes()
    for p in m.bus.peripherals.values():
        if hasattr(p, "strict_rx"):
            p.strict_rx = True
