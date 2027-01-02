"""STM32 peripheral models for the non-Nations boards.

* STM32G4 (Cortex-M4F, reference manual RM0440): original Venus (HMG-x) control
  board, inverter boards of the Venus D and E 3.0, power boards of the Venus E Mini.
* STM32F0-class (Cortex-M0, RM0360): CT002/CT003 smart meters.

Both use the "new" STM32 peripheral generation (GPIO MODER/IDR/BSRR, USART
with ISR/ICR/RDR/TDR, I2C with TIMINGR/NBYTES, ADC with ADEN/ADRDY ...).
Timers, IWDG, SPI, DMA channels and EXTI keep the classic layout, so those
models are shared with :mod:`marsemu.periph.n32g45x`.
"""
from __future__ import annotations

import ctypes
import json
import logging
import math
import os
import struct
from typing import Dict, List, Optional, Tuple

from . import n32g45x as n32
from .n32g45x import Base, I2cDevice, RegI2cDevice
from .comp import Comp, DacG4
from .hrtim import Hrtim, HrtimCommon, HrtimUnit

log = logging.getLogger("emu.periph")


def _db(name: str) -> dict:
    path = os.path.join(os.path.dirname(__file__), "..", "data", name)
    return json.load(open(path))["peripherals"] if os.path.exists(path) else {}


# --------------------------------------------------------------------------- RCC
class RccStm32(n32.Rcc):
    """What the clock trees of the STM32G4 and F0 have in common."""

    BACKUP_LOCK, SW_NAME = "PWR DBP", "SW"
    APB_BRIDGE = 1                  # AN2548, 5.1.2
    #: blocks on APB2 (the rest of those that ask are on APB1)
    APB2 = ("USART1", "SPI1", "SPI4", "TIM1", "TIM8", "TIM15", "TIM16", "TIM17", "TIM20", "SAI", "ADC1")

    def apb_div(self, name: str) -> int:
        """HCLK over the clock of the APB that ``name`` is on."""
        raise NotImplementedError

    def timer_div(self, name: str) -> int:
        """HCLK over the clock of a timer: twice its APB's, if that is divided."""
        div = self.apb_div(name)
        return div if div == 1 else div // 2


class RccG4(RccStm32):
    """STM32G4 (RM0440, chapter 7)."""

    PART = "stm32g4"
    CFG, SYSCLK = 0x08, ("", "HSI", "HSE", "PLL")
    CSR, BDCR, BDCR_NAME = 0x94, 0x90, "BDCR"
    PLLCFG, CIER, CIFR, CICR = 0x0C, 0x18, 0x1C, 0x20
    SOURCES = {"HSI": (0x00, 8, 10, 3), "HSE": (0x00, 16, 17, 4), "PLL": (0x00, 24, 25, 5), "LSE": (0x90, 0, 1, 1),
               "LSI": (0x94, 0, 1, 0), "HSI48": (0x98, 0, 1, 10)}
    #: datasheet STM32G474, tables 41-47: HSE typical, PLL and LSI maximum
    START_US = {"HSE": 2000, "PLL": 40, "LSI": 130}

    def _reset_values(self, flags):
        return {0x00: 0x500, 0x04: 0x40000000, 0x08: 0x5, 0x0C: 0x1000, 0x48: 0x100, 0x58: 0x400, 0x94: flags}

    def level(self):
        return {"RCC": bool(self.regs.get(self.CIFR, 0))}

    def _interrupt(self, name: str) -> None:
        bit = 1 << self.SOURCES[name][3]
        if self.regs.get(self.CIER, 0) & bit:
            self.regs[self.CIFR] = self.regs.get(self.CIFR, 0) | bit
            self.update_irq()

    def write32(self, off, v):
        old = self.regs.get(off, 0)
        if off == self.CIFR:
            return
        if off == self.CICR:
            self.regs[self.CIFR] = self.regs.get(self.CIFR, 0) & ~v
            return
        if self.m.strict:
            v = self._refuse(off, old, v)
        if off == self.CFG:         # the switch status follows the switch
            v = v & ~0xC | (old & 0xC if self.m.strict else (v & 3) << 2)
        elif off in (0x00, self.BDCR, self.CSR, 0x98):
            if off == self.BDCR and v & 1 << 16:        # BDRST, until the firmware clears it
                v = 1 << 16
                self.reset_backup_domain()
            elif off == self.CSR:   # RMVF clears the reset flags
                v = v & 1 | (0 if v & 1 << 23 else old & 0xFE000000)
            v = self._ready_flags(off, old, v)
        self._store(off, old, v)
        if off == 0x38 and v & ~old & 1 << 28 and self.m.strict:        # APB1RSTR1.PWRRST: no boost mode any more
            self._check_clocks()

    # -- the clock tree
    def _pll_source(self) -> str:
        return ("", "", "HSI", "HSE")[self.regs.get(self.PLLCFG, 0) & 3]

    def _vco(self) -> Tuple[float, float]:
        """Input and output frequency of the PLL's oscillator."""
        cfg = self.regs.get(self.PLLCFG, 0)
        fin = {"HSI": 16e6, "HSE": self.hse_hz}.get(self._pll_source(), 0) / ((cfg >> 4 & 0xF) + 1)
        return fin, fin * (cfg >> 8 & 0x7F)

    def _pll_hz(self) -> float:
        cfg = self.regs.get(self.PLLCFG, 0)
        return self._vco()[1] / ((cfg >> 25 & 3) * 2 + 2) if cfg >> 24 & 1 else 0

    def pll_p(self) -> float:
        """The PLL's P output, one of the ADCs' clocks."""
        cfg = self.regs.get(self.PLLCFG, 0)
        div = cfg >> 27 & 0x1F or (17 if cfg >> 17 & 1 else 7)
        return self._vco()[1] / div if cfg >> 16 & 1 and self._on("PLL") else 0

    def pll_q(self) -> float:
        """The PLL's Q output, one of the FDCANs' clocks."""
        cfg = self.regs.get(self.PLLCFG, 0)
        return self._vco()[1] / ((cfg >> 21 & 3) * 2 + 2) if cfg >> 20 & 1 and self._on("PLL") else 0

    def clocks(self):
        cfg = self.regs.get(self.CFG, 0)
        sys = (0, 16e6, self.hse_hz, self._pll_hz())[cfg >> 2 & 3]
        ahb = cfg >> 4 & 0xF
        hclk = sys / (1 if ahb < 8 else (2, 4, 8, 16, 64, 128, 256, 512)[ahb - 8])
        return (sys, hclk, *(hclk / (1 if p < 4 else 2 << p - 4) for p in (cfg >> 8 & 7, cfg >> 11 & 7)))

    def apb_div(self, name):
        p = self.regs.get(self.CFG, 0) >> (11 if name in self.APB2 else 8) & 7
        return 1 if p < 4 else 2 << p - 4

    def _refuse(self, off, old, v):
        if off == 0x00:
            v = self._keep_used(v)
            if old & v & 1 << 16 and (old ^ v) & 1 << 18:
                self._report("HSE bypass changed while the HSE is on")
                v ^= 1 << 18
        elif off == self.PLLCFG:
            outputs = 1 << 16 | 1 << 20 | 1 << 24
            if self._on("PLL", ready=False) and (old ^ v) & ~outputs & 0xFFFFFFFF:
                self._report("PLL factor or source changed while the PLL is on")
                v = v & outputs | old & ~outputs
            if old & ~v & 1 << 24 and self.regs.get(self.CFG, 0) >> 2 & 3 == 3:
                self._report("PLL output R turned off while the system clock comes from it")
                v |= 1 << 24
        elif off == self.BDCR:
            v = self._refuse_backup(old, v, 0x0301833F)
        elif off == self.CSR and self.m.bus.get("IWDG").started:
            v |= 1                              # the watchdog keeps the LSI on
        return v

    def _check_clocks(self):
        sys, hclk = self.clocks()[:2]
        if self.regs.get(self.CFG, 0) >> 2 & 3 == 3:
            fin, vco = self._vco()
            n = self.regs.get(self.PLLCFG, 0) >> 8 & 0x7F
            if not 2.66e6 <= fin <= 16e6 or not 96e6 <= vco <= 344e6 or n < 8:
                self._report(f"the PLL's oscillator gets {fin / 1e6:g} MHz and makes {vco / 1e6:g} MHz: it takes 2.66 to 16 "
                             "MHz and makes 96 to 344 MHz")
        most, step = self.m.bus.get("PWR").fastest()
        if sys > most * 1e6:
            self._report(f"SYSCLK is {sys / 1e6:g} MHz, above the {most} MHz of the voltage range (PWR CR1.VOS, CR5.R1MODE)")
        self.m.bus.get("FLASH").check_latency(hclk, step)
        self._judge_rate()


class RccF0(RccStm32):
    """STM32F070 (RM0360, chapter 7): like the F1's, plus CFGR2, CFGR3 and CR2 (HSI14)."""

    PART = "stm32f0"
    BDCR_NAME, CFG2 = "BDCR", 0x2C
    #: datasheet STM32F070, tables 31-36: HSE typical, PLL and LSI maximum
    START_US = {"HSE": 2000, "PLL": 200, "LSI": 85}

    def _reset_values(self, flags):
        return {0x00: 0x83, 0x14: 0x14, 0x24: flags, 0x34: 0x80}

    def write32(self, off, v):
        if off == 0x34:             # the ready flags follow HSI14ON and HSI48ON
            v = (v & ~((1 << 1) | (1 << 17))) | ((v & 1) << 1) | ((v & (1 << 16)) << 1)
            self.regs[off] = v
            return
        super().write32(off, v)
        # RM0360, 7.4.2: CFGR.PLLXTPRE and bit 0 of CFGR2.PREDIV are the same bit
        if off == self.CFG:
            self.regs[self.CFG2] = self.regs.get(self.CFG2, 0) & ~1 | self.regs[off] >> 17 & 1
        elif off == self.CFG2:
            self.regs[self.CFG] = self.regs.get(self.CFG, 0) & ~(1 << 17) | (self.regs[off] & 1) << 17

    def _pll_source(self) -> str:
        return "HSE" if self.regs.get(self.CFG, 0) >> 15 & 3 == 2 else "HSI"

    def _pll_hz(self) -> float:
        cfg = self.regs.get(self.CFG, 0)
        prediv = (self.regs.get(self.CFG2, 0) & 0xF) + 1
        mul = min((cfg >> 18 & 0xF) + 2, 16)
        return {0: 4e6, 1: 8e6 / prediv, 2: self.hse_hz / prediv}.get(cfg >> 15 & 3, 0) * mul

    def clocks(self):
        sys, hclk, pclk, _ = super().clocks()
        return sys, hclk, pclk, pclk                # one APB

    def apb_div(self, name):
        p = self.regs.get(self.CFG, 0) >> 8 & 7
        return 1 if p < 4 else 2 << p - 4

    def _ppre(self):
        p = self.regs.get(self.CFG, 0) >> 8 & 7
        return p, p                                 # one APB

    def _refuse(self, off, old, v):
        if off == self.CFG:
            if self._on("PLL", ready=False) and (old ^ v) & 0x3F8000:
                self._report("PLL factor or source changed while the PLL is on")
                v = v & ~0x3F8000 | old & 0x3F8000
            return v
        if off == self.CFG2:
            if self._on("PLL", ready=False) and (old ^ v) & 0xF:
                self._report("PLL input divider changed while the PLL is on")
                return old
            return v
        if off == self.BDCR:
            return self._refuse_backup(old, v, 0x831D)
        return super()._refuse(off, old, v)

    def _check_clocks(self):
        sys, hclk = self.clocks()[:2]
        if hclk > 48e6:
            self._report(f"HCLK is {hclk / 1e6:g} MHz, above its limit of 48 MHz")
        if self.regs.get(self.CFG, 0) >> 2 & 3 == 2 and sys < 16e6:
            self._report(f"the PLL makes {sys / 1e6:g} MHz: it can make 16 to 48 MHz")
        self.m.bus.get("FLASH").check_latency(hclk, FlashF0.STEP)
        self._judge_rate()


class PwrG4(Base):
    pure_reads = (0x14,)

    def reset(self):
        super().reset()
        self.regs.update({0x00: 0x200, 0x08: 0x8000, 0x80: 0x100})      # CR1: range 1; CR5: without the boost

    def read32(self, off):
        if off == 0x14:  # SR2: VOSF=0, REGLPF=0
            return 0
        return self.regs.get(off, 0)

    def write32(self, off, v):
        self.regs[off] = v
        if off in (0x00, 0x80) and self.m.strict:       # another voltage range: the clocks may be too fast for it
            self.m.bus.get("RCC")._check_clocks()

    def backup_open(self) -> bool:
        """The backup domain can be written (CR1.DBP)."""
        return bool(self.regs.get(0x00, 0) & 1 << 8)

    def fastest(self) -> Tuple[int, int]:
        """The highest system clock in MHz, and the MHz per flash wait state (RM0440, table 9; datasheet, table 45)."""
        if self.regs.get(0x00, 0) >> 9 & 3 == 2:
            return 26, 12
        return (150, 30) if self.regs.get(0x80, 0) & 1 << 8 else (170, 34)


class PwrF0(Base):
    def read32(self, off):
        return self.regs.get(off, 0)

    def backup_open(self) -> bool:
        """The backup domain can be written (CR.DBP)."""
        return bool(self.regs.get(0x00, 0) & 1 << 8)


# --------------------------------------------------------------------------- FLASH
class Stm32Flash:
    """What the flash controllers of the STM32G4 and F0 do in the same way."""

    #: highest wait states and bits of ACR.LATENCY
    LATENCY = 7

    def check_latency(self, hclk: float, step: float) -> None:
        """Strict mode: ``step`` MHz need no wait state, twice that one, and so on."""
        need = max(0, math.ceil(hclk / step / 1e6 - 1e-9) - 1)
        have = self.regs.get(0x00, 0) & self.LATENCY
        if have < need:
            self.m.violation("clock", "latency", f"{have} flash wait states at {hclk / 1e6:g} MHz: the chip needs {need} "
                             "to read the flash correctly")

    def _wrong_key(self) -> None:
        """A wrong key is a bus error (RM0440, 3.3.5; RM0360, 3.2.2)."""
        if self.m.strict and self.dead and self.m.running and self.m.guard:
            self.m.refuse_access(self.base + self.KEYR)

    def _null_store(self, off: int, flag: int) -> bool:
        """A store through a null pointer: the chip has the flash at 0, too, which refuses it.  Shipped firmware does
        this without harm: its CAN driver's DeInit runs on a handle that nobody has filled in yet."""
        if self.m.store_addr != off or off >= 0x400:
            return False
        self.m.violation("flash", "null", f"store through a null pointer (0x{off:x}): the flash there refuses it", note=True)
        self.regs[self.SR] = self.regs.get(self.SR, 0) | flag
        return True


class FlashF0(Stm32Flash, n32.FlashCtl):
    """Programs half-words; datasheet STM32F070, table 39 (no maximum given)."""

    UNIT, STORES, ZERO_OVER, SMPSEL = 2, (2,), True, 0
    #: MHz per wait state
    STEP = 24
    TIMES = {"program": (0.0535, 0.0535), "erase": (30.0, 30.0)}
    KEYR = 0x04

    def reset(self):
        super().reset()
        self.regs[0x00] = 0
        self._set_speed(1 << 4)

    def _set_speed(self, acr: int) -> None:
        """RM0360, 3.2.1: words, and a prefetch buffer of three of them; on after a reset, says the text, though the
        register's reset value has PRFTBE off."""
        if self.m.guard:
            self.m.guard.flash(wait=acr & 7, prefetch=bool(acr & 0x10), unit=4, ahead=3)

    def write32(self, off, v):
        super().write32(off, v)
        if off == self.KEYR:
            self._wrong_key()
        elif off == 0x00 and self.m.strict:
            self.check_latency(self.m.bus.get("RCC").clocks()[1], self.STEP)

    def _check_store(self, off, size, value):
        if self.m.strict and not self.regs.get(self.CR, 0) & self.PG and self._null_store(off, 0):
            return True
        return super()._check_store(off, size, value)


class FlashG4(Stm32Flash, n32.FlashChecks):
    """G4 flash (RM0440, chapter 3): unlock via KEYR, page erase via PER/PNB/BKER/STRT.  The two words of a
    doubleword reach the flash together, with the second store.  Not modelled: fast programming (as the standard
    one), write protection, the single-bank mode, the ECC."""

    CR, PG = 0x14, 1 | 1 << 18              # PG, FSTPG
    SR, EOP, BSY = 0x10, 1, 1 << 16
    PROGERR, WRPERR, PGAERR, SIZERR, PGSERR = 1 << 3, 1 << 4, 1 << 5, 1 << 6, 1 << 7
    PGERR, ERRORS = PGSERR, 0x3F8
    PER, MER1, MER2, STRT, OPTSTRT, OPTLOCK, LOCK = 1 << 1, 1 << 2, 1 << 15, 1 << 16, 1 << 17, 1 << 30, 1 << 31
    KEYR, OPTKEYR = 0x08, 0x0C
    UNIT, STORES, ZERO_OVER, LATENCY = 8, (4,), True, 15
    TIMES = {"program": (0.0817, 0.08335), "erase": (22.02, 24.47)}     # datasheet STM32G474, table 47
    NEEDS_HSI = False                       # turns it on itself

    def __init__(self, machine, name, base, page=0x800, bank_size=0x40000):
        self.page = page
        self.bank_size = bank_size
        super().__init__(machine, name, base)

    def reset(self):
        super().reset()
        self.regs.update({0x00: 0x40600 | 1, 0x14: 0xC0000000, 0x20: 0xFFEFF8AA})
        self._set_speed(self.regs[0x00])
        self.stage = self.optstage = 0
        #: the first word of a doubleword: (offset, value)
        self._first: Optional[Tuple[int, int]] = None

    def _set_speed(self, acr: int) -> None:
        """RM0440, 3.3.4 and 3.7.1, dual bank mode: 64 bits at once, 32 lines of 4 x 64 bits for instructions and 8
        for data; the least recently used one of all is replaced."""
        g = self.m.guard
        if g:
            g.flash(wait=acr & 15, prefetch=bool(acr & 1 << 8), unit=8, data_buffer=True,
                    icache=(acr >> 9 & 1, 32, 32, 32), dcache=(acr >> 10 & 1, 8, 8, 32))
            g.flush(bool(acr & 1 << 11 and not acr & 1 << 9), bool(acr & 1 << 12 and not acr & 1 << 10))

    def level(self):
        return {"FLASH": bool(self.regs.get(self.SR, 0) & 3)}

    #: the one-time programmable area
    OTP = range(0x1FFF7000, 0x1FFF7400)

    def takes_option(self, addr, size, value):
        """The one-time programmable area is programmed as the rest of the flash."""
        if addr not in self.OTP:
            return False
        self._check_store(addr - self.m.flash_base, size, value)
        return None

    def _put(self, off, data):
        if off < self.m.flash_size:
            super()._put(off, data)
        else:
            self.m.write(self.m.flash_base + off, data)

    def _bank(self, off):
        """The other bank can be read meanwhile."""
        lo = off - off % self.bank_size if off < self.m.flash_size else 0       # the OTP area is in bank 1
        return lo, lo + self.bank_size

    def _done(self) -> None:
        self.op = None
        if self.regs.get(self.CR, 0) & 1 << 24:         # EOP is only set with EOPIE
            self.regs[self.SR] = self.regs.get(self.SR, 0) | self.EOP
            self.update_irq()

    def _error(self, flag: int) -> None:
        self._first = None
        sr = self.regs.get(self.SR, 0) | flag
        if self.regs.get(self.CR, 0) & 1 << 25:         # ERRIE
            sr |= 2
        self.regs[self.SR] = sr
        self.update_irq()

    def read32(self, off):
        return super().read32(off) | (self.BSY if off == self.SR and self.op else 0)

    def write32(self, off, v):
        if off == self.KEYR:
            self.stage = self._key(v, self.stage)
            self.regs[self.CR] = self.regs.get(self.CR, 0) & ~self.LOCK | (self.locked and self.LOCK)
            self._wrong_key()
            return
        if off == self.OPTKEYR:
            self.optstage = self.optstage + 1 if v == (0x08192A3B, 0x4C5D6E7F)[self.optstage] else 0
            if self.optstage == 2:
                self.optstage = 0
                if not self.locked:
                    self.regs[self.CR] &= ~self.OPTLOCK
            return
        if off == self.SR:          # write 1 to clear
            self.regs[self.SR] = self.regs.get(self.SR, 0) & ~v
            return
        if off == self.CR:
            self._control(v)
            return
        if 0x20 <= off <= 0x74 and self.m.strict and self.regs[self.CR] & self.OPTLOCK:
            self._refused("option registers written while they are locked", 0)
            return
        self.regs[off] = v
        if off == 0x00:
            self._set_speed(v)
        if off == 0x00 and self.m.strict:
            rcc = self.m.bus.get("RCC")
            self.check_latency(rcc.clocks()[1], self.m.bus.get("PWR").fastest()[1])

    def _control(self, v: int) -> None:
        old = self.regs.get(self.CR, 0)
        if self.m.strict:
            if self.locked:
                if (v ^ old) & ~self.LOCK:
                    self._refused("controller (CR) written while it is locked", 0)
                return
            if self.op:             # RM0440: such an access stalls the bus until the operation has ended
                self.m.stall(self.op[0].when - self.m.now())
            if v & self.OPTSTRT and old & self.OPTLOCK:
                self._refused("option bytes programmed while they are locked", 0)
                v &= ~self.OPTSTRT
            v |= old & self.OPTLOCK
        if v & self.STRT:
            what = v & (self.PER | self.MER1 | self.MER2)
            wrong = what & self.PER and what != self.PER or v & self.PG
            if self.m.strict and (wrong or self.regs.get(self.SR, 0) & self.ERRORS):
                self._refused("erased with other modes on" if wrong else "erased with an old error flag set", 0)
                self._error(self.PGSERR)
            elif what & self.PER:
                self._erase((v >> 11 & 1) * self.bank_size + (v >> 3 & 0x7F) * self.page, self.page)
            else:
                for i, mer in enumerate((self.MER1, self.MER2)):
                    if what & mer:
                        self._erase(i * self.bank_size, self.bank_size)
        v &= ~(self.STRT | self.OPTSTRT)
        self.regs[self.CR] = v
        if not v & self.PG:
            self._first = None
        self.locked = self.locked or bool(v & self.LOCK)

    def _erase(self, off: int, size: int) -> None:
        size = min(size, self.m.flash_size - off)
        if size <= 0:
            return
        self._check_erase(off)
        self._start("erase", off, self.m.flash[off:off + size], b"\xff" * size)
        self.wear[off] = self.wear.get(off, 0) + 1
        ctypes.memset(ctypes.addressof(self.m.flash) + off, 0xFF, size)
        self.m.flash_changed(off, size)

    def _check_store(self, off, size, value):
        if not self.m.strict:
            return super()._check_store(off, size, value)
        # LOCK only protects CR: with PG left on, stores still program (RM0440, 3.3.5 and 3.3.7)
        cr, first = self.regs.get(self.CR, 0), self._first
        if not cr & self.PG:
            if not self._null_store(off, self.PGSERR):
                self._refused("written without the program bit", off)
                self._error(self.PGSERR)
        elif self.regs.get(self.SR, 0) & self.ERRORS:
            self._refused("written with an old error flag set", off)
            self._error(self.PGSERR)
        elif cr & (self.PER | self.MER1 | self.MER2):
            self._refused("written with an erase mode on", off)
            self._error(self.PGSERR)
        elif size != 4:
            self._refused(f"written with a store of {size} bytes", off)
            self._error(self.SIZERR)
        elif off != (first[0] + 4 if first else off & ~7):
            self._refused("written, but not a doubleword's two words in turn", off)
            self._error(self.PGAERR)
        elif first is None:
            self._first = off, value
        else:
            self._first, start = None, off - 4
            otp = start >= self.m.flash_size
            old = bytes(self.m.read(self.m.flash_base + start, 8))
            new = struct.pack("<2I", first[1], value)
            # RM0440, 3.3.1: a doubleword of the OTP area takes no second write, not even of 0
            if old.count(0xFF) != 8 and (otp or any(new)):
                self._refused("written a second time: it can be programmed once" if otp else "written without an erase", start)
                self._error(self.PROGERR)
                return True
            self._put(start, new if otp else new[:4])       # the rest is this store's
            for base in (self.m.flash_base, 0):
                self.m.uc.ctl_remove_cache(base + start, base + start + 4)
            self._start("program", start, old, new)
            return False
        return True


# --------------------------------------------------------------------------- GPIO
class GpioV2(n32.Gpio):
    """MODER/OTYPER/OSPEEDR/PUPDR/IDR/ODR/BSRR/LCKR/AFR/BRR."""

    pure_reads = (0x10,)
    IDR, ODR = 0x10, 0x14
    CONFIG = {0x00: (2, 0), 0x20: (4, 0), 0x24: (4, 8)}
    #: MODER after a reset, by port, and of the other ports (RM0440, 9.4.1): all pins analog but the debug port's
    RESET = {"A": 0xABFFFFFF, "B": 0xFFFFFEBF}, 0xFFFFFFFF

    def reset(self):
        before = self._drives()
        Base.reset(self)
        self.regs[0x00] = self.RESET[0].get(self.port, self.RESET[1])
        self._notify_drives(before)
        self._reconfigured(0xFFFF)

    def _find_outputs(self) -> int:
        moder = self.regs.get(0x00, 0)
        return sum(1 << n for n in range(16) if moder >> 2 * n & 3 == 1)

    def driven(self, pin: int) -> Optional[int]:
        """The level the port's output register drives on ``pin``, or None in the other
        modes (what an alternate function drives is not known here)."""
        return self.pin_out(pin) if self.regs.get(0x00, 0) >> 2 * pin & 3 == 1 else None

    def _idr(self) -> int:
        moder = self.regs.get(0x00, 0)
        pupdr = self.regs.get(0x0C, 0)
        odr = self.regs.get(0x14, 0)
        key = (moder, pupdr, odr, tuple(self.inputs.items()), self.float_level)
        if key == getattr(self, "_idr_key", None):
            return self._idr_val
        self._idr_key = key
        self._idr_val = v = self._compute_idr(moder, pupdr, odr)
        return v

    def _compute_idr(self, moder, pupdr, odr) -> int:
        v = 0
        for pin in range(16):
            mode = (moder >> (2 * pin)) & 3
            if mode == 3:           # analog: the input stage is off and reads 0 (RM0440, 9.3.12)
                bit = 0
            elif pin in self.inputs:
                bit = self.inputs[pin]
            else:
                pull = (pupdr >> (2 * pin)) & 3
                if mode == 1 or mode == 2:
                    bit = (odr >> pin) & 1
                elif pull == 1:
                    bit = 1
                elif pull == 2:
                    bit = 0
                else:
                    bit = self.float_level
            v |= (bit & 1) << pin
        return v

    def pin_out(self, pin):
        return (self.regs.get(0x14, 0) >> pin) & 1

    def read32(self, off):
        if off == 0x10:
            return self._idr()
        return self.regs.get(off, 0)

    def write32(self, off, v):
        old = self.regs.get(0x14, 0)
        drives = self._drives() if self.drive_watchers else None
        if off == 0x18:  # BSRR
            self.regs[0x14] = old & ~(v >> 16) | v & 0xFFFF     # set wins
        elif off == 0x28:  # BRR
            self.regs[0x14] = old & ~(v & 0xFFFF)
        else:
            self._write(off, v)
        self._written(old, drives)


class GpioF0(GpioV2):
    """The STM32F0's: all pins but the debug port's are inputs after a reset (RM0360, 8.4.1)."""

    RESET = {"A": 0x28000000}, 0


# --------------------------------------------------------------------------- USART
class UsartV2(n32.Usart):
    pure_reads = (0x1C,)

    O_CR1, O_CR2, O_CR3, O_BRR, O_STS, O_RDR, O_TDR = 0x00, 0x04, 0x08, 0x0C, 0x1C, 0x24, 0x28
    CR1_UE, CR1_RE = 1 << 0, 1 << 2
    STS_RESET = 0xC0 | (1 << 21) | (1 << 22)  # TXE TC TEACK REACK
    O_ICR, O_RQR = 0x20, 0x18

    def __init__(self, machine, name, base):
        super().__init__(machine, name, base)
        self.pclk_div = 1

    #: STM32G4: input divider by PRESC (0x2C)
    PRESC = (1, 2, 4, 6, 8, 10, 12, 16, 32, 64, 128, 256)

    def baud(self) -> int:
        brr = self.regs.get(self.O_BRR, 0)
        clk = self.kernel_clock() / self.PRESC[min(self.regs.get(0x2C, 0) & 0xF, 11)]
        if not brr or not clk:
            return 115200
        if self.name.startswith("LPUART"):
            return max(300, int(256 * clk / brr))
        if self.regs.get(self.O_CR1, 0) & 1 << 15:      # OVER8: bits 3:1 of the divider are BRR's 2:0
            return max(1200, int(2 * clk / (brr & 0xFFF0 | (brr & 7) << 1 or 1)))
        return max(1200, int(clk / brr))

    def frame_bits(self) -> float:
        """Start, 7 to 9 data bits (one of them the parity, if on), stop."""
        m = self.regs.get(self.O_CR1, 0) & 0x10001000
        return {0: 9, 0x1000: 10, 0x10000000: 8}.get(m, 9) + self.STOP_BITS[self.regs.get(0x04, 0) >> 12 & 3]

    #: position of each UART's clock selection in the G4's RCC_CCIPR, and in the F0's RCC_CFGR3
    CCIPR_SHIFT = {"USART1": 0, "USART2": 2, "USART3": 4, "UART4": 6, "UART5": 8, "LPUART1": 10}
    CFGR3_SHIFT = {"USART1": 0}

    def kernel_clock(self) -> int:
        """What the baud rate is divided from: the APB's clock, or what the firmware selected."""
        rcc = self.m.bus.peripherals.get("RCC")
        sel = 0
        if isinstance(rcc, RccG4) and self.name in self.CCIPR_SHIFT:
            sel = rcc.regs.get(0x88, 0) >> self.CCIPR_SHIFT[self.name] & 3
        elif isinstance(rcc, RccF0) and self.name in self.CFGR3_SHIFT:
            sel = (0, 1, 3, 2)[rcc.regs.get(0x30, 0) >> self.CFGR3_SHIFT[self.name] & 3]    # LSE before HSI here
        if sel == 2:
            return 16_000_000 if isinstance(rcc, RccG4) else 8_000_000
        return (self.pclk(), self.m.clock.hz, 0, 32_768)[sel]

    FIFOEN, RXFF, RXFT, TXFT = 1 << 29, 1 << 24, 1 << 26, 1 << 27
    #: characters in the receive FIFO and RDR that set RXFT, by CR3.RXFTCFG
    RX_LEVELS = (1, 2, 4, 6, 7, 8)
    #: bits that only change while the UART is off (RM0440, 37.8; RM0360, 23.7): CR1's word length, parity,
    #: oversampling, FIFO and driver enable times, CR2's stop bits and pin swap, the baud rate, the input divider
    FIXED = {0x00: 0x33FF9600, 0x04: 0xB000, 0x0C: 0xFFFFFFFF, 0x2C: 0xF}

    #: How long after it has turned its port on a firmware may begin to receive, s.  The Venus E Mini's inverter
    #: board 276 takes 0.76 s, with the DC/DC board already sending, and drops the overrun then.
    START_S = 1.0

    def reset(self):
        super().reset()
        #: when the receiver was turned on, and whether the firmware receives with an interrupt or DMA
        self._rx_since, self._receives = 0, False
        self._stop_waiting()

    def _stop_waiting(self) -> bool:
        ev, self._start_ev = getattr(self, "_start_ev", None), None
        if ev:
            ev.cancel()
        return bool(ev)

    def _loss_excuse(self):
        if self._receives:
            return ""
        end = self._rx_since + self.m.clock.ms_to_cycles(self.START_S * 1000)
        if self.m.clock.cycles >= end:
            return ""
        if self._start_ev is None:
            self._start_ev = self.m.clock.at(end, self._not_started, self.name + "-start")
        return self.EARLY

    EARLY = ", before the firmware began to receive"

    def _not_started(self) -> None:
        """Bytes were lost, and that was not just the start: a violation in place of the note."""
        self._stop_waiting()
        self.m.violation("uart", f"{self.name} overrun{self.EARLY}", f"{self.name} lost received bytes that were not read in "
                         f"time: the firmware polls for them, or did not begin to receive within {self.START_S:g} s")

    def signal(self, what: str) -> str:
        if self.regs.get(0x04, 0) & 1 << 15:            # CR2.SWAP
            self.m.pins.report(self.name + " swap", f"{self.name}: RX and TX are swapped (CR2.SWAP), as far as is known no "
                               "board has them that way", note=True)
            what = "RX" if super().signal(what).endswith("TX") else "TX"
            return f"{self.name}_{what}"
        return super().signal(what)

    def _fifo_on(self) -> bool:
        return bool(self.regs.get(self.O_CR1, 0) & self.FIFOEN)

    def rx_depth(self) -> int:
        return 9 if self._fifo_on() else 1      # the 8 of the FIFO and RDR: RXFF (RM0440, 40.8.9)

    def tx_depth(self) -> int:
        return 8 if self._fifo_on() else 1

    def _one_sample(self) -> bool:
        return bool(self.regs.get(self.O_CR3, 0) & 1 << 11)

    def tolerance(self) -> float:
        """RM0440, tables 374 and 375 (RM0360 has the same), for 8 data bits."""
        over8, one = self.regs.get(self.O_CR1, 0) >> 15 & 1, self._one_sample()
        if self.regs.get(self.O_BRR, 0) & 15:
            return ((0.0333, 0.0388), (0.02, 0.03))[over8][one]
        return ((0.0375, 0.04375), (0.025, 0.0375))[over8][one]

    def _overrun(self, b: int) -> None:
        if self.regs.get(self.O_CR3, 0) & 1 << 12:      # OVRDIS: the new one takes RDR
            self._to_data(b)
        else:
            self._set(self.ORE)

    def _fifo_flags(self, v):
        if self._fifo_on():
            v &= ~(self.RXFF | self.RXFT | self.TXFT)
            n = len(self._fifo) + 1 if v & self.RXNE else 0
            if n >= self.RX_LEVELS[min(self.regs.get(self.O_CR3, 0) >> 25 & 7, 5)]:
                v |= self.RXFT
            if n >= 9:
                v |= self.RXFF
            if v & self.TXE:        # the TX threshold flag follows TXFNF
                v |= self.TXFT
        return v

    def read32(self, off):
        if off == self.O_STS:
            v = self._fifo_flags(self.regs.get(off, 0))
            self._wait_polled(v)
            c1 = self.regs.get(self.O_CR1, 0)
            v = (v & ~((1 << 21) | (1 << 22))) | ((c1 & 8) << 18) | ((c1 & 4) << 20)
            return v
        return super().read32(off)

    def write32(self, off, v):
        if off == self.O_ICR:
            self._clr(v & 0x1B5F)
            self.update_irq()
            return
        if off == self.O_RQR:
            if v & (1 << 3):  # RXFRQ
                self._fifo.clear()
                self._clr(self.RXNE)
                self.update_irq()
            if v & 2 and not self.regs.get(self.O_STS, 0) & 1 << 18:        # SBKRQ: SBKF until it is sent
                self._set(1 << 18)
                self._send_break(lambda: self._clr(1 << 18))
            return
        if off == self.O_STS:
            return
        old = self.regs.get(off, 0)
        fixed = self.FIXED.get(off, 0) if self.m.strict and self.regs.get(self.O_CR1, 0) & self.CR1_UE else 0
        if (v ^ old) & fixed and (off != self.O_CR1 or v & self.CR1_UE):
            self.m.violation("uart", f"{self.name} {off} on", f"{self.name} {self.reg_name(off)} changed while it is on: the "
                             "chip takes that only while it is off")
            v = v & ~fixed | old & fixed
        if off == self.O_CR1 and v & 0x20 or off == self.O_CR3 and v & self.CR3_DMAR:
            self._receives = True
            self._stop_waiting()
        was = self.rx_enabled()
        if off == self.O_CR1 and old & ~v & self.CR1_UE:        # RM0440, 40.8.1: the flags are reset
            self._fifo.clear()
            self._clr(self.RXNE | 0x1F)
        super().write32(off, v)
        if self.rx_enabled() and not was and self._start_ev is None:
            self._rx_since = self.m.clock.cycles

    def level(self):
        sts = self._fifo_flags(self.regs.get(self.O_STS, 0))
        c1 = self.regs.get(self.O_CR1, 0)
        c3 = self.regs.get(self.O_CR3, 0)
        on = bool((sts & 0x80 and c1 & 0x80) or (sts & 0x40 and c1 & 0x40) or
                  (sts & 0x20 and c1 & 0x20) or (sts & 0x10 and c1 & 0x10) or (sts & 0x08 and c1 & 0x20) or
                  (sts & n32.PE and c1 & 0x100) or (sts & self.RXFF and c1 & 1 << 31) or
                  (sts & self.RXFT and c3 & (1 << 28)) or (sts & self.TXFT and c3 & (1 << 23)) or
                  (sts & 0x0E and c3 & 1))
        if self.name in self.irqs:
            irq = self.name
        else:
            cands = [n for n in self.irqs if "UART" in n.upper()] or list(self.irqs) or [self.name]
            irq = cands[0]
        return {irq: on}


# --------------------------------------------------------------------------- SPI (v2)
class SpiV2(n32.Spi):
    """The newer STM32 SPI: receive FIFO and other frame-size bits, so none of the N32's rules."""
    F1_RULES = False
    #: size of the transmit FIFO, bytes
    FIFO = 4

    def reset(self):
        super().reset()
        #: strict mode: frames that wait in the transmit FIFO, as it is off or a slave
        self._waiting: List[int] = []

    def _runs(self) -> bool:
        """Strict mode: whether it is on (SPE) and a master (MSTR); without there is no clock on the bus."""
        return not self.m.strict or self.regs.get(0x00, 0) & 0x44 == 0x44

    def _filled(self) -> int:
        """How many bytes the transmit FIFO holds: a frame of more than 8 bits (CR2.DS) takes two."""
        return len(self._waiting) * (2 if self.regs.get(0x04, 0) >> 8 & 0xF > 7 else 1)

    def _wait(self, v: int) -> None:
        """RM0440, 42.5.8 and 42.5.9: data written before the start wait in the transmit FIFO, which is full once it
        is more than half full (TXE = 0)."""
        me, cr1 = self.name, f"(CR1 = 0x{self.regs.get(0x00, 0):x})"
        if self._filled() > self.FIFO // 2:
            self.m.violation("spi", me + " full", f"{me} gets more data than its FIFO holds while SPE and MSTR are not both "
                             f"set {cr1}: they are lost")
            return
        self.m.violation("spi", me + " off", f"{me} gets data while SPE and MSTR are not both set {cr1}: they wait in its "
                         "FIFO", note=True)
        self._waiting.append(v)
        if self._filled() > self.FIFO // 2:
            self.regs[0x08] &= ~2

    def read32(self, off):
        v = super().read32(off)
        if off == 0x08 and self._waiting:
            n = self._filled()
            v = v & ~2 | (n <= self.FIFO // 2) << 1 | (1 if n == 1 else 2 if n == 2 else 3) << 11       # TXE, FTLVL
        return v

    def write32(self, off, v):
        if off == 0x0C and not self._runs():
            self._wait(v)
            return
        super().write32(off, v)
        if off == 0x00 and self._runs():
            waiting, self._waiting = self._waiting, []
            for w in waiting:
                super().write32(0x0C, w)
            if waiting:
                self.regs[0x08] |= 2
                self.update_irq()
            if v & 0x40 and self.dma_tx is not None:
                self.dma_tx.request()

    def dma_from_memory(self, ch, data):
        self.dma_tx = ch
        if self._runs():
            return super().dma_from_memory(ch, data)
        if self.dma_off() or ch.cfg() & 0x20:       # circular: starts with the SPI
            return None
        # TXE asks for data until the FIFO is more than half full; nothing leaves it
        n = 0
        while n < len(data) and self._filled() <= self.FIFO // 2:
            self._wait(data[n])
            n += 1
        if n == len(data):
            return 0
        ch._first += n
        ch.dma.regs[ch.off + 4] = len(data) - n
        return None

    def dma_off(self) -> bool:
        """Whether a transfer that waits does so as the SPI or its transmit DMA is off; a slave waits for its master."""
        return not (self.regs.get(0x00, 0) & 0x40 and self.regs.get(0x04, 0) & 2)


# --------------------------------------------------------------------------- DMA
#: the G4's request numbers in DMAMUX CxCR (stm32g4xx_ll_dmamux.h)
MUX_REQUESTS = """MEM2MEM GENERATOR0 GENERATOR1 GENERATOR2 GENERATOR3 ADC1 DAC1_CH1 DAC1_CH2 TIM6_UP TIM7_UP SPI1_RX
SPI1_TX SPI2_RX SPI2_TX SPI3_RX SPI3_TX I2C1_RX I2C1_TX I2C2_RX I2C2_TX I2C3_RX I2C3_TX I2C4_RX I2C4_TX USART1_RX USART1_TX
USART2_RX USART2_TX USART3_RX USART3_TX UART4_RX UART4_TX UART5_RX UART5_TX LPUART1_RX LPUART1_TX ADC2 ADC3 ADC4 ADC5 QSPI
DAC2_CH1 TIM1_CH1 TIM1_CH2 TIM1_CH3 TIM1_CH4 TIM1_UP TIM1_TRIG TIM1_COM TIM8_CH1 TIM8_CH2 TIM8_CH3 TIM8_CH4 TIM8_UP TIM8_TRIG
TIM8_COM TIM2_CH1 TIM2_CH2 TIM2_CH3 TIM2_CH4 TIM2_UP TIM3_CH1 TIM3_CH2 TIM3_CH3 TIM3_CH4 TIM3_UP TIM3_TRIG TIM4_CH1 TIM4_CH2
TIM4_CH3 TIM4_CH4 TIM4_UP TIM5_CH1 TIM5_CH2 TIM5_CH3 TIM5_CH4 TIM5_UP TIM5_TRIG TIM15_CH1 TIM15_UP TIM15_TRIG TIM15_COM TIM16_CH1
TIM16_UP TIM17_CH1 TIM17_UP TIM20_CH1 TIM20_CH2 TIM20_CH3 TIM20_CH4 TIM20_UP AES_IN AES_OUT TIM20_TRIG TIM20_COM HRTIM1_M HRTIM1_A
HRTIM1_B HRTIM1_C HRTIM1_D HRTIM1_E HRTIM1_F DAC3_CH1 DAC3_CH2 DAC4_CH1 DAC4_CH2 SPI4_RX SPI4_TX SAI1_A SAI1_B FMAC_READ FMAC_WRITE
CORDIC_READ CORDIC_WRITE UCPD1_RX UCPD1_TX""".split()

#: the F0's requests by channel (RM0360, table 26): a name, or with the bit of SYSCFG_CFGR1 that has to be 0 or 1
F0_REQUESTS = (
    (("ADC1", 8, 0),),
    (("ADC1", 8, 1), "SPI1_RX", ("USART1_TX", 9, 0), ("USART3_TX", 26, 1), "I2C1_TX"),
    ("SPI1_TX", ("USART1_RX", 10, 0), ("USART3_RX", 26, 1), "I2C1_RX"),
    ("SPI2_RX", ("USART1_TX", 9, 1), "USART2_TX", "I2C2_TX"),
    ("SPI2_TX", ("USART1_RX", 10, 1), "USART2_RX", "I2C2_RX"))


class DmaV1(n32.Dma):
    """In strict mode a channel serves the peripheral whose request DMAMUX (G4) or the table of the F0 leads to
    it, and its set-up stays while it is on.  Requests of timers and of the CORDIC are not modelled."""

    N32 = False

    def requests(self, i: int) -> List[str]:
        """The requests that reach channel ``i``, as far as marsemu models who makes them."""
        mux = self.m.bus.peripherals.get("DMAMUX")
        if mux is not None:
            n = mux.regs.get(4 * (i - 1 + (8 if self.name == "DMA2" else 0)), 0) & 0x7F
            return MUX_REQUESTS[n:n + 1]
        remap = self.m.bus.get("SYSCFG").regs.get(0x00, 0)
        return [q if isinstance(q, str) else q[0] for q in (F0_REQUESTS[i - 1] if i <= 5 else ())
                if isinstance(q, str) or remap >> q[1] & 1 == q[2]]

    def reaches(self, ch, owner) -> bool:
        """Strict mode: whether the requests of ``owner`` reach the channel that is set up for its data register."""
        if not self.m.strict or not hasattr(owner, "dma_from_memory") and not hasattr(owner, "dma_to_memory"):
            return True
        out = bool(ch.cfg() & 0x10)
        want = owner.name if isinstance(owner, AdcV2) else owner.name + ("_TX" if out else "_RX")
        got = self.requests(ch.idx)
        if want in got:
            return True
        me = f"{self.name} channel {ch.idx}"
        if got and got[0].startswith(("TIM", "HRTIM", "GENERATOR")):
            self.m.violation("unmodelled", f"{self.name}.{ch.idx}", f"{me} serves {owner.name} at the pace of {got[0]}: "
                             "marsemu does not model that", note=True)
        else:
            self.m.violation("dma", f"{me} {want}", f"{me} is set up for {want}, but gets the requests of "
                             f"{' '.join(got) or 'nobody'}")
        return False

    def write32(self, off, v):
        if self.m.strict and 0x08 <= off < 0xA8:
            i, reg = divmod(off - 0x08, 0x14)
            on, old = self.regs.get(0x08 + 0x14 * i, 0) & 1, self.regs.get(off, 0)
            # RM0440, 13.6: all but the enable and interrupt bits of CCR; CNDTR, CPAR and CMAR
            keep = 0 if not on else 0x7FF0 if reg == 0 and v & 1 else 0xFFFFFFFF if reg in (4, 8, 12) else 0
            if (v ^ old) & keep:
                self.m.violation("dma", f"{self.name}.{i + 1} locked {reg}", f"{self.name} channel {i + 1}: "
                                 f"{self.reg_name(off)} written while the channel is on")
                v = v & ~keep | old & keep
        super().write32(off, v)


# --------------------------------------------------------------------------- I2C (v2)
class I2cV2(n32.BusPoll, Base):
    """I2C controller (RM0440, 39.4.9; RM0360, 22.4.9), 7-bit addresses.  Each start, stop and byte takes
    its time on the bus and raises its flags at the end; an access from outside the running CPU (a debugger,
    a test) finds them at once.  Not modelled: target mode, DMA, SMBus and PEC, time-outs, 10-bit addresses."""

    TXIS, RXNE, NACKF, STOPF, TC, TCR, BUSY = 2, 4, 0x10, 0x20, 0x40, 0x80, 1 << 15
    START, STOP = 1 << 13, 1 << 14
    POLLED = (0x18, 0x04)

    def __init__(self, machine, name, base):
        self.devices: Dict[int, I2cDevice] = {}
        self.cur: Optional[I2cDevice] = None
        self.reading = False
        self.left = 0
        self.unknown_seen: set = set()
        self.default_ack = True
        self._ev = None
        super().__init__(machine, name, base)
        self.register_levels()

    def reset(self):
        super().reset()
        self._idle()

    def _idle(self) -> None:
        """Off (CR1.PE = 0): it lets go of the bus and drops its flags."""
        if self._ev is not None:
            self._ev.cancel()
        if self.cur is not None:
            self.cur.stop()
        self.cur, self.left = None, 0
        self._ev = None                         # the end of what is on the bus
        self._firing = False
        self._shift: Optional[int] = None       # a received byte that waits for RXDR: SCL is held low
        self.regs[0x18] = 0x1                   # TXE
        self.regs[0x04] = self.regs.get(0x04, 0) & ~(self.START | self.STOP)
        self._forget_loops()

    def level(self):
        isr = self.regs.get(0x18, 0)
        cr1 = self.regs.get(0x00, 0)
        ev = bool((cr1 & 2 and isr & 2) or (cr1 & 4 and isr & 4) or (cr1 & 0x40 and isr & 0xC0) or
                  (cr1 & 0x20 and isr & 0x20) or (cr1 & 0x10 and isr & 0x10))
        out = {}
        for n in self.irqs:
            out[n] = ev if n.endswith("EV") or n == self.name else False
        return out

    def _isr(self, set_=0, clr=0):
        self.regs[0x18] = (self.regs.get(0x18, 0) | set_) & ~clr

    def write32(self, off, v):
        if off == 0x04:
            self._write_cr2(v)
        elif off == 0x18:                       # ISR: only TXE can be set, which empties TXDR
            self._isr(set_=v & 1)
        elif off == 0x1C:                       # ICR
            self._isr(clr=v & 0x3F38)
        elif off == 0x28:
            self.regs[off] = v & 0xFF
            if self.cur is not None and not self.reading and self.regs[0x18] & self.TXIS:
                self._isr(clr=self.TXIS)
                self._bus(9 * self._scl(), lambda: self._sent(v & 0xFF))
        elif off == 0x10 and self.m.strict and self.regs.get(0x00, 0) & 1 and v != self.regs.get(off, 0):
            self._refuse("timing", "TIMINGR written while it is on")
            return
        elif off not in (0x20, 0x24):           # PECR, RXDR
            self.regs[off] = v
            if off == 0x00:
                if not v & 1:
                    self._idle()
                elif v & 0xC000 and self.m.strict:
                    self.m.violation("unmodelled", self.name + " dma", f"{self.name}: marsemu does not model its DMA", note=True)
        self.update_irq()

    def _write_cr2(self, v: int) -> None:
        old = self.regs.get(0x04, 0)
        self.regs[0x04] = v | old & (self.START | self.STOP)        # cleared by the hardware only
        if v & self.START and not old & self.START:
            if self._start(v):
                self._isr(clr=self.TC)
                # the start condition lasts SCLH, the address and its acknowledge nine periods
                self._bus(self._phases()[1] + 9 * self._scl(), lambda: self._addressed(v))
            else:
                self.regs[0x04] &= ~self.START
        elif v & self.STOP and not old & self.STOP:
            self._isr(clr=self.TC)
            if self.cur is None:
                self.regs[0x04] &= ~self.STOP
            elif self._ev is None and self._shift is None:          # else when the byte is over, with its acknowledge
                self._stop()
        elif self.regs[0x18] & self.TCR and v >> 16 & 0xFF:         # RELOAD: the next NBYTES
            self.left = v >> 16 & 0xFF
            self._isr(clr=self.TCR)
            self._next()

    def _refuse(self, key: str, text: str, note: bool = False) -> None:
        self.m.violation("i2c", f"{self.name} {key}", f"{self.name}: {text}", note=note)

    #: each I2C's clock selection in the G4's RCC_CCIPR and CCIPR2: register, position
    CLOCK_SEL = {"I2C1": (0x88, 12), "I2C2": (0x88, 14), "I2C3": (0x88, 16), "I2C4": (0x9C, 0)}

    def kernel_hz(self) -> float:
        """I2CCLK."""
        rcc = self.m.bus.peripherals.get("RCC")
        clk = float(self.m.clock.hz)
        if isinstance(rcc, RccG4):
            reg, shift = self.CLOCK_SEL[self.name]
            sel = rcc.regs.get(reg, 0) >> shift & 3
            clk = 16e6 if sel == 2 else clk if sel == 1 else clk / rcc.apb_div(self.name)
        elif isinstance(rcc, RccF0) and self.name == "I2C1":
            clk = clk if rcc.regs.get(0x30, 0) & 1 << 4 else 8e6                # CFGR3.I2C1SW: SYSCLK, or HSI
        elif isinstance(rcc, RccF0):
            clk /= rcc.apb_div(self.name)
        return clk

    def pclk(self) -> int:
        return self.m.clock.hz // self.m.bus.get("RCC").apb_div(self.name)

    def bus_hz(self) -> float:
        """Highest frequency of SCL by TIMINGR: without the rise times and what synchronises the pins."""
        t = self.regs.get(0x10, 0)
        return self.kernel_hz() / ((t >> 28) + 1) / ((t & 0xFF) + 1 + (t >> 8 & 0xFF) + 1)

    def _phases(self):
        """Core cycles that SCL is low and high: TIMINGR, and the two periods of I2CCLK (and the digital filter)
        it takes to see each edge.  The slopes and the analog filter, which are the board's and not fixed, are left out."""
        t, k = self.regs.get(0x10, 0), self.m.clock.hz / self.kernel_hz()
        sync = 2 + (self.regs.get(0x00, 0) >> 8 & 0xF)
        return tuple((n * ((t >> 28) + 1) + sync) * k for n in ((t & 0xFF) + 1, (t >> 8 & 0xFF) + 1))

    def _scl(self) -> float:
        return sum(self._phases())

    def _bus(self, cycles: float, then) -> None:
        """Something is on the bus: ``then`` when it is over."""
        if not self.m.running and not self._firing:
            then()
            return

        def end():
            self._ev, self._firing = None, True
            then()
            self._firing = False
            self.update_irq()
        self._polled.clear()
        self._tries = 0
        self._ev = self.m.clock.at(self.m.now() + max(1, int(cycles)), end, self.name)

    def read32(self, off):
        if off == 0x24:
            v = self.regs.get(0x24, 0)
            self._isr(clr=self.RXNE)
            if self._shift is not None:
                b, self._shift = self._shift, None
                self._received(b)
                self.update_irq()
            return v
        if off == 0x18 and self._ev is not None:
            self._wait_polled(off)
        return self.regs.get(off, 0)

    def _start(self, cr2) -> bool:
        """START was set: whether anything goes out on the bus."""
        addr7 = (cr2 >> 1) & 0x7F
        if self.m.strict:
            if not self.regs.get(0x00, 0) & 1:
                self._refuse("off", "a transfer is started while it is off (CR1.PE)")
                return False
            if self.bus_hz() > 1.1e6:       # Fast-mode Plus, and some room for what bus_hz leaves out
                self._refuse("rate", f"its bus runs at up to {self.bus_hz() / 1000:.0f} kHz: more than the 1 MHz of Fast-mode Plus")
            if cr2 & 0x1800:
                self.m.violation("unmodelled", self.name + " add10", f"{self.name}: marsemu does not model 10-bit addresses",
                                 note=True)
        pins = self.m.pins
        if pins is not None and not pins.bus(self.name + "_SCL", self.name + "_SDA"):
            return False
        if self.devices.get(addr7) is None and self.default_ack:
            if addr7 not in self.unknown_seen:
                self.unknown_seen.add(addr7)
                log.info("%s: transaction with unmodelled device 0x%02x", self.name, addr7)
            if self.m.strict:
                self._refuse(f"0x{addr7:02x}", f"addresses 0x{addr7:02x}, where marsemu knows no device: not acknowledged",
                             True)
            else:
                self.devices[addr7] = RegI2cDevice(addr7)
        self._isr(set_=self.BUSY)
        return True

    def _addressed(self, cr2) -> None:
        """The address is sent, with its acknowledge."""
        dev = self.devices.get(cr2 >> 1 & 0x7F)
        self.regs[0x04] &= ~self.START
        self.reading = bool(cr2 & 1 << 10)
        if dev is None or not dev.start(self.reading):
            self._nack()
            return
        self.cur = dev
        if self.m.strict:
            dev.clocked(self.bus_hz())
        self.left = cr2 >> 16 & 0xFF
        self._next()

    def _nack(self) -> None:
        """Not acknowledged: the stop comes by itself."""
        self._isr(set_=self.NACKF)
        self._stop()

    def _next(self) -> None:
        """After an acknowledge, with SCL low."""
        cr2 = self.regs.get(0x04, 0)
        if cr2 & self.STOP:
            self._stop()
        elif self.left:
            if self.reading:
                b = self.cur.read() & 0xFF
                self._bus(8 * self._scl(), lambda: self._received(b))   # there before its acknowledge
            else:
                self._isr(set_=self.TXIS)
        elif cr2 & 1 << 24:                     # RELOAD
            self._isr(set_=self.TCR)
        elif cr2 & 1 << 25:                     # AUTOEND
            self._stop()
        else:
            self._isr(set_=self.TC)

    def _sent(self, b: int) -> None:
        self.left = max(0, self.left - 1)
        if self.cur.write(b) is False:
            self._nack()
        else:
            self._next()

    def _received(self, b: int) -> None:
        if self.regs[0x18] & self.RXNE:         # RXDR is full: SCL stays low until it is read
            self._shift = b
            return
        self.regs[0x24] = b
        self._isr(set_=self.RXNE)
        self.left = max(0, self.left - 1)
        self._bus(self._scl(), self._next)

    def _stop(self) -> None:
        def end():
            if self.cur:
                self.cur.stop()
            self.cur, self._shift = None, None
            self.regs[0x04] = self.regs.get(0x04, 0) & ~self.STOP
            self._isr(set_=self.STOPF | 1, clr=self.BUSY | self.TC | self.TCR)
        self._isr(clr=self.TXIS)
        self._bus(self._scl(), end)


# --------------------------------------------------------------------------- ADC
class TimerG4(n32.Timer):
    """A timer whose update event can trigger ADC conversions (TRGO, with
    CR2.MMS = 2 "update"), the way firmware paces a control loop from TIM1 or
    TIM2.  The other master modes (compare references) are not modelled."""

    def __init__(self, machine, name, base):
        #: ADCs armed for this timer's TRGO
        self.trgo_adcs = set()
        if name in ("TIM2", "TIM5"):
            self.COUNT_MASK = 0xFFFFFFFF
        super().__init__(machine, name, base)

    def _trgo(self) -> bool:
        return bool(self.trgo_adcs) and (self.regs.get(0x04, 0) >> 4) & 7 == 2

    def _listened(self) -> bool:
        return self._trgo() or super()._listened()

    def capture(self, ch: int) -> None:
        # CCxS = 2: the input of the other channel of the pair.  TISEL (RM0440, 29.6.26): another input
        # than the pin; the F0 has none, and 0 there
        pins = self.m.pins
        ti = (ch - 1 ^ 1) + 1 if self.regs.get(0x18 if ch < 3 else 0x1C, 0) >> (0 if ch & 1 else 8) & 3 == 2 else ch
        if pins is not None and not self.regs.get(0x5C, 0) >> 8 * ti - 8 & 0xF and \
                self.regs.get(0x20, 0) >> 4 * ch - 4 & 1 and not pins.into(f"{self.name}_CH{ti}"):
            return
        super().capture(ch)

    def arm_adc(self, adc, on: bool) -> None:
        self._catch_up()
        (self.trgo_adcs.add if on else self.trgo_adcs.discard)(adc)
        self._schedule()

    def _update(self) -> None:
        super()._update()
        if self._trgo():
            for adc in sorted(self.trgo_adcs, key=lambda a: a.name):
                adc.timer_trigger(self.name)


class AdcV2(Base):
    """ADC of the G4 (RM0440, 21.4) and the F0 (RM0360, 12).

    A conversion takes its sampling time and the successive approximation that follows, times the
    oversampling ratio.  With DMA a sequence is sampled at its start, and its results are there when its last
    conversion is over; else, and where an interrupt waits for a conversion, each has its own time and is sampled
    when it begins.  Not modelled: dual mode, the queue of injected contexts (JSQR counts at once), gain
    compensation, bulb and triggered sampling, oversampling with one trigger per conversion, triggers of the
    F0's timers and of compare channels."""

    #: sampling time by SMPx and successive approximation by RES, ADC clocks (RM0440, 21.7.6 and table 170;
    #: RM0360, 12.10.6 and table 38)
    SAMPLING, SAMPLING_F0 = (2.5, 6.5, 12.5, 24.5, 47.5, 92.5, 247.5, 640.5), (1.5, 7.5, 13.5, 28.5, 41.5, 55.5, 71.5, 239.5)
    APPROXIMATION, APPROXIMATION_F0 = (12.5, 10.5, 8.5, 6.5), (12.5, 11.5, 9.5, 7.5)
    #: ADC clocks from a trigger to the sampling, by CKMODE (datasheets STM32G474, table 66, and STM32F070, tlatr; the
    #: F0's with its own oscillator is anywhere from 0.188 to 0.259 us); one more where an injected start breaks off a
    #: regular conversion
    LATENCY, LATENCY_F0 = (2.0, 2.0, 2.25, 2.125), (3.0, 2.75, 2.625, 2.625)
    #: a continuous sequence shorter than this (in strict mode, and else) is delivered several at a time by the
    #: DMA, or at its own pace as soon as somebody reads the results: saves events
    BATCH_US = 100, 1000
    #: a sequence whose DMA channel interrupts nobody is delivered with that of another ADC which ends up to this
    #: much later: one stop of the CPU less per switching period
    JOIN_US = 5
    EOC, EOS, OVR, JEOC, JEOS = 4, 8, 0x10, 0x20, 0x40
    ADSTART, JADSTART = 4, 8

    def __init__(self, machine, name, base, f0: bool = False):
        self.values: Dict[int, int] = {}
        self.default = 2048
        self.dma = None
        self.f0 = f0
        self.provider = None
        #: ends of the running conversions of the regular and the injected group
        self._conv = [None, None]
        #: the ADCs that run on the same triggers
        self.peers: list = []
        self._dma_exc, self._join = None, machine.clock.us_to_cycles(self.JOIN_US)
        self._armed: Dict[str, TimerG4] = {}        # timers whose TRGO triggers a group
        self._extsel = self.HRTIM_EXTSEL.get(name, {})
        # ADC1 and ADC2 share a vector, which the table gives to ADC1
        super().__init__(machine, name, base, irqs={"ADC1_2": 18} if name == "ADC2" else None)
        self.size = 0x100 if not f0 else 0x400
        self.register_levels()

    def level(self):
        on = bool(self.regs.get(0x00, 0) & self.regs.get(0x04, 0) & 0x7FF)
        return {n: on for n in self.irqs}

    def sample(self, ch):
        if self.provider:
            v = self.provider(self.name, ch)
            if v is not None:
                return v & 0xFFF
        return self.values.get(ch, self.default)

    def _samples(self, chans, seq) -> List[int]:
        """What ``chans``, all or some of a group's channels ``seq``, measure now."""
        if self.provider:
            vals = [self.sample(ch) for ch in chans]
        else:                                               # the common case, at tens of kHz under a power stage
            get, default = self.values.get, self.default
            vals = [get(ch, default) for ch in chans]
        if self.m.pins is not None:
            held = self.m.pins.analog(self, seq)
            if held:                                        # pins that the chip itself drives
                vals = [held.get(ch, v) for ch, v in zip(chans, vals)]
        return vals

    def sequence(self):
        if self.f0:
            sel = self.regs.get(0x28, 0)
            seq = [c for c in range(19) if sel >> c & 1] or [0]
            return seq[::-1] if self.regs.get(0x0C, 0) & 4 else seq         # SCANDIR
        sq1 = self.regs.get(0x30, 0)
        n = (sq1 & 0xF) + 1
        seq = []
        for i in range(n):
            if i < 4:
                seq.append((sq1 >> (6 + 6 * i)) & 0x1F)
            else:
                reg = 0x34 + 4 * ((i - 4) // 5)
                seq.append((self.regs.get(reg, 0) >> (6 * ((i - 4) % 5))) & 0x1F)
        return seq

    def read32(self, off):
        if off == 0x40:
            v = self.regs.get(off, 0)
            self.regs[0x00] = self.regs.get(0x00, 0) & ~self.EOC
            self._taken()
            return v
        if 0x80 <= off <= 0x8C:                         # JDRx: clears JEOC
            self.regs[0x00] = self.regs.get(0x00, 0) & ~self.JEOC
        return self.regs.get(off, 0)

    def reset(self):
        super().reset()
        if not self.f0:
            self.regs[0x08] = 1 << 29                   # DEEPPWD
            self.regs[0x0C] = 1 << 31                   # JQDIS
            self.regs[0x24] = self.regs[0x28] = 0x00FF0000
        self.regs[0x20] = 0x0FFF0000                    # watchdog thresholds
        self._halt()
        self._plan, self._plan_clock = None, None
        #: how many results beyond the thresholds came in a row (TR1.AWDFILT)
        self._outside = 0
        #: a one-shot DMA transfer is over: no more requests, and the data register stays as it is
        self._frozen = False
        #: strict mode: when the voltage regulator is up (None: it is off), and whether it was calibrated
        self._supplied: Optional[int] = 0 if self.f0 else None
        self._calibrated, self._cal_end = False, 0
        for ev in (getattr(self, "_cal_ev", None), getattr(self, "_ready_ev", None)):
            if ev:
                ev.cancel()
        self._cal_ev = self._ready_ev = None

    def _refuse(self, key: str, text: str, note: bool = False) -> None:
        self.m.violation("adc", f"{self.name} {key}", f"{self.name}: {text}", note=note)

    #: dividers by CCR.PRESC
    PRESC = (1, 2, 4, 6, 8, 10, 12, 16, 32, 64, 128, 256)

    def clock_hz(self) -> float:
        """The ADC's clock, 0 if there is none."""
        rcc, hz = self.m.bus.get("RCC"), self.m.clock.hz
        if self.f0:
            mode = self.regs.get(0x10, 0) >> 30
            if mode:
                return hz / rcc.apb_div(self.name) / (2, 4, 0x7FFFFFFF)[mode - 1]
            return 14e6 if rcc.regs.get(0x34, 0) & 5 != 4 else 0        # HSI14, unless HSI14DIS leaves it off
        first = self.name in ("ADC1", "ADC2")
        ccr = self.m.bus.get("ADC12_Common" if first else "ADC345_Common").regs.get(0x08, 0)
        mode = ccr >> 16 & 3
        if mode:
            return hz / (1, 2, 4)[mode - 1]
        sel = rcc.regs.get(0x88, 0) >> (28 if first else 30) & 3
        return (0, rcc.pll_p(), rcc.clocks()[0], 0)[sel] / self.PRESC[min(ccr >> 18 & 0xF, 11)]

    def _control(self, old: int, v: int) -> int:
        """Strict mode: what the chip makes of a write of ``v`` to CR (RM0440, 21.4.6-10; RM0360, 12.4)."""
        now, m = self.m.now(), self.m
        if not self.f0:
            if v & 1 << 29:                             # DEEPPWD turns the regulator off and loses the calibration
                v &= ~(1 << 28)
                self._calibrated = False
            if not v & 1 << 28:
                self._supplied = None
            elif self._supplied is None:
                self._supplied = now + m.clock.us_to_cycles(20)         # datasheet STM32G474, tADCVREG_STUP
        for bit, what in ((1 << 31, "calibrated"), (1, "enabled")):
            if not v & ~old & bit:
                continue
            hz = self.clock_hz()
            why = "without a clock (CCR.CKMODE and RCC CCIPR)" if not hz else \
                f"at {hz / 1e6:g} MHz: it takes at most {14 if self.f0 else 60} MHz" if hz > (14.1e6 if self.f0 else 60.1e6) else \
                "while its voltage regulator is off (CR.ADVREGEN)" if self._supplied is None else \
                "before its voltage regulator has started (20 us)" if now < self._supplied else \
                "while it is on" if bit != 1 and old & 1 else \
                "during its calibration" if bit == 1 and old >> 31 else ""
            if why:
                self._refuse(what, f"{what} {why}")
                v &= ~bit
            elif bit == 1 and self._calibrated and now < self._cal_end + 4 * m.clock.hz / hz:
                # the calibration clears ADEN again; ST's HAL knows, and sets it until ADRDY is there
                self._refuse("early", "enabled within 4 clocks of its calibration's end: it stays off", note=True)
                v &= ~bit
            elif bit == 1:
                if not self._calibrated:
                    self._refuse("uncalibrated", "enabled without a calibration: its results have an offset", note=True)
                # datasheets: tSTAB is a conversion (G4), or 14 clocks
                self._ready_ev = m.clock.at(now + int(15 * m.clock.hz / hz), self._ready, self.name + "-ready")
            else:
                clocks = 83 if self.f0 else 116         # datasheets: tCAL
                self._cal_ev = m.clock.at(now + int(clocks * m.clock.hz / hz), self._cal_done, self.name + "-cal")
        if old >> 31 and self._cal_ev:
            v |= 1 << 31
        starts = self.ADSTART if self.f0 else self.ADSTART | self.JADSTART
        if v & ~old & starts and (not (v | old) & 1 or v & 2):
            self._refuse("start", "started while it is off (CR.ADEN)")
            v &= ~starts | old
        return v

    def _cal_done(self) -> None:
        self._cal_ev, self._calibrated, self._cal_end = None, True, self.m.now()
        self.regs[0x08] = self.regs.get(0x08, 0) & ~(1 << 31)

    def _ready(self) -> None:
        self._ready_ev = None
        if self.regs.get(0x08, 0) & 1:
            self._flag(1)

    def _flag(self, bits: int) -> None:
        self.regs[0x00] = self.regs.get(0x00, 0) | bits
        if bits & self.regs.get(0x04, 0):
            self.update_irq()

    #: registers that only change while ADSTART = 0: the G4's CFGR, CFGR2, SMPR1, SMPR2, SQR1 to SQR4, and the F0's
    #: CFGR1, CFGR2, SMPR, CHSELR
    FIXED, FIXED_F0 = (0x0C, 0x10, 0x14, 0x18, 0x30, 0x34, 0x38, 0x3C), (0x0C, 0x10, 0x14, 0x28)

    def write32(self, off, v):
        if off == 0x00:  # ISR w1c
            self.regs[0x00] = self.regs.get(0x00, 0) & ~v
            if v & self.EOC:
                self._taken()
            return
        self._plan = None
        if off in (self.FIXED_F0 if self.f0 else self.FIXED) and self.m.strict and \
                self.regs.get(0x08, 0) & 4 and v != self.regs.get(off, 0):
            self._refuse(f"busy {off}", f"{self.reg_name(off)} changed while conversions run (CR.ADSTART): what that does "
                         "is not defined")
        if off == 0x08:  # CR
            self._settle()
            old = self.regs.get(0x08, 0)
            if self.m.strict:
                v = self._control(old, v)
            else:                       # ADCAL completes instantly
                v &= ~(1 << 31)
            # ADEN and ADSTART are set by software and cleared by hardware: writing 0
            # leaves them as they are (HAL's MODIFY_REG writes 0 to them when it sets
            # another bit, e.g. ADSTART right after ADEN)
            sticky = 1 | self.ADSTART | (0 if self.f0 else self.JADSTART)
            start = v & ~old & sticky & ~1
            v |= old & sticky
            if v & 1 and not self.m.strict:
                self._flag(1)                           # ADRDY
            if v & 2:                                   # ADDIS
                v &= ~(3 | sticky)
                self._halt()
            if v & 0x10:                                # ADSTP ends both groups with JAUTO
                v &= ~self.ADSTART
                self._halt(0)
                if not self.f0 and self._cfgr() >> 25 & 1:
                    self._halt(1)
            if v & 0x20 and not self.f0:                # JADSTP
                v &= ~self.JADSTART
                self._halt(1)
                self._resume(self.m.now())
            v &= ~0x30
            self.regs[0x08] = v
            self._arm()
            for j, bit in ((0, self.ADSTART), (1, self.JADSTART)):
                # without a power stage the HRTIM stands still: one conversion, as without a trigger
                if start & v & bit and not (self._source(j) and self._runs(j)):
                    self._convert(j)
            return
        self.regs[off] = v
        if off == 0x04:
            self.update_irq()
        elif self.m.strict and not self.f0 and (off == 0x10 and v & 0x0E010600 or off == 0xC0 and v):
            self._note("mode", "gain compensation, triggered sampling or triggered oversampling")

    def _note(self, key: str, what: str) -> None:
        self.m.violation("unmodelled", f"{self.name} {key}", f"{self.name}: marsemu does not model {what}", note=True)

    #: regular-group EXTSEL values of the timers' TRGO outputs, the same for all five ADCs
    #: (RM0440, tables 166 and 168)
    TRGO_EXTSEL = {4: "TIM3", 7: "TIM8", 9: "TIM1", 11: "TIM2", 12: "TIM4", 13: "TIM6", 14: "TIM15", 16: "TIM20", 30: "TIM7"}

    #: the injected group's JEXTSEL values (tables 167 and 169); HRTIM triggers 1 and 3 are ADC3 to 5's only
    TRGO_JEXTSEL = {0: "TIM1", 2: "TIM2", 5: "TIM4", 9: "TIM8", 12: "TIM3", 14: "TIM6", 15: "TIM15", 16: "TIM20", 30: "TIM7"}
    HRTIM_JEXTSEL = {19: 2, 20: 4}

    def _source(self, j: int):
        """What triggers the regular or the injected group: a timer's name, the number of an
        HRTIM trigger, "" for one that is not modelled, or None for software."""
        if j and self.f0:
            return None
        v = self.regs.get(0x4C, 0) if j else self._cfgr()
        if not v >> (7 if j else 10) & 3:
            return None
        if self.f0:
            return ""
        sel = v >> (2 if j else 5) & 0x1F
        if not j:
            return self.TRGO_EXTSEL.get(sel) or self._extsel.get(sel) or ""
        return self.TRGO_JEXTSEL.get(sel) or self.HRTIM_JEXTSEL.get(sel) or \
            self.name not in ("ADC1", "ADC2") and {27: 1, 28: 3}.get(sel) or ""

    def _runs(self, j: int) -> bool:
        """Whether the hardware trigger of a group comes at all."""
        if isinstance(self._source(j), int):
            hrtim = getattr(self.m, "hrtim", None)
            return hrtim is not None and hrtim.active
        return True

    def _arm(self) -> None:
        """Tell the timers that trigger a started group."""
        cr, used = self.regs.get(0x08, 0), {}
        for j, bit in ((0, self.ADSTART), (1, self.JADSTART)):
            src = self._source(j) if cr & bit else None
            if src == "" and self.m.strict:
                self._note(f"trigger {j}", "its trigger")
            tim = self.m.bus.peripherals.get(src) if isinstance(src, str) else None
            if tim is not None:
                used[src] = tim
        for src, tim in {**self._armed, **used}.items():
            if (src in used) != (src in self._armed):
                tim.arm_adc(self, src in used)
        self._armed = used

    def timer_trigger(self, name: str) -> None:
        """The TRGO of a timer came that :meth:`_arm` has told."""
        cr = self.regs.get(0x08, 0)
        if cr & self.ADSTART and self._source(0) == name:
            self._convert()
        if cr & self.JADSTART and self._source(1) == name:
            self._convert(1)

    #: regular-group EXTSEL values of the HRTIM ADC triggers (RM0440, tables 166 and 168)
    HRTIM_EXTSEL = {"ADC1": {21: 1, 22: 3}, "ADC2": {21: 1, 22: 3},
                    "ADC3": {21: 1, 22: 2}, "ADC4": {21: 1, 22: 2}, "ADC5": {21: 1, 22: 2}}

    def hrtim_trigger(self, trg: int) -> None:
        """HRTIM ADC trigger ``trg`` fired: convert if armed for it."""
        regs = self.regs
        cr = regs.get(0x08, 0)
        if cr & 4:
            cfgr = regs.get(0x0C, 0)
            if cfgr & 0xC00 and self._extsel.get(cfgr >> 5 & 0x1F) == trg:
                self._convert()
        if cr & 8 and self._source(1) == trg:
            self._convert(1)

    def _cfgr(self):
        return self.regs.get(0x0C, 0)

    # -- conversions
    def _injected(self) -> List[int]:
        v = self.regs.get(0x4C, 0)
        return [v >> 9 + 6 * i & 0x1F for i in range((v & 3) + 1)]

    def _timing(self):
        """(channels, clock cycles of each conversion, latency of the start) of both groups."""
        get, f0 = self.regs.get, self.f0
        if f0:
            clock = (get(0x10, 0) >> 30, self.m.clock.hz)
        else:
            ccr = self._common.regs.get(0x08, 0)
            rcc = self._rcc.regs if not ccr & 0x30000 else {}
            clock = (ccr >> 16 & 3, self.m.clock.hz, ccr, rcc.get(0x88), rcc.get(0x0C), rcc.get(0x08))
        if self._plan is None or clock != self._plan_clock:
            self._plan_clock = clock
            hz = self.clock_hz()
            per = self.m.clock.hz / hz if hz else 1.0       # no clock: strict mode does not let it get here
            cfg, cfg2 = get(0x0C, 0), get(0x10, 0)
            sar = (self.APPROXIMATION_F0 if f0 else self.APPROXIMATION)[cfg >> 3 & 3]
            if f0:
                smp = self.SAMPLING_F0[get(0x14, 0) & 7]
                sampling = lambda ch: smp
            else:
                table = (3.5, *self.SAMPLING[1:]) if get(0x14, 0) >> 31 else self.SAMPLING      # SMPPLUS
                sampling = lambda ch: table[get(0x14 if ch < 10 else 0x18, 0) >> 3 * (ch % 10) & 7]
            latency = (self.LATENCY_F0 if f0 else self.LATENCY)[clock[0]] * per
            plan = []
            for j, seq in enumerate((self.sequence(), [] if f0 else self._injected())):
                over = 2 << (cfg2 >> 2 & 7) if not f0 and cfg2 >> j & 1 else 1
                plan.append((seq, [(sampling(ch) + sar) * over * per for ch in seq], latency))
            self._plan = plan
            self._simple = self._plain(0) and not self._watched()
        return self._plan

    @property
    def _common(self):
        """The common registers of this ADC and its partners."""
        p = self.__dict__.get("_common_regs")
        if p is None:
            bus = self.m.bus
            p = self._common_regs = bus.get("ADC12_Common" if self.name in ("ADC1", "ADC2") else "ADC345_Common")
            self._rcc = bus.get("RCC")
        return p

    def _halt(self, *groups) -> None:
        """Conversions end without a result."""
        for j in groups or (0, 1):
            if self.__dict__.get("_conv") and self._conv[j] is not None:
                self._conv[j].cancel()
            self._conv[j] = None
        if 0 in groups or not groups:
            #: next conversion of the regular group, whether it waits for the injected group (a trigger, or to go on),
            #: a conversion that waits for the software (AUTDLY)
            self._next, self._waits, self._delayed = 0, "", False
            self._due = 0                                   # when a slowed-down continuous sequence would have been over
            self._late = False                              # its end was put off: JOIN_US
        if 1 in groups or not groups:
            self._jnext = 0

    def _resume(self, when: float) -> None:
        """The injected group is over: what the regular one waits with."""
        waits, self._waits = self._waits, ""
        if waits == "trigger":
            self._begin(when, True)
        elif waits:
            self._go_on(when, self._cfgr())

    def _settle(self) -> None:
        """Deliver a sequence that is over, and only waits for another ADC's (:attr:`JOIN_US`)."""
        if self._late and self._since + self._span <= self.m.now():
            ev = self._conv[0]
            ev.cancel()
            ev.fn()

    def _convert(self, j: int = 0) -> None:
        """A start of the regular or the injected group."""
        self._settle()
        # with AUTDLY a trigger has to wait until the last result was read, a start by software has not (21.4.27)
        unread = self._cfgr() >> 14 & 1 and self.regs.get(0x00, 0) & (self.JEOS if j else self.EOC) and \
            self._source(j) is not None
        if self._conv[j] is not None or unread or not j and (self._waits or self._delayed):
            # "any hardware triggers which occur while a conversion is ongoing are ignored" (RM0440, 21.4.18)
            if self.m.strict:
                self._refuse(f"busy {j}", "a trigger came before the conversions of the one before were over: it is "
                             "ignored", note=True)
            return
        if self.m.strict and not self.f0 and self._common.regs.get(0x08, 0) & 0x1F:
            self._note("dual", "dual mode")
        other = self._conv[1 - j]
        if not j:
            if other is not None:                           # after the injected sequence
                self._waits = "trigger"
                return
            self._begin(self.m.now(), True)
            return
        cycles = self._inject(self.m.now(), True, other is not None)
        if other is not None:
            # the conversion that runs is broken off, and starts again after the injected ones
            now = self.m.now()
            lost = (now - self._since) % self._span if now > self._since else 0
            for c in self._part:
                if lost < c:
                    break
                lost -= c
            other.cancel()
            more = int(cycles + lost)
            self._conv[0] = self.m.clock.at(other.when + more, other.fn, self.name)
            self._since += more
            self._due += more if self._due else 0

    def _begin(self, when: float, triggered: bool = False) -> None:
        """Start the regular group's next conversions at ``when``."""
        seq, cycles, latency = self._timing()[0]
        cfgr, regs, i = self._cfgr(), self.regs, self._next
        n = len(seq)
        end = min(n, i + (1 if self.f0 else (cfgr >> 17 & 7) + 1)) if cfgr >> 16 & 1 else n     # DISCEN
        dma = self.dma if cfgr & 1 else None
        if dma is None or not dma.active() or regs.get(0x04, 0) & 0x38E or cfgr >> 14 & 1:
            stop = i + 1                                    # one at a time
        else:
            stop = end if triggered else min(end, self._stop_at)
        if triggered:
            self._stop_at = end
            when += latency
        if i == 0 and stop == n:
            chans, self._part = seq, cycles
        else:
            chans, self._part = seq[i:stop], cycles[i:stop]
        self._span, self._since = sum(self._part), when
        vals = self._samples(chans, seq)
        end = int(when + self._span)
        self._late = False
        if stop > i + 1 and self._quiet(dma):
            for p in self.peers:                            # see JOIN_US
                ev = p._conv[0]
                if ev is not None and 0 < ev.when - end < self._join:
                    end, self._late = ev.when, True
                    break
        self._conv[0] = self.m.clock.at(end, lambda: self._regular_end(chans, vals, stop, n), self.name)

    def _quiet(self, dma) -> bool:
        """Whether the CPU gets no interrupt from the DMA's channel."""
        exc = self._dma_exc
        if exc is None:
            exc = self._dma_exc = 16 + dma.dma.irqs.get(dma.dma._irq_for(dma.idx), 0)
        return not self.m.nvic.enabled[exc]

    def _data(self, j: int, ch: int, v: int) -> tuple:
        """(what the data register shows of a 12-bit sample, what the watchdogs compare)."""
        cfgr, regs = self._cfgr(), self.regs
        res = cfgr >> 3 & 3
        low = 2 * res
        v >>= low                                           # fewer bits
        if not self.f0:
            cfg2 = regs.get(0x10, 0)
            if cfg2 >> j & 1:                               # 21.4.29: N samples, shifted and rounded; always to the right
                shift = min(cfg2 >> 5 & 0xF, 8)
                total = v * (2 << (cfg2 >> 2 & 7))
                # the watchdogs compare the upper 12 bits of 16
                v = (total >> shift) + (total >> shift - 1 & 1 if shift else 0) & 0xFFFF
                return v, v >> 4
            for off in (0x60, 0x64, 0x68, 0x6C):
                o = regs.get(off, 0)
                if o >> 31 and o >> 26 & 0x1F == ch:        # OFRy: offset and saturation; else the sign is extended
                    offset = (o & 0xFFF) >> low
                    v = v + offset if o >> 24 & 1 else v - offset
                    top = (1 << 12 - low) - 1
                    if o >> 25 & 1:
                        v = max(0, min(top, v))
                    if not cfgr >> 15 & 1:
                        return v & 0xFFFF, v << low
                    # figures 117 and 118: with a sign one bit less to the left, and 6 bits stay in the low byte
                    return v << (2 if res == 3 else 4 + low) - (not o >> 25 & 1) & 0xFFFF, v << low
        if cfgr >> (5 if self.f0 else 15) & 1:              # ALIGN; 6 bits stay in the low byte
            return v << (2 if res == 3 else 4 + low), v << low
        return v, v << low

    #: nothing but the sample itself ends up in the data register: CFGR.RES and ALIGN, CFGR2's oversampling
    def _plain(self, j: int) -> bool:
        regs = self.regs
        return not (regs.get(0x0C, 0) & (0x38 if self.f0 else 0x8018) or not self.f0 and (
            regs.get(0x10, 0) >> j & 1 or (regs.get(0x60, 0) | regs.get(0x64, 0) | regs.get(0x68, 0) | regs.get(0x6C, 0)) >> 31))

    def _watch(self, j: int, ch: int, v: int) -> None:
        """The analog watchdogs (RM0440, 21.4.28): a result outside of LTx to HTx sets the flag."""
        cfgr, get = self._cfgr(), self.regs.get
        bits = 0
        if cfgr >> (24 if j else 23) & 1 and not (cfgr >> 22 & 1 and cfgr >> 26 & 0x1F != ch):
            t = get(0x20, 0)
            if t & 0xFFF <= v <= t >> 16 & 0xFFF:
                self._outside = 0
            else:
                self._outside += 1
                if self.f0 or self._outside > t >> 12 & 7:
                    bits |= 0x80
        if not self.f0:
            for sel, tr, bit in ((0xA0, 0x24, 0x100), (0xA4, 0x28, 0x200)):
                if get(sel, 0) >> ch & 1 and not get(tr, 0) & 0xFF <= v >> 4 <= get(tr, 0) >> 16 & 0xFF:
                    bits |= bit
        if bits:
            self._flag(bits)

    def _watched(self) -> bool:
        get = self.regs.get
        return bool(get(0x0C, 0) & 0x1800000 or not self.f0 and (get(0xA0, 0) or get(0xA4, 0)))

    def _regular_end(self, chans, vals, stop: int, n: int, times: int = 1) -> None:
        """Conversions of the regular group are over, the sequence's up to ``stop`` of ``n`` (``times``: so
        often since the last call)."""
        when = self._since + self._span
        self._conv[0], self._due, self._late = None, 0, False
        regs = self.regs
        cfgr = regs.get(0x0C, 0)
        if self._plan is None:
            self._timing()
        if not self._simple:
            watch = self._watched()
            for i, ch in enumerate(chans):
                vals[i], raw = self._data(0, ch, vals[i])
                if watch:
                    self._watch(0, ch, raw)
        isr = regs.get(0x00, 0)
        dma, left = self.dma if cfgr & 1 else None, times * len(vals)
        if dma is not None and not isr & self.OVR and dma.active() and dma.ndtx:    # an overrun blocks the requests
            moved = vals
            if times > 1:
                if times > 2 * dma.total:                   # the same, short of some full turns of the buffer
                    times = dma.total + times % dma.total
                moved = vals * times
            left = 0 if dma.cfg() & 0x20 else max(0, len(moved) - dma.ndtx)
            isr &= ~self.EOC                                # its read of the data register clears it
            regs[0x40] = vals[-1]
            dma.push_many(moved)
            if not cfgr & 2 and not dma.ndtx and not dma.cfg() & 0x20:
                # one shot (DMACFG = 0, 21.4.26): with the transfer's end the sequence stops.  ADSTART goes as ever only
                # after a single sequence started by software, or with ADSTP (21.4.15)
                self._frozen = True
                if stop == n and not cfgr >> 13 & 1 and not cfgr >> 10 & 3:
                    regs[0x08] = regs.get(0x08, 0) & ~self.ADSTART
                self._halt(0)
                self._flag(2 | (self.EOS if stop == n else 0))
                return
        bits = 2 | (self.EOS if stop == n else 0)           # EOSMP comes with the result here
        if left and self._frozen and cfgr & 1 and not cfgr & 2:
            left = 0
        if left:
            lost = bool(isr & self.EOC) or left > 1
            if lost:
                bits |= self.OVR
            if cfgr >> 12 & 1:                              # OVRMOD: the last one wins
                regs[0x40] = vals[-1]
                bits |= self.EOC
            elif not isr & self.OVR:                        # else the result is discarded, until OVR is cleared
                if not isr & self.EOC:
                    regs[0x40] = vals[-left] if left <= len(vals) else vals[0]
                bits |= self.EOC
        regs[0x00] = isr | bits
        if regs[0x00] & regs.get(0x04, 0):
            self.update_irq()
        self._next = stop if stop < n else 0
        if stop < self._stop_at:
            self._go_on(when, cfgr)
            return
        soft = not cfgr >> 10 & 3
        again = cfgr >> 13 & 1 and not cfgr >> 16 & 1       # CONT, which DISCEN switches off
        if not again and soft:
            regs[0x08] = regs.get(0x08, 0) & ~self.ADSTART
        if not self.f0 and cfgr >> 25 & 1 and stop == n:    # JAUTO
            self._inject(when, False)
            self._waits = "next" if again else ""
            return
        if again:
            self._go_on(when, cfgr)

    def _go_on(self, when: float, cfgr: int) -> None:
        """The next conversion of a started sequence, or of continuous mode."""
        if not self._next:
            self._stop_at = len(self._timing()[0][0])
        unread = self.regs.get(0x00, 0) & self.EOC
        if cfgr >> 14 & 1 and unread:                       # AUTDLY, WAIT: once the result is read
            self._delayed = True
            return
        self._begin(when)
        if not cfgr >> 13 & 1 or self._next or self.regs.get(0x04, 0) & 0x38E or self._watched():
            return
        # a fast continuous sequence: several turns at once.  With DMA, or where nobody reads the results
        seq, cycles, _ = self._timing()[0]
        whole, floor = sum(cycles), self.m.clock.us_to_cycles(self.BATCH_US[not self.m.strict])
        dma = self._span == whole and len(self._part) == len(seq) and self.dma is not None and cfgr & 1
        if whole >= floor or not (dma or unread and len(seq) == 1 and not self.regs.get(0x04, 0) & self.OVR):
            return
        times = -int(-floor // whole)
        if dma and not (self.dma.cfg() & 0x20 and self._quiet(self.dma)):
            # not beyond the end of the transfer or the half of it, which somebody may wait for
            left, half = self.dma.ndtx, self.dma.total // 2
            times = max(1, min(times, -((half - left if left > half else -left) // len(seq))))
        ev = self._conv[0]
        ev.cancel()
        self._due = 0 if dma else ev.when

        def end():
            vals = self._samples(seq, seq)
            self._since += (times - 1) * self._span
            self._regular_end(seq, vals, len(seq), len(seq), times)
        self._conv[0] = self.m.clock.at(int(when + times * whole), end, self.name)

    def _taken(self) -> None:
        """The last result was fetched."""
        if self._delayed:
            self._delayed = False
            if self._conv[1] is not None:                   # after the injected sequence
                self._waits = "next"
            else:
                self._begin(self.m.now())
        elif self._due:                                     # a slowed-down conversion comes at its own time
            due, now = self._due, self.m.now()
            span = self._span
            if due <= now:
                due += ((now - due) // span + 1) * span
            self._conv[0].cancel()
            self._due = 0
            self._begin(due - span)

    def _inject(self, when: float, triggered: bool, breaks: bool = False) -> float:
        """Start the injected group at ``when``, breaking off (``breaks``) the regular one; returns how long it takes."""
        seq, cycles, latency = self._timing()[1]
        if breaks:
            latency += self.m.clock.hz / (self.clock_hz() or self.m.clock.hz)
        i = self._jnext
        end = i + 1 if triggered and self._cfgr() >> 20 & 1 else len(seq)           # JDISCEN
        if triggered:
            when += latency
        self._jconvert(when, seq, cycles, i, end)
        return sum(cycles[i:end]) + (latency if triggered else 0)

    def _jconvert(self, when, seq, cycles, i, end) -> None:
        v, = self._samples(seq[i:i + 1], seq)
        self._conv[1] = self.m.clock.at(int(when + cycles[i]), lambda: self._injected_end(when + cycles[i], seq, cycles, i, end, v),
                                        self.name)

    def _injected_end(self, when, seq, cycles, i, end, v) -> None:
        v, raw = self._data(1, seq[i], v)
        if self._watched():
            self._watch(1, seq[i], raw)
        self.regs[0x80 + 4 * i] = v
        last = i + 1 == len(seq)
        self._conv[1] = None
        self._jnext = 0 if last else i + 1
        if i + 1 < end:
            self._jconvert(when, seq, cycles, i + 1, end)
        elif not self.regs.get(0x4C, 0) >> 7 & 3:           # software start
            self.regs[0x08] = self.regs.get(0x08, 0) & ~self.JADSTART
        self._flag(self.JEOC | (self.JEOS if last else 0))
        if self._conv[1] is None:
            self._resume(when)

    def dma_to_memory(self, ch):
        self.dma, self._dma_exc, self._frozen = ch, None, False


# --------------------------------------------------------------------------- RTC (G4)
class RtcStm32(n32.Rtc):
    """The F0's RTC, and what the G4's has in common with it.  In strict mode its registers are write
    protected (PWR DBP, the keys in WPR, init mode), and nothing is set up without a clock (RCC_BDCR).  The
    calendar runs at the right rate whatever the prescaler."""

    INITSTS, PRE = 0x0C, 0x10
    #: registers behind the keys (RM0360, 21.4.6: all but TAFCR and ISR's flags)
    PROTECTED = frozenset((0x00, 0x04, 0x08, 0x10, 0x14, 0x1C, 0x20, 0x2C, 0x3C, 0x44, 0x48))
    CTRL = 0x08

    def reset(self):
        self._unlocked, self._last_key = False, 0
        super().reset()

    def _report(self, text: str) -> None:
        self.m.violation("rtc", text, text)

    def _clocked(self) -> bool:
        rcc = self.m.bus.get("RCC")
        bdcr = rcc.regs.get(rcc.BDCR, 0)
        source = ("", "LSE", "LSI", "HSE")[bdcr >> 8 & 3]
        return bool(bdcr >> 15 & 1 and source and rcc._on(source))

    def write32(self, off, v):
        if self.m.strict:
            v = self._accept(off, v)
            if v is None:
                return
        super().write32(off, v)

    def _accept(self, off: int, v: int) -> Optional[int]:
        """What the chip takes of a write, None for nothing."""
        name, sts = f"RTC {self.reg_name(off)}", self.regs.get(self.INITSTS, 0)
        if not self.m.bus.get("PWR").backup_open():
            self._report(f"{name} written while the backup domain is protected (PWR DBP)")
        elif off == 0x24:                           # WPR
            self._unlocked = (self._last_key, v & 0xFF) == (0xCA, 0x53)
            self._last_key = v & 0xFF
        elif not self._unlocked and off in self.PROTECTED:
            self._report(f"{name} written without the keys in RTC_WPR")
        elif off in (0x00, 0x04, self.PRE) and not sts & 0x40:
            self._report(f"{name} written outside init mode")
        elif off in (a for a, _ in self.ALARMS) and self.regs.get(self.CTRL, 0) & (
                0x100 if off == self.ALARMS[0][0] else 0x200):
            self._report(f"{name} written while the alarm is on")
        else:
            if off == self.INITSTS and (v ^ sts) & 0x80:
                if not self._unlocked:
                    self._report("the RTC's init mode is changed without the keys in RTC_WPR")
                    return v & ~0x80 | sts & 0x80   # the flags need no key
                if v & 0x80 and not self._clocked():
                    self._report("the RTC is set up without a clock (RCC_BDCR): it does not enter init mode")
                    return v & ~0x80
            return v
        return None


class RtcG4(RtcStm32):
    """G4 RTC: TR/DR/SSR/ICSR/PRER/WUTR/CR/.../SR/SCR."""

    ALARMS = ((0x40, 1), (0x48, 2))
    FLAGS, CTRL = 0x50, 0x18
    PROTECTED = frozenset((0x00, 0x04, 0x10, 0x14, 0x18, 0x28, 0x2C, 0x40, 0x44, 0x48, 0x4C))     # RM0440, 37.6

    pure_reads = (0x00, 0x04, 0x08, 0x0C, 0x54)

    def level(self):
        sr = self.regs.get(0x50, 0)
        cr = self.regs.get(0x18, 0)
        return {"RTC_WKUP": bool(sr & 4 and cr & 0x4000), "RTC_ALARM": bool(sr & 1 and cr & 0x1000 or sr & 2 and cr & 0x2000)}

    def read32(self, off):
        if off in (0x00, 0x04):
            return super().read32(off)
        if off == 0x08:
            return 0xFF - int((self.m.clock.seconds % 1) * 256)
        if off == 0x0C:
            return self.regs.get(0x0C, 0) | 0x20 | 0x04 | 0x10
        if off == 0x54:  # MISR: the flags whose interrupt is on (ALRAIE, ALRBIE, WUTIE)
            return self.regs.get(0x50, 0) & self.regs.get(0x18, 0) >> 12 & 7
        return self.regs.get(off, 0)

    def write32(self, off, v):
        if self.m.strict:
            v = self._accept(off, v)
            if v is None:
                return
        if off == 0x0C:
            self._init_mode(bool(v & 0x80))
            self.regs[0x0C] = (v & 0x80) | (0x40 if v & 0x80 else 0) | 0x37
            return
        if off == 0x5C:  # SCR
            self.regs[0x50] = self.regs.get(0x50, 0) & ~v
            self.update_irq()
            return
        if off in (0x00, 0x04):
            self._write_calendar(off, v)
            return
        turned_on = v & ~self.regs.get(off, 0)
        self.regs[off] = v
        if off in (0x18, 0x14):
            self._wkup_g4()
        if off in (0x18, 0x40, 0x48):
            self._arm_alarms()
        if off == 0x18 and turned_on & 0x7000:
            self.update_irq()

    def _wkup_g4(self):
        if self.wkup_ev:
            self.wkup_ev.cancel()
            self.wkup_ev = None
        cr = self.regs.get(0x18, 0)
        if cr & 0x400:
            sel = cr & 7
            n = (self.regs.get(0x14, 0) & 0xFFFF) + 1
            secs = max(n if sel & 4 else n * (16 >> sel) / 32768.0, 0.001)

            def fire():
                self.regs[0x50] = self.regs.get(0x50, 0) | 4
                self.m.bus.get("EXTI").trigger(20)
                self.update_irq()
                self._wkup_g4()
            self.wkup_ev = self.m.clock.after(int(secs * self.m.clock.hz), fire, "rtc-wkup")


class TampG4(Base):
    """Tamper block: holds the backup registers, so a system reset leaves it alone."""

    def system_reset(self, why):
        pass

    def backup_reset(self) -> None:
        self.reset()

    def write32(self, off, v):
        if self.m.strict and not self.m.bus.get("PWR").backup_open():
            self.m.violation("rtc", "TAMP", f"TAMP {self.reg_name(off)} written while the backup domain is protected (PWR "
                             "CR1.DBP)")
            return
        super().write32(off, v)


# --------------------------------------------------------------------------- CORDIC (G4)
class Cordic(Base):
    """G4 CORDIC coprocessor: cos, sin, phase, modulus, arctan, sqrt (and the
    hyperbolic functions) on q1.31 or packed q1.15 arguments, computed in
    floating point.  CSR 0x00, WDATA 0x04, RDATA 0x08."""

    pure_reads = (0x00,)
    raw_reads = (0x08,)

    def reset(self):
        super().reset()
        self.regs[0x00] = 0x50  # PRECISION 5
        self.args = [0.0, 1.0]  # the second argument resets to 0x7FFFFFFF (~1)
        self.nargs_seen = 0
        self.results = []

    def _csr(self):
        return self.regs.get(0x00, 0)

    @staticmethod
    def _q31(v):
        v &= 0xFFFFFFFF
        return (v - (1 << 32) if v & 0x80000000 else v) / 2147483648.0

    @staticmethod
    def _q15(v):
        v &= 0xFFFF
        return (v - (1 << 16) if v & 0x8000 else v) / 32768.0

    @staticmethod
    def _to_q(x, bits):
        full = 1 << (bits - 1)
        v = round(x * full)
        if v >= full:
            v = full - 1
        elif v < -full:
            v = -full
        return v & ((full << 1) - 1)

    def read32(self, off):
        if off == 0x00:
            return self._csr() | (0x80000000 if self.results else 0)
        if off == 0x08:
            return self.results.pop(0) if self.results else 0
        return self.regs.get(off, 0)

    def write32(self, off, v):
        if off == 0x00:
            self.regs[0x00] = v & 0x7FFFFFFF
            self.nargs_seen = 0
            return
        if off != 0x04:
            self.regs[off] = v
            return
        csr = self._csr()
        if csr >> 22 & 1:  # ARGSIZE: two q1.15 in one word
            self.args = [self._q15(v), self._q15(v >> 16)]
            self._compute()
            return
        self.args[self.nargs_seen] = self._q31(v)
        self.nargs_seen += 1
        if self.nargs_seen >= (2 if csr >> 20 & 1 else 1):
            self.nargs_seen = 0
            self._compute()

    def _compute(self):
        csr = self.regs.get(0x00, 0)
        func, scale = csr & 0xF, (csr >> 8) & 7
        a, b = self.args
        r1 = r2 = 0.0
        try:
            if func in (0, 1):            # cos / sin of a*pi, times modulus b
                c, s_ = b * math.cos(a * math.pi), b * math.sin(a * math.pi)
                r1, r2 = (c, s_) if func == 0 else (s_, c)
            elif func in (2, 3):          # phase / modulus of (a, b)
                ph, mod = math.atan2(b, a) / math.pi, math.hypot(a, b)
                r1, r2 = (ph, mod) if func == 2 else (mod, ph)
            elif func == 4:               # arctan(a * 2^n) / pi * 2^-n
                r1 = math.atan(a * (1 << scale)) / math.pi / (1 << scale)
            elif func in (5, 6):          # cosh / sinh of a * 2^n, results * 2^-n
                x = a * (1 << scale)
                ch, sh = math.cosh(x) / (1 << scale), math.sinh(x) / (1 << scale)
                r1, r2 = (ch, sh) if func == 5 else (sh, ch)
            elif func == 7:
                r1 = math.atanh(a * (1 << scale)) / (1 << scale)
            elif func == 8:               # ln(a * 2^n) * 2^-(n+1)
                r1 = math.log(a * (1 << scale)) / (1 << (scale + 1))
            elif func == 9:               # sqrt(a * 2^n) * 2^-n
                r1 = math.sqrt(max(0.0, a * (1 << scale))) / (1 << scale)
        except (ValueError, OverflowError):
            r1 = r2 = 0.0
        if csr >> 21 & 1:  # RESSIZE: two q1.15 in one word
            self.results = [self._to_q(r1, 16) | self._to_q(r2, 16) << 16]
        else:
            self.results = [self._to_q(r1, 32)] + ([self._to_q(r2, 32)] if csr >> 19 & 1 else [])


# --------------------------------------------------------------------------- CRC (v2)
class CrcV2(Base):
    pure_reads = (0x00,)

    def reset(self):
        super().reset()
        self.regs.update({0x10: 0xFFFFFFFF, 0x14: 0x04C11DB7})
        self.crc = 0xFFFFFFFF

    def _cfg(self):
        cr = self.regs.get(0x08, 0)
        width = {0: 32, 1: 16, 2: 8, 3: 7}[(cr >> 3) & 3]
        return width, (cr >> 5) & 3, bool(cr & 0x80)

    def _feed(self, value, nbytes):
        width, rev_in, _ = self._cfg()
        poly = self.regs.get(0x14, 0x04C11DB7) & ((1 << width) - 1)
        data = value & ((1 << (8 * nbytes)) - 1)
        if rev_in == 1:  # by byte
            data = int.from_bytes(bytes(int(f"{b:08b}"[::-1], 2) for b in data.to_bytes(nbytes, "little")), "little")
        elif rev_in == 2:  # by half-word
            data = int(f"{data:0{8 * nbytes}b}"[::-1], 2) if nbytes == 1 else data
        elif rev_in == 3:  # by word
            data = int(f"{data:0{8 * nbytes}b}"[::-1], 2)
        crc = self.crc
        top = 1 << (width - 1)
        mask = (1 << width) - 1
        for i in range(8 * nbytes - 1, -1, -1):
            bit = (data >> i) & 1
            fb = bool(crc & top) ^ bit
            crc = ((crc << 1) & mask) ^ (poly if fb else 0)
        self.crc = crc

    def write(self, off, size, value):
        if off < 4:
            self._feed(value, size)
            return
        super().write(off, size, value)

    def write32(self, off, v):
        if off == 0x00:
            self._feed(v, 4)
            return
        if off == 0x08:
            if v & 1:
                self.crc = self.regs.get(0x10, 0xFFFFFFFF)
                v &= ~1
        if off == 0x10:
            self.crc = v
        self.regs[off] = v

    def read32(self, off):
        if off == 0x00:
            width, _, rev_out = self._cfg()
            if rev_out:
                return int(f"{self.crc:0{width}b}"[::-1], 2)
            return self.crc
        return self.regs.get(off, 0)


# --------------------------------------------------------------------------- FDCAN
# Message RAM layout of one STM32G4 FDCAN instance (0x350 bytes, fixed).
_STD_FLT, _EXT_FLT, _RXF0, _RXF1, _TXEF, _TXB = 0x000, 0x070, 0x0B0, 0x188, 0x260, 0x278
_ELEM = 0x48
_DLC_LEN = [0, 1, 2, 3, 4, 5, 6, 7, 8, 12, 16, 20, 24, 32, 48, 64]


class Fdcan(Base):
    """STM32G4 FDCAN: classic-CAN frames, TX FIFO, RX FIFO 0/1 with the filter
    lists and global filter, interrupt lines 0/1.  Frames leave through
    ``tx_listeners`` and arrive through :meth:`inject`."""

    pure_reads = (0x90, 0x98)

    def __init__(self, machine, name, base, ram_base=0x4000A400, ram_index=0):
        self.ram = ram_base + ram_index * 0x350
        self.tx_listeners = []
        self.fifo = ([], [])  # frames waiting in RX FIFO 0/1 (element contents)
        super().__init__(machine, name, base)
        self.register_levels()

    def reset(self):
        super().reset()
        if getattr(self, "_tx_ev", None) is not None:
            self._tx_ev.cancel()
        self._tx_ev = None                  # looks again for the pins that TXBRP waits for
        # CCCR.INIT, NBTP, TXFQS free level, XIDAM
        self.regs.update({0x18: 0x1, 0x1C: 0x06000A03, 0xC4: 0x3, 0x84: 0x1FFFFFFF})
        if hasattr(self, "fifo"):
            self.fifo[0].clear()
            self.fifo[1].clear()

    #: registers that need INIT and CCE (RM0440, 44.4): DBTP, RWD, NBTP, TSCC, TOCC, TDCR, RXGFC, XIDAM, TXBC
    LOCKED = frozenset((0x0C, 0x14, 0x1C, 0x20, 0x28, 0x48, 0x80, 0x84, 0xC0))

    def _refuse(self, key: str, text: str) -> None:
        self.m.violation("can", f"{self.name} {key}", f"{self.name}: {text}")

    def bit_rate(self) -> float:
        """Bits per second by NBTP, CKDIV and the kernel clock that the RCC selects; 0 without a clock."""
        rcc = self.m.bus.get("RCC")
        if not isinstance(rcc, RccG4):
            return 0
        sel = rcc.regs.get(0x88, 0) >> 24 & 3
        clk = (rcc.hse_hz if rcc._on("HSE") else 0, rcc.pll_q(), rcc.clocks()[2], 0)[sel]
        first = self.m.bus.peripherals.get("FDCAN1", self)
        clk /= 2 * (first.regs.get(0x100, 0) & 0xF) or 1
        t = self.regs.get(0x1C, 0x06000A03)
        return clk / ((t >> 16 & 0x1FF) + 1) / (3 + (t >> 8 & 0xFF) + (t & 0x7F))

    # -- message RAM helpers
    def _rd(self, a):
        return self.m.bus.read(self.ram + a, 4)

    def _wr(self, a, v):
        self.m.bus.write(self.ram + a, v & 0xFFFFFFFF, 4)

    def read32(self, off):
        if off in (0x90, 0x98):  # RXFnS
            q = self.fifo[(off - 0x90) // 8]
            n = min(len(q), 3)
            st = n | (0x1000000 if n >= 3 else 0)
            return st | (self.regs.get(off, 0) & 0x2000000)
        return self.regs.get(off, 0)

    def write32(self, off, v):
        cccr = self.regs.get(0x18, 0)
        if off == 0x18:  # CCCR: INIT/CCE read back; CCE only with INIT
            if not v & 1:
                v &= ~2
            self.regs[off] = v
            if self.m.strict and cccr & 1 and not v & 1 and not self.bit_rate():
                self._refuse("clock", "goes on the bus without a kernel clock (RCC CCIPR.FDCANSEL)")
            return
        if self.m.strict and off in self.LOCKED and cccr & 3 != 3 and v != self.regs.get(off, 0):
            self._refuse(f"locked {off}", f"{self.reg_name(off)} written without CCCR.INIT and CCE: it stays")
            return
        if off == 0xCC:  # TXBAR: send buffers
            if self.m.strict and cccr & 3:
                self._refuse("init", "a frame is to be sent while it is being set up (CCCR.INIT): it stays off the bus")
                return
            self._request(self.regs.get(0xC8, 0) | v & 7)
            for r in (0xD4, 0xD8):
                self.regs[r] = self.regs.get(r, 0) & ~v
            self._transmit()
            return
        if off == 0xD0:  # TXBCR: give up what has not gone out
            self._request(self.regs.get(0xC8, 0) & ~v)
            self.regs[0xD8] = self.regs.get(0xD8, 0) | v & 7
            return
        if off == 0x50:  # IR w1c
            self.regs[0x50] = self.regs.get(0x50, 0) & ~v
            self.update_irq()
            return
        if off in (0x94, 0x9C):  # RXFnA: acknowledge up to the given index
            q = self.fifo[(off - 0x94) // 8]
            if q:
                q.pop(0)
            self._load(0 if off == 0x94 else 1)
            return
        self.regs[off] = v
        if off in (0x54, 0x58, 0x5C):
            self.update_irq()

    def _request(self, pending: int) -> None:
        """TXBRP, and TXFQS with the free level, put index and full bit that go with it."""
        self.regs[0xC8] = pending
        free = [i for i in range(3) if not pending >> i & 1]
        self.regs[0xC4] = len(free) | free[0] << 16 if free else 1 << 21

    def _transmit(self) -> None:
        """The pending buffers go out, as soon as the block is on its pins."""
        if self._tx_ev is not None:
            self._tx_ev.cancel()
            self._tx_ev = None
        v, pins = self.regs.get(0xC8, 0), self.m.pins
        if not v:
            return
        if pins is not None and (self.m.strict and self.regs.get(0x18, 0) & 1 or not pins.can(self.name + "_")):
            self._tx_ev = self.m.clock.after_ms(1, self._transmit, self.name + "-tx")
            return
        self._request(0)
        for i in range(3):
            if v & (1 << i):
                self._send(_TXB + i * _ELEM)
        self.regs[0xD4] = self.regs.get(0xD4, 0) | v  # TXBTO
        self.regs[0x50] = self.regs.get(0x50, 0) | (1 << 7) | (1 << 9)  # IR.TC, IR.TFE
        self.update_irq()

    def _send(self, a):
        t0, t1 = self._rd(a), self._rd(a + 4)
        ln = _DLC_LEN[(t1 >> 16) & 0xF]
        data = b"".join(self._rd(a + 8 + 4 * k).to_bytes(4, "little") for k in range((ln + 3) // 4))[:ln]
        xtd = bool(t0 & (1 << 30))
        ident = t0 & 0x1FFFFFFF if xtd else (t0 >> 18) & 0x7FF
        for l in self.tx_listeners:
            l(ident, data, xtd)

    # -- reception
    def _match(self, ident: int, xtd: bool):
        """Return the target FIFO (0/1) or None, applying filters like the hardware."""
        return self._route(ident, xtd)[0]

    def _route(self, ident: int, xtd: bool):
        """(target FIFO 0/1 or None, the R1 bits the RX element gets for it): the
        index of the filter that accepted the frame (FIDX, bits 30:24), or ANMF
        (bit 31) when the global filter took a frame no filter matched.
        Firmware routes on FIDX: HAL reports it as ``RxHeader.FilterIndex``."""
        gfc = self.regs.get(0x80, 0)
        if xtd:
            n, base = (gfc >> 24) & 0xF, _EXT_FLT
            mask = self.regs.get(0x84, 0x1FFFFFFF) & 0x1FFFFFFF
            ident_m = ident & mask
        else:
            n, base = (gfc >> 16) & 0x1F, _STD_FLT
            ident_m = ident
        for i in range(n):
            if xtd:
                f0, f1 = self._rd(base + 8 * i), self._rd(base + 8 * i + 4)
                fec, id1, ft, id2 = f0 >> 29, f0 & 0x1FFFFFFF, f1 >> 30, f1 & 0x1FFFFFFF
            else:
                f = self._rd(base + 4 * i)
                ft, fec, id1, id2 = f >> 30, (f >> 27) & 7, (f >> 16) & 0x7FF, f & 0x7FF
            if fec == 0:
                continue
            if ft == 0:
                hit = id1 <= ident_m <= id2
            elif ft == 1:
                hit = ident_m in (id1, id2)
            elif ft == 2:
                hit = (ident_m & id2) == (id1 & id2)
            else:
                hit = xtd and id1 <= ident <= id2
            if not hit:
                continue
            if fec in (1, 5):
                return 0, i << 24
            if fec in (2, 6):
                return 1, i << 24
            if fec == 3:
                return None, 0
            if fec in (4, 7):
                continue
        anf = (gfc >> 2) & 3 if xtd else (gfc >> 4) & 3
        return (anf, 1 << 31) if anf < 2 else (None, 0)

    def inject(self, ident: int, data: bytes, xtd: bool = False) -> bool:
        if self.regs.get(0x18, 0) & 1:  # INIT: not on the bus
            return False
        if self.m.pins is not None and not self.m.pins.into(self.name + "_RX"):
            return False
        f, r1 = self._route(ident, xtd)
        if f is None:
            return False
        q = self.fifo[f]
        if len(q) >= 3:
            self.regs[0x50] = self.regs.get(0x50, 0) | (1 << (2 + 3 * f))  # RFnL lost
            self.update_irq()
            return False
        q.append((ident, bytes(data)[:8], xtd, r1))
        self.regs[0x50] = self.regs.get(0x50, 0) | (1 << (3 * f)) | ((1 << (1 + 3 * f)) if len(q) >= 3 else 0)
        self._load(f)
        self.update_irq()
        return True

    def _load(self, f):
        """Keep the FIFO head in element 0 of the FIFO area (get index stays 0)."""
        q = self.fifo[f]
        if not q:
            return
        ident, data, xtd, r1 = q[0]
        a = (_RXF0, _RXF1)[f]
        self._wr(a, (ident & 0x1FFFFFFF) | (1 << 30) if xtd else (ident & 0x7FF) << 18)
        self._wr(a + 4, r1 | len(data) << 16)
        d = data.ljust(8, b"\0")
        self._wr(a + 8, int.from_bytes(d[:4], "little"))
        self._wr(a + 12, int.from_bytes(d[4:], "little"))

    def level(self):
        ir = self.regs.get(0x50, 0) & self.regs.get(0x54, 0)
        ils = self.regs.get(0x58, 0)
        ile = self.regs.get(0x5C, 0)
        groups = [ir & 0x7, ir & 0x38, ir & 0x1C0, ir & 0x1E00, ir & 0x30000 | ir & 0xE000, ir & 0x1C0000, ir & 0xE00000]
        lines = [False, False]
        for g, active in enumerate(groups):
            if active:
                lines[(ils >> g) & 1] = True
        names = list(self.irqs)
        out = {}
        for i, n in enumerate(names[:2]):
            out[n] = bool(lines[i] and ile & (1 << i))
        return out


class WwdgStm32(n32.Wwdg):
    def _apb_div(self):
        return self.m.bus.get("RCC").apb_div(self.name)


class WwdgG4(WwdgStm32):
    TIMERB, TIMERB_MASK = 11, 7

    def __init__(self, machine, name, base):
        super().__init__(machine, name, base, irqs={"WWDG": 0})         # the table gives it to another block


class IwdgStm32(n32.Iwdg):
    """Independent watchdog with a window (RM0440, 35.3.2; RM0360, 19.3.2)."""

    WINR = 0x10

    def reset(self):
        super().reset()
        self.regs[self.WINR] = 0xFFF
        self._busy[self.WINR] = 0

    def _kick(self):
        # the counter above the window: count is one more than it was loaded with
        if self.started and self.count - 1 - (self.m.now() - self.last_kick) // self._tick() > self.regs[self.WINR]:
            self.fired += 1
            if self.enabled:
                log.warning("IWDG fed too early (pc=0x%08x) -> reset", self.m.pc)
                self.m.request_reset("IWDG")
            return
        super()._kick()

    def _reload(self) -> None:
        super()._kick()

    def read32(self, off):
        v = super().read32(off)
        return v | (self.m.now() < self._busy[self.WINR]) << 2 if off == 0x0C else v

    def write32(self, off, v):
        if off == self.WINR:
            v &= 0xFFF
            if self.m.strict and not self._accepts(off, v):
                return
            self._busy[off] = self.m.now() + 5 * self.m.clock.hz // self.m.lsi_hz      # up to five cycles of the LSI
            self.regs[off] = v
            self._reload()                      # a new window loads the counter, whatever it was at
            return
        super().write32(off, v)


# --------------------------------------------------------------------------- SoC builders
G4_CLASSES = {
    "RCC": RccG4, "PWR": PwrG4, "FLASH": FlashG4, "RTC": RtcG4, "TAMP": TampG4, "CRC": CrcV2,
    "EXTI": n32.Exti, "IWDG": IwdgStm32, "WWDG": WwdgG4, "DMA1": DmaV1, "DMA2": DmaV1,
    "FDCAN1": Fdcan, "FDCAN2": Fdcan, "FDCAN3": Fdcan, "CORDIC": Cordic, "HRTIM_Common": HrtimCommon,
    "COMP": Comp, "DAC1": DacG4, "DAC2": DacG4, "DAC3": DacG4, "DAC4": DacG4,
}


class ExtiG4(n32.Exti):
    SELECTOR = "SYSCFG"
    LEVEL = False
    LINE_IRQ = {line: irq for line, irq in n32.Exti.LINE_IRQ.items() if line != 20}


class ExtiF0(ExtiG4):
    LINE_IRQ = {**{i: 5 for i in (0, 1)}, **{i: 6 for i in (2, 3)}, **{i: 7 for i in range(4, 16)}, 16: 1}


class SyscfgF0(Base):
    """CFGR1.MEM_MODE chooses what is at address 0.  The Cortex-M0 has its vectors there and no VTOR: a firmware
    that a bootloader starts copies them to the SRAM and maps that to 0."""

    handled = (0x00, *ExtiG4.EXTICR)

    def reset(self):
        super().reset()
        self.m.map_at_zero(False)

    def read32(self, off):
        return self.regs.get(off, 0)

    def write32(self, off, v):
        old = self.regs.get(off, 0)
        self.regs[off] = v
        if off == 0x00 and (old ^ v) & 3 and (v & 3 == 3 or old & 3 == 3):
            self.m.map_at_zero(v & 3 == 3)


class ExtiG474(ExtiG4):
    #: the comparators (RM0440, table 101 and the vector table)
    LINE_IRQ = {**ExtiG4.LINE_IRQ, 21: 64, 22: 64, 29: 64, 30: 65, 31: 65}
    SW_LINES = (*range(18), *range(19, 23), 29, 30, 31)         # 15.5.5


def build_g4(machine, uid: bytes, flash_kb: int = 512) -> None:
    db = _db("stm32g474.json")
    machine.periph_db = db
    machine.level_sources = getattr(machine, "level_sources", {})
    for name, info in db.items():
        base = info["base"]
        if base >= 0xE0000000:
            continue
        if name.startswith("GPIO"):
            p = GpioV2(machine, name, base, name[-1])
        elif name.startswith(("USART", "UART", "LPUART")):
            p = UsartV2(machine, name, base)
        elif name.startswith("I2C"):
            p = I2cV2(machine, name, base)
        elif name.startswith("TIM"):
            p = TimerG4(machine, name, base)
        elif name.startswith("SPI"):
            p = SpiV2(machine, name, base)
        elif name in ("ADC1", "ADC2", "ADC3", "ADC4", "ADC5"):
            p = AdcV2(machine, name, base)
        elif name == "EXTI":
            p = ExtiG474(machine, name, base)
        elif name.startswith("FDCAN") and name != "FDCAN":
            p = Fdcan(machine, name, base, ram_index=int(name[-1]) - 1)
        elif name == "HRTIM_Master" or name.startswith("HRTIM_TIM"):
            p = HrtimUnit(machine, name, base, "M" if name == "HRTIM_Master" else name[-1])
        else:
            cls = G4_CLASSES.get(name, Base)
            p = cls(machine, name, base)
        if name.startswith("ADC") or name in ("VREFBUF", "COMP", "OPAMP") or name.startswith("HRTIM_") \
                or name.startswith("DAC"):
            p.size = 0x100 if not name.startswith("HRTIM_") else 0x80
            if name in ("VREFBUF", "COMP", "OPAMP"):
                p.size = 0x30 if name == "VREFBUF" else 0x100
        if name == "SYSCFG":
            p.size = 0x30
        if name == "HRTIM_Common":
            p.size = 0x90
        if name == "FDCAN":  # message RAM
            p.size = 0xA00
        machine.bus.attach(p)
    machine.bus.get("SYSCFG").handled = ExtiG4.EXTICR
    machine.bus.get("FDCAN").handled = True     # message RAM, used by Fdcan
    machine.bus.get("FLASH").bank_size = flash_kb * 1024 // 2
    machine.hrtim = Hrtim(machine)
    adcs = [machine.bus.get(n) for n in ("ADC1", "ADC2", "ADC3", "ADC4", "ADC5")]

    for a in adcs:
        a.peers = [b for b in adcs if b is not a]

    def trigger_adcs(trg):
        for a in adcs:
            a.hrtim_trigger(trg)
    machine.hrtim.adc_listeners.append(trigger_adcs)
    machine.bus.map_window(0x40000000, 0x30000)
    machine.bus.map_window(0x48000000, 0x2000)
    machine.bus.map_window(0x50000000, 0x2000)
    machine.bus.map_window(0x50060000, 0x1000)
    machine.bus.map_window(0xA0000000, 0x2000)
    # the CCM SRAM follows the 96 KB of SRAM1 and SRAM2, too; the DMA reaches it only there (RM0440, 2.4)
    machine.map_sram_alias(0x10000000, 0x8000, offset=0x18000)
    machine.alias_dma = False
    machine.lsi_hz = 32_000
    machine.map_ram(0x1FFF0000, 0x10000)
    machine.write(FlashG4.OTP.start, b"\xff" * len(FlashG4.OTP))
    machine.write(0x1FFF75E0, flash_kb.to_bytes(2, "little"))
    machine.write(0x1FFF7590, uid[:12].ljust(12, b"\0"))
    n32._map_bitband(machine)


def build_f0(machine, uid: bytes, flash_kb: int = 128) -> None:
    """STM32F0-class Cortex-M0 (CT002/CT003)."""
    machine.level_sources = getattr(machine, "level_sources", {})
    machine.nvic.be_cortex_m0()
    irq = {
        "WWDG": 0, "RTC": 2, "FLASH": 3, "RCC": 4, "EXTI0_1": 5, "EXTI2_3": 6, "EXTI4_15": 7,
        "DMA1_CH1": 9, "DMA1_CH2_3": 10, "DMA1_CH4_5": 11, "ADC": 12, "TIM1_UP": 13, "TIM1_CC": 14,
        "TIM2": 15, "TIM3": 16, "TIM6": 17, "TIM7": 18, "TIM14": 19, "TIM15": 20, "TIM16": 21, "TIM17": 22,
        "I2C1": 23, "I2C2": 24, "SPI1": 25, "SPI2": 26, "USART1": 27, "USART2": 28, "USART3": 29,
    }
    blocks = [
        ("TIM2", 0x40000000, n32.Timer, ["TIM2"]), ("TIM3", 0x40000400, n32.Timer, ["TIM3"]),
        ("TIM6", 0x40001000, n32.Timer, ["TIM6"]), ("TIM7", 0x40001400, n32.Timer, ["TIM7"]),
        ("TIM14", 0x40002000, n32.Timer, ["TIM14"]), ("RTC", 0x40002800, RtcStm32, ["RTC"]),
        ("WWDG", 0x40002C00, WwdgStm32, ["WWDG"]), ("IWDG", 0x40003000, IwdgStm32, []),
        ("SPI2", 0x40003800, SpiV2, ["SPI2"]), ("USART2", 0x40004400, UsartV2, ["USART2"]),
        ("USART3", 0x40004800, UsartV2, ["USART3"]), ("USART4", 0x40004C00, UsartV2, []),
        ("I2C1", 0x40005400, I2cV2, ["I2C1"]), ("I2C2", 0x40005800, I2cV2, ["I2C2"]),
        ("PWR", 0x40007000, PwrF0, []), ("SYSCFG", 0x40010000, SyscfgF0, []),
        ("EXTI", 0x40010400, ExtiF0, []), ("ADC1", 0x40012400, None, ["ADC"]),
        ("TIM1", 0x40012C00, n32.Timer, ["TIM1_UP", "TIM1_CC"]), ("SPI1", 0x40013000, SpiV2, ["SPI1"]),
        ("USART1", 0x40013800, UsartV2, ["USART1"]), ("TIM15", 0x40014000, n32.Timer, ["TIM15"]),
        ("TIM16", 0x40014400, n32.Timer, ["TIM16"]), ("TIM17", 0x40014800, n32.Timer, ["TIM17"]),
        ("DMA1", 0x40020000, DmaV1, ["DMA1_CH1", "DMA1_CH2_3", "DMA1_CH4_5"]),
        ("RCC", 0x40021000, RccF0, ["RCC"]), ("FLASH", 0x40022000, FlashF0, ["FLASH"]),
        ("CRC", 0x40023000, CrcV2, []),
    ]
    machine.periph_db = {name: {"base": base, "regs": {}, "irqs": {n: irq[n] for n in irqs}}
                         for name, base, _, irqs in blocks}
    for name, base, cls, irqs in blocks:
        if name == "ADC1":
            p = AdcV2(machine, "ADC1", base, f0=True)
        else:
            p = cls(machine, name, base)
        if isinstance(p, n32.Dma):
            # F0 shares one vector between channels 2/3 and 4/5
            p._irq_for = lambda i: {1: "DMA1_CH1", 2: "DMA1_CH2_3", 3: "DMA1_CH2_3", 4: "DMA1_CH4_5",
                                    5: "DMA1_CH4_5"}.get(i, "DMA1_CH1")
        machine.bus.attach(p)
    for port in "ABCDF":
        machine.bus.attach(GpioF0(machine, "GPIO" + port, 0x48000000 + 0x400 * "ABCDEF".index(port), port))
    machine.bus.map_window(0x40000000, 0x24000)
    machine.bus.map_window(0x48000000, 0x1800)
    machine.map_ram(0x1FFF0000, 0x10000)
    machine.write(0x1FFFF7CC, flash_kb.to_bytes(2, "little"))
    machine.write(0x1FFFF7AC, uid[:12].ljust(12, b"\0"))
