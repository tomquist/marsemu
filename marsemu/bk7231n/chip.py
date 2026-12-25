"""BK7231N: memory map, peripherals, flash layout."""
from __future__ import annotations

import logging
import struct
from typing import Callable, List

from . import soc, wifi
from .machine import Arm9Machine

log = logging.getLogger("fc41d.chip")

FLASH_SIZE = 0x200000
APP_BASE = 0x10000
RAM = [(0x3F0000, 0x10000), (0x400000, 0x40000), (0x910000, 0x10000)]
WINDOWS = [(0x800000, 0x100000), (0x900000, 0x10000), (0x1000000, 0x100000), (0x10000000, 0x1000000), (0xC0000000, 0x100000)]


class Bk7231n:
    def __init__(self):
        self.m = m = Arm9Machine(hz=soc.CPU_HZ, flash_size=FLASH_SIZE, ram=RAM, windows=WINDOWS)
        a = m.bus.attach
        self.icu = a(soc.Icu(m))
        self.sctrl = a(soc.SysCtrl(m))
        self.timers = a(soc.Timers(m, self.icu))
        self.uart1 = a(soc.Uart(m, "UART1", 0x802100, self.icu, soc.IRQ_UART1))
        self.uart2 = a(soc.Uart(m, "UART2", 0x802200, self.icu, soc.IRQ_UART2))
        self.wdt = a(soc.Watchdog(m))
        self.gpio = a(soc.Gpio(m))
        self.adc = a(soc.SarAdc(m, self.icu))
        self.trng = a(soc.Trng(m))
        self.gdma = a(soc.Gdma(m, self.icu))
        self.flash = a(soc.FlashController(m))
        self.wifi = wifi.WifiMac(m, self.icu)
        self._vectors()

    def _vectors(self) -> None:
        # the bootloader's vector table forwards every exception to the application's
        code = b"".join(struct.pack("<I", 0xEA000000 | ((APP_BASE - 8) >> 2)) for _ in range(8))
        self.m.code[0:len(code)] = code

    def load_app(self, image: bytes) -> None:
        self.m.code[APP_BASE:APP_BASE + len(image)] = image
        idle = find_idle_loop(image)
        if idle is None:
            log.warning("FreeRTOS's idle loop was not found: the module runs slower")
        else:
            self.m.set_idle_loop(idle)


def find_idle_loop(image: bytes, base: int = APP_BASE):
    """Head of FreeRTOS's idle loop: ``vTaskStartScheduler`` keeps the task's name
    and its entry point next to each other in its literal pool."""
    at = image.find(b"idle\0")
    while at >= 0:
        lit = struct.pack("<I", base + at)
        k = image.find(lit)
        while k >= 0:
            if not k & 3:
                entry = struct.unpack_from("<I", image, k + 4)[0] - base
                if 0 < entry < len(image) - 0x200 and not entry & 3 and image[entry + 2:entry + 4] == b"\x2d\xe9":
                    heads = []
                    for off in range(entry, entry + 0x180, 4):
                        w = struct.unpack_from("<I", image, off)[0]
                        if w >> 24 == 0xEA:
                            d = (w & 0xFFFFFF) - (1 << 24 if w & 0x800000 else 0)
                            t = off + 8 + 4 * d
                            if entry < t < off:
                                heads.append(t)
                    if heads:
                        return base + min(heads)
            k = image.find(lit, k + 1)
        at = image.find(b"idle\0", at + 1)
    return None
