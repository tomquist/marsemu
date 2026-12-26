"""BK7231N: memory map, peripherals, flash layout."""
from __future__ import annotations

import logging
import struct
from typing import Callable, List, Optional

from . import rbl, soc, wifi
from .ble import BleCore
from .machine import Arm9Machine

log = logging.getLogger("fc41d.chip")

FLASH_SIZE = 0x200000
APP_BASE = 0x10000
#: flash partitions (offsets in the raw flash)
DOWNLOAD_PARTITION = 0x132000, 0xAE000
RF_PARTITION = 0x1E0000
TXID = 0x11111100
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
        self.ble = BleCore(m, self.icu)
        self.sctrl.on_ble_wake = self.ble.wake
        self._vectors()
        #: application installed from the download partition, and the package it came in
        self.updated: Optional[bytes] = None
        self.package = b""
        self.m.reset_hooks.append(self._bootloader)

    def _vectors(self) -> None:
        # the bootloader's vector table forwards every exception to the application's
        code = b"".join(struct.pack("<I", 0xEA000000 | ((APP_BASE - 8) >> 2)) for _ in range(8))
        self.m.code[0:len(code)] = code

    def power_on(self) -> None:
        """Start with empty RAM, as after a power cut."""
        for base, size in RAM:
            self.m.uc.mem_write(base, bytes(size))
        self.sctrl.regs[self.sctrl.RETENTION] = 0
        self.m.last_reset = self.m.fault = None
        self.m.reset()

    def _bootloader(self) -> None:
        """Install the package an update left in the download partition, once."""
        at, size = DOWNLOAD_PARTITION
        head = bytes(self.m.flash[at:at + rbl.HEADER.size])
        if not rbl.is_rbl(head) or head == self.package:
            return
        try:
            pack = rbl.unpack(bytes(self.m.flash[at:at + size]))
        except rbl.RblError as e:
            log.warning("the module's update is not installed: %s", e)
            return
        self.package = head
        log.info("the module's bootloader installs %s", pack.version)
        self.updated = pack.image
        self.load_app(pack.image)

    def load_app(self, image: bytes) -> None:
        self.m.code[APP_BASE:APP_BASE + len(image)] = image
        idle = find_idle_loop(image)
        if idle is None:
            log.warning("FreeRTOS's idle loop was not found: the module runs slower")
        self.m.set_idle_loop(idle)


def factory_data(wifi_mac: str, ble_mac: str) -> bytes:
    """The RF partition of a module as it leaves the factory: the two addresses.
    Without them every module has the same ones, those of the SDK's default."""
    def tag(kind: int, value: bytes) -> bytes:
        return struct.pack("<II", kind, len(value)) + value

    def mac(text: str) -> bytes:
        return bytes.fromhex(text.replace(":", "").replace("-", ""))
    return tag(0x564C54, tag(TXID, tag(TXID + 1, struct.pack("<I", 12345678)) + tag(TXID + 2, mac(wifi_mac))
                             + tag(TXID + 8, mac(ble_mac))))


def find_idle_loop(image: bytes, base: int = APP_BASE):
    """Head of FreeRTOS's idle loop: ``vTaskStartScheduler`` keeps the task's name
    and its entry point next to each other in its literal pool."""
    for name in (b"idle\0", b"IDLE\0"):         # Quectel's build, FreeRTOS's default
        at = image.find(name)
        while at >= 0:
            lit = struct.pack("<I", base + at)
            k = image.find(lit)
            while k >= 0:
                if not k & 3:
                    entry = struct.unpack_from("<I", image, k + 4)[0] - base
                    if 0 < entry < len(image) - 0x200 and not entry & 3 and image[entry + 2:entry + 4] == b"\x2d\xe9":
                        head = _loop_head(image, entry)
                        if head is not None:
                            return base + head
                k = image.find(lit, k + 1)
            at = image.find(name, at + 1)
    return None


def _loop_head(image: bytes, entry: int) -> Optional[int]:
    """Where the endless loop in the function at ``entry`` starts: the branch that
    closes it is the last one that goes back."""
    head = None
    for off in range(entry, entry + 0x180, 4):
        w = struct.unpack_from("<I", image, off)[0]
        if off > entry and w >> 16 == 0xE92D:       # the next function
            break
        if w >> 24 == 0xEA:
            d = (w & 0xFFFFFF) - (1 << 24 if w & 0x800000 else 0)
            t = off + 8 + 4 * d
            if entry < t < off:
                head = t
    return head
