"""High level entry point: firmware image -> running, observable device."""
from __future__ import annotations

import hashlib
import json
import logging
import os
import struct
from dataclasses import replace
from typing import Callable, Dict, List, Optional

from .core import pins
from .core.machine import Machine
from .fc41d.module import Fc41d, Fc41dConfig
from .fc41d.net import Network
from .periph import n32g45x
from .periph.n32g45x import UartDevice
from .analysis.idle import find_idle_loop, find_watchdog_waits
from .wiring import wire
from .profiles import PROFILES, Profile, detect, load_base, strip_header

log = logging.getLogger("emu")

UARTS = ("USART1", "USART2", "USART3", "UART4", "UART5", "UART6", "UART7", "USART4", "LPUART1")


class UartTap(UartDevice):
    """Default device on every UART: collects output and turns printable
    output into console lines, binary output into hex frames.  The first UART
    that sends an AT command gets the FC41D attached."""

    def __init__(self, emu: "Emulator", name: str):
        self.emu = emu
        self.name = name
        self.buf = bytearray()
        self.total = 0
        self.flush_ev = None
        self.frames: List[bytes] = []

    def on_tx(self, data: bytes) -> None:
        self.total += len(data)
        if self.emu.fc41d.uart is None and self.emu.autodetect_fc41d:
            probe = bytes(self.buf[-8:]) + data
            if b"AT+" in probe or probe.startswith(b"AT\r"):
                self.emu.bind_fc41d(self.name, pending=bytes(self.buf) + data)
                self.buf.clear()
                return
        self.buf.extend(data)
        while b"\n" in self.buf:
            i = self.buf.index(b"\n")
            line = bytes(self.buf[:i]).rstrip(b"\r")
            del self.buf[: i + 1]
            self._emit(line)
        m = self.emu.machine
        if self.flush_ev:
            self.flush_ev.cancel()
        # binary protocols have no newlines: flush after an idle gap
        self.flush_ev = m.clock.after_ms(5, self._flush, "uart-flush")
        if len(self.buf) > 512:
            self._flush()

    def _flush(self) -> None:
        self.flush_ev = None
        if self.buf:
            self._emit(bytes(self.buf))
            self.buf.clear()

    def _emit(self, chunk: bytes) -> None:
        self.frames.append(chunk)
        if len(self.frames) > 2000:
            del self.frames[:1000]
        printable = chunk and all(32 <= b < 127 or b in (9,) for b in chunk)
        text = chunk.decode("latin1") if printable else "hex:" + chunk.hex()
        self.emu.machine.console(self.name, text)


def write_whole(path: str, data: bytes) -> None:
    """Replace the file at once: an interrupted save leaves the last one, not half of a new one."""
    with open(path + ".tmp", "wb") as f:
        f.write(data)
        f.flush()
        os.fsync(f.fileno())
    os.replace(path + ".tmp", path)


def board_kwargs(control: Optional[dict], own: Optional[dict], profile: str = "aux") -> dict:
    """The options of a device's further board (``profile``): its own ones, and as strict as the control board."""
    shared = {k: v for k, v in (control or {}).items() if k in ("strict", "strict_seed")}
    return {"profile": profile, **shared, **(own or {})}


class Emulator:
    """A Marstek device: firmware + MCU + board + FC41D + network."""

    def __init__(self, firmware, *, profile: Optional[str] = None, network: Optional[Network] = None,
                 fc41d: Optional[Fc41dConfig] = None, state_dir: Optional[str] = None,
                 uid: Optional[bytes] = None, watchdog: bool = True, cpu_speed: float = 100,
                 fc41d_uart: Optional[str] = None, device_type: Optional[str] = None,
                 idle_skip: bool = True, external_module: Optional[str] = None,
                 fc41d_firmware=None, strict: Optional[bool] = None, strict_seed: int = 0,
                 latency_seed: Optional[int] = None, worn_flash: bool = False,
                 lsi_hz: Optional[int] = None):
        if lsi_hz is not None and lsi_hz <= 0:
            raise ValueError("lsi_hz must be positive")
        if not cpu_speed > 0:
            raise ValueError("cpu_speed must be positive")
        if latency_seed is not None:
            fc41d = replace(fc41d or Fc41dConfig(), latency_seed=latency_seed)
        #: the FC41D's own firmware (.rbl) to run in place of the module's model
        if isinstance(fc41d_firmware, (str, os.PathLike)):
            fc41d_firmware = open(fc41d_firmware, "rb").read()
        self._fc41d_firmware = fc41d_firmware
        if isinstance(firmware, (str, os.PathLike)):
            self.firmware_path = str(firmware)
            image = open(firmware, "rb").read()
        else:
            self.firmware_path = ""
            image = bytes(firmware)
        #: the application as flashed (an OTA header in front of it removed)
        image = strip_header(image)
        self.image = image
        self.profile: Profile = PROFILES[profile] if profile else detect(image, self.firmware_path)
        p = self.profile
        #: device type the board is "factory programmed" as (e.g. HMA-1)
        self.device_type = device_type
        #: refuse what the chip refuses (see core.strict, c28x.strict): the default where it is known
        from .core.strict import CLOCK_MAPS, NotSupported
        known = p.soc == "f2803x" or p.soc in CLOCK_MAPS
        if strict is None:
            strict = known
        if strict and not known:
            raise NotSupported(f"there is no strict mode for {p.name} ({p.soc})")
        if p.soc == "f2803x":
            self._init_c28x(network, fc41d, state_dir, uid, watchdog, fc41d_uart, external_module, idle_skip,
                            strict, strict_seed)
            return
        self.machine = m = Machine(hz=p.hz, flash_size=p.flash_kb * 1024,
                                   sram_size=(p.sram_kb if strict else max(p.sram_kb, 256)) * 1024,
                                   cpi=p.cpi)
        m.cpu_speed = cpu_speed
        self.state_dir = state_dir
        #: of the run before in this state_dir: the image file it started from, and the chip's id
        self._record = self._read_record()
        self.uid = uid or bytes.fromhex(self._record.get("uid", "")) or hashlib.sha1(image).digest()[:12]
        self._image_id, self._image_size = hashlib.sha256(image).hexdigest(), len(image)
        if p.soc == "stm32g4":
            from .periph import stm32
            stm32.build_g4(m, uid=self.uid, flash_kb=p.flash_kb)
        elif p.soc == "stm32f0":
            from .periph import stm32
            stm32.build_f0(m, uid=self.uid, flash_kb=p.flash_kb)
        else:
            n32g45x.build(m, uid=self.uid, flash_kb=p.flash_kb, sram_kb=p.sram_kb)
        m.bus.get("RCC").hse_hz = p.hse_hz
        if lsi_hz is not None:
            m.lsi_hz = lsi_hz
        m.bus.get("FLASH").worn = worn_flash
        if strict:
            from .core.strict import enable
            if p.soc == "n32g45x" and not p.name.startswith("venus3"):          # the only boards with external RAM
                m.uc.mem_unmap(n32g45x.EXT_RAM_BASE, n32g45x.EXT_RAM_SIZE)
                m.ext_ram = None
            enable(m, strict_seed)
        pins.attach(m)
        wire(m, p.name)
        #: devices with a save() method that keep state across runs (EEPROMs, ...)
        self.persist: List = []
        #: external flash behind the QSPI controller (N32G45x boards)
        self.qspi_flash = None
        if "QSPI" in m.bus.peripherals:
            path = None
            if state_dir:
                os.makedirs(state_dir, exist_ok=True)
                path = os.path.join(state_dir, "qspiflash.bin")
            self.qspi_flash = n32g45x.attach_qspi_flash(m, path=path)
            self.persist.append(self.qspi_flash)
        self.base = load_base(image, m.flash_base)
        m.boot_vtor = self.base if self.base != m.flash_base else 0
        self._load_flash()
        self.consoles: Dict[str, List[str]] = {n: [] for n in UARTS}
        m.consoles.append(self._console)
        self.console_listeners: List[Callable[[str, str], None]] = []

        # UART taps + FC41D
        self.taps = {}
        for n in UARTS:
            u = m.bus.peripherals.get(n)
            if u is None or not hasattr(u, "inject"):
                continue
            tap = UartTap(self, n)
            u.device = tap
            self.taps[n] = tap
        self.fc41d = self._make_module(network or Network(), fc41d or Fc41dConfig())
        self.fc41d.certs = self._module_certs
        #: a real module on a serial port instead of the model (see extmodule)
        self.external = None
        if external_module:
            from .extmodule import ExternalModule
            self.external = ExternalModule(self, external_module)
        uart = fc41d_uart or p.fc41d_uart
        self.autodetect_fc41d = uart is None and not p.name.startswith("aux")
        self._fc41d_uart = uart

        # board
        for (port, pin), lvl in p.gpio_inputs.items():
            m.bus.get("GPIO" + port).inputs[pin] = lvl
        for name in "ABCDEFG":
            if "GPIO" + name in m.bus.peripherals:
                m.bus.get("GPIO" + name).float_level = p.gpio_float
        for n in ("ADC1", "ADC2", "ADC3", "ADC4", "ADC5"):
            if n in m.bus.peripherals:
                m.bus.get(n).default = p.adc_default
        for (adc, ch), v in p.adc.items():
            m.bus.get(adc).values[ch] = v
        m.bus.get("IWDG").enabled = m.bus.get("WWDG").enabled = watchdog
        for fn in p.setup:
            fn(self)
        if not os.environ.get('EMU_NO_UNMASK'):
            m.install_unmask_exits(self.image, self.base)
        self._idle_skip = idle_skip
        #: head of the RTOS idle loop, skipped like WFI (see analysis.idle)
        self.idle_loop: Optional[int] = None
        #: delay loops that only reload the watchdog, skipped the same way
        self.watchdog_waits: List[int] = []
        self._find_loops()
        self._area = self._program_area()
        #: called after a reset that starts another program than :attr:`image` was
        #: (an update; :attr:`image` is the new one by then)
        self.program_hooks: List[Callable[[], None]] = []
        m.reset()
        m.reset_hooks.append(self._check_program)
        if uart:
            self.bind_fc41d(uart)
        if p.fc41d_power and self.external is None:
            port, pin = p.fc41d_power
            self.fc41d.power_from_gpio(m.bus.get("GPIO" + port), pin)
        log.info("profile %s: %s", p.name, p.description)

    def _init_c28x(self, network, fc41d, state_dir, uid, watchdog, fc41d_uart, external_module, idle_skip,
                   strict=False, strict_seed=0):
        """A TI C2000 device (F2803x): interpreted C28x core + CLA, the SoC
        peripherals, the FC41D on its SCI and an EEPROM on I2C."""
        from .c28x import f2803x
        from .c28x.machine import C28xMachine
        from .periph.n32g45x import I2cEeprom
        p = self.profile
        image = self.image
        self.machine = m = C28xMachine(hz=p.hz)
        f2803x.build(m)
        if not os.environ.get("MARSEMU_PURE_PYTHON"):
            from .c28x.cpu import accelerate
            if not accelerate(m.cpu):
                log.warning("the native C28x core is not built (no C compiler at install time?): "
                            "this device runs at a small fraction of real time")
            else:
                from .c28x.f2803x_native import accelerate_peripherals
                accelerate_peripherals(m)
        if strict:
            from .c28x.strict import enable
            enable(m, strict_seed)
        pins.attach(m)
        wire(m, p.name)
        self.uid = uid or hashlib.sha1(image).digest()[:12]
        self.state_dir = state_dir
        self.persist: List = []
        #: word address the application is linked for
        self.base = f2803x.FLASH_BASE
        m.entry = self.base
        self._load_flash()
        self.consoles: Dict[str, List[str]] = {}
        m.consoles.append(self._console)
        self.console_listeners: List[Callable[[str, str], None]] = []
        self.taps = {}
        for n in ("SCIA", "LINA"):
            tap = UartTap(self, n)
            m.get(n).device = tap
            self.taps[n] = tap
            self.consoles[n] = []
        self.fc41d = self._make_module(network or Network(), fc41d or Fc41dConfig())
        self.fc41d.certs = self._module_certs
        self.external = None
        if external_module:
            from .extmodule import ExternalModule
            self.external = ExternalModule(self, external_module)
        self.autodetect_fc41d = False
        uart = fc41d_uart or p.fc41d_uart
        self._fc41d_uart = uart
        # settings EEPROM (24C32 at 0x50)
        path = os.path.join(state_dir, "eeprom.bin") if state_dir else None
        self.eeprom = I2cEeprom(0x50, 4096, 2, 32, path, m.clock)
        m.get("I2CA").devices[0x50] = self.eeprom
        self.persist.append(self.eeprom)
        m.sysctrl.wd_enabled = watchdog
        for fn in p.setup:
            fn(self)
        if idle_skip:
            self.delay_loops = m.install_delay_loops(self.base, self.base + len(image) // 2)
        m.reset()
        if uart:
            self.bind_fc41d(uart)
        log.info("profile %s: %s", p.name, p.description)

    # ----------------------------------------------------------------- fc41d
    def _make_module(self, network: Network, config: Fc41dConfig) -> Fc41d:
        from .wifisetup import WifiSetup
        new = self._read_module_state(config)
        mod = self._new_module(network, config)
        #: gives a new device its network, as the owner does with the app
        self.wifi_setup = WifiSetup(mod, new)
        return mod

    def _new_module(self, network: Network, config: Fc41dConfig) -> Fc41d:
        if self._fc41d_firmware is None:
            return Fc41d(self.machine, network, config)
        from .fc41d.firmware import Fc41dFirmware, load_image
        image = load_image(self._fc41d_firmware)
        mod = Fc41dFirmware(self.machine, network, config, image, self.state_dir)
        self.persist.append(mod)
        return mod

    def bind_fc41d(self, uart: str, pending: bytes = b"") -> None:
        u = self.machine.bus.get(uart)
        u.line_baud = 115200 if self.external is None else self.external.baud
        if self.external is not None:
            u.device = self.external
            self.external.attach(u)
            log.info("%s connected to the module on %s", uart, self.external.port)
            if pending:
                i = pending.find(b"AT")
                self.external.on_tx(pending[i:] if i >= 0 else pending)
            return
        u.device = self.fc41d
        self.fc41d.attach(u)
        log.info("FC41D attached to %s (%d baud)", uart, u.baud())
        self.fc41d.power_on()
        if pending:
            i = pending.find(b"AT")
            self.fc41d.on_tx(pending[i:] if i >= 0 else pending)

    # ------------------------------------------------------------- consoles
    def _console(self, channel: str, line: str) -> None:
        self.consoles.setdefault(channel, []).append(line)
        if len(self.consoles[channel]) > 5000:
            del self.consoles[channel][:2500]
        for l in self.console_listeners:
            l(channel, line)

    # -------------------------------------------------------------- running
    def run(self, seconds: Optional[float] = None, until: Optional[Callable[[], bool]] = None) -> str:
        r = self.machine.run(seconds=seconds, until=until)
        self.save_state()
        return r

    @property
    def time(self) -> float:
        return self.machine.clock.seconds

    # --------------------------------------------------------- interaction
    def mqtt_inject(self, topic: str, payload) -> bool:
        if isinstance(payload, str):
            payload = payload.encode()
        return self.fc41d.mqtt_deliver(topic, payload)

    def ble_connect(self) -> None:
        self.fc41d.ble_connect()

    def ble_write(self, data: bytes) -> None:
        self.fc41d.ble_write(data)

    def on(self, event: str, fn: Callable) -> None:
        self.fc41d.on(event, fn)

    # ---------------------------------------------------------- persistence
    def _paths(self):
        if not self.state_dir:
            return None, None
        os.makedirs(self.state_dir, exist_ok=True)
        return os.path.join(self.state_dir, "flash.bin"), os.path.join(self.state_dir, "fc41d.json")

    def _record_path(self) -> Optional[str]:
        return os.path.join(self.state_dir, "device.json") if self.state_dir else None

    def _read_record(self) -> dict:
        path = self._record_path()
        if not path or not os.path.exists(path):
            return {}
        try:
            with open(path) as f:
                record = json.load(f)
            pending = record.pop("pending", None)
            if pending:
                # a save with another image file was interrupted: before or after the flash was written?
                with open(self._paths()[0], "rb") as f:
                    if hashlib.sha256(f.read()).hexdigest() == pending["flash"]:
                        record = {k: pending[k] for k in ("image", "uid")}
            bytes.fromhex(record.get("uid", ""))
            return record
        except (ValueError, AttributeError, TypeError, KeyError, FileNotFoundError):
            log.warning("%s is damaged: starting with the image file, not with the program in the saved flash", path)
            return {}

    def _find_loops(self) -> None:
        """Sleep through the idle and wait loops of the current program (instead of the last one's)."""
        m = self.machine
        for addr in [self.idle_loop, *self.watchdog_waits]:
            if addr:
                m.remove_idle_loop(addr)
        self.idle_loop = find_idle_loop(self.image, self.base) if self._idle_skip else None
        self.watchdog_waits = find_watchdog_waits(self.image, self.base) if self._idle_skip else []
        if self.idle_loop:
            m.set_idle_loop(self.idle_loop)
        for addr in self.watchdog_waits:
            m.set_idle_loop(addr, feeds_watchdog=True)

    def _program(self) -> bytes:
        """:attr:`image` as long as it is in the flash, else what is there instead."""
        flash = self.machine.flash_bytes()[self.base - self.machine.flash_base:]
        return self.image if flash.startswith(self.image) else flash.rstrip(b"\xff")

    def _program_area(self) -> bytes:
        """The flash that the image file covers: settings and logs are behind it, and another
        program differs in it, however long it is."""
        start = self.base - self.machine.flash_base
        return self.machine.flash_bytes()[start:start + self._image_size]

    def _check_program(self) -> None:
        """After a reset: the program may have replaced itself, or parts of itself."""
        area = self._program_area()
        if area == self._area:
            return
        self._area = area
        self.image = self._program()
        self._find_loops()
        for fn in self.program_hooks:
            fn()

    def _load_flash(self) -> None:
        m = self.machine
        if self.profile.soc == "f2803x":
            flash_path, _ = self._paths()
            if flash_path and os.path.exists(flash_path):
                m.load_flash(open(flash_path, "rb").read())
                log.info("restored flash state from %s", flash_path)
            m.load_flash(self.image, (self.base - m.flash_base) * 2)
            return
        flash_path, _ = self._paths()
        if flash_path and os.path.exists(flash_path):
            data = open(flash_path, "rb").read()[: m.flash_size]
            m.load_flash(data)
            log.info("restored flash state from %s", flash_path)
            if len(data) < m.flash_size:
                log.warning("%s is cut short: writing the image file again", flash_path)
            elif self._record.get("image") == self._image_id:
                # the device of the run before: it keeps an update that it got since then
                self.image = self._program()
                return
        m.load_flash(self.image, self.base - m.flash_base)
        if self.base != m.flash_base:
            log.info("application image linked at 0x%08x (no bootloader in file)", self.base)
            if self.profile.soc == "stm32g4" and m.r32(m.flash_base) == 0xFFFFFFFF:
                # Where the bootloader is, there is at least its vector table.  The Venus D's Micro 116 prints a string
                # from a null pointer at each start: that ends there after a few bytes, and not in erased flash.
                m.load_flash(struct.pack("<2I", m.sram_base + self.profile.sram_kb * 1024, m.r32(self.base + 4)))

    def _read_module_state(self, config: Fc41dConfig) -> bool:
        """Returns whether the device is new: nobody has set it up yet."""
        self._module_certs = {}
        flash_path, mod_path = self._paths()
        new = not (flash_path and os.path.exists(flash_path))
        if mod_path and os.path.exists(mod_path):
            st = json.load(open(mod_path))
            self._module_certs = {k: bytes.fromhex(v) for k, v in st.get("certs", {}).items()}
            wifi = st.get("ssid"), st.get("password", "")
            if st.get("module"):
                config.version = config.updated = st["module"]
                config.signs = st.get("module_signs")
            config.ble_name = st.get("ble_name", config.ble_name)
            # (older versions, whose files have no "new", saved the default network without being told to)
            if wifi[0] is not None and ("new" in st or wifi != (Fc41dConfig.ssid, Fc41dConfig.password)):
                config.stored = wifi
            new = new or st.get("new", False)
        return new

    def save_state(self) -> None:
        try:
            for dev in self.persist:          # devices with a file of their own
                dev.save()
        finally:                              # the flash and the module's state do not depend on theirs
            flash_path, mod_path = self._paths()
            if flash_path:
                flash = bytes(self.machine.flash_bytes())
                keeps = self.profile.soc != "f2803x"
                record = {"image": self._image_id, "uid": self.uid.hex()} if keeps else {}
                if keeps and self._record.get("image") != self._image_id:
                    # the record and the flash change one after the other: whichever flash is there, it fits
                    self._write_json(self._record_path(), {
                        **self._record, "pending": {**record, "flash": hashlib.sha256(flash).hexdigest()}})
                write_whole(flash_path, flash)
                wifi = self.fc41d.cfg.stored    # set by the MCU
                self._write_json(mod_path, {"certs": {k: v.hex() for k, v in self.fc41d.certs.items()},
                                            **({"ssid": wifi[0], "password": wifi[1]} if wifi else {}),
                                            **({"module": self.fc41d.cfg.updated, "module_signs": self.fc41d.cfg.signs} if self.fc41d.cfg.updated else {}),
                                            "ble_name": self.fc41d.cfg.ble_name,
                                            "new": self.wifi_setup.pending})
                if keeps and self._record != record:
                    self._write_json(self._record_path(), record)
                    self._record = record

    @staticmethod
    def _write_json(path: str, data: dict) -> None:
        write_whole(path, json.dumps(data, indent=1).encode())
