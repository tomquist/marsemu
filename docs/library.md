# Python API

Everything the command line does is available from Python: whole devices in a
house, several devices on one grid, single MCUs with hooks, and your own board
models on the peripheral buses. Times are virtual seconds, so scripts run
faster than real time and give the same result every run.

## A whole device

```python
from marsemu import B2500, House, connect_house, configure_self_consumption

b = B2500("firmwares/HMJ-2/116/116_HMJ-2_202508051050536604e3965.bin", pv=[300, 300])
house = House({"A": 400})
connect_house(b, house)                 # built-in CT; meter="127.0.0.1:12345" forwards to AstraMeter,
                                        # meter=fn answers in-process (see interfaces.md#astrameter)
configure_self_consumption(b)           # what the app would send once the device is online
b.run(120)                              # virtual seconds, faster than real time
print(b.status(), house.grid())
house.loads["A"] = 800                  # a load step
b.run(30)
b.close()
```

`B2500(..., direct_pv=True)` models the [PV pass-through](devices.md#b2500) of HMA and HMJ; the firmware
decides when to use it. `status()` then has `direct_on` and `direct_w` (W, DC), PV1 first. `pv_w` and `ac_w`
include that power, `out_w` only counts the output converters.

`VenusE3`, `VenusD`, `VenusA`, `VenusCE` (control + BMS image), `VenusMini` (control image) and `Jupiter`
work the same way.

The Saturn M microinverter has no battery and no meter: `Hmi` takes the PV
strings and the grid, and `set_grid` takes the grid away or changes it.

```python
from marsemu import Hmi

h = Hmi("firmwares/HMI-1/Control/132/132_control_HMI-1_20251010160748845913037.bin", pv=[400, 350])
h.run(120)                              # observes the grid, closes its relay, feeds in (~20 s)
print(h.status())                       # ac_w, pv_v/pv_a/pv_w per string, relay, grid
h.set_grid(False)                       # the relay opens; h.set_grid(True, volts=240, hz=50)
h.run(10)
h.close()
```

## Several devices in one house

Give each device its phase and run them together, so
they share one emulated timeline (lockstep slices of a few milliseconds) and
see one grid. Two devices built from the same image need their own identity
(MCU UID, the module's Wi-Fi and BLE MACs, and IP), or the meter cannot tell
them apart. A Venus names itself in its CT polls by the BLE MAC, so two Venus
left on the default BLE MAC look like one battery to the meter:

```python
from marsemu import VenusD, VenusE3, House, connect_house, run_together
from marsemu.fc41d.module import Fc41dConfig

def ident(n):
    return {"uid": bytes([n] * 12),
            "fc41d": Fc41dConfig(wifi_mac=f"c8:47:8c:00:{n:02x}:01", ble_mac=f"c8:47:8c:00:{n:02x}:02",
                                 ip=f"192.168.1.{50 + n}")}

d = VenusD(D_CONTROL, D_BMS, pv=[750, 750], control_kwargs=ident(1))
e = VenusE3(E_CONTROL, E_BMS, control_kwargs=ident(2))
house = House({"A": -800, "B": 300})
connect_house(d, house, meter=answer, phase="A")   # one CT002 function answers both,
connect_house(e, house, meter=answer, phase="B")   # called with each battery's address
run_together([d, e], 300)
print(house.grid(), house.batteries)
```

With `meter=fn` the function gets each poll with the polling battery's
address, as a CT002 on the LAN would; `meter="local"` gives each device a CT
of its own that only counts that device.

## A single MCU

`Emulator` runs a single MCU:

```python
from marsemu import Emulator

emu = Emulator("HMN-1_app_0142.bin", state_dir="state/jupiter")
emu.on("mqtt_publish", lambda topic, payload: print(topic, payload))
emu.on("at", lambda line: None)                    # every AT command
emu.machine.add_code_hook(0x0800E8D8, lambda m: print("send_at", m.cstr(m.reg("r0"))))
emu.run(until=lambda: emu.fc41d.mqtt and any(s.connected for s in emu.fc41d.mqtt.values()))
emu.mqtt_inject("marstek_energy/HMN-1/App/<id>/ctrl", "cd=1")
emu.run(seconds=2)
print(emu.fc41d.dump_transcript(20))
```

`emu.machine.add_mem_hook(addr, fn, size=4, on="w")` calls `fn` for every access
to a variable or register (`on`: `"w"`, `"r"` or `"rw"`) with its `pc`, `addr`,
`size`, `old` and `new` value and time `t`, and returns a handle whose `remove()`
takes it away again:

```python
hook = emu.machine.add_mem_hook(0x20001234, lambda a: print(f"{a.t:.3f} {a.pc:08x}: {a.old} -> {a.new}"))
```

It sees what instructions do, not DMA: buffers the UARTs and the ADC fill (most of
the B2500's inputs) change without a call, as do exception frames and writes
from Python. DMA accesses to peripherals do not show in `--trace-mmio` either.

### CPU load

`emu.machine.cpu_load()` returns how busy the CPU was since the start or the last `reset_cpu_load()`:

```python
emu.run(seconds=5)
emu.machine.reset_cpu_load()
emu.run(seconds=10)
load = emu.machine.cpu_load()
print(f"{load['load']:.0%}", load["cycles_per_instruction"])
for name, irq in load["interrupts"].items():
    print(name, irq["count"], irq["load"], irq["longest_run_us"], irq["longest_wait_us"])
```

`load` is the share of time in which it was not asleep (WFI, WFE, or the idle loops marsemu knows); firmware whose main
loop never sleeps shows 1.0. For each interrupt there are the share of time in its handler alone, its longest run including
handlers that interrupted it, and the longest time from when it was pending and enabled to its entry. The times are those of
the [instruction times](internals.md#instruction-times), which are not checked on a device. Not for the C2000 devices.

Useful objects: `emu.machine` (CPU, memory, `clock`, `nvic`, `bus` with every
peripheral by name), `emu.fc41d` (module state, `transcript`, `certs`, `mqtt`
sessions), `emu.consoles` (text printed on each UART).

A UART loses received bytes the firmware is too slow for, with an overrun error, as the chip does;
`emu.machine.bus.get("USART2").rx_overruns` counts them. With `strict=False` it keeps them until
they are read, unless you set `strict_rx = True` on the same object.

## Registers by name

`emu.machine.bus.snapshot(["TIM8", "DAC"])` returns
`{"TIM8": {"base": …, "regs": {"CTRL1": …}, "raw": […]}, …}`, JSON-ready, and changes
nothing: unlike reading through the bus it clears no flags. Without names it
covers every peripheral, handy to compare two moments or two versions:

```python
before = emu.machine.bus.snapshot()
emu.run(5)
after = emu.machine.bus.snapshot()
print({(p, r): v for p, s in after.items() for r, v in s["regs"].items() if v != before[p]["regs"].get(r, 0)})
```

Counters, pin levels and clocks are computed for the moment. Registers listed
under `raw` show what is stored where the CPU could read something else. State
a model keeps outside its registers (UART queues, DMA progress, the watchdog's
time left) is not included, except for `PPB`, the core's own block, which also names
the enabled, pending and active exceptions. Take snapshots between `run()`
calls or in a hook, not from another thread. Cortex-M machines only, not the
C2000 devices.

## Crashes and resets

`emu.machine.events` keeps the last 200 resets, faults, lock-ups, halts and first
accesses to unmapped memory, oldest first; `emu.machine.event_hooks` are called
with each new one (Cortex-M machines only). An immediate repeat only raises the
`count` of the entry.

A whole device's `run()` ends early when one of its MCUs stops for good;
`status()["halted"]` (or `device.sim.halted`) then says which and why, and
running on raises `marsemu.plant.cosim.DeviceHalted`, unless a reset
(`emu.machine.request_reset("pin")`) or a new event gets the MCU going again. Set
`device.sim.raise_on_halt = True` to have the first `run()` raise as well.
A deliberate `machine.stop("why")` also ends the run; the next one resumes there.

## Extending: board models

Board models plug into the peripheral models without touching the core:

```python
from marsemu.periph.n32g45x import UartDevice, RegI2cDevice

class Bms(UartDevice):
    def on_tx(self, data):            # frame from the MCU
        self.uart.inject(reply_for(data))

emu.machine.bus.get("UART5").device = bms = Bms(); bms.attach(emu.machine.bus.get("UART5"))
emu.machine.bus.get("I2C1").devices[0x50] = RegI2cDevice(0x50, size=8192)   # EEPROM
emu.machine.bus.get("ADC1").values[3] = 2900                                   # a voltage
emu.machine.bus.get("GPIOB").set_input(14, 0)                                  # a button
```

In a whole B2500 the plant sets the ADC channels and the front end's
measurements itself, so values written like this are lost there: use
`b.plant.override("pv_v0", 2900)` ([names](interfaces.md#faults-b2500)).
The inverter boards of the Venus take trips of their hardware protection the same way:
`v.micro.override("bus_overvoltage")` (D, E 3.0), `v.stage.override(…)` (C/E), `v.power.override(…)`
(Mini) ([names](interfaces.md#faults-venus)).

`Emulator(..., fc41d_firmware="….rbl")` (or `control_kwargs={"fc41d_firmware": …}`
of a whole device) runs the Wi-Fi module's own firmware. `emu.fc41d` then is a
`marsemu.fc41d.firmware.Fc41dFirmware` with the same interface; `emu.fc41d.chip`
is the module's chip, and the event `module_log` has the lines of its log.
`emu.fc41d.forward(6053)` opens a port of the module on this computer and returns
the number it got there.

Profiles (`profiles.py`) collect such settings per device family, including
factory data (e.g. the device-type index the B2500 derives its MQTT topics
from). A B2500 v2 build accepts every type in its table (HMA, HMJ, HMK, ...), so
the image alone doesn't say which unit it ran on: builds for the HMJ board
(recognised by their ADC wiring) get HMJ-2, the others HMA-1, and
`--device-type` picks another. `--state-dir` keeps flash, the settings EEPROM or SPI flash and module state between runs.
With the same image file the device goes on with what is in its flash, so it keeps an
update it has received; `device.json` in the state directory remembers the file (a hash) and the chip's
id. Another image file is written over the program in the flash, as a programmer would do it, so a device can
be "upgraded" by running an older and then a newer image on the same state. To start over, use an empty directory.
On a B2500, `install_update(b, "NEW.bin", say=print)` takes the real way instead: the image goes in over
Bluetooth, and the device's own code installs it ([details](devices.md#firmware-updates-over-bluetooth)).
N32G45x boards have a 4 MB serial NOR flash on the QSPI controller
(`emu.qspi_flash`, content in `emu.qspi_flash.mem`), also readable at
`0x90000000` like the real memory-mapped mode.  Venus firmware keeps staged
OTA images, the MQTT server configuration and the OTA URL slots there.  It
starts erased; `--state-dir` keeps it as `qspiflash.bin`, and
`--spi-flash QSPI=FILE` backs it with a file of your own.
Erase and page program finish at once unless you set
`emu.qspi_flash.erase_ms` and `emu.qspi_flash.program_ms`: the BUSY bit then
stays set for that long (emulated time), and only the status registers answer.

`plant/cosim.py` (lockstep timeline, CAN delivery at exact arrival times),
`plant/canbus.py` and `plant/remote.py` (an MCU in its own process) are
generic, so other multi-MCU devices can be assembled the same way.
