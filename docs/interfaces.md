# Interfaces

How to reach the emulated device from other software. The whole-device
commands (`venus3`, `venusd`, `venusa`, `venusce`, `venusmini`, `jupiter`, `b2500`) and `run` take
most of these options; `marsemu COMMAND --help` lists them.

## MQTT broker (hm2mqtt, hame-relay, mosquitto)

```bash
mosquitto -p 1883 &
marsemu run FIRMWARE.bin --mqtt broker --broker 127.0.0.1:1883 --realtime
mosquitto_sub -t '#' -v                                                  # watch the device
mosquitto_pub -t 'marstek_energy/HMA-1/App/<id>/ctrl' -m 'cd=1'          # poll it
```

MQTT sessions go to the broker with their original topics and client IDs, so
tools that talk to the cloud topics work unchanged. Once the firmware has
subscribed, marsemu says who it is and what hm2mqtt needs to reach it:

```text
[  37.5] MQTT: VNSE3-0, topic id 3b70…a0fc, BLE MAC c8478c000042; for hm2mqtt: DEVICE_0=VNSE3-0:3b70…a0fc
```

The topic id derives from the BLE MAC, and every emulated device has the same
one unless told otherwise. To put several devices on one broker (and one
hm2mqtt, one Home Assistant), give each its own `--ble-mac`, e.g.
`c8:47:8c:00:00:42`, `…:43`; otherwise their topics, and the unique ids of the
entities hm2mqtt makes for them, collide.

Local APIs the firmware serves (the Venus Open API on UDP 30000, say) need
`--sockets real`: the device's UDP services then listen on this host, at
`--listen-offset` above their own port (`--listen-offset 10000`: 40000), and
their replies go back to whoever asked.

`kill` (SIGTERM) stops every command the way Ctrl-C does: the state in
`--state-dir` is saved, and a BMS running in its own process stops with it. `run --mqtt cloud`
connects to the vendor's broker the firmware asked for, with the certificates
it uploaded, under the identity you give with `--uid`, `--wifi-mac` and
`--ble-mac`. It only starts with all three and `--confirm-own-device`, which
confirms they are those of a device you own, registered to your own account;
posing as anyone else's device is unauthorised access.

## BLE

A TCP client on `--ble-port` acts as the phone: what it sends are GATT writes,
notifications come back as raw bytes. A whole B2500 (300 W on each PV input,
200 W house load), asked for its runtime info:

```bash
marsemu b2500 HMA-1/V232/*.bin --pv 300,300 --load 200 --realtime --ble-port 7001 &
sleep 150; printf '\x73\x06\x23\x03\x01\x54' | nc -q1 127.0.0.1 7001 | xxd
```

```text
00000000: 7310 2303 0101 2b01 2b01 f401 e800 0103  s.#...+.+.......
00000010: 0101 64d0 0000 6004 6800 6800 0000 0011  ..d...`.h.h.....
00000020: 1619 0019 0000 0002 0d00 0000 0000 0000  ................
00000030: 1500 0000 0700 0000 6c00 0001 00         ........l....
```

In the layout [esphome-b2500](https://github.com/tomquist/esphome-b2500) decodes
(`RuntimeInfoPacket`, after the 4-byte header `73 10 23 03`): both PV inputs
active at `2b01` = 299 W each, SOC `f401` = 50.0 %, firmware version `e8` = 232,
DoD `64` = 100 %, `6004` = 1120 Wh remaining, both outputs on at `6800` = 104 W,
which is what the plant shows at that moment (`/status`: PV 299.9 W per input,
outputs 104.2 W each, grid 1 W). `run` takes `--ble-port` too, but without a
power-stage model the ADCs read mid-scale and the numbers mean nothing.

### Over WebSocket

`--ble-ws [HOST:]PORT` (on `run` and every whole-device command) serves the
same link over WebSocket: each binary message the client sends is one write
to FF01, and each notification on FF02 comes back as one binary message. A
TCP stream cannot keep notifications apart when a reply's length byte is
wrong, as some B2500 replies' are; WebSocket messages can. Text messages
carry JSON about the device, when the client connects, whenever it
changes, and when the link drops because the module restarts (`advertising` is then false):

```json
{"type": "device", "name": "MST_VNSE3_0002", "advertising": true, "mac": "c8:47:8c:00:00:02", "services": ["ff00"]}
```

One client is connected at a time, as on the device: a new one replaces the
previous one. This is what hmjs' emulator transport speaks, so its demo
works with the emulated device as with a real one, with no Bluetooth
adapter:

```bash
marsemu venus3 VNSE3-0/Control/151/*.bin VNSE3-0/BMS/115/*.bin --realtime --ble-ws 7101
# then open https://tomquist.github.io/hmjs/?emulator=ws://127.0.0.1:7101/
```

The hosted demo is an HTTPS page, and browsers let it open `ws://` only to
the computer they run on (`localhost`, `127.0.0.1`): run the browser there.
For an emulator on another machine, put it behind a TLS reverse proxy and
use `wss://`, or serve the demo over plain HTTP (`npm start` in hmjs).
`--ble-ws` listens on `127.0.0.1` unless given a host (`--ble-ws
0.0.0.0:7101`).

The dashboard serves the running device's Bluetooth the same way at
`api/ble`, and its **Open in hmjs** button opens the demo connected to it.
The button is greyed out where the browser would block the connection: on
a dashboard opened from another machine over plain HTTP. Through Home
Assistant's ingress the connection goes through Home Assistant, which must
accept it from the demo's page; that has not been tested. Writes in the first second (emulated) after a
central connects are held until then, as a phone takes about that long
(service discovery, notifications) before it writes; the firmware drops a
write that arrives too soon after the connection event. While it brings up
Wi‑Fi and MQTT after booting it also drops some writes, as the device does;
hmjs sends every command twice for that reason.

### As a Bluetooth device

`--ble-peripheral TRANSPORT` makes the emulated device a real Bluetooth LE
peripheral, which the Marstek app, a browser's device picker or any other
BLE tool finds and connects to as to the device. It needs Bumble, Google's
Bluetooth stack in Python: `pip install 'marsemu[ble]'`. It serves what the
firmware sets up: its name, service `FF00` with `FF01`, `FF02` and `FF06`,
advertising once the firmware starts it, an MTU of up to 247. The transport
decides who sees it:

| `TRANSPORT` | Who sees the device |
|---|---|
| `vhci` | This Linux host: a virtual adapter appears (`hciN`, `sudo modprobe hci_vhci` and write access to `/dev/vhci`), and BlueZ, so Chrome and `bluetoothctl`, sees the device through it. No radio |
| `corebluetooth` | Everything in radio range, through the Mac's own Bluetooth (below) |
| `usb:0` | Everything in radio range, through a USB Bluetooth dongle that the host's own stack does not use (on Linux, `sudo hciconfig hciN down` first) |
| `android-netsim` | The Android emulator: its Chrome and apps, the Marstek app among them |

Any other [Bumble transport](https://google.github.io/bumble/transports/)
works too (`serial:…` for an HCI UART controller, `tcp-client:…`).

```bash
sudo modprobe hci_vhci
marsemu venus3 VNSE3-0/Control/151/*.bin VNSE3-0/BMS/115/*.bin --realtime --ble-peripheral vhci
bluetoothctl scan le      # [NEW] Device C8:47:8C:00:00:02 MST_VNSE3_0002
```

On Windows, Bumble reaches a USB dongle through libusb, which needs the
WinUSB driver on it: install that for the dongle with
[Zadig](https://zadig.akeo.ie/) (the dongle is then no longer Windows' own
Bluetooth). `vhci` exists only on Linux, and
`corebluetooth` only on a Mac.

Chrome uses the system's default adapter, so with a real adapter present,
power it off (`bluetoothctl power off` after `select` on it) or use a
machine without one. The device advertises with its own MAC as a static
random address.

The Marstek app talks to the emulated device as to the real one, its
Wi‑Fi setup included. Adding the device to an account is the cloud's part:
the app waits for the device to log in to Marstek's broker with an identity
the cloud knows. The emulated device has one only with `--mqtt cloud` and
your own device's identity ([MQTT broker](#mqtt-broker-hm2mqtt-hame-relay-mosquitto)),
with the real device switched off; any other identity is someone else's
device.

The dashboard (`marsemu ui`) serves Bluetooth only over WebSocket
(`api/ble`); to make a device a Bluetooth peripheral, run it from the
command line.

#### On a Mac

`--ble-peripheral corebluetooth` uses the Mac's built-in Bluetooth through
macOS' CoreBluetooth (pyobjc, which `marsemu[ble]` installs on a Mac). A
phone nearby, with the Marstek app or Chrome, finds the emulated device by
its name. Run marsemu natively (Docker on a Mac has no Bluetooth), and allow
the terminal to use Bluetooth when macOS asks (System Settings → Privacy &
Security → Bluetooth). macOS keeps some things to itself:

- The advertisement holds the device's name only; macOS chooses the address
  (not the device's MAC) and the interval. After connecting, a central
  reading the GAP device name gets the Mac's name.
- A central counts as connected from its first subscription or write, and
  as gone when it has no subscription left (CoreBluetooth reports no
  connections to a peripheral). The firmware cannot drop a central
  (`AT+QBLEDISCONN` is logged).
- A notification longer than the central's MTU allows is cut by macOS; the
  Venus' longest reply needs an MTU of 147, which phones and Chrome ask for.
- The Mac cannot connect to itself; Chrome on the same Mac does not see it.
  A USB dongle (`usb:0`) works for that: the Mac's own Bluetooth then sees
  the dongle's device.

### In Docker

The image includes no Bluetooth stack, so `--ble-peripheral` needs a
native install; the TCP and WebSocket links work. Bind them to all
interfaces and publish the port:

```bash
docker run --rm -p 7101:7101 -v "$PWD/firmware:/firmware" ghcr.io/tomquist/marsemu:main \
    venus3 CONTROL.bin BMS.bin --realtime --ble-ws 0.0.0.0:7101
# then open https://tomquist.github.io/hmjs/?emulator=ws://localhost:7101/
```

The dashboard's `api/ble` is on its own port (`-p 8080:8080`), so its
button works from a browser on the same computer.

## Interactive and GDB

`-i` reads commands from stdin while the device runs:

```text
mqtt + cd=1                 deliver to the firmware's first subscription
ble 730623030154            BLE write
wifi-down / wifi-up         lose / regain the access point
gpio B14 0                  drive an input (a button)
adc ADC1 3 1800             change a sensor reading
meter 500,-200,1000         CT002/CT003: grid power the meter measures (+ import)
meter-plug off              CT003: unplug the utility meter's P1 cable (on: plug it back)
at                          last AT transcript lines
regs TIM8 GPIOB             registers of peripherals, by name (PPB: the core's)
status
```

A CT002/CT003 starts at 0 W on every phase; `--meter-power 500,-200,1000` sets
what it measures from the start. To drive `-i` from a script, feed stdin from a
FIFO: `mkfifo ctl; tail -f ctl | marsemu run … -i`, then `echo "meter 300" > ctl`.

```bash
marsemu run FIRMWARE.bin --gdb 3333 --no-watchdog
gdb-multiarch -ex 'set architecture armv7e-m' -ex 'target remote :3333'
```

The CPU halts at reset. Breakpoints, watchpoints, stepping, register and memory
access and Ctrl‑C work; `monitor time`, `monitor at`, `monitor reset` and
`monitor regs TIM8` are available. Reading peripheral memory goes through the
models, so it can clear flags as on the chip; `monitor regs` changes nothing. Ghidra and IDA can
attach as GDB clients too.

The whole-device commands except `hmi` take `--gdb` as well, along with
`--trace-mmio`, `--trace-irq`, `--coverage`, `--watch`, `--inject`, `--no-watchdog`, `--lsi-hz`,
`--cpu-speed`, `--uid`,
`--device-type` and `--report-unmodelled`:

```bash
marsemu b2500 FIRMWARE.bin --pv 300,300 --gdb 3333 --no-watchdog
```

*continue* then runs the whole device: battery, PV, meter and the other boards
advance with the CPU up to the breakpoint, to within one slice (20 ms on a
B2500, 1 ms on a Venus). They all apply to the control MCU only, also with
`--serial`; BMS, inverter and MPPT boards cannot be debugged this way. `-i`,
`--gpio` and `--adc` exist only on `run`: in a whole device the plant drives the
pins and the ADC.

## Event log

`--json-log FILE` appends one JSON object per line: `{"t": …, "kind": …, "text": …}`
for each device event (`MQTT>` published, `MQTT<` injected, `MQTT-SUB`, `BLE>`,
`HTTP`, `SOCK>`, `WATCH`, text on the UARTs, `AT` with `--at`). The whole-device commands
also write their status lines there, the keys of `/status` with
`"kind": "status"`.

## HTTP house

The whole-device commands serve the house on `--http-port` (8090):

* `GET /power` → `{"phase_a": …, "phase_b": …, "phase_c": …, "total": …}`:
  grid power = house load − what the battery actually delivers
* `POST /load` with `{"A": 1500}` changes the load (negative = solar export)
* `POST /pv` with `{"pv": [W, …]}` changes the available PV power
* `GET /status` → the device's state (AC/DC power, SOC, pack, BMS limits,
  MOSFETs, CT polls), and the MCUs' health: `halted` (`null`, or which MCU
  stopped for good, why and when), and the control MCU's `resets`,
  `last_reset` and `last_fault`. A reset loop driven by the watchdog shows as a
  rising `resets`. Resets of the other MCUs (BMS, inverter) are not counted here
* `GET /events` → the control MCU's last 200 resets, faults, lock-ups and first
  accesses to unmapped memory, with time, `pc`, `lr`, `sp` and, for a fault,
  `cfsr` and `r0`-`r3`
* `POST /fault` with `{"cell1": 2000, "afe": "nack"}` (B2500) or
  `{"bus_overvoltage": "trip"}` (Venus, [names](#faults)) makes sensors and
  parts fail, `null` ends a fault, from the next slice (0.02 s or less) on; the answer
  lists the faults that are then in force, `GET /status` those that are now

When an MCU halts (a crash with no watchdog running), the command ends with a
message and exit code 1.

`--json-log FILE` writes the same state as one JSON line every `--status-every`
virtual seconds, which is the way to keep a time series (the dashboard's charts
hold the last 5 minutes and have no export).

A B2500 lists both sides of everything as pairs: `pv_w`, `pv_v`, `pv_a`,
`pv_on`, `out_w`, `out_v`, `out_a`, `out_on`, `heatsink_c`. `pv_on` and `out_on` are the
firmware's switches, so an output that is off can be told from one that delivers
nothing. `cells_mv` are the cells of the pack model; `afe` (`bstatus` = BSTATUS1–3,
`balance` = bit mask of the cells being discharged, `bad_crc` = writes with a wrong
checksum) and `adc` (counts by signal) are what the firmware can read, and
`adc_layout` says on which channel; `board` is the board that decides this ([boards](devices.md)).

### Faults

On a B2500 sensors and parts can fail ([names](#faults-b2500)); on a Venus the hardware
protection of the inverter board can trip ([names](#faults-venus)). The names work in `POST /fault`, as `--fault T:NAME=VALUE` (from T virtual
seconds on; `NAME=clear` ends it), as `plant.override(name, value)` from Python
and as `{"op": "fault", "name": …, "value": …}` in the dashboard's API. Those of another device or a wrong value are refused.

### Faults (B2500)

| Name | Value |
|---|---|
| `cell1` … `cell14` | cell voltage at the front end, mV |
| `ntc1` … `ntc3` | battery temperature, °C, or `open`, `short` |
| `current` | battery current at the front end, A (+ = charge) |
| `afe` | `nack`: the front end does not answer; `bad_crc`: its answers have a wrong checksum |
| `pv_v0`, `pv_i0`, `pv_v1`, `pv_i1`, `out_v0`, `out_i0`, `out_v1`, `out_i1` | ADC counts, 0–4095 (no `out_v…` on v1) |
| `heatsink0`, `heatsink1` | ADC counts; a broken NTC reads 4095, a shorted one 0 |
| `ext1`, `ext2` | `off`: the extension pack is unplugged |
| `inverter1`, `inverter2` | `off`: nothing connected to the output |

```bash
marsemu b2500 FIRMWARE.bin --pv 300,300 --fault 60:cell3=2000 --fault 90:cell3=clear
```

A sensor fault changes what the firmware and the front end's own protections
read, not the battery: `status()` keeps showing the real pack, and `faults` what
is in force. For a cell that really is weak or empty change the model instead
(`plant.pack.cells[2].soc`, `.r_ohm`, `plant.pack.temp_c`, `plant.heatsink_c`).

### Faults (Venus)

The values are `trip` (once), `hold` (the condition lasts) and `clear` (it ends):

| Device | Names |
|---|---|
| Venus D, E 3.0 with `--micro` | `grid_overcurrent`, `grid_overcurrent2`, `bus_overvoltage`, `battery_overcurrent` |
| Venus C/E | `grid_overcurrent`, `battery_overcurrent`, `bus_overvoltage`, `pe10` (a pin whose meaning is not known) |
| Venus E Mini with `--micro` and `--dcdc` | `inverter_overcurrent`, `inverter_bus_overvoltage`, `dcdc_bus_overvoltage`, `dcdc_pa1` (not known either) |

```bash
marsemu venusce CONTROL.bin BMS.bin --fault 90:bus_overvoltage=trip
```

On the Venus D, E 3.0 and C/E a trip switches the power stage off in hardware and stays
latched until the firmware resets it, which it does 60 s later (in standby about 1 s), also after `clear`. `status()["protection"]` lists what is
latched (`tripped`) and counts trips and resets. The board's thresholds are not known, so
there a trip only comes from here. The Mini has no latch: comparators in its MCUs count
crossings of thresholds that the firmware sets, also those of the modelled bus voltage and bridge
current; `trip` gives 20 ms of them, one per switching period, `status()["protection"]` the
number so far. The protections that run in software are not part of this. The models
of the inverter boards (without their firmware) have no such protection. Details:
[Venus D and E 3.0](venusd-micro.md#hardware-protection), [Venus E Mini](venusmini-boards.md#hardware-protection).

## Modbus (Home Assistant and other clients)

The Venus E 3.0, D and A control firmwares contain a complete Modbus RTU slave
on their RS485 port (slave address 1). `--modbus-port` serves it as
**Modbus TCP**, `--modbus-rtu-port` as **RTU over TCP**, both against the real
firmware's register map, writes included:

```bash
marsemu venus3 VNSE3-0/Control/151/*.bin VNSE3-0/BMS/115/*.bin --modbus-port 5020 --realtime
```

```yaml
# Home Assistant configuration.yaml (or point a Venus Modbus integration at the same host/port)
modbus:
  - name: venus_emulated
    type: tcp                 # rtuovertcp with --modbus-rtu-port
    host: 127.0.0.1
    port: 5020
    sensors:
      - name: Venus SOC
        slave: 1
        address: 32104
        input_type: holding
        unit_of_measurement: "%"
      - name: Venus battery power
        slave: 1
        address: 30001
        input_type: holding
        data_type: int16
        unit_of_measurement: W
```

Requests reach the firmware on the emulator's clock at line speed; an address
nobody answers within 1 s of emulated time gets exception 0x0B, as from a real
RS485 gateway. From Python: `ModbusGateway(device.control, port=5020)`. Not
covered: the Venus C/E.

### Venus D over Ethernet (CH395)

With `ch395=True` the Venus D gets a model of its Ethernet chip on SPI2, and the
control firmware serves Modbus TCP itself, on a host port:

```python
v = VenusD(control, bms, ch395=True)
v.run(40)                       # link up, address obtained, socket listening
print(v.ch395.host_port)        # connect a Modbus TCP client here (127.0.0.1)
```

`ch395_port=5021` picks the port; `v.close()` releases it. On the command line:

```bash
marsemu venusd CONTROL.bin BMS.bin --ethernet-port 5021 --realtime
```

The emulator has to keep running while a client waits for its answer. Only one
TCP connection is served at a time (socket 0, as the firmware opens it). The DHCP
lease is fixed; the other sockets accept commands but have no network side.

## Serial ports (B2500 extension bus)

Any UART can be served on a TCP port, raw bytes both ways, like ser2net. On the
B2500, UART5 is the extension-pack bus (`0x73` frames: polls for packs 1/2 and
a status broadcast of the main battery); `marsemu.b2500bus` decodes it, and a
running device shows the decoded status under `bus` in `/status`:

```bash
marsemu b2500 FIRMWARE.bin --serve-uart UART5:7005 &
marsemu decode-bus 127.0.0.1:7005          # also works against a real B2500 behind ser2net
```

```json
{"type": "status", "direction": "charging", "cells_mv": [3307, …], "pack_mv": 46298, "current_ma": 7347,
 "power_w": 336, "temps_c": [25, 25, 25, 25, 25], "state_bits": 131, "soc": 50, "kn_wh": 1792, "device_id": "…"}
```

## The Wi-Fi module's own firmware

By default marsemu answers the firmware's AT commands itself. With
`--fc41d-firmware FILE` it runs the FC41D's own firmware instead: an emulated
BK7231N executes the unmodified image from an `.rbl` package (the archives
keep them under `<device type>/FC41D/<version>/`), next to the MCU and on the
same clock.

```bash
marsemu info 202512040647_fc41d_VNSE3-0_….rbl
marsemu run CONTROL.bin --fc41d-firmware 202512040647_fc41d_VNSE3-0_….rbl --at
marsemu venus3 CONTROL.bin BMS.bin --fc41d-firmware 202512040647_fc41d_VNSE3-0_….rbl
```

It is an option of `run` and of every whole-device command, and the dashboard
offers the packages it finds in the firmware folder. `--mqtt`, `--http`,
`--sockets`, `--meter`, the BLE options and `--state-dir` work as they do with
the model: the module joins an emulated access point, its TLS, MQTT and HTTP
connections end inside marsemu, and what they carry takes the same way from
there. What to know:

* The module's answers, timing and quirks are the firmware's. `--at` prints both
  sides; `-vv` adds the module's log (its second UART).
* On `AT+QWLANOTA` the module (unlike the model, which only takes over the version) downloads the package, restarts and runs the new
  firmware, if the URL is answered (`--http-rule 'module.rbl=@NEW.rbl'` with `run`). With `--state-dir` it stays
  updated until you give another package. A firmware that checks signatures
  (202506141125 and later) takes only a signed package, such as the HMI-5's
  202512040649, and answers `ERROR` to others.
* The module is on the network about three seconds after it starts, and firmware
  that misses the message goes online at its own next try. The Jupiter's (143)
  takes about 95 virtual seconds for that.
* The first start of a module takes a few seconds longer: marsemu stores the
  Wi-Fi network with the module's own commands, as the app would have.
* The module adds about 0.4 s of computing per virtual second while it joins
  Wi-Fi (its firmware derives the WPA2 key in software) or opens a TLS connection,
  and less than 0.1 s otherwise, to what the MCU takes. That is with marsemu's C helper, which is
  built at install time if there is a C compiler; without it, about twice as much.
* A package for another chip is refused, such as the SMR-0's: that meter runs on
  a BK7258 and has no separate MCU.

### Replacement firmware for the module (ESPHome)

A LibreTiny build that speaks the same AT commands, such as
[marsmod](https://github.com/tomquist/marsmod), runs the same way: pass the
`image_bk7231n_app.ota.rbl` of the build (not the UF2). The network is part of
such a build, so give marsemu the same name and password:

```bash
marsemu b2500 FIRMWARE.bin --fc41d-firmware image_bk7231n_app.ota.rbl \
    --ssid MyNetwork --wifi-password MyPassword --module-port 6053 --module-port 8892
esphome logs my-module.yaml --device 127.0.0.1       # the module's own API
```

* `--module-port [[HOST:]PORT:]MODULE_PORT` makes a TCP port of the module
  reachable on this computer: 6053 is ESPHome's native API (Home Assistant,
  `esphome logs`), 8892 its updates (`esphome upload`). Without HOST only this
  computer can connect. Use `--realtime` with them.
* These builds check the cloud's certificate against the CA certificate that the
  MCU uploads. marsemu's servers can't have one from there, so the module gets
  marsemu's own CA instead while the MCU sends its. The MCU doesn't notice.
* To try the change from Quectel's firmware, start with that and let the MCU
  send `AT+QWLANOTA` for a URL that `--http-rule` answers with the build.
* The build's fallback access point starts, but nothing can join it: an image
  without a network built in stays offline.
* `tools/compare_modules.py` runs the same MCU firmware with Quectel's and with
  the replacement and prints a table: how long until it is online, how many
  requests it answers, and how long it takes to recover from broker, DNS, HTTP
  and Wi-Fi failures, packet loss and restarts. Run it for every new build:

  ```bash
  python tools/compare_modules.py B2500.bin --module QUECTEL.rbl --module image_bk7231n_app.ota.rbl \
      --ssid MyNetwork --wifi-password MyPassword
  ```

  Not everything that looks like a fault of the replacement is one: the MCU's
  firmware has its own, and they show with Quectel's module as well.
* Give each device the profile made for it. The same `cd=` number can mean
  something else on another device: `cd=28` is a status request on the B2500 and
  restarts a Venus.

What this can't show: the radio (range, Wi-Fi and Bluetooth sharing the
antenna), its calibration, the supply voltage, wear of the flash, and how real
routers and phones behave.

## A real Wi-Fi module

`--module-serial PORT` connects the FC41D UART to a serial port instead of
the module model: the firmware then talks to real hardware, for example a
Quectel FC41D on the FC41D-TE-B eval kit (stock, or a replacement firmware
such as [marsmod](https://github.com/tomquist/marsmod)) through its USB serial adapter. Wi-Fi, MQTT,
HTTP, sockets and BLE are then the module's; `--mqtt`, `--http`, `--meter`
and the automatic self-consumption setup no longer apply.

```bash
pip install pyserial
marsemu b2500 FIRMWARE.bin --realtime --pv 300,300 --module-serial /dev/ttyUSB0
marsemu run FIRMWARE.bin --realtime --at --module-serial socket://192.168.1.20:7000   # ser2net
```

Use `--realtime`, so the firmware's timeouts run on the module's clock (the
emulator may still run slower than real time; the firmware then simply sees
a fast module, and after a stall it carries on rather than racing to catch
up). `PORT@BAUD` sets another baud rate than the FC41D's 115200. `--at`
prints the conversation in both directions; the module's lines show how long
after the MCU's last line they arrived, in wall-clock milliseconds
(`OK  (+12 ms)`), which is the module's real response time. The firmware uploads its
certificates and connects to the cloud through the module: keep the module
off the real cloud (or use your own device's identity).

## AstraMeter

`--meter HOST:PORT` sends the device's CT polls to a CT002 emulator such as
AstraMeter instead of the built-in meter, which closes the loop without
changing AstraMeter:

```ini
# AstraMeter config.ini
[GENERAL]
DEVICE_TYPE = ct002

[CT002]
UDP_PORT = 12345
ACTIVE_CONTROL = True

[JSON_HTTP]
URL = http://127.0.0.1:8090/power
JSON_PATHS = $.phase_a,$.phase_b,$.phase_c
```

```bash
marsemu venus3 CONTROL.bin BMS.bin --realtime --meter 127.0.0.1:12345 --load 700
astrameter -c config.ini
```

AstraMeter reads the house from `/power`, the device polls AstraMeter for the
grid reading, and what it does with it is the real firmware's decision. From
Docker, use `--network host` or the host's address.

In-process, without sockets or wall-clock timing, `meter=` also takes a
function that gets each poll and returns the reply, called in the device's
emulated time. AstraMeter's CT002 can answer it directly, which makes a
deterministic, faster-than-real-time test of AstraMeter against the real
firmware:

```python
import asyncio
from astrameter.ct002.ct002 import CT002

ct = CT002(ct_mac="112233445566", active_control=True, clock=lambda: 1.7e9 + dev.time)

async def grid(addr, request, consumer_id):
    g = house.grid()
    return [g["A"], g["B"], g["C"]]

ct.before_send = grid
loop = asyncio.new_event_loop()

class Sink:
    def sendto(self, data, addr):
        self.reply = data

def answer(data, addr):
    sink = Sink()
    loop.run_until_complete(ct._handle_request(data, addr, sink))
    return getattr(sink, "reply", None)

connect_house(dev, house, meter=answer)
```

`tools/compare_astrameter.py` runs AstraMeter's battery simulator and the real
firmware through the same house-load profile and compares them:

```bash
python tools/compare_astrameter.py emulator --device venus3 emu.json CONTROL.bin BMS.bin
/path/to/AstraMeter/.venv/bin/python tools/compare_astrameter.py astrameter --device venus3 astra.json \
    --poll 1.23 --ramp 1000 --startup-delay 3 --soc 53.5
python tools/compare_astrameter.py compare emu.json astra.json
```

With the plant's timing matched, the Venus E 3.0, D and A agree with
AstraMeter's steering model on every step, the charge from an export and the
800 W cap. The main difference is just after phase detection: the firmware
steers on the next poll with the reading taken during the probe and swings to
the opposite of the probe for 2–6 s, which the model does later and shorter.

### The meter side: the CT002 and CT003 firmware against AstraMeter's CT002

The meters' firmware sees whatever grid you give it through `emu.ct_meter`.
Both models take `emu.ct_meter.set_power(a, b, c)`, in watts per phase.

* **CT002 (HME-4)** measures with clamps and a Belling BL09xx metering chip.
  Its firmware drives the chip over bit-banged SPI (`marsemu/periph/bl_spi.py`).
  * Phase power is registers 0x22–0x24, at 134.193 counts per watt.
  * The firmware cuts each phase to whole watts and adds the unrounded phases
    for the total.
  * The RMS currents, voltages and energy counters only reach its cloud report
    (every 300 s). They are not mapped yet.
* **CT003 (HME-3)** is a P1 reader: it parses the utility meter's DSMR
  telegrams (`marsemu/periph/p1.py`).
  * It waits for its P1 line (PB11, USART3's receive pin) to idle high for 2 s,
    which means a meter is connected.
  * Then it reads USART3 at 115200 baud, from `/` to `!`.
  * It picks out total and per-phase import and export power (`1-0:1.7.0`,
    `2.7.0`, `21.7.0`/`22.7.0`, `41.7.0`/`42.7.0`, `61.7.0`/`62.7.0`) and the
    four tariff energy registers (`1.8.1`, `1.8.2`, `2.8.1`, `2.8.2`). The
    energy registers go into reply fields 25–28.
  * The model sends a DSMR 5 telegram every second with the power you set and
    the energy it adds up to. `set_connected(False)` unplugs it.

`tools/compare_ct002.py` puts AstraMeter's `CT002` (with `active_control`
off, so it reports and doesn't steer) next to the firmware in one process, on
the emulator's clock. It sends both the same polls from three batteries over a
280 s scenario: grid steps, imports and exports, a battery changing phase, an
inspection-mode reporter, the combined `D` phase, and a battery that goes
quiet for 40 s. Then it compares every reply field:

```bash
python tools/compare_ct002.py CT002.bin --astrameter /path/to/AstraMeter/src [--json polls.json]
```

Against CT002 V124 and AstraMeter at the time of writing, all 589 replies agree
on every field (phase and total power, batteries per phase, charge and
discharge sums, the energy fields) except:

* **Reply timing.** The firmware answers 0.5–1.5 s after a poll (median
  0.7 s), with what it knows by then, while AstraMeter answers at once. A grid
  step, or another battery's new report, inside that window shows up in one
  answer and not the other. The tool counts these as transition.
* **A battery that goes quiet.** The firmware still counted the silent battery,
  with its last reported power, when it came back 40 s later. AstraMeter's
  adaptive eviction drops it after about two of its poll periods.

Against CT003 V122, the same 589 polls agree on the same fields, with the same
two differences. The CT003's reply also has 28 fields, not 24. Fields 25–28
are the P1 meter's tariff energy registers (`1.8.1`, `1.8.2`, `2.8.1`,
`2.8.2`), in units of 0.1 Wh: 1234.567 kWh is sent as 12345670. AstraMeter
leaves these four fields empty, because it has no smart meter to read them
from.
