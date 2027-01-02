# Devices

What marsemu runs for each device, and what it models around the real firmware.

| Device | Command | Real firmware | Modelled |
|---|---|---|---|
| Venus E 3.0 | `venus3 CONTROL BMS [--micro MICRO]` | control, BMS; inverter board with its image | pack (and inverter without its image) |
| Venus D | `venusd CONTROL BMS [--mppt MPPT] [--micro MICRO]` | control, BMS (one per pack); MPPT and inverter board with their images | packs (and inverter and MPPT without their images) |
| Venus A | `venusa CONTROL BMS` | control, BMS (one per pack) | inverter with MPPT, packs |
| Venus C/E | `venusce CONTROL BMS` | control, BMS | power stage at the control's pins |
| Venus E Mini | `venusmini CONTROL [--micro MICRO --dcdc DCDC]` | control (with the battery management); inverter and DC/DC boards with their images | two-cell pack (and inverter and DC/DC without their images) |
| Jupiter C/E, C Plus | `jupiter CONTROL [BMS] [--mppt MPPT]` | control; C Plus: control, BMS, MPPT with their images | inverter (and BMS, MPPT without their images) |
| B2500 v2 (HMA, HMJ) | `b2500 FIRMWARE` | the one MCU | front end, PV, outputs, microinverter |
| B2500 v1 (HMB) | `b2500 FIRMWARE` | the one MCU | front end, PV, switched outputs |
| Saturn M microinverter (HMI) | `hmi FIRMWARE` | the one MCU (C28x CPU and CLA) | grid, relay, two PV strings, flyback power stage |
| CT002/CT003, any other image | `run FIRMWARE` | the image | — |

Every whole-device command takes `--load A[,B,C]` (house load per phase),
`--soc`, `--temp`, `--meter local|HOST:PORT`, `--realtime`, `--state-dir`,
`--http-port` and `--mqtt broker`; `marsemu COMMAND --help` lists the rest.
`--serial` runs the BMS in the control's process instead of its own (slower).
A Venus E 3.0 runs at about 1.5× real time on a 4-core machine; the Venus C/E,
whose control MCU runs a 30 kHz control loop, at about a sixth.

## Venus E 3.0

```mermaid
flowchart LR
    subgraph can ["internal CAN bus, 500 kbit/s"]
        ctl["control MCU, N32G457<br/>real firmware: FC41D, CT poll,<br/>MQTT, BLE, steering, Modbus"]
        inv["inverter board model (Python)<br/>Micro v119 CAN protocol, setpoint<br/>clamp, grid-connect delay, slew, losses"]
        bms["BMS MCU, N32G45x<br/>real firmware: SOC, limits,<br/>protections, MOSFETs"]
    end
    afe["KA495XX front-end model"]
    pack["LFP pack model<br/>16 cells, 100 Ah"]
    ctl -->|0x1401xx setpoint, config| inv
    inv -->|0x0n4101xx telemetry| ctl
    ctl -->|0x1801FFAA poll| bms
    bms -->|0x18xxAA01 BMS frames| ctl
    bms -->|SPI| afe --> pack
```

* **Control** (`venus3` profile, Control 144–151): the real firmware with
  Wi‑Fi/MQTT/BLE, the CT poll, phase detection, self-consumption steering,
  schedules and limits. Its settings live in a modelled serial EEPROM on I2C1
  (`eeprom.bin` in `--state-dir`). The firmware writes blocks of up to 152
  bytes in one go and real units keep them, so the model has no 64-byte page
  wrap; it starts blank (0xFF), and the firmware writes its defaults on the
  first boot.
* **BMS** (v106–v115) in its own process, measuring the pack through a model of
  its KA495XX front end; it computes SOC, limits, protections and MOSFET states
  and answers the control's polls.
* **Inverter board** (Micro v119, STM32G474): its firmware with
  `--micro` (see [Inverter board](#inverter-board-venus-d-venus-e-30)), or a Python model whose CAN
  behaviour was taken from Micro v119 running in this emulator; the power stage
  is modelled (setpoint clamp like `Ctrl_SetPowerReferenceClamped`,
  grid-connect delay, slew rate, losses, reported-power filter).

```text
[    39.2] configuring self-consumption mode and CT 112233445566 via marstek_energy/VNSE3-0/App/…/ctrl
[    50.0] ac   -48.0 W  ref   -48.0 W  grid   648.0 W  soc  50.0% (bms 53.5%)  52.81 V     0.6 A  …
[    60.0] ac   600.0 W  ref   600.0 W  grid     0.0 W  soc  50.0% (bms 53.5%)  52.63 V   -11.8 A  …
```

The firmware probes its phase, settles on it and regulates the grid to about
0 W. A fresh unit is in the 800 W output mode, like a new device;
`cd=15,vs=2500` (hm2mqtt: rated output power) lifts it.

## Venus D

Control 147–151, BMS 117/118, the inverter board — its own firmware on a
model of the board with `--micro` (see
[Inverter board](#inverter-board-venus-d-venus-e-30)), or the model with Micro 116's
protocol — and the **PV/MPPT controller**, a fourth MCU on the CAN bus: its own
firmware with `--mppt` (see [MPPT board](#mppt-board-venus-d-jupiter-c-plus)),
or a model.
The model answers the control's 0.5 s poll with the block the control copies
into its MPPT registers and obeys its PV power limit and charge voltage; what
the control does with the PV power is its own logic.

```bash
marsemu venusd CONTROL.bin BMS.bin --pv 600[,W,W,W]
marsemu venusd CONTROL.bin BMS.bin --mppt VNSD-0/MPPT/104/*.bin --pv 400,300   # the MPPT's firmware too
marsemu venusd CONTROL.bin BMS.bin --micro VNSD-0/Micro/116/*.bin               # the inverter board's firmware
```

```text
[    60.0] ac   400.0 W  ref   400.0 W  pv  600.0 W  grid     0.0 W  soc  50.3% …  3.1 A
[   140.0] ac   200.0 W  ref   200.0 W  pv 1500.0 W  grid     0.0 W  soc  50.3% … 23.3 A   ← PV 1500 W, load 200 W
```

`POST /pv` with `{"pv": [W, W, W, W]}` changes the PV power while it runs.

## Venus A

Control 147–151, BMS 109–115, and a model of the inverter board (Micro 1211, an
NS800RT that is not emulated) with its four PV inputs. The BMS has an
**SH36735** front end (13 cells) and a bit-banged I2C EEPROM holding the
pack's master marker; the inverter has 1450 W limits.

```text
[    60.0] ac   401.0 W  ref   401.0 W  pv  600.0 W  grid    -1.0 W  soc  50.4% (bms 58.1%)  43.01 V     3.8 A  limits [1450, -1450]
```

## When the BMS switches off (Venus, Jupiter)

The BMS firmware's charge and discharge MOSFETs cut the current: with one open,
current still flows the other way through its body diode, with both open the
pack is off the bus. A cell beyond its limits acts the same. The converters then
have only the bus capacitors: with a surplus the bus rises until the chargers
back off, at most 2 V above the BMS's charge voltage; with a load it collapses
and the inverter stops. `status()` shows the bus as `bus_v`, next to `pack_v`.

This covers the Venus E 3.0, D, A and C/E, and a Jupiter C Plus with its BMS
firmware (the Jupiter's BMS model only limits, it has no switches). Assumed, not
measured: that the MOSFETs are wired back to back, the bus capacitance (0.5 F,
which stands for the converters' control loops too), the 2 V, and the 2 V per
cell below which the inverter model stops. The inrush when a switch closes onto
a bus at another voltage, and the BMS's pre-charge, are not modelled. What the inverter model reports then
is not known, so it reports no fault of its own. The boards stay powered with
the battery off: how the real ones are fed is not known.

## Stacked packs (Venus D and A)

A Venus D has no battery of its own and runs one or more packs; a Venus A takes
extra packs too. `--packs N` (or `packs=[LfpPack(...), ...]`) runs one BMS per
pack, each with its own MCU UID, on the shared CAN bus.

The packs sort out their roles the way real ones do: the first pack becomes
master and gives the others addresses over the **pack-coding line** (PB12 of
one BMS drives PB13 of the next through an inverting stage), then runs the
firmware's pack management (one pack charging at a time, rotation) and reports
the stack to the control: Modbus 32109 is the pack count, 34000 + 100·k the
registers of pack k + 1. The packs whose MOSFETs are on share the DC power by
their voltages and resistances, and packs at different voltages charge each
other; 10 mΩ from each pack to the bus is assumed.

| | D, BMS 118 | A, BMS 115 |
|---|---|---|
| packs per stack (firmware limit) | 9 | 6 |
| master | the first pack (claims at boot) | the pack with the master marker |
| when the stack is coded | as soon as an uncoded pack announces itself | 2 s after boot |

**Venus D: which pack is master matters.** By default the first pack is an
uncoded one and the others carry the slave marker. Such a master stays in the
BMS firmware's single-pack branch: it codes the stack, but **never rotates the
packs**. To run the stack as units in the field do (charge in 10 % steps,
discharge and full-pack rotation), pass `coded_stack=True`. Every pack then
carries the marker, as after a BMS factory reset, and the first pack's BMS key
is held for 7 s at start; it takes address 1 as a multi-pack master and codes
the others about 10 s in. This is a Python API option only, there is no
command line flag:

```python
from marsemu.plant.battery import LfpPack
from marsemu.plant.venusd import VenusD

packs = [LfpPack(cells_n=16, capacity_ah=50.0, soc=s, **VenusD.PACK_KW) for s in (0.5, 0.3)]
v = VenusD(CONTROL, BMS, packs=packs, coded_stack=True)
v.run(20)
```

## Venus C/E

The Venus C and E (HMG-50, control V146–V158) have no inverter MCU: the
control board's STM32G474 runs the power stage itself, so `VenusCE` models it
at the control's pins (`plant/venusce.py`): the HRTIM that triggers the 30 kHz
control loop and drives the inverter bridge and the LLC to the battery, the ADC
channels with the firmware's scaling, the CORDIC coprocessor, the zero-crossing
capture and the relays. The BMS (114–216) is real firmware on CAN. The
settings are in the same serial EEPROM on I2C1 as on the Venus E 3.0 (same
layout; `eeprom.bin` in `--state-dir`).

The PLL locks on the emulated grid, the LLC charges the DC bus, the BMS
reports and grants its permissions, the firmware closes the grid relay, finds
its phase with its own 2 kW charge or discharge test and covers the house
(within the 50-70 W its controller leaves on the grid). The hardware protection is
the Venus D's on other pins (PE7, PE8, PE10, PE11, status PE12, reset PB3): it trips
on request ([faults](interfaces.md#faults-venus)) and stays latched until the firmware
resets it 60 s later, if the condition is over by then. PE7 and PE8 share an interrupt, as do PE10 and PE11, and the
firmware switches it off until it has dealt with a trip: of two at a time it reports one
only with the next trip. The plant's
inductance, bus capacitance and LLC ratio are estimates. It runs at about a
sixth of real time.

## Venus E Mini

```mermaid
flowchart LR
    ctl["control MCU (PMU), N32G45x<br/>real firmware: FC41D, CT poll, phase<br/>detection, modes, battery management"]
    inv["inverter board model (Python)<br/>Micro 270 UART protocol and its<br/>self-consumption regulator"]
    dcdc["DC/DC board model (Python)<br/>cell voltages, current, temperatures,<br/>on/off, charge and discharge permission and limits"]
    pack["LFP pack model<br/>2 cells, 314 Ah (2 kWh)"]
    ctl -->|UART4: 0x72 mode, 0x21 meter reading| inv
    inv -->|0x01 status, 0x02 grid and AC power| ctl
    ctl -->|UART5: 0x90 on/off, permissions, limits| dcdc
    dcdc -->|0x80 cells, current, temperatures| ctl
    dcdc --- pack
```

The Mini (VNSEMINI-0) is built differently from the other Venus models: no
CAN bus and no BMS MCU. The control board ("PMU", an N32G45x running
uC/OS-III) talks to an inverter board on UART4 and to a DC/DC board on UART5,
and runs the battery management itself: SOC (an estimate from the cell
voltages at start, then coulomb counting), capacity, protections. The battery
is two LFP cells of 314 Ah in series (6.4 V, 2009 Wh: the firmware's rated
capacity); the DC/DC boosts it to the inverter.

* **Control** (`venus-mini` profile, Control 301 and 309): the real firmware. It
  switches the FC41D's power with PA1 (off for 5 s at every boot, and to
  recover the module), so after a restart (`cd=61,rst=1`) the module boots
  again and the firmware sets up Wi-Fi and MQTT from scratch. Its settings
  are in an SPI NOR flash on SPI1 (chip select PA4; `spiflash.bin` in
  `--state-dir`), so they survive the restart.
* **Inverter board** (Micro 270): a Python model. Its protocol was taken
  from the control's request builders and reply handlers, its regulator from
  the Micro 270 image. The control forwards the meter reading of the
  battery's phase (`0x21`) and the inverter regulates on it: the discharge
  power moves by half the grid power per reading, up to the discharge limit
  (800 W, or 1250 W with `cd=57`'s first value; the app calls it 1500 W), and
  the charge power up to 1250 W (800 W with its second value). For the phase
  detection, UPS mode, schedules and the forced charge below 5 % SOC (1000 W
  from the grid), the control commands a fixed charge or discharge power
  instead (`0x72`).
* **DC/DC board**: a Python model of what the control reads (cell voltages,
  pack current from a coarse and a fine sensor, cell and board
  temperatures) and of what it commands (`0x90`): the converter on or off,
  whether it may discharge (cleared below the depth of discharge, 10 % with
  the default 90 %) or charge, and the charge and discharge power limits. At
  the end of a charge the control lowers the charge limit from 1500 W in
  30 W steps while a cell is above 3.45 V, down to 300 W, then switches the
  converter off.
* **Pack**: the control's SOC tables end at a full cell's resting 3.38 V, so
  the model's cells add the steep rise of an LFP cell at the end of charge
  while charging; it is what takes them past the control's 3.45 V.

The whole device runs at about 1.2× real time.

```bash
marsemu venusmini VNSEMINI-0/Control/309/*.bin --load 600 --soc 60
marsemu venusmini VNSEMINI-0/Control/309/*.bin --micro VNSEMINI-0/Micro/276/*.bin \
    --dcdc VNSEMINI-0/DCDC/269/*.bin --load 600 --soc 60          # the inverter's and DC/DC's firmware too
```

With `--micro` (270, 276) and `--dcdc` (269) both power boards run their own
firmware on a model of their hardware: grid, relays, bridge, DC bus, resonant
converter, sensors, the lines and the UART between them. They go together, as
they share the DC bus. The DC/DC starts the bus from the battery; the
inverter tests its relays and is on the grid after about 25 s. This runs at
0.1 to 0.2× real time. The boards run side by side in slices of 2 ms, so what one sends to the control over its UART, or the
control to it, arrives a slice later than on the device, with the distances between the bytes kept. `v.power.set_grid(present=False, load_w=200)` is a power
cut with 200 W on the backup socket. Where the board models come from and what
is estimated: [`venusmini-boards.md`](venusmini-boards.md). Comparators in both MCUs
watch the bus voltage, one in the inverter the bridge current, too, and can be made to trip ([faults](interfaces.md#faults-venus)).

With the protocol models:

```text
[    90.0] ac   596.0 W  ref   596.0 W  grid     4.0 W  soc  59.5% (bms 59.8%)  6.54 V   -95.4 A  limits [800, -1250]  polls 30
[   300.0] ac   596.0 W  ref   596.0 W  grid     4.0 W  soc  57.8% (bms 58.0%)  6.52 V   -95.7 A  limits [800, -1250]  polls 123
```

The setup sends what the app does: `cd=02,md=0` (self-consumption),
`cd=18,ct_t=3,mac=…` (a CT002; the Mini's key is `ct_t`, not `meter`) and
`cd=58,dt=1`, the phase detection. Without a known phase the Mini does not
regulate: it probes with 800 W (discharging above 50 % SOC, else charging),
finds the phase whose reading moved, and from then on regulates on it. It
answers two-digit commands only (`cd=01`, not `cd=1`). Its status line's
`bms` SOC is the firmware's own, from its `cd=01` reports. The firmware starts
it from the cells' resting voltage, using its tables for 0, 20 and 30 °C; the
model's two cells take those same tables as their open-circuit voltage, so the
firmware's starting SOC matches `--soc` (to about 1 %, LFP's curve is flat).

The Mini's OTA images carry a 32-byte header in front of the application
(`VNSEMINI-0_PMU_V135_186556_42_FF`: device type, board, version in hex,
payload size, checksum). marsemu strips it the way the bootloader does and
places the application at its link address, 0x08008000; `marsemu info` shows
the header's fields.

## Jupiter C/E and C Plus

The inverter firmware is not available, so the inverter is a model built
from what the control sends and parses (mapped by answering with numbered
values and reading the device's own `cd=14`/`cd=1` reports). The MPPT and the
BMS are models as well, except on the Jupiter C Plus (JPLS-8H): its BMS
firmware (V37, V38) runs in its own process on a model of its board (the
Venus D's KA49503 front end and EEPROM, with the master pack address), and its
MPPT firmware (213,
217) on the [MPPT board](#mppt-board-venus-d-jupiter-c-plus) model:

```bash
marsemu jupiter JPLS-8H/143/*.bin JPLS-8H/38/*.bin --pv 300,300 --load 200   # C Plus, real BMS
marsemu jupiter JPLS-8H/143/*.bin JPLS-8H/38/*.bin --mppt JPLS-8H/217/*.bin --pv 400,300   # and real MPPT
marsemu jupiter JPLS-8H/143/*.bin --pv 300,300 --load 200                    # C Plus, BMS and MPPT models
```

The C Plus control broadcasts `0x1801FFAA` and the BMS answers with its own
`0x18nnAA01` frames; the C/E control polls `0x305` and the model answers with
the Pylontech-style set, which the C Plus also accepts. In `cd=14`,
`mppt:b_vol,b_cur` (0.1 V, 0.1 A: what the MPPT delivers into the battery) and
`bms:b_vol,b_cur` (0.01 V, 0.1 A signed: the net battery current) are copied
unchanged from the MPPT's status block and the BMS's frames. For about half a
second after it reads the reply to an HTTP request, the C Plus control (V143)
takes an MQTT message for a part of that reply and does not answer it: ask
again. The C Plus BMS
converts its front end's current reading with fixed constants (180 mV/32768
per count over a 0.25 mΩ shunt, the same as the Venus D BMS); there is no
per-unit calibration.

A C Plus has a 50 Ah pack: its BMS firmware reports 2560 Wh, and V38 counts the
charge as for about 50 Ah (49 to 46 % over 1.87 Ah). A C/E gets 100 Ah. The
controls of both have the same code, so without a BMS image the file's name or
folder (`JPLS`) decides.

```text
[    60.0] ac   800.0 W  ref   800.0 W  pv  600.0 W  grid  -400.0 W  …   ← phase detection probe
[    70.0] ac   395.0 W  ref   395.0 W  pv  600.0 W  grid     5.0 W  soc  50.1% …  3.2 A
```

The BMS model's limits (50 A, half above 95 % SOC, off when full, at 2.8 V, and
for charging outside 0 to 55 °C, discharging outside -20 to 60 °C)
are simple rules, not firmware.

## Inverter board (Venus D, Venus E 3.0)

The inverter board ("micro", STM32G474, profile `aux-g4`) runs the Venus D's
Micro 115/116 and builds of it, and the Venus E 3.0's Micro 116–119 and 1210, on `marsemu.plant.micro.MicroPlant`: the grid and the backup
port behind their relays, the full bridge and its filter driven by the HRTIM
compares, the DC bus, the LLC to the battery, the board's sensors on the
firmware's own ADC channels and scaling, the
[hardware protection](venusd-micro.md#hardware-protection) and its latch, the
zero-crossing capture and the settings EEPROM.  The firmware soft-starts the
LLC, closes the grid relays, feeds or charges what the control asks for, runs
the backup output on its own when the grid goes, and stops discharging at its
SoC floor, all from its own control loops (28 kHz from CCM RAM).

```python
from marsemu.plant.venusd import VenusD

v = VenusD(CONTROL, BMS, micro="VNSD-0/Micro/116/....bin")
v.micro.set_grid(present=False, eps_load_w=300)    # a power cut with 300 W on the backup port
```

The Venus E 3.0's board (`VenusE3(CONTROL, BMS, micro=…)`) is the same design
with other sensor scales (`IO_E3`), taken from its firmware; the image decides.

Where each part of the board model comes from (the firmware's register set-up,
the code that reads each signal, or its closed-loop behaviour) and what is
estimated: [`venusd-micro.md`](venusd-micro.md).  The board runs at about a
quarter of real time (the 28 kHz loop); on the command line it is `--micro`.

## MPPT board (Venus D, Jupiter C Plus)

The PV charger of the Venus D (VNSD-0 MPPT 102.5, 104) and of the Jupiter C
Plus (JPLS-8H 213, 217; the archives file these next to the control and BMS
images) is a TI TMS320F28035 with four PV inputs, each a synchronous boost
stage into the battery. `--mppt` runs its firmware (profile `mppt`) on the
C28x emulator in its own process, on the device's CAN bus, with a model of
the board at its pins (`plant/mppt.py`):

```mermaid
flowchart LR
    ctl["control MCU<br/>(real firmware)"] <-->|"CAN: 0x03 poll, 0x02 PV limit,<br/>0xCB version (node 0x21)"| mcu
    mcu["TMS320F28035 (C28x + CLA)<br/>real firmware: MPPT per string,<br/>stage control loops, protections"]
    mcu -.->|EPWM1..4 duty| boost["4 synchronous boost stages (model)"]
    pv["PV strings 1..4"] --> boost --> pack["battery"]
    boost -.->|ADC: string V and I,<br/>battery V and I| mcu
```

* **eCAN-A**: the firmware's mailboxes 0–15 send, 16–31 receive frames for
  node `0x21` (and `0x20`); 500 kbit/s, least significant byte first. It
  answers the poll with a header frame (the number of data frames, 7) and the
  28-word status block, and the version query with `<model, version, 0xFFFF,
  1>`: model 101 on the Venus D, 210 on the C Plus.
* **ADC**: the string voltages and currents on B0–B7 (0.0166 V and 11/1024 A
  per count), the battery voltage on A2 (0.0179 V), its current on A4 against
  the sensors' reference on A0 (0.0393 A per count, + into the battery), the PE
  voltage on A6. The scales come from the firmware's own console (`adcshow`
  prints raw and converted values). The firmware's PV1..PV4 are the control's
  strings 4..1.
* **Stages**: EPWM1–4 at 50 kHz, 90° apart. The firmware's tracker sets each
  string's voltage reference and its loop the low-side duty `D` (A); the
  model holds the string at `(1 − D) × V_battery` through its input
  capacitor, and the string delivers what its I-V curve gives there. Once a
  stage runs, the firmware switches on its synchronous rectifier (B); without
  it, current only flows into the battery. Inductance, capacitance and
  efficiency (97.5 %) are estimates.
* **Console**: a Letter shell on LIN-A (115200 baud): `adcshow`,
  `mpptshow`, `dshow`, `powershow`, `canshow`, `prtshow` and more. The whole
  device runs it in a child process; on its own (`marsemu run`, or
  `Emulator` from Python) `--serve-uart LINA:PORT` reaches it.
* **Strict mode**: on by default ([what it covers](internals.md#strict-mode-of-the-c2000)), also
  in a whole Venus D or Jupiter C Plus, where its findings are listed under `mppt`.

With 400 W and 300 W strings (open circuit 48 V, maximum at 39 V) the Venus
D's MPPT starts within a few seconds of the control's first PV limit and
reaches 400 and 300 W in about 8 s. The C Plus's waits about 15 s, then
starts its strings one after the other. The C Plus control restarts the MPPT
once about 11 s after boot (`0x04`); the firmware restarts through its
watchdog, as the real board does.

The MPPT board runs at about 1.1–1.3× real time on its own. A Venus D with
it runs at about real time, a Jupiter C Plus at about 0.9× (its MPPT image
does a quarter more work); measured on a 4-core 2.1 GHz cloud VM, a desktop
is faster. With the MPPT model they run at 1.5× and more. That needs the
native accelerator (see the Saturn M below); without it the board runs at a
small fraction of real time.

## B2500

One MCU does everything, so the model sits at its pins: an SH367309 battery
front end on I2C2, two PV inputs (analog converters with PWM references, the
firmware runs the MPPT), two outputs (current sources referenced by the DAC)
and a microinverter on each output, modelled as an MPP tracker because the
firmware shapes the output like a PV panel and lets the inverter find the
power. Register-level details are in `plant/b2500.py`. The MCU has no hardware trip
input: HMA V232, HMJ V110 and V118, and HMB V121 to V124 set up no external interrupt, comparator
or timer break in their first 15 s. The hardware protections of the battery are the front end's.

`--inverter-w` caps what each microinverter input draws, in W DC (AC is 4.5 %
less), from the start-up sweep on. With 0, or `plant.inverters[k].connected =
False`, nothing is connected: the output rests at 60 V and gives nothing. At its
limit the model first moves to a lower voltage, as far as 16 V, then draws less
than the reference allows; how a given real inverter behaves there is not known.

`--temp` sets the pack, the ambient and both heatsinks. `B2500(...,
heatsink_c=70)` or `(70, 25)` sets the heatsinks alone, `plant.heatsink_c`
changes them while it runs. They do not warm up with the load.

HMA V119 can stay offline after its first start: if the module's `GOT_IP` comes
in the 0.13 s or so before `AT+QBLEINIT`, or right after it, the firmware reads it
together with the reply to that command and acts on the reply only. It then asks for
the Wi-Fi state every 15 s and never opens MQTT. On an emulated module without
certificates, the default times hit this. `Fc41dConfig(dhcp_ms=1400)` avoids it
([library](library.md)). Nobody has looked for it on a device.

The front end's charge and discharge FETs gate the main pack: with one open,
current still flows the other way (its body diode; assumed). With no pack to
take or supply the power, PV backs off to what the outputs use, and the
outputs get what PV leaves or go dead. Extension packs carry on. The MCU stays powered with the FETs open, although the pack
then reads 0 A: how the real board feeds it is not known.

At the ends of the battery the cell voltage runs away: up to 4.5 V at 3 % past
full, down to 1.5 V at 2 % past empty (estimated slopes), so the cut-off
voltages can be reached. After that the pack takes or gives nothing. The other
devices' packs do the same; `LfpPack(runaway=False)` turns it off (voltage and
SOC then stop at 0 and 100 % while current still flows).

The model's cells take no damage, but it tells what damages real ones, on every device: a cell above 3.8 V
while charging or below 2.0 V while discharging, and charging below 0 °C (rounded, usual limits for LFP, not those
of the cells in a device). It logs a warning the first time, `status()["abuse"]` lists it with the worst value, and
`sim.violations()` has it under `battery`, so in strict mode the exit code is 3; charging in the cold is only a note.

The front end also protects the pack by itself, with the thresholds and delays
the firmware writes to it: cell voltage, temperature and current limits open the
FETs, set the status and flag registers and release as the datasheet says
(`afe_trips` in `status()`). In normal operation the firmware acts first: HMJ-2
116 stops charging at 3.66 V and discharging at 2.58 V per cell, well before the
3.80 V and 2.20 V it sets in the chip. The register layout is from the public
datasheet (preliminary V0.9A) and fits the values that HMJ-2 110 and 116 write;
other builds were not compared. Checked every 100 ms, so a short circuit takes
that long. Over-currents release by timer or register, or by unplugging if a script sets
`plant.afe.load` or `plant.afe.charger` to `False` (what the board does with these pins is not known). The secondary
over-voltage protection (`PF`) opens both FETs until the chip is reset; HMJ-2 110 and 116 try
to turn it off, which works here but not on the chip, and so not with `--strict`
(see [internals](internals.md#strict-mode)). The watchdog, `IDLE`, `SLEEP`, pre-charge and the charging
ban for very low cells work too; the plant does not feed the pack through the pre-charge FET.
The voltages are new ten times a second, the CADC current four times, and while
cells are balanced the voltages only twice. The chip's EEPROM is kept in `afe.json` in the `--state-dir`.
`B2500(..., afe_protection=False)` turns the chip's protection off.

HMA and HMJ boards have a clock chip of their own, a DS1302 on PB3 (CE), PB5 (SCLK) and PB4 (data)
(`plant.clock_chip`). At every start the firmware takes the date from it, or sets a halted chip
to 2023-01-01 12:00; HMA V232 logs the errors `0x51` and `0x52` if it does not answer. The emulated
chip starts out halted, like a new one. With a `--state-dir` it is kept in `ds1302.json` and goes on
from there, as if no time had passed; `plant.clock_chip.set(datetime)` sets it. After a read
the firmware leaves the clock line high for the next command, which the datasheet does not
allow: marsemu assumes that the chip takes it the way that makes the readings right (`plant.clock_chip.gated`).
HMB builds do not use such a chip.

Balancing takes charge out of the cells: the ones the firmware selects, or, as
HMJ-2 110 and 116 set the chip up, every cell above 3.50 V. The current is
small, about 5 mA per cell on average through the chip's own 260 Ω (typical
value; the board's circuit is not known, `plant.bleed_ohm` changes it), so a
spread of 1 % takes days to disappear.

```bash
marsemu b2500 FIRMWARE.bin --pv 300,300 --load 200
```

```text
[   150.0] ac   199.9 W  pv  599.8 W  grid     0.1 W  soc  50.5%  46.35 V     7.8 A  out [104.7, 104.7] W at [35.0, 35.0] V  polls 48
```

| Builds | Profile | What runs |
|---|---|---|
| HMA V222+, HMJ V104+ | `b2500-v3` | everything: MPPT, outputs, CT steering, charging |
| HMA V119–V220, V241–V255, HMJ V100 | `b2500-v2` | timers and PV charging (these builds have no CT support) |
| HMB V121–V144 (v1 hardware) | `b2500-v1` | switched outputs and the PV2 pass-through relay |

In v1 pass-through the PV2 panel hangs on output 2: its converter gets nothing,
the PV2 voltage the firmware reads is the output's, and `status()` counts the
panel's power once (`passthrough` says so). Whether the board's PV2 current
sensor sees that power is not known; it reads 0 here.

The setup sends `cd=3,md=0` (discharge while charging), the meter (`cd=27`) and
the adaptive mode (`cd=18,md=1`), again until the status shows them. Two things keep
the outputs off for good, and both are the firmware's own doing:

* HMJ-2 110 comes up with `cs=1`, charge first and then discharge: in adaptive mode it
  gives nothing until the battery is full.
* HMJ-2 116 compares the phases before and after a probe at full output. When it gets no
  meter values for about 20 s meanwhile, the detection fails (`c1=11` in the status) and
  is not repeated until the mode is selected again; the setup says so and does that.
  Such a gap can follow when two messages of the module arrive within some 10 ms: the
  firmware misses one and stops asking the meter for about 15 s. That happens
  with the module's own firmware (`--fc41d-firmware`) as well; how often on a device is
  not known.

All of them start from the pack's state of charge: the profiles seed the
settings record at 0x0803F000 the way the factory does, and the plant puts
the SOC there for a new device. With `--state-dir` the packs' charge and temperature are kept in
`packs.json` next to the flash, and the next run goes on from there unless
`--soc` (or `--temp`) is given. The firmware's settings
record stays as the firmware left it, as after a power cut, so its SOC can differ from the packs'. HMJ-2 116 does not
store its SOC while it runs (none in 400 s and 4 %) and marks the stored one as not valid about 17 s after the start. It
then estimates from the lowest cell voltage: a pack at 37 % came back as 76 %. `--soc` sets the packs and the record.
From Python, `B2500(pack=…)` starts from that pack and
`B2500(…, resume=True)` prefers the saved one.

**The board.** HMB, HMA and HMJ boards are wired differently, and the wiring stays whatever firmware runs:

| Signal | HMB | HMA | HMJ |
|---|---|---|---|
| PV voltage 1, 2 | ADC1:3, ADC2:5 | ADC1:3, ADC2:5 | ADC1:3, ADC1:2 |
| PV current 1, 2 | ADC2:4, ADC2:12 | ADC2:4, ADC2:12 | ADC2:4, ADC1:1 |
| Output voltage 1, 2 | none | ADC1:6, ADC1:7 | ADC1:6, ADC1:7 |
| Output current 1, 2 | ADC1:1, ADC1:2 | ADC1:1, ADC1:2 | ADC2:5, ADC2:12 |

`--device-type HMJ-2` picks the board of a new device. Without it the device gets the one its first firmware is for,
and with `--state-dir` it keeps that one (`board.json`), also over an update; a `--device-type` for another board is
then ignored with a warning. V221.1 (HMJ V101 is the same file) does not tell the board, so the next firmware does. A firmware for another board then reads
the wrong signals, as it would on the device; marsemu says so at the start. The channels were read out of all published
builds, and those for one board agree; an image published as HMJ-1 V226 has the HMA channels and is taken for an HMA build. The builds for HMA don't agree on the PV current: up to V214 and from V241 on they
count 8.0 mA per step, the others 8.25. The board can only have one scale; 8.25 is assumed, so the first group reads 3 % less.
HMF and HMK are taken for HMA boards, HMD for an HMB; none of these was seen.

**PV pass-through on HMA and HMJ.** With a full battery the firmware can connect the panels
straight to the outputs. `B2500(…, direct_pv=True)` ([library](library.md)) models that; without it such a
panel gives nothing, and strict mode says so. Each channel has three switches:

| Channel | PV converter | Output converter | Pass-through |
|---|---|---|---|
| 1 | PB6 | PB15 | PB13 |
| 2 | PB7 | PB14 | PB12 |

`cd=31,touchuan_disa=0` allows it. HMA-1 230.7 and 232.2 then behave like this:

* The battery has to be full for 10 s. The firmware switches the converters off, waits 30 s and closes both
  switches, or only the first with `single_mode=1`.
* When the SOC falls below 100 %, they open and normal operation goes on.
* Until an output has carried more than 0.5 A for 3 s, they open after 360 s (`s` in `cd=23`), and close
  again 30 s later. Meanwhile the outputs get nothing.
* After that they open when the panels together give less than the set output power for 90 s. The battery then
  feeds the outputs. The same happens when both panels (with `single_mode=1` the first) are outside 10–60 V for 3 s.

The pins, their order and these rules come from the firmware
([tests](../tests/test_b2500_routing.py)). The wiring is inferred: both the PV and the output
sensors see the pass-through current here, because the firmware could not stay in
pass-through otherwise. Losses are not modelled, and nothing was compared with a real unit.

**Commands right after the subscription.** For 3 s after it subscribes to
its command topic, the firmware (seen in HMJ-2 110 and 116) holds an incoming
command and then drops it, so a `cd=10` (restart), `cd=1` or `cd=27` sent
within that time is lost, as it would be on a real unit. The setup
(`--no-setup` turns it off) waits 5 s for that reason. The CLI prints a line
when the MCU restarts.

**Extension packs.** `--extension-packs 1|2` adds emulated extension
batteries on the UART5 bus. The firmware reports them like real ones
(connected flags, SOC averaged over all packs, energy summed, each pack's
voltage, current and temperatures in `cd=26`).

The packs share the current by capacity. An extension pack stops discharging
below 2.60 V and charging above 3.65 V in any cell (assumed limits, near where
the firmware stops the main pack), nor does it charge outside 0 to 55 °C or
discharge outside -20 to 60 °C (assumed, usual for LFP cells). The others take
over its share; `fets` in `status()["ext"]` shows what it allows (1 discharge,
2 charge). Packs of
different charge do not equalise through each other: what flows between them
depends on the connection in the real device, which is not known.

### Firmware updates over Bluetooth

`--update FILE` sends the device a published image over its emulated Bluetooth once it is up,
the way an app does. The firmware that runs receives it, and its bootloader checks and starts it;
marsemu writes nothing into the flash itself. The option can be repeated, and with
`--state-dir` the device keeps the update for the next run with the same image file:

```bash
marsemu b2500 B2500V23_All_V220.12.bin --state-dir state/hma \
    --update B2500V23_All_V221.1.bin --update B2500V23_All_V224.1.bin
```

There are two generations of bootloader, and an image fits one of them:

| Bootloader | Application at | Images | How an update goes in |
|---|---|---|---|
| old | 0x08002800 | HMB V131–V144, HMA V119–V220, V221.2–V221.7 and V241–V255, HMJ V100 | the running application stores it in the upper half of the flash; the bootloader copies it after a restart |
| new (107, 108) | 0x08007800 | HMA V222.1 and V224–V232, HMJ V104–V118 | the application restarts into the bootloader, which writes it over the old application |

How the bootloaders decide, what an interruption does to them and what changed from 107 to 108 is in
[B2500 bootloaders](b2500-bootloaders.md).

HMA V221.1 (HMJ V101 is the same file) leads from the old one to the new one: it goes in like an
old image, replaces the bootloader, and is no application itself. The device then
reports version 222.1 and waits for an image of the new generation, also after a power cycle.
HMA V223.1 is built the same way, but where its program takes the new bootloader from, the file holds none:
the device accepts it and does not start again.

marsemu sends whatever file it is given and leaves the decision to the device, as in reality. It
only notes what does not fit. Seen in the emulator:

| Image | What the device does |
|---|---|
| new generation (V224.1) on the old bootloader (V220.12) | takes it all, refuses it at the end, and keeps running |
| old generation (V220.12) on the new bootloader (V224.1) | accepts it; its application then crashes at every start |
| V219.8 filled up to 224 KB, on V220.12 | takes it all, refuses it at the end, and keeps running |
| HMA V223.1 on V220.12 | accepts it, erases its bootloader, and does not start again |
| firmware of something else (a Venus battery board's), on either | accepts it, and does not start again |

The device looks at the size and the checksum only, and whoever sends the file names both. For a file that is no
B2500 image marsemu works them out itself; whether the official app would send one is not known.

An update takes about a minute of the device's time and one or two of yours.
A new-generation bootloader refuses an unfinished transfer and waits for the next one. When the power goes while the
old one copies, it starts the copy again.

An update that failed, or that `-t` cut off, is reported and makes the command exit with 1.

These went through with the unmodified images: V220.12 → V221.1 → V224.1 → V232.2 on one HMA,
V221.1 → V226.5, V220.12 → V219.8, HMB V144 → V142, and HMJ-2 V118 → V116; V220.12 → V221.1 → V224.1 also in strict
mode, and V221.1 → V224.1 also with the Wi-Fi module's own firmware.

How sure is this? What the firmware accepts was read from its code and tried. What an app
sends was not recorded: it can use other block sizes, delays or repetitions. Updates over
the cable are not covered, and the HMB builds before
V131 have no bootloader of this kind. Command 2B on the new generation, which starts the bootloader, gets no answer:
the device restarts.

The Wi-Fi module's firmware is updated separately: Bluetooth command 24 gives the B2500 a web address,
it passes that on (`AT+QWLANOTA`), and the module downloads and installs the package itself. The model of the module does
as much of that as the MCU sees (see [internals](internals.md)); with `--fc41d-firmware` the update itself runs (see [the module's own firmware](interfaces.md#the-wi-fi-modules-own-firmware)):
HMA V232, HMB V144 and HMJ-2 V118 went from module version 202409090159 to 202512040635 and came online again, with
their own program unchanged and without a restart. If the download fails, HMA V232 asks for it again about every
3.4 s until it is restarted.

## Saturn M microinverter (HMI)

```mermaid
flowchart LR
    pv1["PV string 1"] --> fb1["flyback 1 (model)<br/>EPWM1/2"]
    pv2["PV string 2"] --> fb2["flyback 2 (model)<br/>EPWM3/4"]
    fb1 --> unf["unfolding bridge (model)<br/>GPIO17/18"]
    fb2 --> unf
    unf --> rel["relay (model)<br/>GPIO21"] --> grid["grid / house"]
    mcu["TMS320F28035 (C28x + CLA)<br/>real firmware: grid-connect sequence,<br/>MPPT, 50 kHz current loop, FC41D, MQTT, BLE"]
    mcu -.->|ePWM on-times| fb1
    mcu -.->|ePWM on-times| fb2
    grid -.->|ADC A6−B6, ECAP1 zero crossings| mcu
```

The HMI-1/2/5/6/9/350/500 run one TI TMS320F28035 that does everything, the
power stage included: a C28x CPU at 60 MHz and its CLA, a floating-point
coprocessor that runs the 50 kHz current loop. marsemu emulates both (`c28x`
package: the CPU, the CLA, the F2803x peripherals and a native accelerator,
see [internals](internals.md)) and models the board around them at the pins. What the chip refuses is
refused here too ([strict mode](internals.md#strict-mode-of-the-c2000)):

* **Grid**: 230 V 50 Hz (`--grid-v`, `--grid-hz`) on the differential ADC pair
  A6/B6, and its zero crossings on ECAP1, which the firmware times for
  `grd_f`. The firmware tells 50 from 60 Hz, observes the grid, then closes
  its relay (GPIO21, `rel_s`) as the CLA's PLL phase passes a set point.
* **PV**: two strings with an exponential I-V curve (`--pv`, `--voc`) on
  their input capacitors; voltage on A3/B4, current on A1/A0.
* **Flybacks**: each input is a flyback whose input current follows the
  on-time and the period the firmware gives EPWM1/2 and EPWM3/4 (it switches at
  a variable frequency), so power flows only while it switches and the
  firmware's own MPPT decides how much. The output goes through an unfolding
  bridge to the grid; losses are a fixed efficiency. The magnetising
  inductance (4 µH) and the input capacitance (2 mF) are estimates: with them
  the firmware takes about 80 % and 50 % of what two 300 W and 250 W strings
  offer, and its operating point swings by several volts every ~150 ms
  instead of settling. A real device's values would fix that.
* **ADC noise**: a few counts on every channel, as on the real board. The
  firmware starts an input only once the string voltage reads above its
  running minimum, which a noise-free reading never does.
* **EEPROM**: the 24C32 on I2C (0x50) with the settings and energy counters,
  kept in `--state-dir`.

```bash
marsemu hmi HMI-1/Control/132/*.bin --pv 300,250 -t 300
```

The relay closes within about 10 s of boot and both inputs feed in from about
20 s; `cd=1` then reports the grid as 230.0 V and 50.00 Hz,
`rel_s=1`, and around 350 W on the grid side for 550 W of PV.

The whole device runs at about 0.4× real time; it needs the
native accelerator, which `pip install` builds when a C compiler is present
(the Docker images and the add-on have one).

The firmware reports as HMI-1 whatever the image's name: an empty EEPROM is
the factory default. Its debug console is on LIN-A (`--serve-uart LINA:PORT`:
`codeshow`, `prtshow`, `runprt`, `reset`, `buildt`).

### MQTT commands

`tools/command_sweep.py` sent every `cd=0`..`120` (bare and with `p1=1`) to
HMI-1 132 in the emulator, each in a fork of the booted device, and recorded
what the firmware published and which `cd=1` fields changed. Replies go to
`marstek_energy/HMI-1/device/<id>/ctrl`. The commands that do something:

| Command | Reply | What it does |
|---|---|---|
| `cd=1` | the status (`pv1_v`, …, `pl`, `gc`, `ht`, `wf`, `ct_*`) | read |
| `cd=8,p1=W` | `cmd=8 ok` | output limit `pl` (W); 0 stops feeding in |
| `cd=10` | `cmd=10 ok` | factory reset: reboots (a watchdog reset) with `pl` back to 800 and `wf` 0 |
| `cd=11,p1=0/1/2` | `cmd=11 ok` | mode `mpt_m`: 0 default, 1 B2500 boost, 2 reverse-current protection (no output without a meter) |
| `cd=12` | `log1=…` to `log36=…` in four messages | the event log, seven fields per entry (`-1` empty) |
| `cd=13` | none | reboot; settings stay |
| `cd=22,p1=1/0` | `cmd=22 ok` | grid-connection ban `gc`: 1 opens the relay (`rel_s=0`, `pv*_s=0`, `err_t=1062`) |
| `cd=23` | `ct_f:…,ct_t:…,ct_mac:…,ct_c:…,ct_r:…,ct_p:…` | the CT meter settings |
| `cd=24,p1=1/0` | `cmd=24 ok` | sets `ht` (meaning not known) |
| `cd=26` | `ip:…,gate:…,mask:…,dns:…` | the network settings |

Everything else up to `cd=120` changes nothing visible. The meanings come
from the emulator only; `ht`, `wf` and the log fields want a real device to
confirm.

```bash
python tools/command_sweep.py HMI.bin --cd 0-40 --jobs 4 > sweep.jsonl
python tools/command_sweep.py HMI.bin --payload "cd=8,p1=300;cd=13"   # a sequence in one fork
python tools/command_sweep.py --render sweep.jsonl
```

## Supported firmware

`marsemu profiles` lists the board profiles; the right one is detected from the
image. Application-only OTA images are placed at their link address and
started the way the bootloader would; full images run the bootloader first.

| Profile | Devices | MCU | FC41D UART | Status |
|---|---|---|---|---|
| `b2500-v1` | B2500 v1 (HMB, V121–V144) | N32G452 | USART1 | reaches MQTT; whole device |
| `b2500-v2` | B2500 v2 old layout (HMA V119–V220, V221.2–V221.7, V241–V255; HMJ V100) | N32G452 | USART1 | reaches MQTT; whole device |
| `b2500-v3` | B2500 v2 new layout (HMA V222+, HMJ V104+) | N32G452 | USART1 | reaches MQTT; whole device (V221.1 and HMJ V101 replace the bootloader and then [wait for an update](#firmware-updates-over-bluetooth)) |
| `venus` | Venus C/E (HMG) control | STM32G474 | LPUART1 | reaches MQTT (~40 s for V153+, ~80–95 s before); whole device V154 |
| `venus3` | Venus E 3.0 / A / D control | N32G457 | UART6 | reaches MQTT; whole device |
| `jupiter` | Jupiter C/E (HMM/HMN), C Plus (JPLS-8H) | N32G45x | USART1 | reaches MQTT; whole device |
| `venus-mini` | Venus E Mini (VNSEMINI) control, 301 and 309 | N32G45x | USART2 | reaches MQTT; whole device |
| `ct00x` | CT002/CT003 (HME) | STM32F0-class | USART1 | reaches MQTT (the module claims the factory certificates) |
| `hmi` | Saturn M microinverter (HMI-1/2/5/6/9/350/500), 132 | TMS320F28035 (C28x + CLA) | SCI-A | reaches MQTT (~22 s); whole device |
| `aux` | BMS and other MCUs without an FC41D (N32) | – | – | boot; the Venus BMSes run fully with their front-end models |
| `mppt` | MPPT board of the Venus D (102.5, 104) and Jupiter C Plus (213, 217) | TMS320F28035 (C28x + CLA) | – (eCAN-A) | whole board: tracks the strings, answers the control (about 0.9× real time) |
| `aux-g4` | STM32G474 inverter boards (Venus D/E 3.0/E Mini "micro") | – | – | boot; the Venus D/E 3.0 ones answer the control's CAN commands; and run their whole board on `MicroPlant` (about 0.25× real time), the Mini's (270/276) and its DC/DC's (DCDC 269) on `miniboards` (0.1–0.2×) |

The FC41D's own firmware runs too ([`--fc41d-firmware`](interfaces.md#the-wi-fi-modules-own-firmware)):
202409090159, 202501211626, 202506141125, 202506241541, 202512040635,
202512040647 and 202512040649 (0647 in a signed package).

Per-image results are in [`STATUS.md`](STATUS.md), generated by
`tools/survey.py`.

## What is modelled, and how well

| Part | Source of truth | Confidence |
|---|---|---|
| Steering, phase detection, limits, schedules, MQTT/BLE | real control firmware | exact |
| SOC, current limits, protections, MOSFETs (Venus) | real BMS firmware, measuring the pack model | exact given the cell model |
| Battery front ends (KA495XX, SH36735, SH367309) | protocols from RE notes and disassembly, scaling measured against the firmware | high |
| SH367309's own protections, EEPROM, watchdog and low-power states (B2500) | its public datasheet (preliminary V0.9A), checked against the thresholds HMJ-2 110 and 116 write; no real trip was compared | medium–high |
| Venus inverter CAN protocols | captured from Micro v119/v116 in the emulator, RE notes | high |
| Venus D MPPT, Venus A inverter + MPPT, Jupiter inverter/MPPT/BMS (models, without the firmware) | the control firmware's parsers and senders | medium–high |
| MPPT board ADC mapping and scales, CAN set-up | the firmware's console (`adcshow`, `canshow`) with each channel fed its own value | high |
| MPPT boost stages (averaged, input-capacitor lag, efficiency) | estimates; the firmware's own tracker and loops close the loop | **calibrate against a real device** |
| Venus D and E 3.0 inverter board: ADC channels and scaling, PWM, relays, CAN routing | the firmware's register set-up (traced), its conversion code, its closed-loop behaviour ([`venusd-micro.md`](venusd-micro.md)) | high |
| Venus D and E 3.0 inverter board: filter, bus, LLC tank, losses | estimates; the firmware's own loops close the loop | **calibrate against a real device** |
| Venus E Mini inverter: protocol, regulator, modes, limits | the control's request builders and reply handlers; the regulator and the limits from the Micro 270 image | high (protocol, regulator, limits); the fault bits in `e1`..`e6` are not mapped |
| Venus E Mini DC/DC (model, without the firmware) | the control's reply handler and battery management, including what it commands (on/off, charge and discharge permission and limits; units checked by their use) | medium–high |
| Venus E Mini inverter and DC/DC boards: ADC channels and scaling, PWM, relays, lines between the boards | the firmware's register set-up, its readings for swept inputs, its closed-loop behaviour ([`venusmini-boards.md`](venusmini-boards.md)) | high |
| Venus E Mini inverter and DC/DC boards: converter ratio, resistances, filter, bus | estimates | **calibrate against a real device** |
| Venus C/E power stage | the control firmware's ADC scaling and PWM mapping; component values estimated | medium |
| B2500 ADC/PWM/DAC/GPIO mapping, settings record, SOC | disassembly, checked against the firmware's `cd=1` reports | high |
| HMI ADC/ePWM/eCAP/GPIO mapping, grid scaling, grid-connect sequence, boot ROM IQmath tables | disassembly and the C2000 manuals, checked against the firmware's `cd=1` reports (230.0 V, 50.00 Hz) | high |
| HMI flyback power stage (DCM model, inductance, input capacitance, efficiency) | estimates; the firmware's own MPPT closes the loop | **calibrate against a real device** |
| FC41D with its own firmware (`--fc41d-firmware`) | the module's real firmware; its chip from the Beken SDK's drivers and the firmware's register traffic | exact (AT behaviour); radio, access point and servers are idealised |
| Settings memories (Venus I2C EEPROM, Venus E Mini SPI flash), the Mini's module power switch (PA1) | the firmware's bus transactions and drivers, checked by restarting with `cd=28` / `cd=61,rst=1` | high (behaviour); the exact parts are not known. An I2C EEPROM answers nobody for 4 ms after a write (a guess; datasheets allow 5 ms): the Venus control boards and the HMI wait 5 ms or longer, the Venus D and A BMS ask until it answers |
| Power dynamics (grid-connect delay, slew, filters, losses, converter dynamics) | estimates | **calibrate against a real device** |
| B2500 PV pass-through (`direct_pv`) | pins and conditions from the disassembly of HMA-1 230 and 232; wiring and sensors inferred from what the firmware checks | medium |
| Microinverter MPP tracking on the B2500 outputs | generic sweep + perturb-and-observe | medium |
| Bus behind open BMS MOSFETs (Venus, Jupiter C Plus) | basic circuit; capacitance and limits estimated | medium |
| Cells (LFP OCV curve, resistance, thermal) | generic LFP data; the Venus E Mini's OCV from its control's SOC tables, plus an estimated rise at the end of charge; voltages beyond 0 and 100 % are estimates | medium |
