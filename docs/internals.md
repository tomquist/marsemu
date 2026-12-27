# How marsemu works

The emulator under the device models: the CPU core and exceptions, the
peripheral models, the FC41D Wi‑Fi/BLE module and what the network looks like
from the firmware's side.

## CPU and exceptions

Unicorn provides QEMU's Cortex-M4 core but none of the system devices, so the
NVIC/SCB/SysTick/DWT/ITM live in `core/nvic.py` and exception entry and return
in `core/machine.py`: basic and FPU frames, MSP/PSP, EXC_RETURN, tail-chaining,
priorities with PRIGROUP/BASEPRI/PRIMASK, SVC, faults. FreeRTOS, CMSIS-RTOS2,
uC/OS-III (Venus E Mini) and bare-metal loops run unmodified. Details that matter:

* **Preemption is immediate.** `PENDSVSET`, setting an interrupt pending
  (`ISPR`, `STIR`) or unmasking BASEPRI/PRIMASK enters the pending
  handler before the next instruction, or FreeRTOS corrupts its lists. Such
  writes stop emulation right after the store, and `msr basepri/primask`/`cpsie i`
  are Unicorn exits (free until hit).
* **Virtual time is exact.** Time is executed instructions × CPI (2 by default,
  1 on the Venus E 3.0/A/D control, as on its cached flash). `core/ucount.py`
  finds Unicorn's instruction counter with a self-calibrating probe. WFI and the
  FreeRTOS or uC/OS-III idle loop (`analysis/idle.py`) fast-forward to the next event, which
  makes mostly idle firmware 3–6× faster. So do delay loops that only reload
  the watchdog while they wait for a tick counter in RAM (the B2500's
  `delay_ms()`): such a loop can only end after an interrupt, and a watchdog
  that expires while the CPU sleeps there counts as reloaded. Loops that poll a
  peripheral are left alone.
* **FPU state survives nesting.** Exception return restores CONTROL.FPCA from
  EXC_RETURN, as the hardware does; otherwise a handler preempted inside FP
  code loses its condition flags.

* **Crashes end like on the chip.** A fault while HardFault is active, or with no
  usable handler or stack, locks the core up: it executes nothing, time goes on,
  and a running IWDG resets the chip. Without one nothing would ever change, so
  the run ends and says so. BKPT is a HardFault unless GDB is attached. Lock-up,
  BKPT escalation and the CFSR/HFSR bits are written from memory of the ARMv7-M
  manual, not checked against hardware; the DebugMonitor exception and the
  BusFault/MemManage bits of CFSR are not modelled. The C2000 devices have no
  lock-up state: a halted C28x ends the run even with its watchdog running.

## Peripherals

Behavioural models (`periph/n32g45x.py`, `periph/stm32.py`, `periph/hrtim.py`)
implement what firmware observes: ready flags, level-triggered interrupts, UART
byte timing with IDLE detection and DMA, DMA routed by peripheral address,
timers with input capture and compare matches (a counter that can be read, written
and stopped at any time; flags and interrupts at the compare value, in channel
order; prescaler and preloaded values taken over at the update; always counting
up, no slave modes; on the N32G45x counting at their APB clock, doubled
when the APB is divided, as on the chip; the UARTs' baud rates follow the same
APB clocks), timer-triggered ADC sequences (HRTIM too on the STM32G4), I2C state
machines with pluggable slaves (a transfer costs its bus time), CAN/FDCAN,
CORDIC, flash with persistence, IWDG resets, an RTC on virtual time with alarms and wake-up timer (24-hour
format only; the alarms' mask bits and init mode from memory of the STM32
manuals, sub-second alarms not modelled). After a
watchdog or software reset the RCC's status register shows the cause next to
the pin flag, and no power-on (bit positions and the pin flag from memory of the
STM32 manuals); the B2500 HMJ-2 checks its watchdog flag at every start.
The backup domain (LSE and RTC settings, the backup registers) survives such a
reset and is cleared by BDSFTRST, except for the calendar, which runs on: the
Venus controls set the RTC up only when their backup register is empty. Register
names come from the vendor SVD files (`data/*.json`) and show up in traces.

How exact the DMA, the ADC and the serial blocks are:

* **DMA to a peripheral**: the model on the other end gets a transfer's bytes at
  its start (circular channels: half a buffer at a time), and the half and
  complete flags come after the bus time. The remaining count reads 0 from the
  start, in circular mode its value at the start of the current half. Peripherals that report
  no bus time complete at once; circular transfers to them are paced at an
  assumed 10 µs per item. On the N32G45x the complete flag of a transfer to a serial
  block comes two frames before its last one has left (not in circular mode, where
  that is not modelled), as the last item then waits in the data register.
* **DMA on the N32G45x**: registers are locked while the channel is on, the end of a
  transfer switches it off, item sizes and increments count (PINC on a peripheral's
  data register is only reported), memory-to-memory transfers take an assumed
  4 cycles per item. A channel answers the requests of its line in the manual's
  table, or what CHSELx selects; others are only logged outside strict mode.
  Transfers paced by a timer, the DAC, SDIO or QSPI, and those with another register than the
  data register of an ADC or a serial block, do not happen: they are logged in `unmodelled()`.
* **SPI**: 8-bit frames as a master. A receive DMA channel gets what the
  transmit side clocks in, at the end of each pass, at the rate `CTRL1.BR`
  gives; transmit DMA waits for its request bit. BUSY (N32G45x) is set while the DMA
  sends. Frames the CPU writes to the data register take no time.
* **UART transmit**: a byte takes its time on the line and arrives at the other end
  when its frame ends. TXE is set while the data register (the 8-byte FIFO of the newer
  STM32 USARTs in FIFO mode) has room, TC once the line is quiet; on the N32G45x a write
  clears TC only after a read of the status that showed it, and word length, parity and stop
  bits count for the length of a frame (parity itself is not computed). With DMA the other
  end gets the block when its last byte has left; a stopped channel still sends the
  byte it is at. A loop outside interrupt handlers that does nothing but wait for the
  byte the CPU wrote to leave runs only a few times: the CPU sleeps until then or until
  an interrupt, and a register that the loop counts down to a time-out gets what the
  skipped turns would have taken off.
* **UART receive**: bytes arrive at the baud rate, but one that finds the
  previous byte unread waits (as with flow control) instead of being lost, and so do
  bytes that arrive while the receiver is off. `uart.rx_overruns` counts the
  bytes that found the previous one unread, where a real unit would have lost data.
  `uart.strict_rx = True` loses them and sets ORE; on the N32G45x that and IDLE are cleared by a read of
  the status, then of the data;
  bytes for a switched-off receiver still wait. With the FIFO mode of the newer
  STM32 USARTs on, bytes always wait and aren't counted, as the 8-byte FIFO is
  not modelled.
* **DAC** (N32G45x): the output (DATOx) follows the holding registers, or with a trigger enabled
  the software trigger; hardware triggers (taken as immediate), noise and triangle wave are not modelled.
* **ADC**: on the STM32s a sequence converts at once, and a continuous one is refreshed every
  millisecond. On the N32G45x a conversion takes the time that the sampling times, the
  resolution and the ADC clock give; its samples are taken at the start of the sequence and
  all results (with one ENDCA) come at its end. A continuous sequence shorter than 1 ms (strict
  mode: 0.1 ms) is delivered several at a time to the DMA, so its interrupts come once
  in that time; without DMA it keeps its pace as long as the results are read. Power-up
  (10 µs) and calibration take their time too. The end-of-conversion, injected and analog
  watchdog interrupts work, and a group can be triggered by a timer's update
  (TRGO in mode "update") or compare match; the trigger numbers are those of the
  vendor's `n32g45x_adc.h`, that a compare trigger comes at the match is from
  memory. EXTI and remapped triggers (logged), the other TRGO modes, and
  discontinuous, automatic injected and dual mode (in `unmodelled()`) are not
  modelled. As the manual does not say: a start during a conversion is lost (assumed), and
  without scan mode the first channel of the sequence converts (shipped firmware relies on it).
  The STM32 ADCs raise no interrupts and have no watchdog; the G4's
  are triggered by a timer's TRGO or the HRTIM.

Anything not modelled is a plain register file. Busy-wait loops on such
registers are broken automatically (after 200 identical reads without a write
the value is returned inverted once and logged).

`machine.bus.unmodelled()` lists what a firmware used of that: registers of blocks
without a model, registers whose value was made up to end a wait loop, and unmapped
memory, each with the first `pc` and time; `--report-unmodelled` (or `-v`) prints it
at exit. It covers blocks without a model only: a register that a *modelled* block
ignores or implements in part does not show up, so an empty list does not prove
that everything the firmware relies on is there. Registers of a plain block that a
board model reads (`handled`) are left out, as are
accesses by DMA and debuggers.

### Flash operations

Programming and erasing the MCU's flash takes the datasheet's typical time (N32G452:
0.112 ms for 32 bits, 2 ms for a page of 2 KB; STM32G474: 0.0817 ms for 64 bits, 22 ms;
STM32F030: 0.0535 ms for 16 bits, 30 ms), with `--worn-flash` the longest (N32: 0.225 and
20 ms). Meanwhile the CPU stands still if its code is in that flash (on the G4: in
that bank): no interrupt is served, while DMA, timers and the serial ports go on, so
bytes that nobody fetches can be lost (`--strict`). Code in RAM runs on and sees the
busy flag; its reads of the flash are not held up (only running from it is), and
DMA from the flash is not either. A reset ends an operation as if it were complete.
A wrong key locks the flash until the next reset. `FLASH.wear` counts the erases of
each page. `machine.power_cut(seed)` leaves the operation under way half done; save
the flash and start again on it to see whether a firmware survives that.

### Strict mode

By default marsemu lets a firmware get as far as possible, so one can run here and
fail on the device. `--strict` (`Emulator(..., strict=True)`, N32G45x boards) refuses
what the chip refuses and lists it (`machine.violations()`; on the command line at
exit, with exit code 3; a whole device with a halted MCU still exits with 1):

* *memory*: an access or a jump to where nothing is mapped is a bus error (BusFault or
  HardFault), also for DMA (transfer error) and for the stack frame of an interrupt;
  the SRAM has the size of the part instead of at least 256 KB, and it starts with
  random content (`--strict-seed N` for another one); system memory is read-only.
* *faults*: every fault of the CPU is listed, also one the firmware recovers from.
* *flash*: a store or an erase while locked, a store without the program bit or to a
  location that is not erased is dropped and sets the error flags; a store of another
  size than the flash programs (32 bits on the N32) is a bus error; so is none of this
  allowed with the internal oscillator off, or the controller written while it is busy.
* *clocks*: a peripheral whose clock is off in the RCC ignores writes and reads as 0; a
  rising reset bit resets it (it is not held in reset). The access itself is only a note and does not
  change the exit code, as shipped firmware makes some.
* *serial ports*: sending needs the transmitter on, and until the last byte has left; a
  baud rate that is 3.33 % (3.75 % with a whole divider) or more off the module's 115200 or the
  extension packs' 9600, 9 data bits or parity towards them, and a divider below 1 give garbage;
  a baud rate changed while the port is on is a note; bytes nobody reads
  in time are lost (`strict_rx`; only a note while a flash operation holds the CPU,
  as shipped firmware loses some then), and so are those that arrive while the receiver is off.
* *dma*: a channel moves nothing for a request that does not reach it, or while the
  UART's transmit requests are off; writes to a channel that is on are dropped (always on
  the N32G45x, listed here). Notes: a channel enabled again without a disable after
  its transfer, and flags cleared with the global bit alone, as the manual is brief or unclear there.
* *adc*: a software start needs its trigger selected and enabled, the ADC clock must run and be at
  most 80 MHz (above 72 MHz is a note), the timing clock 1 MHz (a note with the external
  crystal, taken as 8 MHz), the internal channels their enable bits; a calibration during a continuous
  conversion never ends. Notes: a start or calibration before the ADC is ready, a start during a
  conversion, a sequence without scan mode, a scan ended by the watchdog's interrupt.
* *dac*: a software trigger while another one is selected.
* *unmodelled*: a wait loop ended only because marsemu made up a register's value; an
  address at which it knows no peripheral is a note.
* *power stage* (B2500): an enable pin counts only as an output of the port, and
  a PV converter only while the timer that makes its references runs with its
  channels and outputs on.

An empty list is no proof that a firmware works on a device. Not covered: the time
instructions take, alignment and
division faults, DMA to a peripheral without a clock, the clocks and set-up of the external memory
and the QSPI window, pin multiplexing, timer modes, the clock tree, the
front end's EEPROM, the format of what a UART receives (parity, framing and noise errors), a UART's
transmit requests switched off during a block, the idle frame it sends when its transmitter goes on, and
everything the plant models simplify. On
a whole device with several MCUs only the control board is strict.

## TI C2000 (Saturn M microinverter, MPPT board)

The HMI and the MPPT board of the Venus D and Jupiter C Plus run on a
TMS320F28035, not a Cortex-M, and Unicorn has no C28x, so `c28x/` is an
emulator of its own:

* **CPU** (`c28x/isa.py`, `semantics.py`, `cpu.py`): a table-driven decoder
  of the C28x instruction set (objmode 1; ~340 forms) whose entries compile to
  Python closures: loc16/loc32 addressing, ST0/ST1 flags with the manual's
  infinite-precision compares, RPT, the 64-bit IQmath helpers
  (MAXL/MINL/MAXCUL/MINCUL, ASR64, QMPYL), LCR/LRETR, interrupts with the
  hardware's context save and IRET.
* **CLA** (`c28x/cla.py`): the floating-point coprocessor's task interpreter
  with its pipeline: three delay slots after a branch, flags taken from four
  instructions back, MAR loads that land three instructions late.
* **Native accelerator** (`c28x/_c28x.c`, optional): the same instructions
  and the CLA in C, built by `pip install` when a compiler is there. The
  Python decoder stays the source of truth; the C core runs what it decoded and
  falls back to the Python closure for anything not ported. Tests run every
  instruction case on both and compare. Without it the HMI still runs, many
  times slower.
* **F2803x** (`c28x/f2803x*.py`): PIE, CPU timers, GPIO, the ADC with its
  SOC/trigger/EOC/ADCINT rules, ePWM (counters computed, not stepped; shadow
  loads at the boundaries the firmware selects), eCAP, SCI, LIN, I2C, eCAN
  (32 mailboxes, acceptance masks, overwrite protection, both byte orders,
  the mailbox interrupts; connected to the co-simulation's CAN bus like the
  Cortex-M CAN controllers), the watchdog. The boot ROM's IQmath tables
  (`c28x/iqmath.py`) are computed from their definitions: the IQmath code in
  the application divides and takes square roots with seeds and limits from
  them. TI's OTP calibration routines are stubs that return what the device
  would.
* **Native peripherals** (`c28x/_f2803x.h`, `f2803x_native.py`): the control
  loops of the C2000 firmware run at 50–100 kHz, and every period an ePWM
  starts the ADC, the end of conversion interrupts the CPU and starts a CLA
  task, and both write the ePWM compare and trip-zone registers. With the
  accelerator, the PIE, ePWM1–7, the ADC and the CLA's task dispatch run in
  the core, a line-by-line port of the Python models; their timed events run
  in the core's loop, and the Python objects become facades with the same
  interface (`duty()`, `cmpa`, `adc.source`, `pie.counts`). The board models
  hand over all analog inputs of a conversion batch at once
  (`source.batch(mask)`). Registers a model declares `cacheable` (no side
  effect, no dependence on time, e.g. the LIN status the firmware polls) are
  read once until the core next calls into Python. Tests run the same
  register scripts on both and compare, and the MPPT and HMI firmware
  execute the same instructions either way. `MARSEMU_PY_PERIPHERALS=1` keeps
  the Python models. The MPPT board runs about 5× faster this way, the HMI
  about 2× (its board model is most of the rest).
* **Polling loops** (`spin_at` in `_c28x.c`): main loops that poll and find
  nothing to do are skipped to the next event. The core records one pass of
  a loop from a backward branch target back to it: the RAM words it read
  before writing them and the words it wrote (free stack above the SP it
  started with aside), and whether it did anything else (I/O other than
  cached reads, a Python call, an interrupt). A pass that ends with the
  registers it started with and changed nothing proves that from there, with
  those registers and those words unchanged, the code runs the same pass
  again; every RAM word carries the time of its last change, so the proof is
  checked again at each arrival, also after an interrupt whose handler left
  those words alone. The only difference is that the next event is then
  taken at its exact cycle rather than at the next instruction boundary, so
  the comparisons with the Python models run with `MARSEMU_NO_SPIN_SKIP=1`.
  The MPPT firmware executes about 40% fewer instructions this way.
* **Event timing**: an event scheduled while the CPU runs a slice (an ADC
  conversion a register write forces, a UART byte) ends the slice at its
  time, so it is not taken late.

`machine.py` runs it all on the same event clock as the Cortex-M machines;
delay loops the firmware spins in (`RPT #n || NOP` with a counter) are slept
through.

## FC41D

`fc41d/module.py` parses the AT stream incrementally, including binary and
length-prefixed payloads (`AT+QISEND`, `AT+QMTPUB`, `AT+QBLEGATTSNTFY`,
`AT+QSSLCERT` uploads), and answers in the format the firmware parsers expect:
system, Wi‑Fi, BLE (GATT, advertising, notifications), SSL, MQTT, HTTP,
sockets and Hame's `AT+HMIOPEN`.

Two details only show up after minutes of running. The Hame module answers
`AT+QGETWIFISTATE` as `ssid=…,bssid=…,rssi=…,channel=…`, not in the manual's
positional form; and the `+QHTTPGET`/`+QHTTPPOST` result comes a network round
trip after `OK`. Either one wrong, and a B2500 loses its CT meter. An incoming
MQTT message (`+QMTRECV`) waits until a command's reply has left the UART, as
on the module: glued to the reply, the firmwares drop it. Datagrams wait in the
same way. The gap (6 ms) and the reply times of the slow commands
(`Fc41d.SLOW_REPLIES`, e.g. 36 ms for a publish) were measured with the module's own
firmware on the emulated chip, not on a device. The network's response times are
always the same unless `--latency-seed N` (`Emulator(latency_seed=N)`) varies them at
random (the HTTP results and the built-in meter's answers; with `--fc41d-firmware` only
the latter); when a firmware is sensitive to timing, try several. The offline
cloud answers what [Marsrelay](https://github.com/tomquist/marsrelay) answers.

The CT00x meters do not upload certificates: theirs are loaded into the module
at the factory, and the meter compares the whole `AT+QSSLCERT?` reply with what
it expects (with or without checksums, depending on the module build). The
`ct00x` profile has the module claim them; real ones exist only on the devices,
so `--mqtt cloud` cannot work for a meter.

### Its own firmware (`bk7231n/`, `fc41d/firmware.py`)

`Fc41dFirmware` takes the model's place and runs the module's unmodified
firmware. `bk7231n/` is the chip: an ARM968E-S on Unicorn (`machine.py`), its
peripherals (`soc.py`), the Wi-Fi MAC (`wifi.py`) and the BLE core (`ble.py`),
both at register, descriptor and frame level. Around it are the package format
(`rbl.py`), a WPA2 access point (`wifi_ap.py`), a small IP network with DHCP,
DNS, TCP and UDP (`lan.py`), the servers' ends of TLS, MQTT and HTTP
(`services.py`) and, inside `ble.py`, a phone.

* **Two clocks.** Every virtual millisecond of the MCU, the module's CPU is run
  up to the same time. Bytes from the module reach the MCU one millisecond
  later, all by the same amount, so the gaps between them stay as sent.
* **Time** is counted per basic block by a small C callback (`_blocks.c`,
  optional like the C2000 accelerator; without it, by Unicorn's slower instruction
  count): two cycles per 32-bit word of code.
* **Connections** end in marsemu and go on through the same `Network` as the
  model's. The server certificate is made for the host the module asks for and
  signed with a key that is part of marsemu; the module's firmware does not
  check who issued it.
* **The conversation is only listened to**: sessions, sockets, certificates and
  events are read off the AT traffic, so scripts and the dashboard see the
  same object either way.
* **Flash** holds what a factory-fresh module has, the two MAC addresses. The
  Wi-Fi network, and the certificates a CT00x's module has from the factory,
  are stored with AT commands before the MCU starts. The meters'
  certificates are unknown, so stand-ins with the same checksums take their place.
* **The bootloader** is not in the packages; the one thing it does that matters,
  installing a downloaded package at the next start, is modelled.
* **Bus errors**: the CPU sees none. Reads of nothing give 0, writes to nothing
  or to the flash are lost; one firmware stops a timer through a null
  pointer after every HTTP answer and relies on this.
* **Not modelled**: packet loss, BLE pairing, the module as BLE central,
  Wi-Fi sleep and deep sleep, the module's own access point.

## Network backends (`fc41d/net.py`)

| | default | alternatives |
|---|---|---|
| MQTT | `offline`: sessions connect, publishes are recorded, messages injected | `broker` (redirect to one broker), `cloud` (vendor's host + firmware certificates; needs `--confirm-own-device`) |
| HTTP | `offline`: stand-in for the Hamedata endpoints (time handshake etc.), 404 otherwise, `--http-rule` overrides | `real` (the vendor's servers; needs `--confirm-own-device`) |
| Sockets | `offline`: clients fail, listeners and UDP services accept | `real` (listeners bind on the host at `port + --listen-offset`) |

## Limits

* The N32 ROM (ISP loader, crypto library) is not emulated; the profiles seed
  the factory records so firmware never needs it.
* The CH395 Ethernet controller is modelled for the Venus D only (`ch395=True`,
  see [interfaces](interfaces.md)); elsewhere such builds only see a register file.
* Flash operations that the chip refuses (from memory of the STM32 manuals) are
  carried out, with one warning each in the log: a store or an erase while the
  flash is locked, a store without the program bit, or over a cell that was not
  erased (a wild pointer, usually).
* GDB single-steps in thread context; exceptions taken while stopped are
  delivered on the next continue.

## Repository layout

```text
marsemu/
  core/       machine.py (CPU, exceptions, run loop) · nvic.py · bus.py · clock.py · ucount.py
  periph/     n32g45x.py · stm32.py · hrtim.py   (peripheral models + SoC builders)
              ka495xx.py · sh36735.py · sh367309.py (battery front ends) · i2c_gpio.py (bit-banged I2C)
  fc41d/      module.py (AT engine) · firmware.py (the module's own firmware) · net.py · mqtt.py · cloud.py
  bk7231n/    chip.py · machine.py (+ _blocks.c) · soc.py · wifi.py · ble.py · rbl.py · aes.py · wifi_ap.py · lan.py · services.py
  c28x/       isa.py · semantics.py · cpu.py · cla.py · machine.py · f2803x*.py · iqmath.py · _c28x.c (accelerator)
  analysis/   gdbstub.py · trace.py · idle.py · b2500.py
  plant/      cosim.py · canbus.py · remote.py   (multi-MCU co-simulation)
              venus3.py · venusd.py · venusa.py · venusce.py · venusmini.py · jupiter.py · b2500.py · hmi.py · battery.py
              micro.py · miniboards.py · mppt.py   (power boards that run their own firmware)
              venus3_cli.py (whole-device commands, CT meter, HTTP house) · hmi_cli.py
  modbus.py · uartbridge.py · b2500bus.py · extmodule.py (a real Wi-Fi module on a serial port)
  ui/        session.py (a device run for the dashboard) · server.py · addon.py · static/ (the page)
  profiles.py · emulator.py · cli.py
  data/       register maps generated from SVD files
ha_addon/     the Home Assistant add-on (config.yaml, Dockerfile)
docs/         ui · use-cases · devices · venusd-micro · venusmini-boards · interfaces · library (Python API) ·
              internals · STATUS (firmware survey)
tests/        unit tests · test_firmware.py (pytest -m firmware)
tools/        svd2json.py · survey.py · compare_astrameter.py
```
