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
* **Virtual time is counted.** Every instruction takes the cycles that the manuals give for it
  ([Instruction times](#instruction-times)), so the time is the same in every run and on every host. WFI and the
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
  BKPT escalation and the CFSR/HFSR bits follow the ARMv7-M manual and are
  not checked against hardware. A frame that finds no RAM is a bus fault of the entry
  (STKERR): its handler runs, and the core locks up when that handler uses the bad stack.
  The C2000 devices have no lock-up state: a halted C28x ends the run even with its watchdog running.
* **Faults** are taken as the ARMv7-M manual says: a fault whose handler is off in SHCSR or
  cannot preempt, and an SVC that cannot, become a HardFault (FORCED), or a lock-up with
  FAULTMASK set. In every mode: a jump to an even address, a vector or a stacked xPSR without
  the Thumb bit (INVSTATE), code in the peripheral and system regions (IACCVIOL), a bad exception
  return (INVPC, UNSTKERR), and, once the firmware turns them on in the CCR, the traps
  for divisions by zero and unaligned words and halfwords. `STKALIGN` and `FPCCR.ASPEN` count.
  What only strict mode refuses is [below](#strict-mode).
* **Instruction checks.** Unicorn runs an unaligned LDRD or a division by zero without a word.
  `core/_guard.c`, the C callback that also counts the cycles, looks at every instruction before it runs. It is
  optional like the C2000 accelerator: without it the instruction times, the two CCR
  traps and these checks of strict mode are missing (marsemu warns). Only code in the flash, the SRAM and
  its second address at 0x10000000 (CCM SRAM), and what is at address 0, is checked, not in external RAM. Unicorn cannot stop inside an IT block: a fault there
  is prepared by the hook, which keeps the registers, sends the block's loads and stores to an address without memory
  and takes the effect from its `MSR`s, and is taken with the registers put back, as if the block had stopped at the
  instruction. An access that a system register refuses to unprivileged code is taken back the same way.
* **Not modelled**: the MPU (no known image turns it on; strict mode lists it), imprecise bus faults (a store
  is always reported at its own instruction), `CCR.BFHFNMIGN`, DebugMonitor, writes to the active and pending bits of
  SHCSR, `SCR.SLEEPONEXIT`, `FPDSCR`, and access to the FPU for privileged code only (CPACR 0b01 counts as on).

### Instruction times

`core/_guard.c` gives each instruction the cycles of the tables in ARM's Cortex-M4 TRM (100166_0001_04, 3.3, 3.9
and 7.2) or Cortex-M0 TRM (DDI 0432C, 3.3), and adds what the memory behind it takes. Timers, buses and
everything else run on the same clock.

* **Operands**: register lists, taken and untaken branches, divisions, single loads and stores that follow a load
  (one cycle less), any that follow an instruction that computed their address (one more), unaligned loads, FPU results used at once,
  integer instructions during a VDIV or VSQRT, an instruction of an IT block whose condition does not hold (1).
* **Flash** (wait states, prefetch and caches as the firmware sets them in `FLASH_AC` or `FLASH_ACR`): the N32G45x reads
  16 bytes at once and has an instruction cache of 8 KB in four ways (its manual, 3.2); the STM32G4 reads 8 bytes, has an
  instruction cache of 32 and a data cache of 8 lines of 32 bytes and keeps the last line read for data (RM0440, 3.3.4);
  the STM32F070 reads 4 bytes and has a prefetch buffer of three words (RM0360, 3.2.1). What the prefetch brings does
  not go into a cache. Literals are data: on the N32 they wait for the flash each time.
* **RAM** has no wait states. Code in the SRAM at 0x20000000 is fetched over the system bus, which takes two cycles per word
  (M4 TRM, 2.3.1); at 0x10000000 it is not.
* **Peripherals on an APB**: a load waits for the next edge of that bus's clock, two of its cycles and, if the AHB is faster,
  one of the AHB's: what ST's AN2548 (5.1.2) gives as the least for the DMA. On the N32 it is two of the AHB's, which
  no manual says (see below). A store goes into the Cortex-M4's
  write buffer of one entry (3.5), and the next load or store waits for it, whichever memory it goes to (3.3.3), as does a DSB or DMB. A store to a bit-band alias is a
  read and a write on the bus (3.7.1).
* **Exceptions**: entry 12 cycles, return 10, from one to the next 6 (M4 TRM, 3.9.2); with lazy stacking off 29 and 27 when
  the FPU is in use. With it on, the first FPU instruction of the handler waits for the registers: 17 cycles, the difference of the
  two entries. Cortex-M0: entry 16.

What the manuals leave open, and what is taken for it:

* The N32's bridge to its APBs: nothing is documented. With ST's least value the B2500 HMJ-2 116 could never read its
  battery front end: it waits 3001 turns of a loop for a byte that takes 450 µs (20 kHz, 9 bits), and a turn of 20 cycles
  at 144 MHz makes 417 µs. Since real devices do read it, a turn takes at least 21.6 cycles. One more cycle per transfer makes it
  24, as it must be a multiple of the bus clock's 4. Only the sum follows from the firmware; that the cycle is spent in
  the bridge, and not by a longer refill of the pipeline (P below), is an assumption.
* A branch refills the pipeline in "1 to 3" cycles "depending on the alignment and width of the target" (P): 1 for
  branches to a label, 2 for `BX`, `BLX` and `MOV PC`, one more if the target is a 32-bit instruction that does not start at a
  word; 3 for a load of the PC and for TBB and TBH, as in 3.3.3. A taken branch to the very next instruction counts as not taken.
* A division takes "2 to 12" cycles: 2 and a third of a cycle per bit of the quotient, rounded up. An IT takes none
  behind a 16-bit instruction. `MSR` and `MRS` ("1 or 2"): 2; `CPS`: 1; `ISB`: 4.
* The Cortex-M0's multiplier takes 1 or 32 cycles, as the chip's maker chose. ST's manuals don't say: 1. The return from an exception
  (12) and the way to the next (6) are not in its TRM: assumed from the loads they consist of.
* The N32's manual gives no line size and no replacement for its cache: 16 bytes, the least recently used goes. Nor does it tell of a
  buffer for data. A device may be faster, most where a firmware loads many literals: with a buffer of one line the
  average of the B2500 HMA-1 232 falls from 2.6 to 2.2 cycles per instruction, with data in the cache like code to 1.9; for the
  HMJ-2, Venus 3 control and BMS images it is 2 to 8 % less.
  Cache ways locked with `FLASH_CAHR` are not modelled (no known image does that).
* A reset empties the caches; no manual says whether it does.
* Not modelled: external RAM and its controller's timing (its registers are in no manual; an instruction there takes two cycles,
  data none extra), the DMA's share of the buses, contention of a literal load with the fetch ("might add a cycle"),
  AHB peripherals' wait states.

Measured on shipped images, from 3 to 9 s after the start, without any device model attached: average cycles per instruction while the CPU is awake.

| Board | Image | Cycles per instruction | CPU awake |
|---|---|---|---|
| B2500 | HMA-1 232 | 2.4 | 100 % |
| B2500 | HMJ-2 116 | 1.5 | 100 % |
| Venus E 3.0 control | 151 | 1.5 | 12 % |
| Venus C/E control | 158 | 2.6 | 2 % |
| Venus E Mini control | 309 | 2.5 | 8 % |
| Jupiter C Plus control | 144 | 1.5 | 10 % |
| CT002, CT003 | 124, 122 | 2.3, 2.2 | 100 % |
| Venus E 3.0 BMS | 115 | 2.6 | 5 % |
| Venus C/E BMS | 216 | 2.7 | 6 % |
| Venus E 3.0 inverter board | 1210 | 2.9 | 3 % |
| Venus E Mini DC/DC, inverter board | 269, 276 | 2.0, 1.9 | 100 % |

Two loops of known length run as they should: `subs; bne` in 3 cycles per turn on the Cortex-M4 and 4 on the Cortex-M0. Nothing
has been compared with a real device.

`--cpu-speed 80` (`Emulator(..., cpu_speed=80)`) lets the CPU work at 80 % of this speed, its waits for the flash and
the APB included, while timers, UARTs and the other peripherals keep theirs (the whole-device commands: the control board only): it shows whether a firmware has time to spare, and how much depends on the numbers above.

`emu.machine.cpu_load()` tells how busy the CPU was ([library](library.md)). The counter DWT_CYCCNT shows the same time to the firmware.

A debugger's breakpoint or a stop from Python can count the instruction it stops at twice.

Without the C extension (no compiler at install time) every instruction takes the same time, an average of the board's known
images, and marsemu warns; `core/ucount.py` then counts them with Unicorn's own counter, which a self-calibrating probe finds.

## Peripherals

Behavioural models (`periph/n32g45x.py`, `periph/stm32.py`, `periph/hrtim.py`)
implement what firmware observes: ready flags, level-triggered interrupts, UART
byte timing with IDLE detection and DMA, DMA routed by peripheral address,
timers with input capture and compare matches (a counter that can be read, written
and stopped at any time; flags and interrupts at the compare value, in channel
order; prescaler and preloaded values taken over at the update; no slave modes;
on the N32G45x, after its manual, also down and centre-aligned counting, the
repetition counter, DMA requests and events by software, all at the APB clock, doubled
when the APB is divided; on the STM32 always counting up; the UARTs' baud rates follow the same
APB clocks), timer-triggered ADC sequences (HRTIM too on the STM32G4), I2C state
machines with pluggable slaves, CAN/FDCAN,
CORDIC, flash with persistence, IWDG resets, an RTC on virtual time with alarms and wake-up timer (24-hour
format only; sub-second alarms not modelled; on the STM32 the RTC keeps
time whatever the prescaler). The N32G45x's RTC
runs at the rate its clock source and prescaler give. After a
watchdog or software reset the RCC's status register shows the cause next to
the pin flag, and no power-on; the B2500 HMJ-2 checks its watchdog flag at every start.
The watchdog's first period counts from 0xFFF unless the firmware feeds it before
the start, and a new reload value counts from the next feed. It runs from the
low-speed oscillator, 40 kHz here, which may be anything from 30 to 60 kHz on an
N32G45x: `--lsi-hz 60000` (`Emulator(..., lsi_hz=60000)`) shows whether a firmware feeds
it often enough on a fast one, 30000 whether its RTC copes with a slow one. The STM32s' has a window
too: fed above `IWDG_WINR` it resets, and a write to that register feeds it. The window watchdog
counts PCLK1 / 4096 and the prescaler on all three chips.
The backup domain (LSE and RTC settings, the backup registers) survives such a
reset and is cleared by BDSFTRST, except for the calendar, which runs on: the
Venus controls set the RTC up only when their backup register is empty. Register
names come from the vendor SVD files (`data/*.json`) and show up in traces.

How exact the DMA, the ADC and the serial blocks are:

* **DMA to a peripheral** (other than the N32G45x's I2C, which fetches its items one at a time
  while the remaining count goes down): the model on the other end gets a transfer's bytes at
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
  table, or what CHSELx selects; outside strict mode the request of an ADC or a serial block is
  served on another channel too, with a warning. A timer's update and compare requests move
  an item each, to or from any register; for the data register of a serial block or ADC outside strict
  mode only if the timer's request is on before the channel is. Transfers paced by the DAC, SDIO
  or QSPI, and those with another register of an ADC or a serial block, do not happen: they
  are logged in `unmodelled()`, 0.1 s after the start if a timer could still ask for the items.
* **I2C** (N32G45x; the rules are those of its reference manual): a master with 7-bit
  addresses. Each start, stop and byte takes its time at the speed that `CLKCTRL` and the
  APB clock give, and raises its flags when it ends; two received bytes are held (`BSF`),
  a byte is acknowledged as `ACKEN` and `ACKPOS` say when it ends, and DMA moves a byte per
  event. A loop that only polls a status register sleeps until the bus is done; a time-out
  that it counts down in a register or in RAM near an address it holds gets what the skipped
  turns would have taken off. One that cannot be recognised
  doesn't run out. In default mode reads without any `ACKEN`, and data sent before the
  address flag was cleared, still work. Not modelled: slave mode, 10-bit addresses, PEC, SMBus,
  arbitration, bus errors, what a slave that was not given a NACK does to the bus, a stop that
  cuts off a byte still waiting in `DAT`, and whether `BUSY` really falls when the block is
  switched off (the manual is not clear).
* **I2C of the STM32s** (RM0440 39.4.9, RM0360): the same for the newer block. A bit lasts what `TIMINGR` gives at the
  kernel clock the RCC selects, plus two periods of it and the digital filter for each edge of SCL
  (the manual says two to three); the rise and fall times and the analog filter's delay, which belong to the board, are
  left out, so the bus is a little faster than on a device. `TXIS`, `RXNE`, `TC`, `TCR` and `STOPF` come
  when the byte or the stop is over, and SCL is held low until the firmware reacts. An address or byte that is not acknowledged sets
  `NACKF`, and the stop follows by itself. Not modelled: target mode, DMA (a note), 10-bit addresses (a note), SMBus,
  PEC, time-outs, arbitration, bus errors.
* **SPI**: a master with 8-bit frames, on the N32G45x also 16-bit ones (bit order: only the
  order of the two bytes). A receive DMA channel gets what the
  transmit side clocks in, at the end of each pass, at the rate `CTRL1.BR`
  gives; transmit DMA waits for its request bit; BUSY (N32G45x) is set while it sends. A frame the CPU writes to the
  data register takes no time, unless the previous answer is unread: then (N32G45x) it
  ends after its time, and if the answer is still unread it is lost and sets `OVER`.
  An unread frame is also the first that a receive DMA channel fetches.
  Not modelled: hardware NSS, receive-only and one-wire modes, CRC, slave mode.
* **UART transmit**: a byte takes its time on the line and arrives at the other end
  when its frame ends. TXE is set while the data register (the 8-byte FIFO of the newer
  STM32 USARTs in FIFO mode) has room, TC once the line is quiet; on the N32G45x a write
  clears TC only after a read of the status that showed it. Word length, parity and stop
  bits count for the length of a frame. With DMA the other
  end gets the block when its last byte has left; a stopped channel still sends the
  byte it is at. A loop outside interrupt handlers that does nothing but wait for the
  byte the CPU wrote to leave runs only a few times: the CPU sleeps until then or until
  an interrupt, and a register that the loop counts down to a time-out gets what the
  skipped turns would have taken off.
* **UART receive**: bytes arrive at the baud rate. One that finds the previous byte unread is lost and
  sets ORE, and so are, without an error, bytes that arrive while the receiver is off. With `--lenient` both wait
  instead (as with flow control); `uart.strict_rx = True` then loses the unread ones only. `uart.rx_overruns` counts the
  bytes that found the previous one unread. On the N32G45x ORE and IDLE are cleared by a read of
  the status, then of the data. In the FIFO mode of the newer STM32 USARTs nine bytes
  wait, eight in the FIFO and one in `RDR`, before one is lost; `RXFT` follows the threshold in `CR3`.
* **Errors of a UART**: towards a module or pack whose baud rate is known, strict mode works out bit by bit what each
  end receives when rate or format differ: the level in the middle of each of its bits, by the majority of three samples.
  A missing stop bit sets FE, a wrong parity PE, three samples that differ NE, each with its byte as it was sampled (on the newer
  USARTs once the byte is in `RDR`). So a small difference may pass without an error though strict mode lists it: the manual's
  limits are for the worst case. What the other end does with a character without a stop bit is not known; here it
  drops it. `uart.inject_break()` is a break from the other end, a zero with FE. A break the firmware asks for takes its time
  and goes nowhere (a note). Not modelled: the N32G45x's LIN mode, `DDRE` (DMA stops on an error), mute mode,
  auto baud rate, and the idle frame a transmitter sends first.
* **DAC** (N32G45x): the output (DATOx) follows the holding registers, or with a trigger enabled
  the software trigger; hardware triggers (taken as immediate), noise and triangle wave are not modelled.
* **ADC** (N32G45x): a conversion takes the time that the sampling times, the
  resolution and the ADC clock give; its samples are taken at the start of the sequence (in
  continuous mode, from the second delivery on, when the results come; a batch repeats one
  set of samples) and all results (with one ENDCA) come at its end. A continuous sequence shorter than 1 ms (strict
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
* **ADC of the STM32s** (RM0440 21.4, RM0360 12): a conversion takes its sampling time and the successive approximation of
  the resolution, times the oversampling ratio, and starts two to three ADC clocks after its trigger. Each channel is sampled when its
  conversion begins if an interrupt waits for conversions or nobody fetches the results by DMA; with DMA a
  sequence is sampled at its start and delivered at its end. A continuous sequence is delivered several at a time as on
  the N32G45x (not past the half or the end of a DMA buffer whose channel interrupts). A sequence whose DMA channel interrupts nobody is delivered together with that
  of another ADC that ends up to 5 µs later, which saves the emulator a stop in every switching period. `EOC`, `EOS`, `OVR`,
  the injected group's flags and the three analog watchdogs interrupt. After an overrun results are discarded until `OVR` is
  cleared, unless `OVRMOD` is set. A one-shot DMA transfer (`DMACFG` = 0) that is over freezes the data register until the
  channel is set up again; `ADSTART` stays set where the manual names no end for it but `ADSTP`. A trigger during a conversion is ignored, as RM0440 21.4.18 says; the strict
  mode notes it. During an injected group it waits. An injected start breaks off a regular conversion, which starts again afterwards. Discontinuous, automatic injected
  and delayed (`AUTDLY`) mode work. `EOSMP` comes with the result, not before it. Not modelled: dual mode, gain compensation,
  bulb and triggered sampling, oversampling with one trigger per conversion (notes), the queue of injected sequences (`JSQR`
  counts at once), `AUTDLY` with the automatic injected group (it does not wait for `JEOS`), and triggers other than a timer's TRGO or the HRTIM's first four; on the F0 no trigger but software.
* **HRTIM** (STM32G4, RM0440 chapter 28): the master and timers A to F count their periods, up or up and down; compare
  events, roll-overs (`RST` too) and the repetition counter raise their interrupts and ADC triggers at their time. A new period
  or compare value counts from the next period (without the preload it would count at once), and the plant models take the
  compare values as they are written, so up to a period earlier than the outputs would. Not modelled: the outputs' waveforms,
  resets of a counter by another timer but for the phase it starts with, captures, burst mode, the post-scaler of the ADC triggers and triggers 5 to 10.
* **Comparators, DAC and HRTIM faults** (STM32G4, after RM0440): COMP1 to 7 compare a pin that a
  board model drives with a DAC channel, with their hysteresis (the datasheet's typical 9 mV per step, at a
  VREF+ of 3.0 V), and pass edges on to EXTI and to the HRTIM's fault inputs and external events.
  An external event resets the outputs that name it, level or edge, for the rest of the switching period: on the inverter
  boards of the Venus D, E 3.0 and C/E that is the cycle-by-cycle limit of the bridge current. The plant models know the mean current of a
  period, not its ripple, so the mean is held at the threshold, and the real limit acts earlier. The firmware sets the thresholds; what the
  two pins measure is concluded from them (`plant/protection.py`).
  An HRTIM fault switches the outputs off that enable it and
  leaves them off until the firmware enables them again, which works only once the fault is over.
  Locked comparators and fault inputs keep their configuration until a reset.
  Not modelled: VREFINT and pins as the comparators' inverting input (strict mode notes it),
  blanking, the fault inputs' filters and pins, the DAC's hardware
  triggers and waves, the external events' filters, blanking windows and other effects (setting outputs, captures: notes), delays. No
  shipped image uses them, except the blanking of fault input 5 on the Venus E Mini's inverter, which does nothing as its
  window belongs to a timer that stands still.
* **Analog pins** read 0 in the input register on the STM32s, whatever drives them (RM0440 9.3.12).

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
STM32F070: 0.0535 ms for 16 bits, 30 ms), with `--worn-flash` the longest (N32: 0.225 and
20 ms). Meanwhile the CPU stands still if its code is in that flash (on the G4: in
that bank): no interrupt is served, while DMA, timers and the serial ports go on, so
bytes that nobody fetches can be lost (`--strict`). Code in RAM runs on and sees the
busy flag; its reads of the flash are not held up (only running from it is), and
DMA from the flash is not either. A reset ends an operation as if it were complete (the manual does not say what happens).
A wrong key locks the flash until the next reset. `FLASH.wear` counts the erases of
each page. `machine.power_cut(seed)` leaves the operation under way half done; save
the flash and start again on it to see whether a firmware survives that.

### Strict mode

marsemu refuses what the chip refuses, by default, on every board. `--lenient`
(`Emulator(..., strict=False)`) lets a firmware get as far as possible instead, so one can run here and
fail on the device. The list below is the N32G45x's; what differs on the STM32 is [after it](#strict-mode-on-the-stm32),
and the C2000 has [rules of its own](#strict-mode-of-the-c2000).
Strict mode lists what it refused (`machine.violations()`; on the command line at
exit, with exit code 3; a whole device with a halted MCU still exits with 1):

* *memory*: an access or a jump to where nothing is mapped is a bus error (BusFault or
  HardFault), also for DMA (transfer error) and for the stack frame of an interrupt;
  the SRAM has the size of the part instead of at least 256 KB, and it starts with
  random content (`--strict-seed N` for another one); system memory is read-only.
  With `--worn-flash` this shows a race in HMJ-2 110 and 116: the bootloader leaves its SysTick on, and when it
  interrupts the application before that has cleared its RAM, the handler uses a random index. With some seeds the
  firmware then stops in a HardFault 23 ms after power-on. Whether the timing on a device can fit is not known.
* *faults*: every fault of the CPU is listed, also one the firmware recovers from. Faults here only:
  LDM, STM, LDRD, STRD, VLDR, VSTR, LDREX and STREX at an address that is not a multiple of 4 (LDREXH, STREXH: 2),
  an FPU instruction while the CPACR leaves the FPU off, and system registers read or written by
  unprivileged code. An unaligned word or halfword of a peripheral is listed but done: the
  architecture leaves it undefined, and ARM's Cortex-M4 manual says that the bus splits it.
* *lazy stacking*: `FPCCR.LSPACT` is set from the entry of an exception with an FPU frame to the first
  FPU instruction, and without one the return does not load s0–s15 from the frame, so
  a context switch that forgets them mixes them up as on the chip. The registers are in the frame from the start, though.
* *flash*: a store or an erase while locked, a store without the program bit or to a
  location that is not erased is dropped and sets the error flags; a store of another
  size than the flash programs (32 bits on the N32) is a bus error, and a write to the
  controller while it is busy is dropped. Listed only: a program or an erase with the
  internal oscillator off, which the manual forbids without saying what happens.
* *clocks*: a peripheral whose clock is off in the RCC ignores writes and reads as 0. The
  access itself is only a note and does not change the exit code, as shipped firmware
  makes some. The same goes for a peripheral whose reset bit stays set, but that is listed.
  Oscillators and PLL take their time to start. Listed are: a switch to a clock that is
  off, a change to one in use, HCLK above 144, PCLK1 above 36 or PCLK2 above 72 MHz, and
  an HCLK that is not the 144 MHz marsemu always runs at, 0.25 s after the clocks were last
  right (the crystal is `Profile.hse_hz`, 8 MHz).
* *gpio*: configuring a pin that the port's lock register has frozen, and an output on a
  pin that `SW_JTAG_CFG` leaves to the debug port.
* *rtc*: the backup domain needs `PWR_CTRL.DBKP`; the RTC needs its keys and init mode, and
  stands still without a clock; it starts at 2000-01-01 instead of the host's date, and
  its interrupts need EXTI lines 17 and 20. Listed is a calendar that is read and 0.25 s later
  still has no clock, or seconds that are more than 3 % off.
* *watchdog*: prescaler and reload value need the key 0x5555 and the last write to be done.
* *power*: STANDBY, that is WFI or WFE with SLEEPDEEP and `PWR_CTRL.PDS` set (it only sleeps here).
* *serial ports*: sending needs the transmitter on, and until the last byte has left; a
  baud rate that is 3.33 % (3.75 % with a whole divider) or more off the module's 115200 or the
  extension packs' 9600, 9 data bits or parity towards them, and a divider below 1: what arrives is what the bits give;
  a baud rate changed while the port is on is a note; bytes nobody reads
  in time are lost (`strict_rx`; only a note while a flash operation holds the CPU, as
  shipped firmware loses some then), and so are those that arrive while the receiver is off.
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
* *I2C*: a disabled block (`EN`) ignores starts and data; there is no start with `CLKFREQ`
  outside 2 to 36 or too small a `CLKCTRL` (a `CLKFREQ` that is not the APB clock is a
  note); `CLKCTRL` and `TMRISE` can only be written while disabled; `STARTBF` needs its read
  of `STS1`, and data wait until `ADDRF` is cleared, else the bus stands still; a read that
  ends without a NACK is listed; an address where marsemu knows no device is not acknowledged (a note).
* *front end* (B2500, SH367309): its EEPROM (`afe.eeprom`) can only be written 10 ms after VPRO got its
  voltage (PA8 on the board), 35 ms after the write before; the FETs are open and the protections off
  as long as the voltage is on, and the new values work after the reset that follows. A byte is lost, and
  listed, if the voltage goes or a soft reset comes within 35 ms of its write. More than 100
  writes to a byte are listed. Listed and refused are a wrong checksum, a second value in a write, a RAM write within
  1 ms of the last one, writes to read-only registers, any access in the 250 ms after a reset (a note if the reset comes from VPRO going: many HMA and HMB
  builds do that once and go on without the answer), and
  a transfer that stands still for 25 ms; listed only are an SCL outside 10 to 100 kHz, a read without a
  register before it, and cells selected for balancing while the chip selects them itself. A note: HMJ-2
  110 and 116 set `DIS_PF` without VPRO at every start and never look at the result, so on a device
  the secondary over-voltage protection (3.90 V for 8 s) stays on.
* *clock chip* (B2500 v2, DS1302): a note when CE rises while SCLK is high, against the datasheet. The
  firmware does so after every read, see `Ds1302.gated` for what the model makes of it.
* *SPI*: no frame without `SPIEN` and `MSEL`; `SSMEN` without `SSEL` is a mode fault; the frame
  size (`DATFF`) can only change while disabled.
* *unmodelled*: a wait loop ended only because marsemu made up a register's value; an
  address at which it knows no peripheral is a note.
* *pins*: a peripheral's signal reaches the board only over a pin that is set up for it, and a GPIO that the board reads
  only as an output: [Pins](#pins-and-the-boards-wiring).
* *power stage* (B2500): an enable pin counts only as an output of the port, and
  a PV converter only while the timer that makes its references runs with its
  channels and outputs on, in a PWM mode at 1 kHz or more (assumed limit; the firmware uses 36 kHz) or forced to a level.
* *timers*: bits that `BKDT.LCKCFG` locks, and a channel's direction while it is on, keep
  their values, as does `LCKCFG` after the first write to `BKDT`; no switch to centre-aligned
  counting in a running timer. Input capture, a slave mode or a break input is a note: nothing drives them.

An empty list is no proof that a firmware works on a device. Not covered: the MPU, DMA to a peripheral without a clock,
the clocks and set-up of the external memory and the QSPI window, the
front end's open-wire detection and ship mode, what holds its CTL, CHGD, DSGD and ALARM pins on the
B2500's board, a slave that holds SDA low after
a transfer the MCU broke off, a UART's
transmit requests switched off during a block, the idle frame it sends when its transmitter goes on, and
everything the plant models simplify. On
a whole device the battery, inverter and DC/DC boards are as strict as the control board, and the list names the board
(`sim.violations()` once the device is closed), and what damaged the battery's cells ([devices](devices.md)); so is the
MPPT board, by [the C2000's rules](#strict-mode-of-the-c2000).

### Strict mode on the STM32

The Venus C/E control board, the inverter boards of the Venus D and E 3.0 and both power boards of the Venus E Mini
(STM32G4, RM0440), and the CT002 and CT003 (STM32F0, RM0360). Memory, faults, clocks, the RTC's keys, serial
ports and SPI follow the rules above; different are:

* *memory*: the G4 has 128 KB, the last 32 KB also as CCM SRAM at 0x10000000, which the DMA
  does not reach there; the F0 has 16 KB. `SYSCFG_CFGR1.MEM_MODE` of the F0 puts the SRAM at address 0 (always, not
  only in strict mode): its Cortex-M0 has no VTOR and finds its vectors there.
* *Cortex-M0*: any unaligned word or halfword access is a fault.
* *clocks*: the G4's limits are 150 MHz, 170 with the boost mode and 26 in the low voltage range (looked
  at again when the range or the wait states change), the F0's 48 MHz. The PLL's oscillator has limits, too, and the
  flash needs its wait states. HCLK has to be the 170 or 48 MHz marsemu runs at. Baud rates and timers follow the APB dividers and the clock selections in `RCC_CCIPR` and `CFGR3`.
* *flash*: the G4 programs doublewords: two word stores in turn, the first of which waits for the second.
  Other stores, an erase with old error flags and one with other modes on set the error flags; a wrong key is a bus error.
  The F0 programs halfwords. A store through a null pointer, which the flash at address 0 refuses, is a
  note: the CAN driver of the G4 firmwares makes one at each start.
  The one-time programmable area follows the same rules, but takes no second write to a doubleword, not even of 0.
* *serial ports*: baud rate, frame format, oversampling and FIFO mode change only while the port is off. Lost bytes are a
  note if they come before the firmware has turned on the receive interrupt or DMA, and it does so within 1 s: inverter
  board 276 of the Venus E Mini takes 0.76 s, with the DC/DC board already sending.
* *dma*: a channel gets the requests that DMAMUX (G4) or the fixed table with `SYSCFG_CFGR1` (F0) lead to it. All but
  its enable and interrupt bits stays as it is while it is on. A serial block or ADC served at the pace of a timer is a note.
* *adc*: the G4's needs its voltage regulator for 20 µs, then a clock of at most 60 MHz (F0: 14 MHz); it is ready, and its
  calibration ends, after the datasheet's times. Enabled without a calibration is a note,
  and so is an enable within 4 clocks of its end, which the chip drops: ST's HAL tries again until the ADC is ready.
  Listed is a change of the sequence or sample times during conversions.
* *I2C*: a start needs `PE`; `TIMINGR` is fixed while it is on and must not make more than 1 MHz.
* *SPI*: data written while it is off or a slave wait in the transmit FIFO (a note), and leave once `SPE` and `MSTR` are set;
  what does not fit is lost.
* *fdcan*: its set-up needs `INIT` and `CCE`, and no frame is sent during it; it needs a kernel clock.

Two things about the bootloader, which is not in the images, follow from what the firmwares do, and hold without strict
mode too. The control boards 146 to 148 of the Venus C/E print on USART1 and wait without a time-out for its flag, but never turn its
clock on: the bootloader must have left it on. And the place of the G4's bootloader has a vector table at least: the
inverter boards 115 and 116 of the Venus D print a string from a null pointer at each start, which would not end in erased flash.

Not covered here: the G4's timers beyond what the N32's rules say, write protection and
the option bytes' effects, the ECC, how the bit rate of the FDCAN fits the other nodes, the clock of the I2C against
its set-up and hold times, the SPI's receive FIFO (one frame here) and data packing, the
operational amplifiers, and what is [not modelled](#peripherals) of the comparators, the DAC and the HRTIM's faults.

### Pins and the boards' wiring

A UART, SPI, I2C, CAN, timer, HRTIM, ePWM or capture signal goes over the pin that the firmware connects it
to. `core/pins.py` works that out from the registers of the GPIO ports and the remapping, when one of them has
changed: a byte on its way only costs a look-up. In strict mode a signal without a pin is lost, and *pins* in
`violations()` names the signal, the pins it could have and the register that is in the way. With `--lenient`
all signals are connected, and what would be missing is only logged (`emu.pins`).

* **N32G45x** (reference manual, 7.2): the `AFIO_RMP_CFG` registers choose a block's pins (tables 7-12 to
  7-36), `PL_CFG` and `PH_CFG` what each pin is. An output needs an alternate function output, an input any
  mode but analog, where the input stage is off (7.2.1, table 7-2). An output mode on an input pin is a note
  if nothing drives against the signal (an alternate function or an open drain), and a violation with a
  push-pull general output. Exempt are the signals for which tables 7-43 to 7-48 allow it (SPI data lines, a
  UART's TX in half duplex, QSPI data). I2C with a push-pull output is a
  note. So are two blocks that drive the same pin. The five pins of the debug port (PA13 to PA15, PB3, PB4)
  belong to nothing else until `SW_JTAG_CFG` releases them. A remap value that the manual calls unused gives
  no pin. The manual contradicts itself in three places: for I2C2 and I2C3 fully remapped (the register's text
  swaps PA4/PA5 and PC4/PC5 between them) the table counts, which the datasheet confirms; QSPI on PF0 to PF5
  is accepted with both values given.
* **STM32G4 and STM32F0**: `MODER` and `AFRL`/`AFRH`, with the datasheets' tables (`data/pins_stm32.json`).
  Two pins with the same input signal are a note: the manual does not say which one counts. A timer's capture
  channel needs no pin if `TISEL` takes it from a comparator, and with `CCxS` = 2 it is the other channel's pin.
  `CR2.SWAP` exchanges a UART's RX and TX; that is a note, as no board is known to have its lines that way, and the
  emulated board is connected all the same.
* **C2000** (SPRUI10, 1.4): `GPAMUX1`, `GPAMUX2` and `GPBMUX1`; the eCAN needs `TXFUNC` and `RXFUNC`, too. An
  input with no pin, or with two, is not connected at all (table 1-59), so two pins are a violation here. The
  ADC and the comparators get their inputs whatever `AIOMUX1` says (figure 1-56), so that is not looked at.
  The TX and RX FUNC bits of the LIN are mentioned in the manual, but in no register description: not looked
  at. `GPAPUD` has its reset value and no effect.

What happens then, and when it is listed:

* A byte sent without a pin is a violation at once. A PWM output is one after 100 ms, as firmware may start
  the timer first and connect its pin last; the board sees a duty of 0 until then. An input is one 100 ms
  after something came in, or a note if its pin was set up meanwhile. A reset within that time ends the wait, and
  nothing is listed.
* SPI without a clock pin: the device sees nothing. Without MOSI it gets 0xFF, without MISO the MCU reads 0
  (both assumed: the manuals do not say what a block reads that no pin is connected to, or what the board does
  with an open line). Only the missing MISO is a note, not a violation: a master that just sends needs none, and its
  registers do not tell. With one data line (`BIDIRMODE`) that is MOSI, and a receive-only master needs no MOSI
  (table 7-45). The NSS pin is not looked at, as the boards select with a GPIO. Of the QSPI, NSS, CLK and IO0 have to
  be outputs; IO1 may be an input (said before table 7-36). That is looked at for standard frames only: that dual and
  quad frames need IO1 (and IO2, IO3) as outputs when they send is not checked.
* I2C starts only with both lines; else nothing moves on the bus, as with the other refusals there (assumed).
* A CAN frame waits in its mailbox until both pins are there, and the firmware can give it up meanwhile (`ABRQM`,
  `TXBCR`, `TRR`): a controller sends only once it has seen the bus idle. It is a violation after 100 ms. A
  controller that is off or being set up hears nothing and needs no pin yet. That one without its RX pin still
  enters and leaves the initialisation mode is a simplification.
* ADC inputs, the STM32G4's comparator inputs and the N32G45x's DAC outputs want analog mode: a
  digital input there is a note, as the conversion works, and so is a pin given to another block: control 146 to 148 of the Venus C/E leave
  COMP5 on PB13, an output of the HRTIM. A general output is a violation, and the ADC reads its level.
  N32G45x: the pins of ADC3 and ADC4 are not in the datasheet of the N32G452 and are not checked.
* Not checked: the outputs of the STM32G4's DACs (which of them reach a pin is up to `MCR.MODE`), the comparators'
  inverting inputs, RTS, CTS and clock lines of the UARTs, ETR and break inputs, the comparators' outputs, the
  HRTIM's external events and fault inputs, the QSPI's IO2 and IO3, external interrupts beyond what the pin
  reads, the trip zone pins of the ePWMs, and that PD0 and PD1 of the smaller N32 packages are the crystal's
  unless `PD01_RMP` is set (the boards' packages are not known).

Board models see a port's pin (`Gpio.level_on`, `levels`, `watchers`) as the chip drives it. A relay, a MOSFET
or a converter's enable is off while its pin is no general output, so also during a reset; a chip select or a
bit-banged I2C line is high. These levels are assumed (pull-downs and pull-ups on the board), a pull-up inside
the MCU is not taken into account. A pin that the board reads and that is still no output 100 ms after the
firmware wrote it is a violation.

The boards' wiring is not published. `tools/pins.py` runs images for a few seconds each and lists the pin of
each signal (the HRTIM's and the ePWMs' outputs come from runs of whole devices, one or two versions each). All versions of a
board's firmware that were available agree, so `marsemu/wiring.py` takes that as the wiring. A firmware that puts a signal on another pin the chip allows gets a note in strict mode: the
signal leaves the chip and the emulated board still gets it, but the real board may have nothing there.
Signals that are missing here were not seen in use, which does not mean that the pin is free.

| Board | Signals and pins |
| --- | --- |
| `b2500-v1` | USART1: TX PA9, RX PA10; UART5: TX PB8, RX PB9; TIM2: CH3 PA2, CH4 PA3; TIM8: CH3 PC8, CH4 PC9; ADC1: IN1 PA0, IN2 PA1, IN3 PA6; ADC2: IN4 PA7, IN5 PC4, IN8 PC2, IN9 PC3, IN12 PC5; I2C2: SCL PA4, SDA PA5 |
| `b2500-v2` | USART1: TX PA9, RX PA10; UART5: TX PB8, RX PB9; TIM2: CH3 PA2, CH4 PA3; TIM8: CH3 PC8, CH4 PC9; ADC1: IN1 PA0, IN2 PA1, IN3 PA6, IN6 PC0, IN7 PC1; ADC2: IN4 PA7, IN5 PC4, IN8 PC2, IN9 PC3, IN12 PC5; I2C2: SCL PB10, SDA PB11 |
| `b2500-v3` | USART1: TX PA9, RX PA10; UART5: TX PB8, RX PB9; TIM2: CH3 PA2, CH4 PA3; TIM8: CH3 PC8, CH4 PC9; ADC1: IN1 PA0, IN2 PA1, IN3 PA6, IN6 PC0, IN7 PC1; ADC2: IN4 PA7, IN5 PC4, IN8 PC2, IN9 PC3, IN12 PC5; I2C2: SCL PB10, SDA PB11 |
| `jupiter` | USART1: TX PA9, RX PA10; USART2: TX PC8, RX PC9; UART7: TX PC4, RX PC5; USART3: TX PD8, RX PD9; CAN1: RX PA11, TX PA12; SPI2: SCK PE11, MISO PE12, MOSI PE13 |
| `venus` | USART2: TX PD5, RX PD6; LPUART1: RX PB10, TX PB11; FDCAN2: RX PB5, TX PB6; I2C1: SCL PA15, SDA PB9; TIM1: CH1N PC13; TIM3: CH1 PB4; TIM15: CH2 PA3; ADC1: IN3 PA2, IN8 PC2, IN9 PC3; ADC2: IN1 PA0, IN4 PA7; ADC3: IN1 PB1, IN2 PE9, IN3 PE13; ADC4: IN1 PE14, IN2 PE15, IN4 PB14; ADC5: IN10 PD13, IN12 PD8, IN13 PD9; HRTIM1: CHA1 PA8, CHA2 PA9, CHB1 PA10, CHB2 PA11, CHC1 PB12, CHC2 PB13, CHE1 PC8, CHE2 PC9, CHF1 PC6, CHF2 PC7 |
| `venus3` | UART6: TX PE2, RX PE3; USART1: TX PA9, RX PA10; USART2: TX PC8, RX PC9; CAN1: RX PA11, TX PA12; I2C1: SCL PB8, SDA PB9; SPI2: SCK PB13, MISO PB14, MOSI PB15; QSPI: NSS PA4, CLK PA5, IO0 PA6, IO1 PA7 |
| `venus-mini` | USART2: TX PA2, RX PA3; USART3: TX PB10, RX PB11; UART4: TX PC10, RX PC11; UART5: TX PC12, RX PD2; UART7: TX PC4, RX PC5; SPI1: SCK PA5, MISO PA6, MOSI PA7 |
| `ct00x` | USART1: TX PA9, RX PA10; USART2: TX PA2, RX PA3; USART3: RX PB11 |
| `hmi` | LINTXA: GPIO22; LINRXA: GPIO23; SDAA: GPIO32; SCLA: GPIO33; SCIRXDA: GPIO28; SCITXDA: GPIO29; ECAP1: GPIO24; EPWM1A: GPIO0; EPWM2A: GPIO2; EPWM3A: GPIO4; EPWM4A: GPIO6 |
| `mppt` | LINTXA: GPIO22; LINRXA: GPIO23; SDAA: GPIO32; SCLA: GPIO33; CANRXA: GPIO30; CANTXA: GPIO31; EPWM3A: GPIO4; EPWM4A: GPIO6 |
| `bms` | CAN1: RX PA11, TX PA12; SPI1: SCK PA5, MISO PA6, MOSI PA7; USART1: TX PA9, RX PA10; UART4: TX PD0, RX PD1; USART2: TX PD5, RX PD6; ADC1: IN1 PA0, IN2 PA1, IN9 PC3 |
| `inverter` | FDCAN1: RX PD0, TX PD1; I2C1: SCL PA15, SDA PB9; TIM1: CH1N PC13; TIM3: CH1 PB4; USART1: TX PE0, RX PE1; ADC1: IN3 PA2, IN4 PA3, IN14 PB11; ADC2: IN5 PC4, IN11 PC5, IN12 PB2, IN13 PA5; ADC3: IN2 PE9, IN3 PE13, IN6 PE8; ADC4: IN1 PE14, IN2 PE15, IN11 PD14, IN16 PE12; ADC5: IN9 PD12, IN12 PD8; HRTIM1: CHA1 PA8, CHA2 PA9, CHC1 PB12, CHC2 PB13, CHD1 PB14, CHD2 PB15, CHE1 PC8, CHF1 PC6 |
| `mini-inverter` | USART1: TX PB6, RX PB7; USART3: TX PC10, RX PC11; UART5: TX PC12, RX PD2; TIM2: CH3 PB10, CH4 PB11; ADC1: IN1 PA0, IN3 PA2, IN8 PC2, IN9 PC3; ADC2: IN3 PA6, IN4 PA7, IN5 PC4, IN13 PA5, IN17 PA4; ADC3: IN1 PB1, IN12 PB0; HRTIM1: CHA1 PA8, CHA2 PA9, CHB1 PA10, CHB2 PA11 |
| `mini-dcdc` | HRTIM1: CHA1 PA8, CHA2 PA9, CHB1 PA10, CHB2 PA11; UART5: TX PC12, RX PD2; USART3: TX PB10, RX PB11 |

`bms` covers all packs' boards: those of the Venus A and E 3.0 use USART1 and the ADC, the others UART4 and
USART2. Of `venus3`, the Venus A has its RS-485 on USART1, the D and E 3.0 on USART2. `inverter` is the one of
the Venus D and E 3.0; of the E 3.0 alone USART1 was seen. USART3 of the `ct00x` was seen on the CT003 only.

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
  instructions back, MAR loads that land three instructions late. A task takes
  time and runs next to the CPU ([below](#execution-times-of-the-c2000)).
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
  The MPPT firmware is busy most of the time and gains at most some 13 % of it.
* **Event timing**: an event scheduled while the CPU runs a slice (an ADC
  conversion a register write forces, a UART byte) ends the slice at its
  time, so it is not taken late.

`machine.py` runs it all on the same event clock as the Cortex-M machines;
delay loops the firmware spins in (`RPT #n || NOP` with a counter) are slept
through.

### Execution times of the C2000

Both cores, Python and C, count the same cycles; the numbers are in `c28x/timing.py`.

* *Instructions* take the cycles of SPRU430F, chapter 6: most 1, `B` and `SB` 7 taken and 4 not, `BF`, `SBF`, `LB`,
  `LCR` and `LRETR` 4, `LRET`, `IRET` and `TRAP` 8, a repeated instruction N+1 or N+2. An interrupt costs 9 cycles from
  the vector fetch to the first instruction of the handler (SPRUI10A 1.6).
* *Pipeline* (SPRU430F 4.3 and 4.4): an address register, DP or SP that an instruction writes late is not there for the
  addressing of the next three cycles; a word just written cannot be read for three cycles; a 32-bit instruction at an
  odd address after a jump needs a second fetch.
* *Flash* (SPRUI10A 1.1.3) has the wait states the firmware sets in FBANKWAIT and FOTPWAIT, 15 and 31 after a reset. With
  ENPIPE, 64 bits at a time are fetched ahead; a data read from flash has no prefetch and waits for the fetch under way
  (1.1.3.2). Code in RAM does not wait.
* *Peripheral frames* (SPRS584, table 7-7): a read from frames 1, 2 and 3 waits 2 cycles, a second write in a row to
  frame 1 waits 1, and a read after a write to a peripheral waits for the write (SPRUI10A 1.5.4).
* *CLA* (SPRUI10A 10.5): one cycle per instruction, the first one 6 cycles after the trigger; the next pending task
  starts 6 cycles after the last one's `MSTOP`. What a task reads from and writes to the message RAMs and peripherals
  happens at its own cycle, in between it computes ahead. The CPU reads the CLA's registers MR0 to MR3 as they are then,
  which while a task runs can be a few instructions ahead.
* *Delay loops* that are slept through take as long as one turn of them measures. TI's `DSP28x_usDelay` runs as it is:
  5 cycles per turn, as its source says.

What the manuals leave open, and what marsemu does:

* how far the flash prefetch runs ahead: four blocks of 64 bits, two in its buffers (SPRUI10A 1.1.3.2) and two in the
  CPU's queue of four 32-bit registers (SPRU430F 4.1.2);
* whether the prefetch or a waiting data read gets the flash next: the data read, then the prefetch goes on;
* in which phase `MOVL loc,XARn` and its kind read the register: no wait;
* when within their two cycles `PUSH loc` and `POP loc` write: as in an instruction of one cycle, a cycle later;
* `PUSH ACC` is 2 cycles on its own page and 1 as `MOVL *SP++,ACC`, which is the same opcode: 1;
* how long an interrupt takes to be recognised, before the 9 cycles: nothing is added. Interrupts are taken between
  instructions, and an event of a peripheral that falls into an instruction is seen after it.

An instruction's accesses happen when it is decoded (D2, after its waits). On the chip a read follows one or two cycles
later and a write four, for the CPU and the CLA alike; only the order of accesses a few cycles apart can differ.

Not modelled: wait states of the CLA, CPU and CLA waiting for each other at a shared memory, and the slow clock between
reset and the setup of the PLL (marsemu runs at 60 MHz from the start).

`machine.load()` says how busy the chip is since `machine.load_clear()`: per interrupt handler and CLA task how often it
ran, its cycles without the handlers that interrupted it, and the longest from entry to return; the share of the time
the handlers and the CLA take; and overruns: an interrupt raised while the last one still waited in the PIE, a conversion
that ended with its ADCINT flag still set, a CLA task triggered while pending.

The shipped firmwares with the plant models at work (400 + 300 W of PV on the MPPT boards, 300 + 250 W on the HMI); one
PWM period of their control loops is 1200 cycles:

| firmware | cycles per instruction | ADCINT2 handler | CLA task 2 | CPU in handlers | CLA busy |
|---|---|---|---|---|---|
| HMI 132 | 2.0 | 625 | 870, at most 980 | 68 % | 73 % |
| MPPT 104 | 2.0 | 911 | 650 | 80 % | 54 % |
| MPPT 1025 | 2.1 | 920 | 614 | 81 % | 51 % |
| MPPT 213 | 2.1 | 888 | 667 | 78 % | 56 % |
| MPPT 217 | 2.1 | 918 | 631 | 81 % | 53 % |

Each ran its control loop in every period. The one overrun left is on the HMI, where now and then a byte on SCI-A
arrives while the interrupt of the one before still waits.

### Strict mode of the C2000

As on the N32G45x (see [there](#strict-mode)) it is on by default, `--lenient` turns it off, and
`machine.violations()` lists what the chip would refuse. The rules (`c28x/strict.py`) are those of TI's
TMS320F2803x reference manual (SPRUI10) and datasheet (SPRS584) and are the same with and without the
native accelerator:

* *eallow*: a write to a protected register, or to the PIE vector table, without `EALLOW` is ignored; the CLA has its
  own `MEALLOW`. Of the eCAN's CANMC, CANTIOC and CANRIOC only some bits are protected. XINT is left out, as the manuals
  contradict each other there, and LIN, as they do not name the registers. They disagree about the HRCAP's HCIFR, HCICLR
  and HCIFRC too (protected in the reference manual, not in the datasheet): a write without `EALLOW` goes through and is
  a note.
* *memory*: what is not mapped reads as 0 and ignores writes, and code cannot run there (nor from peripherals and the
  CLA's message RAMs); the ADC results are read-only; peripheral frame 2 (0x7000–0x7FFF) ignores 32-bit accesses. A
  16-bit access to a control register of the eCAN is a note: the manual says it can corrupt the register, but shipped
  MPPT firmware does it at each message it sends. RAM starts with random content (`--strict-seed`) and keeps it over a
  watchdog reset. HMI 132 shows a difference then: it never sets the start time of the timeout for messages from the
  FC41D (32 bits at 0x886C), and with most values there, though not with 0, it drops the first MQTT message after
  power-on and answers from the second on. Whether a device does this is not known: its SRAM could come up otherwise, or
  a bootloader clear it. It also stops answering altogether when a message arrives within some 20 ms of the first one it
  publishes itself after connecting. Why is not known, nor whether a device does it.
* *stack*: a stack pointer that left the RAM. A stack that runs into other variables is not seen.
* *flash*: a plain store (only TI's flash API programs it, which is not modelled), and fewer wait states than 60 MHz
  needs (2 for the flash, 3 for the OTP).
* *clock*: a block whose clock is off in PCLKCR0–3 ignores writes and reads as 0. That is a violation for the ADC and
  the eCAN, where the manual forbids it, else a note. The block stands still meanwhile: the ADC takes no trigger and
  finishes no conversion, the CLA starts no task, the ePWM and eCAP counters and the CPU timers stop, and bytes and CAN
  frames that arrive are lost. Without TBCLKSYNC all ePWM counters stand still; a stopped ePWM takes no sync pulse. The registers of the CPU timers stay
  accessible without their clock, as the manual says nothing else. The PLL locks after PLLLOCKPRD; `PLLCR` needs
  `DIVSEL` 0 or 1, a multiplier up to 12 and 50 MHz at the PLL's output, `DIVSEL` can only be raised once locked,
  another clock source clears `PLLCR`, a switch from INTOSC1 to INTOSC2 needs the external clocks turned off first, and
  the result has to be the 60 MHz marsemu runs at, 0.25 s after the last change. The crystal is taken as 10 MHz: with
  the firmware's x12 and /2 that gives the 60 MHz its 500 kbit/s CAN bus needs.
* *watchdog*: `WDDIS` cannot change once `WDOVERRIDE` is cleared; a wrong key is a note. A write to `WDCR` with wrong
  check bits resets the chip at once, with and without strict mode: the manual names it as the way to do that.
* *fault*: an illegal instruction takes the ITRAP vector; with the PIE off that is the boot ROM's handler, which waits
  for the watchdog. Without strict mode the CPU halts there. All opcodes of TI's instruction set guide (SPRU430) are
  decoded; those marsemu cannot execute (bit-reversed addressing, `CMPR`, `IN`, `OUT`) stop the run as not implemented
  and are not reported as illegal. An illegal instruction of the CLA halts the task until `MCTL` resets it.
* *pie*: notes only: a flag in PIEIFR cleared by software, an enable bit cleared with interrupts on, and an interrupt
  taken with no flag left (it gets the group's first vector).
* *cla*: `MMEMCFG` decides whose L1, L2 and L3 are, the other side reads 0 and its writes are ignored; each message RAM
  can only be written by its sender; the CLA only reaches these, the ADC results, the comparators and the ePWMs.
* *adc*: nothing is converted without `ADCENABLE`; listed are conversions while it is not powered up or within 1 ms
  after, and the values of `ACQPS` that the manual calls invalid.

Not covered: TI's flash API, the low-power modes STANDBY and HALT, a missing clock, the cycles a register write needs to
take effect, the clock of the HRPWM, what a serial block or the eCAN was sending when its clock went off, and serial
settings (SCI, LIN, SPI and I2C take what they get).
What needs a pin: [Pins](#pins-and-the-boards-wiring). The strict mode costs a few percent of speed.

## FC41D

`fc41d/module.py` parses the AT stream incrementally, including binary and
length-prefixed payloads (`AT+QISEND`, `AT+QMTPUB`, `AT+QBLEGATTSNTFY`,
`AT+QSSLCERT` uploads), and answers in the format the firmware parsers expect:
system, Wi‑Fi, BLE (GATT, advertising, notifications), SSL, MQTT, HTTP,
sockets and Hame's `AT+HMIOPEN`.

The model rejects what the module rejects: unknown commands and forms, values out of range,
and commands in the wrong order (a second `AT+QBLEINIT`, advertising without a service, `AT+QMTSUB` before
`AT+QMTCONN`, more than 1500 bytes in one `AT+QMTPUB`, closing what is not open). This was read off five builds of
the module's own firmware (202409090159 to 202512040647) on the emulated chip, not off a device;
`tests/test_fc41d.py` holds the sequences. `Emulator.fc41d.on("at_error", fn)` reports each rejection with its reason,
and the log shows it (`-v`). A command that only the model lacks is an `ERROR` too, with a warning.
A connection that failed, was closed by its peer or was refused by the broker leaves its number free. When the phone has gone the module advertises again by itself; up to 202409090159 (the model's
default) it reports `DISCONNECTED` all the same and takes another `AT+QBLEADVSTART`, later builds do not.
It joins only the network that is there (`--ssid`, `--wifi-password`): it reports `SCAN_NO_AP` every six seconds for another
name and nothing at all for a wrong password. A phone connects only while the device advertises, and waits until then.

Its answers are the module's, byte for byte: `tests/test_fc41d_firmware.py` sends about 110 commands to both and compares.
There is no empty line before a reply, but one before a result (`+QMTOPEN: 0,0`, `+QIURC: …`) and before `CONNECT`.
Not modelled: transparent mode (`AT+QIOPEN=…,"TCP",…,2`; no known firmware uses it), and how the module takes
commands that no known firmware sends.

After `AT+QRST` or power-on it takes 0.64 s until `ready`, and what the MCU sends meanwhile is lost. It keeps its
Bluetooth name (`AT+QBLENAME`), without power too.

When the network goes, the module closes its sockets and says so, but not its MQTT connection: it still calls that
connected, answers `OK` to every `AT+QMTPUB`, which is lost, and does not open another one. The builds from 202501211626
on report `+QMTSTAT: 0,1` when the access point is back. 202409090159 does not, nor does any build after `AT+QSTASTOP`:
then it takes until a ping is not answered, up to two keepalive times, and without a network another 10 s
(`+QMTCONN: 0,1`, `+QMTSTAT: 0,2`).

On `AT+QWLANOTA` the model loads the package (`--http-rule`), answers when it has all of it, about 10 s later, and
restarts with the package's version, which stays in the state directory. The builds from 202506141125 on take only signed
packages (`QLSECFOTA`) and answer `ERROR` to others. The older ones answer `OK` to whatever they get and restart, but
their bootloader does not install a signed one.

A bug in the module's build 202512040647, seen with its own firmware on the emulated chip and not confirmed on a device:
`AT+QSTAAPINFODEF` while MQTT is connected makes it copy 4 GB from an invalid pointer. A real one should crash and
restart; here the emulation gets very slow. 202409090159 does not do that, and the model does not imitate it.

A CT meter (HME-3, HME-4) keeps its network in the MCU and gives the module a preset one when it is new. marsemu sets up
such a device once, as its owner does with the app (`wifisetup.py`): over Bluetooth, with command 0x05 and
`name<.,.>password`. Not with `--no-wifi`, and not when another Bluetooth client has connected first.

Two details only show up after minutes of running. The Hame module answers
`AT+QGETWIFISTATE` as `ssid=…,bssid=…,rssi=…,channel=…`, not in the manual's
positional form; and the `+QHTTPGET`/`+QHTTPPOST` result comes a network round
trip after `OK`. Either one wrong, and a B2500 loses its CT meter. An incoming
MQTT message (`+QMTRECV`) waits until a command's reply has left the UART, as
on the module: glued to the reply, the firmwares drop it. Datagrams wait in the
same way. The gap (6 ms) and the reply times of the slow commands
(`Fc41d.SLOW_REPLIES`, e.g. 36 ms for a publish,
97 ms to delete or take a certificate) were measured with the module's own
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

* N32G45x timers: no external inputs (capture, slave modes, break), no channels 5 and 6, no preload of
  the channel control bits (`CCPCTL`), no DMA requests on trigger and COM events, dead time ignored;
  locked bits are only kept in strict mode. In down-counting the manual's exception for a compare
  value at or above the reload is not modelled. TIM1/TIM8 on SYSCLK assume an undivided AHB.
* The N32 ROM (ISP loader, crypto library) is not emulated; the profiles seed
  the factory records so firmware never needs it.
* The CH395 Ethernet controller is modelled for the Venus D only (`ch395=True`,
  see [interfaces](interfaces.md)); elsewhere such builds only see a register file.
* Outside strict mode, flash operations that the chip refuses are carried out, with one
  warning each in the log: a store or an erase while the flash is locked, a store without
  the program bit or of the wrong size, or over a cell that was not erased (a wild pointer,
  usually). The rules are from the manuals of the chips.
* N32G45x: STOP0 and STOP2 end with an interrupt of the EXTI (pins, RTC) or the independent watchdog, and every other one is
  held off; the window watchdog stands still. STOP2 loses the SRAM but for its last 16 KB and the registers of most blocks. Afterwards the RCC shows the
  HSI as system clock, but the emulator's time keeps the rate it had, and a wake-up takes no time. The BMS images power down
  this way and reset themselves when they wake. What the blocks without a clock would have done meanwhile still
  happens in their registers. STANDBY is plain sleep, and so are STOP and STANDBY of the STM32s, which no shipped image enters.
* N32G45x: the LSE is ready at
  once (2 s on a device); the LSI cannot be measured with TIM5; a pin's own output or
  pull makes no EXTI edge; SAC, RNGC and the comparators' filter have no model; code
  rewritten through one address of the SRAM (0x10000000 is a second one) may run on
  unchanged at the other. How long IWDG_STS shows an update, and which RTC registers
  the keys protect, is not in the manual.
* GDB single-steps in thread context; exceptions taken while stopped are
  delivered on the next continue.

## What marsemu does for the firmware

A device comes to marsemu as it leaves the factory, and nobody holds a phone next to it. What marsemu does
in place of the factory, the app or the user is logged once, at info level (`-v`), as `marsemu.setup`,
`marsemu.wifi` or by the profile that seeds the flash (the commands for whole devices print `configuring …` instead):

| What | In place of | Avoid it with |
|---|---|---|
| Wi-Fi network in the module, or sent over Bluetooth | the app | `--no-wifi` (`marsemu run`) |
| operating mode, meter, phase detection (`configuring …`) | the app | `--no-setup` |
| `cd=01` every 30 s on a device that is offline (Venus E Mini) | the app's page | |
| B2500: device type, settings record | the factory | your own flash (`--state-dir`) |
| Venus A: master marker (EEPROM 0x1F6) in the first pack, stack flag (0x202) in every pack of a stack | the factory, the coding of the stack | |
| Venus D: slave flag (0x202) in the packs behind the first, or in all with `coded_stack=True` and a press of the BMS key | the coding of the stack, the user | |
| Jupiter C Plus: address of the master pack in the BMS EEPROM | the coding | |
| MPPT models: reference voltage, on a Jupiter also PE voltage and temperature, are constants | the board | `--mppt` with its firmware |
| Jupiter inverter model: power factor 1.00 and version 106, always | the board (it has no firmware here) | |

The commands the firmwares are seen to lose are sent again, as a user would do, but that is the firmware's failure and
no help: each repeat is a **warning**, and so is a device that never answers them. They are the mode of the Venus and
Jupiter, the meter of the Jupiter and the Venus C/E, and the settings of the B2500 v2. (Venus control 147 and 148 lose the
first command after their subscription, C Plus 143 and Venus C/E 154 one around their meter polls.) The meter of the Venus
D, E 3.0 and A and the setup of the Venus E Mini and the B2500 v1 are sent once and not checked. A B2500's phase detection
that fails is started again up to twice, each time with a warning.

## Repository layout

```text
marsemu/
  core/       machine.py (CPU, exceptions, run loop) · pins.py (pin multiplexing) · nvic.py · bus.py · clock.py · ucount.py · guard.py (+ _guard.c)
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
