# Venus D inverter board ("micro") — what the firmware tells about its hardware

`marsemu.plant.micro` runs the inverter board's real firmware (VNSD-0 Micro
115/116 and builds of it) on a model of its board.  This page lists where each
part of that model comes from, so that it can be checked and corrected.

Reference image: VNSD-0 Micro 116 (`vd_inv_app_0116_0702_ota_163439.bin`,
SHA-256 `b81bb99f…`), STM32G474 at 170 MHz,
linked for `0x08004000` (a 16 KB bootloader sits below), Keil ARMCC, FreeRTOS.
Addresses below are for these images.

Three kinds of evidence:

* **trace** — the register values the firmware itself writes, recorded with a
  bus tracer while it boots in the emulator (`aux-g4` profile);
* **code** — read from the disassembly (Capstone) of the image;
* **behaviour** — follows from the firmware running in closed loop with the
  model: the model was changed until the firmware behaved as a working board
  does (no fault, the expected state sequence), and the alternative did not.

Everything else is an estimate and is listed as such at the end.

## Memory and start-up

| what | value | evidence |
|---|---|---|
| vector table, initial SP, reset | `0x08004000`, `0x20009A70`, `0x080042AD` | code |
| time-critical code in CCM SRAM | scatter entry `0x0801890C`: `0x080190D4` → `0x10000000`, `0x6B50` bytes | code |
| clock | HSE PLL, `PLLCFGR = 0x21605513`, 170 MHz, 4 flash wait states | trace |
| debug shell / RS485 | USART1 (letter-shell, user `User`, no password) / USART2 (Modbus RTU slave); the application never sets their baud rate or enables them — the bootloader does — so neither is usable in the emulator | code (only `ISR`/`TDR`/`CR1` references, no `BRR` write anywhere) |

## Analog inputs

ADC1, 3, 4 and 5 are triggered by HRTIM ADC trigger 1 (`ADCxR = 1`: master
compare 1, once per master period of 48572 ticks at 1.36 GHz = 28.0 kHz;
`CFGR = 0x16A3`: EXTSEL 21, rising edge, DMA circular).  ADC2 converts
continuously with 64x oversampling.  The sequences and DMA targets are from the
trace; the meaning and scaling of each slot are from the code that reads it
(`0x08004EF0`, `0x08005158`), the
names from the firmware's own debug page.

| ADC | rank | IN | DMA word | signal | scaling (code) |
|---|---|---|---|---|---|
| 1 | 1 | 3 | `0x20000074` | grid voltage | (raw − ref1) × 0.21606445 V |
| 1 | 2 | 4 | `0x20000076` | inverter-side voltage | (raw − ref1) × 0.21606445 V |
| 1 | 3 | 14 | `0x20000078` | mid-rail reference 1 | raw × 3/4096 V |
| 3 | 1 | 2 | `0x2000007A` | bridge (inductor) current, "grid current" | (raw − ref3) × 0.0146484375 A |
| 3 | 2 | 3 | `0x2000007C` | backup (EPS) current | (raw − ref3) × −0.0152 A |
| 3 | 3 | 6 | `0x2000007E` | mid-rail reference 3 | |
| 4 | 1 | 1 | `0x20000080` | DC bus voltage | raw × 0.152893 V |
| 4 | 2 | 2 | `0x20000082` | backup (EPS) voltage | (raw − ref4) × 0.21606445 V |
| 4 | 3 | 16 | `0x20000084` | mid-rail reference 4 | |
| 4 | 4 | 11 | `0x20000086` | battery current | (raw − ref4) × 0.0700547 A |
| 5 | 1 | 12 (differential) | `0x20000070` | battery voltage | (raw/2048 − 1) × 3.0 / 0.031636 V |
| 5 | 2 | 9 (differential) | `0x20000072` | second battery-side voltage ("bat_cur_df") | same as battery voltage |
| 2 | 1 | 1 | `0x20001264` | NTC (battery side) | table 2 at `0x20000170` |
| 2 | 2 | 5 | `0x20001266` | NTC inverter | table 1 at `0x20000088` |
| 2 | 3 | 11 | `0x20001268` | AC current offset reference | (raw − ref1) × 0.00345285 |
| 2 | 4 | 13 | `0x2000126A` | AC voltage offset reference | (raw − ref1) × 0.00467623 |
| 2 | 5 | 12 | `0x2000126C` | NTC MPPT / DC-DC | table 1 |

The NTC tables are `int16` ADC codes, one per °C from −10 °C (`.data`, so
the model reads them from RAM after start-up and inverts them; checked: the
firmware reads back exactly the temperature the model sets).

The current sensor at ADC3 IN2 sits in the bridge's inductor path, not behind
the backup tap (**behaviour**): with it there, the firmware's off-grid voltage
loop holds the backup output at 230.7 V with 0.3 % THD; fed with the grid-side
current only, the same loop has no damping and the output oscillates at the
filter resonance.

## PWM

HRTIM (trace; set up at `0x0800D164`):

| unit | period | clock | outputs | role |
|---|---|---|---|---|
| master | 48572 (0xBDBC) | f_HRTIM × 32 / 4 | — | 28 kHz control period; compare 1 = ADC trigger 1 |
| A | 48572, up-down | ÷4 | CHA1 PA8, CHA2 PA9 (AF13) | inverter bridge |
| E | 48572, up-down | ÷4 | CHE1 PC8 (AF3) | inverter bridge |
| F | 48572, up-down | ÷4 | CHF1 PC6 (AF13) | inverter bridge |
| B | 4317 – 10793 | ÷8 (680 MHz) | — | LLC switching period (157 – 63 kHz); compare 1 interrupt |
| C | reset by B | ÷8 | CHC1 PB12, CHC2 PB13 (AF13) | LLC bridge, battery side |
| D | reset by B | ÷8 | CHD1 PB14, CHD2 PB15 (AF13) | LLC bridge, bus side |

Inverter (code, the modulation routine at `0x0800D58C`): the modulation index m
is clamped to ±0.95, x = m × 48572 ± 680; positive half wave: TIMA CMP2 =
48572 − (x − 680), TIMF CMP2 = 48572 − (x + 680); negative half wave: TIMA
CMP4 / TIME CMP2 likewise; 0xFFFE switches a leg off.  Outputs: TA1|TA2 and
TE1|TF1 (enabled at `0x0800D65C`).

LLC (code, the HRTIM timer B interrupt at `0x0800C8DC`): per channel a mode
1 (soft start: 0xFFFE until the counter runs out, then a 50 % square wave with
0x118 ticks dead time), 2 (pulse width = phase offset − 0x118 per half period)
or 3 (edges shifted by a compare offset — synchronous rectification).  Timer C
and D each have such a mode, outputs `0x30` / `0xC0` (enabled at
`0x0800D54C`).  Timer C is the battery side
(**behaviour**: it is the bridge the firmware drives to charge the bus from the
battery at start-up; with C and D swapped the bus never rises and the start
ends with error 0x800).

## Digital I/O

From the debug shell's `io_set` / `io_show` commands (`0x0801497C`, `0x08014B14`: the
pins passed to `HAL_GPIO_WritePin`/`IO_TestStatusFlag` next to each label) and
the GPIO set-up (`0x08007478`):

| pin | label in the firmware | use |
|---|---|---|
| PA10 | LED0 | status LED |
| PD15 | 并网继电器 (grid-tie relay) | grid relay 1 |
| PD7 | 电网继电器 (grid relay) | grid relay 2 |
| PD3 | 离网继电器 (off-grid relay) | backup output relay |
| PB3 | 硬件故障复位 (hardware fault reset) | pulsed by the state machine |
| PD2 | 电池辅源 (battery auxiliary supply) | |
| PB1 | IO_FAULT_HARDWARE | protection latch status, **1 = no fault** (code: the standby state `0x10003600` logs event 0x36 and pulses PB3 when it reads 0) |
| PC2, PE7 | IO_FAULT_HARDWARE_IGRID_1/2 | EXTI rising edge |
| PE10 | IO_FAULT_HARDWARE_VBUS | EXTI rising edge |
| PA4, PA1 | IO_FAULT_HARDWARE_IBAT_1/2 | EXTI rising edge |
| PC12 | — | EEPROM write protect (low while `EEPROM_*` access) |

The two grid relays are switched as a pair in every connect and disconnect
sequence of the control state machine; on loss of grid the firmware opens PD15 and
keeps PD7.  The model therefore puts them in series (both closed = connected)
— **behaviour**, consistent with the two independent relays grid codes
require; their physical arrangement is not proven.  The backup output hangs
off the inverter-side node through PD3: with the backup function on, the
firmware closes PD3 while grid-connected too (**behaviour**).

## Hardware protection

Comparators outside the MCU keep a trip in a latch (**code** and
**behaviour**, Micro 116 and 119; `marsemu/plant/protection.py`):

* A rising edge on PC2, PE7, PE10 or PA4 says what tripped.  The handler notes the
  kind and switches that interrupt off; it does **not** stop the PWM.
* PB1 is low while the latch is set.  The control loop's interrupt (28 kHz in the D,
  30 kHz in the E 3.0) finds that and stops the converters, within 0.07 ms in seven trials.
  The same interrupt, not the 1 kHz task, records the kind and 0x10 (hardware protection)
  for the second error word, 0.02 ms after the trip in a trace of Micro 116: 0x01 bus
  over-voltage, 0x02 grid over-current, 0x08 battery over-current.
  The control loop's interrupt goes before the pins' one: a trip that comes while it runs
  is found before the kind is noted, and reported as 0x10 alone.
* PB3 high resets the latch.  The firmware holds it high while it starts, and in
  standby, 60 s after the fault, from the time it finds PB1 low until PB1 is high
  again.  Then it starts the converters as after power-on.  A trip that comes in
  standby is reset within about a second and not reported.
* The set-up of these pins is the same in Micro 115 (D) and 116, 117 and 1210 (E 3.0).

As the firmware leaves that first time to the hardware, the model
switches bridge and LLC off with the latch: that they are switched off by it, and
both at once, is **inferred**, not seen in the image.  `override()` on the
board (`--fault`, [interfaces](interfaces.md#faults)) raises a trip.  PA1
(IBAT_2) ends up as an analog input, so it cannot interrupt and is not offered.

## Timers and comparators

| peripheral | set-up (trace) | use |
|---|---|---|
| TIM20 | PSC 169 (1 MHz), CH1 input capture on both edges, TISEL = 3, interrupt | grid zero crossings: the capture callback (`0x0800B724`) stores half periods ≥ 2000 µs |
| TIM7 | PSC 169, ARR 999 | 1 kHz tick |
| TIM1 | PSC 16, ARR 399, CH1(N) PC13 | fan PWM (`fan_set`) |
| TIM3 | PSC 16, ARR 3703, CH1/CH4 | buzzer |
| TIM4 | PSC 8499, ARR 65533 | time base with an unused capture |
| COMP1, COMP4 + DAC1 (582), DAC3 (3514) | HRTIM external events | cycle-by-cycle limit of the bridge current, ±21.5 A (modelled for the mean current) |
| COMP3 | to TIM20 | zero crossings, see above |

## Serial EEPROM

The EEPROM routines (read `0x08006CE8`, write `0x08006F78`):
I2C1 (PA15/PB9), device `0xA0` (`0xA2` above 64 KB), two address bytes,
written one byte at a time with read-back (≈ 7 ms per byte — a blank EEPROM
makes the first boot take 1.7 s while the firmware writes its defaults).

## CAN

FDCAN1 on PD0/PD1, 500 kbit/s.  Filters (trace, message RAM): standard
`0x300`/`0x300`; extended `0x4000`/`0xFF00`, `0x4100`/`0xFF00`,
`0x1801AA01`/`0x1FF0FFFF`.  `HAL_FDCAN_RxFifo0Callback` (`0x08009248`) routes
on the RX element's filter index (`RxHeader.FilterIndex`): index 3 (the BMS filter) goes straight
to `BMS_CAN_Parser`, index 4 to the BMS update handler, everything else to the
command dispatcher (`0x08005940`).  The command protocol is the one
`VenusMicro` models.

Telemetry (cmd 0x10, 48 bytes, built at `0x08005560`), checked against
the running firmware:

| offset | content |
|---|---|
| 0 | inverter status |
| 2 | grid-connection permit (cleared at the discharge floor) |
| 3 | backup function |
| 4 / 8 / 12 | warning word, error words 1 and 2 |
| 0x10 | grid voltage, 0.1 V |
| 0x12 | grid frequency, 0.1 Hz |
| 0x14 | backup voltage, 0.1 V |
| 0x16 | grid within limits for the reconnect time |
| 0x18 | grid power, W, + = export |
| 0x1A | backup power, W |
| 0x1C | battery power, W, + = charge |
| 0x1E | battery voltage, 0.1 V |
| 0x20 / 0x22 | temperatures, 0.1 °C |
| 0x24 / 0x26 | discharge / charge power limit, W |
| 0x28 / 0x2C | energy counters |

## The Venus E 3.0's board

VNSE3-0 Micro 116, 117, 119 and 1210 set up the same peripherals, ADC sequences and
timers (at 30 kHz instead of 28 kHz) and run on the same model.  What differs (`IO_E3`; from the
code of 117, the constants are the same in 119 and 1210):

| signal | Venus E 3.0 |
|---|---|
| bridge current | (raw − ref3) × 0.018310547 A |
| backup current | (raw − ref3) × −0.017 A |
| DC bus voltage | raw × 0.1527099 V |
| battery current, ADC4 IN11 | (raw − ref4) × 0.05954650 A |
| battery voltage, ADC5 IN12 | (raw − 2048) × 0.05553481 V |
| ADC5 IN9 | the battery current again, (raw − 2048) × 0.11909299 A |
| NTC tables | `0x20000090` and `0x20000178`; ADC2 has no battery-side NTC (IN1) |

Its telemetry is 56 bytes long.  PD11 is configured as one more
interrupt input, but the interrupt's handler does nothing for it; nothing drives it here.

## Not from the firmware (estimates)

* Filter inductance (1.2 mH), filter capacitor (4.7 µF), resistances, DC bus
  capacitance (1 mF).
* LLC: turns ratio 8.3 (the firmware expects the bus at 8.2 – 8.45 × the
  battery voltage), resonance 63 kHz (inferred: the soft start ramps the duty
  at the longest period, 10793 ticks, and then expects ≥ 8 × Vbat, i.e. unity
  gain there), Lm/Lr = 5, Q = 0.25, output resistance, efficiency.
* The bridges' duty from the compare registers assumes the centred pulses of
  up-down counting; TIME/TIMF (the other leg) only gate the bridge (enabled or
  not), their compares are not modelled separately.
* LLC modes are reduced to "share of the half period a bridge conducts"; the
  driving bridge sees the other side's voltage through the tank gain (first
  harmonic approximation), a bridge that does not switch rectifies.
* Timer B's interrupt runs at 1/30 of its rate by default
  (`llc_irq_divider`): the soft-start counter it decrements runs 30 times
  slower in virtual time than on the board.
* Which node the zero-crossing comparator (COMP3 → TIM20) watches: the model
  captures at the grid voltage's zero crossings.
* The second battery-side voltage (ADC5 IN9) is fed with the battery voltage.
* The battery current channel's sign (+ = charging): the firmware then
  reports battery power negative while discharging (telemetry 0x1C), and
  nothing in it objects, but no second source confirms the direction.
* The thresholds of the hardware protection: parts of the board set them, so
  nothing in the image tells them.  The model never trips by itself.
* What COMP1 and COMP4 watch: taken from their thresholds to be the bridge
  current around mid-rail (the limit acts on the mean here, not on the ripple).
* Fan, buzzer, LED: not modelled.
* The CT002 meter: the micro has no part in it (no meter protocol or strings in
  the image); the control board polls it.
