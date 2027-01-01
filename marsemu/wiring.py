"""Which pins the boards use for which signals, as far as shipped firmware shows it.

Nobody outside Marstek has the schematics.  But all versions of a board's firmware that are available
agree on the pins (``tools/pins.py`` lists them), so that is what the board must have wired.  A firmware that puts
a signal on another pin that the chip allows gets a note in strict mode: the signal
leaves the chip, but may end at nothing.
"""
from __future__ import annotations

from typing import Dict

_B2500 = """USART1_TX PA9 USART1_RX PA10 UART5_TX PB8 UART5_RX PB9 TIM2_CH3 PA2 TIM2_CH4 PA3 TIM8_CH3 PC8 TIM8_CH4 PC9
ADC1_IN1 PA0 ADC1_IN2 PA1 ADC1_IN3 PA6 ADC2_IN4 PA7 ADC2_IN5 PC4 ADC2_IN8 PC2 ADC2_IN9 PC3 ADC2_IN12 PC5 """
_B2500_V2 = _B2500 + "I2C2_SCL PB10 I2C2_SDA PB11 ADC1_IN6 PC0 ADC1_IN7 PC1"
#: the inverter boards of the Venus D and E 3.0
_INVERTER = """FDCAN1_RX PD0 FDCAN1_TX PD1 I2C1_SCL PA15 I2C1_SDA PB9 TIM1_CH1N PC13 TIM3_CH1 PB4 USART1_TX PE0 USART1_RX PE1
ADC1_IN3 PA2 ADC1_IN4 PA3 ADC1_IN14 PB11 ADC2_IN5 PC4 ADC2_IN11 PC5 ADC2_IN12 PB2 ADC2_IN13 PA5 ADC3_IN2 PE9
ADC3_IN3 PE13 ADC3_IN6 PE8 ADC4_IN1 PE14 ADC4_IN2 PE15 ADC4_IN11 PD14 ADC4_IN16 PE12 ADC5_IN9 PD12 ADC5_IN12 PD8
HRTIM1_CHA1 PA8 HRTIM1_CHA2 PA9 HRTIM1_CHC1 PB12 HRTIM1_CHC2 PB13 HRTIM1_CHD1 PB14 HRTIM1_CHD2 PB15 HRTIM1_CHE1 PC8
HRTIM1_CHF1 PC6"""
_C2000 = "LINTXA GPIO22 LINRXA GPIO23 SDAA GPIO32 SCLA GPIO33 "

#: board -> signal -> pin.  The names of the profiles, and of the boards that the device models know
BOARDS: Dict[str, Dict[str, str]] = {name: dict(zip(text.split()[::2], text.split()[1::2])) for name, text in {
    "b2500-v1": _B2500 + "I2C2_SCL PA4 I2C2_SDA PA5",
    "b2500-v2": _B2500_V2,
    "b2500-v3": _B2500_V2,
    "jupiter": """USART1_TX PA9 USART1_RX PA10 USART2_TX PC8 USART2_RX PC9 UART7_TX PC4 UART7_RX PC5 USART3_TX PD8 USART3_RX PD9
        CAN1_RX PA11 CAN1_TX PA12 SPI2_SCK PE11 SPI2_MISO PE12 SPI2_MOSI PE13""",
    "venus": """USART2_TX PD5 USART2_RX PD6 LPUART1_RX PB10 LPUART1_TX PB11 FDCAN2_RX PB5 FDCAN2_TX PB6 I2C1_SCL PA15
        I2C1_SDA PB9 TIM1_CH1N PC13 TIM3_CH1 PB4 TIM15_CH2 PA3 ADC1_IN3 PA2 ADC1_IN8 PC2 ADC1_IN9 PC3 ADC2_IN1 PA0
        ADC2_IN4 PA7 ADC3_IN1 PB1 ADC3_IN2 PE9 ADC3_IN3 PE13 ADC4_IN1 PE14 ADC4_IN2 PE15 ADC4_IN4 PB14 ADC5_IN10 PD13
        ADC5_IN12 PD8 ADC5_IN13 PD9 HRTIM1_CHA1 PA8 HRTIM1_CHA2 PA9 HRTIM1_CHB1 PA10 HRTIM1_CHB2 PA11
        HRTIM1_CHC1 PB12 HRTIM1_CHC2 PB13 HRTIM1_CHE1 PC8 HRTIM1_CHE2 PC9 HRTIM1_CHF1 PC6 HRTIM1_CHF2 PC7""",
    # RS-485 on USART1 (Venus A) or USART2 (Venus D and E 3.0)
    "venus3": """UART6_TX PE2 UART6_RX PE3 USART1_TX PA9 USART1_RX PA10 USART2_TX PC8 USART2_RX PC9 CAN1_RX PA11 CAN1_TX PA12
        I2C1_SCL PB8 I2C1_SDA PB9 SPI2_SCK PB13 SPI2_MISO PB14 SPI2_MOSI PB15 QSPI_NSS PA4 QSPI_CLK PA5 QSPI_IO0 PA6
        QSPI_IO1 PA7""",
    "venus-mini": """USART2_TX PA2 USART2_RX PA3 USART3_TX PB10 USART3_RX PB11 UART4_TX PC10 UART4_RX PC11 UART5_TX PC12
        UART5_RX PD2 UART7_TX PC4 UART7_RX PC5 SPI1_SCK PA5 SPI1_MISO PA6 SPI1_MOSI PA7""",
    "ct00x": "USART1_TX PA9 USART1_RX PA10 USART2_TX PA2 USART2_RX PA3 USART3_RX PB11",
    "hmi": _C2000 + "SCIRXDA GPIO28 SCITXDA GPIO29 ECAP1 GPIO24 EPWM1A GPIO0 EPWM2A GPIO2 EPWM3A GPIO4 EPWM4A GPIO6",
    "mppt": _C2000 + "CANRXA GPIO30 CANTXA GPIO31 EPWM3A GPIO4 EPWM4A GPIO6",
    # the packs' boards: USART1 on those of the Venus A and E 3.0, UART4 and USART2 on those of the others
    "bms": """CAN1_RX PA11 CAN1_TX PA12 SPI1_SCK PA5 SPI1_MISO PA6 SPI1_MOSI PA7 USART1_TX PA9 USART1_RX PA10 UART4_TX PD0
        UART4_RX PD1 USART2_TX PD5 USART2_RX PD6 ADC1_IN1 PA0 ADC1_IN2 PA1 ADC1_IN9 PC3""",
    "inverter": _INVERTER,
    "mini-inverter": """USART1_TX PB6 USART1_RX PB7 USART3_TX PC10 USART3_RX PC11 UART5_TX PC12 UART5_RX PD2 TIM2_CH3 PB10
        TIM2_CH4 PB11 ADC1_IN1 PA0 ADC1_IN3 PA2 ADC1_IN8 PC2 ADC1_IN9 PC3 ADC2_IN3 PA6 ADC2_IN4 PA7 ADC2_IN5 PC4
        ADC2_IN13 PA5 ADC2_IN17 PA4 ADC3_IN1 PB1 ADC3_IN12 PB0
        HRTIM1_CHA1 PA8 HRTIM1_CHA2 PA9 HRTIM1_CHB1 PA10 HRTIM1_CHB2 PA11""",
    "mini-dcdc": "HRTIM1_CHA1 PA8 HRTIM1_CHA2 PA9 HRTIM1_CHB1 PA10 HRTIM1_CHB2 PA11 "
                 "UART5_TX PC12 UART5_RX PD2 USART3_TX PB10 USART3_RX PB11",
}.items()}


def wire(machine, board: str) -> None:
    """Say which board ``machine`` is on, if that is known."""
    if machine.pins is not None and board in BOARDS:
        machine.pins.board = BOARDS[board]
        machine.pins.changed()


def markdown() -> str:
    """The table in docs/internals.md."""
    rows = ["| Board | Signals and pins |", "| --- | --- |"]
    for board, signals in BOARDS.items():
        blocks: Dict[str, list] = {}
        for signal, pin in signals.items():
            block, _, role = signal.partition("_")
            blocks.setdefault(block, []).append(f"{role} {pin}" if role else pin)
        rows.append(f"| `{board}` | " + "; ".join(f"{b}: {', '.join(r)}" for b, r in blocks.items()) + " |")
    return "\n".join(rows)


__all__ = ["BOARDS", "markdown", "wire"]
