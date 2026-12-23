# S50 panel and diagnostic input

The MCU bench reports `panelHighPct` in its JSON snapshots. The array
uses the board's four output slots in the order below. Each number is
the percentage of a period commanded electrically high. It is not a
measurement of light output.

| Slot | Pad | Alternate function |
| --- | --- | --- |
| 0 | PB10 | TIM2 CH3 |
| 1 | PB3 | TIM2 CH2 |
| 2 | PC7 | TIM8 CH2 |
| 3 | PB11 | TIM2 CH4 |

A push-pull GPIO reports its commanded level as 0 or 100. This covers
the PB10 blink before the timer takes over. For alternate-function
outputs the observer checks the timer mapping, gates, channel, output
mode and polarity. It supports the observed edge-aligned up-counting
PWM and forced levels. It returns null for inputs, disabled or unknown
outputs and pads reserved by the debug interface. The original raw
`ledPwmPct` and `LED_PWM` still show TIM2 compare duty independently.

With MCU tracing on, the Allwinner R16 serial log adds `PANEL_HIGH_PCT` at existing
frame boundaries at most ten times per simulated second. The fields
use the pad names above and a dash for unavailable values. Short pulses
can fall between observations. Lamp colour, optical intensity, panel
position and physical active polarity still require hardware evidence.

## Optional bench terminal

The MCU bench accepts `service-rx HEX` with an even number of hexadecimal
digits and no spaces inside the byte string. It queues bytes on USART1
and leaves time advancement to subsequent steps. Without an explicit
command this receiver has no source. The bench opens no physical port.

The terminal assumes 8N1 and takes the modeled BRR and HCLK/PCLK2 ratio
at submission. An unset divisor returns an error. Each byte arrives after
one full character time. Further submissions follow any bytes already
queued. As with other bench inputs, an arrival exactly at the exclusive
end tick is applied at the next advance. A disabled receiver discards
incoming bytes and increments `serviceInactiveRX`. The time and status
of USART2 traffic are independent. There is no automatic command, reply
or retry. The tests exercise the existing 16-byte receive buffer and
overrun flag of each peripheral. This is a simulator buffer size.

## Unidentified connections

PC8 is configured as an output and has been observed high. PE13 is
configured as a floating input. Neither observation establishes the
external connection. Their existing GPIO behavior is preserved. No
load, accessory, external level or interrupt source is assigned here.
