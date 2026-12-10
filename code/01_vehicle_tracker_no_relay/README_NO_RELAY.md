# Relay-free build - what changed

## Code
| Before | Now |
|---|---|
| `#define PIN_RELAY 33` + `RELAY_ACTIVE_HIGH` | deleted |
| `#define USE_RELAY 1` | deleted (no relay code left) |
| `motorApply()` wrote GPIO33 | writes only the L298N pins |
| `alertsBegin()` set GPIO33 OUTPUT | sets only the L298N pins |

Motor cut-off now = `IN1..IN4 = LOW` (both motors stop). Optional extra:
`#define USE_MOTOR_ENABLE 1` + EN jumpers removed + ENA->GPIO18, ENB->GPIO19
=> the H-bridge itself is disabled (closest thing to a relay).

## Wiring change (important)
```
2S 18650 pack (+)  ---- L298N +12V        <-- straight wire, no relay in between
2S 18650 pack (-)  ---- GND (common with ESP32 / LM2596 GND)
L298N 5V jumper    : KEEP it (8.4 V input -> the board makes its own 5 V logic)
1000 uF            : across L298N +12V / pack terminals
```
> Motors run at 7.4-8.4 V instead of 6 V. Either keep demo runs short or enable
> PWM: `USE_MOTOR_ENABLE 1`, `MOTOR_PWM 1`, `MOTOR_SPEED_PCT 60` (see POWER_2S_BANGLA.md).
GPIO33 is now a free pin - leave it unconnected.

## Compile check
`Sketch uses 1,058,728 bytes (80%) | Global variables 50,912 bytes (15%)`
