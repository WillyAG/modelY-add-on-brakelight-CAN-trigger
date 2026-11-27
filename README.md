# Brakelight Shield

An add-on brake light that lights up when the car is slowing down, even before the brake pedal is pressed. It reads vehicle speed from the car's CAN bus, works out deceleration, and turns on an extra brake bar (with a short beep) when deceleration passes a set threshold. It is built and tested on a Tesla Model Y.

**Hardware:** Adafruit ItsyBitsy M4 Express (SAMD51) with an MCP2515 CAN controller on a custom KiCad shield.

## Repository layout

```
firmware/
  Brakelight_Shield_v2.3/        current production sketch (runs in the car)
  BrakeLight_data_logger_v1.2/   IMU + TinyML data-logging experiment (shelved)
  tests/                         small hardware test sketches (beeper, NeoPixel, CAN ID scanner)
hardware/
  Brakelight V3.0/               KiCad project, Gerbers, DRC/ERC reports
  Brakelight V4.0/               KiCad project and board revisions
tools/                           Python and Visual Studio data tools (readers, converters, analysis)
archive/
  firmware/                      every earlier firmware version and CAN/MCP2515 experiments
  tools/                         retired tools
```

Logged trip data is kept locally and is not part of this repository.

## Current firmware: v2.3

Open `firmware/Brakelight_Shield_v2.3/Brakelight_Shield_v2.3.ino` in the Arduino IDE.

**Libraries:** `CAN` (Sandeep Mistry, "arduino-CAN"), `SdFat`, plus the built-in `SPI` and `Wire`.

**How it works**
- Listens for CAN ID `0x257` at 500 kbps and decodes vehicle speed.
- Calculates a smoothed acceleration from the change in speed.
- Turns the brake bar on when acceleration drops to `brake_bar_threshold` or lower, and off again once it rises above `brake_bar_upper_limit`.
- The car's own brake light input always turns the bar on.

**Tuneable parameters** (top of the sketch)

| Parameter | Default | Meaning |
|---|---|---|
| `brake_bar_threshold` | `-0.5` | Deceleration (m/s²) at which the bar turns on |
| `brake_bar_upper_limit` | `-0.2` | Bar turns off when acceleration rises above this |
| `loopDelay` | `100` | Loop period in ms |

**Pins**

| Function | Pin |
|---|---|
| MCP2515 CS | 7 |
| MCP2515 INT | 5 |
| Brake bar output | 9 |
| Real brake light input | 10 |
| Beeper | 12 |

## Tools

The scripts in `tools/` read their input from fixed paths such as `D:\Projects\data.csv`. Edit the path at the top of a script before running it.
