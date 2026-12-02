# Model Y add-on brake light (CAN trigger)

An add-on brake light for a 2023 Tesla Model Y that lights while the car is slowing down, before the factory brake lights come on.

## Why

Electric cars slow down with regenerative braking, and the factory brake lights follow rules written for that. The widely used UN rule says the brake lights must come on above 1.3 m/s² of deceleration, may come on between 0.7 and 1.3 m/s², and must stay off below 0.7 m/s². With Full Self-Driving, stops are smooth enough that the car often comes to a stop with the factory brake lights off until the very end. This project gives drivers behind an earlier warning.

It reads vehicle speed from the car's CAN bus (ID 0x257), works out deceleration, and switches a second set of brake lights (the Model Y lower rear reflector-replacement lamps) through a solid-state relay. The factory brake lights are not touched. The add-on lights also come on whenever the factory brake lights do.

**Status:** built on perfboard and working in the car (firmware v2.0).

## Hardware

- **Processor:** Waveshare ESP32-S3-Zero (3.3 V logic, built-in CAN controller called TWAI)
- **CAN transceiver:** skpang Isolated CAN-FD BRK, Rev B (Analog Devices ADM3055E), connected directly to 3.3 V logic
- **Brake light switch:** Panasonic AQV252G solid-state relay, switching the car's 15 V
- **Beeper:** passive piezo, driven with a 2300 Hz tone
- **Power:** 5 V from the car's USB into the ESP32-S3-Zero USB-C port; the ESP32's 5V pin powers the skpang board

## Pin map

| Signal | ESP32-S3-Zero | Connects to |
|---|---|---|
| CAN_TX | GP1 | skpang TXD (J3 pin 4) |
| CAN_RX | GP2 | skpang RXD (J3 pin 6) |
| CAN_SILENT | GP4 | skpang SILENT (J3 pin 5), held HIGH: listen-only |
| CAN_STBY | GP5 | skpang STBY (J3 pin 3), held LOW: awake |
| BEEP | GP6 | Beeper |
| BRAKE_IN | GP7 | Car brake-light signal via 100K / 22K divider (15 V to 2.7 V), read as analog |
| BAR_DRIVE | GP8 | 470 Ω to the AQV252G LED |
| 5V | 5V | skpang VCC (J3 pin 8) |
| 3V3 | 3V3 | skpang VIO (J3 pin 7) |
| GND | GND | skpang GND and AUXIN (J3 pins 1, 2) |

J3 uses skpang's own pin numbering (GND = 1 through VCC = 8). The skpang board's CAN_H and CAN_L go to the car. Its 120 Ω termination must be off, because the car's bus is already terminated.

**Safety:** the CAN controller runs in listen-only mode and the transceiver's SILENT pin is held high, so the unit can never transmit or acknowledge on the car's bus.

## Firmware (v2.0)

`firmware/Brakelight_ESP32_v2.0/` (open the `.ino` in the Arduino IDE; `webpage.h` opens as a second tab).

Arduino IDE settings (Tools menu): Board **ESP32S3 Dev Module**, Flash Size **4MB**, PSRAM **Disabled**, Partition Scheme **Default 4MB with spiffs**, USB CDC On Boot **Enabled**. Board package: "esp32 by Espressif Systems". No other libraries needed.

### Phone web page

- The unit runs its own open Wi-Fi hotspot, **Brakelight**. Join it and open **http://192.168.4.1**.
- It also joins your home Wi-Fi when in range (set it on the page under Network). Then open **http://brakelight.local** from your normal Wi-Fi.
- The page shows live speed and deceleration, BRAKE / BAR indicators, test buttons (flash bar, beep), settings saved in flash, a log of recent braking events, and a CAN monitor table.
- Once on home Wi-Fi, "brakelight" appears under Tools > Port in the Arduino IDE for uploads over Wi-Fi.

### Settings (changeable on the page)

| Setting | Default | Meaning |
|---|---|---|
| Bar ON at | -0.5 m/s² | Lights come on at or below this deceleration |
| Bar OFF above | -0.2 m/s² | Lights go off above this |
| Loop time | 100 ms | Main loop period |
| Brake input level | 1500 mV | Voltage at GP7 counted as factory brake light ON |
| Beeper | on | Beep when the lights come on from slowing |

### Test sketch

`firmware/tests/CAN_selftest/`: checks the ESP32 to transceiver path on the bench by sending a frame to itself. **It transmits, so never run it connected to the car.**

## Folders

```
firmware/   ESP32 sketches (v2.0) and the CAN self test
hardware/   KiCad schematic and PCB (laid out on a 2.54 mm grid, so it doubles as a perfboard wiring map)
docs/       datasheets, notes and photos
```

## History

This repository started as Brakelight_Shield (Adafruit ItsyBitsy M4, Seeed CAN shield with an MCP2515, level shifters, KiCad boards V3.0 / V4.0). Before that came an IMU-based version that could not reliably detect gentle braking. Those versions are still in this repository's commit history.
