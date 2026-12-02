# Firmware

- `Brakelight_ESP32_v2.0/`: the current sketch (CAN listen-only, brake logic, phone web page). Open `Brakelight_ESP32_v2.0.ino` in the Arduino IDE.
- `tests/CAN_selftest/`: bench test of the ESP32 to transceiver path. It transmits, so never run it connected to the car.

Each sketch lives in its own folder with a matching .ino name, as the Arduino IDE requires.
