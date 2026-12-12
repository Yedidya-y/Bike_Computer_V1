# ESP32 Smart Bike Computer

A bike computer built on the ESP32. It reads speed and cadence sensors over Bluetooth Low Energy, tracks position with GPS, and looks ahead on a GPX route to suggest a gear change **before** a climb starts.

## How it works

```mermaid
flowchart LR
    S[Speed sensor] -- BLE --> E[ESP32]
    C[Cadence sensor] -- BLE --> E
    G[GPS module] -- UART --> E
    R[GPX route on SD card] -- SPI --> E
    E -- I2C --> D[OLED display]
    E -- USB --> M[Serial monitor]
```

1. **Sensors:** the ESP32 connects to two sensors that use the standard Cycling Speed and Cadence (CSC) service and decodes their raw notification packets.
2. **RPM:** wheel and crank RPM come from the change in revolution count and event time between packets, including counter wrap-around.
3. **Gear ratio:** wheel RPM divided by crank RPM.
4. **Climb look-ahead:** every 10 seconds the firmware finds the rider's position on the route (within 25 m) and measures the elevation change over the next 100 m.
5. **Alert:** if the route climbs more than 5 m in that distance and cadence is above 70 RPM, the display shows `SHIFT DOWN!`.

Design choices:

- BLE connections run in their own FreeRTOS task, because connecting to a sleeping sensor can block for seconds. Sensors that disconnect are reconnected automatically.
- The main loop uses `millis()` timers instead of `delay()`.
- Wheel and crank RPM return to zero after 3 seconds without a new revolution, since the sensors do not report a stop explicitly.

## Status

| Feature | State |
| --- | --- |
| BLE speed and cadence decoding | Implemented |
| Gear ratio calculation | Implemented |
| GPS position | Implemented |
| GPX climb look-ahead and shift alert | Implemented |
| Speed in km/h | Planned |
| Live slope from GPS altitude | Planned |
| GPX upload over Wi-Fi | Planned |
| Drivetrain wear analysis | Planned |

The current version compiles for the ESP32, and its packet decoding, stop detection and route look-ahead were checked with simulated data. It has not been tested on the complete hardware yet.

## Hardware

| Part | Interface | ESP32 pins |
| --- | --- | --- |
| SSD1306 OLED, 128x64, address `0x3C` | I2C | Board default SDA / SCL |
| GPS module (NMEA, 9600 baud) | UART | RX 16, TX 17 |
| SD card module | SPI | CS 5, board default SCK / MISO / MOSI |
| BLE speed sensor and BLE cadence sensor | BLE (CSC, `0x1816`) | - |

## Getting started

1. Install the ESP32 board package in the Arduino IDE. Version 3.3.7 was used for the build.
2. Install these libraries: **Adafruit GFX**, **Adafruit SSD1306**, **TinyGPSPlus**.
3. Open `project_bike_computer/project_bike_computer.ino` and set `SPEED_SENSOR_ADDRESS` and `CADENCE_SENSOR_ADDRESS` to your own sensors' BLE addresses. If your sensors use public addresses, set `SENSOR_ADDRESS_TYPE` to `0`.
4. Save your route as `route.gpx` in the root of the SD card.
5. Select **ESP32 Dev Module**, upload the sketch and open the Serial Monitor at 115200 baud.

## Known limitations

- The GPX file needs line breaks between track points. Files saved as one long line are not supported.
- The SD card is only detected at startup.
- On routes that pass the same place twice, the first matching point is used.

## License

[MIT](LICENSE)
