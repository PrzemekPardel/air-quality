# Air Quality Monitor (Arduino)

Stand-alone particulate matter and climate monitor built on Arduino. The device
reads PM1.0, PM2.5 and PM10 mass concentrations from a laser scattering sensor
(DFRobot SEN0177), temperature and relative humidity from a DHT22, and shows the
values together with an Air Quality Index (AQI) category on a 240x240 IPS display.
All readings are also streamed over the USB serial port.

The firmware was written as a hardware companion to the Photometer PRO project
and is distributed under the MIT License.

## Features

- PM1.0, PM2.5 and PM10 readings (µg/m³) from the SEN0177 serial frame, with
  checksum validation of each 32-byte frame.
- Temperature (°C) and relative humidity (%) from a DHT22.
- AQI category (Good, Moderate, Unhealthy for Sensitive Groups, Unhealthy,
  Very Unhealthy, Hazardous) derived from PM2.5 and PM10 breakpoints, shown
  with a colour code.
- Partial screen refresh: only fields whose value has changed are redrawn,
  which removes flicker on the ST7789 panel.
- Serial output at 115200 baud, every 2 s, for logging on a PC.

## Hardware

| Component | Model | Notes |
|-----------|-------|-------|
| Microcontroller | Arduino Uno or compatible (AVR) | Pin map for ESP32/ESP8266 and SAM M0 is present in the code but has not been verified |
| PM sensor | DFRobot SEN0177 (PM2.5 laser dust sensor) | UART 9600 baud, 0–999 µg/m³, response time ≤ 10 s |
| Temperature and humidity | DHT22 (DFRobot SEN0137) | −40…80 °C ±0.5 °C, 0–100 %RH ±2 %RH |
| Display | DFRobot Fermion 1.54" 240x240 IPS TFT (ST7789) | SPI, 3.3–5 V |

Wiring, power and pin assignments are described in [docs/hardware.md](docs/hardware.md).

## Software requirements

- Arduino IDE 2.x or `arduino-cli`
- Libraries (all available in the Arduino Library Manager):
  - `DFRobot_GDL` (display driver)
  - `DHT sensor library for ESPx` (provides `DHTesp.h`)
  - `SoftwareSerial` (bundled with the AVR core)
- `Icon.h` with the 48x48 XBM bitmap `logo48` used on the start screen
  (see [Known issues](#known-issues)).

## Build and upload

Arduino IDE: open `air-quality.ino`, install the libraries listed above,
select the board and port, then upload.

arduino-cli:

```bash
arduino-cli core install arduino:avr
arduino-cli lib install "DFRobot_GDL" "DHT sensor library for ESPx"
arduino-cli compile --fqbn arduino:avr:uno .
arduino-cli upload  --fqbn arduino:avr:uno -p /dev/ttyACM0 .
```

## Serial output

Every 2 s the device prints one block of values:

```
PM2.5: 14
PM1.0: 9
PM10: 21
Temperature: 22.4
Humidity: 41.0%
AQI: 4
```

The `AQI` field is the internal category index (5 = Good … 0 = Hazardous), not
the numeric 0–500 index. Values that did not change since the previous cycle are
currently printed as empty strings; see [Known issues](#known-issues).

## Air Quality Index

The AQI category follows the U.S. EPA Technical Assistance Document for the
Reporting of Daily Air Quality (2018). The worse of the PM2.5 and PM10
categories determines the displayed category. Details, breakpoint tables and
the 2024 revision of the PM2.5 breakpoints are given in
[docs/aqi.md](docs/aqi.md).

Readings are instantaneous concentrations from a low-cost optical sensor. The
EPA index is defined for 24-hour averages measured with reference methods, so
the displayed category is an indicative value only.

## Known issues

- `Icon.h` (start-screen logo) is not in the repository, so the sketch does not
  compile from a clean checkout.
- `AQI_COLOR` is uninitialised when the category does not change between
  refresh cycles, so the category digit may be drawn in an undefined colour.
- Serial output shows an empty value for fields that did not change.
- The firmware uses the CF=1 ("standard particle") fields of the SEN0177
  frame (bytes 3–8). For ambient monitoring the "atmospheric environment"
  fields (bytes 9–14) are usually more appropriate.
- PM2.5 breakpoints predate the EPA revision effective 6 May 2024.
- No handling of failed DHT22 reads (NaN values are displayed as `nan`).

These items are tracked in [ROADMAP.md](ROADMAP.md).

## Project structure

```
air-quality/
├── air-quality.ino        Firmware (single sketch)
├── docs/
│   ├── hardware.md        Wiring, pin map, power
│   └── aqi.md             AQI method and breakpoint tables
├── .github/               CI workflow, issue and PR templates
├── CHANGELOG.md
├── CONTRIBUTING.md
├── ROADMAP.md
└── LICENSE
```

## Contributing

Bug reports, measurements from other hardware revisions and pull requests are
welcome. See [CONTRIBUTING.md](CONTRIBUTING.md).

## References

- DFRobot SEN0177 wiki: https://wiki.dfrobot.com/PM2.5_laser_dust_sensor_SKU_SEN0177
- U.S. EPA, Technical Assistance Document for the Reporting of Daily Air
  Quality – the Air Quality Index (AQI), EPA 454/B-18-007, 2018:
  https://www.airnow.gov/sites/default/files/2020-05/aqi-technical-assistance-document-sept2018.pdf
- 40 CFR Part 58, Appendix G (Uniform Air Quality Index), as amended 2024:
  https://www.law.cornell.edu/cfr/text/40/appendix-G_to_part_58

## License

MIT License, © 2022 Przemek Pardel. See [LICENSE](LICENSE).
