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
  checksum validation of each 32-byte frame. The atmospheric-environment
  fields are used by default; set `PM_USE_ATMOSPHERIC` to `0` for the CF=1
  fields.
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
  - `SD` (required by `DFRobot_GDL`)
  - `SoftwareSerial` (bundled with the AVR core)
- `Icon.h` (included) with the 48x48 XBM bitmap `logo48` shown on the start
  screen. The bundled file contains a demo logo and can be replaced by any
  48x48 XBM bitmap stored in `PROGMEM`.

## Build and upload

Arduino IDE: open `air-quality.ino`, install the libraries listed above,
select the board and port, then upload.

arduino-cli:

```bash
arduino-cli core install arduino:avr
arduino-cli lib install "DFRobot_GDL" "DHT sensor library for ESPx" "SD"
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
the numeric 0–500 index. A failed DHT22 read is printed as `--`.

## Air Quality Index

The AQI category follows the U.S. EPA breakpoints in 40 CFR Part 58,
Appendix G, including the PM2.5 revision effective 6 May 2024. The worse of the PM2.5 and PM10
categories determines the displayed category. Details and breakpoint tables
are given in
[docs/aqi.md](docs/aqi.md).

Readings are instantaneous concentrations from a low-cost optical sensor. The
EPA index is defined for 24-hour averages measured with reference methods, so
the displayed category is an indicative value only.

## Known limitations

- The AQI is computed from single readings rather than averaged
  concentrations (tracked in issue #13).
- The display shows the internal category digit, not the numeric 0–500 index
  (issue #14).
- Pin maps for boards other than AVR have not been verified (issue #9).

Planned work is listed in [ROADMAP.md](ROADMAP.md) and in the
[issue tracker](https://github.com/PrzemekPardel/air-quality/issues).

## Project structure

```
air-quality/
├── air-quality.ino        Firmware (single sketch)
├── Icon.h                 Start-screen logo (48x48 XBM, demo)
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
