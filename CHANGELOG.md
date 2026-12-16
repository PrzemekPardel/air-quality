# Changelog

All notable changes to this project are documented in this file.
The format follows [Keep a Changelog](https://keepachangelog.com/en/1.1.0/)
and the project uses [Semantic Versioning](https://semver.org/).

## [Unreleased]

## [1.1.0] - 2026-12-16

### Added
- `Icon.h` with a demo 48x48 start-screen logo (#2).
- Compile-time option `PM_USE_ATMOSPHERIC` to select the SEN0177 data fields.
- Project documentation: README, hardware description, AQI method.
- Contribution guidelines, roadmap, issue and pull request templates.
- GitHub Actions workflow that compiles the sketch for Arduino Uno.

### Changed
- PM readings now use the atmospheric-environment fields of the SEN0177
  frame by default (#6).
- PM2.5 AQI breakpoints updated to the EPA revision effective 6 May 2024 (#7).
- Category 101–150 labelled "Unhealthy / Sensitive groups" (#8); AQI colours
  aligned with the EPA scheme (red, purple, maroon for the three highest
  categories).
- Corrected the file name and serial pin numbers in the header comments.

### Fixed
- Uninitialised AQI colour when the category did not change (#3).
- Serial output printed empty values for unchanged readings (#4).
- Failed DHT22 reads were shown as `nan`; now shown as `--` (#5).

## [1.01a] - 2022-10-03

### Added
- First published firmware: SEN0177 PM1.0/PM2.5/PM10 readout, DHT22
  temperature and humidity, AQI category on ST7789 240x240 display,
  serial output.
