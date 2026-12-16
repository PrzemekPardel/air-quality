# Changelog

All notable changes to this project are documented in this file.
The format follows [Keep a Changelog](https://keepachangelog.com/en/1.1.0/)
and the project uses [Semantic Versioning](https://semver.org/).

## [Unreleased]

### Added
- Project documentation: README, hardware description, AQI method.
- Contribution guidelines, roadmap, issue and pull request templates.
- GitHub Actions workflow that compiles the sketch for Arduino Uno.

### Changed
- Corrected the file name and serial pin numbers in the header comments of
  `air-quality.ino`.

## [1.01a] - 2022-10-03

### Added
- First published firmware: SEN0177 PM1.0/PM2.5/PM10 readout, DHT22
  temperature and humidity, AQI category on ST7789 240x240 display,
  serial output.
