# Roadmap

Items are grouped by priority. Each item has a corresponding GitHub issue
and milestone; discussion and progress are tracked there:
https://github.com/PrzemekPardel/air-quality/issues

## 1. Fixes (v1.1) – done

- [x] Add `Icon.h` to the repository so the sketch compiles from a clean checkout.
- [x] Initialise `AQI_COLOR` and keep it in a persistent variable.
- [x] Print current values on the serial port regardless of whether the
      display field was redrawn.
- [x] Handle failed DHT22 reads (`isnan`) and show `--` instead of `nan`.
- [x] Read the atmospheric-environment PM fields (bytes 9–14) or make the
      choice between CF=1 and ATM configurable.
- [x] Update PM2.5 AQI breakpoints to the 2024 EPA table.
- [x] Fix label for the 101–150 category ("Unhealthy for Sensitive Groups").

## 2. Code structure (v1.2)

- [ ] Move pin assignments and settings to `config.h`, with one block per
      supported board.
- [ ] Split the sketch into modules: `pm_sensor`, `climate_sensor`, `aqi`,
      `display`.
- [ ] Replace `String` concatenation with fixed buffers to reduce heap
      fragmentation on AVR.
- [ ] Unit tests for the AQI calculation and the SEN0177 frame parser that run
      on a PC (no hardware needed) in CI.

## 3. Measurement quality (v1.3)

- [ ] Rolling averages (1 min, 1 h) and NowCast-based AQI.
- [ ] Numeric AQI (0–500) by linear interpolation.
- [ ] Humidity correction of PM readings (for example a kappa-Köhler type
      correction using DHT22 RH).
- [ ] Sensor duty cycling (SET pin) to extend laser lifetime.
- [ ] Warm-up period after power-on.

## 4. Data logging and connectivity (v2.0)

- [ ] CSV logging to the microSD slot on the display module, with timestamps
      from an RTC.
- [ ] CSV/JSON output format on the serial port for direct import into
      analysis tools.
- [ ] ESP32 build with Wi-Fi upload (MQTT, InfluxDB, or Sensor.Community).
- [ ] Simple Python script for plotting logged data.

## 5. Hardware

- [ ] Enclosure design files (STL/STEP) with separated airflow for PM and
      temperature sensors.
- [ ] Wiring diagram (Fritzing or KiCad).
- [ ] Optional sensors: CO2 (SCD40/SCD41), barometric pressure (BME280).

## 6. Validation

- [ ] Co-location test against a reference station; publish the comparison
      and the derived calibration in `docs/`.
