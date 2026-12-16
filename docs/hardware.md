# Hardware

## Bill of materials

| Qty | Part | Supplier code |
|-----|------|---------------|
| 1 | Arduino Uno R3 (or compatible AVR board) | – |
| 1 | PM2.5 laser dust sensor with adapter board | DFRobot SEN0177 |
| 1 | DHT22 temperature and humidity sensor | DFRobot SEN0137 |
| 1 | Fermion 1.54" 240x240 IPS TFT with microSD slot (ST7789) | DFRobot DFR0649 |
| – | Jumper wires, 5 V USB supply (≥ 500 mA recommended) | – |

## Pin map (AVR, default build)

The values below are taken directly from `air-quality.ino`.

| Signal | Arduino pin | Peripheral pin |
|--------|-------------|----------------|
| PM sensor UART RX (SoftwareSerial) | D7 | SEN0177 TX |
| PM sensor UART TX (SoftwareSerial) | D8 | SEN0177 RX |
| PM sensor SET (HIGH = running, LOW = sleep) | D5 | SEN0177 SET |
| DHT22 data | D6 | DHT22 DATA |
| TFT DC | D2 | DC |
| TFT CS | D3 | CS |
| TFT RST | D4 | RST |
| TFT MOSI (hardware SPI) | D11 | MOSI |
| TFT MISO (hardware SPI) | D12 | MISO |
| TFT SCK (hardware SPI) | D13 | SCK |
| 5 V | 5V | VCC of all modules |
| GND | GND | GND of all modules |

For other architectures the code selects these TFT pins:

| Board | DC | CS | RST |
|-------|----|----|-----|
| SAM M0 (`ARDUINO_SAM_ZERO`) | 7 | 5 | 6 |
| ESP32 / ESP8266 | D2 | D6 | D3 |

These alternative maps collide with pins used by the PM sensor and the DHT22
(D5–D8) and have not been tested. A separate pin configuration per board is
listed in the roadmap.

## Power

The SEN0177 fan and laser draw roughly 100 mA in operation; the display draws
about 17 mA. A USB port or a 5 V adapter rated at 500 mA or more is sufficient.
The sensor is kept permanently on (SET held HIGH); a duty-cycled mode would
extend the lifetime of the laser diode and reduce power consumption.

## Mounting notes

- Keep the inlet and outlet of the SEN0177 unobstructed and away from the DHT22
  so the fan does not bias the temperature reading.
- Place the DHT22 outside any enclosure that contains the board and display,
  which warm up during operation.
- Allow about 30 s after power-on before taking the PM readings as valid; the
  fan needs time to establish a stable flow.
