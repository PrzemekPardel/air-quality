# Air Quality Index

## Current implementation

`refreshData()` assigns a category using PM2.5 and PM10 concentrations. A
category is selected only if both pollutants are at or below its upper
breakpoint, which is equivalent to reporting the worse of the two categories.

| Category (display text) | Internal index | PM2.5 upper bound (µg/m³) | PM10 upper bound (µg/m³) | EPA AQI range |
|-------------------------|---------------:|--------------------------:|-------------------------:|---------------|
| Good | 5 | 9.0 | 54 | 0–50 |
| Moderate | 4 | 35.4 | 154 | 51–100 |
| Unhealthy for Sensitive Groups (shown as "Unhealthy / Sensitive groups") | 3 | 55.4 | 254 | 101–150 |
| Unhealthy | 2 | 125.4 | 354 | 151–200 |
| Very Unhealthy (shown as "Danger") | 1 | 225.4 | 424 | 201–300 |
| Hazardous | 0 | above | above | 301–500 |

PM2.5 breakpoints follow the 2024 revision given below; PM10 breakpoints are
unchanged since EPA 454/B-18-007 (2018). Category colours follow the EPA
scheme (green, yellow, orange, red, purple, maroon).

## 2024 revision of PM2.5 breakpoints

Version 1.1.0 of the firmware uses the updated values.

In February 2024 the U.S. EPA lowered the primary annual PM2.5 standard from
12.0 to 9.0 µg/m³ and revised the PM2.5 AQI breakpoints; the change took effect
on 6 May 2024. PM10 breakpoints were not changed.

| Category | PM2.5 (2018) | PM2.5 (2024) |
|----------|--------------|--------------|
| Good | 0.0–12.0 | 0.0–9.0 |
| Moderate | 12.1–35.4 | 9.1–35.4 |
| Unhealthy for Sensitive Groups | 35.5–55.4 | 35.5–55.4 |
| Unhealthy | 55.5–150.4 | 55.5–125.4 |
| Very Unhealthy | 150.5–250.4 | 125.5–225.4 |
| Hazardous | ≥ 250.5 | ≥ 225.5 |

Source: 40 CFR Part 58, Appendix G, Table 2, as amended by the final rule of
6 March 2024 (89 FR 16202).

## Planned changes

1. Compute the numeric index (0–500) by linear interpolation within a category:

   ```
   I = (I_hi - I_lo) / (C_hi - C_lo) * (C - C_lo) + I_lo
   ```

   where `C` is the truncated concentration (PM2.5 to 0.1 µg/m³, PM10 to
   1 µg/m³) and `I_lo`, `I_hi`, `C_lo`, `C_hi` are the bounds of the category
   containing `C`. The reported AQI is the maximum of the PM2.5 and PM10
   sub-indices.
2. Base the index on a running mean (for example the NowCast algorithm or a
   simple 1-hour moving average) instead of a single reading.
3. Optionally offer the European Air Quality Index (EEA) bands as an
   alternative scale selected at compile time.

## Limitations

The EPA index is defined for 24-hour mean concentrations from reference or
equivalent monitors. Low-cost optical sensors such as the SEN0177 are
sensitive to relative humidity (hygroscopic particle growth above about
70 %RH) and to particle composition. Values shown by this device should be
treated as indicative and, where accuracy matters, compared against a
co-located reference station.
