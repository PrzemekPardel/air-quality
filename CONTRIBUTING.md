# Contributing

Thank you for your interest in the project. This document describes how to
report problems, propose changes and submit code.

## Reporting a problem

Open an issue using the *Bug report* template. Please include:

- board model and Arduino core version,
- versions of `DFRobot_GDL` and `DHT sensor library for ESPx`,
- what you expected and what happened,
- serial output, and a photo of the display if relevant.

## Proposing a feature

Open an issue using the *Feature request* template and describe the use case
before writing code. For larger changes, check [ROADMAP.md](ROADMAP.md) first.

## Submitting a pull request

1. Fork the repository and create a branch from `main`
   (`fix/short-description` or `feature/short-description`).
2. Keep each pull request focused on one change.
3. Make sure the sketch compiles for Arduino Uno:
   ```bash
   arduino-cli compile --fqbn arduino:avr:uno .
   ```
   The same check runs automatically in GitHub Actions.
4. If the change affects measurements, describe how it was tested
   (hardware used, duration, reference instrument if any).
5. Update `CHANGELOG.md` under *Unreleased* and, where relevant, the
   documentation in `docs/`.

## Coding conventions

- Indentation: 2 spaces, no tabs.
- Constants and pin numbers as `#define` or `constexpr` in one place, not
  repeated in the code.
- Avoid dynamic allocation (`String`, `new`) in `loop()` on AVR targets.
- Comment non-obvious decisions, especially sensor protocol details and
  formula sources.

## Commit messages

Use the imperative mood and a short summary line (max. 72 characters),
for example `Fix uninitialised AQI colour`. Add a body when the reason for
the change is not obvious from the diff.

## License

By contributing you agree that your contributions are licensed under the
MIT License of this project.
