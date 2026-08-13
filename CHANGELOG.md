# Changelog

All notable changes to this project are documented here.

The format follows [Keep a Changelog](https://keepachangelog.com/en/1.1.0/) and
this project uses [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

## [1.0.0]

First release.

### Added

* Affine calibration solved by least squares from an on-screen target routine,
  replacing the usual four per-axis constants
* Mean-centred normal equations, because raw readings run to 4095 and the
  uncentred system carries terms around 1e8, losing most of a float's mantissa
  before the solve starts
* Rotation independence: the fit records the rotation it was made at and `map()`
  converts through rotation 0, so one calibration serves all four
* `TTCal`, a plain-old-data record with magic number, version and CRC16, so it
  can be written to FlashStorage, EEPROM, SD or sent over a wire
* Sample averaging across a press, committed on release rather than on a timer
* `retryTarget()` for redoing a mistapped target
* Residual reporting in pixels, with the worst target named when it stands well
  clear of the rest
* `TT_DEGENERATE` for near-singular input, instead of returning finite but
  meaningless coefficients
* Driver agnostic: no touch controller code at all, so STMPE610, TSC2007,
  XPT2046 and bare resistive pins all work
* Examples: `Calibrate`, `UseCalibration`, `RotationDemo`, `SelfTest`
* `SelfTest` runs the whole pipeline against a synthetic panel model on the
  target board with no display or touch controller attached, so the library can
  be checked on hardware without anyone present to tap the screen

### Notes

Measured on an Adafruit 2.4" TFT FeatherWing driven by a Feather M0, five
targets, both models fitted and scored on the same readings:

| Model | RMS | Worst |
| --- | --- | --- |
| Affine, 6 parameters | 2.28 px | 2.51 px |
| Per-axis linear, 4 parameters | 4.44 px | 6.06 px |

The on-device solver and an independent host-side implementation agree to the
reported precision on that data.
