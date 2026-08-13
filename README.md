# TouchTune

[![Compile Examples](https://github.com/ngk0/TouchTune/actions/workflows/compile-examples.yml/badge.svg)](https://github.com/ngk0/TouchTune/actions/workflows/compile-examples.yml)
[![License: MIT](https://img.shields.io/badge/license-MIT-blue.svg)](LICENSE)

Resistive touchscreen calibration that fits a full affine transform instead of
two independent axis ranges.

Stop copying `TS_MINX` / `TS_MAXX` / `TS_MINY` / `TS_MAXY` out of somebody
else's example and then working out by hand which axis is swapped and which is
inverted for your rotation. Tap five crosses. Everything else falls out of the
solve.

## The problem with four constants

The standard approach maps each axis on its own:

```cpp
x = map(rawY, TS_MINY, TS_MAXY, 0, tft.width());
y = map(rawX, TS_MAXX, TS_MINX, 0, tft.height());
```

That model cannot represent a panel whose axes are rotated or skewed relative
to the glass, which every resistive panel is to some degree. It also makes you
responsible for the swap and the two possible inversions, and getting one wrong
produces a display that responds to touch confidently and incorrectly.

That is not hypothetical. The line above is from a real sketch, and it is
wrong: on this panel raw x increases downward, so the inverted mapping put taps
in the wrong half of the screen vertically. Touching a target near the top of a
240 pixel screen reported y=203.

An affine transform has no such failure mode:

```
screenX = a * rawX + b * rawY + c
screenY = d * rawX + e * rawY + f
```

Swap, flip, rotation and skew are all just particular values of the six
coefficients. There is nothing left for you to get backwards.

## Measured

Five targets on an Adafruit 2.4" TFT FeatherWing (ILI9341 + STMPE610), driven
by a Feather M0. Both models fitted by least squares on the same readings, and
scored on those readings:

| Model | Parameters | RMS error | Worst target |
| --- | --- | --- | --- |
| Affine | 6 | **2.28 px** | **2.51 px** |
| Per-axis linear | 4 | 4.44 px | 6.06 px |

Roughly twice as accurate, and the worst case improves more than the average,
which is the part that decides whether a small button is reliable.

Be aware the affine model has six free parameters against four, so some of that
gap is the extra freedom rather than a better description of the panel. The
comparison is honest in that both were fitted and scored on identical data, but
it is not a held-out test.

The residual is also not all panel error. A person aiming at a cross is worth a
couple of pixels on its own, which puts a floor under these numbers.

## One calibration, four rotations

The rotation the fit was made at is stored with it. When the display rotation
changes, TouchTune converts through rotation 0 and re-emits in the current one,
so `setRotation(3)` needs no recalibration. Per-axis constants cannot do this:
each rotation swaps which panel axis feeds which screen axis and flips one of
them, so each needs its own set.

See the `RotationDemo` example.

## Install

Clone into your Arduino libraries folder:

```
git clone https://github.com/ngk0/TouchTune.git
```

Requires `Adafruit_GFX`. That is the only dependency, and it is only used to
draw the calibration targets. If you calibrate elsewhere and just want `map()`,
there is a headless `begin(width, height)`.

## Usage

TouchTune never talks to the touch controller. You read raw values from
whatever chip you have and hand them over, so STMPE610, TSC2007, XPT2046 and
bare resistive pins all work the same way.

Calibrating:

```cpp
TouchTune tt;

void setup() {
  tft.setRotation(1);
  tt.begin(&tft);
  tt.startCalibration(5);
}

void loop() {
  uint16_t rx, ry;
  if (panelIsTouched(&rx, &ry)) {
    tt.addSample(rx, ry);            // call repeatedly while held
  } else if (tt.samplesPending()) {
    if (tt.commitTarget() == TT_DONE)  // call once on release
      saveSomewhere(tt.calibration());
  }
}
```

Using it:

```cpp
tt.setCalibration(loadFromSomewhere());

int16_t x, y;
if (tt.map(rawX, rawY, &x, &y)) { /* x, y are screen pixels */ }
```

`TTCal` is plain old data with a magic number, a version and a CRC, so it goes
straight into FlashStorage, EEPROM, a file on SD, or across a wire.
`setCalibration()` rejects a record that fails any of those checks rather than
mapping touches to nonsense.

## API

| Method | Purpose |
| --- | --- |
| `begin(gfx)` | Bind to a display, read its geometry and rotation |
| `begin(w, h)` | Headless, no display needed |
| `startCalibration(points)` | Begin the routine and draw the first target |
| `addSample(rawX, rawY)` | Accumulate a reading for the current target |
| `samplesPending()` | Readings accumulated so far |
| `commitTarget()` | Average, store, advance. Returns `TT_DONE` when finished |
| `retryTarget()` | Step back and redo the previous target |
| `map(rawX, rawY, &x, &y)` | Raw reading to screen pixels |
| `calibration()` / `setCalibration()` | Persist and restore |
| `rmsError()` / `maxError()` | Fit residual in pixels |
| `worstTargetIndex()` | Which target was worst, for spotting a mistap |
| `sampleAt(i, &rawX, &rawY)` | The averaged reading recorded for target i |
| `report(Serial)` | Human readable dump of the fit and the readings |

## Averaging, and why release matters

`addSample()` is meant to be called repeatedly while the panel is held, and the
readings are averaged. This matters more than it sounds: the first and last
samples of a press are taken while contact pressure is still changing and are
the least trustworthy of the lot.

Commit on release rather than on a timer. A resistive controller keeps filling
its FIFO for as long as the panel is held, so a fixed window either commits
halfway through a slow press or misses a quick one. The examples detect release
by the FIFO staying empty for a few polls.

## Choosing a target count

Three is the minimum an affine solve needs, but the fit is then exact by
construction and the reported residual is zero regardless of how good it is.
Four leaves a single residual degree of freedom, which is barely better.

Five, the default, is the smallest count that tells you anything: four corners
and the centre. Nine is available if you want a stronger fit.

If one target's residual is far above the rest, `report()` says so and names
it. That is almost always a mistap, and redoing that one target with
`retryTarget()` beats accepting a fit skewed by it. Least squares spreads a bad
reading across the whole screen rather than isolating it near the corner where
it happened.

## Degenerate input

`commitTarget()` returns `TT_DEGENERATE` rather than a set of finite but
meaningless coefficients when the system is near singular. Collinear targets
land there, and so does a panel reporting a constant on one axis, which is what
a disconnected touch line looks like.

## Examples

| Example | Shows |
| --- | --- |
| `Calibrate` | Run the routine, save to FlashStorage, then draw where you touch |
| `UseCalibration` | Load a stored fit and hit-test three buttons |
| `RotationDemo` | One calibration, all four rotations |
| `SelfTest` | Runs the pipeline against a synthetic panel. No display or touch controller needed |

The examples target an Adafruit 2.4" TFT FeatherWing. Note they deselect the
microSD chip select explicitly: it shares the SPI bus and, left floating, the
card can drive MISO and corrupt every touch controller read.

## Verification status

The `SelfTest` example runs the whole pipeline against a synthetic panel model
on the target board, with no display and no touch controller. It generates raw
readings from a known transform, solves, and checks the recovered transform
against the model it came from. Current result on a Feather M0:

```
24 checks, 0 failures
ALL PASS
```

It covers the round trip on clean and noisy readings, noise suppression by
averaging, the rotation remap, `retryTarget()` discarding a bad reading rather
than folding it into the fit, rejection of collinear input, CRC and version
checks on stored records, and the unconfigured paths.

The solver is separately cross-checked against an independent host-side
implementation: both produce 2.28 px RMS on the same five readings taken from a
real panel.

Tapped through by hand on a Feather M0 with a 2.4" TFT FeatherWing: the
calibration routine, the fit, persistence and `map()`.

One thing has never had a real finger on it: the `RotationDemo` example. The
rotation maths underneath it is covered by the self test, but the sketch itself
has only been compiled. Reports welcome.

## Licence

MIT. See [LICENSE](LICENSE).
