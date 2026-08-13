# Contributing

Thanks for taking a look.

## Reporting a bad calibration

Run the `Calibrate` example and paste the output of `report()`. It includes the
six coefficients, the residual and the averaged raw reading for every target,
which is enough for anyone to reproduce the fit off the device. A description
of where the touches landed is not.

Also say:

* Board and core version
* Touch controller and display
* Display rotation at calibration time, and at the time it went wrong
* Whether any other device shares the SPI bus

A microSD socket sharing the bus with its chip select left floating is the most
common cause of readings that look like noise. The examples deselect it
explicitly for that reason.

## Pull requests

* Add a check to `SelfTest` for anything you change in the solver or the
  rotation handling, and paste the run output in the pull request
* Keep `TouchTune` free of touch controller code. Driver independence is the
  point, and a dependency on one chip would undo it
* Any change to the `TTCal` layout needs `TT_CAL_VERSION` bumped, so old stored
  records are rejected rather than misread
* Match the existing style: two-space indent, braces on the same line
* Comment the reasoning, not the mechanics

## Accuracy claims

Numbers must come from a real panel or from `SelfTest`, and the method must be
stated. When comparing against per-axis mapping, fit both models on the same
readings and score them on the same readings. Fitting one model on one dataset
and scoring it on another inflates the winner, which is easy to do by accident.

Say how many free parameters each model had. Affine has six against four, so
part of any gap is the extra freedom rather than a better description of the
panel, and a comparison that does not mention this is overselling.
