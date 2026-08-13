/*!
 * @file TouchTune.h
 *
 * Resistive touchscreen calibration that solves for a full affine transform
 * instead of two independent axis ranges.
 *
 * The usual approach stores four constants (TS_MINX, TS_MAXX, TS_MINY,
 * TS_MAXY) and maps each axis separately. That cannot represent a panel whose
 * axes are rotated or skewed relative to the glass, and it forces you to work
 * out by hand whether either axis is swapped or inverted for your rotation.
 * An affine fit absorbs all of it: swap, flip, rotation and skew fall out of
 * the solve, so you never reason about panel orientation again.
 *
 * MIT licensed. Copyright (c) 2026 Nate Kocher.
 */

#ifndef TOUCHTUNE_H
#define TOUCHTUNE_H

#include <Arduino.h>
#include <Adafruit_GFX.h>

/*! Result of committing a calibration target. */
enum TTStatus {
  TT_MORE,      //!< Target accepted, more remain.
  TT_DONE,      //!< Last target accepted and the fit succeeded.
  TT_NO_SAMPLES,//!< commitTarget() called with nothing accumulated.
  TT_DEGENERATE //!< Points were collinear or identical; the fit is unusable.
};

/*!
 * @brief Stored calibration.
 *
 * Maps a raw panel reading to screen coordinates in the rotation the
 * calibration was performed at:
 *
 *     screenX = a * rawX + b * rawY + c
 *     screenY = d * rawX + e * rawY + f
 *
 * Plain old data, so it can be written straight to FlashStorage, EEPROM, a
 * file on SD, or sent over the wire.
 */
struct TTCal {
  uint32_t magic;    //!< TT_CAL_MAGIC when valid.
  uint16_t version;  //!< Layout version.
  uint16_t crc;      //!< CRC16 over everything after this field.
  float a, b, c;     //!< Row one of the affine transform.
  float d, e, f;     //!< Row two.
  uint8_t rotation;  //!< Display rotation the fit was made at.
  uint8_t points;    //!< Number of targets used.
  uint16_t nativeW;  //!< Native (rotation 0) display width.
  uint16_t nativeH;  //!< Native display height.
  uint16_t rmsError; //!< Fit residual, hundredths of a pixel.
  uint16_t maxError; //!< Worst single-target residual, hundredths of a pixel.
};

#define TT_CAL_MAGIC 0x54544331UL  // "TTC1"
#define TT_CAL_VERSION 1
#define TT_MAX_POINTS 9

/*!
 * @brief Affine touchscreen calibration with an on-screen target routine.
 *
 * Driver agnostic. TouchTune never talks to the touch controller; you read raw
 * values from whatever chip you have (STMPE610, TSC2007, bare resistive pins)
 * and hand them over.
 *
 * Calibrating:
 * @code
 *   tt.begin(&tft);
 *   tt.startCalibration(5);
 *   // then, each loop:
 *   if (panelIsTouched()) tt.addSample(rawX, rawY);       // while held
 *   else if (tt.samplesPending()) {
 *     if (tt.commitTarget() == TT_DONE) saveSomewhere(tt.calibration());
 *   }
 * @endcode
 *
 * Using it:
 * @code
 *   tt.setCalibration(loadFromSomewhere());
 *   int16_t x, y;
 *   tt.map(rawX, rawY, &x, &y);
 * @endcode
 */
class TouchTune {
public:
  /*!
   * @brief Bind to a display and read its geometry.
   *
   * Native dimensions are derived from the current rotation, so call this
   * after setRotation(). Drawing is only used by the calibration routine; if
   * you only ever call map(), a display is not required.
   */
  void begin(Adafruit_GFX *gfx);

  /*!
   * @brief Set geometry without a display, for headless use.
   * @param nativeW Display width at rotation 0.
   * @param nativeH Display height at rotation 0.
   */
  void begin(uint16_t nativeW, uint16_t nativeH);

  /*!
   * @brief Start the calibration routine and draw the first target.
   *
   * @param points 3 to 9. Three is the minimum for an affine solve, but the
   *        fit is then exact by construction and the reported residual is
   *        meaningless. Five (four corners plus centre) is the default and the
   *        smallest count that tells you anything about fit quality.
   * @return false if points is out of range or begin() was never called.
   */
  bool startCalibration(uint8_t points = 5);

  /*!
   * @brief Accumulate one raw reading for the current target.
   *
   * Call repeatedly while the panel is held. Readings are averaged, which
   * matters more than it sounds: a resistive panel's first and last samples of
   * a press are taken while contact pressure is still changing and are the
   * least trustworthy of the lot.
   */
  void addSample(uint16_t rawX, uint16_t rawY);

  /*! @brief Number of readings accumulated for the current target. */
  uint16_t samplesPending() const { return _pending; }

  /*!
   * @brief Average the pending readings, store them, and advance.
   *
   * Call on release. Returns TT_DONE once the last target is accepted and the
   * fit has succeeded, at which point calibration() is valid.
   */
  TTStatus commitTarget();

  /*! @brief Discard pending readings for the current target. */
  void discardSamples() { _pending = 0; _accX = _accY = 0; }

  /*!
   * @brief Step back and re-collect the previous target.
   *
   * For the tap that missed. Least squares spreads one bad reading across the
   * whole fit rather than isolating it, so a single fumbled target degrades
   * accuracy everywhere on the screen, not just near that corner.
   *
   * @return false if nothing has been committed yet.
   */
  bool retryTarget();

  /*! @brief Index of the target being collected, 0 based. */
  uint8_t currentTarget() const { return _index; }

  /*! @brief Total targets in this calibration run. */
  uint8_t targetCount() const { return _points; }

  /*! @brief Screen position of target i in the current run. */
  void targetPosition(uint8_t i, int16_t *x, int16_t *y) const;

  /*!
   * @brief The averaged raw reading recorded for target i.
   *
   * Valid for targets already committed in the current run. Useful for
   * diagnostics, for including in a bug report, and for anyone who wants to
   * run their own fit over the same readings.
   *
   * @return false if i has not been collected yet.
   */
  bool sampleAt(uint8_t i, float *rawX, float *rawY) const;

  /*!
   * @brief Map a raw reading to screen coordinates.
   *
   * Accounts for a rotation change since calibration, so a calibration made in
   * landscape stays correct after setRotation(0). Results are clamped to the
   * screen.
   *
   * @return false if no valid calibration is loaded, in which case the outputs
   *         are untouched.
   */
  bool map(uint16_t rawX, uint16_t rawY, int16_t *x, int16_t *y) const;

  /*! @brief True once a valid calibration is loaded or solved. */
  bool ready() const { return _cal.magic == TT_CAL_MAGIC; }

  /*! @brief The current calibration, ready to persist. */
  const TTCal &calibration() const { return _cal; }

  /*!
   * @brief Load a stored calibration.
   * @return false if the magic number, version or CRC does not check out, in
   *         which case the previous calibration is left alone.
   */
  bool setCalibration(const TTCal &cal);

  /*! @brief Discard the current calibration. */
  void clear() { _cal.magic = 0; }

  /*! @brief Fit residual in pixels, RMS across targets. */
  float rmsError() const { return _cal.rmsError / 100.0f; }

  /*! @brief Worst single-target residual in pixels. */
  float maxError() const { return _cal.maxError / 100.0f; }

  /*!
   * @brief Which target accounted for the worst residual.
   *
   * Valid after a successful solve. If one target is much worse than the rest
   * it was probably mistapped, and redoing that one is quicker and better than
   * accepting a fit skewed by it.
   */
  uint8_t worstTargetIndex() const { return _worst; }

  /*!
   * @brief Tell the library the display rotation changed.
   *
   * Only needed if you rotate the display without going through the
   * Adafruit_GFX object passed to begin(). map() reads the rotation from that
   * object when one is available.
   */
  void setRotation(uint8_t r) { _rotation = r & 3; }

  /*! @brief Print the calibration to a stream in a human readable form. */
  void report(Print &out) const;

  /*!
   * @brief Draw the current target, and the completed ones dimmed.
   *
   * Called for you by startCalibration() and commitTarget(). Exposed so you
   * can repaint after drawing over the screen yourself.
   */
  void drawCalibrationScreen();

private:
  bool solve();
  uint16_t crc() const;

  Adafruit_GFX *_gfx = nullptr;
  uint16_t _nw = 0, _nh = 0;   // native, rotation 0
  uint8_t _rotation = 0;

  TTCal _cal = {};

  uint8_t _points = 0, _index = 0, _worst = 0;
  uint16_t _pending = 0;
  uint32_t _accX = 0, _accY = 0;
  float _rawX[TT_MAX_POINTS], _rawY[TT_MAX_POINTS];
};

#endif // TOUCHTUNE_H
