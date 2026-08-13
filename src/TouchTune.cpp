/*!
 * @file TouchTune.cpp
 *
 * MIT licensed. Copyright (c) 2026 Nate Kocher.
 */

#include "TouchTune.h"
#include <math.h>

#define TT_BG 0x0000
#define TT_DIM 0x39C7
#define TT_DONE_COL 0x2E8B
#define TT_LIVE 0xFE60
#define TT_TEXT 0xC618

// Targets are drawn on a 3x3 grid inset from the edges. Order is corners
// first, then centre, then edge midpoints: the first three are never collinear
// whatever the count, which is what the solve needs.
static const uint8_t TT_ORDER[TT_MAX_POINTS] = {0, 2, 6, 8, 4, 1, 3, 5, 7};

void TouchTune::begin(Adafruit_GFX *gfx) {
  _gfx = gfx;
  _rotation = gfx->getRotation() & 3;
  // Store geometry unrotated so a later rotation change is just a remap.
  if (_rotation & 1) {
    _nw = gfx->height();
    _nh = gfx->width();
  } else {
    _nw = gfx->width();
    _nh = gfx->height();
  }
}

void TouchTune::begin(uint16_t nativeW, uint16_t nativeH) {
  _gfx = nullptr;
  _nw = nativeW;
  _nh = nativeH;
}

bool TouchTune::startCalibration(uint8_t points) {
  if (points < 3 || points > TT_MAX_POINTS) return false;
  if (!_nw || !_nh) return false;
  _points = points;
  _index = 0;
  discardSamples();
  if (_gfx) {
    _rotation = _gfx->getRotation() & 3;
    drawCalibrationScreen();
  }
  return true;
}

void TouchTune::targetPosition(uint8_t i, int16_t *x, int16_t *y) const {
  const uint8_t cell = TT_ORDER[i];
  // Screen dimensions in the current rotation.
  const int16_t w = (_rotation & 1) ? _nh : _nw;
  const int16_t h = (_rotation & 1) ? _nw : _nh;
  // An eighth in from each edge. Closer than that and a resistive panel starts
  // to read non-linearly, which is exactly what the fit cannot absorb.
  const int16_t mx = w / 8, my = h / 8;
  const int16_t gx[3] = {mx, (int16_t)(w / 2), (int16_t)(w - 1 - mx)};
  const int16_t gy[3] = {my, (int16_t)(h / 2), (int16_t)(h - 1 - my)};
  *x = gx[cell % 3];
  *y = gy[cell / 3];
}

bool TouchTune::retryTarget() {
  if (_index == 0) return false;
  _index--;
  discardSamples();
  if (_gfx) drawCalibrationScreen();
  return true;
}

bool TouchTune::sampleAt(uint8_t i, float *rawX, float *rawY) const {
  if (i >= _index) return false;
  *rawX = _rawX[i];
  *rawY = _rawY[i];
  return true;
}

void TouchTune::addSample(uint16_t rawX, uint16_t rawY) {
  if (_pending == 0xFFFF) return;
  _accX += rawX;
  _accY += rawY;
  _pending++;
}

TTStatus TouchTune::commitTarget() {
  if (!_pending) return TT_NO_SAMPLES;

  _rawX[_index] = (float)_accX / _pending;
  _rawY[_index] = (float)_accY / _pending;
  discardSamples();

  if (++_index < _points) {
    if (_gfx) drawCalibrationScreen();
    return TT_MORE;
  }
  return solve() ? TT_DONE : TT_DEGENERATE;
}

bool TouchTune::solve() {
  // Least squares fit of screen = A * raw + offset, done on mean-centred data.
  // Centring matters: raw readings run to 4095, so the uncentred normal
  // equations carry terms around 1e8 and lose most of a float's mantissa
  // before the solve even starts.
  double mrx = 0, mry = 0, msx = 0, msy = 0;
  int16_t tx, ty;
  for (uint8_t i = 0; i < _points; i++) {
    targetPosition(i, &tx, &ty);
    mrx += _rawX[i];
    mry += _rawY[i];
    msx += tx;
    msy += ty;
  }
  mrx /= _points; mry /= _points;
  msx /= _points; msy /= _points;

  double sxx = 0, sxy = 0, syy = 0;
  double sxu = 0, syu = 0, sxv = 0, syv = 0;
  for (uint8_t i = 0; i < _points; i++) {
    targetPosition(i, &tx, &ty);
    const double dx = _rawX[i] - mrx, dy = _rawY[i] - mry;
    const double du = tx - msx, dv = ty - msy;
    sxx += dx * dx;
    sxy += dx * dy;
    syy += dy * dy;
    sxu += dx * du;
    syu += dy * du;
    sxv += dx * dv;
    syv += dy * dv;
  }

  const double det = sxx * syy - sxy * sxy;
  // Reject a near-singular system rather than returning coefficients that
  // happen to be finite. Collinear targets, or a panel reporting a constant on
  // one axis, both land here.
  if (sxx <= 0 || syy <= 0 || fabs(det) < 1e-9 * sxx * syy) return false;

  const double a = (sxu * syy - syu * sxy) / det;
  const double b = (syu * sxx - sxu * sxy) / det;
  const double d = (sxv * syy - syv * sxy) / det;
  const double e = (syv * sxx - sxv * sxy) / det;

  _cal.a = (float)a;
  _cal.b = (float)b;
  _cal.c = (float)(msx - a * mrx - b * mry);
  _cal.d = (float)d;
  _cal.e = (float)e;
  _cal.f = (float)(msy - d * mrx - e * mry);
  _cal.rotation = _rotation;
  _cal.points = _points;
  _cal.nativeW = _nw;
  _cal.nativeH = _nh;

  double sum = 0, worst = 0;
  _worst = 0;
  for (uint8_t i = 0; i < _points; i++) {
    targetPosition(i, &tx, &ty);
    const double px = a * _rawX[i] + b * _rawY[i] + _cal.c;
    const double py = d * _rawX[i] + e * _rawY[i] + _cal.f;
    const double err = sqrt((px - tx) * (px - tx) + (py - ty) * (py - ty));
    sum += err * err;
    if (err > worst) { worst = err; _worst = i; }
  }
  double rms = sqrt(sum / _points);
  if (rms > 655.0) rms = 655.0;
  if (worst > 655.0) worst = 655.0;
  _cal.rmsError = (uint16_t)(rms * 100.0);
  _cal.maxError = (uint16_t)(worst * 100.0);

  _cal.magic = TT_CAL_MAGIC;
  _cal.version = TT_CAL_VERSION;
  _cal.crc = crc();
  return true;
}

uint16_t TouchTune::crc() const {
  // CRC16-CCITT over everything after the crc field. The range stops at the
  // last member rather than running to sizeof(TTCal), so trailing padding
  // cannot make a valid record fail to verify.
  const uint8_t *p = (const uint8_t *)&_cal.a;
  const uint8_t *end = (const uint8_t *)&_cal.maxError + sizeof(_cal.maxError);
  uint16_t c = 0xFFFF;
  while (p < end) {
    c ^= (uint16_t)(*p++) << 8;
    for (uint8_t i = 0; i < 8; i++)
      c = (c & 0x8000) ? (uint16_t)((c << 1) ^ 0x1021) : (uint16_t)(c << 1);
  }
  return c;
}

bool TouchTune::setCalibration(const TTCal &cal) {
  if (cal.magic != TT_CAL_MAGIC || cal.version != TT_CAL_VERSION) return false;
  const TTCal saved = _cal;
  _cal = cal;
  if (crc() != cal.crc) {
    _cal = saved;
    return false;
  }
  if (!_nw || !_nh) {   // begin() not called, adopt the stored geometry
    _nw = cal.nativeW;
    _nh = cal.nativeH;
  }
  return true;
}

bool TouchTune::map(uint16_t rawX, uint16_t rawY, int16_t *x, int16_t *y) const {
  if (_cal.magic != TT_CAL_MAGIC) return false;

  const float fx = _cal.a * rawX + _cal.b * rawY + _cal.c;
  const float fy = _cal.d * rawX + _cal.e * rawY + _cal.f;
  int32_t sx = (int32_t)lroundf(fx);
  int32_t sy = (int32_t)lroundf(fy);

  const uint8_t now = _gfx ? (_gfx->getRotation() & 3) : _rotation;
  if (now != _cal.rotation) {
    // Go through rotation 0 rather than deriving a direct rotation-to-rotation
    // formula for each of the twelve pairs. The two conversions below are the
    // ones Adafruit_GFX itself applies, so they are easy to check against it.
    const int32_t W = _cal.nativeW, H = _cal.nativeH;
    int32_t nx, ny;
    switch (_cal.rotation) {
      case 1:  nx = W - 1 - sy; ny = sx;         break;
      case 2:  nx = W - 1 - sx; ny = H - 1 - sy; break;
      case 3:  nx = sy;         ny = H - 1 - sx; break;
      default: nx = sx;         ny = sy;         break;
    }
    switch (now) {
      case 1:  sx = ny;         sy = W - 1 - nx; break;
      case 2:  sx = W - 1 - nx; sy = H - 1 - ny; break;
      case 3:  sx = H - 1 - ny; sy = nx;         break;
      default: sx = nx;         sy = ny;         break;
    }
  }

  const int32_t w = (now & 1) ? _cal.nativeH : _cal.nativeW;
  const int32_t h = (now & 1) ? _cal.nativeW : _cal.nativeH;
  if (sx < 0) sx = 0; else if (sx > w - 1) sx = w - 1;
  if (sy < 0) sy = 0; else if (sy > h - 1) sy = h - 1;

  *x = (int16_t)sx;
  *y = (int16_t)sy;
  return true;
}

void TouchTune::drawCalibrationScreen() {
  if (!_gfx) return;
  const int16_t w = _gfx->width(), h = _gfx->height();
  _gfx->fillScreen(TT_BG);

  _gfx->setTextSize(1);
  _gfx->setTextColor(TT_TEXT);
  _gfx->setCursor(w / 2 - 54, h / 2 - 14);
  _gfx->print(F("Touch calibration"));
  _gfx->setCursor(w / 2 - 54, h / 2 + 2);
  _gfx->print(F("Target "));
  _gfx->print(_index + 1);
  _gfx->print('/');
  _gfx->print(_points);
  _gfx->setCursor(w / 2 - 54, h / 2 + 16);
  _gfx->print(F("Hold on the cross, then lift"));

  int16_t tx, ty;
  for (uint8_t i = 0; i < _points; i++) {
    targetPosition(i, &tx, &ty);
    const uint16_t col = (i < _index) ? TT_DONE_COL : (i == _index ? TT_LIVE : TT_DIM);
    _gfx->drawFastHLine(tx - 8, ty, 17, col);
    _gfx->drawFastVLine(tx, ty - 8, 17, col);
    _gfx->drawCircle(tx, ty, i == _index ? 6 : 4, col);
  }
}

void TouchTune::report(Print &out) const {
  if (_cal.magic != TT_CAL_MAGIC) {
    out.println(F("TouchTune: no calibration"));
    return;
  }
  out.println(F("TouchTune calibration"));
  out.print(F("  screenX = ")); out.print(_cal.a, 6);
  out.print(F(" * rawX + ")); out.print(_cal.b, 6);
  out.print(F(" * rawY + ")); out.println(_cal.c, 3);
  out.print(F("  screenY = ")); out.print(_cal.d, 6);
  out.print(F(" * rawX + ")); out.print(_cal.e, 6);
  out.print(F(" * rawY + ")); out.println(_cal.f, 3);
  out.print(F("  rotation ")); out.print(_cal.rotation);
  out.print(F("   native ")); out.print(_cal.nativeW);
  out.print('x'); out.print(_cal.nativeH);
  out.print(F("   points ")); out.println(_cal.points);
  out.print(F("  residual rms ")); out.print(rmsError(), 2);
  out.print(F(" px, worst ")); out.print(maxError(), 2);
  out.println(F(" px"));
  // Dumped so a fit can be reproduced off the device, and so a bug report can
  // carry the readings rather than a description of them.
  int16_t tx, ty;
  float rx, ry;
  for (uint8_t i = 0; i < _index; i++) {
    if (!sampleAt(i, &rx, &ry)) break;
    targetPosition(i, &tx, &ty);
    out.print(F("  target ")); out.print(tx); out.print(',');
    out.print(ty);
    out.print(F("  raw ")); out.print(rx, 1); out.print(',');
    out.println(ry, 1);
  }
  if (_cal.points < 5) {
    // With three targets the affine fit is exact by construction and with four
    // it has a single residual degree of freedom, so a small number there says
    // nothing about how well the panel is modelled.
    out.println(F("  (fewer than 5 targets: residual is not meaningful)"));
  } else if (maxError() > 2.0f * rmsError()) {
    int16_t wx, wy;
    targetPosition(_worst, &wx, &wy);
    out.print(F("  target ")); out.print(_worst + 1);
    out.print(F(" at ")); out.print(wx); out.print(','); out.print(wy);
    out.println(F(" is well outside the rest, likely a mistap"));
  }
}
