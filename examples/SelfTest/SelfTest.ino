// SelfTest - exercise the whole calibration pipeline with synthetic readings.
//
// No display and no touch controller required. A known panel model generates
// raw readings for each target, the library solves for the transform, and the
// recovered transform is checked against the model it was built from.
//
// Runs on any board with a serial port. Results print at 115200 baud, and the
// last line is either "ALL PASS" or a failure count, which makes this usable
// as an automated check rather than something you read.

#include <TouchTune.h>

TouchTune tt;

#define NATIVE_W 240
#define NATIVE_H 320
#define TOL 1.5f   // pixels

static uint16_t failures = 0;
static uint16_t checks = 0;

static void check(bool ok, const char *what) {
  checks++;
  if (!ok) failures++;
  Serial.print(ok ? F("  pass  ") : F("  FAIL  "));
  Serial.println(what);
}

// A deliberately awkward panel: axes swapped relative to the screen, a skew
// term on each, and neither axis inverted the way most examples assume. A
// per-axis min/max calibration cannot represent this. The affine fit should
// recover it exactly, noise aside.
static void panelModel(int16_t sx, int16_t sy, float *rx, float *ry) {
  *rx = 350.0f + 13.90f * sy + 0.55f * sx;
  *ry = 240.0f + 10.70f * sx - 0.80f * sy;
}

// Deterministic jitter, so a failure is reproducible. Math.random would make
// this test tell a different story every run.
static uint32_t lcg = 12345;
static float jitter(float amplitude) {
  lcg = lcg * 1103515245u + 12345u;
  return (((lcg >> 16) & 0xFF) / 255.0f - 0.5f) * 2.0f * amplitude;
}

// Drives one full calibration run through the public API, the same way a
// sketch with a real panel would: many samples per target, committed on
// release.
static TTStatus runCalibration(uint8_t points, float noise) {
  tt.setRotation(1);
  if (!tt.startCalibration(points)) return TT_DEGENERATE;

  TTStatus st = TT_MORE;
  for (uint8_t i = 0; i < points; i++) {
    int16_t tx, ty;
    tt.targetPosition(i, &tx, &ty);
    float rx, ry;
    panelModel(tx, ty, &rx, &ry);
    for (uint8_t s = 0; s < 12; s++)
      tt.addSample((uint16_t)(rx + jitter(noise)), (uint16_t)(ry + jitter(noise)));
    st = tt.commitTarget();
  }
  return st;
}

static void testRoundTrip() {
  Serial.println(F("round trip, 5 targets, clean readings"));
  check(runCalibration(5, 0.0f) == TT_DONE, "solve succeeds");
  check(tt.ready(), "calibration is ready");

  // Points deliberately away from the targets, so this measures the transform
  // rather than replaying the fit's own inputs.
  const int16_t probe[][2] = {{10, 10}, {160, 120}, {300, 20}, {60, 230}, {319, 239}};
  float worst = 0;
  for (uint8_t i = 0; i < 5; i++) {
    float rx, ry;
    panelModel(probe[i][0], probe[i][1], &rx, &ry);
    int16_t x, y;
    tt.map((uint16_t)rx, (uint16_t)ry, &x, &y);
    const float dx = x - probe[i][0], dy = y - probe[i][1];
    const float err = sqrtf(dx * dx + dy * dy);
    if (err > worst) worst = err;
  }
  Serial.print(F("  worst off-target error ")); Serial.print(worst, 2);
  Serial.println(F(" px"));
  check(worst < TOL, "untrained points map within tolerance");
}

static void testNoise() {
  Serial.println(F("round trip, 5 targets, noisy readings"));
  check(runCalibration(5, 12.0f) == TT_DONE, "solve succeeds under noise");
  Serial.print(F("  residual rms ")); Serial.print(tt.rmsError(), 2);
  Serial.print(F(" px, worst ")); Serial.print(tt.maxError(), 2);
  Serial.println(F(" px"));
  // Twelve samples per target averaged: the noise should mostly cancel, so a
  // residual anywhere near the raw amplitude means the averaging is broken.
  check(tt.rmsError() < 3.0f, "averaging suppresses sample noise");
}

static void testRotation() {
  Serial.println(F("rotation independence"));
  runCalibration(5, 0.0f);

  const int16_t sx = 100, sy = 60;   // a point in rotation 1 coordinates
  float rx, ry;
  panelModel(sx, sy, &rx, &ry);

  int16_t x, y;
  tt.setRotation(1);
  tt.map((uint16_t)rx, (uint16_t)ry, &x, &y);
  check(abs(x - sx) <= 2 && abs(y - sy) <= 2, "rotation 1 maps as calibrated");

  // Rotation 1 to rotation 0 is the transform Adafruit_GFX applies in reverse:
  // native x is (width - 1 - screenY), native y is screenX.
  tt.setRotation(0);
  tt.map((uint16_t)rx, (uint16_t)ry, &x, &y);
  const int16_t wantX = NATIVE_W - 1 - sy, wantY = sx;
  Serial.print(F("  rotation 0 gives ")); Serial.print(x); Serial.print(',');
  Serial.print(y);
  Serial.print(F("  expected ")); Serial.print(wantX); Serial.print(',');
  Serial.println(wantY);
  check(abs(x - wantX) <= 2 && abs(y - wantY) <= 2, "rotation 0 remaps correctly");

  tt.setRotation(1);
}

static void testRetry() {
  Serial.println(F("retry a mistapped target"));
  tt.setRotation(1);
  tt.startCalibration(5);
  check(!tt.retryTarget(), "retry refused before anything is committed");

  int16_t tx, ty;
  float rx, ry;

  // Commit target 0 with a reading a long way off, the way a missed cross
  // looks, then step back and do it properly.
  tt.targetPosition(0, &tx, &ty);
  panelModel(tx + 60, ty + 40, &rx, &ry);
  for (uint8_t s = 0; s < 6; s++) tt.addSample((uint16_t)rx, (uint16_t)ry);
  tt.commitTarget();
  check(tt.currentTarget() == 1, "commit advanced");

  check(tt.retryTarget(), "retry accepted");
  check(tt.currentTarget() == 0, "stepped back to the mistapped target");

  for (uint8_t i = 0; i < 5; i++) {
    tt.targetPosition(i, &tx, &ty);
    panelModel(tx, ty, &rx, &ry);
    for (uint8_t s = 0; s < 6; s++) tt.addSample((uint16_t)rx, (uint16_t)ry);
    tt.commitTarget();
  }
  // If the discarded reading had survived, least squares would smear it across
  // the whole fit and this residual would be several pixels, not a fraction.
  Serial.print(F("  residual after retry ")); Serial.print(tt.rmsError(), 2);
  Serial.println(F(" px"));
  check(tt.rmsError() < 1.0f, "bad reading was discarded, not folded in");
}

static void testDegenerate() {
  Serial.println(F("degenerate input"));
  tt.setRotation(1);
  tt.startCalibration(3);
  // Three readings on a line. An affine solve has no unique answer here and
  // must say so rather than returning finite nonsense.
  const uint16_t raw[3][2] = {{600, 600}, {1800, 1800}, {3400, 3400}};
  TTStatus st = TT_MORE;
  for (uint8_t i = 0; i < 3; i++) {
    for (uint8_t s = 0; s < 4; s++) tt.addSample(raw[i][0], raw[i][1]);
    st = tt.commitTarget();
  }
  check(st == TT_DEGENERATE, "collinear readings rejected");
  check(tt.commitTarget() == TT_NO_SAMPLES, "empty commit reports no samples");
}

static void testPersistence() {
  Serial.println(F("persistence"));
  runCalibration(5, 0.0f);
  TTCal saved = tt.calibration();

  TouchTune fresh;
  fresh.begin(NATIVE_W, NATIVE_H);
  check(fresh.setCalibration(saved), "valid record accepted");

  int16_t x1, y1, x2, y2;
  float rx, ry;
  panelModel(200, 150, &rx, &ry);
  tt.setRotation(1);
  fresh.setRotation(1);
  tt.map((uint16_t)rx, (uint16_t)ry, &x1, &y1);
  fresh.map((uint16_t)rx, (uint16_t)ry, &x2, &y2);
  check(x1 == x2 && y1 == y2, "restored fit maps identically");

  TTCal corrupt = saved;
  corrupt.c += 1.0f;                 // change a coefficient, leave the CRC
  check(!fresh.setCalibration(corrupt), "corrupted record rejected by CRC");

  TTCal wrongMagic = saved;
  wrongMagic.magic ^= 0xFF;
  check(!fresh.setCalibration(wrongMagic), "bad magic rejected");

  TTCal wrongVersion = saved;
  wrongVersion.version = 99;
  check(!fresh.setCalibration(wrongVersion), "unknown version rejected");

  int16_t x3, y3;
  fresh.map((uint16_t)rx, (uint16_t)ry, &x3, &y3);
  check(x3 == x1 && y3 == y1, "rejected records leave the good one in place");
}

static void testUnconfigured() {
  Serial.println(F("unconfigured"));
  TouchTune blank;
  blank.begin(NATIVE_W, NATIVE_H);
  int16_t x = -1, y = -1;
  check(!blank.map(1000, 1000, &x, &y), "map fails without a calibration");
  check(x == -1 && y == -1, "outputs untouched on failure");
  check(!blank.startCalibration(2), "target count below 3 rejected");
  check(!blank.startCalibration(TT_MAX_POINTS + 1), "target count above max rejected");
}

static void runAll() {
  failures = 0;
  checks = 0;
  Serial.println();
  Serial.println(F("===== TouchTune self test ====="));

  testRoundTrip();
  testNoise();
  testRotation();
  testRetry();
  testDegenerate();
  testPersistence();
  testUnconfigured();

  Serial.println();
  Serial.print(checks);
  Serial.print(F(" checks, "));
  Serial.print(failures);
  Serial.println(F(" failures"));
  Serial.println(failures ? F("FAILURES PRESENT") : F("ALL PASS"));
}

void setup() {
  Serial.begin(115200);
  tt.begin(NATIVE_W, NATIVE_H);
}

void loop() {
  // Repeated rather than run once from setup(): on a native-USB board the port
  // does not enumerate until setup() has returned, so a single run would be
  // over before any monitor could attach.
  runAll();
  delay(10000);
}
