// Calibrate - run the target routine and store the result.
//
// Feather M0 or similar SAMD board, 2.4" TFT FeatherWing (ILI9341 + STMPE610).
//
// Tap and hold each cross, then lift. Five targets. The result is written to
// emulated EEPROM and printed to serial, and the sketch then draws a dot
// wherever you touch so you can see the fit for yourself.
//
// Fumbled a target? Send "r" over serial to step back and redo the last one.
// Least squares spreads a bad reading across the whole fit instead of
// isolating it, so one missed cross costs accuracy everywhere on the screen.
//
// Note that FlashStorage keeps its data in a reserved flash page which is
// erased on every sketch upload. The calibration survives power cycles and
// resets, not reflashing.

#include <SPI.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ILI9341.h>
#include <Adafruit_STMPE610.h>
#include <FlashStorage.h>
#include <TouchTune.h>

#define TFT_CS 9
#define TFT_DC 10
#define STMPE_CS 6
#define SD_CS 5   // shares the SPI bus; must be deselected or it drives MISO

Adafruit_ILI9341 tft(TFT_CS, TFT_DC);
Adafruit_STMPE610 ts(STMPE_CS);
TouchTune tt;

FlashStorage(calStore, TTCal);

bool calibrating = true;

void setup() {
  Serial.begin(115200);

  // The FeatherWing's microSD socket sits on the same SPI bus. Left floating,
  // the card can drive MISO and corrupt every STMPE read.
  pinMode(SD_CS, OUTPUT);
  digitalWrite(SD_CS, HIGH);

  tft.begin(24000000);
  tft.setRotation(1);

  ts.begin();

  tt.begin(&tft);
  tt.startCalibration(5);
}

// Returns true while the panel is held, with the latest raw reading. The FIFO
// is drained each call so the values do not lag behind the finger.
static bool readPanel(uint16_t *rx, uint16_t *ry) {
  if (ts.bufferEmpty()) return false;
  uint16_t x = 0, y = 0;
  uint8_t z = 0;
  while (!ts.bufferEmpty()) ts.readData(&x, &y, &z);
  if (z < 10) return false;
  *rx = x;
  *ry = y;
  return true;
}

static void runCalibration() {
  // Release is detected by the FIFO staying empty, not by a timer. The STMPE
  // keeps filling it for as long as the panel is held, so a fixed window would
  // either commit halfway through a slow press or miss a quick one.
  static uint8_t emptyPolls = 0;

  uint16_t rx, ry;
  if (readPanel(&rx, &ry)) {
    emptyPolls = 0;
    tt.addSample(rx, ry);
    return;
  }

  if (!tt.samplesPending()) return;
  if (++emptyPolls < 3) return;
  emptyPolls = 0;

  const uint8_t was = tt.currentTarget();
  int16_t tx, ty;
  tt.targetPosition(was, &tx, &ty);

  switch (tt.commitTarget()) {
    case TT_MORE:
      Serial.print(F("target "));
      Serial.print(was + 1);
      Serial.print('/');
      Serial.print(tt.targetCount());
      Serial.print(F(" at "));
      Serial.print(tx); Serial.print(','); Serial.print(ty);
      Serial.println(F(" accepted"));
      break;

    case TT_DONE:
      calibrating = false;
      calStore.write(tt.calibration());
      tt.report(Serial);
      Serial.println(F("saved. touch anywhere to test."));
      tft.fillScreen(ILI9341_BLACK);
      tft.setTextColor(0xC618);
      tft.setTextSize(1);
      tft.setCursor(6, 6);
      tft.print(F("rms "));
      tft.print(tt.rmsError(), 2);
      tft.print(F(" px, worst "));
      tft.print(tt.maxError(), 2);
      tft.print(F(" px. touch to test."));
      break;

    case TT_DEGENERATE:
      Serial.println(F("fit failed: targets were collinear, or the panel is"));
      Serial.println(F("reporting a constant on one axis. check wiring."));
      tt.startCalibration(5);
      break;

    case TT_NO_SAMPLES:
      break;
  }
}

static void drawTouches() {
  uint16_t rx, ry;
  if (!readPanel(&rx, &ry)) return;
  int16_t x, y;
  if (!tt.map(rx, ry, &x, &y)) return;
  tft.fillCircle(x, y, 2, 0x07FF);
}

// Repeated every few seconds rather than printed once. On a native-USB board
// the port does not enumerate until a second or two after setup() returns, so
// a single banner, even one printed from the first pass through loop(), is
// gone before any monitor can attach.
static void announce() {
  static uint32_t last = 0;
  if (!calibrating || tt.currentTarget() > 0) return;
  const uint32_t now = millis();
  if (last && now - last < 3000) return;
  last = now;

  int16_t tx, ty;
  tt.targetPosition(0, &tx, &ty);
  Serial.print(F("waiting for target 1/"));
  Serial.print(tt.targetCount());
  Serial.print(F(" at "));
  Serial.print(tx); Serial.print(','); Serial.print(ty);
  Serial.print(F("   panel "));
  Serial.println(ts.bufferEmpty() ? F("idle") : F("reporting"));
}

static void handleSerial() {
  while (Serial.available()) {
    const char c = Serial.read();
    if (c != 'r' && c != 'R') continue;
    if (!calibrating) {
      calibrating = true;
      tt.startCalibration(5);
      Serial.println(F("restarting calibration"));
    } else if (tt.retryTarget()) {
      Serial.print(F("redo target ")); Serial.println(tt.currentTarget() + 1);
    } else {
      Serial.println(F("nothing committed yet"));
    }
  }
}

void loop() {
  announce();
  handleSerial();
  if (calibrating) runCalibration();
  else drawTouches();
  delay(10);
}
