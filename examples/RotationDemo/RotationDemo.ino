// RotationDemo - one calibration, all four rotations.
//
// Calibrate once in landscape, then tap SPIN to rotate the display. Touches
// keep landing where you put them. A per-axis min/max calibration cannot do
// this: swapping rotation swaps which panel axis feeds which screen axis and
// flips one of them, so each rotation needs its own set of constants.
//
// TouchTune stores the rotation the fit was made at, converts through
// rotation 0, and re-emits in whatever rotation the display is in now.

#include <SPI.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ILI9341.h>
#include <Adafruit_STMPE610.h>
#include <FlashStorage.h>
#include <TouchTune.h>

#define TFT_CS 9
#define TFT_DC 10
#define STMPE_CS 6

Adafruit_ILI9341 tft(TFT_CS, TFT_DC);
Adafruit_STMPE610 ts(STMPE_CS);
TouchTune tt;

FlashStorage(calStore, TTCal);

uint8_t rotation = 1;

static void drawScreen() {
  tft.setRotation(rotation);
  tft.fillScreen(ILI9341_BLACK);

  tft.setTextColor(0xC618);
  tft.setTextSize(2);
  tft.setCursor(6, 6);
  tft.print(F("rotation "));
  tft.print(rotation);

  tft.setTextSize(1);
  tft.setCursor(6, 28);
  tft.print(F("calibrated at rotation "));
  tft.print(tt.calibration().rotation);

  // A frame one pixel in from each edge, so a touch landing off by more than a
  // pixel or two is obvious against it.
  tft.drawRect(0, 0, tft.width(), tft.height(), 0x39C7);

  const int16_t bw = 70, bh = 30;
  tft.fillRect(tft.width() - bw - 6, tft.height() - bh - 6, bw, bh, 0x027F);
  tft.setTextColor(0xFFFF);
  tft.setTextSize(2);
  tft.setCursor(tft.width() - bw + 8, tft.height() - bh + 2);
  tft.print(F("SPIN"));
}

static bool spinHit(int16_t x, int16_t y) {
  return x > tft.width() - 82 && y > tft.height() - 42;
}

void setup() {
  Serial.begin(115200);

  tft.begin(24000000);
  tft.setRotation(rotation);
  ts.begin();
  tt.begin(&tft);

  const TTCal stored = calStore.read();
  if (!tt.setCalibration(stored)) {
    tft.fillScreen(ILI9341_BLACK);
    tft.setTextColor(0xF800);
    tft.setTextSize(2);
    tft.setCursor(10, 100);
    tft.print(F("No calibration"));
    tft.setTextSize(1);
    tft.setCursor(10, 130);
    tft.print(F("Run the Calibrate example first."));
    while (true) delay(1000);
  }

  drawScreen();
}

void loop() {
  static uint8_t emptyPolls = 3;
  static bool pressed = false;

  if (ts.bufferEmpty()) {
    if (emptyPolls < 3 && ++emptyPolls >= 3) pressed = false;
    delay(10);
    return;
  }

  uint16_t rx = 0, ry = 0;
  uint8_t rz = 0;
  while (!ts.bufferEmpty()) ts.readData(&rx, &ry, &rz);
  if (rz < 10) return;
  emptyPolls = 0;

  int16_t x, y;
  if (!tt.map(rx, ry, &x, &y)) return;

  if (!pressed) {
    pressed = true;
    if (spinHit(x, y)) {
      rotation = (rotation + 1) & 3;
      // TouchTune reads the rotation back off the display object, so there is
      // nothing to tell it here.
      drawScreen();
      Serial.print(F("rotation -> ")); Serial.println(rotation);
      return;
    }
    Serial.print(F("tap ")); Serial.print(x); Serial.print(',');
    Serial.print(y);
    Serial.print(F("   raw ")); Serial.print(rx); Serial.print(',');
    Serial.println(ry);
  }

  tft.fillCircle(x, y, 2, 0x07E0);
}
