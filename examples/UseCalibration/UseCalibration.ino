// UseCalibration - load a stored calibration and use it.
//
// Run the Calibrate example first. This one loads what it saved, prints it,
// and puts three buttons on screen. Nothing here reasons about which panel
// axis maps to which screen axis, or whether either is inverted, because the
// affine transform already carries all of that.
//
// If the stored record is missing or fails its CRC, setCalibration() returns
// false and the sketch says so rather than mapping touches to nonsense.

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

struct Button { int16_t x, y, w, h; uint16_t color; const char *label; };
static const Button BUTTONS[3] = {
  {20, 80, 80, 60, 0x027F, "one"},
  {120, 80, 80, 60, 0x0568, "two"},
  {220, 80, 80, 60, 0xC1E8, "three"},
};

static void drawButtons(int8_t pressed) {
  for (uint8_t i = 0; i < 3; i++) {
    const Button &b = BUTTONS[i];
    tft.fillRect(b.x, b.y, b.w, b.h, i == pressed ? 0xFFFF : b.color);
    tft.setTextColor(i == pressed ? 0x0000 : 0xFFFF);
    tft.setTextSize(2);
    tft.setCursor(b.x + 12, b.y + b.h / 2 - 8);
    tft.print(b.label);
  }
}

void setup() {
  Serial.begin(115200);

  tft.begin(24000000);
  tft.setRotation(1);
  tft.fillScreen(ILI9341_BLACK);

  ts.begin();
  tt.begin(&tft);

  const TTCal stored = calStore.read();
  if (!tt.setCalibration(stored)) {
    tft.setTextColor(0xF800);
    tft.setTextSize(2);
    tft.setCursor(10, 100);
    tft.print(F("No calibration"));
    tft.setTextSize(1);
    tft.setCursor(10, 130);
    tft.print(F("Run the Calibrate example first."));
    while (true) delay(1000);
  }

  drawButtons(-1);
}

void loop() {
  static int8_t held = -1;

  if (ts.bufferEmpty()) {
    if (held >= 0) { drawButtons(-1); held = -1; }
    delay(10);
    return;
  }

  uint16_t rx = 0, ry = 0;
  uint8_t rz = 0;
  while (!ts.bufferEmpty()) ts.readData(&rx, &ry, &rz);
  if (rz < 10) return;

  int16_t x, y;
  if (!tt.map(rx, ry, &x, &y)) return;

  int8_t hit = -1;
  for (uint8_t i = 0; i < 3; i++) {
    const Button &b = BUTTONS[i];
    if (x >= b.x && x < b.x + b.w && y >= b.y && y < b.y + b.h) hit = i;
  }

  if (hit != held) {
    drawButtons(hit);
    held = hit;
    if (hit >= 0) {
      Serial.print(F("pressed ")); Serial.print(BUTTONS[hit].label);
      Serial.print(F("   at ")); Serial.print(x); Serial.print(',');
      Serial.print(y);
      Serial.print(F("   raw ")); Serial.print(rx); Serial.print(',');
      Serial.println(ry);
    }
  }
}
