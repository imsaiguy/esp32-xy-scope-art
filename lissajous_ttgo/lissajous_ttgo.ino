// Lissajous test pattern generator for the TTGO / LilyGo T-Display (ESP32, 135x240 ST7789).
//
// Uses the ESP32's two real 8-bit DACs, so NO filter is needed:
//   Scope CH1 (X) -> GPIO25 (DAC1)
//   Scope CH2 (Y) -> GPIO26 (DAC2)
//   Scope GND     -> board GND
//   Scope in XY mode, DC coupled, ~0.5 V/div.
//
// The DAC samples come from a dedicated high-priority task on core 0, paced by a
// hardware timer, so redrawing the screen on core 1 never disturbs the waveform.
//
// Buttons: GPIO0 = next pattern, GPIO35 = previous pattern. Auto-advances otherwise.
// Display uses the Adafruit ST7789 + GFX stack.

#include <SPI.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ST7789.h>

// ---- pins -----------------------------------------------------------------
#define DAC_X_PIN 25        // DAC1 -> scope CH1 (X)
#define DAC_Y_PIN 26        // DAC2 -> scope CH2 (Y)
#define TFT_CS    5
#define TFT_DC    16
#define TFT_RST   23
#define TFT_SCLK  18
#define TFT_MOSI  19
#define TFT_BL    4
#define BTN_NEXT  0
#define BTN_PREV  35

// ---- signal settings --------------------------------------------------------
const uint32_t SAMPLE_RATE = 20000;   // DAC updates per second
const float    BASE_FREQ   = 10.0f;   // Hz; X = a*BASE, Y = b*BASE
const float    DRIFT_HZ    = 0.05f;   // slow phase drift so the figure morphs
const int      DAC_CENTER  = 128;
const int      DAC_AMP     = 120;     // 8..248 counts => ~0.1 V .. 3.2 V
const uint32_t PATTERN_MS  = 12000;

struct Pattern { uint8_t a, b; };
const Pattern patterns[] = {
  {1, 1}, {1, 2}, {2, 3}, {3, 4}, {3, 5}, {1, 3}, {4, 5}, {2, 5}
};
const int NPAT = sizeof(patterns) / sizeof(patterns[0]);

// ---- shared state between DAC task (core 0) and UI (core 1) ----------------
volatile uint8_t  gA = 1, gB = 1;
volatile uint32_t gDrift = 0;          // 32-bit phase of the X drift
volatile uint32_t gSamples = 0;        // for sample-rate check
int16_t sineLut[1024];                 // amplitude-scaled sine, +/- DAC_AMP

hw_timer_t *sampleTimer;
TaskHandle_t dacTask;

void IRAM_ATTR onSampleTick() {
  BaseType_t woken = pdFALSE;
  vTaskNotifyGiveFromISR(dacTask, &woken);
  if (woken) portYIELD_FROM_ISR();
}

void dacTaskFn(void *) {
  uint32_t phX = 0, phY = 0, drift = 0;
  uint8_t lastA = 0, lastB = 0;
  uint32_t incX = 0, incY = 0;
  const uint32_t driftInc = (uint32_t)((double)DRIFT_HZ * 4294967296.0 / SAMPLE_RATE);
  for (;;) {
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    uint8_t a = gA, b = gB;
    if (a != lastA || b != lastB) {          // recompute increments only on change
      phX = phY = 0; lastA = a; lastB = b;
      incX = (uint32_t)((double)a * BASE_FREQ * 4294967296.0 / SAMPLE_RATE);
      incY = (uint32_t)((double)b * BASE_FREQ * 4294967296.0 / SAMPLE_RATE);
    }
    phX   += incX;
    phY   += incY;
    drift += driftInc;
    gDrift = drift;
    int x = DAC_CENTER + sineLut[(uint32_t)(phX + drift) >> 22];
    int y = DAC_CENTER + sineLut[phY >> 22];
    dacWrite(DAC_X_PIN, (uint8_t)x);
    dacWrite(DAC_Y_PIN, (uint8_t)y);
    gSamples++;
  }
}

// ---- display ----------------------------------------------------------------
SPIClass tftSPI(VSPI);
Adafruit_ST7789 tft(&tftSPI, TFT_CS, TFT_DC, TFT_RST);

const int PV_X = 146, PV_Y = 6, PV_S = 88;       // preview box
GFXcanvas16 *canvas;

#define COL_BG   0x0000
#define COL_TITLE 0xFFE0   // yellow
#define COL_X    0x07E0    // green
#define COL_Y    0x07FF    // cyan
#define COL_TXT  0xFFFF

int  patIdx = 0;
uint32_t patStartMs;

void drawStatic() {
  tft.fillScreen(COL_BG);
  tft.setTextWrap(false);
  tft.setTextColor(COL_TITLE);
  tft.setTextSize(2);
  tft.setCursor(0, 0);   tft.print("Lissajous");
  tft.setCursor(0, 18);  tft.print("test pattern");

  tft.setTextSize(1);
  tft.setTextColor(COL_TXT);
  tft.setCursor(0, 42);  tft.print("Connect scope (XY mode):");

  tft.setTextSize(2);
  tft.setTextColor(COL_X);
  tft.setCursor(0, 54);  tft.print("X  GPIO25");
  tft.setTextColor(COL_Y);
  tft.setCursor(0, 74);  tft.print("Y  GPIO26");

  tft.setTextSize(1);
  tft.setTextColor(COL_TXT);
  tft.setCursor(0, 96);  tft.print("CH1=X (DAC1)  CH2=Y (DAC2)");
  tft.setCursor(0, 108); tft.print("Scope GND -> board GND");
  tft.setCursor(0, 120); tft.print("BTN: next / prev pattern");

  tft.drawRect(PV_X - 1, PV_Y - 1, PV_S + 2, PV_S + 2, 0x4208);
}

void drawRatio() {
  tft.fillRect(PV_X - 1, PV_Y + PV_S + 4, 94, 22, COL_BG);
  tft.setTextSize(2);
  tft.setTextColor(COL_TITLE);
  tft.setCursor(PV_X, PV_Y + PV_S + 8);
  tft.printf("X:Y %u:%u", patterns[patIdx].a, patterns[patIdx].b);
}

void drawPreview() {
  float drift = (gDrift / 4294967296.0f) * TWO_PI;
  float a = gA, b = gB;
  canvas->fillScreen(COL_BG);
  const int N = 400;
  float c = (PV_S - 1) / 2.0f, r = c - 2;
  int px = 0, py = 0;
  for (int i = 0; i <= N; i++) {
    float t = TWO_PI * i / N;
    int x = (int)(c + r * sinf(a * t + drift));
    int y = (int)(c - r * sinf(b * t));
    if (i) canvas->drawLine(px, py, x, y, COL_X);
    px = x; py = y;
  }
  tft.drawRGBBitmap(PV_X, PV_Y, canvas->getBuffer(), PV_S, PV_S);
}

void setPattern(int idx) {
  patIdx = (idx + NPAT) % NPAT;
  gA = patterns[patIdx].a;
  gB = patterns[patIdx].b;
  patStartMs = millis();
  drawRatio();
}

// ---- setup / loop -------------------------------------------------------------
void setup() {
  Serial.begin(115200);
  pinMode(BTN_NEXT, INPUT_PULLUP);
  pinMode(BTN_PREV, INPUT);              // GPIO35 is input-only, board has pull-up

  for (int i = 0; i < 1024; i++)
    sineLut[i] = (int16_t)lroundf(DAC_AMP * sinf(TWO_PI * i / 1024.0f));

  // Display (T-Display uses non-default SPI pins)
  pinMode(TFT_BL, OUTPUT);
  digitalWrite(TFT_BL, HIGH);
  tftSPI.begin(TFT_SCLK, -1, TFT_MOSI, TFT_CS);
  tft.init(135, 240);
  tft.setSPISpeed(40000000);
  tft.setRotation(1);                    // landscape 240x135
  canvas = new GFXcanvas16(PV_S, PV_S);
  drawStatic();
  setPattern(0);

  // DAC task on core 0 + hardware timer pacing it
  dacWrite(DAC_X_PIN, DAC_CENTER);
  dacWrite(DAC_Y_PIN, DAC_CENTER);
  xTaskCreatePinnedToCore(dacTaskFn, "dac", 4096, nullptr, configMAX_PRIORITIES - 1, &dacTask, 0);
  sampleTimer = timerBegin(1000000);                 // 1 MHz tick
  timerAttachInterrupt(sampleTimer, &onSampleTick);
  timerAlarm(sampleTimer, 1000000 / SAMPLE_RATE, true, 0);
}

void loop() {
  static uint32_t lastPrev = 0, lastRate = 0, lastSamples = 0;
  static bool btnN = true, btnP = true;
  uint32_t now = millis();

  bool n = digitalRead(BTN_NEXT), p = digitalRead(BTN_PREV);
  if (!n && btnN) setPattern(patIdx + 1);
  if (!p && btnP) setPattern(patIdx - 1);
  btnN = n; btnP = p;

  if (now - patStartMs >= PATTERN_MS) setPattern(patIdx + 1);

  if (now - lastPrev >= 40) { lastPrev = now; drawPreview(); }   // ~25 fps

  if (now - lastRate >= 2000) {                                  // sample-rate check
    uint32_t s = gSamples;
    Serial.printf("DAC samples/s: %lu (target %lu)  pattern %u:%u\n",
                  (unsigned long)((s - lastSamples) * 1000UL / (now - lastRate)),
                  (unsigned long)SAMPLE_RATE, gA, gB);
    lastSamples = s; lastRate = now;
  }
}
