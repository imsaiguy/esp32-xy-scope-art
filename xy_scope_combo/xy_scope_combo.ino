// XY scope demo for the TTGO / LilyGo T-Display (ESP32): XY dog + Lissajous patterns.
//
//   Scope CH1 (X) -> GPIO25 (DAC1)
//   Scope CH2 (Y) -> GPIO26 (DAC2)
//   Scope GND     -> board GND      Scope in XY mode, DC coupled, ~0.5 V/div.
//
// Buttons:  GPIO0  = switch mode (Dog <-> Lissajous)
//           GPIO35 = Lissajous: next pattern   |   Dog: change redraw speed
//
// Dog mode:      table from dog_path.h played by the DAC's DMA engine (continuous, cyclic).
// Lissajous mode: DAC task on core 0 paced by a hardware timer (oneshot DAC writes).
// The two modes hand the DAC channels over cleanly when switching.
// Display uses the Adafruit ST7789 + GFX stack.

#include <SPI.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ST7789.h>
#include "driver/dac_continuous.h"
#include "dog_path.h"

// ---- pins -----------------------------------------------------------------
#define DAC_X_PIN 25        // DAC1 -> scope CH1 (X)
#define DAC_Y_PIN 26        // DAC2 -> scope CH2 (Y)
#define TFT_CS    5
#define TFT_DC    16
#define TFT_RST   23
#define TFT_SCLK  18
#define TFT_MOSI  19
#define TFT_BL    4
#define BTN_MODE  0
#define BTN_ACT   35

enum Mode { MODE_DOG, MODE_LISS };
Mode mode = MODE_DOG;

// ======================= Lissajous (timer + task) ===============================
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

volatile bool     gRun = false;        // DAC task only writes while true
volatile uint8_t  gA = 1, gB = 1;
volatile uint32_t gDrift = 0;
int16_t sineLut[1024];

hw_timer_t *sampleTimer;
TaskHandle_t dacTask;
bool oneshotActive = false;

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
    if (!gRun) continue;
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
  }
}

// ======================= Dog (continuous DAC / DMA) ==============================
// Conversion rates (Hz). X and Y alternate, so points/s = rate/2 and
// picture refresh = rate / 2 / DOG_POINTS.
const uint32_t RATES[] = {40000, 100000, 200000, 400000, 800000};
const int NRATES = sizeof(RATES) / sizeof(RATES[0]);
int rateIdx = 2;                         // 200 kHz -> ~49 Hz refresh

dac_continuous_handle_t dac = nullptr;

void stopDog() {
  if (dac) {
    dac_continuous_disable(dac);
    dac_continuous_del_channels(dac);
    dac = nullptr;
  }
}

bool startDog() {
  stopDog();
  dac_continuous_config_t cfg = {};
  cfg.chan_mask = DAC_CHANNEL_MASK_ALL;
  cfg.desc_num  = 8;
  cfg.buf_size  = 4092;
  cfg.freq_hz   = RATES[rateIdx];
  cfg.offset    = 0;
  cfg.clk_src   = DAC_DIGI_CLK_SRC_DEFAULT;
  cfg.chan_mode = DAC_CHANNEL_MODE_ALTER;      // X,Y,X,Y,... interleaved
  esp_err_t e = dac_continuous_new_channels(&cfg, &dac);
  if (e != ESP_OK) { Serial.printf("dac new_channels failed: %d\n", e); dac = nullptr; return false; }
  e = dac_continuous_enable(dac);
  if (e != ESP_OK) { Serial.printf("dac enable failed: %d\n", e); return false; }
  size_t loaded = 0;
  e = dac_continuous_write_cyclically(dac, (uint8_t *)dogXY, sizeof(dogXY), &loaded);
  if (e != ESP_OK) { Serial.printf("dac write_cyclically failed: %d\n", e); return false; }
  Serial.printf("DOG running: %u points, %u bytes loaded, conv %lu Hz, refresh %.1f Hz\n",
                DOG_POINTS, (unsigned)loaded, (unsigned long)RATES[rateIdx],
                RATES[rateIdx] / 2.0f / DOG_POINTS);
  return true;
}

// ======================= mode control ===========================================
void stopLiss() {
  gRun = false;
  timerStop(sampleTimer);
  delay(5);                                    // let the DAC task finish its last write
  if (oneshotActive) {
    dacDisable(DAC_X_PIN);
    dacDisable(DAC_Y_PIN);
    oneshotActive = false;
  }
}

void startLiss() {
  stopDog();
  dacWrite(DAC_X_PIN, DAC_CENTER);
  dacWrite(DAC_Y_PIN, DAC_CENTER);
  oneshotActive = true;
  gRun = true;
  timerStart(sampleTimer);
  Serial.println("LISSAJOUS running");
}

// ======================= display ================================================
SPIClass tftSPI(VSPI);
Adafruit_ST7789 tft(&tftSPI, TFT_CS, TFT_DC, TFT_RST);

const int PV_X = 146, PV_Y = 6, PV_S = 88;       // preview box
GFXcanvas16 *canvas;

#define COL_BG    0x0000
#define COL_TITLE 0xFFE0   // yellow
#define COL_X     0x07E0   // green
#define COL_Y     0x07FF   // cyan
#define COL_TXT   0xFFFF
#define COL_DIM   0x8410

int      patIdx = 0;
uint32_t patStartMs;

void drawPins(int yTitleEnd) {
  tft.setTextSize(2);
  tft.setTextColor(COL_X);
  tft.setCursor(0, yTitleEnd);       tft.print("X  GPIO25");
  tft.setTextColor(COL_Y);
  tft.setCursor(0, yTitleEnd + 20);  tft.print("Y  GPIO26");
}

void drawDogRate() {
  tft.fillRect(0, 106, 142, 29, COL_BG);
  tft.setTextSize(1);
  tft.setTextColor(COL_TXT);
  tft.setCursor(0, 108);
  tft.printf("Redraw: %.0f Hz  %d pts", RATES[rateIdx] / 2.0f / DOG_POINTS, DOG_POINTS);
  tft.setCursor(0, 120);
  tft.print("B0 mode   B35 speed");
}

void drawDogScreen() {
  tft.fillScreen(COL_BG);
  tft.setTextWrap(false);
  tft.setTextColor(COL_TITLE);
  tft.setTextSize(2);
  tft.setCursor(0, 0);   tft.print("XY Dog Art");
  tft.setTextSize(1);
  tft.setTextColor(COL_TXT);
  tft.setCursor(0, 22);  tft.print("Scope in XY mode:");
  drawPins(36);
  tft.setTextSize(1);
  tft.setTextColor(COL_TXT);
  tft.setCursor(0, 80);  tft.print("CH1=X (DAC1) CH2=Y (DAC2)");
  tft.setCursor(0, 92);  tft.print("Scope GND -> board GND");
  drawDogRate();

  tft.drawRect(PV_X - 1, PV_Y - 1, PV_S + 2, PV_S + 2, 0x4208);
  for (int i = 0; i < DOG_POINTS - 1; i++) {
    int x0 = dogXY[2 * i],     y0 = dogXY[2 * i + 1];
    int x1 = dogXY[2 * i + 2], y1 = dogXY[2 * i + 3];
    if (abs(x1 - x0) + abs(y1 - y0) > 30) continue;
    tft.drawLine(PV_X + x0 * (PV_S - 1) / 255, PV_Y + (255 - y0) * (PV_S - 1) / 255,
                 PV_X + x1 * (PV_S - 1) / 255, PV_Y + (255 - y1) * (PV_S - 1) / 255, COL_X);
  }
}

void drawRatio() {
  tft.fillRect(PV_X - 1, PV_Y + PV_S + 4, 94, 22, COL_BG);
  tft.setTextSize(2);
  tft.setTextColor(COL_TITLE);
  tft.setCursor(PV_X, PV_Y + PV_S + 8);
  tft.printf("X:Y %u:%u", patterns[patIdx].a, patterns[patIdx].b);
}

void drawLissScreen() {
  tft.fillScreen(COL_BG);
  tft.setTextWrap(false);
  tft.setTextColor(COL_TITLE);
  tft.setTextSize(2);
  tft.setCursor(0, 0);   tft.print("Lissajous");
  tft.setCursor(0, 18);  tft.print("test pattern");
  tft.setTextSize(1);
  tft.setTextColor(COL_TXT);
  tft.setCursor(0, 42);  tft.print("Connect scope (XY mode):");
  drawPins(54);
  tft.setTextSize(1);
  tft.setTextColor(COL_TXT);
  tft.setCursor(0, 96);  tft.print("CH1=X (DAC1) CH2=Y (DAC2)");
  tft.setCursor(0, 108); tft.print("Scope GND -> board GND");
  tft.setCursor(0, 120); tft.print("B0 mode   B35 pattern");
  tft.drawRect(PV_X - 1, PV_Y - 1, PV_S + 2, PV_S + 2, 0x4208);
  drawRatio();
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
  if (mode == MODE_LISS) drawRatio();
}

void setMode(Mode m) {
  mode = m;
  if (m == MODE_DOG) {
    stopLiss();
    startDog();
    drawDogScreen();
  } else {
    setPattern(0);
    startLiss();
    drawLissScreen();
  }
}

// ======================= setup / loop ===========================================
void setup() {
  Serial.begin(115200);
  pinMode(BTN_MODE, INPUT_PULLUP);
  pinMode(BTN_ACT, INPUT);                       // GPIO35 is input-only, board has pull-up

  for (int i = 0; i < 1024; i++)
    sineLut[i] = (int16_t)lroundf(DAC_AMP * sinf(TWO_PI * i / 1024.0f));

  pinMode(TFT_BL, OUTPUT);
  digitalWrite(TFT_BL, HIGH);
  tftSPI.begin(TFT_SCLK, -1, TFT_MOSI, TFT_CS);
  tft.init(135, 240);
  tft.setSPISpeed(40000000);
  tft.setRotation(1);
  canvas = new GFXcanvas16(PV_S, PV_S);

  // Lissajous machinery created once, idle until Lissajous mode is chosen
  xTaskCreatePinnedToCore(dacTaskFn, "dac", 4096, nullptr, configMAX_PRIORITIES - 1, &dacTask, 0);
  sampleTimer = timerBegin(1000000);                 // 1 MHz tick
  timerAttachInterrupt(sampleTimer, &onSampleTick);
  timerAlarm(sampleTimer, 1000000 / SAMPLE_RATE, true, 0);
  timerStop(sampleTimer);

  setMode(MODE_DOG);                                 // start with the dog
}

void loop() {
  static uint32_t lastPrev = 0, lastBtn = 0;
  static bool bm = true, ba = true;
  uint32_t now = millis();

  bool nm = digitalRead(BTN_MODE), na = digitalRead(BTN_ACT);
  bool pressM = (!nm && bm), pressA = (!na && ba);
  bm = nm; ba = na;
  while (Serial.available()) {                       // serial test hook: 'm' = B0, 'n' = B35
    int ch = Serial.read();
    if (ch == 'm') { pressM = true; lastBtn = 0; }
    if (ch == 'n') { pressA = true; lastBtn = 0; }
  }
  if ((pressM || pressA) && now - lastBtn > 200) {   // simple debounce
    lastBtn = now;
    if (pressM) {
      setMode(mode == MODE_DOG ? MODE_LISS : MODE_DOG);
    } else if (mode == MODE_LISS) {
      setPattern(patIdx + 1);
    } else {                                         // dog: cycle redraw speed
      rateIdx = (rateIdx + 1) % NRATES;
      startDog();
      drawDogRate();
    }
  }

  if (mode == MODE_LISS) {
    if (now - patStartMs >= PATTERN_MS) setPattern(patIdx + 1);
    if (now - lastPrev >= 40) { lastPrev = now; drawPreview(); }   // ~25 fps
  } else {
    delay(10);
  }
}
