// XY-scope dog for the TTGO / LilyGo T-Display (ESP32).
//
// The dog line drawing (dog.jpg) was converted by make_path.py into one continuous path
// of 8-bit X,Y points (dog_path.h). Here that table is played in a hardware loop by the
// ESP32's DAC DMA engine ("continuous DAC" mode), so the CPU is free and screen updates
// can never disturb the picture.
//
//   Scope CH1 (X) -> GPIO25 (DAC1)
//   Scope CH2 (Y) -> GPIO26 (DAC2)
//   Scope GND     -> board GND      Scope in XY mode, DC coupled, ~0.5 V/div.
//
// Buttons: GPIO0 = redraw faster, GPIO35 = redraw slower.
// Display uses the Adafruit ST7789 + GFX stack.

#include <SPI.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ST7789.h>
#include "driver/dac_continuous.h"
#include "dog_path.h"

// ---- pins -----------------------------------------------------------------
#define TFT_CS    5
#define TFT_DC    16
#define TFT_RST   23
#define TFT_SCLK  18
#define TFT_MOSI  19
#define TFT_BL    4
#define BTN_FAST  0
#define BTN_SLOW  35

// DAC conversion rates (Hz). In alternate mode X and Y share it, so each channel gets
// half: points/s = rate / 2, picture refresh = rate / 2 / DOG_POINTS.
const uint32_t RATES[] = {40000, 100000, 200000, 400000, 800000};
const int NRATES = sizeof(RATES) / sizeof(RATES[0]);
int rateIdx = 2;                         // 200 kHz -> ~49 Hz refresh for ~2000 points

dac_continuous_handle_t dac = nullptr;

bool startDac() {
  if (dac) {
    dac_continuous_disable(dac);
    dac_continuous_del_channels(dac);
    dac = nullptr;
  }
  dac_continuous_config_t cfg = {};
  cfg.chan_mask = DAC_CHANNEL_MASK_ALL;
  cfg.desc_num  = 8;
  cfg.buf_size  = 4092;
  cfg.freq_hz   = RATES[rateIdx];
  cfg.offset    = 0;
  cfg.clk_src   = DAC_DIGI_CLK_SRC_DEFAULT;
  cfg.chan_mode = DAC_CHANNEL_MODE_ALTER;      // X,Y,X,Y,... interleaved
  esp_err_t e = dac_continuous_new_channels(&cfg, &dac);
  if (e != ESP_OK) { Serial.printf("dac new_channels failed: %d\n", e); return false; }
  e = dac_continuous_enable(dac);
  if (e != ESP_OK) { Serial.printf("dac enable failed: %d\n", e); return false; }
  size_t loaded = 0;
  e = dac_continuous_write_cyclically(dac, (uint8_t *)dogXY, sizeof(dogXY), &loaded);
  if (e != ESP_OK) { Serial.printf("dac write_cyclically failed: %d\n", e); return false; }
  Serial.printf("DAC loop running: %u points, %u bytes loaded, conv rate %lu Hz, refresh %.1f Hz\n",
                DOG_POINTS, (unsigned)loaded, (unsigned long)RATES[rateIdx],
                RATES[rateIdx] / 2.0f / DOG_POINTS);
  return true;
}

// ---- display ----------------------------------------------------------------
SPIClass tftSPI(VSPI);
Adafruit_ST7789 tft(&tftSPI, TFT_CS, TFT_DC, TFT_RST);

const int PV_X = 146, PV_Y = 6, PV_S = 88;       // preview box

#define COL_BG    0x0000
#define COL_TITLE 0xFFE0   // yellow
#define COL_X     0x07E0   // green
#define COL_Y     0x07FF   // cyan
#define COL_TXT   0xFFFF

void drawRate() {
  tft.fillRect(0, 106, 142, 29, COL_BG);
  tft.setTextSize(1);
  tft.setTextColor(COL_TXT);
  tft.setCursor(0, 108);
  tft.printf("Redraw: %.0f Hz", RATES[rateIdx] / 2.0f / DOG_POINTS);
  tft.setCursor(0, 120);
  tft.printf("%d pts  BTN=speed", DOG_POINTS);
}

void drawScreen() {
  tft.fillScreen(COL_BG);
  tft.setTextWrap(false);
  tft.setTextColor(COL_TITLE);
  tft.setTextSize(2);
  tft.setCursor(0, 0);   tft.print("XY Dog Art");
  tft.setTextSize(1);
  tft.setTextColor(COL_TXT);
  tft.setCursor(0, 22);  tft.print("Scope in XY mode:");
  tft.setTextSize(2);
  tft.setTextColor(COL_X);
  tft.setCursor(0, 36);  tft.print("X  GPIO25");
  tft.setTextColor(COL_Y);
  tft.setCursor(0, 56);  tft.print("Y  GPIO26");
  tft.setTextSize(1);
  tft.setTextColor(COL_TXT);
  tft.setCursor(0, 80);  tft.print("CH1=X (DAC1) CH2=Y (DAC2)");
  tft.setCursor(0, 92);  tft.print("Scope GND -> board GND");
  drawRate();

  // preview of the path (skip long hops)
  tft.drawRect(PV_X - 1, PV_Y - 1, PV_S + 2, PV_S + 2, 0x4208);
  for (int i = 0; i < DOG_POINTS - 1; i++) {
    int x0 = dogXY[2 * i],       y0 = dogXY[2 * i + 1];
    int x1 = dogXY[2 * i + 2],   y1 = dogXY[2 * i + 3];
    if (abs(x1 - x0) + abs(y1 - y0) > 30) continue;
    tft.drawLine(PV_X + x0 * (PV_S - 1) / 255, PV_Y + (255 - y0) * (PV_S - 1) / 255,
                 PV_X + x1 * (PV_S - 1) / 255, PV_Y + (255 - y1) * (PV_S - 1) / 255, COL_X);
  }
}

// ---- setup / loop -------------------------------------------------------------
void setup() {
  Serial.begin(115200);
  pinMode(BTN_FAST, INPUT_PULLUP);
  pinMode(BTN_SLOW, INPUT);                       // GPIO35 is input-only, board has pull-up

  pinMode(TFT_BL, OUTPUT);
  digitalWrite(TFT_BL, HIGH);
  tftSPI.begin(TFT_SCLK, -1, TFT_MOSI, TFT_CS);
  tft.init(135, 240);
  tft.setSPISpeed(40000000);
  tft.setRotation(1);
  drawScreen();

  startDac();
}

void loop() {
  static bool f = true, s = true;
  bool nf = digitalRead(BTN_FAST), ns = digitalRead(BTN_SLOW);
  int old = rateIdx;
  if (!nf && f && rateIdx < NRATES - 1) rateIdx++;
  if (!ns && s && rateIdx > 0) rateIdx--;
  f = nf; s = ns;
  if (rateIdx != old) { startDac(); drawRate(); }
  delay(20);
}
