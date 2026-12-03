// Diagnostic: does every slice of a frame reach the DAC pins?
// Test frame (2052 points, like the dog) = one small square per 512-point slice:
//   slice 0 = top-left square, slice 1 = top-right, slice 2 = bottom-left, slice 3 = bottom-right,
//   slice 4 (only 4 points) = a dot in the centre.
// Scope in XY mode on GPIO25 (X) / GPIO26 (Y). Button GPIO0 switches the feeding method:
//   Variant 0 = frame-aligned slices (current engine, short last slice)
//   Variant 1 = always full-size slices, frames run back-to-back
#include <SPI.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ST7789.h>
#include "driver/dac_continuous.h"

const uint32_t CONV_RATE = 150000;
#define NPTS 2052
uint8_t frame[NPTS * 2];
volatile int gVariant = 0;
dac_continuous_handle_t dac;
QueueHandle_t evQ;

static bool IRAM_ATTR onDone(dac_continuous_handle_t, const dac_event_data_t *ev, void *) {
  BaseType_t w = pdFALSE;
  xQueueSendFromISR(evQ, ev, &w);
  return w == pdTRUE;
}

void feeder(void *) {
  dac_event_data_t ev;
  int cursor = 0;
  static uint8_t tmp[1024];
  for (;;) {
    xQueueReceive(evQ, &ev, portMAX_DELAY);
    size_t loaded = 0;
    if (gVariant == 0) {
      if (cursor >= NPTS) cursor = 0;
      size_t bytes = (size_t)(NPTS - cursor) * 2;
      if (bytes > ev.buf_size) bytes = ev.buf_size;
      dac_continuous_write_asynchronously(dac, (uint8_t *)ev.buf, ev.buf_size, frame + 2 * cursor, bytes, &loaded);
      cursor += loaded / 2;
    } else {
      for (int i = 0; i < 512; i++) {
        tmp[2 * i] = frame[2 * cursor]; tmp[2 * i + 1] = frame[2 * cursor + 1];
        if (++cursor >= NPTS) cursor = 0;
      }
      dac_continuous_write_asynchronously(dac, (uint8_t *)ev.buf, ev.buf_size, tmp, 1024, &loaded);
    }
  }
}

SPIClass tftSPI(VSPI);
Adafruit_ST7789 tft(&tftSPI, 5, 16, 23);
void showVariant() {
  tft.fillScreen(0);
  tft.setTextColor(0xFFE0); tft.setTextSize(3);
  tft.setCursor(10, 10); tft.printf("Variant %d", gVariant);
  tft.setTextSize(2); tft.setTextColor(0xFFFF);
  tft.setCursor(10, 50); tft.print(gVariant ? "full slices" : "frame-aligned");
  tft.setCursor(10, 80); tft.print("B0 = switch");
}

void setup() {
  Serial.begin(115200);
  pinMode(0, INPUT_PULLUP);
  // test pattern: one square (side 40, about 10 laps) per slice
  const int cx[4] = {50, 205, 50, 205}, cy[4] = {205, 205, 50, 50};
  for (int i = 0; i < NPTS; i++) {
    int s = i / 512, k = i % 512, x, y;
    if (s < 4) {
      int p = k % 128;                                   // 128 points per square lap = 4 sides x 32
      int side = p / 32, t = (p % 32) * 40 / 32;         // 0..39
      int ox = cx[s] - 20, oy = cy[s] - 20;
      if (side == 0) { x = ox + t; y = oy; } else if (side == 1) { x = ox + 40; y = oy + t; }
      else if (side == 2) { x = ox + 40 - t; y = oy + 40; } else { x = ox; y = oy + 40 - t; }
    } else { x = 128; y = 128; }
    frame[2 * i] = x; frame[2 * i + 1] = y;
  }
  pinMode(4, OUTPUT); digitalWrite(4, HIGH);
  tftSPI.begin(18, -1, 19, 5);
  tft.init(135, 240); tft.setSPISpeed(40000000); tft.setRotation(1);
  showVariant();

  evQ = xQueueCreate(32, sizeof(dac_event_data_t));
  dac_continuous_config_t cfg = {};
  cfg.chan_mask = DAC_CHANNEL_MASK_ALL; cfg.desc_num = 8; cfg.buf_size = 2048;
  cfg.freq_hz = CONV_RATE; cfg.offset = 0; cfg.clk_src = DAC_DIGI_CLK_SRC_DEFAULT;
  cfg.chan_mode = DAC_CHANNEL_MODE_ALTER;
  ESP_ERROR_CHECK(dac_continuous_new_channels(&cfg, &dac));
  dac_event_callbacks_t cbs = {}; cbs.on_convert_done = onDone;
  ESP_ERROR_CHECK(dac_continuous_register_event_callback(dac, &cbs, nullptr));
  ESP_ERROR_CHECK(dac_continuous_enable(dac));
  ESP_ERROR_CHECK(dac_continuous_start_async_writing(dac));
  xTaskCreatePinnedToCore(feeder, "feed", 6144, nullptr, configMAX_PRIORITIES - 2, nullptr, 0);
}

void loop() {
  static bool last = true;
  bool b = digitalRead(0);
  bool press = (!b && last);
  last = b;
  while (Serial.available()) { int c = Serial.read(); if (c == '0' || c == '1') { gVariant = c - '0'; showVariant(); } }
  if (press) { gVariant = !gVariant; showVariant(); delay(200); }
  delay(10);
}
