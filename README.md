# ESP32 XY scope art

Draws on an oscilloscope in **XY mode** using the two real 8-bit DACs of an ESP32. Built for the
**TTGO / LilyGo T-Display** (original ESP32, 135x240 ST7789; the T-Display-S3 has no DAC).

## Wiring
| Scope | T-Display |
|---|---|
| CH1 (X) | GPIO25 (DAC1) |
| CH2 (Y) | GPIO26 (DAC2) |
| GND | GND |

Scope in XY mode, DC coupled, about 0.5 V/div. No filter needed.

## Main sketch: `xy_scope_modes/`
Scroll the modes with the buttons (GPIO0 = next, GPIO35 = previous):

1. Lissajous test pattern (boot default)
2. XY dog, static
3. 3D spinning wireframe text "IMSAIDOG"
4. XY dog with wagging tail

The screen shows the mode, the pin assignments and a live preview.

### How it works
A feeder task refills the DAC's DMA ring (ESP32 `dac_continuous`, async + alternate mode) with
frames of X,Y points; one stream serves every mode so switching and animation are glitch-free.
Notes learned the hard way:
- In alternate mode `freq_hz` is the rate of *each* channel (points/s = `freq_hz`).
- The blocking `dac_continuous_write` never recovers from an underrun; use async mode.
- Feed every DMA buffer a **full** slice. Frame-aligned slices ending in a short slice made the DAC
  drop the following slice (the dog's head vanished). `diag_stream/` is the scope test that showed it.

## Generating the artwork
- `dog_xy/make_path.py dog.jpg [spacing]`: thins a black-ink line drawing to one continuous XY path
  (numpy + Pillow only), joins pieces with short bridges, tags the tail for animation, writes
  `dog_path.h`. Copy the header into the sketch folder.
- `xy_scope_modes/make_text3d.py IMSAIDOG`: stroke font -> extruded wireframe -> one closed Euler walk
  -> `text3d_data.h`.

A scope has no beam blanking, so every pen lift shows as a line; hence the bridges and the single walk.

## Other sketches
- `lissajous_ttgo/`: original Lissajous on the DACs (task + timer).
- `dog_xy/dog_xy.ino`: static dog with cyclic DMA.
- `xy_scope_combo/`: dog + Lissajous with a mode button (earlier version).
- `diag_stream/`: square-per-slice DMA diagnostic.

## Build / flash (arduino-cli)
```
arduino-cli compile --fqbn esp32:esp32:lilygo_t_display xy_scope_modes --output-dir out
python -m esptool --chip esp32 --port COMx --baud 460800 write_flash -z 0x0 out/xy_scope_modes.ino.merged.bin
```
The esptool bundled with core 3.3.11 (5.x) hung at connect on this board; esptool 4.3 worked.
Libraries: Adafruit GFX, Adafruit ST7735 and ST7789 Library.
