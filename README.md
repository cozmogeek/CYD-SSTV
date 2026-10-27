# CYD-SSTV

SSTV decoder for the ESP32-2432S028 (Cheap Yellow Display). It listens on GPIO 35, locks onto a VIS header, paints the picture on the 320×240 panel as each line is decoded, and streams a bitmap to the SD card.

Robot 36 is 320×240, so it fills the screen one pixel per sample. Other modes are scaled to the same panel. The bitmap on the card is the mode’s native resolution.

## Build

Open this folder in VS Code with the PlatformIO extension and use **Build** / **Upload**. The environment is `cyd` in `platformio.ini` (ESP32 Arduino core 2.x). A newer core will not compile: audio uses the built-in ADC through the legacy I2S driver.

```
pio run -e cyd
pio run -e cyd -t upload
pio device monitor
```

Serial is 115200. Hold USB on the **right**. The UI is drawn into a real **320×240** framebuffer, then rotated onto the panel. Splash shows `320 x 240 landscape`. If it is upside down or mirrored, press `f` to try the next angle (90 / -90 / 270 / -270). `s` settings, `x` stop.

## Wiring

GPIO 35 is input-only and reads 0–3.3 V. Bias it to mid-rail and AC-couple the radio:

```
3.3 V ---- 10k ----+---- 10k ---- GND
                   |
radio ---- 1uF ----+---- 1k ---- GPIO 35
```

Use the headphone jack. Firmware is scaled for typical headphone levels through
that network — raise the radio until the meter sits in the yellow (often well
below max volume). If it still barely moves, check the bias resistors and the
1 µF coupling cap; if it pegs/CLIP with the volume low, increase
`kAudioNormDivisor` / `kAudioMonitorGain` in `include/config.h` if needed.
Prefer a clean radio setting and the SPEAK slider to listen — don’t crank the
radio into distortion.

Optional **ATGM336H** (or NEO-6M) GPS plugs into the CYD **CN1** header. That
port is often described as I2C, but these modules talk **UART NMEA**, not I2C:

| GPS pin | CYD CN1 |
|--------:|---------|
| GND | GND |
| TX | GPIO 22 |
| RX | GPIO 27 |
| VCC | 3V3 |

UART must cross (module TX → ESP RX on 22). Boot tries **9600 + that pin map
first**; other bauds and a TX/RX swap are only fallbacks. The module LED only
means power. A time fix needs sky view (often under a minute outdoors). Idle
shows GPS time when locked, or a wiring/fix hint otherwise.

With a valid GPS clock, files are named `SSTV_YYYYMMDD_HHMMSSZ.bmp` (UTC). Otherwise they are `SSTV_0001.bmp`, `SSTV_0002.bmp`, and so on, under `/sstv` on the card. A decode that is stopped early still writes a valid BMP of the lines received.

The SD slot is the board’s VSPI socket (CS GPIO 5). Format the card FAT32.

## Screen

While idle the panel is a level meter. A VIS header replaces it with the image and a STOP control. The gear in the top right opens settings:

- **Audio** — live waveform and the same level meter, for setting the radio’s output.
- **Files** — WAV, MP3, M4A, or AAC on the card (`/`, `/audio`, or `/sstv`). Decode plays the file through the same decoder and saves each picture it finds.

The LED is green while listening, red while a picture is coming in, and blue in settings.

## Modes

| VIS | Mode | Image |
|----:|------|--------|
| 8 | Robot 36 | 320×240 color |
| 12 | Robot 72 | 320×240 color |
| 10 | Robot 24 | 320×240 black and white |
| 6 | Robot 12 | 320×120 black and white |
| 44 | Martin 1 | 320×256 |
| 40 | Martin 2 | 320×256 |
| 60 | Scottie 1 | 320×256 |
| 56 | Scottie 2 | 320×256 |
| 76 | Scottie DX | 320×256 |
| 55 | Wrasse SC2-180 | 320×256 |
| 63 | Wrasse SC2-120 | 320×256 |
| 95 | PD-120 | 640×496 |
| 96 | PD-180 | 640×496 |
| 97 | PD-240 | 640×496 |

## Decoder check

`tools/test_decoder.cpp` builds a Robot 36, Martin 1, and Scottie 1 header on the host and checks the pixels. It does not need the board:

```
g++ -std=c++17 -O2 -I include -o tools/test_decoder.exe ^
  tools/test_decoder.cpp src/sstv_demod.cpp src/sstv_decoder.cpp src/sstv_modes.cpp
tools\test_decoder.exe
```
