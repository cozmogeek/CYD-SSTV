#pragma once

// ESP32-2432S028 (Cheap Yellow Display) pinout.
// Display and touch are on separate SPI buses from the SD card.
// GPIO 35 is input-only and is not used by the board, so it is the audio ADC.

static constexpr int kPinTftSclk = 14;
static constexpr int kPinTftMosi = 13;
static constexpr int kPinTftMiso = 12;
static constexpr int kPinTftCs = 15;
static constexpr int kPinTftDc = 2;
static constexpr int kPinTftBl = 21;

static constexpr int kPinTpSclk = 25;
static constexpr int kPinTpMosi = 32;
static constexpr int kPinTpMiso = 39;
static constexpr int kPinTpCs = 33;
static constexpr int kPinTpIrq = 36;

static constexpr int kPinSdSck = 18;
static constexpr int kPinSdMiso = 19;
static constexpr int kPinSdMosi = 23;
static constexpr int kPinSdCs = 5;

static constexpr int kPinAudio = 35;   // ADC1 channel 7 (radio line in)
static constexpr int kPinSpeaker = 26; // DAC2 → onboard 8002A amp → SPEAK

// Optional ATGM336H / NEO-6M GPS on CYD CN1 (UART — not I2C).
// CN1 silk: GND | GPIO22 | GPIO27 | 3V3
// Crossed UART (default, tried first @ 9600):
//   GPS TX → GPIO 22 (ESP RX), GPS RX → GPIO 27 (ESP TX)
//   GPS VCC → 3V3, GPS GND → GND
// Firmware auto-tries other bauds, then a TX/RX swap, if this stays quiet.
static constexpr int kPinGpsRx = 22;
static constexpr int kPinGpsTx = 27;
static constexpr int kGpsBaud = 9600;

// RGB LED is active low.
static constexpr int kPinLedR = 4;
static constexpr int kPinLedG = 16;
static constexpr int kPinLedB = 17;

// ST7789 (default env:cyd): landscape rot 1 = 320x240, full glass width.
// ILI9341 (env:cyd_ili9341): rot 6 = 240x320 upright with USB on the right.
#if defined(CYD_PANEL_ILI9341)
static constexpr int kDisplayRotation = 6;
static constexpr int kScreenW = 240;
static constexpr int kScreenH = 320;
#else
static constexpr int kDisplayRotation = 1;
static constexpr int kScreenW = 320;
static constexpr int kScreenH = 240;
#endif

// I2S ADC / decoder PCM rate. PicoSSTV mode tables use this same Fs.
// ESP32 built-in ADC I2S typically emits stereo frames (duplicate L/R) — keep
// kAudioDecimate=2 so the decoder sees one sample per ADC conversion.
// Decoder Fs stays at kAudioSampleRate (decimate drops the duplicate, it does
// not halve wall-clock rate). Fine-trim slant with kAudioRateCal if needed;
// AUD logs also print measured feed Hz.
static constexpr int kAudioSampleRate = 22050;
static constexpr int kAudioDecimate = 2;
// From live AUD fs≈21877: even ~0.8% error shears Robot36 into diagonals.
static constexpr float kAudioRateCal = 21877.f / 22050.f;

// ADC counts from mid-rail → meter/decoder full scale. Tuned from live AUD log:
// radio-on pkAdc≈30, idle≈3 — 45 maps that to ~67% with headroom for louder peaks.
static constexpr float kAudioNormDivisor = 45.f;

// SPEAK monitor only (not meter/decoder). Bandpass + light AGC + soft limit.
// Live radio is often tiny at the ADC (AUD pkAdc≈4–30); a fixed gate/scale
// muted it. AGC lifts weak signal; gate only kills near-zero hiss.
static constexpr float kAudioMonitorAgcTarget = 14.f;  // aim |sample| env here
static constexpr float kAudioMonitorAgcFloor = 1.2f;   // don't boost pure idle
static constexpr float kAudioMonitorAgcMax = 10.f;     // cap boost
static constexpr float kAudioMonitorDrive = 1.2f;
static constexpr float kAudioMonitorDacSwing = 90.f;
// Gate on filtered envelope (ADC counts). Must sit under real radio pkAdc.
static constexpr float kAudioMonitorGateOpen = 1.5f;
static constexpr float kAudioMonitorGateClose = 0.7f;

static constexpr int kScopeColumns = 220;

inline float sstvSampleRateHz() {
  return static_cast<float>(kAudioSampleRate) * kAudioRateCal;
}
