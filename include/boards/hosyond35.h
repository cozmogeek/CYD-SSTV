#pragma once

// Hosyond / LCDwiki ES3C35P — 3.5" ESP32-S3 N16R8, ST77922 QSPI 320×480,
// ES8311 codec + mic/speaker, 4-bit SD_MMC, capacitive touch @ 0x55.

static constexpr int kPinTftSclk = 12;
static constexpr int kPinTftD0 = 11;
static constexpr int kPinTftD1 = 13;
static constexpr int kPinTftD2 = 14;
static constexpr int kPinTftD3 = 9;
static constexpr int kPinTftCs = 10;
static constexpr int kPinTftBl = 41;
// Panel reset is tied to CHIP_PU (board RESET) — not a GPIO.

static constexpr int kPinI2cSda = 38;
static constexpr int kPinI2cScl = 39;
static constexpr int kPinTpRst = 48;
static constexpr int kPinTpIrq = 47;
static constexpr int kTouchI2cAddr = 0x55;
static constexpr int kEs8311I2cAddr = 0x18;

// SD_MMC 4-bit
static constexpr int kPinSdClk = 5;
static constexpr int kPinSdCmd = 4;
static constexpr int kPinSdD0 = 6;
static constexpr int kPinSdD1 = 7;
static constexpr int kPinSdD2 = 2;
static constexpr int kPinSdD3 = 3;

// ES8311 I2S + amp (PA enable active-low)
static constexpr int kPinI2sMclk = 17;
static constexpr int kPinI2sBclk = 18;
static constexpr int kPinI2sWs = 21;
static constexpr int kPinI2sDout = 15;  // ESP → codec DAC
static constexpr int kPinI2sDin = 16;   // codec ADC → ESP
static constexpr int kPinPaEnable = 1;

// Battery sense (÷2 divider into ADC). Was briefly used as line-in; mic is the
// only audio capture path (ES8311 MEMS). Header GPIOs 45/46 are not ADC-capable.
static constexpr int kPinLineIn = -1;
static constexpr int kPinBatteryAdc = 8;

// GPS on expansion header (strapping pins — leave floating at boot).
static constexpr int kPinGpsRx = 45;
static constexpr int kPinGpsTx = 46;
static constexpr int kGpsBaud = 9600;

// Single WS2812 on GPIO40 (not discrete RGB like the CYD).
static constexpr int kPinLedWs2812 = 40;
static constexpr int kPinLedR = -1;
static constexpr int kPinLedG = -1;
static constexpr int kPinLedB = -1;

// Panel is native 320×480 and ignores MADCTL MV (no HW landscape). UI is a
// 480×320 PSRAM canvas, software-rotated onto the glass (see ui present()).
static constexpr int kDisplayRotation = 0;  // panel native portrait
static constexpr int kScreenW = 480;
static constexpr int kScreenH = 320;
// 90° puts USB on the right; 270° was landscape but USB on the left.
static constexpr float kPanelSoftRotateDeg = 90.f;

// Codec path is mono I2S @ 22050 — no stereo-frame decimate.
static constexpr int kAudioSampleRate = 22050;
static constexpr int kAudioDecimate = 1;
static constexpr float kAudioRateCal = 1.f;

// ES8311 samples are fuller-scale than the CYD SAR ADC; start conservative.
static constexpr float kAudioNormDivisor = 12000.f;
static constexpr float kAudioMonitorAgcTarget = 4000.f;
static constexpr float kAudioMonitorAgcFloor = 80.f;
static constexpr float kAudioMonitorAgcMax = 8.f;
static constexpr float kAudioMonitorDrive = 1.1f;
static constexpr float kAudioMonitorDacSwing = 0.f;  // unused (I2S DAC)
static constexpr float kAudioMonitorGateOpen = 100.f;
static constexpr float kAudioMonitorGateClose = 40.f;

static constexpr int kScopeColumns = 220;

inline float sstvSampleRateHz() {
  return static_cast<float>(kAudioSampleRate) * kAudioRateCal;
}
