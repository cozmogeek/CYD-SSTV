#if defined(BOARD_HASYOND35)

#include "audio_in.hpp"

#include "pipeline.hpp"
#include "sstv_decoder.hpp"

#include <Arduino.h>
#include <Wire.h>
#include <driver/i2s.h>

#include <cmath>
#include <cstring>

namespace {

portMUX_TYPE gMux = portMUX_INITIALIZER_UNLOCKED;

float gDc = 0.f;
float gPeak = 0.f;
float gHold = 0.f;
float gRms = 0.f;
bool gClip = false;
uint32_t gClipUntil = 0;

constexpr int kHoldBuckets = 30;
float gHoldHist[kHoldBuckets] = {};
int gHoldHistIdx = 0;
float gHoldBucket = 0.f;
uint32_t gHoldBucketAt = 0;

volatile bool gMonitorEnabled = false;
volatile int gMonitorVol = 50;
volatile AudioInput gInput = AudioInput::Mic;
volatile bool gCaptureEnabled = true;
bool gMonitorArmed = false;
bool gPaOn = false;

float gMonHpfX = 0.f;
float gMonHpfY = 0.f;
float gMonLpf = 0.f;
float gMonEnv = 0.f;
float gMonGate = 0.f;

int16_t gScopeMin[2][kScopeColumns];
int16_t gScopeMax[2][kScopeColumns];
int gScopeFill = 0;
volatile int gScopePublished = 0;
int gScopeCol = 0;
int16_t gColMin = 32767;
int16_t gColMax = -32768;
int gColCount = 0;

double gSumSq = 0;
int gSumN = 0;

int gLogRawMin = 32767;
int gLogRawMax = -32768;
int gLogRawLast = 0;
float gLogCenMax = 0.f;
uint32_t gLogAt = 0;

uint32_t gRateCount = 0;
uint32_t gRateAt = 0;
float gRateHz = 0.f;
float gRatePrev = 0.f;
uint8_t gRateAgree = 0;
bool gRateApplied = false;

bool es8311Write(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(kEs8311I2cAddr);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission() == 0;
}

uint8_t es8311Read(uint8_t reg) {
  Wire.beginTransmission(kEs8311I2cAddr);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) {
    return 0;
  }
  if (Wire.requestFrom(kEs8311I2cAddr, 1) != 1) {
    return 0;
  }
  return static_cast<uint8_t>(Wire.read());
}

// ES8311 bring-up for fs=22050, MCLK=fs*256 (ESPHome coefficient table).
// Prior init never powered PGA/ADC (missing 0x0D/0x0E) so the mic was silent.
bool es8311Begin() {
  // Coeff for mclk=5644800, rate=22050:
  // pre_div=1, pre_mult=1, adc_div=1, dac_div=1, fs_mode=0,
  // lrck_h=0, lrck_l=0xFF, bclk_div=4, adc_osr=0x10, dac_osr=0x10
  delay(20);
  es8311Write(0x00, 0x1F);  // reset
  delay(20);
  es8311Write(0x00, 0x00);

  // Clock manager — MCLK from pin, all clocks on.
  es8311Write(0x01, 0x3F);
  es8311Write(0x02, 0x00);  // (pre_div-1)<<5 | pre_mult<<3
  es8311Write(0x03, 0x10);  // fs_mode | adc_osr
  es8311Write(0x04, 0x10);  // dac_osr
  es8311Write(0x05, 0x00);  // adc/dac div
  es8311Write(0x06, 0x03);  // bclk_div-1 = 3
  es8311Write(0x07, 0x00);  // lrck_h
  es8311Write(0x08, 0xFF);  // lrck_l (256 BCLK/frame)

  // SDP 16-bit I2S (slave).
  es8311Write(0x09, 0x0C);
  es8311Write(0x0A, 0x0C);

  // Analog mic: Mic1 differential, PGA +30 dB.
  es8311Write(0x14, 0x1A);
  es8311Write(0x16, 0x24);  // ADC gain scale
  es8311Write(0x17, 0xBF);  // ADC digital volume (~0 dB)

  // Power-up sequence (ESPHome order) — these were the silent-mic killers.
  es8311Write(0x0D, 0x01);  // power up analog
  es8311Write(0x0E, 0x02);  // enable PGA + ADC modulator
  es8311Write(0x12, 0x00);  // power up DAC
  es8311Write(0x13, 0x10);  // enable analog output / HP drive
  es8311Write(0x1C, 0x6A);  // ADC EQ bypass + DC cancel
  es8311Write(0x37, 0x08);  // DAC EQ bypass
  es8311Write(0x31, 0x00);  // DAC unmute (DSM/DEM)
  es8311Write(0x32, 0xC8);  // DAC ~+4 dB (0xBF=0 dB); was max and too hot
  es8311Write(0x00, 0x80);  // CSM power on

  const uint8_t id = es8311Read(0xFD);
  const uint8_t id2 = es8311Read(0xFE);
  const uint8_t r12 = es8311Read(0x12);
  const uint8_t r13 = es8311Read(0x13);
  const uint8_t r31 = es8311Read(0x31);
  const uint8_t r32 = es8311Read(0x32);
  Serial.printf("ES8311 id=0x%02X%02X 12=%02X 13=%02X 31=%02X 32=%02X\n", id, id2, r12, r13, r31,
                r32);
  return id != 0;
}

// Clocks must be running before the DAC path is useful — call again after I2S start.
void es8311UnmuteDac() {
  es8311Write(0x12, 0x00);
  es8311Write(0x13, 0x10);
  es8311Write(0x31, 0x00);
  es8311Write(0x32, 0xC8);
  es8311Write(0x00, 0x80);
}

void es8311MuteDac() {
  // Soft-mute both DAC channels so an idle codec isn't driving the amp input.
  es8311Write(0x31, 0x33);
}

void setPa(bool on) {
  if (on == gPaOn) {
    return;
  }
  if (on) {
    es8311UnmuteDac();
    digitalWrite(kPinPaEnable, LOW);  // active low enable (SC8002B)
    gPaOn = true;
    delay(8);  // amp ramp
  } else {
    digitalWrite(kPinPaEnable, HIGH);  // shutdown
    gPaOn = false;
    es8311MuteDac();
  }
}

// Duplex I2S on this codec: TX without RX fills the receive DMA and the
// legacy driver goes silent / later panics. Always discard pending RX.
void i2sDrainRx() {
  static int16_t sink[256];
  size_t bytes = 0;
  for (int n = 0; n < 8; ++n) {
    const esp_err_t err = i2s_read(I2S_NUM_0, sink, sizeof(sink), &bytes, 0);
    if (err != ESP_OK || bytes == 0) {
      break;
    }
  }
}

// Interleaved L/R frames. Always drain RX first — duplex DMA otherwise stalls TX.
bool i2sWriteFrames(const int16_t* interleavedLr, int frames) {
  if (!interleavedLr || frames <= 0) {
    return false;
  }
  const uint8_t* p = reinterpret_cast<const uint8_t*>(interleavedLr);
  size_t left = static_cast<size_t>(frames) * sizeof(int16_t) * 2;
  while (left > 0) {
    i2sDrainRx();
    size_t written = 0;
    const esp_err_t err = i2s_write(I2S_NUM_0, p, left, &written, pdMS_TO_TICKS(50));
    if (err != ESP_OK || written == 0) {
      return false;
    }
    p += written;
    left -= written;
  }
  return true;
}

void i2sWriteStereo(int16_t l, int16_t r) {
  int16_t stereo[2] = {l, r};
  i2sWriteFrames(stereo, 1);
}

void publishLevels(float peak, float hold, float rms, bool clip) {
  portENTER_CRITICAL(&gMux);
  gPeak = peak;
  gHold = hold;
  gRms = rms;
  gClip = clip;
  portEXIT_CRITICAL(&gMux);
}

float refreshHoldPeak(float mag, uint32_t now) {
  if (mag > gHoldBucket) {
    gHoldBucket = mag;
  }
  if (gHoldBucketAt == 0) {
    gHoldBucketAt = now;
  }
  if (static_cast<uint32_t>(now - gHoldBucketAt) >= 100u) {
    gHoldHist[gHoldHistIdx] = gHoldBucket;
    gHoldHistIdx = (gHoldHistIdx + 1) % kHoldBuckets;
    gHoldBucket = 0.f;
    gHoldBucketAt = now;
    float hold = 0.f;
    for (int i = 0; i < kHoldBuckets; ++i) {
      if (gHoldHist[i] > hold) {
        hold = gHoldHist[i];
      }
    }
    gHold = hold;
  } else if (mag > gHold) {
    gHold = mag;
  }
  return gHold;
}

bool monitorAllowed() {
  return gInput == AudioInput::Line;
}

void writeMonitorSample(float centered) {
  const bool mon = gMonitorEnabled && monitorAllowed();
  const int vol = gMonitorVol;
  if (!(mon && vol > 0)) {
    if (gMonitorArmed) {
      setPa(false);
      gMonitorArmed = false;
      gMonGate = 0.f;
      gMonEnv = 0.f;
    }
    return;
  }

  constexpr float kHpfA = 0.950f;
  constexpr float kLpfA = 0.58f;
  const float hpf = kHpfA * (gMonHpfY + centered - gMonHpfX);
  gMonHpfX = centered;
  gMonHpfY = hpf;
  gMonLpf += kLpfA * (hpf - gMonLpf);

  const float mag = gMonLpf >= 0.f ? gMonLpf : -gMonLpf;
  if (mag > gMonEnv) {
    gMonEnv += 0.25f * (mag - gMonEnv);
  } else {
    gMonEnv += 0.015f * (mag - gMonEnv);
  }
  const bool wantOpen =
      gMonGate > 0.5f ? (gMonEnv > kAudioMonitorGateClose) : (gMonEnv >= kAudioMonitorGateOpen);
  gMonGate += 0.12f * ((wantOpen ? 1.f : 0.f) - gMonGate);

  float agcIn = gMonEnv;
  if (agcIn < kAudioMonitorAgcFloor) {
    agcIn = kAudioMonitorAgcFloor;
  }
  float agc = kAudioMonitorAgcTarget / agcIn;
  if (agc > kAudioMonitorAgcMax) {
    agc = kAudioMonitorAgcMax;
  } else if (agc < 0.35f) {
    agc = 0.35f;
  }

  float s = (gMonLpf / kAudioMonitorAgcTarget) * agc * kAudioMonitorDrive * gMonGate *
            (static_cast<float>(vol) / 100.f);
  s = tanhf(s);
  // I2S DAC expects int16; keep headroom.
  const int16_t pcm = static_cast<int16_t>(s * 20000.f);
  setPa(true);
  i2sWriteStereo(pcm, pcm);
  gMonitorArmed = true;
}

void processSample(float centered, bool live, SstvDecoder& decoder, uint32_t nowMs) {
  gDc += 0.002f * (centered - gDc);
  const float ac = centered - gDc;
  float norm = ac / kAudioNormDivisor;
  if (norm > 1.5f) {
    norm = 1.5f;
  } else if (norm < -1.5f) {
    norm = -1.5f;
  }

  const int raw = static_cast<int>(centered);
  if (raw < gLogRawMin) {
    gLogRawMin = raw;
  }
  if (raw > gLogRawMax) {
    gLogRawMax = raw;
  }
  gLogRawLast = raw;
  const float absAc = ac >= 0.f ? ac : -ac;
  if (absAc > gLogCenMax) {
    gLogCenMax = absAc;
  }

  const float mag = norm >= 0.f ? norm : -norm;
  if (mag > gPeak) {
    gPeak = mag;
  } else {
    gPeak *= 0.9996f;
  }
  gSumSq += static_cast<double>(norm) * norm;
  gSumN += 1;
  if (gSumN >= 1024) {
    gRms = sqrtf(static_cast<float>(gSumSq / gSumN));
    gSumSq = 0;
    gSumN = 0;
  }

  const bool hard = mag >= 1.0f;
  if (hard) {
    gClipUntil = millis() + 600;
  }
  const bool clipNow = hard || static_cast<int32_t>(millis() - gClipUntil) < 0;

  const int16_t scope =
      static_cast<int16_t>(ac > 2047.f ? 2047.f : ac < -2048.f ? -2048.f : ac);
  if (scope < gColMin) {
    gColMin = scope;
  }
  if (scope > gColMax) {
    gColMax = scope;
  }
  gColCount += 1;
  constexpr int columnsPerSample = 6;
  if (gColCount >= columnsPerSample) {
    gScopeMin[gScopeFill][gScopeCol] = gColMin;
    gScopeMax[gScopeFill][gScopeCol] = gColMax;
    gScopeCol += 1;
    gColMin = 32767;
    gColMax = -32768;
    gColCount = 0;
    if (gScopeCol >= kScopeColumns) {
      gScopePublished = gScopeFill;
      gScopeFill ^= 1;
      gScopeCol = 0;
    }
  }

  gRateCount += 1;
  if (live) {
    decoder.feed(norm);
  }

  writeMonitorSample(ac);
  const float hold = refreshHoldPeak(mag, nowMs);
  publishLevels(gPeak, hold, gRms, clipNow);
}

}  // namespace

void audioInvalidateRateCal() {
  gRateApplied = false;
  gRateAgree = 0;
  gRatePrev = 0.f;
}

void audioBegin() {
  std::memset(gScopeMin, 0, sizeof(gScopeMin));
  std::memset(gScopeMax, 0, sizeof(gScopeMax));

  pinMode(kPinPaEnable, OUTPUT);
  digitalWrite(kPinPaEnable, HIGH);  // SC8002B: HIGH = shutdown
  gPaOn = false;

  Wire.begin(kPinI2cSda, kPinI2cScl, 400000);
  es8311Begin();

  // GPIO8 is battery ADC now (see battery.cpp) — mic-only via ES8311 I2S.

  i2s_config_t cfg = {};
  cfg.mode = static_cast<i2s_mode_t>(I2S_MODE_MASTER | I2S_MODE_RX | I2S_MODE_TX);
  cfg.sample_rate = kAudioSampleRate;
  cfg.bits_per_sample = I2S_BITS_PER_SAMPLE_16BIT;
  cfg.channel_format = I2S_CHANNEL_FMT_RIGHT_LEFT;
  cfg.communication_format = I2S_COMM_FORMAT_STAND_I2S;
  cfg.intr_alloc_flags = ESP_INTR_FLAG_LEVEL1;
  cfg.dma_buf_count = 8;
  cfg.dma_buf_len = 256;
  // APLL + fixed MCLK required by the ES8311 coeff table (fs*256). Actual
  // Fs can still drift a fraction — measure below and teach the decoder.
  cfg.use_apll = true;
  cfg.tx_desc_auto_clear = true;
  cfg.fixed_mclk = kAudioSampleRate * 256;

  const esp_err_t install = i2s_driver_install(I2S_NUM_0, &cfg, 0, nullptr);
  i2s_pin_config_t pins = {};
  pins.mck_io_num = kPinI2sMclk;
  pins.bck_io_num = kPinI2sBclk;
  pins.ws_io_num = kPinI2sWs;
  pins.data_out_num = kPinI2sDout;
  pins.data_in_num = kPinI2sDin;
  const esp_err_t pinErr = i2s_set_pin(I2S_NUM_0, &pins);

  // Zero-fill a few frames so BCLK/WS/MCLK are running. Keep DAC muted and PA
  // shut until splash / monitor actually needs the speaker (saves battery).
  {
    int16_t z[128] = {};
    i2sWriteFrames(z, 64);
  }
  es8311MuteDac();
  setPa(false);
  Serial.printf("I2S codec rate %d install=%d pins=%d PA=GPIO%d active-low enable\n",
                kAudioSampleRate, static_cast<int>(install), static_cast<int>(pinErr), kPinPaEnable);
}

void audioSetMonitor(bool enabled, int volumePct) {
  if (volumePct < 0) {
    volumePct = 0;
  }
  if (volumePct > 100) {
    volumePct = 100;
  }
  // Mic mode never monitors — feedback into the MEMS.
  if (gInput == AudioInput::Mic) {
    enabled = false;
  }
  portENTER_CRITICAL(&gMux);
  gMonitorEnabled = enabled;
  gMonitorVol = volumePct;
  portEXIT_CRITICAL(&gMux);
  if (!enabled || volumePct <= 0) {
    setPa(false);
    gMonitorArmed = false;
    gMonGate = 0.f;
    gMonEnv = 0.f;
  }
}

void audioSetInput(AudioInput input) {
  // No line-in pin — GPIO8 is the battery divider.
  if (input != AudioInput::Mic) {
    input = AudioInput::Mic;
  }
  portENTER_CRITICAL(&gMux);
  gInput = input;
  // Fresh envelope after a source change so the meter doesn't stick.
  gPeak = 0.f;
  gHold = 0.f;
  gRms = 0.f;
  gDc = 0.f;
  gHoldBucket = 0.f;
  gHoldHistIdx = 0;
  std::memset(gHoldHist, 0, sizeof(gHoldHist));
  portEXIT_CRITICAL(&gMux);
  audioSetMonitor(false, gMonitorVol);
  Serial.println("AUD input=mic (speaker monitor off)");
}

AudioInput audioGetInput() {
  return gInput;
}

bool audioInputHasMic() {
  return true;
}

bool audioInputHasLine() {
  return false;
}

void audioSetCaptureEnabled(bool enabled) {
  if (enabled == gCaptureEnabled) {
    return;
  }
  gCaptureEnabled = enabled;
  if (enabled) {
    // Same bring-up path as es8311Begin — analog + PGA/ADC on.
    es8311Write(0x0D, 0x01);
    es8311Write(0x0E, 0x02);
    es8311Write(0x00, 0x80);
    Serial.println("AUD capture on (mic ADC up)");
  } else {
    // Drop PGA/ADC modulator and analog mic bias — biggest codec win.
    es8311Write(0x0E, 0x00);
    es8311Write(0x0D, 0x00);
    portENTER_CRITICAL(&gMux);
    gPeak = 0.f;
    gHold = 0.f;
    gRms = 0.f;
    gHoldBucket = 0.f;
    std::memset(gHoldHist, 0, sizeof(gHoldHist));
    portEXIT_CRITICAL(&gMux);
    Serial.println("AUD capture off (mic ADC down)");
  }
}

bool audioCaptureEnabled() {
  return gCaptureEnabled;
}

void audioTask(void*) {
  static int16_t i2sBuf[512];
  for (;;) {
    const AudioInput input = gInput;
    const bool capture = gCaptureEnabled;
    const bool live = pipelineLive() && capture;
    SstvDecoder& decoder = pipelineDecoder();
    const uint32_t nowMs = millis();

    // Always drain I2S RX — duplex stays armed for the ES8311.
    size_t bytes = 0;
    const esp_err_t err =
        i2s_read(I2S_NUM_0, i2sBuf, sizeof(i2sBuf), &bytes, pdMS_TO_TICKS(20));
    (void)input;
    if (err != ESP_OK || bytes < sizeof(int16_t) * 2) {
      continue;
    }
    const int frames = static_cast<int>(bytes / (sizeof(int16_t) * 2));
    if (!capture) {
      // Mic biased off — skip DSP; keep levels at zero for the UI.
      publishLevels(0.f, 0.f, 0.f, false);
      continue;
    }
    for (int i = 0; i < frames; ++i) {
      // ES8311 is mono; slot can land on L or R depending on WS. Take the
      // louder of the two so a quiet/zero slot doesn't starve the meter.
      const int16_t l = i2sBuf[i * 2];
      const int16_t r = i2sBuf[i * 2 + 1];
      const int16_t al = l >= 0 ? l : static_cast<int16_t>(-l);
      const int16_t ar = r >= 0 ? r : static_cast<int16_t>(-r);
      processSample(static_cast<float>(ar > al ? r : l), live, decoder, nowMs);
    }

    publishLevels(gPeak, gHold, gRms, static_cast<int32_t>(nowMs - gClipUntil) < 0);

    if (gRateAt == 0) {
      gRateAt = nowMs;
    }
    const uint32_t rateDt = static_cast<uint32_t>(nowMs - gRateAt);
    if (rateDt >= 2000u && gRateCount > 0) {
      gRateHz = 1000.f * static_cast<float>(gRateCount) / static_cast<float>(rateDt);
      gRateCount = 0;
      gRateAt = nowMs;
      // Never rebuild mid-image / offline. Require two agreeing 2 s windows
      // before touching the decoder — a single noisy startup window used to
      // lock in a bad Fs and purple-shear every live pass.
      if (!gRateApplied && live && !decoder.inImage() && gRateHz > 8000.f && gRateHz < 48000.f) {
        const float cfg = sstvSampleRateHz();
        const float vsCfg = gRateHz > cfg ? gRateHz / cfg - 1.f : cfg / gRateHz - 1.f;
        if (vsCfg > 0.03f) {
          Serial.printf("AUD Fs cfg=%.0f meas=%.0f (reject outlier)\n", cfg, gRateHz);
          gRateAgree = 0;
          gRatePrev = 0.f;
        } else if (gRatePrev > 0.f) {
          const float vsPrev =
              gRateHz > gRatePrev ? gRateHz / gRatePrev - 1.f : gRatePrev / gRateHz - 1.f;
          if (vsPrev < 0.004f) {
            gRateAgree += 1;
          } else {
            gRateAgree = 0;
          }
          gRatePrev = gRateHz;
          if (gRateAgree >= 1) {
            if (vsCfg > 0.001f) {
              Serial.printf("AUD Fs cfg=%.0f meas=%.0f -> applying measured\n", cfg, gRateHz);
              decoder.setSampleRate(gRateHz);
              decoder.reset();
            } else {
              Serial.printf("AUD Fs cfg=%.0f meas=%.0f (ok)\n", cfg, gRateHz);
            }
            gRateApplied = true;
          }
        } else {
          gRatePrev = gRateHz;
          Serial.printf("AUD Fs cfg=%.0f meas=%.0f (pending confirm)\n", cfg, gRateHz);
        }
      }
    }

    if (gLogAt == 0) {
      gLogAt = nowMs;
    }
    if (static_cast<uint32_t>(nowMs - gLogAt) >= 500u) {
      Serial.printf("AUD mic dc=%.0f raw=%d..%d last=%d pk=%.0f peak=%.0f%% hold=%.0f%% fs=%.0f%s\n",
                    gDc, gLogRawMin, gLogRawMax, gLogRawLast, gLogCenMax, gPeak * 100.f, gHold * 100.f,
                    gRateHz, gClip ? " CLIP" : "");
      gLogRawMin = 32767;
      gLogRawMax = -32768;
      gLogCenMax = 0.f;
      gLogAt = nowMs;
    }
  }
}

AudioLevels audioLevels() {
  AudioLevels out;
  portENTER_CRITICAL(&gMux);
  out.peak = gPeak;
  out.hold = gHold;
  out.rms = gRms;
  out.clip = gClip;
  portEXIT_CRITICAL(&gMux);
  return out;
}

void audioCopyScope(int16_t* minOut, int16_t* maxOut) {
  const int idx = gScopePublished;
  std::memcpy(minOut, gScopeMin[idx], sizeof(int16_t) * kScopeColumns);
  std::memcpy(maxOut, gScopeMax[idx], sizeof(int16_t) * kScopeColumns);
}

namespace {

void i2sTone(float hz, float ms, float amp) {
  const uint32_t n = static_cast<uint32_t>(ms * static_cast<float>(kAudioSampleRate) / 1000.f + 0.5f);
  if (n == 0) {
    return;
  }
  float phase = 0.f;
  const float step = 6.2831853f * hz / static_cast<float>(kAudioSampleRate);
  setPa(true);
  // Chunked TX — sample-at-a-time duplex writes starved the DMA and went silent.
  constexpr int kChunk = 128;
  int16_t buf[kChunk * 2];
  uint32_t i = 0;
  while (i < n) {
    const int frames = static_cast<int>((n - i) > static_cast<uint32_t>(kChunk) ? kChunk : (n - i));
    for (int f = 0; f < frames; ++f) {
      const float s = sinf(phase) * amp;
      phase += step;
      if (phase > 6.2831853f) {
        phase -= 6.2831853f;
      }
      const int16_t pcm = static_cast<int16_t>(s * 18000.f);
      buf[f * 2] = pcm;
      buf[f * 2 + 1] = pcm;
    }
    if (!i2sWriteFrames(buf, frames)) {
      Serial.println("AUD i2s_write fail");
      break;
    }
    i += static_cast<uint32_t>(frames);
    yield();
  }
}

void i2sVisBit(bool one, float amp) {
  i2sTone(one ? 1100.f : 1300.f, 30.f, amp);
}

void i2sSweep(float hz0, float hz1, float ms, float amp) {
  const uint32_t n = static_cast<uint32_t>(ms * static_cast<float>(kAudioSampleRate) / 1000.f + 0.5f);
  if (n == 0) {
    return;
  }
  float phase = 0.f;
  setPa(true);
  constexpr int kChunk = 128;
  int16_t buf[kChunk * 2];
  uint32_t i = 0;
  while (i < n) {
    const int frames = static_cast<int>((n - i) > static_cast<uint32_t>(kChunk) ? kChunk : (n - i));
    for (int f = 0; f < frames; ++f) {
      const float t = static_cast<float>(i + static_cast<uint32_t>(f)) / static_cast<float>(n);
      const float hz = hz0 + (hz1 - hz0) * t;
      phase += 6.2831853f * hz / static_cast<float>(kAudioSampleRate);
      if (phase > 6.2831853f) {
        phase -= 6.2831853f;
      }
      const int16_t pcm = static_cast<int16_t>(sinf(phase) * amp * 18000.f);
      buf[f * 2] = pcm;
      buf[f * 2 + 1] = pcm;
    }
    if (!i2sWriteFrames(buf, frames)) {
      break;
    }
    i += static_cast<uint32_t>(frames);
    yield();
  }
}

void i2sRobot36Line(float amp) {
  i2sTone(1200.f, 9.f, amp);
  i2sTone(1500.f, 3.f, amp);
  i2sSweep(1650.f, 2150.f, 44.f, amp);
  i2sTone(1500.f, 6.f, amp);
  i2sSweep(1550.f, 1950.f, 44.f, amp);
  i2sTone(1500.f, 6.f, amp);
  i2sSweep(1550.f, 1850.f, 44.f, amp);
}

}  // namespace

void audioPlayRobot36Intro(int volumePct) {
  if (volumePct <= 0) {
    volumePct = 70;  // never skip the boot chirp — silent splash hid codec/PA bugs
  }
  if (volumePct > 100) {
    volumePct = 100;
  }
  const float amp = static_cast<float>(volumePct) * (0.45f / 100.f);

  es8311UnmuteDac();
  setPa(true);
  Serial.printf("AUD splash start amp=%.2f PA=%d (expect LOW)\n", amp, digitalRead(kPinPaEnable));

  // Prime duplex DMA with silence, then a loud 1 kHz chirp so PA/DAC are obvious.
  {
    int16_t z[128] = {};
    i2sWriteFrames(z, 64);
  }
  i2sTone(1000.f, 200.f, amp);
  i2sTone(1900.f, 350.f, amp);
  i2sTone(1200.f, 10.f, amp);
  i2sTone(1900.f, 350.f, amp);
  i2sTone(1200.f, 30.f, amp);

  constexpr uint8_t kRobot36Vis = 8;
  int ones = 0;
  for (int i = 0; i < 7; ++i) {
    const bool bit = ((kRobot36Vis >> i) & 1) != 0;
    i2sVisBit(bit, amp);
    ones += bit ? 1 : 0;
  }
  i2sVisBit((ones & 1) != 0, amp);
  i2sTone(1200.f, 30.f, amp);

  for (int line = 0; line < 6; ++line) {
    const float fade = 1.f - 0.12f * static_cast<float>(line);
    i2sRobot36Line(amp * fade);
  }
  i2sTone(1500.f, 80.f, amp * 0.25f);
  i2sTone(1500.f, 60.f, amp * 0.10f);
  setPa(false);
}

#endif  // BOARD_HASYOND35
