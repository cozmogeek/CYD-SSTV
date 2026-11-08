#if !defined(BOARD_HASYOND35)

#include "audio_in.hpp"

#include "pipeline.hpp"
#include "sstv_decoder.hpp"

#include <Arduino.h>
#include <driver/adc.h>
#include <driver/dac.h>
#include <driver/i2s.h>

#include <cmath>
#include <cstring>

namespace {

portMUX_TYPE gMux = portMUX_INITIALIZER_UNLOCKED;

float gDc = 2048.f;
float gPeak = 0.f;
float gHold = 0.f;
float gRms = 0.f;
bool gClip = false;
uint32_t gClipUntil = 0;
bool gLeftJustified = false;

// Rolling ~3 s peak hold: 30 × 100 ms buckets.
constexpr int kHoldBuckets = 30;
float gHoldHist[kHoldBuckets] = {};
int gHoldHistIdx = 0;
float gHoldBucket = 0.f;
uint32_t gHoldBucketAt = 0;

// Speaker monitor via DAC2 (GPIO 26 → 8002A). Amp gain is hot — keep headroom.
// DAC is written from the audio task as each I2S sample arrives (ADC clocks it).
// A second timer clock drifted vs I2S and scrambled speech into "alien" audio.
volatile bool gMonitorEnabled = false;
volatile int gMonitorVol = 50;  // 0–100
bool gMonitorArmed = false;
// Monitor-only DSP (decoder still uses raw `norm`).
float gMonHpfX = 0.f;
float gMonHpfY = 0.f;
float gMonLpf = 0.f;
float gMonEnv = 0.f;
float gMonGate = 0.f;  // 0..1 smooth open amount

int16_t gScopeMin[2][kScopeColumns];
int16_t gScopeMax[2][kScopeColumns];
int gScopeFill = 0;
volatile int gScopePublished = 0;
int gScopeCol = 0;
int16_t gColMin = 32767;
int16_t gColMax = -32768;
int gColCount = 0;

int gDecim = 0;
double gSumSq = 0;
int gSumN = 0;

// Serial level probe (~2 Hz).
int gLogRawMin = 4095;
int gLogRawMax = 0;
int gLogRawLast = 0;
float gLogCenMax = 0.f;
uint32_t gLogAt = 0;

// Wall-clock feed rate (samples actually passed to the decoder).
uint32_t gRateCount = 0;
uint32_t gRateAt = 0;
float gRateHz = 0.f;
bool gRateApplied = false;

int sampleToAdc(int16_t raw) {
  uint16_t u = static_cast<uint16_t>(raw);
  if (u > 4095) {
    gLeftJustified = true;
  }
  if (gLeftJustified) {
    u = static_cast<uint16_t>(u >> 4);
  }
  return u & 0x0FFF;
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

}  // namespace

void audioInvalidateRateCal() {
  gRateApplied = false;
}

void audioBegin() {
  std::memset(gScopeMin, 0, sizeof(gScopeMin));
  std::memset(gScopeMax, 0, sizeof(gScopeMax));

  adc1_config_width(ADC_WIDTH_BIT_12);
  adc1_config_channel_atten(ADC1_CHANNEL_7, ADC_ATTEN_DB_12);

  i2s_config_t cfg = {};
  cfg.mode = static_cast<i2s_mode_t>(I2S_MODE_MASTER | I2S_MODE_RX | I2S_MODE_ADC_BUILT_IN);
  cfg.sample_rate = kAudioSampleRate;
  cfg.bits_per_sample = I2S_BITS_PER_SAMPLE_16BIT;
  // ALL_LEFT + kAudioDecimate=2: built-in ADC emits stereo frames; we keep one.
  cfg.channel_format = I2S_CHANNEL_FMT_ALL_LEFT;
  cfg.communication_format = I2S_COMM_FORMAT_STAND_MSB;
  cfg.intr_alloc_flags = ESP_INTR_FLAG_LEVEL1;
  cfg.dma_buf_count = 6;
  cfg.dma_buf_len = 256;
  cfg.use_apll = false;
  cfg.tx_desc_auto_clear = false;
  cfg.fixed_mclk = 0;

  const esp_err_t install = i2s_driver_install(I2S_NUM_0, &cfg, 0, nullptr);
  const esp_err_t mode = i2s_set_adc_mode(ADC_UNIT_1, ADC1_CHANNEL_7);
  const esp_err_t enable = i2s_adc_enable(I2S_NUM_0);
  Serial.printf("I2S ADC GPIO%d rate %d  install=%d mode=%d enable=%d\n", kPinAudio, kAudioSampleRate,
                static_cast<int>(install), static_cast<int>(mode), static_cast<int>(enable));

  // Onboard speaker amp (SPEAK / P4) is fed from DAC2 on GPIO 26.
  dac_output_enable(DAC_CHANNEL_2);
  dac_output_voltage(DAC_CHANNEL_2, 128);
  Serial.printf("Speaker monitor DAC GPIO%d\n", kPinSpeaker);
}

void audioSetMonitor(bool enabled, int volumePct) {
  if (volumePct < 0) {
    volumePct = 0;
  }
  if (volumePct > 100) {
    volumePct = 100;
  }
  portENTER_CRITICAL(&gMux);
  gMonitorEnabled = enabled;
  gMonitorVol = volumePct;
  portEXIT_CRITICAL(&gMux);
  if (!enabled || volumePct <= 0) {
    dac_output_voltage(DAC_CHANNEL_2, 128);
    gMonitorArmed = false;
    gMonGate = 0.f;
    gMonEnv = 0.f;
  }
}

void audioTask(void*) {
  static int16_t buf[256];
  const int columnsPerSample = 6;  // ~15 ms per scope column at 22050 Hz

  for (;;) {
    size_t bytes = 0;
    const esp_err_t err = i2s_read(I2S_NUM_0, buf, sizeof(buf), &bytes, pdMS_TO_TICKS(100));
    if (err != ESP_OK || bytes < sizeof(int16_t)) {
      continue;
    }
    const int count = static_cast<int>(bytes / sizeof(int16_t));
    const bool live = pipelineLive();
    SstvDecoder& decoder = pipelineDecoder();
    const uint32_t nowMs = millis();

    for (int i = 0; i < count; ++i) {
      const int adc = sampleToAdc(buf[i]);
      gDc += 0.002f * (static_cast<float>(adc) - gDc);
      const float centered = static_cast<float>(adc) - gDc;
      float norm = centered / kAudioNormDivisor;
      if (norm > 1.5f) {
        norm = 1.5f;
      } else if (norm < -1.5f) {
        norm = -1.5f;
      }

      if (adc < gLogRawMin) {
        gLogRawMin = adc;
      }
      if (adc > gLogRawMax) {
        gLogRawMax = adc;
      }
      gLogRawLast = adc;
      const float ac = centered >= 0.f ? centered : -centered;
      if (ac > gLogCenMax) {
        gLogCenMax = ac;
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

      const bool hard = adc < 25 || adc > 4070 || mag >= 1.0f;
      if (hard) {
        gClipUntil = millis() + 600;
      }
      const bool clipNow = hard || static_cast<int32_t>(millis() - gClipUntil) < 0;

      const int16_t scope =
          static_cast<int16_t>(centered > 2047.f ? 2047.f : centered < -2048.f ? -2048.f : centered);
      if (scope < gColMin) {
        gColMin = scope;
      }
      if (scope > gColMax) {
        gColMax = scope;
      }
      gColCount += 1;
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

      if ((++gDecim) < kAudioDecimate) {
        continue;
      }
      gDecim = 0;

      gRateCount += 1;
      if (live) {
        decoder.feed(norm);
      }

      // Speaker tap: bandpass + AGC + soft gate/limit (decoder uses `norm`).
      const bool mon = gMonitorEnabled;
      const int vol = gMonitorVol;
      if (mon && vol > 0) {
        // ~180 Hz HPF + ~3.2 kHz LPF @ ~22 kHz (SSTV/voice band).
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
            gMonGate > 0.5f ? (gMonEnv > kAudioMonitorGateClose)
                            : (gMonEnv >= kAudioMonitorGateOpen);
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
        int v = 128 + static_cast<int>(s * kAudioMonitorDacSwing + (s >= 0.f ? 0.5f : -0.5f));
        if (v < 1) {
          v = 1;
        } else if (v > 254) {
          v = 254;
        }
        dac_output_voltage(DAC_CHANNEL_2, static_cast<uint8_t>(v));
        gMonitorArmed = true;
      } else if (gMonitorArmed) {
        dac_output_voltage(DAC_CHANNEL_2, 128);
        gMonitorArmed = false;
        gMonGate = 0.f;
        gMonEnv = 0.f;
      }

      const float hold = refreshHoldPeak(mag, nowMs);
      if ((i & 63) == 0) {
        publishLevels(gPeak, hold, gRms, clipNow);
      }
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
      // One-shot: teach the decoder the real ADC feed rate. Robot36 shears hard
      // even at ~1% error, so apply anything beyond 0.2%.
      if (!gRateApplied && gRateHz > 8000.f && gRateHz < 48000.f) {
        const float cfg = sstvSampleRateHz();
        const float err = gRateHz > cfg ? gRateHz / cfg - 1.f : cfg / gRateHz - 1.f;
        if (err > 0.002f) {
          Serial.printf("AUD Fs cfg=%.0f meas=%.0f -> applying measured\n", cfg, gRateHz);
          decoder.setSampleRate(gRateHz);
          decoder.reset();
        } else {
          Serial.printf("AUD Fs cfg=%.0f meas=%.0f (ok)\n", cfg, gRateHz);
        }
        gRateApplied = true;
      }
    }

    if (gLogAt == 0) {
      gLogAt = nowMs;
    }
    if (static_cast<uint32_t>(nowMs - gLogAt) >= 500u) {
      Serial.printf(
          "AUD dc=%.0f raw=%d..%d last=%d pkAdc=%.0f peak=%.0f%% hold=%.0f%% fs=%.0f%s%s\n", gDc,
          gLogRawMin, gLogRawMax, gLogRawLast, gLogCenMax, gPeak * 100.f, gHold * 100.f, gRateHz,
          gLeftJustified ? " LJ" : "", gClip ? " CLIP" : "");
      gLogRawMin = 4095;
      gLogRawMax = 0;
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

void dacTone(float hz, float ms, float amp) {
  constexpr uint32_t kSr = 22050;
  const uint32_t n = static_cast<uint32_t>(ms * static_cast<float>(kSr) / 1000.f + 0.5f);
  if (n == 0) {
    return;
  }
  float phase = 0.f;
  const float step = 6.2831853f * hz / static_cast<float>(kSr);
  const uint32_t t0 = micros();
  for (uint32_t i = 0; i < n; ++i) {
    const float s = sinf(phase) * amp;
    phase += step;
    if (phase > 6.2831853f) {
      phase -= 6.2831853f;
    }
    int v = 128 + static_cast<int>(s * 100.f);
    if (v < 0) {
      v = 0;
    } else if (v > 255) {
      v = 255;
    }
    dac_output_voltage(DAC_CHANNEL_2, static_cast<uint8_t>(v));
    const uint32_t due = t0 + (i * 1000000UL) / kSr;
    while (static_cast<int32_t>(micros() - due) < 0) {
    }
    if ((i & 255) == 0) {
      yield();  // feed the watchdog during long splash tones
    }
  }
}

void dacVisBit(bool one, float amp) {
  // Same polarity as tools/test_decoder: 1→1100 Hz, 0→1300 Hz.
  dacTone(one ? 1100.f : 1300.f, 30.f, amp);
}

void dacSweep(float hz0, float hz1, float ms, float amp) {
  constexpr uint32_t kSr = 22050;
  const uint32_t n = static_cast<uint32_t>(ms * static_cast<float>(kSr) / 1000.f + 0.5f);
  if (n == 0) {
    return;
  }
  float phase = 0.f;
  const uint32_t t0 = micros();
  for (uint32_t i = 0; i < n; ++i) {
    const float t = static_cast<float>(i) / static_cast<float>(n);
    const float hz = hz0 + (hz1 - hz0) * t;
    phase += 6.2831853f * hz / static_cast<float>(kSr);
    if (phase > 6.2831853f) {
      phase -= 6.2831853f;
    }
    const float s = sinf(phase) * amp;
    int v = 128 + static_cast<int>(s * 100.f);
    if (v < 0) {
      v = 0;
    } else if (v > 255) {
      v = 255;
    }
    dac_output_voltage(DAC_CHANNEL_2, static_cast<uint8_t>(v));
    const uint32_t due = t0 + (i * 1000000UL) / kSr;
    while (static_cast<int32_t>(micros() - due) < 0) {
    }
    if ((i & 255) == 0) {
      yield();
    }
  }
}

// Approximate one Robot 36 colour line (~156 ms): sync + porch + scans.
void dacRobot36Line(float amp) {
  dacTone(1200.f, 9.f, amp);
  dacTone(1500.f, 3.f, amp);
  dacSweep(1650.f, 2150.f, 44.f, amp);
  dacTone(1500.f, 6.f, amp);
  dacSweep(1550.f, 1950.f, 44.f, amp);
  dacTone(1500.f, 6.f, amp);
  dacSweep(1550.f, 1850.f, 44.f, amp);
}

}  // namespace

void audioPlayRobot36Intro(int volumePct) {
  if (volumePct <= 0) {
    return;
  }
  if (volumePct > 100) {
    volumePct = 100;
  }
  // Soft amp drive — 8002A clips easily.
  const float amp = static_cast<float>(volumePct) * (0.40f / 100.f);

  dac_output_enable(DAC_CHANNEL_2);

  // Classic SSTV header + Robot 36 VIS (code 8).
  dacTone(1900.f, 350.f, amp);
  dacTone(1200.f, 10.f, amp);
  dacTone(1900.f, 350.f, amp);
  dacTone(1200.f, 30.f, amp);  // start bit

  constexpr uint8_t kRobot36Vis = 8;
  int ones = 0;
  for (int i = 0; i < 7; ++i) {
    const bool bit = ((kRobot36Vis >> i) & 1) != 0;
    dacVisBit(bit, amp);
    ones += bit ? 1 : 0;
  }
  dacVisBit((ones & 1) != 0, amp);  // even parity
  dacTone(1200.f, 30.f, amp);       // stop bit

  // Keep going into a few scan lines so it doesn't die right after VIS.
  constexpr int kLines = 6;
  for (int line = 0; line < kLines; ++line) {
    const float fade = 1.f - 0.12f * static_cast<float>(line);
    dacRobot36Line(amp * fade);
  }
  // Soft tail instead of a hard cut.
  dacTone(1500.f, 80.f, amp * 0.25f);
  dacTone(1500.f, 60.f, amp * 0.10f);

  dac_output_voltage(DAC_CHANNEL_2, 128);
}

void audioSetInput(AudioInput) {
  // CYD only has line-in on GPIO 35.
}

AudioInput audioGetInput() {
  return AudioInput::Line;
}

bool audioInputHasMic() {
  return false;
}

bool audioInputHasLine() {
  return true;
}

void audioSetCaptureEnabled(bool) {
  // CYD line-in ADC stays powered with the ESP32; standby only gates decode.
}

bool audioCaptureEnabled() {
  return true;
}

#endif  // !BOARD_HASYOND35
