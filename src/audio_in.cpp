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
float gRms = 0.f;
bool gClip = false;
uint32_t gClipUntil = 0;
bool gLeftJustified = false;

// Speaker monitor via DAC2 (GPIO 26 → 8002A). Amp gain is hot — keep headroom.
volatile bool gMonitorEnabled = false;
volatile int gMonitorVol = 50;  // 0–100
bool gMonitorArmed = false;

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

void publishLevels(float peak, float rms, bool clip) {
  portENTER_CRITICAL(&gMux);
  gPeak = peak;
  gRms = rms;
  gClip = clip;
  portEXIT_CRITICAL(&gMux);
}

}  // namespace

void audioBegin() {
  std::memset(gScopeMin, 0, sizeof(gScopeMin));
  std::memset(gScopeMax, 0, sizeof(gScopeMax));

  adc1_config_width(ADC_WIDTH_BIT_12);
  adc1_config_channel_atten(ADC1_CHANNEL_7, ADC_ATTEN_DB_12);

  i2s_config_t cfg = {};
  cfg.mode = static_cast<i2s_mode_t>(I2S_MODE_MASTER | I2S_MODE_RX | I2S_MODE_ADC_BUILT_IN);
  cfg.sample_rate = kAudioSampleRate;
  cfg.bits_per_sample = I2S_BITS_PER_SAMPLE_16BIT;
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

    for (int i = 0; i < count; ++i) {
      const int adc = sampleToAdc(buf[i]);
      gDc += 0.002f * (static_cast<float>(adc) - gDc);
      const float centered = static_cast<float>(adc) - gDc;
      const float norm = centered / 1600.f;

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

      const bool hard = adc < 25 || adc > 4070;
      if (hard) {
        gClipUntil = millis() + 600;
      }
      const bool clipNow = hard || static_cast<int32_t>(millis() - gClipUntil) < 0;

      const int16_t scope = static_cast<int16_t>(centered > 2047.f ? 2047.f : centered < -2048.f ? -2048.f : centered);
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

      if (live) {
        decoder.feed(norm);
      }

      // Rough speaker monitor for antenna aiming (idle screen). Soft scale —
      // the 8002A gain is aggressive and will clip hard if driven full-scale.
      const bool mon = gMonitorEnabled;
      const int vol = gMonitorVol;
      if (mon && vol > 0) {
        float s = norm * (static_cast<float>(vol) * (0.45f / 100.f));
        if (s > 1.f) {
          s = 1.f;
        } else if (s < -1.f) {
          s = -1.f;
        }
        const int v = 128 + static_cast<int>(s * 120.f);
        dac_output_voltage(DAC_CHANNEL_2, static_cast<uint8_t>(v < 0 ? 0 : v > 255 ? 255 : v));
        gMonitorArmed = true;
      } else if (gMonitorArmed) {
        dac_output_voltage(DAC_CHANNEL_2, 128);
        gMonitorArmed = false;
      }

      if ((i & 63) == 0) {
        publishLevels(gPeak, gRms, clipNow);
      }
    }
    publishLevels(gPeak, gRms, static_cast<int32_t>(millis() - gClipUntil) < 0);
  }
}

AudioLevels audioLevels() {
  AudioLevels out;
  portENTER_CRITICAL(&gMux);
  out.peak = gPeak;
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
