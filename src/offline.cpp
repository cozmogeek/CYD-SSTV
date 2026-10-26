#include "offline.hpp"

#include "config.h"
#include "pipeline.hpp"
#include "sstv_decoder.hpp"
#include "sstv_demod.hpp"

#include <Arduino.h>
#include <AudioFileSourceBuffer.h>
#include <AudioFileSourceID3.h>
#include <AudioFileSourceSD.h>
#include <AudioGeneratorMP3.h>
#include <AudioOutput.h>
#include <SD.h>

#include <cmath>
#include <cstdlib>
#include <cstring>

namespace {

// Tone scan looks for sustained ~1900 Hz leader, then we rewind so the real
// decoder sees the header from the start. Real VIS leaders are ~300 ms each;
// a short 90 ms blip at file start was causing mid-image locks (~90 rows left).
constexpr float kLeaderNeedMs = 250.f;
constexpr float kLeaderGapMs = 50.f;
constexpr float kSeekBackSec = 1.5f;
constexpr int kScanBudget = 96000;
constexpr int kHuntBudget = 48000;
constexpr int kDecodeBudget = 16000;
constexpr int kMp3BufBytes = 8192;
constexpr int kWavBufBytes = 4096;

class Resampler {
 public:
  void reset(float inRate, float outRate) {
    step_ = (outRate > 1.f && inRate > 1.f) ? inRate / outRate : 1.f;
    primed_ = false;
    inCount_ = 0;
    outPos_ = 0;
    prev_ = 0.f;
  }

  template <typename Fn>
  void push(float sample, Fn&& fn) {
    if (!primed_) {
      prev_ = sample;
      primed_ = true;
      inCount_ = 1;
      outPos_ = 1.0;
      return;
    }
    inCount_ += 1;
    while (outPos_ < static_cast<double>(inCount_)) {
      double frac = outPos_ - static_cast<double>(inCount_ - 1);
      if (frac < 0) {
        frac = 0;
      }
      if (frac > 1) {
        frac = 1;
      }
      const float mixed = prev_ * static_cast<float>(1.0 - frac) + sample * static_cast<float>(frac);
      fn(mixed);
      outPos_ += step_;
    }
    prev_ = sample;
  }

 private:
  double step_ = 1;
  double outPos_ = 0;
  uint32_t inCount_ = 0;
  float prev_ = 0;
  bool primed_ = false;
};

// Mono radio into a stereo recorder usually parks the signal on one side.
// Pick that side once (don't flip per-sample ? that chops the tone for ZC
// demod) and AGC so quiet encodes still cross zero.
struct LevelFix {
  float peak = 1.0e-3f;
  double energyL = 0;
  double energyR = 0;
  uint32_t listenN = 0;
  int lockedCh = -1;  // -1 listening, 0 left, 1 right
  bool logged = false;

  float process(float left, float right, int channels) {
    float mono = left;
    if (channels > 1) {
      if (lockedCh < 0) {
        energyL += static_cast<double>(left) * static_cast<double>(left);
        energyR += static_cast<double>(right) * static_cast<double>(right);
        listenN += 1;
        // ~0.25 s at 22 kHz source; fine at 44.1 too.
        if (listenN >= 8000) {
          // Prefer left on a tie ? most one-sided radio rips put audio on L.
          lockedCh = (energyR > energyL * 1.15) ? 1 : 0;
          if (!logged) {
            Serial.printf("Stereo->ch %c (L=%.3g R=%.3g)\n", lockedCh ? 'R' : 'L', energyL, energyR);
            logged = true;
          }
        }
        // While listening, use the instant hotter sample so we don't mute.
        mono = (std::fabs(left) >= std::fabs(right)) ? left : right;
      } else {
        mono = lockedCh ? right : left;
      }
    }
    const float mag = mono >= 0.f ? mono : -mono;
    if (mag > peak) {
      peak = mag;
    } else {
      peak = peak * 0.9997f + mag * 0.0003f;
    }
    float gain = peak > 1.0e-4f ? (0.45f / peak) : 1.f;
    if (gain > 24.f) {
      gain = 24.f;
    }
    if (gain < 0.5f) {
      gain = 0.5f;
    }
    return mono * gain;
  }

  void reset() {
    peak = 1.0e-3f;
    energyL = 0;
    energyR = 0;
    listenN = 0;
    lockedCh = -1;
    logged = false;
  }
};

// Detects SSTV-like leader tone without committing to a VIS decode.
class ToneScout {
 public:
  void reset(float sampleRate) {
    demod_.reset(sampleRate);
    dtMs_ = 1000.f / (sampleRate > 1.f ? sampleRate : 22050.f);
    leaderMs_ = 0.f;
    gapMs_ = 0.f;
    found_ = false;
    haveOnset_ = false;
    onsetIndex_ = 0;
    index_ = 0;
    nTone_ = 0;
    nLeader_ = 0;
    nSync_ = 0;
    freqSum_ = 0.f;
    peakLeaderMs_ = 0.f;
  }

  // Feed one sample at the decoder rate. Returns true once leader is found.
  bool feed(float sample) {
    if (found_) {
      return true;
    }
    const float freq = demod_.process(sample);
    const uint32_t idx = index_++;
    if (freq > 500.f) {
      nTone_ += 1;
      freqSum_ += freq;
      if (freq >= 1680.f && freq <= 2120.f) {
        nLeader_ += 1;
      } else if (freq >= 1080.f && freq <= 1320.f) {
        nSync_ += 1;
      }
    }
    // ~1900 Hz leader (wide for MP3). Also treat strong 1200 Hz sync after
    // a bit of leader as confirmation we're in an SSTV header.
    const bool leader = freq >= 1680.f && freq <= 2120.f;
    const bool sync = freq >= 1080.f && freq <= 1320.f;
    if (leader || (sync && leaderMs_ >= 40.f)) {
      if (!haveOnset_) {
        haveOnset_ = true;
        onsetIndex_ = idx;
      }
      leaderMs_ += dtMs_;
      if (leaderMs_ > peakLeaderMs_) {
        peakLeaderMs_ = leaderMs_;
      }
      gapMs_ = 0.f;
      if (leaderMs_ >= kLeaderNeedMs) {
        found_ = true;
        Serial.printf("Scout FOUND leader %.0fms at t=%.2fs\n", leaderMs_,
                      static_cast<float>(onsetIndex_) * dtMs_ * 0.001f);
        return true;
      }
      return false;
    }
    if (!haveOnset_) {
      return false;
    }
    gapMs_ += dtMs_;
    if (gapMs_ > kLeaderGapMs) {
      haveOnset_ = false;
      leaderMs_ = 0.f;
      gapMs_ = 0.f;
    }
    return false;
  }

  void logSummary(const char* tag) const {
    const float avg = nTone_ > 0 ? freqSum_ / static_cast<float>(nTone_) : 0.f;
    const float secs = static_cast<float>(index_) * dtMs_ * 0.001f;
    Serial.printf(
        "Scout %s: %.1fs avgHz=%.0f leader%%=%.0f sync%%=%.0f peakLead=%.0fms found=%d\n", tag, secs, avg,
        nTone_ ? 100.f * static_cast<float>(nLeader_) / static_cast<float>(nTone_) : 0.f,
        nTone_ ? 100.f * static_cast<float>(nSync_) / static_cast<float>(nTone_) : 0.f, peakLeaderMs_,
        found_ ? 1 : 0);
  }

  bool found() const { return found_; }
  uint32_t onsetIndex() const { return onsetIndex_; }
  uint32_t index() const { return index_; }

 private:
  SstvDemod demod_;
  float dtMs_ = 1000.f / 22050.f;
  float leaderMs_ = 0.f;
  float gapMs_ = 0.f;
  bool found_ = false;
  bool haveOnset_ = false;
  uint32_t onsetIndex_ = 0;
  uint32_t index_ = 0;
  uint32_t nTone_ = 0;
  uint32_t nLeader_ = 0;
  uint32_t nSync_ = 0;
  float freqSum_ = 0.f;
  float peakLeaderMs_ = 0.f;
};

enum class OutMode : uint8_t { Scan, Skip, Decode };

class SstvPcmOut : public AudioOutput {
 public:
  SstvDecoder* decoder = nullptr;
  ToneScout* scout = nullptr;
  SstvDemod demod;
  Resampler resampler;
  LevelFix level;
  int budget = 0;
  OutMode mode = OutMode::Decode;
  uint32_t skipLeft = 0;
  int sampleHz = 22050;  // public mirror of protected AudioOutput::hertz
  bool rateLogged = false;

  SstvPcmOut() {
    hertz = static_cast<uint16_t>(sstvSampleRateHz());
    sampleHz = static_cast<int>(hertz);
    channels = 2;
  }

  bool begin() override { return true; }

  bool SetRate(int hz) override {
    if (hz < 1000) {
      hz = 22050;
    }
    hertz = static_cast<uint16_t>(hz);
    sampleHz = hz;
    resampler.reset(static_cast<float>(hz), sstvSampleRateHz());
    demod.reset(sstvSampleRateHz());
    level.reset();
    if (!rateLogged) {
      Serial.printf("MP3 pcm %d Hz, %u ch\n", hz, static_cast<unsigned>(channels));
      rateLogged = true;
    }
    return true;
  }

  bool SetChannels(int chan) override {
    channels = static_cast<uint8_t>(chan < 1 ? 1 : chan);
    return true;
  }

  bool stop() override { return true; }

  bool ConsumeSample(int16_t sample[2]) override {
    if (budget <= 0) {
      return false;
    }
    budget -= 1;
    const float left = sample[0] * (1.f / 32768.f);
    const float right = sample[1] * (1.f / 32768.f);
    const float mono = level.process(left, right, channels);

    if (mode == OutMode::Skip) {
      if (skipLeft > 0) {
        skipLeft -= 1;
      }
      // Still run through the resampler so Skip counts source PCM frames,
      // matching how Scan counted them (one ConsumeSample each).
      return true;
    }

    if (mode == OutMode::Scan) {
      if (!scout) {
        return true;
      }
      resampler.push(mono, [&](float s) { scout->feed(s); });
      return true;
    }

    if (!decoder) {
      return false;
    }
    resampler.push(mono, [&](float s) { decoder->feed(s); });
    return true;
  }
};

struct WavState {
  File file;
  int channels = 0;
  int bits = 0;
  uint32_t rate = 0;
  uint32_t dataLeft = 0;
  uint32_t dataSize = 0;
  uint32_t dataPos = 0;
  uint8_t buf[kWavBufBytes];
  uint16_t bufLen = 0;
  uint16_t bufPos = 0;
  bool open = false;
  SstvDemod demod;
  Resampler resampler;
  LevelFix level;
  ToneScout scout;

  void clearBuf() {
    bufLen = 0;
    bufPos = 0;
  }

  uint32_t bytesRemaining() const {
    return dataLeft + static_cast<uint32_t>(bufLen - bufPos);
  }

  uint32_t bytesConsumed() const {
    if (dataSize < bytesRemaining()) {
      return 0;
    }
    return dataSize - bytesRemaining();
  }
};

WavState gWav;
ToneScout gMp3Scout;

uint16_t rd16(const uint8_t* p) {
  return static_cast<uint16_t>(p[0] | (p[1] << 8));
}

uint32_t rd32(const uint8_t* p) {
  return static_cast<uint32_t>(p[0] | (p[1] << 8) | (p[2] << 16) | (p[3] << 24));
}

void resetWavDecodeDsp() {
  gWav.demod.reset(sstvSampleRateHz());
  gWav.resampler.reset(static_cast<float>(gWav.rate), sstvSampleRateHz());
  gWav.level.reset();
}

bool fillWavBuf() {
  if (gWav.bufPos < gWav.bufLen) {
    return true;
  }
  gWav.bufPos = 0;
  gWav.bufLen = 0;
  if (!gWav.open || gWav.dataLeft == 0) {
    return false;
  }
  uint32_t want = kWavBufBytes;
  if (want > gWav.dataLeft) {
    want = gWav.dataLeft;
  }
  const int got = gWav.file.read(gWav.buf, want);
  if (got <= 0) {
    gWav.dataLeft = 0;
    return false;
  }
  gWav.bufLen = static_cast<uint16_t>(got);
  gWav.dataLeft -= static_cast<uint32_t>(got);
  return gWav.bufLen > 0;
}

bool readWavByte(uint8_t& b) {
  if (gWav.bufPos >= gWav.bufLen && !fillWavBuf()) {
    return false;
  }
  b = gWav.buf[gWav.bufPos++];
  return true;
}

bool seekWavData(uint32_t byteOffset) {
  if (byteOffset > gWav.dataSize) {
    byteOffset = gWav.dataSize;
  }
  if (!gWav.file.seek(gWav.dataPos + byteOffset)) {
    return false;
  }
  gWav.dataLeft = gWav.dataSize - byteOffset;
  gWav.clearBuf();
  resetWavDecodeDsp();
  return true;
}

bool openWav(const char* path) {
  gWav.file = SD.open(path);
  if (!gWav.file) {
    return false;
  }
  uint8_t hdr[12];
  if (gWav.file.read(hdr, 12) != 12 || std::memcmp(hdr, "RIFF", 4) != 0 || std::memcmp(hdr + 8, "WAVE", 4) != 0) {
    gWav.file.close();
    return false;
  }
  bool haveFmt = false;
  bool haveData = false;
  while (gWav.file.available()) {
    uint8_t chunk[8];
    if (gWav.file.read(chunk, 8) != 8) {
      break;
    }
    uint32_t size = rd32(chunk + 4);
    if (std::memcmp(chunk, "fmt ", 4) == 0) {
      if (size < 16) {
        break;
      }
      uint8_t fmt[40];
      const uint32_t take = size > sizeof(fmt) ? sizeof(fmt) : size;
      if (gWav.file.read(fmt, take) != take) {
        break;
      }
      if (size > take) {
        gWav.file.seek(gWav.file.position() + (size - take));
      }
      gWav.channels = rd16(fmt + 2);
      gWav.rate = rd32(fmt + 4);
      gWav.bits = rd16(fmt + 14);
      haveFmt = rd16(fmt) == 1;
      if (size & 1) {
        gWav.file.seek(gWav.file.position() + 1);
      }
    } else if (std::memcmp(chunk, "data", 4) == 0) {
      gWav.dataLeft = size;
      gWav.dataSize = size;
      gWav.dataPos = gWav.file.position();
      haveData = true;
      break;
    } else {
      uint32_t skip = size + (size & 1u);
      gWav.file.seek(gWav.file.position() + skip);
    }
  }
  if (!haveFmt || !haveData || gWav.channels < 1 || gWav.channels > 2 || (gWav.bits != 8 && gWav.bits != 16) ||
      gWav.rate < 2000 || gWav.rate > 96000) {
    gWav.file.close();
    return false;
  }
  gWav.clearBuf();
  resetWavDecodeDsp();
  gWav.scout.reset(sstvSampleRateHz());
  gWav.resampler.reset(static_cast<float>(gWav.rate), sstvSampleRateHz());
  gWav.level.reset();
  gWav.open = true;
  Serial.printf("WAV %lu Hz, %d ch, %d-bit\n", static_cast<unsigned long>(gWav.rate), gWav.channels, gWav.bits);
  return true;
}

bool readWavMono(float& sample) {
  if (!gWav.open) {
    return false;
  }
  float left = 0.f;
  float right = 0.f;
  for (int c = 0; c < gWav.channels; ++c) {
    int16_t s = 0;
    if (gWav.bits == 8) {
      uint8_t b = 0;
      if (!readWavByte(b)) {
        return false;
      }
      s = static_cast<int16_t>((static_cast<int>(b) - 128) << 8);
    } else {
      uint8_t lo = 0;
      uint8_t hi = 0;
      if (!readWavByte(lo) || !readWavByte(hi)) {
        return false;
      }
      s = static_cast<int16_t>(lo | (hi << 8));
    }
    const float n = s * (1.f / 32768.f);
    if (c == 0) {
      left = n;
    } else {
      right = n;
    }
  }
  if (gWav.channels < 2) {
    right = left;
  }
  sample = gWav.level.process(left, right, gWav.channels);
  return true;
}

bool wavHasMore() {
  if (!gWav.open) {
    return false;
  }
  const int frameBytes = gWav.channels * (gWav.bits / 8);
  return gWav.bytesRemaining() >= static_cast<uint32_t>(frameBytes);
}

bool finishWavToneScan() {
  const uint32_t frameBytes = static_cast<uint32_t>(gWav.channels * (gWav.bits / 8));
  if (frameBytes == 0 || gWav.rate == 0) {
    return false;
  }
  // onsetIndex is at decoder sample rate; map back to source frames, then bytes.
  const float ratio = static_cast<float>(gWav.rate) / sstvSampleRateHz();
  const uint32_t onsetSrc =
      static_cast<uint32_t>(static_cast<float>(gWav.scout.onsetIndex()) * ratio + 0.5f);
  const uint32_t marginSrc = static_cast<uint32_t>(static_cast<float>(gWav.rate) * kSeekBackSec + 0.5f);
  const uint32_t seekFrames = onsetSrc > marginSrc ? onsetSrc - marginSrc : 0;
  const uint32_t seekBytes = seekFrames * frameBytes;
  if (!seekWavData(seekBytes)) {
    return false;
  }
  pipelineDecoder().reset();
  PipeEvent stale;
  while (pipelinePoll(stale)) {
  }
  Serial.printf("Tone scan onset@%lu src frames, rewind to byte %lu\n", static_cast<unsigned long>(onsetSrc),
                static_cast<unsigned long>(seekBytes));
  return true;
}

}  // namespace

bool OfflineJob::beginMp3(const char* path) {
  stopMp3();
  auto* file = new AudioFileSourceSD(path);
  if (!file->isOpen()) {
    delete file;
    return false;
  }
  auto* id3 = new AudioFileSourceID3(file);
  auto* buf = new AudioFileSourceBuffer(id3, kMp3BufBytes);
  auto* out = new SstvPcmOut();
  const size_t preBytes = AudioGeneratorMP3::preAllocSize();
  void* pre = preBytes ? std::malloc(preBytes) : nullptr;
  auto* mp3 = pre ? new AudioGeneratorMP3(pre, preBytes) : new AudioGeneratorMP3();
  out->decoder = &pipelineDecoder();
  out->scout = &gMp3Scout;
  out->demod.reset(sstvSampleRateHz());
  out->resampler.reset(44100.f, sstvSampleRateHz());
  out->level.reset();
  out->rateLogged = false;
  mp3src_ = file;
  mp3id3_ = id3;
  mp3buf_ = buf;
  mp3out_ = out;
  mp3_ = mp3;
  mp3pre_ = pre;
  if (!mp3->begin(buf, out)) {
    stopMp3();
    return false;
  }
  return true;
}

void OfflineJob::stopMp3() {
  if (mp3_) {
    static_cast<AudioGeneratorMP3*>(mp3_)->stop();
    delete static_cast<AudioGeneratorMP3*>(mp3_);
    mp3_ = nullptr;
  }
  if (mp3buf_) {
    delete static_cast<AudioFileSourceBuffer*>(mp3buf_);
    mp3buf_ = nullptr;
  }
  if (mp3id3_) {
    delete static_cast<AudioFileSourceID3*>(mp3id3_);
    mp3id3_ = nullptr;
  }
  if (mp3src_) {
    delete static_cast<AudioFileSourceSD*>(mp3src_);
    mp3src_ = nullptr;
  }
  if (mp3out_) {
    delete static_cast<SstvPcmOut*>(mp3out_);
    mp3out_ = nullptr;
  }
  if (mp3pre_) {
    std::free(mp3pre_);
    mp3pre_ = nullptr;
  }
}

bool OfflineJob::start(const char* path) {
  if (!path) {
    return false;
  }
  requestStop();
  if (running_) {
    cleanup(false);
  }
  error_[0] = 0;
  cancel_ = false;
  stage_ = OfflineJob::Stage::Scan;
  mp3SkipLeft_ = 0;
  pipelineSetLive(false);
  vTaskDelay(pdMS_TO_TICKS(50));
  pipelineDecoder().reset();
  PipeEvent stale;
  while (pipelinePoll(stale)) {
  }

  std::snprintf(path_, sizeof(path_), "%s", path);
  const char* base = std::strrchr(path, '/');
  std::snprintf(name_, sizeof(name_), "%s", base ? base + 1 : path);
  const char* dot = std::strrchr(name_, '.');
  isMp3_ = dot && strcasecmp(dot, ".mp3") == 0;

  if (isMp3_) {
    gMp3Scout.reset(sstvSampleRateHz());
    if (!beginMp3(path_)) {
      std::snprintf(error_, sizeof(error_), "Cannot play MP3");
      cleanup(true);
      return false;
    }
    auto* out = static_cast<SstvPcmOut*>(mp3out_);
    out->mode = OutMode::Scan;
    out->scout = &gMp3Scout;
  } else if (!openWav(path_)) {
    std::snprintf(error_, sizeof(error_), "Cannot play WAV");
    cleanup(true);
    return false;
  } else {
    gWav.scout.reset(sstvSampleRateHz());
    gWav.resampler.reset(static_cast<float>(gWav.rate), sstvSampleRateHz());
    gWav.level.reset();
  }
  running_ = true;
  Serial.printf("Offline %s (tone scan)\n", path_);
  return true;
}

bool OfflineJob::feedSlice() {
  SstvDecoder& decoder = pipelineDecoder();

  if (isMp3_) {
    auto* mp3 = static_cast<AudioGeneratorMP3*>(mp3_);
    auto* out = static_cast<SstvPcmOut*>(mp3out_);
    if (!mp3 || !out) {
      return false;
    }

    if (stage_ == OfflineJob::Stage::Scan) {
      out->mode = OutMode::Scan;
      out->budget = kScanBudget;
      if (!mp3->isRunning() || !mp3->loop()) {
        // No leader found ? decode from the start anyway.
        gMp3Scout.logSummary("MP3-end");
        Serial.println("Tone scan: no leader, decode from start");
        stopMp3();
        gMp3Scout.reset(sstvSampleRateHz());
        if (!beginMp3(path_)) {
          return false;
        }
        out = static_cast<SstvPcmOut*>(mp3out_);
        out->mode = OutMode::Decode;
        out->decoder = &decoder;
        stage_ = OfflineJob::Stage::Decode;
        pipelineDecoder().reset();
        return true;
      }
      if (gMp3Scout.found()) {
        gMp3Scout.logSummary("MP3-hit");
        const uint32_t onset = gMp3Scout.onsetIndex();
        // Scout index is at decoder rate; ConsumeSample skip is at source rate.
        // Approximate: treat onset in decoder samples ? source samples after
        // resampler when rates differ ? use ratio from last SetRate.
        const float inHz = out->sampleHz > 0 ? static_cast<float>(out->sampleHz) : 44100.f;
        const float ratio = inHz / sstvSampleRateHz();
        const uint32_t onsetSrc = static_cast<uint32_t>(static_cast<float>(onset) * ratio + 0.5f);
        const uint32_t marginSrc = static_cast<uint32_t>(inHz * kSeekBackSec + 0.5f);
        mp3SkipLeft_ = onsetSrc > marginSrc ? onsetSrc - marginSrc : 0;
        Serial.printf("Tone scan MP3 onset@%lu, skip %lu src samples\n", static_cast<unsigned long>(onsetSrc),
                      static_cast<unsigned long>(mp3SkipLeft_));
        stopMp3();
        if (!beginMp3(path_)) {
          return false;
        }
        out = static_cast<SstvPcmOut*>(mp3out_);
        out->mode = OutMode::Skip;
        out->skipLeft = mp3SkipLeft_;
        out->decoder = &decoder;
        pipelineDecoder().reset();
        PipeEvent stale;
        while (pipelinePoll(stale)) {
        }
        stage_ = OfflineJob::Stage::Skip;
        return true;
      }
      return true;
    }

    if (stage_ == OfflineJob::Stage::Skip) {
      out->mode = OutMode::Skip;
      out->budget = kScanBudget;
      if (!mp3->isRunning() || !mp3->loop()) {
        return false;
      }
      if (out->skipLeft == 0) {
        out->mode = OutMode::Decode;
        out->demod.reset(sstvSampleRateHz());
        out->level.reset();
        // Keep resampler continuous from skip; reset to avoid edge glitch.
        out->resampler.reset(static_cast<float>(out->sampleHz > 0 ? out->sampleHz : 44100), sstvSampleRateHz());
        stage_ = OfflineJob::Stage::Decode;
        Serial.println("MP3 skip done, decoding");
      }
      return true;
    }

    out->mode = OutMode::Decode;
    out->budget = decoder.inImage() ? kDecodeBudget : kHuntBudget;
    if (!mp3->isRunning()) {
      return false;
    }
    if (!mp3->loop()) {
      return false;
    }
    return mp3->isRunning();
  }

  // WAV
  if (stage_ == OfflineJob::Stage::Scan) {
    int budget = kScanBudget;
    float sample = 0.f;
    while (budget-- > 0 && readWavMono(sample) && !gWav.scout.found()) {
      gWav.resampler.push(sample, [&](float s) { gWav.scout.feed(s); });
    }
    if (gWav.scout.found()) {
      gWav.scout.logSummary("WAV-hit");
      if (!finishWavToneScan()) {
        std::snprintf(error_, sizeof(error_), "Seek failed");
        return false;
      }
      stage_ = OfflineJob::Stage::Decode;
      return true;
    }
    if (!wavHasMore()) {
      // No leader ? rewind and try a full decode from the start.
      gWav.scout.logSummary("WAV-end");
      Serial.println("Tone scan: no leader, decode from start");
      if (!seekWavData(0)) {
        return false;
      }
      pipelineDecoder().reset();
      stage_ = OfflineJob::Stage::Decode;
      return true;
    }
    return true;
  }

  int budget = decoder.inImage() ? kDecodeBudget : kHuntBudget;
  float sample = 0.f;
  while (budget-- > 0 && readWavMono(sample)) {
    gWav.resampler.push(sample, [&](float s) { decoder.feed(s); });
  }
  return wavHasMore();
}

bool OfflineJob::loop() {
  if (!running_) {
    return false;
  }
  const bool more = feedSlice();
  if (cancel_ || !more) {
    SstvDecoder& decoder = pipelineDecoder();
    if (!decoder.inImage() && !cancel_) {
      Serial.printf("Offline done with no image lock (%s)\n", name_);
    }
    if (decoder.inImage()) {
      decoder.requestStop();
      decoder.feed(0);
    }
    cleanup(true);
    return false;
  }
  return true;
}

void OfflineJob::requestStop() {
  cancel_ = true;
}

float OfflineJob::progress() const {
  if (!running_) {
    return 0.f;
  }
  if (isMp3_ && mp3src_) {
    auto* src = static_cast<AudioFileSource*>(mp3src_);
    const uint32_t size = src->getSize();
    if (size == 0) {
      return 0.f;
    }
    return static_cast<float>(src->getPos()) / static_cast<float>(size);
  }
  if (gWav.dataSize == 0) {
    return 0.f;
  }
  return static_cast<float>(gWav.bytesConsumed()) / static_cast<float>(gWav.dataSize);
}

void OfflineJob::cleanup(bool reopenLive) {
  stopMp3();
  if (gWav.open) {
    gWav.file.close();
    gWav.open = false;
  }
  gWav.dataLeft = 0;
  gWav.dataPos = 0;
  gWav.clearBuf();
  running_ = false;
  cancel_ = false;
  isMp3_ = false;
  stage_ = OfflineJob::Stage::Scan;
  mp3SkipLeft_ = 0;
  pipelineDecoder().reset();
  pipelineSetLive(false);
  (void)reopenLive;
}
