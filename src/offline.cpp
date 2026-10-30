#include "offline.hpp"

#include "audio_in.hpp"
#include "config.h"
#include "pipeline.hpp"
#include "sstv_decoder.hpp"
#include "sstv_demod.hpp"

#include "m4a_source.hpp"

#include <Arduino.h>
#include <AudioFileSourceBuffer.h>
#include <AudioFileSourceFS.h>
#include <AudioFileSourceID3.h>
#include <AudioGenerator.h>
#include <AudioGeneratorAAC.h>
#include <AudioGeneratorMP3.h>
#include <AudioOutput.h>
#include "sstv_fs.hpp"

#include <cmath>
#include <cstdlib>
#include <cstring>

namespace {

// Tone scan looks for sustained ~1900 Hz leader, then we rewind so the real
// decoder sees the header from the start. Real VIS leaders are ~300 ms each.
// ZC demod false-triggers on cupola's ~900 Hz noise (octave ? ~1800 Hz), so
// the scout uses a short Goertzel ratio instead.
constexpr float kLeaderNeedMs = 250.f;
constexpr float kLeaderGapMs = 50.f;
constexpr float kSeekBackSec = 1.5f;
constexpr float kGoertzelLeaderRatio = 0.45f;
constexpr int kGoertzelWinMs = 20;
constexpr int kGoertzelHopMs = 10;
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

// Detects SSTV-like 1900 Hz leader via short-window Goertzel (not ZC -- ZC
// octave-locks cupola's ~900 Hz noise into the leader band).
class ToneScout {
 public:
  void reset(float sampleRate) {
    fs_ = sampleRate > 1000.f ? sampleRate : 22050.f;
    winN_ = static_cast<int>(fs_ * (kGoertzelWinMs / 1000.f) + 0.5f);
    hopN_ = static_cast<int>(fs_ * (kGoertzelHopMs / 1000.f) + 0.5f);
    if (winN_ < 32) {
      winN_ = 32;
    }
    if (winN_ > kWinMax) {
      winN_ = kWinMax;
    }
    if (hopN_ < 1) {
      hopN_ = 1;
    }
    hopMs_ = 1000.f * static_cast<float>(hopN_) / fs_;
    head_ = 0;
    fill_ = 0;
    sinceHop_ = 0;
    leaderMs_ = 0.f;
    gapMs_ = 0.f;
    found_ = false;
    haveOnset_ = false;
    onsetIndex_ = 0;
    index_ = 0;
    nHop_ = 0;
    nLeaderHop_ = 0;
    peakLeaderMs_ = 0.f;
    sumRatio_ = 0.f;
    const float scale = winN_ > 1 ? (2.f * 3.14159265f / static_cast<float>(winN_ - 1)) : 0.f;
    for (int i = 0; i < winN_; ++i) {
      hann_[i] = 0.5f * (1.f - std::cos(scale * static_cast<float>(i)));
    }
    coeff1900_ = 2.f * std::cos(2.f * 3.14159265f * 1900.f / fs_);
    coeff1200_ = 2.f * std::cos(2.f * 3.14159265f * 1200.f / fs_);
    coeff900_ = 2.f * std::cos(2.f * 3.14159265f * 900.f / fs_);
  }

  bool feed(float sample) {
    if (found_) {
      return true;
    }
    const uint32_t idx = index_++;
    win_[head_] = sample;
    head_ = (head_ + 1) % winN_;
    if (fill_ < winN_) {
      fill_ += 1;
    }
    sinceHop_ += 1;
    if (fill_ < winN_ || sinceHop_ < hopN_) {
      return false;
    }
    sinceHop_ = 0;

    const float e1900 = goertzel(coeff1900_);
    const float e1200 = goertzel(coeff1200_);
    const float e900 = goertzel(coeff900_);
    const float denom = e1900 + e1200 + e900 + 1.0e-12f;
    const float ratio = e1900 / denom;
    nHop_ += 1;
    sumRatio_ += ratio;
    const bool leader = ratio >= kGoertzelLeaderRatio;
    if (leader) {
      nLeaderHop_ += 1;
      if (!haveOnset_) {
        haveOnset_ = true;
        const uint32_t back = static_cast<uint32_t>(winN_);
        onsetIndex_ = idx >= back ? idx - back : 0;
      }
      leaderMs_ += hopMs_;
      if (leaderMs_ > peakLeaderMs_) {
        peakLeaderMs_ = leaderMs_;
      }
      gapMs_ = 0.f;
      if (leaderMs_ >= kLeaderNeedMs) {
        found_ = true;
        Serial.printf("Scout FOUND leader %.0fms at t=%.2fs (g-ratio)\n", leaderMs_,
                      static_cast<float>(onsetIndex_) / fs_);
        return true;
      }
      return false;
    }
    if (!haveOnset_) {
      return false;
    }
    gapMs_ += hopMs_;
    if (gapMs_ > kLeaderGapMs) {
      haveOnset_ = false;
      leaderMs_ = 0.f;
      gapMs_ = 0.f;
      onsetIndex_ = 0;
    }
    return false;
  }

  void logSummary(const char* tag) const {
    const float secs = fs_ > 0.f ? static_cast<float>(index_) / fs_ : 0.f;
    const float avgR = nHop_ > 0 ? sumRatio_ / static_cast<float>(nHop_) : 0.f;
    Serial.printf(
        "Scout %s: %.1fs gRatio=%.2f leaderHop%%=%.0f peakLead=%.0fms found=%d\n", tag, secs, avgR,
        nHop_ ? 100.f * static_cast<float>(nLeaderHop_) / static_cast<float>(nHop_) : 0.f, peakLeaderMs_,
        found_ ? 1 : 0);
  }

  bool found() const { return found_; }
  uint32_t onsetIndex() const { return onsetIndex_; }
  uint32_t index() const { return index_; }

 private:
  static constexpr int kWinMax = 512;

  float goertzel(float coeff) const {
    float s0 = 0.f;
    float s1 = 0.f;
    float s2 = 0.f;
    // Oldest sample is at head_ once the ring is full.
    int i = head_;
    for (int n = 0; n < winN_; ++n) {
      s0 = win_[i] * hann_[n] + coeff * s1 - s2;
      s2 = s1;
      s1 = s0;
      i += 1;
      if (i >= winN_) {
        i = 0;
      }
    }
    return s1 * s1 + s2 * s2 - coeff * s1 * s2;
  }

  float fs_ = 22050.f;
  float hopMs_ = 10.f;
  int winN_ = 441;
  int hopN_ = 220;
  int head_ = 0;
  int fill_ = 0;
  int sinceHop_ = 0;
  float win_[kWinMax] = {0};
  float hann_[kWinMax] = {0};
  float coeff1900_ = 0.f;
  float coeff1200_ = 0.f;
  float coeff900_ = 0.f;
  float leaderMs_ = 0.f;
  float gapMs_ = 0.f;
  bool found_ = false;
  bool haveOnset_ = false;
  uint32_t onsetIndex_ = 0;
  uint32_t index_ = 0;
  uint32_t nHop_ = 0;
  uint32_t nLeaderHop_ = 0;
  float sumRatio_ = 0.f;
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
  // After a tone-scan seek-back, ignore this many decoder-rate samples so
  // pre-header noise cannot false-trigger mode detect before the real VIS.
  uint32_t syncGateLeft = 0;
  // HE-AAC with SBR disabled: Helix still reports the SBR output rate (e.g. 48 kHz)
  // while PCM is the AAC-LC core at half rate ? otherwise SSTV looks like rainbow static.
  bool halveRate = false;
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
    if (halveRate && hz >= 32000) {
      Serial.printf("Offline HE-AAC: Helix %d Hz ? core %d Hz (no SBR)\n", hz, hz / 2);
      hz /= 2;
    }
    hertz = static_cast<uint16_t>(hz);
    sampleHz = hz;
    resampler.reset(static_cast<float>(hz), sstvSampleRateHz());
    demod.reset(sstvSampleRateHz());
    level.reset();
    if (!rateLogged) {
      Serial.printf("Offline pcm %d Hz, %u ch\n", hz, static_cast<unsigned>(channels));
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
    resampler.push(mono, [&](float s) {
      if (syncGateLeft > 0) {
        syncGateLeft -= 1;
        return;
      }
      decoder->feed(s);
    });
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
  uint32_t syncGateLeft = 0;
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

char gWavErr[48] = {0};

bool wavFail(const char* why) {
  std::snprintf(gWavErr, sizeof(gWavErr), "%s", why ? why : "WAV error");
  Serial.printf("WAV fail: %s\n", gWavErr);
  return false;
}

bool openWav(const char* path) {
  gWavErr[0] = 0;
  gWav.open = false;
  Serial.printf("WAV open: %s\n", path ? path : "(null)");
  if (!path) {
    return wavFail("null path");
  }
  gWav.file = sstvFs().open(path);
  if (!gWav.file) {
    return wavFail("SD open failed");
  }
  Serial.printf("WAV size=%lu\n", static_cast<unsigned long>(gWav.file.size()));
  uint8_t hdr[12];
  if (gWav.file.read(hdr, 12) != 12) {
    gWav.file.close();
    return wavFail("short header");
  }
  if (std::memcmp(hdr, "RIFF", 4) != 0 || std::memcmp(hdr + 8, "WAVE", 4) != 0) {
    Serial.printf("WAV magic %02x%02x%02x%02x .. %02x%02x%02x%02x\n", hdr[0], hdr[1], hdr[2], hdr[3], hdr[8],
                  hdr[9], hdr[10], hdr[11]);
    gWav.file.close();
    return wavFail("not RIFF/WAVE");
  }
  bool haveFmt = false;
  bool haveData = false;
  uint16_t audioFormat = 0;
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
      audioFormat = rd16(fmt);
      gWav.channels = rd16(fmt + 2);
      gWav.rate = rd32(fmt + 4);
      gWav.bits = rd16(fmt + 14);
      haveFmt = true;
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
  Serial.printf("WAV fmt=%u rate=%lu ch=%d bits=%d data=%d\n", static_cast<unsigned>(audioFormat),
                static_cast<unsigned long>(gWav.rate), gWav.channels, gWav.bits, haveData ? 1 : 0);
  if (!haveFmt) {
    gWav.file.close();
    return wavFail("no fmt chunk");
  }
  if (!haveData) {
    gWav.file.close();
    return wavFail("no data chunk");
  }
  if (audioFormat != 1) {
    gWav.file.close();
    // 3 = IEEE float, which we don't decode.
    return wavFail(audioFormat == 3 ? "float WAV unsupported" : "need PCM WAV");
  }
  if (gWav.channels < 1 || gWav.channels > 2) {
    gWav.file.close();
    return wavFail("need mono/stereo");
  }
  if (gWav.bits != 8 && gWav.bits != 16) {
    gWav.file.close();
    return wavFail("need 8/16-bit");
  }
  if (gWav.rate < 2000 || gWav.rate > 96000) {
    gWav.file.close();
    return wavFail("bad sample rate");
  }
  gWav.clearBuf();
  resetWavDecodeDsp();
  gWav.scout.reset(sstvSampleRateHz());
  gWav.resampler.reset(static_cast<float>(gWav.rate), sstvSampleRateHz());
  gWav.level.reset();
  gWav.open = true;
  Serial.printf("WAV ok: %lu Hz, %d ch, %d-bit\n", static_cast<unsigned long>(gWav.rate), gWav.channels,
                gWav.bits);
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
  // Same pre-header sync gate as the compressed path (decoder-rate samples).
  const float gateSec = kSeekBackSec > 0.25f ? (kSeekBackSec - 0.2f) : 0.f;
  gWav.syncGateLeft = static_cast<uint32_t>(sstvSampleRateHz() * gateSec + 0.5f);
  return true;
}

}  // namespace

bool OfflineJob::beginCompressed(const char* path) {
  stopCompressed();
  Serial.printf("Offline begin codec=%u path=%s\n", static_cast<unsigned>(codec_), path ? path : "(null)");
  auto* out = new SstvPcmOut();
  out->decoder = &pipelineDecoder();
  out->scout = &gMp3Scout;
  out->demod.reset(sstvSampleRateHz());
  out->resampler.reset(44100.f, sstvSampleRateHz());
  out->level.reset();
  out->rateLogged = false;
  out_ = out;

  if (codec_ == Codec::Mp3) {
    // AudioFileSourceSD is SPI-only; Hosyond uses SD_MMC via sstvFs().
    auto* file = new AudioFileSourceFS(sstvFs(), path);
    if (!file->isOpen()) {
      delete file;
      stopCompressed();
      std::snprintf(error_, sizeof(error_), "MP3 SD open failed");
      Serial.printf("Offline fail: %s\n", error_);
      return false;
    }
    auto* id3 = new AudioFileSourceID3(file);
    auto* buf = new AudioFileSourceBuffer(id3, kMp3BufBytes);
    const size_t preBytes = AudioGeneratorMP3::preAllocSize();
    void* pre = preBytes ? std::malloc(preBytes) : nullptr;
    auto* mp3 = pre ? new AudioGeneratorMP3(pre, preBytes) : new AudioGeneratorMP3();
    src_ = file;
    id3_ = id3;
    buf_ = buf;
    gen_ = mp3;
    pre_ = pre;
    if (!mp3->begin(buf, out)) {
      stopCompressed();
      std::snprintf(error_, sizeof(error_), "MP3 decoder begin fail");
      Serial.printf("Offline fail: %s\n", error_);
      return false;
    }
    return true;
  }

  // AAC: raw ADTS (.aac) or demuxed M4A (.m4a / .mp4).
  const char* dot = std::strrchr(path, '.');
  const bool isM4a =
      dot && (strcasecmp(dot, ".m4a") == 0 || strcasecmp(dot, ".mp4") == 0);
  AudioFileSource* file = nullptr;
  if (isM4a) {
    auto* m4a = new AudioFileSourceM4A(path);
    if (!m4a->isOpen()) {
      const char* why = m4a->lastError();
      if (why && why[0]) {
        std::snprintf(error_, sizeof(error_), "%s", why);
      } else {
        std::snprintf(error_, sizeof(error_), "M4A open failed");
      }
      Serial.printf("Offline fail: %s\n", error_);
      delete m4a;
      stopCompressed();
      return false;
    }
    file = m4a;
    src_ = m4a;
    if (m4a->sbrWithoutDecoder()) {
      out->halveRate = true;
      Serial.println("M4A: HE-AAC/SBR present, using half-rate core PCM");
    }
  } else {
    auto* sd = new AudioFileSourceFS(sstvFs(), path);
    if (!sd->isOpen()) {
      delete sd;
      stopCompressed();
      std::snprintf(error_, sizeof(error_), "AAC SD open failed");
      Serial.printf("Offline fail: %s\n", error_);
      return false;
    }
    auto* buf = new AudioFileSourceBuffer(sd, kMp3BufBytes);
    src_ = sd;
    buf_ = buf;
    file = buf;
  }

  // SBR disabled in Helix (tools/patch_aac_no_sbr.py) ? decode AAC-LC core only.
  Serial.printf("AAC init heap=%u\n", static_cast<unsigned>(ESP.getFreeHeap()));
  auto* aac = new AudioGeneratorAAC();
  gen_ = aac;
  if (!aac->begin(file, out)) {
    stopCompressed();
    std::snprintf(error_, sizeof(error_), "AAC decoder begin fail");
    Serial.printf("Offline fail: %s\n", error_);
    return false;
  }
  Serial.printf("AAC begin ok heap=%u\n", static_cast<unsigned>(ESP.getFreeHeap()));
  return true;
}

void OfflineJob::stopCompressed() {
  if (gen_) {
    if (codec_ == Codec::Mp3) {
      static_cast<AudioGeneratorMP3*>(gen_)->stop();
      delete static_cast<AudioGeneratorMP3*>(gen_);
    } else if (codec_ == Codec::Aac) {
      static_cast<AudioGeneratorAAC*>(gen_)->stop();
      delete static_cast<AudioGeneratorAAC*>(gen_);
    }
    gen_ = nullptr;
  }
  if (buf_) {
    delete static_cast<AudioFileSourceBuffer*>(buf_);
    buf_ = nullptr;
  }
  if (id3_) {
    delete static_cast<AudioFileSourceID3*>(id3_);
    id3_ = nullptr;
  }
  if (src_) {
    // MP3/AAC/M4A sources all derive from AudioFileSource (FS or demux).
    delete static_cast<AudioFileSource*>(src_);
    src_ = nullptr;
  }
  if (out_) {
    delete static_cast<SstvPcmOut*>(out_);
    out_ = nullptr;
  }
  if (pre_) {
    std::free(pre_);
    pre_ = nullptr;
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
  skipLeft_ = 0;
  pipelineSetLive(false);
  vTaskDelay(pdMS_TO_TICKS(50));
  // Offline PCM is resampled to the board nominal rate — never leave the
  // decoder on a live-measured ADC Fs (that shears chroma into purple/green).
  pipelineDecoder().setSampleRate(sstvSampleRateHz());
  audioInvalidateRateCal();
  pipelineDecoder().reset();
  PipeEvent stale;
  while (pipelinePoll(stale)) {
  }

  std::snprintf(path_, sizeof(path_), "%s", path);
  const char* base = std::strrchr(path, '/');
  std::snprintf(name_, sizeof(name_), "%s", base ? base + 1 : path);
  const char* dot = std::strrchr(name_, '.');
  codec_ = Codec::None;
  if (dot) {
    if (strcasecmp(dot, ".mp3") == 0) {
      codec_ = Codec::Mp3;
    } else if (strcasecmp(dot, ".m4a") == 0 || strcasecmp(dot, ".aac") == 0 ||
               strcasecmp(dot, ".mp4") == 0) {
      codec_ = Codec::Aac;
    }
  }
  Serial.printf("Offline start: %s codec=%u\n", path_, static_cast<unsigned>(codec_));

  if (codec_ != Codec::None) {
    gMp3Scout.reset(sstvSampleRateHz());
    if (!beginCompressed(path_)) {
      // beginCompressed already filled error_ with a specific reason.
      if (error_[0] == 0) {
        std::snprintf(error_, sizeof(error_), codec_ == Codec::Mp3 ? "Cannot play MP3" : "Cannot play AAC");
      }
      cleanup(true);
      return false;
    }
    auto* out = static_cast<SstvPcmOut*>(out_);
    // AAC/M4A demux+decode is already slow on CYD; one pass from the start.
    // MP3 keeps the tone scout (needed for faded ISS rips like cupola).
    if (codec_ == Codec::Aac) {
      out->mode = OutMode::Decode;
      out->decoder = &pipelineDecoder();
      out->scout = nullptr;
      out->syncGateLeft = 0;
      stage_ = Stage::Decode;
      Serial.printf("Offline %s (AAC decode, no tone scan)\n", path_);
    } else {
      out->mode = OutMode::Scan;
      out->scout = &gMp3Scout;
      Serial.printf("Offline %s (tone scan)\n", path_);
    }
  } else if (!openWav(path_)) {
    if (gWavErr[0]) {
      std::snprintf(error_, sizeof(error_), "%s", gWavErr);
    } else {
      std::snprintf(error_, sizeof(error_), "Cannot play WAV");
    }
    cleanup(true);
    return false;
  } else {
    gWav.scout.reset(sstvSampleRateHz());
    gWav.resampler.reset(static_cast<float>(gWav.rate), sstvSampleRateHz());
    gWav.level.reset();
    Serial.printf("Offline %s (tone scan)\n", path_);
  }
  running_ = true;
  return true;
}

bool OfflineJob::feedSlice() {
  SstvDecoder& decoder = pipelineDecoder();

  if (codec_ != Codec::None) {
    auto* gen = static_cast<AudioGenerator*>(gen_);
    auto* out = static_cast<SstvPcmOut*>(out_);
    if (!gen || !out) {
      return false;
    }

    if (stage_ == OfflineJob::Stage::Scan) {
      out->mode = OutMode::Scan;
      out->budget = kScanBudget;
      if (!gen->isRunning() || !gen->loop()) {
        // No leader found ? decode from the start anyway.
        gMp3Scout.logSummary("cmp-end");
        Serial.println("Tone scan: no leader, decode from start");
        stopCompressed();
        gMp3Scout.reset(sstvSampleRateHz());
        if (!beginCompressed(path_)) {
          return false;
        }
        out = static_cast<SstvPcmOut*>(out_);
        out->mode = OutMode::Decode;
        out->decoder = &decoder;
        stage_ = OfflineJob::Stage::Decode;
        pipelineDecoder().reset();
        return true;
      }
      if (gMp3Scout.found()) {
        gMp3Scout.logSummary("cmp-hit");
        const uint32_t onset = gMp3Scout.onsetIndex();
        // Scout index is at decoder rate; ConsumeSample skip is at source rate.
        const float inHz = out->sampleHz > 0 ? static_cast<float>(out->sampleHz) : 44100.f;
        const float ratio = inHz / sstvSampleRateHz();
        const uint32_t onsetSrc = static_cast<uint32_t>(static_cast<float>(onset) * ratio + 0.5f);
        const uint32_t marginSrc = static_cast<uint32_t>(inHz * kSeekBackSec + 0.5f);
        skipLeft_ = onsetSrc > marginSrc ? onsetSrc - marginSrc : 0;
        Serial.printf("Tone scan onset@%lu, skip %lu src samples\n", static_cast<unsigned long>(onsetSrc),
                      static_cast<unsigned long>(skipLeft_));
        stopCompressed();
        if (!beginCompressed(path_)) {
          return false;
        }
        out = static_cast<SstvPcmOut*>(out_);
        out->mode = OutMode::Skip;
        out->skipLeft = skipLeft_;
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
      if (!gen->isRunning() || !gen->loop()) {
        return false;
      }
      if (out->skipLeft == 0) {
        out->mode = OutMode::Decode;
        out->demod.reset(sstvSampleRateHz());
        out->level.reset();
        out->resampler.reset(static_cast<float>(out->sampleHz > 0 ? out->sampleHz : 44100), sstvSampleRateHz());
        // Release ~0.2 s before scouted onset (seek-back is kSeekBackSec).
        const float gateSec = kSeekBackSec > 0.25f ? (kSeekBackSec - 0.2f) : 0.f;
        out->syncGateLeft = static_cast<uint32_t>(sstvSampleRateHz() * gateSec + 0.5f);
        stage_ = OfflineJob::Stage::Decode;
        Serial.printf("Compressed skip done, decode (sync gate %.2fs)\n", gateSec);
      }
      return true;
    }

    out->mode = OutMode::Decode;
    out->budget = decoder.inImage() ? kDecodeBudget : kHuntBudget;
    if (!gen->isRunning()) {
      return false;
    }
    if (!gen->loop()) {
      return false;
    }
    return gen->isRunning();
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
    gWav.resampler.push(sample, [&](float s) {
      if (gWav.syncGateLeft > 0) {
        gWav.syncGateLeft -= 1;
        return;
      }
      decoder.feed(s);
    });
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
    const int lines = decoder.currentLine();
    if (decoder.inImage()) {
      decoder.requestStop();
      decoder.feed(0);
    } else if (!cancel_ && lines <= 0) {
      Serial.printf("Offline done with no image lock (%s)\n", name_);
    } else if (!cancel_) {
      Serial.printf("Offline done (%s, %d lines)\n", name_, lines);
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
  if (codec_ != Codec::None && src_) {
    auto* src = static_cast<AudioFileSource*>(src_);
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
  stopCompressed();
  if (gWav.open) {
    gWav.file.close();
    gWav.open = false;
  }
  gWav.dataLeft = 0;
  gWav.dataPos = 0;
  gWav.clearBuf();
  running_ = false;
  cancel_ = false;
  codec_ = Codec::None;
  stage_ = OfflineJob::Stage::Scan;
  skipLeft_ = 0;
  pipelineDecoder().reset();
  pipelineSetLive(false);
  (void)reopenLive;
}
