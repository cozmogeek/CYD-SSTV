#include "sstv_decoder.hpp"

#include "sstv_decoder.h"

#include <Arduino.h>

#include <cstring>
#include <new>

namespace {

inline uint8_t expand5(uint16_t v) {
  return static_cast<uint8_t>((v << 3) | (v >> 2));
}

inline uint8_t expand6(uint16_t v) {
  return static_cast<uint8_t>((v << 2) | (v >> 4));
}

void rgb565ToRgb888(uint16_t pix, uint8_t& r, uint8_t& g, uint8_t& b) {
  r = expand5((pix >> 11) & 0x1F);
  g = expand6((pix >> 5) & 0x3F);
  b = expand5(pix & 0x1F);
}

}  // namespace

struct SstvDecoder::Engine : public c_sstv_decoder {
  SstvDecoder* owner = nullptr;
  int16_t current = 0;
  bool locked = false;

  explicit Engine(float fs, SstvDecoder* o) : c_sstv_decoder(fs), owner(o) {}

  int16_t get_audio_sample() override { return current; }

  void image_write_line(uint16_t line_rgb565[], uint16_t y, uint16_t width, uint16_t height,
                        const char* mode_string) override {
    if (!owner || width < 1) {
      return;
    }
    if (width > kSstvMaxWidth) {
      width = kSstvMaxWidth;
    }

    if (!locked) {
      locked = true;
      owner->picture_ = true;
      owner->emitted_ = 0;
      std::strncpy(owner->modeName_, mode_string ? mode_string : "SSTV", sizeof(owner->modeName_) - 1);
      owner->modeName_[sizeof(owner->modeName_) - 1] = 0;
      Serial.printf("SSTV lock %s %ux%u\n", owner->modeName_, width, height);
      if (owner->onLock_) {
        owner->onLock_(owner->modeName_, 0, width, height, owner->ctx_);
      }
    }

    for (uint16_t x = 0; x < width; ++x) {
      uint8_t r, g, b;
      rgb565ToRgb888(line_rgb565[x], r, g, b);
      owner->rgb_[x * 3 + 0] = r;
      owner->rgb_[x * 3 + 1] = g;
      owner->rgb_[x * 3 + 2] = b;
    }
    if (owner->onLine_) {
      owner->onLine_(static_cast<int>(y), width, height, owner->rgb_, owner->ctx_);
    }
    owner->emitted_ = static_cast<int>(y) + 1;
  }
};

SstvDecoder::SstvDecoder() = default;

SstvDecoder::~SstvDecoder() {
  destroyEngine();
}

void SstvDecoder::destroyEngine() {
  if (eng_) {
    eng_->~Engine();
    eng_ = nullptr;
  }
}

void SstvDecoder::ensureEngine() {
  static typename std::aligned_storage<sizeof(Engine), alignof(Engine)>::type storage;
  if (eng_) {
    return;
  }
  eng_ = new (&storage) Engine(sampleRate_, this);
}

void SstvDecoder::setSampleRate(float sampleRate) {
  sampleRate_ = sampleRate > 1000.f ? sampleRate : 22050.f;
  if (eng_) {
    eng_->~Engine();
    eng_ = nullptr;
  }
  ensureEngine();
}

void SstvDecoder::setCallbacks(LockFn onLock, LineFn onLine, EndFn onEnd, void* ctx) {
  onLock_ = onLock;
  onLine_ = onLine;
  onEnd_ = onEnd;
  ctx_ = ctx;
}

void SstvDecoder::reset() {
  stopReq_.store(false);
  picture_ = false;
  progress_ = false;
  emitted_ = 0;
  modeName_[0] = 0;
  ensureEngine();
  if (eng_) {
    eng_->soft_reset();
    eng_->locked = false;
  }
}

void SstvDecoder::requestStop() {
  stopReq_.store(true);
}

void SstvDecoder::feed(float pcm) {
  ensureEngine();
  if (!eng_) {
    return;
  }

  if (stopReq_.exchange(false)) {
    if (picture_) {
      picture_ = false;
      progress_ = false;
      eng_->soft_reset();
      eng_->locked = false;
      if (onEnd_) {
        onEnd_(true, ctx_);
      }
    }
    return;
  }

  float clamped = pcm;
  if (clamped > 1.f) {
    clamped = 1.f;
  } else if (clamped < -1.f) {
    clamped = -1.f;
  }
  eng_->current = static_cast<int16_t>(clamped * 16000.f);

  bool inProgress = progress_;
  // Slant correction off for now — bad IIR updates were shrinking images to a
  // strip. Mode detect + free-run line timing only.
  const bool finished = eng_->decode_image_non_blocking(40, false, inProgress);
  progress_ = inProgress;

  if (finished && picture_) {
    picture_ = false;
    progress_ = false;
    eng_->locked = false;
    Serial.printf("SSTV end (%d lines)\n", emitted_);
    if (onEnd_) {
      onEnd_(false, ctx_);
    }
    eng_->soft_reset();
  }
}
