#pragma once

#include "sstv_modes.hpp"

#include <atomic>
#include <stdint.h>

// Streaming SSTV decoder — PicoSSTV core with CYD callback glue.
//
// feed() takes one PCM sample in roughly [-1, 1] at setSampleRate().
// Callbacks fire from inside feed():
//   onLock  — first line of a new image (mode from sync timing, not VIS)
//   onLine  — one finished image row, RGB bytes interleaved, valid only for
//             the duration of the call (copy it before returning)
//   onEnd   — the frame finished, or requestStop() cut it short
//
// onLine / onEnd must not call feed() or reset().

class SstvDecoder {
 public:
  using LockFn = void (*)(const char* name, int vis, int width, int height, void* ctx);
  using LineFn = void (*)(int y, int width, int height, const uint8_t* rgb, void* ctx);
  using EndFn = void (*)(bool stopped, void* ctx);

  SstvDecoder();
  ~SstvDecoder();

  SstvDecoder(const SstvDecoder&) = delete;
  SstvDecoder& operator=(const SstvDecoder&) = delete;

  void setSampleRate(float sampleRate);
  void setCallbacks(LockFn onLock, LineFn onLine, EndFn onEnd, void* ctx);
  void reset();
  void requestStop();
  void feed(float pcm);

  bool inImage() const { return picture_; }
  int currentLine() const { return emitted_; }
  const char* modeName() const { return modeName_; }

 private:
  struct Engine;

  void ensureEngine();
  void destroyEngine();

  Engine* eng_ = nullptr;
  float sampleRate_ = 22050.f;

  LockFn onLock_ = nullptr;
  LineFn onLine_ = nullptr;
  EndFn onEnd_ = nullptr;
  void* ctx_ = nullptr;

  std::atomic<bool> stopReq_{false};
  bool picture_ = false;
  bool progress_ = false;
  int emitted_ = 0;
  char modeName_[16] = {0};
  uint8_t rgb_[kSstvMaxWidth * 3]{};
};
