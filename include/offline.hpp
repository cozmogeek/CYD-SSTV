#pragma once

#include <stdint.h>

// Decodes WAV / MP3 / M4A / AAC from the SD card through the same SSTV
// decoder the live input uses. loop() is called from the UI task and returns
// false when the file has been fully read or stop() was requested.
//
// First does a fast tone scan for SSTV-like 1900 Hz leader energy, seeks
// back before that onset, then runs a normal VIS decode from there.

class OfflineJob {
 public:
  bool start(const char* path);
  bool loop();
  void requestStop();
  bool running() const { return running_; }
  bool scanning() const { return running_ && stage_ == Stage::Scan; }
  float progress() const;
  const char* error() const { return error_; }
  const char* name() const { return name_; }

 private:
  // Named Stage (not Phase) — Arduino headers already use Phase.
  enum class Stage : uint8_t { Scan, Skip, Decode };
  enum class Codec : uint8_t { None, Mp3, Aac };

  bool feedSlice();
  bool beginCompressed(const char* path);
  void stopCompressed();
  void cleanup(bool reopenLive);

  bool running_ = false;
  bool cancel_ = false;
  Codec codec_ = Codec::None;
  Stage stage_ = Stage::Scan;
  char error_[64] = {0};
  char name_[40] = {0};
  char path_[96] = {0};
  void* gen_ = nullptr;   // AudioGeneratorMP3 or AudioGeneratorAAC
  void* src_ = nullptr;    // file source (SD or M4A)
  void* id3_ = nullptr;    // MP3 ID3 wrapper only
  void* buf_ = nullptr;    // AudioFileSourceBuffer (MP3 / raw AAC)
  void* out_ = nullptr;    // SstvPcmOut
  void* pre_ = nullptr;    // Helix prealloc
  uint32_t skipLeft_ = 0;
};
