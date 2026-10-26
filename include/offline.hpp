#pragma once

#include <stdint.h>

// Decodes a WAV or MP3 from the SD card through the same SSTV decoder
// the live input uses. loop() is called from the UI task and returns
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

  bool feedSlice();
  bool beginMp3(const char* path);
  void stopMp3();
  void cleanup(bool reopenLive);

  bool running_ = false;
  bool cancel_ = false;
  bool isMp3_ = false;
  Stage stage_ = Stage::Scan;
  char error_[48] = {0};
  char name_[40] = {0};
  char path_[96] = {0};
  void* mp3_ = nullptr;
  void* mp3src_ = nullptr;
  void* mp3id3_ = nullptr;
  void* mp3buf_ = nullptr;
  void* mp3out_ = nullptr;
  void* mp3pre_ = nullptr;
  uint32_t mp3SkipLeft_ = 0;
};
