#pragma once

#include <AudioFileSource.h>
#include <SD.h>

#include <stdint.h>

// Demuxes AAC-LC from an M4A/MP4 file and presents it as an ADTS byte
// stream for AudioGeneratorAAC (Helix). Audio-only files work; tracks with
// video are OK if there is an mp4a audio track. ALAC/other codecs fail open().
class AudioFileSourceM4A : public AudioFileSource {
 public:
  AudioFileSourceM4A();
  explicit AudioFileSourceM4A(const char* filename);
  ~AudioFileSourceM4A() override;

  bool open(const char* filename) override;
  uint32_t read(void* data, uint32_t len) override;
  bool seek(int32_t pos, int dir) override;
  bool close() override;
  bool isOpen() override;
  uint32_t getSize() override;
  uint32_t getPos() override;

 private:
  bool parse();
  bool loadNextFrame();
  void resetPlayhead();
  uint32_t sampleSizeAt(uint32_t index) const;
  uint32_t chunkOffset(uint32_t chunk1Based) const;
  uint32_t samplesPerChunkFor(uint32_t chunk1Based) const;

  File file_;
  uint8_t* moov_ = nullptr;
  uint32_t moovLen_ = 0;

  uint8_t adtsProfile_ = 1;  // AAC LC
  uint8_t srIdx_ = 4;        // 44100
  uint8_t chCfg_ = 2;

  uint32_t sampleCount_ = 0;
  uint32_t constSampleSize_ = 0;
  const uint8_t* stszEntries_ = nullptr;

  uint32_t stscCount_ = 0;
  const uint8_t* stsc_ = nullptr;

  uint32_t chunkCount_ = 0;
  const uint8_t* stco_ = nullptr;
  bool co64_ = false;

  uint32_t curSample_ = 0;
  uint32_t curChunk_ = 1;
  uint32_t sampleInChunk_ = 0;
  uint32_t nextFileOff_ = 0;

  static constexpr uint32_t kMaxFrame = 2048;
  uint8_t frame_[7 + kMaxFrame];
  uint32_t frameLen_ = 0;
  uint32_t framePos_ = 0;

  uint32_t emitted_ = 0;
  uint32_t totalAdts_ = 0;
};
