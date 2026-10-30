#pragma once

#include <AudioFileSource.h>
#include <SD.h>

#include <stdint.h>

// Demuxes AAC-LC from an M4A/MP4 file and presents it as an ADTS byte
// stream for AudioGeneratorAAC (Helix). Does not load the full moov into
// RAM — sample tables stay on the SD card and are seek-read as needed.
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
  const char* lastError() const { return err_; }
  // True when ASC has SBR (HE-AAC). Helix is built without SBR, so PCM is
  // the AAC-LC core at half the advertised rate — callers should halve SetRate.
  bool sbrWithoutDecoder() const { return sbrPresent_; }

 private:
  static constexpr int kMaxStsc = 64;
  static constexpr uint32_t kMaxFrame = 2048;

  struct StscEntry {
    uint32_t firstChunk = 1;
    uint32_t samplesPerChunk = 1;
  };

  bool fail(const char* why);
  bool parse();
  bool loadNextFrame();
  void resetPlayhead();
  uint32_t sampleSizeAt(uint32_t index);
  uint32_t chunkOffset(uint32_t chunk1Based);
  uint32_t samplesPerChunkFor(uint32_t chunk1Based) const;
  bool readBe32At(uint64_t off, uint32_t* out);
  bool readBe64At(uint64_t off, uint64_t* out);

  File file_;
  char err_[48] = {0};

  uint8_t adtsProfile_ = 1;  // AAC LC
  uint8_t srIdx_ = 4;        // 44100
  uint8_t chCfg_ = 2;
  bool sbrPresent_ = false;

  uint32_t sampleCount_ = 0;
  uint32_t constSampleSize_ = 0;
  uint64_t stszTableOff_ = 0;  // first uint32 size entry, if variable

  uint32_t stscCount_ = 0;
  StscEntry stsc_[kMaxStsc];

  uint32_t chunkCount_ = 0;
  uint64_t stcoTableOff_ = 0;  // first chunk offset entry
  bool co64_ = false;

  uint32_t curSample_ = 0;
  uint32_t curChunk_ = 1;
  uint32_t sampleInChunk_ = 0;
  uint32_t nextFileOff_ = 0;

  uint8_t frame_[7 + kMaxFrame];
  uint32_t frameLen_ = 0;
  uint32_t framePos_ = 0;

  uint32_t emitted_ = 0;
  uint32_t totalAdts_ = 0;
};
