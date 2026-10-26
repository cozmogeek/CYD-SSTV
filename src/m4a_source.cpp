#include "m4a_source.hpp"

#include <Arduino.h>

#include <cstdlib>
#include <cstring>

namespace {

constexpr uint32_t kMoovCap = 512u * 1024u;

uint32_t be32(const uint8_t* p) {
  return (static_cast<uint32_t>(p[0]) << 24) | (static_cast<uint32_t>(p[1]) << 16) |
         (static_cast<uint32_t>(p[2]) << 8) | static_cast<uint32_t>(p[3]);
}

uint64_t be64(const uint8_t* p) {
  return (static_cast<uint64_t>(be32(p)) << 32) | be32(p + 4);
}

constexpr uint32_t fourcc(char a, char b, char c, char d) {
  return (static_cast<uint32_t>(a) << 24) | (static_cast<uint32_t>(b) << 16) |
         (static_cast<uint32_t>(c) << 8) | static_cast<uint32_t>(d);
}

bool readExact(File& f, void* dst, size_t n) {
  uint8_t* p = static_cast<uint8_t*>(dst);
  size_t got = 0;
  while (got < n) {
    const int r = f.read(p + got, n - got);
    if (r <= 0) {
      return false;
    }
    got += static_cast<size_t>(r);
  }
  return true;
}

// Parse one MP4 box header at file position. On success, bodyStart is the
// payload offset and bodyLen its length; total is header+payload.
bool readBoxHeader(File& f, uint64_t fileSize, uint32_t* type, uint64_t* bodyStart, uint64_t* bodyLen,
                   uint64_t* total) {
  const uint64_t start = f.position();
  if (start + 8 > fileSize) {
    return false;
  }
  uint8_t hdr[16];
  if (!readExact(f, hdr, 8)) {
    return false;
  }
  uint64_t size = be32(hdr);
  uint32_t t = be32(hdr + 4);
  uint64_t headerLen = 8;
  if (size == 1) {
    if (start + 16 > fileSize || !readExact(f, hdr + 8, 8)) {
      return false;
    }
    size = be64(hdr + 8);
    headerLen = 16;
  } else if (size == 0) {
    size = fileSize - start;
  }
  if (size < headerLen || start + size > fileSize) {
    return false;
  }
  *type = t;
  *bodyStart = start + headerLen;
  *bodyLen = size - headerLen;
  *total = size;
  return true;
}

bool parseBoxMem(const uint8_t* p, size_t len, uint32_t* type, const uint8_t** body, size_t* bodyLen,
                 size_t* total) {
  if (len < 8) {
    return false;
  }
  uint64_t size = be32(p);
  size_t headerLen = 8;
  if (size == 1) {
    if (len < 16) {
      return false;
    }
    size = be64(p + 8);
    headerLen = 16;
  } else if (size == 0) {
    size = len;
  }
  if (size < headerLen || size > len) {
    return false;
  }
  *type = be32(p + 4);
  *body = p + headerLen;
  *bodyLen = static_cast<size_t>(size - headerLen);
  *total = static_cast<size_t>(size);
  return true;
}

// Decode a base128 length used in MPEG-4 descriptors.
bool readDescLen(const uint8_t* p, size_t len, size_t* consumed, size_t* outLen) {
  size_t i = 0;
  size_t v = 0;
  for (; i < 4 && i < len; ++i) {
    v = (v << 7) | (p[i] & 0x7f);
    if ((p[i] & 0x80) == 0) {
      *consumed = i + 1;
      *outLen = v;
      return true;
    }
  }
  return false;
}

// Walk MPEG-4 descriptors (no FullBox header) for DecoderSpecificInfo (0x05).
bool extractAscFromDescs(const uint8_t* p, size_t len, const uint8_t** asc, size_t* ascLen) {
  size_t off = 0;
  while (off + 1 < len) {
    const uint8_t tag = p[off++];
    size_t lenBytes = 0;
    size_t dlen = 0;
    if (!readDescLen(p + off, len - off, &lenBytes, &dlen)) {
      return false;
    }
    off += lenBytes;
    if (off + dlen > len) {
      return false;
    }
    if (tag == 0x05) {
      *asc = p + off;
      *ascLen = dlen;
      return dlen > 0;
    }
    if (tag == 0x03) {
      const uint8_t* inner = p + off;
      size_t innerLen = dlen;
      if (innerLen < 3) {
        return false;
      }
      const uint8_t flags = inner[2];
      size_t skip = 3;
      if (flags & 0x80) {
        skip += 2;
      }
      if (flags & 0x40) {
        if (skip >= innerLen) {
          return false;
        }
        skip += 1u + inner[skip];
      }
      if (flags & 0x20) {
        skip += 2;
      }
      if (skip > innerLen) {
        return false;
      }
      if (extractAscFromDescs(inner + skip, innerLen - skip, asc, ascLen)) {
        return true;
      }
    } else if (tag == 0x04) {
      if (dlen < 13) {
        return false;
      }
      if (extractAscFromDescs(p + off + 13, dlen - 13, asc, ascLen)) {
        return true;
      }
    }
    off += dlen;
  }
  return false;
}

bool extractAsc(const uint8_t* esds, size_t len, const uint8_t** asc, size_t* ascLen) {
  // esds is a FullBox: version + flags, then descriptors.
  if (len < 5) {
    return false;
  }
  return extractAscFromDescs(esds + 4, len - 4, asc, ascLen);
}

bool parseAsc(const uint8_t* asc, size_t len, uint8_t* adtsProfile, uint8_t* srIdx, uint8_t* chCfg) {
  if (len < 2) {
    return false;
  }
  size_t bitPos = 0;
  auto getBits = [&](int n) -> uint32_t {
    uint32_t v = 0;
    for (int i = 0; i < n; ++i) {
      const size_t byte = bitPos / 8;
      const int shift = 7 - static_cast<int>(bitPos % 8);
      if (byte >= len) {
        return 0;
      }
      v = (v << 1) | ((asc[byte] >> shift) & 1u);
      bitPos += 1;
    }
    return v;
  };
  uint8_t aot = static_cast<uint8_t>(getBits(5));
  if (aot == 31) {
    aot = static_cast<uint8_t>(32 + getBits(6));
  }
  uint8_t sfi = static_cast<uint8_t>(getBits(4));
  if (sfi == 0x0f) {
    (void)getBits(24);
    sfi = 4;  // fallback 44100 — uncommon for phone M4A
  }
  uint8_t ch = static_cast<uint8_t>(getBits(4));
  if (aot < 1 || aot > 4) {
    aot = 2;  // Helix prefers AAC LC
  }
  *adtsProfile = static_cast<uint8_t>(aot - 1);
  *srIdx = sfi;
  *chCfg = ch;
  return true;
}

void findEsds(const uint8_t* p, size_t len, const uint8_t** esds, size_t* esdsLen) {
  uint32_t type = 0;
  const uint8_t* body = nullptr;
  size_t bodyLen = 0;
  size_t total = 0;
  while (parseBoxMem(p, len, &type, &body, &bodyLen, &total)) {
    if (type == fourcc('e', 's', 'd', 's')) {
      *esds = body;
      *esdsLen = bodyLen;
      return;
    }
    if (type == fourcc('w', 'a', 'v', 'e')) {
      findEsds(body, bodyLen, esds, esdsLen);
      if (*esds) {
        return;
      }
    }
    p += total;
    len -= total;
  }
}

struct TrakInfo {
  bool audio = false;
  bool mp4a = false;
  const uint8_t* esds = nullptr;
  size_t esdsLen = 0;
  const uint8_t* stsz = nullptr;
  size_t stszLen = 0;
  const uint8_t* stsc = nullptr;
  size_t stscLen = 0;
  const uint8_t* stco = nullptr;
  size_t stcoLen = 0;
  const uint8_t* co64 = nullptr;
  size_t co64Len = 0;
};

void walkTrak(const uint8_t* p, size_t len, TrakInfo* t) {
  uint32_t type = 0;
  const uint8_t* body = nullptr;
  size_t bodyLen = 0;
  size_t total = 0;
  while (parseBoxMem(p, len, &type, &body, &bodyLen, &total)) {
    if (type == fourcc('h', 'd', 'l', 'r') && bodyLen >= 12) {
      // Fullbox + pre_defined + handler_type
      const uint32_t handler = be32(body + 8);
      if (handler == fourcc('s', 'o', 'u', 'n')) {
        t->audio = true;
      }
    } else if (type == fourcc('s', 't', 's', 'd') && bodyLen >= 8) {
      const uint32_t entryCount = be32(body + 4);
      const uint8_t* e = body + 8;
      size_t left = bodyLen - 8;
      for (uint32_t i = 0; i < entryCount && left >= 8; ++i) {
        uint32_t et = 0;
        const uint8_t* eb = nullptr;
        size_t ebl = 0;
        size_t etot = 0;
        if (!parseBoxMem(e, left, &et, &eb, &ebl, &etot)) {
          break;
        }
        if (et == fourcc('m', 'p', '4', 'a')) {
          t->mp4a = true;
          // SampleEntry has 6+2 reserved/data_ref, then 20 bytes audio fields, then children.
          if (ebl > 28) {
            findEsds(eb + 28, ebl - 28, &t->esds, &t->esdsLen);
          }
        }
        e += etot;
        left -= etot;
      }
    } else if (type == fourcc('s', 't', 's', 'z')) {
      t->stsz = body;
      t->stszLen = bodyLen;
    } else if (type == fourcc('s', 't', 's', 'c')) {
      t->stsc = body;
      t->stscLen = bodyLen;
    } else if (type == fourcc('s', 't', 'c', 'o')) {
      t->stco = body;
      t->stcoLen = bodyLen;
    } else if (type == fourcc('c', 'o', '6', '4')) {
      t->co64 = body;
      t->co64Len = bodyLen;
    } else if (type == fourcc('m', 'd', 'i', 'a') || type == fourcc('m', 'i', 'n', 'f') ||
               type == fourcc('s', 't', 'b', 'l') || type == fourcc('d', 'i', 'n', 'f')) {
      walkTrak(body, bodyLen, t);
    }
    p += total;
    len -= total;
  }
}

bool findAudioTrak(const uint8_t* moov, size_t moovLen, TrakInfo* out) {
  uint32_t type = 0;
  const uint8_t* body = nullptr;
  size_t bodyLen = 0;
  size_t total = 0;
  const uint8_t* p = moov;
  size_t len = moovLen;
  while (parseBoxMem(p, len, &type, &body, &bodyLen, &total)) {
    if (type == fourcc('t', 'r', 'a', 'k')) {
      TrakInfo t;
      walkTrak(body, bodyLen, &t);
      if (t.audio && t.mp4a && t.esds && t.stsz && t.stsc && (t.stco || t.co64)) {
        *out = t;
        return true;
      }
    } else if (type == fourcc('m', 'v', 'h', 'd') || type == fourcc('u', 'd', 't', 'a') ||
               type == fourcc('i', 'o', 'd', 's')) {
      // skip
    }
    p += total;
    len -= total;
  }
  return false;
}

}  // namespace

AudioFileSourceM4A::AudioFileSourceM4A() = default;

AudioFileSourceM4A::AudioFileSourceM4A(const char* filename) {
  open(filename);
}

AudioFileSourceM4A::~AudioFileSourceM4A() {
  close();
}

bool AudioFileSourceM4A::close() {
  if (file_) {
    file_.close();
  }
  if (moov_) {
    std::free(moov_);
    moov_ = nullptr;
  }
  moovLen_ = 0;
  sampleCount_ = 0;
  frameLen_ = 0;
  framePos_ = 0;
  emitted_ = 0;
  totalAdts_ = 0;
  return true;
}

bool AudioFileSourceM4A::isOpen() {
  return file_ && moov_ && sampleCount_ > 0;
}

uint32_t AudioFileSourceM4A::getSize() {
  return totalAdts_;
}

uint32_t AudioFileSourceM4A::getPos() {
  return emitted_;
}

bool AudioFileSourceM4A::seek(int32_t pos, int dir) {
  // Only restart is supported (tone-scan reopens via open(), but Buffer may SEEK_SET 0).
  int32_t abs = pos;
  if (dir == SEEK_CUR) {
    abs = static_cast<int32_t>(emitted_) + pos;
  } else if (dir == SEEK_END) {
    abs = static_cast<int32_t>(totalAdts_) + pos;
  }
  if (abs != 0) {
    return false;
  }
  resetPlayhead();
  emitted_ = 0;
  return true;
}

bool AudioFileSourceM4A::open(const char* filename) {
  close();
  if (!filename) {
    return false;
  }
  file_ = SD.open(filename, FILE_READ);
  if (!file_) {
    return false;
  }
  if (!parse()) {
    close();
    return false;
  }
  resetPlayhead();
  return true;
}

bool AudioFileSourceM4A::parse() {
  const uint64_t fileSize = file_.size();
  uint64_t moovOff = 0;
  uint64_t moovBody = 0;
  uint64_t moovBodyLen = 0;
  bool foundMoov = false;

  uint64_t pos = 0;
  while (pos + 8 <= fileSize) {
    if (!file_.seek(pos)) {
      return false;
    }
    uint32_t type = 0;
    uint64_t bodyStart = 0;
    uint64_t bodyLen = 0;
    uint64_t total = 0;
    if (!readBoxHeader(file_, fileSize, &type, &bodyStart, &bodyLen, &total)) {
      return false;
    }
    if (type == fourcc('m', 'o', 'o', 'v')) {
      moovOff = pos;
      moovBody = bodyStart;
      moovBodyLen = bodyLen;
      foundMoov = true;
      break;
    }
    pos += total;
  }
  if (!foundMoov || moovBodyLen == 0 || moovBodyLen > kMoovCap) {
    Serial.printf("M4A: moov missing or too large (%llu)\n", static_cast<unsigned long long>(moovBodyLen));
    return false;
  }

  moov_ = static_cast<uint8_t*>(std::malloc(static_cast<size_t>(moovBodyLen)));
  if (!moov_) {
    return false;
  }
  moovLen_ = static_cast<uint32_t>(moovBodyLen);
  if (!file_.seek(moovBody) || !readExact(file_, moov_, moovLen_)) {
    return false;
  }
  (void)moovOff;

  TrakInfo trak;
  if (!findAudioTrak(moov_, moovLen_, &trak)) {
    Serial.println("M4A: no AAC audio track");
    return false;
  }

  const uint8_t* asc = nullptr;
  size_t ascLen = 0;
  if (!extractAsc(trak.esds, trak.esdsLen, &asc, &ascLen) ||
      !parseAsc(asc, ascLen, &adtsProfile_, &srIdx_, &chCfg_)) {
    Serial.println("M4A: bad AudioSpecificConfig");
    return false;
  }

  // stsz: version/flags(4) sample_size(4) sample_count(4) [entries...]
  if (trak.stszLen < 12) {
    return false;
  }
  constSampleSize_ = be32(trak.stsz + 4);
  sampleCount_ = be32(trak.stsz + 8);
  if (sampleCount_ == 0) {
    return false;
  }
  if (constSampleSize_ == 0) {
    if (trak.stszLen < 12u + sampleCount_ * 4u) {
      return false;
    }
    stszEntries_ = trak.stsz + 12;
  } else {
    stszEntries_ = nullptr;
  }

  if (trak.stscLen < 8) {
    return false;
  }
  stscCount_ = be32(trak.stsc + 4);
  if (stscCount_ == 0 || trak.stscLen < 8u + stscCount_ * 12u) {
    return false;
  }
  stsc_ = trak.stsc + 8;

  if (trak.co64 && trak.co64Len >= 8) {
    co64_ = true;
    chunkCount_ = be32(trak.co64 + 4);
    if (trak.co64Len < 8u + chunkCount_ * 8u) {
      return false;
    }
    stco_ = trak.co64 + 8;
  } else if (trak.stco && trak.stcoLen >= 8) {
    co64_ = false;
    chunkCount_ = be32(trak.stco + 4);
    if (trak.stcoLen < 8u + chunkCount_ * 4u) {
      return false;
    }
    stco_ = trak.stco + 8;
  } else {
    return false;
  }
  if (chunkCount_ == 0) {
    return false;
  }

  // Approximate ADTS stream size for progress.
  uint64_t raw = 0;
  if (constSampleSize_) {
    raw = static_cast<uint64_t>(constSampleSize_) * sampleCount_;
  } else {
    for (uint32_t i = 0; i < sampleCount_; ++i) {
      raw += be32(stszEntries_ + i * 4);
    }
  }
  totalAdts_ = static_cast<uint32_t>(raw + static_cast<uint64_t>(sampleCount_) * 7ull);
  Serial.printf("M4A: %lu AAC frames, srIdx=%u ch=%u\n", static_cast<unsigned long>(sampleCount_),
                static_cast<unsigned>(srIdx_), static_cast<unsigned>(chCfg_));
  return true;
}

void AudioFileSourceM4A::resetPlayhead() {
  curSample_ = 0;
  curChunk_ = 1;
  sampleInChunk_ = 0;
  nextFileOff_ = chunkOffset(1);
  frameLen_ = 0;
  framePos_ = 0;
}

uint32_t AudioFileSourceM4A::sampleSizeAt(uint32_t index) const {
  if (constSampleSize_) {
    return constSampleSize_;
  }
  return be32(stszEntries_ + index * 4);
}

uint32_t AudioFileSourceM4A::chunkOffset(uint32_t chunk1Based) const {
  if (chunk1Based == 0 || chunk1Based > chunkCount_) {
    return 0;
  }
  const uint32_t i = chunk1Based - 1;
  if (co64_) {
    return static_cast<uint32_t>(be64(stco_ + i * 8));
  }
  return be32(stco_ + i * 4);
}

uint32_t AudioFileSourceM4A::samplesPerChunkFor(uint32_t chunk1Based) const {
  uint32_t spc = 1;
  for (uint32_t i = 0; i < stscCount_; ++i) {
    const uint32_t first = be32(stsc_ + i * 12);
    if (first > chunk1Based) {
      break;
    }
    spc = be32(stsc_ + i * 12 + 4);
  }
  return spc == 0 ? 1 : spc;
}

bool AudioFileSourceM4A::loadNextFrame() {
  if (curSample_ >= sampleCount_) {
    frameLen_ = 0;
    framePos_ = 0;
    return false;
  }
  const uint32_t rawSize = sampleSizeAt(curSample_);
  if (rawSize == 0 || rawSize > kMaxFrame) {
    Serial.printf("M4A: frame %lu size %lu\n", static_cast<unsigned long>(curSample_),
                  static_cast<unsigned long>(rawSize));
    return false;
  }
  if (!file_.seek(nextFileOff_)) {
    return false;
  }
  // ADTS header (7 bytes, no CRC).
  const uint32_t frameLen = 7 + rawSize;
  frame_[0] = 0xff;
  frame_[1] = 0xf1;  // MPEG-4, layer 0, protection absent
  frame_[2] = static_cast<uint8_t>((adtsProfile_ << 6) | (srIdx_ << 2) | ((chCfg_ >> 2) & 0x1));
  frame_[3] = static_cast<uint8_t>(((chCfg_ & 0x3) << 6) | ((frameLen >> 11) & 0x3));
  frame_[4] = static_cast<uint8_t>((frameLen >> 3) & 0xff);
  frame_[5] = static_cast<uint8_t>(((frameLen & 0x7) << 5) | 0x1f);
  frame_[6] = 0xfc;
  if (!readExact(file_, frame_ + 7, rawSize)) {
    return false;
  }
  frameLen_ = frameLen;
  framePos_ = 0;

  // Advance sample / chunk cursor.
  const uint32_t spc = samplesPerChunkFor(curChunk_);
  sampleInChunk_ += 1;
  curSample_ += 1;
  if (sampleInChunk_ >= spc) {
    curChunk_ += 1;
    sampleInChunk_ = 0;
    if (curSample_ < sampleCount_) {
      nextFileOff_ = chunkOffset(curChunk_);
    }
  } else {
    nextFileOff_ += rawSize;
  }
  return true;
}

uint32_t AudioFileSourceM4A::read(void* data, uint32_t len) {
  if (!isOpen() || !data || len == 0) {
    return 0;
  }
  uint8_t* out = static_cast<uint8_t*>(data);
  uint32_t got = 0;
  while (got < len) {
    if (framePos_ >= frameLen_) {
      if (!loadNextFrame()) {
        break;
      }
    }
    const uint32_t n = frameLen_ - framePos_;
    const uint32_t take = (n < (len - got)) ? n : (len - got);
    std::memcpy(out + got, frame_ + framePos_, take);
    framePos_ += take;
    got += take;
  }
  emitted_ += got;
  return got;
}
