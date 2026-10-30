#include "m4a_source.hpp"

#include "sstv_fs.hpp"

#include <Arduino.h>

#include <cstdio>
#include <cstring>

namespace {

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
  if (len < 5) {
    return false;
  }
  return extractAscFromDescs(esds + 4, len - 4, asc, ascLen);
}

bool parseAsc(const uint8_t* asc, size_t len, uint8_t* adtsProfile, uint8_t* srIdx, uint8_t* chCfg,
              bool* hasSbr) {
  if (len < 2) {
    return false;
  }
  *hasSbr = false;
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
  auto bitsLeft = [&]() -> size_t { return (len * 8 > bitPos) ? (len * 8 - bitPos) : 0; };

  uint8_t aot = static_cast<uint8_t>(getBits(5));
  if (aot == 31) {
    aot = static_cast<uint8_t>(32 + getBits(6));
  }
  uint8_t sfi = static_cast<uint8_t>(getBits(4));
  if (sfi == 0x0f) {
    (void)getBits(24);
    sfi = 4;
  }
  uint8_t ch = static_cast<uint8_t>(getBits(4));

  if (aot == 5 || aot == 29) {
    *hasSbr = true;
  }

  // GASpecificConfig for AAC LC/etc.
  if (aot == 1 || aot == 2 || aot == 3 || aot == 4 || aot == 6 || aot == 7) {
    (void)getBits(1);  // frameLengthFlag
    if (getBits(1)) {  // dependsOnCoreCoder
      (void)getBits(14);
    }
    const bool extensionFlag = getBits(1) != 0;
    if (ch == 0) {
      // program_config_element — skip roughly if present (rare for phone M4A)
    }
    (void)extensionFlag;
  }

  // Explicit SBR extension (syncExtensionType 0x2b7).
  if (bitsLeft() >= 16) {
    const size_t save = bitPos;
    const uint32_t sync = getBits(11);
    if (sync == 0x2b7) {
      uint8_t extAot = static_cast<uint8_t>(getBits(5));
      if (extAot == 31) {
        extAot = static_cast<uint8_t>(32 + getBits(6));
      }
      if (extAot == 5) {
        *hasSbr = true;
        const uint8_t extSfi = static_cast<uint8_t>(getBits(4));
        if (extSfi == 0x0f) {
          (void)getBits(24);
        }
        // Base sfi is AAC core rate; extSfi is output-with-SBR. Keep core for ADTS.
        (void)extSfi;
      }
    } else {
      bitPos = save;
    }
  }

  uint8_t profileAot = aot;
  if (profileAot < 1 || profileAot > 4) {
    profileAot = 2;  // ADTS profile field expects LC-ish
  }
  *adtsProfile = static_cast<uint8_t>(profileAot - 1);
  *srIdx = sfi;
  *chCfg = ch;
  return true;
}

// Offsets of useful atoms inside the file (absolute).
struct TrakOffs {
  bool audio = false;
  bool mp4a = false;
  uint64_t esdsBody = 0;
  uint64_t esdsLen = 0;
  uint64_t stszBody = 0;
  uint64_t stszLen = 0;
  uint64_t stscBody = 0;
  uint64_t stscLen = 0;
  uint64_t stcoBody = 0;
  uint64_t stcoLen = 0;
  uint64_t co64Body = 0;
  uint64_t co64Len = 0;
};

// Recursively walk boxes in [rangeStart, rangeStart+rangeLen).
bool walkRange(File& f, uint64_t fileSize, uint64_t rangeStart, uint64_t rangeLen, TrakOffs* t) {
  uint64_t pos = rangeStart;
  const uint64_t end = rangeStart + rangeLen;
  while (pos + 8 <= end && pos + 8 <= fileSize) {
    if (!f.seek(pos)) {
      return false;
    }
    uint32_t type = 0;
    uint64_t bodyStart = 0;
    uint64_t bodyLen = 0;
    uint64_t total = 0;
    if (!readBoxHeader(f, fileSize, &type, &bodyStart, &bodyLen, &total)) {
      return false;
    }
    if (bodyStart + bodyLen > end) {
      return false;
    }

    if (type == fourcc('h', 'd', 'l', 'r') && bodyLen >= 12) {
      uint8_t buf[12];
      if (!f.seek(bodyStart) || !readExact(f, buf, 12)) {
        return false;
      }
      if (be32(buf + 8) == fourcc('s', 'o', 'u', 'n')) {
        t->audio = true;
      }
    } else if (type == fourcc('s', 't', 's', 'd') && bodyLen >= 8) {
      // Scan sample entries for mp4a + esds without loading the whole stsd.
      if (!f.seek(bodyStart + 4)) {
        return false;
      }
      uint8_t countBuf[4];
      if (!readExact(f, countBuf, 4)) {
        return false;
      }
      const uint32_t entryCount = be32(countBuf);
      uint64_t epos = bodyStart + 8;
      const uint64_t eend = bodyStart + bodyLen;
      for (uint32_t i = 0; i < entryCount && epos + 8 <= eend; ++i) {
        if (!f.seek(epos)) {
          return false;
        }
        uint32_t et = 0;
        uint64_t eb = 0;
        uint64_t ebl = 0;
        uint64_t etot = 0;
        if (!readBoxHeader(f, fileSize, &et, &eb, &ebl, &etot)) {
          return false;
        }
        if (et == fourcc('m', 'p', '4', 'a') && ebl > 28) {
          t->mp4a = true;
          // Children after AudioSampleEntry fixed fields.
          uint64_t cpos = eb + 28;
          const uint64_t cend = eb + ebl;
          while (cpos + 8 <= cend) {
            if (!f.seek(cpos)) {
              return false;
            }
            uint32_t ct = 0;
            uint64_t cb = 0;
            uint64_t cbl = 0;
            uint64_t ctot = 0;
            if (!readBoxHeader(f, fileSize, &ct, &cb, &cbl, &ctot)) {
              break;
            }
            if (ct == fourcc('e', 's', 'd', 's')) {
              t->esdsBody = cb;
              t->esdsLen = cbl;
              break;
            }
            if (ct == fourcc('w', 'a', 'v', 'e')) {
              // Nested QuickTime wave → look for esds inside.
              uint64_t wpos = cb;
              const uint64_t wend = cb + cbl;
              while (wpos + 8 <= wend) {
                if (!f.seek(wpos)) {
                  break;
                }
                uint32_t wt = 0;
                uint64_t wb = 0;
                uint64_t wbl = 0;
                uint64_t wtot = 0;
                if (!readBoxHeader(f, fileSize, &wt, &wb, &wbl, &wtot)) {
                  break;
                }
                if (wt == fourcc('e', 's', 'd', 's')) {
                  t->esdsBody = wb;
                  t->esdsLen = wbl;
                  break;
                }
                wpos += wtot;
              }
              if (t->esdsBody) {
                break;
              }
            }
            cpos += ctot;
          }
        }
        epos += etot;
      }
    } else if (type == fourcc('s', 't', 's', 'z')) {
      t->stszBody = bodyStart;
      t->stszLen = bodyLen;
    } else if (type == fourcc('s', 't', 's', 'c')) {
      t->stscBody = bodyStart;
      t->stscLen = bodyLen;
    } else if (type == fourcc('s', 't', 'c', 'o')) {
      t->stcoBody = bodyStart;
      t->stcoLen = bodyLen;
    } else if (type == fourcc('c', 'o', '6', '4')) {
      t->co64Body = bodyStart;
      t->co64Len = bodyLen;
    } else if (type == fourcc('m', 'd', 'i', 'a') || type == fourcc('m', 'i', 'n', 'f') ||
               type == fourcc('s', 't', 'b', 'l') || type == fourcc('d', 'i', 'n', 'f')) {
      if (!walkRange(f, fileSize, bodyStart, bodyLen, t)) {
        return false;
      }
    }
    pos += total;
  }
  return true;
}

bool findAudioTrak(File& f, uint64_t fileSize, uint64_t moovBody, uint64_t moovLen, TrakOffs* out) {
  uint64_t pos = moovBody;
  const uint64_t end = moovBody + moovLen;
  while (pos + 8 <= end) {
    if (!f.seek(pos)) {
      return false;
    }
    uint32_t type = 0;
    uint64_t bodyStart = 0;
    uint64_t bodyLen = 0;
    uint64_t total = 0;
    if (!readBoxHeader(f, fileSize, &type, &bodyStart, &bodyLen, &total)) {
      return false;
    }
    if (type == fourcc('t', 'r', 'a', 'k')) {
      TrakOffs t;
      if (!walkRange(f, fileSize, bodyStart, bodyLen, &t)) {
        return false;
      }
      if (t.audio && t.mp4a && t.esdsBody && t.stszBody && t.stscBody && (t.stcoBody || t.co64Body)) {
        *out = t;
        return true;
      }
    }
    pos += total;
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

bool AudioFileSourceM4A::fail(const char* why) {
  std::snprintf(err_, sizeof(err_), "%s", why ? why : "M4A error");
  Serial.printf("M4A fail: %s\n", err_);
  return false;
}

bool AudioFileSourceM4A::close() {
  if (file_) {
    file_.close();
  }
  sampleCount_ = 0;
  stscCount_ = 0;
  chunkCount_ = 0;
  stszTableOff_ = 0;
  stcoTableOff_ = 0;
  sbrPresent_ = false;
  frameLen_ = 0;
  framePos_ = 0;
  emitted_ = 0;
  totalAdts_ = 0;
  return true;
}

bool AudioFileSourceM4A::isOpen() {
  return static_cast<bool>(file_) && sampleCount_ > 0;
}

uint32_t AudioFileSourceM4A::getSize() {
  return sampleCount_ > 0 ? sampleCount_ : 1;
}

uint32_t AudioFileSourceM4A::getPos() {
  return curSample_;
}

bool AudioFileSourceM4A::seek(int32_t pos, int dir) {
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

bool AudioFileSourceM4A::readBe32At(uint64_t off, uint32_t* out) {
  uint8_t b[4];
  if (!file_.seek(off) || !readExact(file_, b, 4)) {
    return false;
  }
  *out = be32(b);
  return true;
}

bool AudioFileSourceM4A::readBe64At(uint64_t off, uint64_t* out) {
  uint8_t b[8];
  if (!file_.seek(off) || !readExact(file_, b, 8)) {
    return false;
  }
  *out = be64(b);
  return true;
}

bool AudioFileSourceM4A::open(const char* filename) {
  close();
  err_[0] = 0;
  if (!filename) {
    return fail("null path");
  }
  Serial.printf("M4A open: %s\n", filename);
  file_ = sstvFs().open(filename, FILE_READ);
  if (!file_) {
    return fail("SD open failed");
  }
  Serial.printf("M4A size=%lu freeHeap=%u\n", static_cast<unsigned long>(file_.size()),
                static_cast<unsigned>(ESP.getFreeHeap()));
  if (!parse()) {
    close();
    return false;
  }
  resetPlayhead();
  return true;
}

bool AudioFileSourceM4A::parse() {
  const uint64_t fileSize = file_.size();
  if (fileSize < 16) {
    return fail("file too small");
  }

  uint64_t moovBody = 0;
  uint64_t moovBodyLen = 0;
  bool foundMoov = false;
  bool foundFtyp = false;
  bool foundMdat = false;

  uint64_t pos = 0;
  while (pos + 8 <= fileSize) {
    if (!file_.seek(pos)) {
      return fail("seek boxes failed");
    }
    uint32_t type = 0;
    uint64_t bodyStart = 0;
    uint64_t bodyLen = 0;
    uint64_t total = 0;
    if (!readBoxHeader(file_, fileSize, &type, &bodyStart, &bodyLen, &total)) {
      return fail("bad MP4 box");
    }
    if (type == fourcc('f', 't', 'y', 'p')) {
      foundFtyp = true;
    } else if (type == fourcc('m', 'd', 'a', 't')) {
      foundMdat = true;
    } else if (type == fourcc('m', 'o', 'o', 'v')) {
      moovBody = bodyStart;
      moovBodyLen = bodyLen;
      foundMoov = true;
      // Keep scanning? moov is enough; break to save time.
      break;
    }
    pos += total;
  }
  Serial.printf("M4A boxes: ftyp=%d moov=%d mdat=%d moovLen=%lu\n", foundFtyp ? 1 : 0, foundMoov ? 1 : 0,
                foundMdat ? 1 : 0, static_cast<unsigned long>(moovBodyLen));
  if (!foundMoov) {
    return fail(foundFtyp ? "no moov (frag?)" : "not MP4/M4A");
  }
  if (moovBodyLen == 0) {
    return fail("empty moov");
  }

  TrakOffs trak;
  if (!findAudioTrak(file_, fileSize, moovBody, moovBodyLen, &trak)) {
    return fail("no AAC mp4a track");
  }

  // ASC from esds — small, stack-allocated.
  if (trak.esdsLen < 5 || trak.esdsLen > 256) {
    return fail("esds size odd");
  }
  uint8_t esds[256];
  if (!file_.seek(trak.esdsBody) || !readExact(file_, esds, static_cast<size_t>(trak.esdsLen))) {
    return fail("esds read failed");
  }
  const uint8_t* asc = nullptr;
  size_t ascLen = 0;
  sbrPresent_ = false;
  if (!extractAsc(esds, static_cast<size_t>(trak.esdsLen), &asc, &ascLen) ||
      !parseAsc(asc, ascLen, &adtsProfile_, &srIdx_, &chCfg_, &sbrPresent_)) {
    return fail("bad AAC config");
  }

  if (trak.stszLen < 12) {
    return fail("bad stsz");
  }
  uint32_t sampleSize = 0;
  uint32_t sampleCount = 0;
  if (!readBe32At(trak.stszBody + 4, &sampleSize) || !readBe32At(trak.stszBody + 8, &sampleCount)) {
    return fail("stsz read failed");
  }
  constSampleSize_ = sampleSize;
  sampleCount_ = sampleCount;
  if (sampleCount_ == 0) {
    return fail("zero samples");
  }
  if (constSampleSize_ == 0) {
    if (trak.stszLen < 12ull + static_cast<uint64_t>(sampleCount_) * 4ull) {
      return fail("stsz truncated");
    }
    stszTableOff_ = trak.stszBody + 12;
  } else {
    stszTableOff_ = 0;
  }

  if (trak.stscLen < 8) {
    return fail("bad stsc");
  }
  uint32_t stscCount = 0;
  if (!readBe32At(trak.stscBody + 4, &stscCount)) {
    return fail("stsc read failed");
  }
  if (stscCount == 0 || trak.stscLen < 8ull + static_cast<uint64_t>(stscCount) * 12ull) {
    return fail("stsc truncated");
  }
  if (stscCount > static_cast<uint32_t>(kMaxStsc)) {
    return fail("stsc too many");
  }
  stscCount_ = stscCount;
  for (uint32_t i = 0; i < stscCount_; ++i) {
    const uint64_t eoff = trak.stscBody + 8 + static_cast<uint64_t>(i) * 12ull;
    uint32_t first = 0;
    uint32_t spc = 0;
    if (!readBe32At(eoff, &first) || !readBe32At(eoff + 4, &spc)) {
      return fail("stsc entry fail");
    }
    stsc_[i].firstChunk = first;
    stsc_[i].samplesPerChunk = spc == 0 ? 1 : spc;
  }

  if (trak.co64Body && trak.co64Len >= 8) {
    co64_ = true;
    uint32_t n = 0;
    if (!readBe32At(trak.co64Body + 4, &n)) {
      return fail("co64 read failed");
    }
    if (n == 0 || trak.co64Len < 8ull + static_cast<uint64_t>(n) * 8ull) {
      return fail("co64 truncated");
    }
    chunkCount_ = n;
    stcoTableOff_ = trak.co64Body + 8;
  } else if (trak.stcoBody && trak.stcoLen >= 8) {
    co64_ = false;
    uint32_t n = 0;
    if (!readBe32At(trak.stcoBody + 4, &n)) {
      return fail("stco read failed");
    }
    if (n == 0 || trak.stcoLen < 8ull + static_cast<uint64_t>(n) * 4ull) {
      return fail("stco truncated");
    }
    chunkCount_ = n;
    stcoTableOff_ = trak.stcoBody + 8;
  } else {
    return fail("no stco/co64");
  }

  // Progress uses frame index (getPos/getSize), not byte estimates.
  totalAdts_ = sampleCount_;

  Serial.printf("M4A ok: %lu frames srIdx=%u ch=%u sbr=%d chunks=%lu heap=%u\n",
                static_cast<unsigned long>(sampleCount_), static_cast<unsigned>(srIdx_),
                static_cast<unsigned>(chCfg_), sbrPresent_ ? 1 : 0, static_cast<unsigned long>(chunkCount_),
                static_cast<unsigned>(ESP.getFreeHeap()));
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

uint32_t AudioFileSourceM4A::sampleSizeAt(uint32_t index) {
  if (constSampleSize_) {
    return constSampleSize_;
  }
  uint32_t sz = 0;
  if (!readBe32At(stszTableOff_ + static_cast<uint64_t>(index) * 4ull, &sz)) {
    return 0;
  }
  return sz;
}

uint32_t AudioFileSourceM4A::chunkOffset(uint32_t chunk1Based) {
  if (chunk1Based == 0 || chunk1Based > chunkCount_) {
    return 0;
  }
  const uint32_t i = chunk1Based - 1;
  if (co64_) {
    uint64_t off = 0;
    if (!readBe64At(stcoTableOff_ + static_cast<uint64_t>(i) * 8ull, &off)) {
      return 0;
    }
    return static_cast<uint32_t>(off);
  }
  uint32_t off = 0;
  if (!readBe32At(stcoTableOff_ + static_cast<uint64_t>(i) * 4ull, &off)) {
    return 0;
  }
  return off;
}

uint32_t AudioFileSourceM4A::samplesPerChunkFor(uint32_t chunk1Based) const {
  uint32_t spc = 1;
  for (uint32_t i = 0; i < stscCount_; ++i) {
    if (stsc_[i].firstChunk > chunk1Based) {
      break;
    }
    spc = stsc_[i].samplesPerChunk;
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
  const uint32_t frameLen = 7 + rawSize;
  frame_[0] = 0xff;
  frame_[1] = 0xf1;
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
