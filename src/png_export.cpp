#include "png_export.hpp"

#include "sstv_fs.hpp"

#include <cstdio>
#include <cstring>

// Filter-None rows in zlib *stored* blocks — no deflate window, ~2KB scratch.
// Length is known up-front (no SD seek/patch), which some cards mishandle.

namespace {

File gOut;

void put8(uint8_t v) { gOut.write(v); }

void put32be(uint32_t v) {
  put8(static_cast<uint8_t>(v >> 24));
  put8(static_cast<uint8_t>(v >> 16));
  put8(static_cast<uint8_t>(v >> 8));
  put8(static_cast<uint8_t>(v));
}

uint32_t adler32Update(uint32_t adler, const uint8_t* data, size_t len) {
  uint32_t s1 = adler & 0xffffu;
  uint32_t s2 = (adler >> 16) & 0xffffu;
  for (size_t i = 0; i < len; ++i) {
    s1 = (s1 + data[i]) % 65521u;
    s2 = (s2 + s1) % 65521u;
  }
  return (s2 << 16) | s1;
}

void crcFeed(uint32_t& crc, uint8_t b) {
  crc ^= b;
  for (int bit = 0; bit < 8; ++bit) {
    const uint32_t mask = static_cast<uint32_t>(-(static_cast<int32_t>(crc & 1u)));
    crc = (crc >> 1) ^ (0xEDB88320u & mask);
  }
}

void writeChunk(const char type[4], const uint8_t* data, uint32_t len) {
  put32be(len);
  uint8_t typeb[4] = {static_cast<uint8_t>(type[0]), static_cast<uint8_t>(type[1]),
                       static_cast<uint8_t>(type[2]), static_cast<uint8_t>(type[3])};
  gOut.write(typeb, 4);
  if (len && data) {
    gOut.write(data, len);
  }
  uint32_t crc = ~0u;
  for (int i = 0; i < 4; ++i) {
    crcFeed(crc, typeb[i]);
  }
  if (len && data) {
    for (uint32_t i = 0; i < len; ++i) {
      crcFeed(crc, data[i]);
    }
  }
  put32be(~crc);
}

bool swapExt(char* out, size_t outLen, const char* path, const char* fromExt, const char* toExt) {
  if (!path || !out || !fromExt || !toExt) {
    return false;
  }
  const size_t n = std::strlen(path);
  const size_t fromLen = std::strlen(fromExt);
  const size_t toLen = std::strlen(toExt);
  if (n < fromLen || n - fromLen + toLen + 1 > outLen) {
    return false;
  }
  if (strcasecmp(path + n - fromLen, fromExt) != 0) {
    return false;
  }
  std::memcpy(out, path, n - fromLen);
  std::memcpy(out + n - fromLen, toExt, toLen + 1);
  return true;
}

bool bmpToPngPath(char* out, size_t outLen, const char* bmpPath) {
  return swapExt(out, outLen, bmpPath, ".bmp", ".png");
}

}  // namespace

bool savePngAlongsideBmp(const char* bmpPath) {
  char pngPath[80];
  if (!bmpToPngPath(pngPath, sizeof(pngPath), bmpPath)) {
    return false;
  }

  File in = sstvFs().open(bmpPath, FILE_READ);
  if (!in) {
    return false;
  }
  uint8_t hdr[54];
  if (in.read(hdr, 54) != 54 || hdr[0] != 'B' || hdr[1] != 'M') {
    in.close();
    return false;
  }
  const uint32_t dataOff =
      static_cast<uint32_t>(hdr[10] | (hdr[11] << 8) | (hdr[12] << 16) | (hdr[13] << 24));
  const int32_t width =
      static_cast<int32_t>(hdr[18] | (hdr[19] << 8) | (hdr[20] << 16) | (hdr[21] << 24));
  int32_t heightSigned =
      static_cast<int32_t>(hdr[22] | (hdr[23] << 8) | (hdr[24] << 16) | (hdr[25] << 24));
  const uint16_t bpp = static_cast<uint16_t>(hdr[28] | (hdr[29] << 8));
  if (width < 1 || width > 640 || bpp != 24) {
    in.close();
    return false;
  }
  const bool topDown = heightSigned < 0;
  const int height = heightSigned < 0 ? -heightSigned : heightSigned;
  if (height < 1 || height > 640) {
    in.close();
    return false;
  }
  const uint32_t stride = (static_cast<uint32_t>(width) * 3u + 3u) & ~3u;
  const uint32_t rowRaw = 1u + static_cast<uint32_t>(width) * 3u;  // filter + RGB

  static uint8_t rowBgr[2048];
  static uint8_t rowFilt[1 + 640 * 3];
  if (stride > sizeof(rowBgr) || rowRaw > sizeof(rowFilt)) {
    in.close();
    return false;
  }

  if (sstvFs().exists(pngPath)) {
    sstvFs().remove(pngPath);
  }
  gOut = sstvFs().open(pngPath, FILE_WRITE);
  if (!gOut) {
    in.close();
    return false;
  }

  static const uint8_t sig[8] = {137, 80, 78, 71, 13, 10, 26, 10};
  gOut.write(sig, 8);

  uint8_t ihdr[13];
  ihdr[0] = static_cast<uint8_t>(width >> 24);
  ihdr[1] = static_cast<uint8_t>(width >> 16);
  ihdr[2] = static_cast<uint8_t>(width >> 8);
  ihdr[3] = static_cast<uint8_t>(width);
  ihdr[4] = static_cast<uint8_t>(height >> 24);
  ihdr[5] = static_cast<uint8_t>(height >> 16);
  ihdr[6] = static_cast<uint8_t>(height >> 8);
  ihdr[7] = static_cast<uint8_t>(height);
  ihdr[8] = 8;
  ihdr[9] = 2;
  ihdr[10] = 0;
  ihdr[11] = 0;
  ihdr[12] = 0;
  writeChunk("IHDR", ihdr, 13);

  // zlib hdr (2) + per-row stored block (5 + rowRaw) + adler (4)
  const uint32_t idatLen = 2u + static_cast<uint32_t>(height) * (5u + rowRaw) + 4u;
  put32be(idatLen);
  static const uint8_t idatType[4] = {'I', 'D', 'A', 'T'};
  gOut.write(idatType, 4);
  uint32_t idatCrc = ~0u;
  for (int i = 0; i < 4; ++i) {
    crcFeed(idatCrc, idatType[i]);
  }
  auto writeCrc = [&](const uint8_t* p, size_t n) {
    for (size_t i = 0; i < n; ++i) {
      crcFeed(idatCrc, p[i]);
    }
    gOut.write(p, n);
  };

  const uint8_t zhdr[2] = {0x78, 0x01};  // CMF/FLG, FCHECK ok
  writeCrc(zhdr, 2);

  uint32_t adler = 1;
  for (int y = 0; y < height; ++y) {
    const int srcY = topDown ? y : (height - 1 - y);
    if (!in.seek(dataOff + static_cast<uint32_t>(srcY) * stride) ||
        in.read(rowBgr, stride) != static_cast<int>(stride)) {
      gOut.close();
      in.close();
      sstvFs().remove(pngPath);
      return false;
    }
    rowFilt[0] = 0;
    for (int x = 0; x < width; ++x) {
      rowFilt[1 + x * 3 + 0] = rowBgr[x * 3 + 2];
      rowFilt[1 + x * 3 + 1] = rowBgr[x * 3 + 1];
      rowFilt[1 + x * 3 + 2] = rowBgr[x * 3 + 0];
    }
    adler = adler32Update(adler, rowFilt, rowRaw);

    const bool last = (y == height - 1);
    uint8_t blk[5];
    blk[0] = last ? 0x01 : 0x00;
    blk[1] = static_cast<uint8_t>(rowRaw);
    blk[2] = static_cast<uint8_t>(rowRaw >> 8);
    const uint16_t nlen = static_cast<uint16_t>(~rowRaw);
    blk[3] = static_cast<uint8_t>(nlen);
    blk[4] = static_cast<uint8_t>(nlen >> 8);
    writeCrc(blk, 5);
    writeCrc(rowFilt, rowRaw);
  }

  uint8_t adlerBe[4] = {static_cast<uint8_t>(adler >> 24), static_cast<uint8_t>(adler >> 16),
                        static_cast<uint8_t>(adler >> 8), static_cast<uint8_t>(adler)};
  writeCrc(adlerBe, 4);
  put32be(~idatCrc);

  writeChunk("IEND", nullptr, 0);
  gOut.flush();
  gOut.close();
  in.close();
  Serial.printf("Saved %s\n", pngPath);
  return true;
}

void deleteCompanionPng(const char* bmpPath) {
  char pngPath[80];
  if (!bmpToPngPath(pngPath, sizeof(pngPath), bmpPath)) {
    return;
  }
  if (sstvFs().exists(pngPath)) {
    sstvFs().remove(pngPath);
  }
}

bool pngSiblingBmpPath(char* out, size_t outLen, const char* pngPath) {
  return swapExt(out, outLen, pngPath, ".png", ".bmp");
}
