#pragma once

#include <stdint.h>

// One timed slice of an SSTV scan line. Times are milliseconds.
enum class SstvSeg : uint8_t {
  Sync,  // 1200 Hz line sync. The decoder re-locks on the falling edge.
  Gap,   // porch or separator; not sampled
  Y,     // luminance, or the only channel of a black-and-white mode
  Y0,    // PD: luminance of the even image line
  Y1,    // PD: luminance of the odd image line
  RY,    // R-Y  (Cr)
  BY,    // B-Y  (Cb)
  R,
  G,
  B,
};

struct SstvSegment {
  SstvSeg kind;
  float ms;
};

enum class SstvLayout : uint8_t {
  Rgb,      // one image row: R, G, B in the order the segments list them
  Mono,     // one image row of luminance
  Robot36,  // even row is Y + R-Y, odd row is Y + B-Y; both rows share chroma
  Robot72,  // every row carries Y, R-Y and B-Y
  Pd,       // one radio line carries Y0, shared chroma, then Y1
};

struct SstvMode {
  uint8_t vis;  // 7-bit code, parity checked separately
  const char* name;
  uint16_t width;
  uint16_t height;
  SstvLayout layout;
  float leadSyncMs;  // Scottie sends 9 ms of sync before the first line
  const SstvSegment* line;
  uint8_t lineCount;
  const SstvSegment* odd;  // Robot 36 only; null uses `line` for every row
  uint8_t oddCount;
};

// Widest mode we store a scan line for (PD-120 / PD-180 / PD-240).
static constexpr int kSstvMaxWidth = 640;

const SstvMode* findSstvMode(uint8_t vis);
const SstvMode* sstvModeTable(int* count);

// Samples covered by a millisecond duration at fs, rounded to nearest.
inline uint32_t sstvSamplesForMs(float ms, float sampleRate) {
  if (ms <= 0.f) {
    return 1;
  }
  const double n = static_cast<double>(ms) * static_cast<double>(sampleRate) / 1000.0;
  uint32_t samples = static_cast<uint32_t>(n + 0.5);
  return samples < 1 ? 1 : samples;
}
