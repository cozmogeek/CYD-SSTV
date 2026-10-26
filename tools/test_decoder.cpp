// Host-side check for the SSTV demodulator and decoder.
// Build: g++ -std=c++17 -O2 -I include -o tools/test_decoder.exe
//        tools/test_decoder.cpp src/sstv_demod.cpp src/sstv_decoder.cpp src/sstv_modes.cpp

#include "sstv_decoder.hpp"
#include "sstv_demod.hpp"
#include "sstv_modes.hpp"

#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

namespace {

int gFails = 0;

void check(bool ok, const char* what) {
  if (!ok) {
    std::printf("FAIL %s\n", what);
    gFails += 1;
  }
}

struct Line {
  int y = 0;
  int w = 0;
  int h = 0;
  std::vector<uint8_t> rgb;
};

std::vector<Line> gLines;
std::string gMode;
int gLocks = 0;
int gEnds = 0;

void onLock(const char* name, int, int, int, void*) {
  gMode = name ? name : "";
  gLocks += 1;
}

void onLine(int y, int w, int h, const uint8_t* rgb, void*) {
  Line line;
  line.y = y;
  line.w = w;
  line.h = h;
  line.rgb.assign(rgb, rgb + w * 3);
  gLines.push_back(std::move(line));
}

void onEnd(bool, void*) {
  gEnds += 1;
}

void resetCapture() {
  gLines.clear();
  gMode.clear();
  gLocks = 0;
  gEnds = 0;
}

void addTone(std::vector<float>& freq, float ms, float hz, float fs) {
  const uint32_t n = sstvSamplesForMs(ms, fs);
  freq.insert(freq.end(), n, hz);
}

void addVis(std::vector<float>& freq, uint8_t code, float fs, bool goodParity) {
  addTone(freq, 300.f, 1900.f, fs);
  addTone(freq, 10.f, 1200.f, fs);
  addTone(freq, 300.f, 1900.f, fs);
  addTone(freq, 30.f, 1200.f, fs);
  int ones = 0;
  for (int i = 0; i < 7; ++i) {
    const int bit = (code >> i) & 1;
    addTone(freq, 30.f, bit ? 1100.f : 1300.f, fs);
    ones += bit;
  }
  int parity = ones & 1;
  if (!goodParity) {
    parity ^= 1;
  }
  addTone(freq, 30.f, parity ? 1100.f : 1300.f, fs);
  addTone(freq, 30.f, 1200.f, fs);
}

void feedFreq(SstvDecoder& dec, const std::vector<float>& freq) {
  for (float hz : freq) {
    dec.feed(hz);
  }
}

SstvDecoder makeDecoder(float fs) {
  SstvDecoder dec;
  dec.setSampleRate(fs);
  dec.setCallbacks(onLock, onLine, onEnd, nullptr);
  dec.reset();
  return dec;
}

void expectChannel(const Line& line, int x0, int x1, int r, int g, int b, int tol, const char* what) {
  if (line.rgb.empty() || x1 > line.w) {
    check(false, what);
    return;
  }
  long sr = 0, sg = 0, sb = 0, n = 0;
  for (int x = x0; x < x1; ++x) {
    sr += line.rgb[x * 3 + 0];
    sg += line.rgb[x * 3 + 1];
    sb += line.rgb[x * 3 + 2];
    n += 1;
  }
  const int ar = static_cast<int>(sr / n);
  const int ag = static_cast<int>(sg / n);
  const int ab = static_cast<int>(sb / n);
  const bool ok = std::abs(ar - r) <= tol && std::abs(ag - g) <= tol && std::abs(ab - b) <= tol;
  if (!ok) {
    std::printf("FAIL %s got rgb %d %d %d, want %d %d %d (tol %d)\n", what, ar, ag, ab, r, g, b, tol);
    gFails += 1;
  }
}

float sumSeg(const SstvSegment* segs, int n) {
  float t = 0.f;
  for (int i = 0; i < n; ++i) {
    t += segs[i].ms;
  }
  return t;
}

void testModeTable() {
  const SstvMode* r36 = findSstvMode(8);
  check(r36 && std::string(r36->name) == "Robot 36", "robot36 vis");
  check(r36 && std::fabs(sumSeg(r36->line, r36->lineCount) - 150.f) < 0.02f, "robot36 even length");
  check(r36 && std::fabs(sumSeg(r36->odd, r36->oddCount) - 150.f) < 0.02f, "robot36 odd length");

  const SstvMode* r72 = findSstvMode(12);
  check(r72 && std::fabs(sumSeg(r72->line, r72->lineCount) - 300.f) < 0.02f, "robot72 length");

  const SstvMode* m1 = findSstvMode(44);
  check(m1 && std::fabs(sumSeg(m1->line, m1->lineCount) - 446.446f) < 0.05f, "martin1 length");

  const SstvMode* s1 = findSstvMode(60);
  check(s1 && s1->leadSyncMs == 9.f, "scottie lead sync");
  check(s1 && std::fabs(sumSeg(s1->line, s1->lineCount) - 428.22f) < 0.05f, "scottie1 length");

  const SstvMode* pd = findSstvMode(95);
  check(pd && pd->width == 640 && pd->height == 496, "pd120 geometry");
  check(pd && std::fabs(sumSeg(pd->line, pd->lineCount) - 508.48f) < 0.05f, "pd120 length");
  check(findSstvMode(99) == nullptr, "unknown vis");
}

void testRobot36Ideal() {
  const float fs = 22050.f;
  resetCapture();
  std::vector<float> freq;
  addVis(freq, 8, fs, true);
  auto line = [&](bool odd, float y, float chroma) {
    addTone(freq, 9.f, 1200.f, fs);
    addTone(freq, 3.f, 1500.f, fs);
    addTone(freq, 88.f, y, fs);
    addTone(freq, 4.5f, odd ? 2300.f : 1500.f, fs);
    addTone(freq, 1.5f, 1900.f, fs);
    addTone(freq, 44.f, chroma, fs);
  };
  line(false, 2300.f, 1900.f);
  line(true, 2300.f, 1900.f);
  line(false, 1500.f, 1900.f);
  line(true, 1500.f, 1900.f);
  addTone(freq, 20.f, 1200.f, fs);

  SstvDecoder dec = makeDecoder(fs);
  feedFreq(dec, freq);

  check(gLocks == 1 && gMode == "Robot 36", "robot36 locked");
  check(gLines.size() >= 4, "robot36 emitted four rows");
  if (gLines.size() >= 4) {
    check(gLines[0].y == 0 && gLines[1].y == 1 && gLines[2].y == 2 && gLines[3].y == 3, "robot36 row order");
    expectChannel(gLines[0], 40, 280, 255, 255, 255, 2, "robot36 white even");
    expectChannel(gLines[1], 40, 280, 255, 255, 255, 2, "robot36 white odd");
    expectChannel(gLines[2], 40, 280, 0, 0, 0, 2, "robot36 black even");
    expectChannel(gLines[3], 40, 280, 0, 0, 0, 2, "robot36 black odd");
  }
}

void testMartinAndScottie() {
  const float fs = 22050.f;
  {
    resetCapture();
    std::vector<float> freq;
    addVis(freq, 44, fs, true);
    addTone(freq, 4.862f, 1200.f, fs);
    addTone(freq, 0.572f, 1500.f, fs);
    addTone(freq, 146.432f, 2300.f, fs);
    addTone(freq, 0.572f, 1500.f, fs);
    addTone(freq, 146.432f, 1500.f, fs);
    addTone(freq, 0.572f, 1500.f, fs);
    addTone(freq, 146.432f, 1500.f, fs);
    addTone(freq, 0.572f, 1500.f, fs);
    SstvDecoder dec = makeDecoder(fs);
    feedFreq(dec, freq);
    check(gMode == "Martin 1" && !gLines.empty(), "martin1 locked a row");
    if (!gLines.empty()) {
      expectChannel(gLines[0], 40, 280, 0, 255, 0, 2, "martin1 green");
    }
  }
  {
    resetCapture();
    std::vector<float> freq;
    addVis(freq, 60, fs, true);
    addTone(freq, 9.f, 1200.f, fs);
    addTone(freq, 1.5f, 1500.f, fs);
    addTone(freq, 138.24f, 1500.f, fs);
    addTone(freq, 1.5f, 1500.f, fs);
    addTone(freq, 138.24f, 1500.f, fs);
    addTone(freq, 9.f, 1200.f, fs);
    addTone(freq, 1.5f, 1500.f, fs);
    addTone(freq, 138.24f, 2300.f, fs);
    SstvDecoder dec = makeDecoder(fs);
    feedFreq(dec, freq);
    check(gMode == "Scottie 1" && !gLines.empty(), "scottie1 locked a row");
    if (!gLines.empty()) {
      expectChannel(gLines[0], 40, 280, 255, 0, 0, 2, "scottie1 red");
    }
  }
}

void testRejectsBadHeader() {
  const float fs = 22050.f;
  resetCapture();
  std::vector<float> freq;
  addVis(freq, 8, fs, false);
  SstvDecoder dec = makeDecoder(fs);
  feedFreq(dec, freq);
  check(gLocks == 0 && gLines.empty(), "bad parity ignored");

  resetCapture();
  freq.clear();
  addVis(freq, 99, fs, true);
  dec.reset();
  feedFreq(dec, freq);
  check(gLocks == 0, "unknown vis ignored");
}

void testDemodTones() {
  SstvDemod dem;
  const float fs = 22050.f;
  const float tones[] = {1100.f, 1200.f, 1300.f, 1500.f, 1900.f, 2300.f};
  for (float tone : tones) {
    dem.reset(fs);
    double phase = 0.0;
    double acc = 0.0;
    int n = 0;
    const int total = static_cast<int>(fs);
    for (int i = 0; i < total; ++i) {
      phase += 2.0 * 3.14159265358979323846 * tone / fs;
      const float hz = dem.process(static_cast<float>(std::sin(phase)));
      if (i > total / 2) {
        acc += hz;
        n += 1;
      }
    }
    const double avg = acc / n;
    if (std::fabs(avg - tone) > 12.0) {
      std::printf("FAIL demod %.0f Hz measured %.1f\n", tone, avg);
      gFails += 1;
    }
  }
}

void renderSine(const std::vector<float>& freq, std::vector<float>& pcm, float fs) {
  double phase = 0.0;
  pcm.resize(freq.size());
  for (size_t i = 0; i < freq.size(); ++i) {
    phase += 2.0 * 3.14159265358979323846 * freq[i] / fs;
    pcm[i] = static_cast<float>(std::sin(phase));
  }
}

void testRobot36ThroughDemod() {
  const float fs = 22050.f;
  resetCapture();
  std::vector<float> freq;
  addVis(freq, 8, fs, true);
  addTone(freq, 9.f, 1200.f, fs);
  addTone(freq, 3.f, 1500.f, fs);
  addTone(freq, 88.f, 2300.f, fs);
  addTone(freq, 4.5f, 1500.f, fs);
  addTone(freq, 1.5f, 1900.f, fs);
  addTone(freq, 44.f, 1900.f, fs);
  addTone(freq, 9.f, 1200.f, fs);
  addTone(freq, 3.f, 1500.f, fs);
  addTone(freq, 88.f, 2300.f, fs);
  addTone(freq, 4.5f, 2300.f, fs);
  addTone(freq, 1.5f, 1900.f, fs);
  addTone(freq, 44.f, 1900.f, fs);

  std::vector<float> pcm;
  renderSine(freq, pcm, fs);
  SstvDemod dem;
  dem.reset(fs);
  SstvDecoder dec = makeDecoder(fs);
  for (float s : pcm) {
    dec.feed(dem.process(s));
  }
  check(gMode == "Robot 36" && gLines.size() >= 2, "demod path locked robot36");
  if (gLines.size() >= 2) {
    expectChannel(gLines[0], 60, 260, 255, 255, 255, 25, "demod white even");
    expectChannel(gLines[1], 60, 260, 255, 255, 255, 25, "demod white odd");
  }
}

}  // namespace

int main() {
  testModeTable();
  testRobot36Ideal();
  testMartinAndScottie();
  testRejectsBadHeader();
  testDemodTones();
  testRobot36ThroughDemod();
  if (gFails == 0) {
    std::printf("ok\n");
    return 0;
  }
  std::printf("%d failed\n", gFails);
  return 1;
}
