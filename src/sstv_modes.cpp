#include "sstv_modes.hpp"

// Times follow the Dayton SSTV specification (Robot, Martin, Scottie, Wrasse)
// and the slowrx / MMSSTV PD-mode timings. Robot 36 is the mode these
// durations are built around: 320 x 240, exactly the CYD panel.

namespace {

constexpr SstvSegment kRobot36Even[] = {
    {SstvSeg::Sync, 9.f}, {SstvSeg::Gap, 3.f},  {SstvSeg::Y, 88.f},
    {SstvSeg::Gap, 4.5f}, {SstvSeg::Gap, 1.5f}, {SstvSeg::RY, 44.f},
};
constexpr SstvSegment kRobot36Odd[] = {
    {SstvSeg::Sync, 9.f}, {SstvSeg::Gap, 3.f},  {SstvSeg::Y, 88.f},
    {SstvSeg::Gap, 4.5f}, {SstvSeg::Gap, 1.5f}, {SstvSeg::BY, 44.f},
};

// Y 138 ms, R-Y 69 ms, B-Y 69 ms. Separators are 4.5 + 1.5 ms.
constexpr SstvSegment kRobot72[] = {
    {SstvSeg::Sync, 9.f}, {SstvSeg::Gap, 3.f},   {SstvSeg::Y, 138.f},
    {SstvSeg::Gap, 4.5f}, {SstvSeg::Gap, 1.5f},  {SstvSeg::RY, 69.f},
    {SstvSeg::Gap, 4.5f}, {SstvSeg::Gap, 1.5f},  {SstvSeg::BY, 69.f},
};

constexpr SstvSegment kRobotBw[] = {
    {SstvSeg::Sync, 7.f},
    {SstvSeg::Y, 93.f},
};

constexpr SstvSegment kMartin1[] = {
    {SstvSeg::Sync, 4.862f}, {SstvSeg::Gap, 0.572f}, {SstvSeg::G, 146.432f},
    {SstvSeg::Gap, 0.572f},  {SstvSeg::B, 146.432f}, {SstvSeg::Gap, 0.572f},
    {SstvSeg::R, 146.432f},  {SstvSeg::Gap, 0.572f},
};
constexpr SstvSegment kMartin2[] = {
    {SstvSeg::Sync, 4.862f}, {SstvSeg::Gap, 0.572f}, {SstvSeg::G, 73.216f},
    {SstvSeg::Gap, 0.572f},  {SstvSeg::B, 73.216f},  {SstvSeg::Gap, 0.572f},
    {SstvSeg::R, 73.216f},   {SstvSeg::Gap, 0.572f},
};

// Scottie puts sync between blue and red. A 9 ms lead sync is sent once
// before the first line (leadSyncMs on the mode).
constexpr SstvSegment kScottie1[] = {
    {SstvSeg::Gap, 1.5f}, {SstvSeg::G, 138.24f}, {SstvSeg::Gap, 1.5f}, {SstvSeg::B, 138.24f},
    {SstvSeg::Sync, 9.f}, {SstvSeg::Gap, 1.5f},  {SstvSeg::R, 138.24f},
};
constexpr SstvSegment kScottie2[] = {
    {SstvSeg::Gap, 1.5f}, {SstvSeg::G, 88.064f}, {SstvSeg::Gap, 1.5f}, {SstvSeg::B, 88.064f},
    {SstvSeg::Sync, 9.f}, {SstvSeg::Gap, 1.5f},  {SstvSeg::R, 88.064f},
};
constexpr SstvSegment kScottieDx[] = {
    {SstvSeg::Gap, 1.5f}, {SstvSeg::G, 345.6f}, {SstvSeg::Gap, 1.5f}, {SstvSeg::B, 345.6f},
    {SstvSeg::Sync, 9.f}, {SstvSeg::Gap, 1.5f}, {SstvSeg::R, 345.6f},
};

constexpr SstvSegment kWrasse180[] = {
    {SstvSeg::Sync, 5.5225f},
    {SstvSeg::Gap, 0.5f},
    {SstvSeg::R, 235.f},
    {SstvSeg::G, 235.f},
    {SstvSeg::B, 235.f},
};
constexpr SstvSegment kWrasse120[] = {
    {SstvSeg::Sync, 5.5225f},
    {SstvSeg::Gap, 0.5f},
    {SstvSeg::R, 156.4925f},
    {SstvSeg::G, 156.4925f},
    {SstvSeg::B, 156.4925f},
};

// PD radio line: sync, porch, Y of even row, averaged R-Y, averaged B-Y, Y of odd row.
constexpr SstvSegment kPd120[] = {
    {SstvSeg::Sync, 20.f}, {SstvSeg::Gap, 2.08f}, {SstvSeg::Y0, 121.6f},
    {SstvSeg::RY, 121.6f}, {SstvSeg::BY, 121.6f}, {SstvSeg::Y1, 121.6f},
};
constexpr SstvSegment kPd180[] = {
    {SstvSeg::Sync, 20.f},  {SstvSeg::Gap, 2.08f}, {SstvSeg::Y0, 183.04f},
    {SstvSeg::RY, 183.04f}, {SstvSeg::BY, 183.04f}, {SstvSeg::Y1, 183.04f},
};
constexpr SstvSegment kPd240[] = {
    {SstvSeg::Sync, 20.f},  {SstvSeg::Gap, 2.08f}, {SstvSeg::Y0, 244.48f},
    {SstvSeg::RY, 244.48f}, {SstvSeg::BY, 244.48f}, {SstvSeg::Y1, 244.48f},
};

template <typename T, int N>
constexpr uint8_t nOf(const T (&)[N]) {
  return static_cast<uint8_t>(N);
}

const SstvMode kModes[] = {
    {8, "Robot 36", 320, 240, SstvLayout::Robot36, 0.f, kRobot36Even, nOf(kRobot36Even), kRobot36Odd,
     nOf(kRobot36Odd)},
    {12, "Robot 72", 320, 240, SstvLayout::Robot72, 0.f, kRobot72, nOf(kRobot72), nullptr, 0},
    {10, "Robot 24", 320, 240, SstvLayout::Mono, 0.f, kRobotBw, nOf(kRobotBw), nullptr, 0},
    {6, "Robot 12", 320, 120, SstvLayout::Mono, 0.f, kRobotBw, nOf(kRobotBw), nullptr, 0},
    {44, "Martin 1", 320, 256, SstvLayout::Rgb, 0.f, kMartin1, nOf(kMartin1), nullptr, 0},
    {40, "Martin 2", 320, 256, SstvLayout::Rgb, 0.f, kMartin2, nOf(kMartin2), nullptr, 0},
    {60, "Scottie 1", 320, 256, SstvLayout::Rgb, 9.f, kScottie1, nOf(kScottie1), nullptr, 0},
    {56, "Scottie 2", 320, 256, SstvLayout::Rgb, 9.f, kScottie2, nOf(kScottie2), nullptr, 0},
    {76, "Scottie DX", 320, 256, SstvLayout::Rgb, 9.f, kScottieDx, nOf(kScottieDx), nullptr, 0},
    {55, "Wrasse 180", 320, 256, SstvLayout::Rgb, 0.f, kWrasse180, nOf(kWrasse180), nullptr, 0},
    {63, "Wrasse 120", 320, 256, SstvLayout::Rgb, 0.f, kWrasse120, nOf(kWrasse120), nullptr, 0},
    {95, "PD-120", 640, 496, SstvLayout::Pd, 0.f, kPd120, nOf(kPd120), nullptr, 0},
    {96, "PD-180", 640, 496, SstvLayout::Pd, 0.f, kPd180, nOf(kPd180), nullptr, 0},
    {97, "PD-240", 640, 496, SstvLayout::Pd, 0.f, kPd240, nOf(kPd240), nullptr, 0},
};

}  // namespace

const SstvMode* findSstvMode(uint8_t vis) {
  for (const SstvMode& mode : kModes) {
    if (mode.vis == vis) {
      return &mode;
    }
  }
  return nullptr;
}

const SstvMode* sstvModeTable(int* count) {
  if (count) {
    *count = static_cast<int>(sizeof(kModes) / sizeof(kModes[0]));
  }
  return kModes;
}
