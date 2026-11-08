#include "battery.hpp"

#include "config.h"

#include <Arduino.h>

#if defined(BOARD_HASYOND35)

namespace {

constexpr int kPin = kPinBatteryAdc;
// Manual: BAT through equal divider → ADC sees Vbat/2; multiply back by 2.
constexpr float kDivider = 2.f;

// Single-cell LiPo / Li-ion pillow resting curve (V → %). Not linear — most
// capacity sits in the mid-3.7s; the top and bottom fall off quickly.
struct Knot {
  float v;
  int pct;
};
constexpr Knot kCurve[] = {
    {4.20f, 100}, {4.15f, 95}, {4.11f, 90}, {4.08f, 85}, {4.02f, 80},
    {3.98f, 75},  {3.95f, 70}, {3.91f, 65}, {3.87f, 60}, {3.85f, 55},
    {3.84f, 50},  {3.82f, 45}, {3.80f, 40}, {3.79f, 35}, {3.77f, 30},
    {3.75f, 25},  {3.73f, 20}, {3.71f, 15}, {3.69f, 10}, {3.61f, 5},
    {3.50f, 2},   {3.40f, 0},
};
constexpr int kCurveN = static_cast<int>(sizeof(kCurve) / sizeof(kCurve[0]));

float gVolts = 0.f;
float gPctSmooth = 0.f;
int gPct = 0;  // displayed — hysteresis so the icon doesn't chatter
bool gHave = false;
uint32_t gAt = 0;

int voltsToPercent(float v) {
  if (v >= kCurve[0].v) {
    return 100;
  }
  if (v <= kCurve[kCurveN - 1].v) {
    return 0;
  }
  for (int i = 0; i < kCurveN - 1; ++i) {
    if (v <= kCurve[i].v && v >= kCurve[i + 1].v) {
      const float span = kCurve[i].v - kCurve[i + 1].v;
      const float t = span > 1e-4f ? (kCurve[i].v - v) / span : 0.f;
      const float pct = kCurve[i].pct + t * (kCurve[i + 1].pct - kCurve[i].pct);
      int out = static_cast<int>(pct + 0.5f);
      if (out < 0) {
        out = 0;
      }
      if (out > 100) {
        out = 100;
      }
      return out;
    }
  }
  return 0;
}

float readRawVolts() {
  // Average — GPIO8 is DC but shares board noise with the codec/SD.
  uint32_t sumMv = 0;
  constexpr int kN = 16;
  for (int i = 0; i < kN; ++i) {
    sumMv += static_cast<uint32_t>(analogReadMilliVolts(kPin));
  }
  const float adcV = (sumMv / static_cast<float>(kN)) / 1000.f;
  return adcV * kDivider;
}

}  // namespace

void batteryBegin() {
  pinMode(kPin, INPUT);
  analogSetPinAttenuation(kPin, ADC_11db);
  analogReadResolution(12);
  // Prime so the first idle paint has a value.
  gVolts = readRawVolts();
  gPctSmooth = static_cast<float>(voltsToPercent(gVolts));
  gPct = static_cast<int>(gPctSmooth + 0.5f);
  gHave = gVolts > 2.5f;  // no cell / open sense reads near 0
  gAt = millis();
  Serial.printf("BAT %.2fV %d%% %s\n", gVolts, gPct, gHave ? "ok" : "absent");
}

void batteryPoll() {
  const uint32_t now = millis();
  // LiPo mid-curve is flat — ADC noise maps to big % swings if we update often.
  if (gAt != 0 && static_cast<uint32_t>(now - gAt) < 2500u) {
    return;
  }
  gAt = now;
  const float v = readRawVolts();
  if (!gHave) {
    gVolts = v;
  } else {
    gVolts = gVolts * 0.92f + v * 0.08f;
  }
  gHave = gVolts > 2.5f;
  if (!gHave) {
    return;
  }
  const float target = static_cast<float>(voltsToPercent(gVolts));
  gPctSmooth = gPctSmooth * 0.80f + target * 0.20f;
  const int rounded = static_cast<int>(gPctSmooth + 0.5f);
  // Only move the displayed % when the estimate drifts by ≥2 points.
  if (rounded - gPct >= 2 || gPct - rounded >= 2) {
    gPct = rounded;
  }
}

bool batteryAvailable() {
  return gHave;
}

float batteryVolts() {
  return gHave ? gVolts : 0.f;
}

int batteryPercent() {
  return gHave ? gPct : 0;
}

#else

void batteryBegin() {}
void batteryPoll() {}
bool batteryAvailable() {
  return false;
}
float batteryVolts() {
  return 0.f;
}
int batteryPercent() {
  return 0;
}

#endif
