#include "sstv_demod.hpp"

#include <cmath>

void SstvDemod::designHighpass(Biquad& q, float fs, float fc, float Q) {
  const double w0 = 2.0 * 3.14159265358979323846 * fc / fs;
  const double alpha = std::sin(w0) / (2.0 * Q);
  const double cw = std::cos(w0);
  const double a0 = 1.0 + alpha;
  q.b0 = static_cast<float>(((1.0 + cw) / 2.0) / a0);
  q.b1 = static_cast<float>((-(1.0 + cw)) / a0);
  q.b2 = q.b0;
  q.a1 = static_cast<float>((-2.0 * cw) / a0);
  q.a2 = static_cast<float>((1.0 - alpha) / a0);
  q.clear();
}

void SstvDemod::designLowpass(Biquad& q, float fs, float fc, float Q) {
  const double w0 = 2.0 * 3.14159265358979323846 * fc / fs;
  const double alpha = std::sin(w0) / (2.0 * Q);
  const double cw = std::cos(w0);
  const double a0 = 1.0 + alpha;
  q.b0 = static_cast<float>(((1.0 - cw) / 2.0) / a0);
  q.b1 = static_cast<float>((1.0 - cw) / a0);
  q.b2 = q.b0;
  q.a1 = static_cast<float>((-2.0 * cw) / a0);
  q.a2 = static_cast<float>((1.0 - alpha) / a0);
  q.clear();
}

float SstvDemod::Biquad::process(float x) {
  const float y = b0 * x + b1 * x1 + b2 * x2 - a1 * y1 - a2 * y2;
  x2 = x1;
  x1 = x;
  y2 = y1;
  y1 = y;
  return y;
}

void SstvDemod::Biquad::clear() {
  x1 = x2 = y1 = y2 = 0.f;
}

void SstvDemod::reset(float sampleRate) {
  sampleRate_ = sampleRate > 1000.f ? sampleRate : 22050.f;
  dc_ = 0.f;
  prev_ = 0.f;
  env_ = 0.f;
  armed_ = false;
  haveCross_ = false;
  lastCross_ = 0;
  pos_ = 0;
  held_ = 0.f;
  // Pass the SSTV band (about 1100-2300 Hz) and reject hum / hiss.
  designHighpass(highpass_, sampleRate_, 700.f, 0.707f);
  designLowpass(lowpass_, sampleRate_, 3400.f, 0.707f);
}

float SstvDemod::process(float sample) {
  // One-pole DC blocker, then the band-limiting biquads.
  dc_ += 0.002f * (sample - dc_);
  float x = highpass_.process(sample - dc_);
  x = lowpass_.process(x);

  const float mag = x >= 0.f ? x : -x;
  env_ += 0.01f * (mag - env_);
  float hyst = env_ * 0.25f;
  if (hyst < 1.0e-4f) {
    hyst = 1.0e-4f;
  }

  if (x > hyst) {
    armed_ = true;
  }
  // Falling zero crossing, armed by a real positive peak so noise around
  // zero cannot retrigger. Period is measured between true zeros, so the
  // hysteresis does not bias the frequency.
  if (armed_ && prev_ > 0.f && x <= 0.f) {
    const float denom = prev_ - x;
    const float frac = denom != 0.f ? prev_ / denom : 0.f;
    const double cross = pos_ - 1.0 + static_cast<double>(frac);
    if (haveCross_) {
      const double period = cross - lastCross_;
      if (period > 1.0) {
        const float freq = static_cast<float>(static_cast<double>(sampleRate_) / period);
        if (freq >= 800.f && freq <= 3200.f) {
          held_ = freq;
        }
      }
    }
    lastCross_ = cross;
    haveCross_ = true;
    armed_ = false;
  }

  prev_ = x;
  pos_ += 1.0;
  return held_;
}
