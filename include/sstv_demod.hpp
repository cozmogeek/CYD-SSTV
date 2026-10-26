#pragma once

// Instantaneous-frequency demodulator for an SSTV baseband tone.
// A VIS / scan line is a single sine whose frequency is the pixel value,
// so a hysteresis-armed zero-crossing measurement is the right tool:
// it updates every cycle and does not smear a 0.3 ms pixel the way a
// long FFT window would.

class SstvDemod {
 public:
  void reset(float sampleRate);
  // One normalized sample, roughly -1..1. Returns the held frequency in Hz
  // (0 until the first valid period).
  float process(float sample);

 private:
  struct Biquad {
    float b0 = 0, b1 = 0, b2 = 0, a1 = 0, a2 = 0;
    float x1 = 0, x2 = 0, y1 = 0, y2 = 0;
    float process(float x);
    void clear();
  };

  static void designHighpass(Biquad& q, float fs, float fc, float Q);
  static void designLowpass(Biquad& q, float fs, float fc, float Q);

  float sampleRate_ = 22050.f;
  float dc_ = 0.f;
  Biquad highpass_{};
  Biquad lowpass_{};
  float prev_ = 0.f;
  float env_ = 0.f;
  bool armed_ = false;
  bool haveCross_ = false;
  double lastCross_ = 0;
  double pos_ = 0;
  float held_ = 0.f;
};
