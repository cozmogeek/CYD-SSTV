#pragma once

#include "config.h"

#include <stdint.h>

struct AudioLevels {
  float peak;  // instantaneous envelope (fast)
  float hold;  // max peak over the last ~3 seconds
  float rms;
  bool clip;
};

enum class AudioInput : uint8_t {
  Mic = 0,   // onboard MEMS (Hosyond); not available on CYD
  Line = 1,  // radio line-in
};

void audioBegin();
void audioTask(void* arg);
// After offline forces the decoder back to the board nominal rate, clear the
// one-shot flag so live can re-apply the measured ADC Fs.
void audioInvalidateRateCal();

AudioLevels audioLevels();
void audioCopyScope(int16_t* minOut, int16_t* maxOut);

// Live speaker monitor. volumePct 0–100.
// On Hosyond, monitor is forced off while input is Mic (feedback).
void audioSetMonitor(bool enabled, int volumePct);

// Capture source. Default Mic on Hosyond, Line on CYD.
void audioSetInput(AudioInput input);
AudioInput audioGetInput();
bool audioInputHasMic();   // false on CYD
bool audioInputHasLine();  // false on Hosyond (GPIO8 is battery sense)

// Standby: power down mic ADC/PGA (Hosyond) so live capture draws less.
// I2S keeps running so the codec stays stable; decoder is gated separately.
void audioSetCaptureEnabled(bool enabled);
bool audioCaptureEnabled();

// Blocking Robot 36 VIS lead-in on the speaker (splash). volumePct 0–100.
void audioPlayRobot36Intro(int volumePct);
