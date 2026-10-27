#pragma once

#include "config.h"

#include <stdint.h>

struct AudioLevels {
  float peak;  // instantaneous envelope (fast)
  float hold;  // max peak over the last ~3 seconds
  float rms;
  bool clip;
};

void audioBegin();
void audioTask(void* arg);

AudioLevels audioLevels();
void audioCopyScope(int16_t* minOut, int16_t* maxOut);

// Live speaker monitor (GPIO 26 / onboard amp). volumePct 0–100.
// Only feed the DAC while enabled; otherwise holds mid-scale silence.
void audioSetMonitor(bool enabled, int volumePct);

// Blocking Robot 36 VIS lead-in on the SPEAK amp (for splash). volumePct 0–100.
void audioPlayRobot36Intro(int volumePct);
