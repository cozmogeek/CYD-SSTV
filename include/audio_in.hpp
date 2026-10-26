#pragma once

#include "config.h"

#include <stdint.h>

struct AudioLevels {
  float peak;  // 0 = silence, 1 = full scale before clipping
  float rms;
  bool clip;
};

void audioBegin();
void audioTask(void* arg);

AudioLevels audioLevels();
void audioCopyScope(int16_t* minOut, int16_t* maxOut);
