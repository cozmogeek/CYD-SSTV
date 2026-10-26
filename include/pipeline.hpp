#pragma once

#include "sstv_modes.hpp"

#include <stdint.h>

// Events the audio task (or the offline reader) posts for the UI task.
// The RGB buffer is only valid for Line events, and only `width` pixels of it.

enum class PipeKind : uint8_t { Lock = 1, Line = 2, End = 3 };

struct PipeEvent {
  PipeKind kind;
  bool stopped;
  uint8_t vis;
  uint16_t y;
  uint16_t width;
  uint16_t height;
  char name[16];
  uint8_t rgb[kSstvMaxWidth * 3];
};

class SstvDecoder;

void pipelineBegin();
SstvDecoder& pipelineDecoder();

// Live audio feeds the decoder only while this is true.
void pipelineSetLive(bool live);
bool pipelineLive();

void pipelineRequestStop();
bool pipelinePoll(PipeEvent& event);
