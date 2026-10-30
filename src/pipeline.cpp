#include "pipeline.hpp"

#include "config.h"
#include "sstv_decoder.hpp"

#include <Arduino.h>

#include <cstring>

namespace {

SstvDecoder gDecoder;
QueueHandle_t gQueue = nullptr;
volatile bool gLive = true;
PipeEvent gSlot;

void copyName(char* dst, const char* src) {
  if (!src) {
    dst[0] = 0;
    return;
  }
  std::strncpy(dst, src, sizeof(gSlot.name) - 1);
  dst[sizeof(gSlot.name) - 1] = 0;
}

void sendEvent() {
  if (!gQueue) {
    return;
  }
  if (xQueueSend(gQueue, &gSlot, 0) == pdTRUE) {
    return;
  }
  PipeEvent drop;
  xQueueReceive(gQueue, &drop, 0);
  xQueueSend(gQueue, &gSlot, 0);
}

void onLock(const char* name, int vis, int width, int height, void*) {
  std::memset(&gSlot, 0, sizeof(gSlot));
  gSlot.kind = PipeKind::Lock;
  gSlot.vis = static_cast<uint8_t>(vis);
  gSlot.width = static_cast<uint16_t>(width);
  gSlot.height = static_cast<uint16_t>(height);
  copyName(gSlot.name, name);
  sendEvent();
}

void onLine(int y, int width, int height, const uint8_t* rgb, void*) {
  std::memset(&gSlot, 0, sizeof(gSlot));
  gSlot.kind = PipeKind::Line;
  gSlot.y = static_cast<uint16_t>(y);
  gSlot.width = static_cast<uint16_t>(width);
  gSlot.height = static_cast<uint16_t>(height);
  const size_t n = static_cast<size_t>(width) * 3;
  if (rgb && n <= sizeof(gSlot.rgb)) {
    std::memcpy(gSlot.rgb, rgb, n);
  }
  sendEvent();
}

void onEnd(bool stopped, void*) {
  std::memset(&gSlot, 0, sizeof(gSlot));
  gSlot.kind = PipeKind::End;
  gSlot.stopped = stopped;
  sendEvent();
}

}  // namespace

void pipelineBegin() {
  gDecoder.setSampleRate(sstvSampleRateHz());
  gDecoder.setCallbacks(onLock, onLine, onEnd, nullptr);
  gDecoder.reset();
  if (!gQueue) {
    // Offline decode can emit several lines per UI tick; keep enough depth
    // so the BMP and the screen see the same rows.
    gQueue = xQueueCreate(24, sizeof(PipeEvent));
  }
  gLive = true;
}

SstvDecoder& pipelineDecoder() {
  return gDecoder;
}

void pipelineSetLive(bool live) {
  gLive = live;
}

bool pipelineLive() {
  return gLive;
}

void pipelineRequestStop() {
  gDecoder.requestStop();
}

bool pipelinePoll(PipeEvent& event) {
  if (!gQueue) {
    return false;
  }
  return xQueueReceive(gQueue, &event, 0) == pdTRUE;
}
