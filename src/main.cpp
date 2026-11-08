#include "audio_in.hpp"
#include "battery.hpp"
#include "config.h"
#include "gps_clock.hpp"
#include "pipeline.hpp"
#include "storage.hpp"
#include "ui.hpp"

#include <Arduino.h>
#include <WiFi.h>

void appTask(void*) {
  for (;;) {
    uiLoop();
    vTaskDelay(pdMS_TO_TICKS(20));
  }
}

void setup() {
  Serial.begin(115200);
  Serial.setDebugOutput(false);
  delay(500);
  Serial.println();
  Serial.println("CYD-SSTV");
  // Bump when diagnosing "did flash take?" — also drawn on splash.
  Serial.println("FW hosyond-2026-11-07c  mute kills PA");
  Serial.println("serial ready — type f / s / x");

  WiFi.mode(WIFI_OFF);
  btStop();

  pipelineBegin();
  storageBegin();
  gpsBegin();
#if defined(BOARD_HASYOND35)
  // Codec I2S must be up before splash tones (no classic DAC).
  audioBegin();
  batteryBegin();
  uiBegin();
#else
  // Splash plays Robot 36 intro on the DAC alone. Start I2S ADC only after
  // that — leaving RX DMA unread during the ~2 s tone overflowed and rebooted.
  uiBegin();
  audioBegin();
#endif

  xTaskCreatePinnedToCore(audioTask, "audio", 16384, nullptr, 5, nullptr, 0);
  // Soft-rotate present + UI used to overflow ~24K under rapid taps.
  xTaskCreatePinnedToCore(appTask, "app", 40960, nullptr, 2, nullptr, 1);

#if defined(BOARD_HASYOND35)
  Serial.printf("Heap %u  PSRAM %u  GPS RX %d TX %d\n", static_cast<unsigned>(ESP.getFreeHeap()),
                static_cast<unsigned>(ESP.getFreePsram()), kPinGpsRx, kPinGpsTx);
#else
  Serial.printf("Heap %u  audio GPIO %d  GPS RX %d TX %d\n", static_cast<unsigned>(ESP.getFreeHeap()), kPinAudio,
                kPinGpsRx, kPinGpsTx);
#endif
  Serial.println("Serial: s settings, x stop, f next landscape map");
}

void loop() {
  // Keys are handled here so a slow display blit cannot starve serial.
  uiPollSerial();
  delay(10);
}
