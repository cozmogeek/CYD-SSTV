#include "audio_in.hpp"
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
  Serial.println("serial ready — type f / s / x");

  WiFi.mode(WIFI_OFF);
  btStop();

  // Splash plays Robot 36 intro on the DAC alone. Start I2S ADC only after
  // that — leaving RX DMA unread during the ~2 s tone overflowed and rebooted.
  uiBegin();

  pipelineBegin();
  storageBegin();
  gpsBegin();
  audioBegin();

  xTaskCreatePinnedToCore(audioTask, "audio", 16384, nullptr, 5, nullptr, 0);
  xTaskCreatePinnedToCore(appTask, "app", 24576, nullptr, 2, nullptr, 1);

  Serial.printf("Heap %u  audio GPIO %d  GPS RX %d TX %d\n", static_cast<unsigned>(ESP.getFreeHeap()), kPinAudio,
                kPinGpsRx, kPinGpsTx);
  Serial.println("Serial: s settings, x stop, f next landscape map");
}

void loop() {
  // Keys are handled here so a slow display blit cannot starve serial.
  uiPollSerial();
  delay(10);
}
