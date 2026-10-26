#include "gps_clock.hpp"

#include "config.h"

#include <Arduino.h>
#include <TinyGPSPlus.h>

namespace {

TinyGPSPlus gGps;
HardwareSerial gPort(2);

}  // namespace

void gpsBegin() {
  pinMode(kPinGpsRx, INPUT_PULLUP);
  gPort.begin(kGpsBaud, SERIAL_8N1, kPinGpsRx, kPinGpsTx);
}

void gpsPoll() {
  int budget = 240;
  while (gPort.available() && budget-- > 0) {
    gGps.encode(gPort.read());
  }
}

bool gpsClock(int& year, int& month, int& day, int& hour, int& minute, int& second) {
  if (!gGps.date.isValid() || !gGps.time.isValid()) {
    return false;
  }
  if (gGps.date.year() < 2024 || gGps.time.age() > 10000 || gGps.date.age() > 10000) {
    return false;
  }
  year = gGps.date.year();
  month = gGps.date.month();
  day = gGps.date.day();
  hour = gGps.time.hour();
  minute = gGps.time.minute();
  second = gGps.time.second();
  return month >= 1 && month <= 12 && day >= 1 && day <= 31;
}

uint32_t gpsChars() {
  return gGps.charsProcessed();
}
