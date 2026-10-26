#include "gps_clock.hpp"

#include "config.h"

#include <Arduino.h>
#include <TinyGPSPlus.h>

namespace {

// ATGM336H on CYD CN1 (UART, not I2C):
//   GPS TX → GPIO 22 (ESP RX), GPS RX → GPIO 27 (ESP TX), VCC → 3V3, GND → GND.

TinyGPSPlus gGps;
HardwareSerial gPort(2);

int gRxPin = kPinGpsRx;
int gTxPin = kPinGpsTx;
uint32_t gBaud = kGpsBaud;
uint32_t gStartedMs = 0;
uint32_t gLastProgressMs = 0;
uint32_t gLastChars = 0;
uint8_t gBaudIndex = 0;
uint8_t gAttempt = 0;
bool gSwapped = false;
bool gLoggedLock = false;
bool gGaveUp = false;
bool gConfigured = false;

// 9600 first (ATGM336H default). 115200 next in case an older build saved that rate.
constexpr uint8_t kBaudCount = 5;
const uint32_t kBaudCandidates[kBaudCount] = {9600u, 115200u, 38400u, 57600u, 19200u};
constexpr uint8_t kMaxAttempts = kBaudCount * 2;

void openPort(int rxPin, int txPin, uint32_t baud);

void sendCasic(const char* sentence) {
  gPort.print(sentence);
  gPort.print("\r\n");
}

void configureAtgm336h() {
  // Trim the default sentence flood; stay at 9600 so the next boot is fast.
  sendCasic("$PCAS03,1,0,0,0,1,0,0,0*02");  // GGA + RMC only
  delay(40);
  sendCasic("$PCAS02,1000*2E");             // 1 Hz
  delay(40);
  sendCasic("$PCAS01,1*1D");                // 9600 baud
  delay(80);
  sendCasic("$PCAS00*01");                  // save
  delay(40);
  if (gBaud != 9600u) {
    openPort(gRxPin, gTxPin, 9600u);
  }
}

void openPort(int rxPin, int txPin, uint32_t baud) {
  gPort.end();
  delay(20);
  gRxPin = rxPin;
  gTxPin = txPin;
  gBaud = baud;
  pinMode(gRxPin, INPUT_PULLUP);
  gPort.setRxBufferSize(1024);
  gPort.begin(gBaud, SERIAL_8N1, gRxPin, gTxPin);
  gStartedMs = millis();
  gLastProgressMs = gStartedMs;
  gLastChars = gGps.charsProcessed();
  Serial.printf("GPS ATGM336H UART2 RX=%d TX=%d %lu baud%s\n", gRxPin, gTxPin,
                static_cast<unsigned long>(gBaud), gSwapped ? " (TX/RX swapped)" : "");
}

void nextConnection() {
  gAttempt = static_cast<uint8_t>(gAttempt + 1);
  if (gAttempt >= kMaxAttempts) {
    if (!gGaveUp) {
      gGaveUp = true;
      Serial.println("GPS: no NMEA — check CN1: TX→22 RX→27 @ 9600 (UART, not I2C)");
    }
    gAttempt = 0;
    gBaudIndex = 0;
    gSwapped = false;
    gStartedMs = millis();
    return;
  }

  // Exhaust bauds on the normal pin map before trying a TX/RX swap.
  gBaudIndex = static_cast<uint8_t>(gBaudIndex + 1);
  if (gBaudIndex >= kBaudCount) {
    gBaudIndex = 0;
    gSwapped = !gSwapped;
    if (gSwapped) {
      Serial.println("GPS: still quiet — trying swapped TX/RX");
    } else {
      Serial.println("GPS: still quiet — back to TX→22 RX→27");
    }
  }
  const int rx = gSwapped ? kPinGpsTx : kPinGpsRx;
  const int tx = gSwapped ? kPinGpsRx : kPinGpsTx;
  openPort(rx, tx, kBaudCandidates[gBaudIndex]);
}

}  // namespace

void gpsBegin() {
  gSwapped = false;
  gBaudIndex = 0;
  gAttempt = 0;
  gGaveUp = false;
  gLoggedLock = false;
  gConfigured = false;
  openPort(kPinGpsRx, kPinGpsTx, kBaudCandidates[0]);  // 9600, non-swapped
}

void gpsPoll() {
  int budget = 512;
  while (gPort.available() && budget-- > 0) {
    gGps.encode(static_cast<char>(gPort.read()));
  }

  const uint32_t now = millis();
  const uint32_t chars = gGps.charsProcessed();
  if (chars > gLastChars) {
    if (!gConfigured && chars > gLastChars + 16) {
      gConfigured = true;
      Serial.println("GPS: configuring ATGM336H (GGA+RMC @ 9600)");
      configureAtgm336h();
      gLastChars = gGps.charsProcessed();
      gLastProgressMs = millis();
      return;
    }
    gLastChars = chars;
    gLastProgressMs = now;
    gGaveUp = false;
  }

  const uint32_t quietLimit = gGaveUp ? 30000u : 2500u;
  if (chars == 0 && static_cast<uint32_t>(now - gStartedMs) > quietLimit) {
    nextConnection();
    return;
  }

  if (chars > 0 && static_cast<uint32_t>(now - gLastProgressMs) > 15000u) {
    Serial.println("GPS: serial went quiet — reopening");
    gLastProgressMs = now;
    openPort(gRxPin, gTxPin, gBaud);
  }

  if (!gLoggedLock && gGps.date.isValid() && gGps.time.isValid() && gGps.date.year() >= 2020) {
    gLoggedLock = true;
    Serial.printf("GPS time lock %04d-%02d-%02d %02d:%02d:%02d UTC (%lu chars)\n", gGps.date.year(),
                  gGps.date.month(), gGps.date.day(), gGps.time.hour(), gGps.time.minute(),
                  gGps.time.second(), static_cast<unsigned long>(chars));
  }
}

bool gpsClock(int& year, int& month, int& day, int& hour, int& minute, int& second) {
  if (!gGps.date.isValid() || !gGps.time.isValid()) {
    return false;
  }
  if (gGps.date.year() < 2020 || gGps.date.year() > 2099) {
    return false;
  }
  if (gGps.time.age() > 15000 || gGps.date.age() > 15000) {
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

bool gpsLinkUp() {
  return gGps.charsProcessed() > 8;
}
