#if defined(BOARD_HASYOND35)

#include "board_touch.hpp"

#include "config.h"

#include <Arduino.h>
#include <Wire.h>

namespace {

constexpr uint8_t kAddr = static_cast<uint8_t>(kTouchI2cAddr);
constexpr uint16_t kRegAdvInfo = 0x0010;
constexpr uint16_t kRegMaxTouches = 0x0009;
// Adv info is 4 bytes (0x0010..0x0013); each point is 7 bytes from 0x0014.
constexpr uint8_t kAdvToPoint0 = 4;
constexpr uint8_t kTouchStride = 7;
constexpr uint8_t kMaxPoints = 5;
constexpr uint8_t kValidBit = 0x80;
constexpr uint8_t kCoordMask = 0x3F;
constexpr uint8_t kWithCoord = 0x08;

// ALWAYS read the full 5-point table. ST7123 only clears INT when With Coord
// is set if the host reads through the last *supported* coordinate register.
// Reading a shorter window (e.g. after a bad max_pts probe) wedges the part
// after the first tap — exactly "touch dies after one press".
constexpr size_t kFrameLen =
    static_cast<size_t>(kAdvToPoint0) + static_cast<size_t>(kMaxPoints) * kTouchStride;

uint8_t gFailStreak = 0;
uint32_t gLastReadMs = 0;
bool gLastDown = false;
int16_t gLastX = 0;
int16_t gLastY = 0;
uint32_t gDownSinceMs = 0;

uint8_t gTouchBuf[kFrameLen];

bool readRegs(uint16_t reg, uint8_t* data, size_t len) {
  Wire.setTimeOut(40);
  Wire.beginTransmission(kAddr);
  Wire.write(static_cast<uint8_t>(reg >> 8));
  Wire.write(static_cast<uint8_t>(reg & 0xFF));
  if (Wire.endTransmission(false) != 0) {
    return false;
  }
  const size_t got = Wire.requestFrom(static_cast<int>(kAddr), static_cast<int>(len));
  if (got != len) {
    return false;
  }
  for (size_t i = 0; i < len; ++i) {
    data[i] = static_cast<uint8_t>(Wire.read());
  }
  return true;
}

void pulseReset() {
  digitalWrite(kPinTpRst, LOW);
  delay(5);
  digitalWrite(kPinTpRst, HIGH);
  delay(40);
}

void mapToUi(int16_t px, int16_t py, int16_t& ux, int16_t& uy) {
  if (kPanelSoftRotateDeg == 90.f) {
    ux = py;
    uy = static_cast<int16_t>(319 - px);
  } else if (kPanelSoftRotateDeg == 270.f) {
    ux = static_cast<int16_t>(479 - py);
    uy = px;
  } else {
    ux = px;
    uy = py;
  }
  if (ux < 0) {
    ux = 0;
  } else if (ux >= kScreenW) {
    ux = static_cast<int16_t>(kScreenW - 1);
  }
  if (uy < 0) {
    uy = 0;
  } else if (uy >= kScreenH) {
    uy = static_cast<int16_t>(kScreenH - 1);
  }
}

}  // namespace

void boardTouchBegin() {
  pinMode(kPinTpRst, OUTPUT);
  pulseReset();

  // Probe is informational only — frame length is always kFrameLen.
  uint8_t maxPts = 0;
  if (readRegs(kRegMaxTouches, &maxPts, 1)) {
    Serial.printf("ST7123 touch ok  chip_max_pts=%u  read_pts=%u  addr=0x%02X\n", maxPts, kMaxPoints,
                  kAddr);
  } else {
    Serial.printf("ST7123 touch begin (max_pts unread)  read_pts=%u  addr=0x%02X\n", kMaxPoints,
                  kAddr);
  }
  readRegs(kRegAdvInfo, gTouchBuf, kFrameLen);

  gFailStreak = 0;
  gLastDown = false;
  gLastReadMs = 0;
  gDownSinceMs = 0;
}

bool boardTouchRead(int16_t& x, int16_t& y) {
  const uint32_t now = millis();
  // Short cache only while finger is down — never invent a press.
  if (gLastReadMs != 0 && static_cast<uint32_t>(now - gLastReadMs) < 12u) {
    if (!gLastDown) {
      return false;
    }
    x = gLastX;
    y = gLastY;
    return true;
  }
  gLastReadMs = now;

  if (!readRegs(kRegAdvInfo, gTouchBuf, kFrameLen)) {
    if (++gFailStreak >= 60) {
      gFailStreak = 0;
      Serial.println("ST7123 touch I2C fail streak — pulsing RST");
      pulseReset();
      readRegs(kRegAdvInfo, gTouchBuf, kFrameLen);
    }
    gLastDown = false;
    gDownSinceMs = 0;
    return false;
  }
  gFailStreak = 0;

  if ((gTouchBuf[0] & kWithCoord) == 0) {
    gLastDown = false;
    gDownSinceMs = 0;
    return false;
  }

  const uint8_t* points = gTouchBuf + kAdvToPoint0;
  for (uint8_t i = 0; i < kMaxPoints; ++i) {
    const uint8_t* p = points + i * kTouchStride;
    if ((p[0] & kValidBit) == 0) {
      continue;
    }
    const int16_t px = static_cast<int16_t>(((p[0] & kCoordMask) << 8) | p[1]);
    const int16_t py = static_cast<int16_t>(((p[2] & kCoordMask) << 8) | p[3]);
    // Reject nonsense coords (uninitialized / bus noise).
    if (px > 480 || py > 480) {
      continue;
    }
    mapToUi(px, py, x, y);
    if (!gLastDown) {
      gDownSinceMs = now;
    } else if (gDownSinceMs != 0 && static_cast<uint32_t>(now - gDownSinceMs) > 2500u &&
               x == gLastX && y == gLastY) {
      // Stale stuck contact (INT wedged mid-frame historically) — force lift.
      gLastDown = false;
      gDownSinceMs = 0;
      return false;
    }
    gLastX = x;
    gLastY = y;
    gLastDown = true;
    return true;
  }
  gLastDown = false;
  gDownSinceMs = 0;
  return false;
}

#endif  // BOARD_HASYOND35
