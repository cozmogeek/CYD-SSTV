#include "lgfx_cyd.hpp"

#include "audio_in.hpp"
#include "bmp_writer.hpp"
#include "config.h"
#include "gps_clock.hpp"
#include "offline.hpp"
#include "pipeline.hpp"
#include "sstv_decoder.hpp"
#include "storage.hpp"

#include <Arduino.h>

#include <cmath>
#include <cstring>

namespace {

constexpr uint16_t kBg = 0x0841;
constexpr uint16_t kPanel = 0x1082;
constexpr uint16_t kText = 0xFFFF;
constexpr uint16_t kDim = 0x9CD3;
constexpr uint16_t kGreen = 0x07E0;
constexpr uint16_t kYellow = 0xFFE0;
constexpr uint16_t kRed = 0xF800;
constexpr uint16_t kCyan = 0x07FF;
constexpr uint16_t kBlack = 0x0000;

enum class Screen : uint8_t { Idle, Decode, Settings };
enum class Tab : uint8_t { Audio, Files };

LGFX tft;
BmpWriter bmp;
OfflineJob offline;

// 0: image row y → panel column (W-1-y); 1: column y. Serial 'f' flips SSTV side.
int gSstvFlip = 0;

Screen screen = Screen::Idle;
Tab tab = Tab::Audio;
bool idleDrawn = false;
bool settingsDrawn = false;
bool wasDown = false;
uint32_t lastTapMs = 0;

bool holding = false;
bool stopPainted = false;
bool toastPainted = false;
int readPct = -1;
bool readWasScan = false;
bool cameFromFile = false;
bool imageOpen = false;
uint32_t holdUntil = 0;
uint32_t toastUntil = 0;
int emitted = 0;
char savedPath[80] = {0};
char modeName[16] = {0};
char toast[72] = {0};

AudioFileInfo files[36];
int fileCount = 0;
int fileSel = 0;
int fileTop = 0;
char fileError[48] = {0};

int16_t scopeMin[kScopeColumns];
int16_t scopeMax[kScopeColumns];

struct MeterMark {
  int fill = -1;
};

MeterMark idleMeter;
MeterMark audioMeter;
int idlePct = -1;
bool idleClip = false;
char idleStatus[48] = {0};
int audioPct = -1;
bool audioClip = false;
uint32_t waveAt = 0;

lgfx::LovyanGFX& draw() { return tft; }
void markDirty() {}
void present(bool = false) {}

void enterIdle();
void enterSettings();
void showSplash();

void handleSerialChar(char c) {
  if (c == 's' || c == 'S') {
    Serial.println("key:s");
    if (screen == Screen::Settings) {
      enterIdle();
    } else if (screen == Screen::Idle) {
      enterSettings();
    }
  } else if (c == 'x' || c == 'X') {
    Serial.println("key:x");
    pipelineRequestStop();
    offline.requestStop();
  } else if (c == 'f' || c == 'F') {
    gSstvFlip ^= 1;
    Serial.printf("key:f sstvFlip %d\n", gSstvFlip);
    showSplash();
    enterIdle();
  }
}

void ledSet(bool r, bool g, bool b) {
  digitalWrite(kPinLedR, r ? LOW : HIGH);
  digitalWrite(kPinLedG, g ? LOW : HIGH);
  digitalWrite(kPinLedB, b ? LOW : HIGH);
}

bool takeTap(int& x, int& y) {
  uint16_t tx = 0;
  uint16_t ty = 0;
  const bool down = tft.getTouch(&tx, &ty);
  bool tap = false;
  if (down && !wasDown && millis() - lastTapMs > 220) {
    x = static_cast<int>(tx);
    y = static_cast<int>(ty);
    tap = true;
    lastTapMs = millis();
  }
  wasDown = down;
  return tap;
}

void drawGear(int cx, int cy, uint16_t color) {
  auto& d = draw();
  for (int i = 0; i < 8; ++i) {
    const float a = i * 0.78539816f;
    const int x1 = cx + static_cast<int>(cosf(a) * 7);
    const int y1 = cy + static_cast<int>(sinf(a) * 7);
    const int x2 = cx + static_cast<int>(cosf(a) * 13);
    const int y2 = cy + static_cast<int>(sinf(a) * 13);
    d.drawLine(x1, y1, x2, y2, color);
    d.drawLine(x1 + 1, y1, x2 + 1, y2, color);
  }
  d.fillCircle(cx, cy, 8, color);
  d.fillCircle(cx, cy, 4, kBg);
}

void drawMeter(int x, int y, int w, int h, float level, MeterMark& mark) {
  auto& d = draw();
  if (level < 0.f) {
    level = 0.f;
  }
  if (level > 1.f) {
    level = 1.f;
  }
  const int span = w - 2;
  int fill = static_cast<int>(level * span);
  if (fill > span) {
    fill = span;
  }
  fill &= ~3;
  const int greenEnd = span * 55 / 100;
  const int yellowEnd = span * 80 / 100;
  constexpr uint16_t track = 0x1082;
  if (mark.fill < 0) {
    d.drawRect(x, y, w, h, kDim);
    d.fillRect(x + 1, y + 1, span, h - 2, track);
    mark.fill = 0;
  }
  if (fill == mark.fill) {
    return;
  }
  auto paint = [&](int a, int b, uint16_t color) {
    const int from = a > mark.fill ? a : mark.fill;
    const int to = b < fill ? b : fill;
    if (to > from) {
      d.fillRect(x + 1 + from, y + 1, to - from, h - 2, color);
    }
  };
  if (fill > mark.fill) {
    paint(0, greenEnd, kGreen);
    paint(greenEnd, yellowEnd, kYellow);
    paint(yellowEnd, span, kRed);
  } else {
    d.fillRect(x + 1 + fill, y + 1, mark.fill - fill, h - 2, track);
  }
  mark.fill = fill;
  markDirty();
}

template <typename Device>
void strokeWaveform(Device& dst, int ox, int oy, int w, int h) {
  dst.fillRect(ox, oy, w, h, kBlack);
  dst.drawRect(ox, oy, w, h, kDim);
  int peak = 250;
  for (int i = 0; i < kScopeColumns; ++i) {
    const int a = scopeMin[i] < 0 ? -scopeMin[i] : scopeMin[i];
    const int b = scopeMax[i] < 0 ? -scopeMax[i] : scopeMax[i];
    if (a > peak) {
      peak = a;
    }
    if (b > peak) {
      peak = b;
    }
  }
  const int mid = oy + h / 2;
  dst.drawFastHLine(ox + 1, mid, w - 2, 0x2104);
  const int scale = (h / 2) - 3;
  for (int px = 1; px < w - 1; ++px) {
    const int col = px * (kScopeColumns - 1) / (w - 2);
    int top = mid - static_cast<int>(scopeMax[col]) * scale / peak;
    int bot = mid - static_cast<int>(scopeMin[col]) * scale / peak;
    if (top > bot) {
      const int swap = top;
      top = bot;
      bot = swap;
    }
    if (top < oy + 1) {
      top = oy + 1;
    }
    if (bot > oy + h - 2) {
      bot = oy + h - 2;
    }
    if (bot >= top) {
      dst.drawFastVLine(ox + px, top, bot - top + 1, kGreen);
    }
  }
}

void drawWaveform(int x, int y, int w, int h) {
  audioCopyScope(scopeMin, scopeMax);
  strokeWaveform(draw(), x, y, w, h);
}

void gpsLine(char* out, size_t n) {
  int year, month, day, hour, minute, second;
  if (gpsClock(year, month, day, hour, minute, second)) {
    std::snprintf(out, n, "GPS %02d:%02d:%02d UTC", hour, minute, second);
  } else if (gpsChars() > 8) {
    std::snprintf(out, n, "GPS waiting for time");
  } else {
    std::snprintf(out, n, "No GPS — numbered files");
  }
}

// Save only when at least one image row was written; otherwise delete.
void settleImage(bool allowSave) {
  if (!bmp.isOpen() && !imageOpen) {
    imageOpen = false;
    return;
  }
  const int rows = bmp.rows();
  if (allowSave && rows > 0) {
    char pathCopy[80];
    std::snprintf(pathCopy, sizeof(pathCopy), "%s", bmp.path()[0] ? bmp.path() : savedPath);
    bmp.close();
    imageOpen = false;
    const char* base = std::strrchr(pathCopy, '/');
    base = base ? base + 1 : pathCopy;
    std::snprintf(toast, sizeof(toast), "Saved %s", base);
    Serial.printf("Saved %s (%d rows)\n", pathCopy, rows);
    return;
  }
  bmp.abort();
  imageOpen = false;
  savedPath[0] = 0;
  if (allowSave) {
    std::snprintf(toast, sizeof(toast), "Not saved");
  }
}

void enterIdle() {
  screen = Screen::Idle;
  holding = false;
  settleImage(false);
  idleDrawn = false;
  settingsDrawn = false;
  pipelineDecoder().reset();
  pipelineSetLive(true);
  markDirty();
}

void enterSettings() {
  screen = Screen::Settings;
  holding = false;
  settleImage(false);
  toastUntil = 0;
  toast[0] = 0;
  settingsDrawn = false;
  fileError[0] = 0;
  // Live mic must not keep painting decode lines over the file menu.
  pipelineSetLive(false);
  pipelineDecoder().reset();
  // Drop any late Line/End events still queued from the finished decode.
  PipeEvent stale;
  while (pipelinePoll(stale)) {
  }
  markDirty();
}

void enterDecode(bool fromFile) {
  screen = Screen::Decode;
  cameFromFile = fromFile;
  holding = false;
  toastUntil = 0;
  emitted = 0;
  // Drop any leftover empty file from a prior attempt; keep a partial only
  // if settleImage(true) already ran on End.
  settleImage(false);
  savedPath[0] = 0;
  if (fromFile) {
    pipelineSetLive(false);
  }
  draw().fillScreen(kBlack);
  settingsDrawn = false;
  idleDrawn = false;
  stopPainted = false;
  toastPainted = false;
  readPct = -1;
  readWasScan = false;
  markDirty();
}

void drawStop() {
  auto& d = draw();
  d.fillRoundRect(kScreenW - 58, 6, 52, 26, 4, kRed);
  d.setFont(&fonts::Font2);
  d.setTextColor(kText, kRed);
  d.drawString("STOP", kScreenW - 50, 10);
  markDirty();
}

uint16_t rgbTo565(uint8_t r, uint8_t g, uint8_t b) {
  // Same path fillRect uses, so SSTV matches UI colors on ST7789.
  return tft.color565(r, g, b);
}

void blitLine(const PipeEvent& ev) {
  if (ev.height == 0 || ev.width == 0) {
    return;
  }
  // DMA may still be reading the previous buffer; ping-pong so a fast offline
  // decode cannot corrupt the line that is still on the wire.
  static uint16_t bufA[kScreenW > kScreenH ? kScreenW : kScreenH];
  static uint16_t bufB[kScreenW > kScreenH ? kScreenW : kScreenH];
  static bool useA = true;
  uint16_t* pix = useA ? bufA : bufB;
  useA = !useA;
  tft.waitDMA();

#if defined(CYD_PANEL_ILI9341)
  // Portrait panel 240x320: each image row → one full-height column (sideways).
  for (int py = 0; py < kScreenH; ++py) {
    int sx = static_cast<int>(static_cast<int32_t>(py) * ev.width / kScreenH);
    if (sx >= ev.width) {
      sx = ev.width - 1;
    }
    if (sx < 0) {
      sx = 0;
    }
    if (gSstvFlip) {
      sx = ev.width - 1 - sx;
    }
    const uint8_t* p = ev.rgb + sx * 3;
    pix[py] = rgbTo565(p[0], p[1], p[2]);
  }
  int x0 = static_cast<int>(static_cast<int32_t>(ev.y) * kScreenW / ev.height);
  int x1 = static_cast<int>(static_cast<int32_t>(ev.y + 1) * kScreenW / ev.height);
  if (gSstvFlip) {
    const int a = kScreenW - x1;
    const int b = kScreenW - x0;
    x0 = a;
    x1 = b;
  }
  if (x0 < 0) {
    x0 = 0;
  }
  if (x1 > kScreenW) {
    x1 = kScreenW;
  }
  // color565 values are native-endian; SPI needs the byte swap.
  for (int px = x0; px < x1; ++px) {
    tft.pushImage(px, 0, 1, kScreenH, pix);
  }
#else
  // Landscape 320x240: normal horizontal scanlines.
  int y0 = static_cast<int>(static_cast<int32_t>(ev.y) * kScreenH / ev.height);
  int y1 = static_cast<int>(static_cast<int32_t>(ev.y + 1) * kScreenH / ev.height);
  if (y0 < 0) {
    y0 = 0;
  }
  if (y1 > kScreenH) {
    y1 = kScreenH;
  }
  if (y1 <= y0) {
    return;
  }
  for (int x = 0; x < kScreenW; ++x) {
    int sx = static_cast<int>(static_cast<int32_t>(x) * ev.width / kScreenW);
    if (sx >= ev.width) {
      sx = ev.width - 1;
    }
    if (sx < 0) {
      sx = 0;
    }
    if (gSstvFlip) {
      sx = ev.width - 1 - sx;
    }
    const uint8_t* p = ev.rgb + sx * 3;
    pix[x] = rgbTo565(p[0], p[1], p[2]);
  }
  // pushImage honors setSwapBytes (native color565 → SPI byte order).
  for (int y = y0; y < y1; ++y) {
    tft.pushImage(0, y, kScreenW, 1, pix);
  }
#endif
}

void handleEvent(const PipeEvent& ev) {
  // After offline decode, live mic used to re-arm and paint over the file list.
  if (screen == Screen::Settings && !offline.running()) {
    return;
  }
  if (ev.kind == PipeKind::Lock) {
    // Keep a partial only if it already had rows; otherwise delete quietly.
    settleImage(bmp.isOpen() && bmp.rows() > 0);
    Serial.printf("VIS %u %s %ux%u\n", ev.vis, ev.name, ev.width, ev.height);
    const bool fromFile = offline.running() || cameFromFile;
    enterDecode(fromFile);
    std::snprintf(modeName, sizeof(modeName), "%s", ev.name);
    drawStop();
    return;
  }
  if (ev.kind == PipeKind::Line) {
    if (screen != Screen::Decode) {
      enterDecode(offline.running());
    }
    if (!imageOpen && storageReady()) {
      if (makeImagePath(savedPath, sizeof(savedPath)) && bmp.open(savedPath, ev.width, ev.height)) {
        imageOpen = true;
      } else {
        savedPath[0] = 0;
      }
    }
    if (imageOpen) {
      bmp.writeRgb(ev.rgb, ev.width);
    }
    blitLine(ev);
    emitted += 1;
    drawStop();
    return;
  }
  if (ev.kind == PipeKind::End) {
    settleImage(true);
    if (toast[0]) {
      toastUntil = millis() + 2500;
    }
    if (offline.running() && !ev.stopped) {
      return;
    }
    holding = true;
    holdUntil = millis() + (ev.stopped ? 2200 : 5000);
  }
}

void drawIdle(bool full) {
  auto& d = draw();
  if (full) {
    d.fillScreen(kBg);
    d.setFont(&fonts::Font2);
    d.setTextColor(kText, kBg);
    d.drawString("SSTV", 12, 10);
    drawGear(kScreenW - 20, 20, kText);
    d.setTextColor(kDim, kBg);
    d.drawString("AUDIO LEVEL", 12, 78);
    d.setFont(&fonts::Font0);
    d.setTextColor(kDim, kBg);
    d.drawString(storageReady() ? "SD card OK" : "No SD card", 12, 40);
    d.drawString("0", 16, 200);
    d.drawString("yellow", 90, 200);
    d.drawString("clip", 180, 200);
    d.setTextColor(kText, kBg);
    d.drawString("Waiting for VIS", 12, 240);
    d.setTextColor(kDim, kBg);
    d.drawString("Peaks in yellow, not clip.", 12, 260);
    idleMeter.fill = -1;
    idlePct = -1;
    idleClip = false;
    idleStatus[0] = 0;
    idleDrawn = true;
    markDirty();
  }
  const AudioLevels levels = audioLevels();
  int pct = static_cast<int>(levels.peak * 100.f + 0.5f);
  if (pct < 0) {
    pct = 0;
  }
  if (pct > 150) {
    pct = 150;
  }
  pct &= ~3;
  if (pct != idlePct || levels.clip != idleClip) {
    char buf[16];
    std::snprintf(buf, sizeof(buf), "%d%%", pct);
    d.fillRect(12, 100, 200, 36, kBg);
    d.setFont(&fonts::Font4);
    d.setTextColor(levels.clip ? kRed : kText, kBg);
    d.drawString(buf, 12, 100);
    if (levels.clip) {
      d.setFont(&fonts::Font2);
      d.setTextColor(kRed, kBg);
      d.drawString("CLIP", 120, 112);
    }
    idlePct = pct;
    idleClip = levels.clip;
    markDirty();
  }
  drawMeter(16, 160, kScreenW - 32, 32, levels.peak, idleMeter);

  char status[48];
  gpsLine(status, sizeof(status));
  if (std::strcmp(status, idleStatus) != 0) {
    std::snprintf(idleStatus, sizeof(idleStatus), "%s", status);
    d.setFont(&fonts::Font0);
    d.setTextColor(kDim, kBg);
    d.fillRect(12, 52, kScreenW - 24, 12, kBg);
    d.drawString(status, 12, 52);
    markDirty();
  }
}

void rescanFiles() {
  fileCount = listAudioFiles(files, 36);
  if (fileSel >= fileCount) {
    fileSel = fileCount > 0 ? fileCount - 1 : 0;
  }
  if (fileTop > fileSel) {
    fileTop = fileSel;
  }
}

void drawSettingsChrome() {
  auto& d = draw();
  d.fillScreen(kPanel);
  d.fillRect(0, 0, kScreenW, 36, kBg);
  d.setFont(&fonts::Font2);
  d.setTextColor(kText, kBg);
  d.drawString("Settings", 10, 8);
  d.fillRoundRect(kScreenW - 42, 4, 38, 28, 4, kRed);
  d.setTextColor(kText, kRed);
  d.drawString("X", kScreenW - 30, 8);

  const bool audio = tab == Tab::Audio;
  constexpr uint16_t kTabOff = 0x2945;
  d.fillRoundRect(8, 42, 108, 28, 4, audio ? kCyan : kTabOff);
  d.fillRoundRect(124, 42, 108, 28, 4, audio ? kTabOff : kCyan);
  // Selected: dark on cyan. Idle: white on grey (black was unreadable).
  d.setTextColor(audio ? kBlack : kText, audio ? kCyan : kTabOff);
  d.drawString("Audio", 36, 46);
  d.setTextColor(audio ? kText : kBlack, audio ? kTabOff : kCyan);
  d.drawString("Files", 152, 46);
  markDirty();
}

void drawAudioTab(bool full) {
  auto& d = draw();
  if (full) {
    audioMeter.fill = -1;
    audioPct = -1;
    audioClip = false;
    waveAt = 0;
    d.setFont(&fonts::Font0);
    d.setTextColor(kDim, kPanel);
    d.drawString("Incoming audio", 10, 76);
    d.drawString("Raise into yellow; lower if it clips.", 10, 220);
    markDirty();
  }
  const uint32_t now = millis();
  if (waveAt == 0 || static_cast<int32_t>(now - waveAt) >= 80) {
    waveAt = now;
    drawWaveform(10, 90, kScreenW - 20, 78);
  }
  const AudioLevels levels = audioLevels();
  drawMeter(10, 178, kScreenW - 70, 22, levels.peak, audioMeter);
  int pct = static_cast<int>(levels.peak * 100.f + 0.5f);
  if (pct > 150) {
    pct = 150;
  }
  pct &= ~3;
  if (pct != audioPct || levels.clip != audioClip) {
    char buf[16];
    std::snprintf(buf, sizeof(buf), "%d%%", pct);
    d.setFont(&fonts::Font2);
    d.setTextColor(levels.clip ? kRed : kText, kPanel);
    d.fillRect(kScreenW - 56, 176, 50, 26, kPanel);
    d.drawString(levels.clip ? "CLIP" : buf, kScreenW - 54, 180);
    audioPct = pct;
    audioClip = levels.clip;
    markDirty();
  }
}

void drawFilesTab() {
  auto& d = draw();
  d.fillRect(0, 76, kScreenW, kScreenH - 76, kPanel);
  d.setFont(&fonts::Font2);
  if (!storageReady()) {
    d.setTextColor(kText, kPanel);
    d.drawString("No SD card", 16, 100);
    markDirty();
    return;
  }
  if (fileCount == 0) {
    d.setTextColor(kText, kPanel);
    d.drawString("No audio files found", 16, 96);
    d.setFont(&fonts::Font0);
    d.setTextColor(kDim, kPanel);
    d.drawString("WAV/MP3/M4A in / or /audio.", 16, 124);
    markDirty();
    return;
  }
  // List on the left; Up / Down / Decode on the right (fits 320x240).
  constexpr int kListX = 8;
  constexpr int kListW = 214;
  constexpr int kBtnX = 230;
  constexpr int kBtnW = 82;
  constexpr int kRows = 4;
  constexpr int kRowH = 28;
  constexpr int kListTop = 80;

  if (fileSel < fileTop) {
    fileTop = fileSel;
  }
  if (fileSel >= fileTop + kRows) {
    fileTop = fileSel - kRows + 1;
  }
  for (int i = 0; i < kRows; ++i) {
    const int idx = fileTop + i;
    const int y = kListTop + i * kRowH;
    if (idx >= fileCount) {
      break;
    }
    const bool sel = idx == fileSel;
    d.fillRoundRect(kListX, y, kListW, kRowH - 4, 3, sel ? 0x0451 : 0x18C3);
    d.setTextColor(kText, sel ? 0x0451 : 0x18C3);
    // Keep the extension visible when the stem is too long for the row.
    char shown[28];
    const char* name = files[idx].name;
    const size_t nameLen = std::strlen(name);
    if (nameLen < sizeof(shown)) {
      std::snprintf(shown, sizeof(shown), "%s", name);
    } else {
      const char* dot = std::strrchr(name, '.');
      const size_t extLen = (dot && dot > name) ? std::strlen(dot) : 0;
      if (extLen > 0 && extLen + 2 < sizeof(shown)) {
        const size_t stemMax = sizeof(shown) - 1 - extLen - 1;
        std::snprintf(shown, sizeof(shown), "%.*s~%s", static_cast<int>(stemMax), name, dot);
      } else {
        std::snprintf(shown, sizeof(shown), "%s", name);
      }
    }
    d.drawString(shown, kListX + 6, y + 2);
  }
  d.fillRoundRect(kBtnX, 80, kBtnW, 28, 3, 0x2945);
  d.fillRoundRect(kBtnX, 114, kBtnW, 28, 3, 0x2945);
  d.fillRoundRect(kBtnX, 176, kBtnW, 36, 4, kGreen);
  d.setTextColor(kText, 0x2945);
  d.drawString("Up", kBtnX + 26, 84);
  d.drawString("Down", kBtnX + 16, 118);
  d.setTextColor(kBlack, kGreen);
  d.drawString("Decode", kBtnX + 10, 184);
  if (fileError[0]) {
    d.setFont(&fonts::Font0);
    d.setTextColor(kRed, kPanel);
    d.drawString(fileError, 10, 220);
  }
  markDirty();
}

void drawSettings() {
  const bool fresh = !settingsDrawn;
  if (fresh) {
    if (tab == Tab::Files) {
      rescanFiles();
    }
    drawSettingsChrome();
    settingsDrawn = true;
  }
  if (tab == Tab::Audio) {
    drawAudioTab(fresh);
  } else if (fresh) {
    drawFilesTab();
  }
}

void drawDecodeChrome() {
  auto& d = draw();
  if (!holding && !stopPainted) {
    drawStop();
    stopPainted = true;
  }
  const bool showToast = toastUntil && static_cast<int32_t>(millis() - toastUntil) < 0 && toast[0];
  if (showToast || holding) {
    if (!toastPainted) {
      d.fillRect(0, 214, kScreenW, 26, kBg);
      d.setFont(&fonts::Font2);
      d.setTextColor(kText, kBg);
      d.drawString(toast[0] ? toast : "Done", 8, 218);
      toastPainted = true;
      markDirty();
    }
  } else if (offline.running() && emitted == 0) {
    const int pct = static_cast<int>(offline.progress() * 100.f);
    const bool scanning = offline.scanning();
    if (pct != readPct || scanning != readWasScan) {
      if (readPct < 0 || scanning != readWasScan) {
        d.fillRect(0, 70, kScreenW, 130, kBlack);
        d.setFont(&fonts::Font2);
        d.setTextColor(kText, kBlack);
        d.drawString(scanning ? "Scanning" : "Reading", 12, 90);
        d.drawString(offline.name(), 12, 112);
        drawStop();
        stopPainted = true;
      }
      char buf[24];
      std::snprintf(buf, sizeof(buf), "%d%%", pct);
      d.setFont(&fonts::Font2);
      d.setTextColor(kText, kBlack);
      d.fillRect(12, 140, 120, 20, kBlack);
      d.drawString(buf, 12, 140);
      readPct = pct;
      readWasScan = scanning;
      markDirty();
    }
  }
}

void onTap(int x, int y) {
  if (screen == Screen::Idle) {
    if (x >= kScreenW - 48 && y <= 48) {
      enterSettings();
    }
    return;
  }
  if (screen == Screen::Settings) {
    if (x >= kScreenW - 48 && y <= 40) {
      enterIdle();
      return;
    }
    if (y >= 40 && y <= 72) {
      const Tab next = x < 116 ? Tab::Audio : Tab::Files;
      if (next != tab) {
        tab = next;
        settingsDrawn = false;
      }
      return;
    }
    if (tab == Tab::Files && fileCount > 0) {
      if (x >= 228) {
        if (y >= 80 && y < 112) {
          if (fileSel > 0) {
            fileSel -= 1;
          }
          settingsDrawn = false;
        } else if (y >= 112 && y < 150) {
          if (fileSel + 1 < fileCount) {
            fileSel += 1;
          }
          settingsDrawn = false;
        } else if (y >= 170) {
          fileError[0] = 0;
          if (offline.start(files[fileSel].path)) {
            enterDecode(true);
          } else {
            std::snprintf(fileError, sizeof(fileError), "%s", offline.error());
            settingsDrawn = false;
          }
        }
      } else if (x < 222 && y >= 80 && y < 192) {
        const int row = (y - 80) / 28;
        const int idx = fileTop + row;
        if (idx >= 0 && idx < fileCount) {
          fileSel = idx;
          settingsDrawn = false;
        }
      }
    }
    return;
  }
  if (screen == Screen::Decode) {
    if (holding) {
      if (cameFromFile) {
        enterSettings();
        tab = Tab::Files;
      } else {
        enterIdle();
      }
      return;
    }
    if (x >= kScreenW - 60 && y <= 40) {
      pipelineRequestStop();
      offline.requestStop();
    }
  }
}

void showSplash() {
  auto& d = draw();
  const int w = tft.width();
  const int h = tft.height();
  // Native panel coords only — no transform. Must cover every pixel.
  d.fillScreen(kBlack);
  for (int x = 0; x < w; x += 20) {
    d.fillRect(x, 0, 10, h, (x / 20) & 1 ? kBg : 0x2104);
  }
  d.fillRect(0, 0, 24, 24, kRed);           // top-left
  d.fillRect(w - 24, 0, 24, 24, kYellow);   // top-RIGHT
  d.fillRect(0, h - 24, 24, 24, kCyan);     // bottom-left
  d.fillRect(w - 24, h - 24, 24, 24, kGreen); // bottom-RIGHT
  d.fillRect(w - 16, 0, 16, h, 0xF81F);     // full RIGHT edge (magenta)
  d.fillRect(0, h - 16, w, 16, 0xFD20);     // full BOTTOM edge (orange)
  d.setFont(&fonts::Font2);
  d.setTextColor(kText, kBlack);
  char line[40];
  std::snprintf(line, sizeof(line), "%d x %d rot %d", w, h, kDisplayRotation);
  d.drawString(line, 28, 100);
  d.drawString("magenta=RIGHT edge", 28, 130);
  d.drawString("orange=BOTTOM edge", 28, 160);
#if defined(CYD_PANEL_ILI9341)
  d.drawString("panel: ILI9341", 28, 190);
#else
  d.drawString("panel: ST7789", 28, 190);
#endif
  Serial.printf("FULL PANEL TEST %d x %d rot %d  %s\n", w, h, kDisplayRotation,
#if defined(CYD_PANEL_ILI9341)
                "ILI9341"
#else
                "ST7789"
#endif
  );
}

}  // namespace

void uiBegin() {
  pinMode(kPinLedR, OUTPUT);
  pinMode(kPinLedG, OUTPUT);
  pinMode(kPinLedB, OUTPUT);
  ledSet(false, false, false);
  tft.init();
  tft.setRotation(kDisplayRotation);
  tft.setBrightness(255);
  tft.setTextWrap(false);
  // Native uint16 RGB565 (from color565) must be byte-swapped for SPI.
  // Without this, UI fillRect looks fine but SSTV write/push looks wrong.
  tft.setSwapBytes(true);
  tft.fillScreen(kBlack);
  Serial.printf("native UI rot %d  %d x %d  %s\n", kDisplayRotation, tft.width(), tft.height(),
#if defined(CYD_PANEL_ILI9341)
                "ILI9341"
#else
                "ST7789"
#endif
  );

  showSplash();
  delay(2500);
  enterIdle();
}

void uiPollSerial() {
  while (Serial.available()) {
    handleSerialChar(static_cast<char>(Serial.read()));
  }
}

void uiLoop() {
  uiPollSerial();

  gpsPoll();

  PipeEvent ev;
  while (pipelinePoll(ev)) {
    handleEvent(ev);
  }

  int x = 0;
  int y = 0;
  if (takeTap(x, y)) {
    onTap(x, y);
  }

  if (offline.running()) {
    // Burn several slices per UI tick while scanning/hunting; once lines are
    // painting, one slice is enough so the queue can drain to the screen.
    const int passes = (offline.scanning() || emitted == 0) ? 4 : 1;
    bool alive = true;
    for (int i = 0; i < passes && alive; ++i) {
      alive = offline.loop();
      while (pipelinePoll(ev)) {
        handleEvent(ev);
      }
      if (emitted > 0 && !offline.scanning()) {
        break;
      }
    }
    if (!alive && screen == Screen::Decode && !holding) {
      holding = true;
      holdUntil = millis() + 4000;
      if (!toast[0]) {
        std::snprintf(toast, sizeof(toast), "File done");
      }
    }
  }

  while (pipelinePoll(ev)) {
    handleEvent(ev);
  }

  if (holding && !offline.running() && static_cast<int32_t>(millis() - holdUntil) >= 0) {
    holding = false;
    if (cameFromFile) {
      tab = Tab::Files;
      enterSettings();
    } else {
      enterIdle();
    }
  }

  if (screen == Screen::Idle) {
    drawIdle(!idleDrawn);
  } else if (screen == Screen::Settings) {
    drawSettings();
  } else {
    drawDecodeChrome();
  }

  present();

  const AudioLevels levels = audioLevels();
  if (screen == Screen::Decode && !holding) {
    ledSet(true, false, false);
  } else if (screen == Screen::Settings) {
    ledSet(false, false, true);
  } else if (levels.clip) {
    ledSet(true, false, false);
  } else {
    ledSet(false, true, false);
  }
}
