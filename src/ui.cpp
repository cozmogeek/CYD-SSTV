#include "lgfx_board.hpp"

#include "audio_in.hpp"
#include "battery.hpp"
#if defined(BOARD_HASYOND35)
#include "board_touch.hpp"
#endif
#include "bmp_writer.hpp"
#include "config.h"
#include "gps_clock.hpp"
#include "offline.hpp"
#include "pipeline.hpp"
#include "png_export.hpp"
#include "sstv_decoder.hpp"
#include "storage.hpp"

#include <Arduino.h>
#include <Preferences.h>
#include "sstv_fs.hpp"

#if defined(BOARD_HASYOND35)
#include <driver/gpio.h>
#include <esp_sleep.h>
#endif

#include <cmath>
#include <cstdlib>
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
constexpr uint16_t kTeal = 0x07BB;   // brand accent
constexpr uint16_t kGpsBlue = 0x241F;  // link up, no fix yet

enum class Screen : uint8_t { Idle, Decode, Settings, View, Charge };
enum class Tab : uint8_t { Main, Images, Files, Options };

LGFX tft;
#if defined(BOARD_HASYOND35)
// ST77922 ignores MADCTL MV — landscape UI lives here and is soft-rotated.
lgfx::LGFX_Sprite gCanvas(&tft);
bool gCanvasOk = false;
bool gPresentDirty = true;
bool gPresentBusy = false;
int gPresentPy = 0;
#endif
BmpWriter bmp;
OfflineJob offline;

// 0: image row y → panel column (W-1-y); 1: column y. Serial 'f' flips SSTV side.
int gSstvFlip = 0;

Screen screen = Screen::Idle;
Tab tab = Tab::Images;

// CYD: top folder tabs. Hosyond: right rail (Main/Images/Files/Settings).
constexpr int kTabY = 40;
constexpr int kTabH = 28;
constexpr int kTabSeam = kTabY + kTabH;
constexpr int kTabW = 72;
constexpr int kTabGap = 4;
constexpr int kTabX0 = 6;
#if defined(BOARD_HASYOND35)
constexpr int kTabCount = 4;
const Tab kTabs[kTabCount] = {Tab::Main, Tab::Images, Tab::Files, Tab::Options};
const char* kTabLabels[kTabCount] = {"Capture", "Images", "Files", "Settings"};
#else
constexpr int kTabCount = 3;
const Tab kTabs[kTabCount] = {Tab::Images, Tab::Files, Tab::Options};
const char* kTabLabels[kTabCount] = {"Images", "Files", "Settings"};
#endif

#if defined(BOARD_HASYOND35)
// ~10 mm squares on the 3.5" panel — comfortable finger targets.
constexpr int kRailW = 68;
constexpr int kRailBtn = 54;
constexpr int kRailBattH = 52;  // battery sits above the tab stack
constexpr int kTopBarH = 40;
inline int contentW() { return kScreenW - kRailW; }
inline int railX() { return kScreenW - kRailW; }
#else
constexpr int kRailW = 0;
constexpr int kTopBarH = 36;
inline int contentW() { return kScreenW; }
inline int railX() { return kScreenW; }
#endif

int tabIndexOf(Tab t) {
  for (int i = 0; i < kTabCount; ++i) {
    if (kTabs[i] == t) {
      return i;
    }
  }
  return 0;
}

Tab tabAtX(int x) {
  for (int i = 0; i < kTabCount; ++i) {
    const int x0 = kTabX0 + i * (kTabW + kTabGap);
    if (x >= x0 && x < x0 + kTabW) {
      return kTabs[i];
    }
  }
  return tab;
}

#if defined(BOARD_HASYOND35)
int railBtnY(int index) {
  // Four squares under the battery strip with even gaps.
  const int top = kRailBattH;
  const int span = kScreenH - top - 8 - kTabCount * kRailBtn;
  const int gap = span / (kTabCount + 1);
  return top + gap + index * (kRailBtn + gap);
}

bool railBattHit(int x, int y) {
  return x >= railX() && y >= 0 && y < kRailBattH;
}

Tab railTabAt(int x, int y) {
  if (x < railX() || y < kRailBattH) {
    return Tab::Main;  // caller checks rail / batt first
  }
  for (int i = 0; i < kTabCount; ++i) {
    const int by = railBtnY(i);
    if (y >= by && y < by + kRailBtn) {
      return kTabs[i];
    }
  }
  return Tab::Main;
}
#endif
bool idleDrawn = false;
bool settingsDrawn = false;
bool wasDown = false;
uint32_t lastTapMs = 0;
// Ignore the finger that caused a screen change until it lifts (gear→menu).
bool suppressTouchUntilUp = false;
uint32_t suppressTouchAt = 0;

// Fullscreen BMP viewer (Images tab).
bool viewTouching = false;
bool viewMoved = false;
int16_t viewStartX = 0;
int16_t viewStartY = 0;
int16_t viewLastX = 0;
int16_t viewLastY = 0;
uint32_t viewGestureAt = 0;
bool viewNameVisible = false;
uint32_t viewNameAt = 0;
bool viewIsPng = false;
constexpr int kViewNameH = 22;
// Snapshot under the filename bar — heap so splash/boot keep more DRAM free.
uint16_t* viewBottomStrip = nullptr;
bool viewBottomStripValid = false;

bool ensureViewBottomStrip() {
  if (viewBottomStrip) {
    return true;
  }
  viewBottomStrip = static_cast<uint16_t*>(malloc(sizeof(uint16_t) * kScreenW * kViewNameH));
  return viewBottomStrip != nullptr;
}

// Files / Images list gestures + delete confirm.
bool listTouching = false;
bool listMoved = false;
int16_t listStartX = 0;
int16_t listStartY = 0;
int16_t listLastX = 0;
int16_t listLastY = 0;
uint32_t listGestureAt = 0;
bool deleteConfirm = false;
int listArrowDir = 0;  // -1 up, +1 down while held; 0 idle
uint32_t listArrowNextAt = 0;
int listArrowRepeats = 0;

constexpr int kListX = 8;
constexpr int kBtnW = 82;
#if defined(BOARD_HASYOND35)
// List fills the area left of the right rail.
constexpr int kBtnX = kScreenW - kRailW - 8 - kBtnW;
constexpr int kListW = kBtnX - kListX - 8;
constexpr int kListTop = 44;  // under top bar; no folder tabs
#else
constexpr int kListW = 214;
constexpr int kBtnX = 230;
constexpr int kListTop = 72;
#endif
// Slightly tighter than 20 so ~5 more names fit; Font2 still clears.
constexpr int kListRowH = 18;
// Square up/down hit targets (same width as Decode/Delete column).
constexpr int kListArrowH = kBtnW;
// Taller Decode / Delete hit target for finger taps.
constexpr int kListActH = 48;
constexpr int kListActY = kScreenH - kListActH - 4;
// List is left of the button column — use full panel height. Images and Files
// share these constants, so both lists stay the same height.
constexpr int kListRows = (kScreenH - kListTop - 4) / kListRowH;
constexpr int kMaxListFiles = 64;

inline int listArrowUpY() { return kListTop; }
inline int listArrowDownY() { return kListTop + kListArrowH + 4; }
inline int listActY() { return kListActY; }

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

AudioFileInfo files[kMaxListFiles];
int fileCount = 0;
int fileSel = 0;
int fileTop = 0;
char fileError[48] = {0};

struct MeterMark {
  int fill = -1;
  int hold = -1;
};

MeterMark idleMeter;
int idlePct = -1;
int idleHoldPct = -1;
bool idleClip = false;
bool idleSdReady = false;
int idleGpsDrawn = -1;  // -1 unknown; 0 none / 1 link / 2 fix
int idleBattDrawn = -1;  // -1 unknown; else percent 0–100, or -2 absent
int idleBattMvDrawn = -1;  // millivolts when showing voltage; -1 unknown
bool battShowVolts = false;
#if defined(BOARD_HASYOND35)
bool idleMuted = true;  // amp off by default — battery pillow
bool idleCapture = false;  // Standby until the user flips to Capture
#else
bool idleMuted = false;
bool idleCapture = true;
#endif
int idleVolume = 55;  // 0–100; amp is hot, default mid
int idleBrightness = 45;  // 0–100 backlight; full is for outdoors
bool idleVolDragging = false;
bool idleBlDragging = false;
int idleVolDrawn = -1;
int idleBlDrawn = -1;
bool idleMuteDrawn = true;
bool idleCaptureDrawn = true;
AudioInput idleInput = AudioInput::Mic;  // Hosyond default; CYD forces Line
bool idleInputDrawnMic = true;
bool savePngAlso = false;
bool chargeSavedCapture = false;
bool chargeAwaitLift = false;
Preferences idlePrefs;

void applyBrightness() {
  int b = 12 + (idleBrightness * 243) / 100;  // keep a usable minimum
  if (b < 12) {
    b = 12;
  }
  if (b > 255) {
    b = 255;
  }
  tft.setBrightness(static_cast<uint8_t>(b));
}

void applyCaptureMode();

void loadIdleAudioPrefs() {
  if (!idlePrefs.begin("cydsstv", true)) {
    return;
  }
#if defined(BOARD_HASYOND35)
  idleMuted = idlePrefs.getBool("mute", true);
  idleCapture = idlePrefs.getBool("capture", false);
  idleBrightness = idlePrefs.getInt("bl", 45);
#else
  idleMuted = idlePrefs.getBool("mute", false);
  idleCapture = idlePrefs.getBool("capture", true);
  idleBrightness = idlePrefs.getInt("bl", 70);
#endif
  idleVolume = idlePrefs.getInt("vol", 55);
  savePngAlso = idlePrefs.getBool("savePng", false);
  const int in = idlePrefs.getInt("input", audioInputHasMic() ? 0 : 1);
  idlePrefs.end();
  if (idleVolume < 0) {
    idleVolume = 0;
  }
  if (idleVolume > 100) {
    idleVolume = 100;
  }
  if (idleBrightness < 0) {
    idleBrightness = 0;
  }
  if (idleBrightness > 100) {
    idleBrightness = 100;
  }
  if (audioInputHasMic() && audioInputHasLine()) {
    idleInput = (in == 1) ? AudioInput::Line : AudioInput::Mic;
  } else if (audioInputHasMic()) {
    idleInput = AudioInput::Mic;
  } else {
    idleInput = AudioInput::Line;
  }
  audioSetInput(idleInput);
}

void saveIdleAudioPrefs() {
  if (!idlePrefs.begin("cydsstv", false)) {
    return;
  }
  idlePrefs.putBool("mute", idleMuted);
  idlePrefs.putInt("vol", idleVolume);
  idlePrefs.putBool("savePng", savePngAlso);
  idlePrefs.putInt("input", idleInput == AudioInput::Line ? 1 : 0);
  idlePrefs.putBool("capture", idleCapture);
  idlePrefs.putInt("bl", idleBrightness);
  idlePrefs.end();
}

lgfx::LovyanGFX& draw() {
#if defined(BOARD_HASYOND35)
  return gCanvasOk ? static_cast<lgfx::LovyanGFX&>(gCanvas) : static_cast<lgfx::LovyanGFX&>(tft);
#else
  return tft;
#endif
}
void markDirty() {
#if defined(BOARD_HASYOND35)
  gPresentDirty = true;
#endif
}

void markDirtyRows(int y0, int y1) {
#if defined(BOARD_HASYOND35)
  (void)y0;
  (void)y1;
  gPresentDirty = true;
#else
  (void)y0;
  (void)y1;
#endif
}

void present(bool force = false);  // defined below; presentFull needs the decl

// Abort any in-flight strip pass and push the whole soft-rotated frame now.
void presentFull() {
#if defined(BOARD_HASYOND35)
  gPresentBusy = false;
  gPresentPy = 0;
  gPresentDirty = true;
  present(true);
#endif
}

void present(bool force) {
#if defined(BOARD_HASYOND35)
  if (!gCanvasOk) {
    return;
  }
  static uint32_t lastMs = 0;
  const uint32_t now = millis();

  // Decode paints the canvas every scanline. A multi-tick strip present reads a
  // moving target → vertical blocks out of order, then DMA garbage. Always
  // finish the whole frame in one call, throttled to ~12 Hz while decoding.
  if (screen == Screen::Decode && !force) {
    if (!gPresentDirty) {
      return;
    }
    if (gPresentBusy) {
      // Drop the stale mid-frame pass; we'll push a coherent snapshot below.
      gPresentBusy = false;
      gPresentPy = 0;
    }
    if (static_cast<uint32_t>(now - lastMs) < 80u) {
      return;
    }
    force = true;
  }

  // Never restart a mid-frame pass when markDirty() fires (idle meter used to
  // reset py→0 every tick → only the left sliver updated, splash stuck).
  // Finish the current pass, then start another if still dirty.
  if (!gPresentBusy) {
    if (!(force || gPresentDirty)) {
      return;
    }
    const uint32_t minGap = 40u;
    if (!force && static_cast<uint32_t>(now - lastMs) < minGap) {
      return;
    }
    gPresentDirty = false;
    gPresentBusy = true;
    gPresentPy = 0;
    lastMs = now;
  }

  auto* src = static_cast<uint16_t*>(gCanvas.getBuffer());
  if (!src) {
    gPresentBusy = false;
    return;
  }

  // force: whole frame in this call. Otherwise one strip per UI tick.
  const int kStrip = (screen == Screen::Settings) ? 160 : 80;
  const int budget = force ? 480 : kStrip;
  // Ping-pong multi-row bands — fewer DMA setups than 1-line pushes, and
  // pushImage may still DMA from the buffer we just filled.
  constexpr int kBand = 8;
  static uint16_t bandA[320 * kBand];
  static uint16_t bandB[320 * kBand];
  static bool useA = true;
  const int pyEnd = gPresentPy + budget > 480 ? 480 : gPresentPy + budget;
  tft.setSwapBytes(false);
  tft.startWrite();
  if (kPanelSoftRotateDeg == 90.f) {
    for (int py0 = gPresentPy; py0 < pyEnd;) {
      const int h = (pyEnd - py0) > kBand ? kBand : (pyEnd - py0);
      uint16_t* band = useA ? bandA : bandB;
      useA = !useA;
      for (int i = 0; i < h; ++i) {
        const int py = py0 + i;
        uint16_t* line = band + i * 320;
        for (int px = 0; px < 320; ++px) {
          line[px] = src[(319 - px) * kScreenW + py];
        }
      }
      tft.waitDMA();
      tft.pushImage(0, py0, 320, h, band);
      py0 += h;
    }
  } else {
    for (int py0 = gPresentPy; py0 < pyEnd;) {
      const int h = (pyEnd - py0) > kBand ? kBand : (pyEnd - py0);
      uint16_t* band = useA ? bandA : bandB;
      useA = !useA;
      for (int i = 0; i < h; ++i) {
        const int py = py0 + i;
        uint16_t* line = band + i * 320;
        for (int px = 0; px < 320; ++px) {
          line[px] = src[px * kScreenW + (479 - py)];
        }
      }
      tft.waitDMA();
      tft.pushImage(0, py0, 320, h, band);
      py0 += h;
    }
  }
  tft.waitDMA();
  tft.endWrite();
  gPresentPy = pyEnd;
  if (gPresentPy >= 480) {
    gPresentBusy = false;
    gPresentPy = 0;
  }
#else
  (void)force;
#endif
}

#if defined(BOARD_HASYOND35)
constexpr bool kSwapBytes = false;
#else
constexpr bool kSwapBytes = true;
#endif
void applySwapBytes() {
  tft.setSwapBytes(kSwapBytes);
#if defined(BOARD_HASYOND35)
  if (gCanvasOk) {
    gCanvas.setSwapBytes(kSwapBytes);
  }
#endif
}

// Native RGB565 for pushImage. On Hosyond the sprite stores swap565; we pass
// native pixels with setSwapBytes(true) so LGFX converts the same way fillRect
// does. Hand-rolled byte-swap + memcpy produced purple/green SSTV while UI
// chrome (fillRect) looked fine.
inline uint16_t packCanvas565(uint8_t r, uint8_t g, uint8_t b) {
  return static_cast<uint16_t>(((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3));
}

#if defined(BOARD_HASYOND35)
void canvasPushRgb565Line(int y, const uint16_t* native565, int count) {
  if (!gCanvasOk || !native565 || count <= 0) {
    return;
  }
  if (y < 0 || y >= kScreenH) {
    return;
  }
  if (count > kScreenW) {
    count = kScreenW;
  }
  // Source is native RGB565; sprite framebuffer is swap565.
  gCanvas.setSwapBytes(true);
  gCanvas.pushImage(0, y, count, 1, native565);
  gCanvas.setSwapBytes(false);
}
#endif

void enterIdle();
void enterSettings(Tab start = Tab::Options);
void switchSettingsTab(Tab next);
void enterChargeMode();
void leaveChargeMode();
void drawStop();
#if defined(BOARD_HASYOND35)
void selectRailTab(Tab next);
void toggleBattDisplay();
#endif
void leaveImageView();
void showSplash();

void handleSerialChar(char c) {
  if (c == 's' || c == 'S') {
    Serial.println("key:s");
    if (screen == Screen::Charge) {
      leaveChargeMode();
    } else if (screen == Screen::Settings) {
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
#if defined(BOARD_HASYOND35)
  // WS2812 status later; keep compile/link clean for now.
  (void)r;
  (void)g;
  (void)b;
#else
  digitalWrite(kPinLedR, r ? LOW : HIGH);
  digitalWrite(kPinLedG, g ? LOW : HIGH);
  digitalWrite(kPinLedB, b ? LOW : HIGH);
#endif
}

bool readTouch(uint16_t& x, uint16_t& y) {
#if defined(BOARD_HASYOND35)
  int16_t tx = 0;
  int16_t ty = 0;
  if (!boardTouchRead(tx, ty)) {
    return false;
  }
  x = static_cast<uint16_t>(tx);
  y = static_cast<uint16_t>(ty);
  return true;
#else
  return tft.getTouch(&x, &y);
#endif
}

void armTouchSuppress() {
  // Only when a finger is actually down (gear tap). Boot enterIdle must NOT
  // arm this — that left suppress stuck if the controller reported a ghost.
  if (wasDown) {
    suppressTouchUntilUp = true;
    suppressTouchAt = millis();
  } else {
    suppressTouchUntilUp = false;
  }
}

bool touchSuppressed(bool down) {
  if (!suppressTouchUntilUp) {
    return false;
  }
  // Hard timeout — never lock out the panel permanently.
  if (!down || static_cast<uint32_t>(millis() - suppressTouchAt) > 400u) {
    suppressTouchUntilUp = false;
    wasDown = down;
    listTouching = false;
    idleVolDragging = false;
    return false;
  }
  return true;
}

bool takeTap(int& x, int& y) {
  uint16_t tx = 0;
  uint16_t ty = 0;
  const bool down = readTouch(tx, ty);
  if (touchSuppressed(down)) {
    return false;
  }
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

void drawGear(int cx, int cy, uint16_t color, float outer = 12.f) {
  auto& d = draw();
  // Cog: solid hub + rectangular teeth around the rim (not a ship wheel).
  constexpr int kTeeth = 8;
  const float inner = outer * (8.f / 12.f);
  constexpr float kToothW = 0.22f;  // half-width of each tooth in radians
  const int hole = static_cast<int>(outer * (4.f / 12.f) + 0.5f);
  d.fillCircle(cx, cy, static_cast<int>(inner + 0.5f), color);
  for (int i = 0; i < kTeeth; ++i) {
    const float a = i * (6.2831853f / kTeeth);
    const float c0 = cosf(a - kToothW);
    const float s0 = sinf(a - kToothW);
    const float c1 = cosf(a + kToothW);
    const float s1 = sinf(a + kToothW);
    const int x0 = cx + static_cast<int>(c0 * inner);
    const int y0 = cy + static_cast<int>(s0 * inner);
    const int x1 = cx + static_cast<int>(c1 * inner);
    const int y1 = cy + static_cast<int>(s1 * inner);
    const int x2 = cx + static_cast<int>(c1 * outer);
    const int y2 = cy + static_cast<int>(s1 * outer);
    const int x3 = cx + static_cast<int>(c0 * outer);
    const int y3 = cy + static_cast<int>(s0 * outer);
    d.fillTriangle(x0, y0, x1, y1, x2, y2, color);
    d.fillTriangle(x0, y0, x2, y2, x3, y3, color);
  }
  d.fillCircle(cx, cy, hole > 0 ? hole : 1, kBg);
}

// Compact microSD silhouette (body + bevel + contact notches).
void drawSdIcon(int cx, int cy, uint16_t color) {
  auto& d = draw();
  d.fillRoundRect(cx - 8, cy - 9, 16, 18, 2, color);
  d.fillTriangle(cx - 8, cy - 9, cx - 3, cy - 9, cx - 8, cy - 4, kBg);  // cut corner
  d.drawLine(cx - 8, cy - 4, cx - 3, cy - 9, color);
  for (int i = 0; i < 4; ++i) {
    d.fillRect(cx - 5 + i * 3, cy + 4, 2, 3, kBg);
  }
}

// Tiny satellite: body, solar wings, dish.
void drawSatIcon(int cx, int cy, uint16_t color) {
  auto& d = draw();
  d.fillRect(cx - 4, cy - 3, 8, 6, color);           // body
  d.fillRect(cx - 11, cy - 2, 6, 4, color);           // left wing
  d.fillRect(cx + 5, cy - 2, 6, 4, color);            // right wing
  d.drawLine(cx - 11, cy, cx - 5, cy, kBg);
  d.drawLine(cx + 5, cy, cx + 11, cy, kBg);
  d.drawCircle(cx + 2, cy - 7, 3, color);             // dish
  d.drawLine(cx + 1, cy - 4, cx + 2, cy - 5, color);
}

// Battery body + nub; fill width tracks percent. Label drawn by caller.
void drawBattIcon(int cx, int cy, int pct, uint16_t outline, uint16_t fill) {
  auto& d = draw();
  constexpr int kW = 18;
  constexpr int kH = 10;
  const int x0 = cx - kW / 2;
  const int y0 = cy - kH / 2;
  d.drawRoundRect(x0, y0, kW, kH, 1, outline);
  d.fillRect(x0 + kW, y0 + 2, 2, kH - 4, outline);  // positive nub
  int inner = (kW - 4) * pct / 100;
  if (pct > 0 && inner < 1) {
    inner = 1;
  }
  if (inner > 0) {
    d.fillRect(x0 + 2, y0 + 2, inner, kH - 4, fill);
  }
}

uint16_t battUiColor(int pct) {
  if (pct <= 15) {
    return kRed;
  }
  if (pct <= 35) {
    return kYellow;
  }
  return kGreen;
}

int gpsUiState() {
  int y, mo, d, h, mi, s;
  if (gpsClock(y, mo, d, h, mi, s)) {
    return 2;
  }
  if (gpsLinkUp()) {
    return 1;
  }
  return 0;
}

uint16_t gpsUiColor(int state) {
  if (state >= 2) {
    return kGreen;
  }
  if (state == 1) {
    return kGpsBlue;
  }
  return kRed;
}

#if defined(BOARD_HASYOND35)
// Large rail glyphs (~36 px) centered on the square hit target.
void drawMicIcon(int cx, int cy, uint16_t color) {
  auto& d = draw();
  // Solid capsule mic + yoke + stand + base.
  d.fillRoundRect(cx - 7, cy - 14, 14, 18, 7, color);
  d.fillRect(cx - 12, cy - 2, 3, 10, color);
  d.fillRect(cx + 9, cy - 2, 3, 10, color);
  d.fillRect(cx - 12, cy + 6, 24, 3, color);
  d.fillRect(cx - 1, cy + 9, 3, 7, color);
  d.fillRect(cx - 9, cy + 15, 18, 3, color);
}

void drawImageIcon(int cx, int cy, uint16_t color) {
  auto& d = draw();
  constexpr int kW = 34;
  constexpr int kH = 26;
  const int x0 = cx - kW / 2;
  const int y0 = cy - kH / 2;
  d.drawRoundRect(x0, y0, kW, kH, 3, color);
  d.drawRoundRect(x0 + 1, y0 + 1, kW - 2, kH - 2, 2, color);
  d.fillTriangle(cx - 10, cy + 8, cx - 2, cy - 4, cx + 6, cy + 8, color);
  d.fillCircle(cx + 9, cy - 4, 4, color);
}

void drawMusicFolderIcon(int cx, int cy, uint16_t color, uint16_t note) {
  auto& d = draw();
  constexpr int kW = 34;
  constexpr int kH = 24;
  const int x0 = cx - kW / 2;
  const int y0 = cy - kH / 2 + 2;
  // Solid folder.
  d.fillRect(x0, y0, kW, kH - 4, color);
  d.fillRect(x0, y0 - 6, 14, 6, color);
  // Solid contrasting music note on top of the folder.
  const int nx = cx + 2;
  const int ny = cy + 5;
  d.fillCircle(nx, ny, 5, note);
  d.fillRect(nx + 3, ny - 15, 4, 17, note);
  d.fillTriangle(nx + 7, ny - 15, nx + 15, ny - 10, nx + 7, ny - 7, note);
}

void drawRailBattery(bool force) {
  auto& d = draw();
  const bool have = batteryAvailable();
  const int pct = have ? batteryPercent() : -2;
  const int mv = have ? static_cast<int>(batteryVolts() * 100.f + 0.5f) : -1;
  if (!force && pct == idleBattDrawn && mv == idleBattMvDrawn) {
    return;
  }
  d.fillRect(railX(), 0, kRailW, kRailBattH, kBlack);
  if (have && pct >= 0) {
    const uint16_t col = battUiColor(pct);
    const int cx = railX() + kRailW / 2;
    drawBattIcon(cx, 14, pct, col, col);
    char buf[12];
    if (battShowVolts) {
      std::snprintf(buf, sizeof(buf), "%d.%02dV", mv / 100, mv % 100);
    } else {
      std::snprintf(buf, sizeof(buf), "%d%%", pct);
    }
    d.setFont(&fonts::Font0);
    d.setTextColor(col, kBlack);
    d.setTextDatum(textdatum_t::middle_center);
    d.drawString(buf, cx, 36);
    d.setTextDatum(textdatum_t::top_left);
  }
  idleBattDrawn = pct;
  idleBattMvDrawn = mv;
  markDirty();
}

void drawSideRail(Tab active) {
  auto& d = draw();
  d.fillRect(railX(), 0, kRailW, kScreenH, kBlack);
  idleBattDrawn = -1;
  idleBattMvDrawn = -1;
  drawRailBattery(true);
  for (int i = 0; i < kTabCount; ++i) {
    const int bx = railX() + (kRailW - kRailBtn) / 2;
    const int by = railBtnY(i);
    const bool on = kTabs[i] == active;
    const uint16_t face = on ? kTeal : 0x2104;
    d.fillRoundRect(bx, by, kRailBtn, kRailBtn, 8, face);
    d.drawRoundRect(bx, by, kRailBtn, kRailBtn, 8, on ? kCyan : 0x39C7);
    const int cx = bx + kRailBtn / 2;
    const int cy = by + kRailBtn / 2;
    const uint16_t ic = on ? kBlack : kText;
    if (kTabs[i] == Tab::Main) {
      drawMicIcon(cx, cy, ic);
    } else if (kTabs[i] == Tab::Images) {
      drawImageIcon(cx, cy, ic);
    } else if (kTabs[i] == Tab::Files) {
      // Folder in icon color; solid contrasting note (not an outline).
      drawMusicFolderIcon(cx, cy, ic, on ? face : kCyan);
    } else {
      drawGear(cx, cy, ic, 15.f);
      d.fillCircle(cx, cy, 5, face);
    }
  }
}

void toggleBattDisplay() {
  if (!batteryAvailable()) {
    return;
  }
  battShowVolts = !battShowVolts;
  idleBattDrawn = -1;
  idleBattMvDrawn = -1;
  drawRailBattery(true);
}
#endif

// Hosyond content top: [GPS][SD] … brand. Battery lives in the rail.
// CYD: status + gear on the right.
void drawIdleHeaderIcons(bool force) {
  auto& d = draw();
  const bool sd = storageReady();
  const int gps = gpsUiState();
#if defined(BOARD_HASYOND35)
  if (!force && sd == idleSdReady && gps == idleGpsDrawn) {
    drawRailBattery(false);
    return;
  }
#else
  const int batt = batteryAvailable() ? batteryPercent() : -2;
  if (!force && sd == idleSdReady && gps == idleGpsDrawn && batt == idleBattDrawn) {
    return;
  }
#endif

#if defined(BOARD_HASYOND35)
  constexpr int kIconY = 20;
  d.fillRect(0, 0, contentW(), kTopBarH, kBg);
  drawSatIcon(22, kIconY, gpsUiColor(gps));
  if (sd) {
    drawSdIcon(50, kIconY, kText);
  }
  d.setFont(&fonts::Font2);
  d.setTextColor(kTeal, kBg);
  d.setTextDatum(textdatum_t::middle_center);
  d.drawString("CYD SSTV", contentW() / 2, 12);
  d.setFont(&fonts::Font0);
  d.setTextColor(kDim, kBg);
  d.drawString("by KM7DOS", contentW() / 2, 28);
  d.setTextDatum(textdatum_t::top_left);
  drawRailBattery(force);
#else
  constexpr int kGearX = kScreenW - 20;
  constexpr int kGearY = 20;
  constexpr int kSdX = kScreenW - 48;
  constexpr int kGpsX = kScreenW - 76;
  constexpr int kIconY = 20;
  d.fillRect(kScreenW - 96, 4, 72, 34, kBg);
  drawSatIcon(kGpsX, kIconY, gpsUiColor(gps));
  if (sd) {
    drawSdIcon(kSdX, kIconY, kText);
  }
  drawGear(kGearX, kGearY, kText);
  idleBattDrawn = batt;
#endif
  idleSdReady = sd;
  idleGpsDrawn = gps;
  markDirty();
}

// Meter colour bands (percent of fill width) — keep labels in sync with these.
constexpr int kMeterGreenPct = 55;
constexpr int kMeterYellowPct = 80;

void drawMeterScaleLabels(int meterX, int meterW, int labelY) {
  auto& d = draw();
  const int span = meterW - 2;
  const int x0 = meterX + 1;
  const int xYellow = x0 + span * kMeterGreenPct / 100;
  const int xClip = x0 + span * kMeterYellowPct / 100;
  d.setFont(&fonts::Font0);
  d.setTextColor(kDim, kBg);
  d.fillRect(meterX, labelY, meterW, 12, kBg);
  d.drawString("0", x0, labelY);
  d.drawString("yellow", xYellow, labelY);
  d.drawString("clip", xClip, labelY);
}

void drawMeter(int x, int y, int w, int h, float level, float holdLevel, MeterMark& mark) {
  auto& d = draw();
  if (level < 0.f) {
    level = 0.f;
  }
  if (level > 1.f) {
    level = 1.f;
  }
  if (holdLevel < 0.f) {
    holdLevel = 0.f;
  }
  if (holdLevel > 1.f) {
    holdLevel = 1.f;
  }
  const int span = w - 2;
  int fill = static_cast<int>(level * span);
  if (fill > span) {
    fill = span;
  }
  fill &= ~3;
  int hold = static_cast<int>(holdLevel * span + 0.5f);
  if (hold > span - 1) {
    hold = span - 1;
  }
  if (hold < 0) {
    hold = 0;
  }
  const int greenEnd = span * kMeterGreenPct / 100;
  const int yellowEnd = span * kMeterYellowPct / 100;
  constexpr uint16_t track = 0x1082;
  if (mark.fill < 0) {
    d.drawRect(x, y, w, h, kDim);
    d.fillRect(x + 1, y + 1, span, h - 2, track);
    mark.fill = 0;
    mark.hold = -1;
  }

  auto colorAt = [&](int px) -> uint16_t {
    if (px < greenEnd) {
      return kGreen;
    }
    if (px < yellowEnd) {
      return kYellow;
    }
    return kRed;
  };

  // Erase previous hold tick (restore bar or track under it).
  if (mark.hold >= 0 && mark.hold != hold) {
    const uint16_t under = (mark.hold < mark.fill) ? colorAt(mark.hold) : track;
    d.fillRect(x + 1 + mark.hold, y + 1, 2, h - 2, under);
  }

  if (fill != mark.fill) {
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
  }

  // Peak-hold tick (last ~3 s) — always on top.
  d.fillRect(x + 1 + hold, y + 1, 2, h - 2, kText);
  mark.hold = hold;
  markDirty();
}

void gpsLine(char* out, size_t n) {
  int year, month, day, hour, minute, second;
  if (gpsClock(year, month, day, hour, minute, second)) {
    std::snprintf(out, n, "GPS %02d:%02d:%02d UTC", hour, minute, second);
  } else if (gpsLinkUp()) {
    // Serial link OK; time fix needs satellites (indoors is often slow/impossible).
    std::snprintf(out, n, "GPS no fix — try outdoors");
  } else {
    // No NMEA bytes at all — not an indoor-sky problem; wiring/baud.
    std::snprintf(out, n, "GPS no data — swap TX/RX?");
  }
}

// Save when we have a useful fraction of the frame; a few slanted lines from
// a false End are not worth keeping.
void settleImage(bool allowSave) {
  if (!bmp.isOpen() && !imageOpen) {
    imageOpen = false;
    return;
  }
  const int rows = bmp.rows();
  const int expect = bmp.height();
  // Keep partials — operators want whatever came down. Only skip empty files.
  if (allowSave && rows > 0) {
    char pathCopy[80];
    std::snprintf(pathCopy, sizeof(pathCopy), "%s", bmp.path()[0] ? bmp.path() : savedPath);
    bmp.close();
    imageOpen = false;
    bool pngOk = false;
    if (savePngAlso) {
      pngOk = savePngAlongsideBmp(pathCopy);
    }
    const char* base = std::strrchr(pathCopy, '/');
    base = base ? base + 1 : pathCopy;
    if (savePngAlso && pngOk) {
      std::snprintf(toast, sizeof(toast), "Saved %s + PNG", base);
    } else if (savePngAlso && !pngOk) {
      std::snprintf(toast, sizeof(toast), "Saved %s (PNG failed)", base);
    } else {
      std::snprintf(toast, sizeof(toast), "Saved %s", base);
    }
    Serial.printf("Saved %s (%d/%d rows)\n", pathCopy, rows, expect);
    return;
  }
  bmp.abort();
  imageOpen = false;
  savedPath[0] = 0;
  if (allowSave) {
    std::snprintf(toast, sizeof(toast), "Not saved");
  }
}

void applyIdleMonitor() {
  // Mute always kills the PA (and DAC). Live line-in decode can monitor when
  // unmuted so you can aim by ear; mic never monitors (feedback).
  if (idleMuted || !idleCapture) {
    audioSetMonitor(false, 0);
    return;
  }
  const bool liveListen =
      screen == Screen::Idle || (screen == Screen::Decode && !cameFromFile && !offline.running());
  const bool lineIn = audioGetInput() == AudioInput::Line;
  audioSetMonitor(liveListen && lineIn, idleVolume);
}

void applyCaptureMode() {
  audioSetCaptureEnabled(idleCapture);
  const bool live = (screen == Screen::Idle && idleCapture) ||
                    (screen == Screen::Decode && !cameFromFile && !offline.running() && idleCapture);
  pipelineSetLive(live);
  if (screen == Screen::Idle && !idleCapture) {
    pipelineDecoder().reset();
  }
  applyIdleMonitor();
}

void enterChargeMode() {
  chargeSavedCapture = idleCapture;
  idleCapture = false;
  screen = Screen::Charge;
  holding = false;
  idleDrawn = false;
  settingsDrawn = false;
  idleVolDragging = false;
  idleBlDragging = false;
  listTouching = false;
  armTouchSuppress();
  pipelineDecoder().reset();
  pipelineSetLive(false);
  audioSetCaptureEnabled(false);
  audioSetMonitor(false, 0);
  applyIdleMonitor();

  auto& d = draw();
  d.fillScreen(kBlack);
  d.setFont(&fonts::Font2);
  d.setTextColor(kDim, kBlack);
  d.setTextDatum(textdatum_t::middle_center);
  d.drawString("Charging mode", contentW() / 2, kScreenH / 2 - 14);
  d.setFont(&fonts::Font0);
  d.drawString("Tap screen to wake", contentW() / 2, kScreenH / 2 + 12);
  d.setTextDatum(textdatum_t::top_left);
  markDirty();
  present(true);
  // Brief dim so the hint is readable, then kill the backlight.
  tft.setBrightness(36);
  delay(1100);
  tft.setBrightness(0);

  chargeAwaitLift = true;
#if defined(BOARD_HASYOND35)
  pinMode(kPinTpIrq, INPUT);
#endif
  Serial.println("UI charging mode — tap to wake");
}

void leaveChargeMode() {
  idleCapture = chargeSavedCapture;
  chargeAwaitLift = false;
  applyBrightness();
  enterIdle();
  Serial.println("UI left charging mode");
}

void pollChargeMode() {
  uint16_t tx = 0;
  uint16_t ty = 0;
  const bool down = readTouch(tx, ty);
  (void)touchSuppressed(down);  // clear entry-finger suppress

  // Ignore the finger that pressed the button until it lifts.
  if (chargeAwaitLift) {
    if (!down) {
      chargeAwaitLift = false;
      wasDown = false;
    }
#if defined(BOARD_HASYOND35)
    esp_sleep_disable_wakeup_source(ESP_SLEEP_WAKEUP_ALL);
    esp_sleep_enable_timer_wakeup(100000);  // 100 ms
    esp_light_sleep_start();
#else
    delay(40);
#endif
    return;
  }

  if (down) {
    leaveChargeMode();
    return;
  }

#if defined(BOARD_HASYOND35)
  // Light sleep until touch IRQ asserts or a short timer.
  esp_sleep_disable_wakeup_source(ESP_SLEEP_WAKEUP_ALL);
  gpio_wakeup_enable(static_cast<gpio_num_t>(kPinTpIrq), GPIO_INTR_LOW_LEVEL);
  esp_sleep_enable_gpio_wakeup();
  esp_sleep_enable_timer_wakeup(1000000);  // 1 s — battery poll cadence
  esp_light_sleep_start();
#else
  delay(50);
#endif
}

void enterIdle() {
  screen = Screen::Idle;
  tab = Tab::Main;
  holding = false;
  settleImage(false);
  idleDrawn = false;
  settingsDrawn = false;
  idleVolDragging = false;
  idleBlDragging = false;
  listTouching = false;
  listMoved = false;
  armTouchSuppress();
  pipelineDecoder().reset();
  applyCaptureMode();
  markDirty();
}

void enterSettings(Tab start) {
  if (start == Tab::Main) {
    enterIdle();
    return;
  }
  screen = Screen::Settings;
  tab = start;
  holding = false;
  settleImage(false);
  toastUntil = 0;
  toast[0] = 0;
  settingsDrawn = false;
  fileError[0] = 0;
  deleteConfirm = false;
  listTouching = false;
  listMoved = false;
  listArrowDir = 0;
  armTouchSuppress();
  audioSetMonitor(false, 0);
  // Live mic must not keep painting decode lines over the file menu.
  pipelineSetLive(false);
  pipelineDecoder().reset();
  // Drop any late Line/End events still queued from the finished decode.
  PipeEvent stale;
  while (pipelinePoll(stale)) {
  }
  markDirty();
}

void switchSettingsTab(Tab next) {
  if (next == Tab::Main) {
    if (screen != Screen::Idle) {
      enterIdle();
    }
    return;
  }
  if (screen != Screen::Settings) {
    enterSettings(next);
    return;
  }
  if (next == tab) {
    return;
  }
  tab = next;
  fileError[0] = 0;
  deleteConfirm = false;
  settingsDrawn = false;
  markDirty();
}

#if defined(BOARD_HASYOND35)
void selectRailTab(Tab next) {
  switchSettingsTab(next);
}
#endif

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
  applyIdleMonitor();
  draw().fillScreen(kBlack);
  settingsDrawn = false;
  idleDrawn = false;
  stopPainted = false;
  toastPainted = false;
  readPct = -1;
  readWasScan = false;
  drawStop();
  stopPainted = true;
  // One-shot soft-rotate so the decode screen isn't painted in crawling strips.
  presentFull();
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
  return draw().color565(r, g, b);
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
  draw().waitDMA();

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
  applySwapBytes();
  auto& d = draw();
  for (int px = x0; px < x1; ++px) {
    d.pushImage(px, 0, 1, kScreenH, pix);
  }
#else
  // Landscape: normal horizontal scanlines (CYD 320x240 or Hosyond canvas 480x320).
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
    pix[x] = packCanvas565(p[0], p[1], p[2]);
  }
#if defined(BOARD_HASYOND35)
  for (int y = y0; y < y1; ++y) {
    canvasPushRgb565Line(y, pix, kScreenW);
  }
  markDirtyRows(y0, y1);
#else
  applySwapBytes();
  auto& d = draw();
  for (int y = y0; y < y1; ++y) {
    d.pushImage(0, y, kScreenW, 1, pix);
  }
#endif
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
    // STOP is painted once on Lock/enterDecode. Per-line markDirty/drawStop
    // forced full soft-rotate presents and made offline decode crawl.
    return;
  }
  if (ev.kind == PipeKind::End) {
    settleImage(true);
    // No file was opened when the card is missing — say so explicitly.
    if (!toast[0] && emitted > 0 && !storageReady()) {
      std::snprintf(toast, sizeof(toast), "No SD — not saved");
    }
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

// Main-screen meter + backlight + Standby/Capture. Mute/Vol live in Settings.
constexpr int kMeterX = 16;
constexpr int kMeterY = 112;
constexpr int kMeterH = 28;
#if defined(BOARD_HASYOND35)
constexpr int kMeterW = kScreenW - kRailW - 32;
constexpr int kBlX = 16;
constexpr int kBlY = 210;
constexpr int kBlW = kScreenW - kRailW - kBlX - 16;
constexpr int kModeY = 268;
#else
constexpr int kMeterW = kScreenW - 32;
constexpr int kBlX = 16;
constexpr int kBlY = 176;
constexpr int kBlW = kScreenW - kBlX - 16;
constexpr int kModeY = 208;
#endif
constexpr int kBlH = 22;
constexpr int kModeW = 72;
constexpr int kModeH = 28;
constexpr int kModeKnob = 24;
inline int modeTrackX() { return (contentW() - kModeW) / 2; }
inline int meterCenterX() { return kMeterX + kMeterW / 2; }
inline int blCenterX() { return kBlX + kBlW / 2; }

// Settings Options: mute / volume (and Mic/Line when both exist).
constexpr int kMuteX = 16;
constexpr int kMuteY = 100;
constexpr int kMuteBox = 22;
constexpr int kVolX = 16;
constexpr int kVolY = 168;
constexpr int kChargeBtnY = 236;
constexpr int kChargeBtnH = 36;
#if defined(BOARD_HASYOND35)
constexpr int kVolW = kScreenW - kRailW - kVolX - 16;
#else
constexpr int kVolW = kScreenW - kVolX - 16;
#endif
constexpr int kVolH = 22;
constexpr int kInSwX = 16;
constexpr int kInSwY = 130;
constexpr int kInSwW = 56;
constexpr int kInSwH = 22;
constexpr int kInSwKnob = 18;
inline int volCenterX() { return kVolX + kVolW / 2; }

void drawCaptureModeSwitch(bool force) {
  if (!force && idleCaptureDrawn == idleCapture) {
    return;
  }
  auto& d = draw();
  const int tx = modeTrackX();
  d.fillRect(tx - 70, kModeY - 4, kModeW + 140, kModeH + 8, kBg);
  d.setFont(&fonts::Font0);
  d.setTextColor(idleCapture ? kDim : kText, kBg);
  d.setTextDatum(textdatum_t::middle_right);
  d.drawString("Standby", tx - 8, kModeY + kModeH / 2);
  d.setTextColor(idleCapture ? kText : kDim, kBg);
  d.setTextDatum(textdatum_t::middle_left);
  d.drawString("Capture", tx + kModeW + 8, kModeY + kModeH / 2);
  d.setTextDatum(textdatum_t::top_left);
  d.fillRoundRect(tx, kModeY, kModeW, kModeH, kModeH / 2, idleCapture ? kTeal : 0x2945);
  d.drawRoundRect(tx, kModeY, kModeW, kModeH, kModeH / 2, kText);
  const int knobX = idleCapture ? (tx + kModeW - kModeKnob - 2) : (tx + 2);
  d.fillRoundRect(knobX, kModeY + 2, kModeKnob, kModeH - 4, (kModeH - 4) / 2, kText);
  idleCaptureDrawn = idleCapture;
  markDirty();
}

void drawBacklightSlider(bool force) {
  if (!force && idleBlDrawn == idleBrightness) {
    return;
  }
  auto& d = draw();
  d.fillRect(kBlX, kBlY - 18, kBlW, kBlH + 24, kBg);
  d.setFont(&fonts::Font0);
  d.setTextColor(kDim, kBg);
  d.setTextDatum(textdatum_t::middle_center);
  char buf[24];
  std::snprintf(buf, sizeof(buf), "Backlight  %d%%", idleBrightness);
  d.drawString(buf, blCenterX(), kBlY - 10);
  d.setTextDatum(textdatum_t::top_left);
  d.drawRoundRect(kBlX, kBlY, kBlW, kBlH, 3, kDim);
  const int fill = (idleBrightness * (kBlW - 4)) / 100;
  if (fill > 0) {
    d.fillRoundRect(kBlX + 2, kBlY + 2, fill, kBlH - 4, 2, kCyan);
  }
  idleBlDrawn = idleBrightness;
  markDirty();
}

void drawIdle(bool full) {
  auto& d = draw();
  if (full) {
    d.fillScreen(kBg);
#if !defined(BOARD_HASYOND35)
    d.setFont(&fonts::Font2);
    d.setTextColor(kTeal, kBg);
    d.drawString("CYD SSTV", 12, 6);
    d.setFont(&fonts::Font0);
    d.drawString("by KM7DOS", 12, 28);
#endif
    idleSdReady = !storageReady();  // force icon redraw
    idleGpsDrawn = -1;
    idleBattDrawn = -1;
    drawIdleHeaderIcons(true);
#if defined(BOARD_HASYOND35)
    drawSideRail(Tab::Main);
#endif
    d.setFont(&fonts::Font0);
    d.setTextColor(kDim, kBg);
    d.drawString(idleCapture ? "AUDIO LEVEL" : "STANDBY — MIC OFF", 12, 50);
    drawMeterScaleLabels(kMeterX, kMeterW, kMeterY + kMeterH + 8);
    idleMeter.fill = -1;
    idleMeter.hold = -1;
    idlePct = -1;
    idleHoldPct = -1;
    idleClip = false;
    idleBlDrawn = -1;
    idleCaptureDrawn = !idleCapture;
    idleDrawn = true;
    drawBacklightSlider(true);
    drawCaptureModeSwitch(true);
    markDirty();
  }
  const AudioLevels levels = audioLevels();
  int pct = idleCapture ? static_cast<int>(levels.peak * 100.f + 0.5f) : 0;
  int holdPct = idleCapture ? static_cast<int>(levels.hold * 100.f + 0.5f) : 0;
  if (pct < 0) {
    pct = 0;
  }
  if (pct > 150) {
    pct = 150;
  }
  pct &= ~3;
  if (holdPct < 0) {
    holdPct = 0;
  }
  if (holdPct > 150) {
    holdPct = 150;
  }
  holdPct &= ~1;
  if (pct != idlePct || holdPct != idleHoldPct || levels.clip != idleClip) {
    char buf[24];
    std::snprintf(buf, sizeof(buf), "%d%%", pct);
    d.fillRect(kMeterX, kMeterY - 48, kMeterW, 46, kBg);
    d.setTextDatum(textdatum_t::middle_center);
    d.setFont(&fonts::Font4);
    d.setTextColor((idleCapture && levels.clip) ? kRed : kText, kBg);
    d.drawString(buf, meterCenterX(), kMeterY - 34);
    d.setFont(&fonts::Font0);
    d.setTextColor(kDim, kBg);
    char holdBuf[24];
    std::snprintf(holdBuf, sizeof(holdBuf), "pk %d%%", holdPct);
    d.drawString(holdBuf, meterCenterX(), kMeterY - 14);
    if (idleCapture && levels.clip) {
      d.setFont(&fonts::Font2);
      d.setTextColor(kRed, kBg);
      d.drawString("CLIP", meterCenterX() + 70, kMeterY - 34);
    }
    d.setTextDatum(textdatum_t::top_left);
    idlePct = pct;
    idleHoldPct = holdPct;
    idleClip = idleCapture && levels.clip;
    static uint32_t meterDirtyAt = 0;
    if (static_cast<uint32_t>(millis() - meterDirtyAt) >= 120u) {
      meterDirtyAt = millis();
      markDirty();
    }
  }
  drawMeter(kMeterX, kMeterY, kMeterW, kMeterH, idleCapture ? levels.peak : 0.f,
            idleCapture ? levels.hold : 0.f, idleMeter);
  drawBacklightSlider(false);
  drawCaptureModeSwitch(false);
  drawIdleHeaderIcons(false);
}

void setIdleBrightnessFromX(int x) {
  int v = ((x - kBlX) * 100) / kBlW;
  if (v < 0) {
    v = 0;
  }
  if (v > 100) {
    v = 100;
  }
  if (v != idleBrightness) {
    idleBrightness = v;
    applyBrightness();
  }
}

void setSettingsVolumeFromX(int x) {
  int v = ((x - kVolX) * 100) / kVolW;
  if (v < 0) {
    v = 0;
  }
  if (v > 100) {
    v = 100;
  }
  if (v != idleVolume) {
    idleVolume = v;
    applyIdleMonitor();
    idleVolDrawn = -1;
  }
}

void pollIdleControls() {
  uint16_t tx = 0;
  uint16_t ty = 0;
  const bool down = readTouch(tx, ty);
  if (touchSuppressed(down)) {
    return;
  }
  const int x = static_cast<int>(tx);
  const int y = static_cast<int>(ty);
  if (!down) {
    if (wasDown && idleBlDragging) {
      idleBlDragging = false;
    }
    wasDown = false;
    return;
  }

#if defined(BOARD_HASYOND35)
  if (!wasDown && x >= railX() && millis() - lastTapMs > 220) {
    lastTapMs = millis();
    if (railBattHit(x, y)) {
      toggleBattDisplay();
    } else {
      selectRailTab(railTabAt(x, y));
    }
    wasDown = true;
    return;
  }
  if (x >= railX()) {
    wasDown = true;
    return;
  }
#endif

  if (idleBlDragging || (y >= kBlY - 8 && y <= kBlY + kBlH + 8 && x >= kBlX - 8 && x < contentW())) {
    idleBlDragging = true;
    setIdleBrightnessFromX(x);
    wasDown = true;
    return;
  }

  if (!wasDown && millis() - lastTapMs > 220) {
    lastTapMs = millis();
#if !defined(BOARD_HASYOND35)
    if (x >= kScreenW - 40 && y <= 44) {
      enterSettings();
      wasDown = true;
      return;
    }
#endif
    const int mx = modeTrackX();
    if (y >= kModeY - 4 && y <= kModeY + kModeH + 8 && x >= mx - 70 && x <= mx + kModeW + 70) {
      idleCapture = !idleCapture;
      applyCaptureMode();
      idleCaptureDrawn = !idleCapture;
      idleDrawn = false;  // refresh STANDBY / AUDIO LEVEL label
      markDirty();
    }
  }
  wasDown = true;
}

void onStorageChanged() {
  if (screen == Screen::View && !storageReady()) {
    leaveImageView();
  }
  if (screen == Screen::Settings && (tab == Tab::Files || tab == Tab::Images)) {
    deleteConfirm = false;
    fileError[0] = 0;
    if (!storageReady()) {
      fileCount = 0;
      fileSel = 0;
      fileTop = 0;
    }
    settingsDrawn = false;
  }
}

void clampFileSel() {
  if (fileSel >= fileCount) {
    fileSel = fileCount > 0 ? fileCount - 1 : 0;
  }
  if (fileSel < 0) {
    fileSel = 0;
  }
  if (fileTop > fileSel) {
    fileTop = fileSel;
  }
  if (fileCount == 0) {
    fileTop = 0;
  }
}

void rescanFiles() {
  fileCount = listAudioFiles(files, kMaxListFiles);
  clampFileSel();
}

void rescanImages() {
  fileCount = listImageFiles(files, kMaxListFiles);
  clampFileSel();
}

void drawSettingsChrome() {
  auto& d = draw();
#if defined(BOARD_HASYOND35)
  // Same shell as capture: shared header + rail; content swaps in place.
  d.fillRect(0, 0, contentW(), kScreenH, kPanel);
  idleSdReady = !storageReady();
  idleGpsDrawn = -1;
  drawIdleHeaderIcons(true);
  drawSideRail(tab);
#else
  constexpr uint16_t kTabRail = kBlack;
  constexpr uint16_t kTabOff = 0x2945;
  constexpr uint16_t kTabLine = kCyan;
  const int labelPad[kTabCount] = {10, 16, 4};  // Images/Files/Settings

  d.fillScreen(kPanel);
  d.fillRect(0, 0, kScreenW, 36, kBg);
  d.fillRect(0, 36, kScreenW, kTabSeam - 36, kTabRail);
  d.setFont(&fonts::Font2);
  d.setTextColor(kText, kBg);
  d.drawString("Menu", 10, 8);
  d.fillRoundRect(kScreenW - 42, 4, 38, 28, 4, kRed);
  d.setTextColor(kText, kRed);
  d.drawString("X", kScreenW - 30, 8);

  d.drawFastHLine(0, kTabSeam, kScreenW, kTabLine);

  const int sel = tabIndexOf(tab);
  for (int i = 0; i < kTabCount; ++i) {
    if (i == sel) {
      continue;
    }
    const int x = kTabX0 + i * (kTabW + kTabGap);
    d.fillRoundRect(x, kTabY + 4, kTabW, kTabH - 4, 5, kTabOff);
    d.drawRoundRect(x, kTabY + 4, kTabW, kTabH - 4, 5, 0x39C7);
    d.setTextColor(kDim, kTabOff);
    d.drawString(kTabLabels[i], x + labelPad[i], kTabY + 10);
  }

  const int sx = kTabX0 + sel * (kTabW + kTabGap);
  d.fillRoundRect(sx, kTabY, kTabW, kTabH + 6, 6, kPanel);
  d.fillRect(sx, kTabSeam - 1, kTabW, 8, kPanel);
  d.drawFastVLine(sx, kTabY + 3, kTabSeam - (kTabY + 3) + 1, kTabLine);
  d.drawFastVLine(sx + kTabW - 1, kTabY + 3, kTabSeam - (kTabY + 3) + 1, kTabLine);
  d.drawFastHLine(sx + 3, kTabY, kTabW - 6, kTabLine);
  d.drawLine(sx, kTabY + 3, sx + 3, kTabY, kTabLine);
  d.drawLine(sx + kTabW - 1, kTabY + 3, sx + kTabW - 4, kTabY, kTabLine);
  d.setTextColor(kText, kPanel);
  d.drawString(kTabLabels[sel], sx + labelPad[sel], kTabY + 8);
#endif
  markDirty();
}

void drawSettingsInputSwitch() {
  if (!audioInputHasMic() || !audioInputHasLine()) {
    return;
  }
  auto& d = draw();
  const bool mic = idleInput == AudioInput::Mic;
  d.fillRect(kInSwX, kInSwY - 14, 200, kInSwH + 20, kPanel);
  d.setFont(&fonts::Font0);
  d.setTextColor(kDim, kPanel);
  d.drawString("Mic", kInSwX, kInSwY - 12);
  d.drawString("Line", kInSwX + kInSwW + 8, kInSwY - 12);
  d.fillRoundRect(kInSwX, kInSwY, kInSwW, kInSwH, kInSwH / 2, mic ? kTeal : kCyan);
  d.drawRoundRect(kInSwX, kInSwY, kInSwW, kInSwH, kInSwH / 2, kText);
  const int knobX = mic ? (kInSwX + 2) : (kInSwX + kInSwW - kInSwKnob - 2);
  d.fillRoundRect(knobX, kInSwY + 2, kInSwKnob, kInSwH - 4, (kInSwH - 4) / 2, kText);
  d.setTextColor(kDim, kPanel);
  d.drawString(mic ? "speaker off" : "monitor on", kInSwX + kInSwW + 10, kInSwY + 6);
  idleInputDrawnMic = mic;
}

void drawSettingsMuteVolume(bool force) {
  auto& d = draw();
  const bool volLive = audioInputHasLine() && idleInput == AudioInput::Line && !idleMuted;
  if (force || idleMuteDrawn != idleMuted) {
    d.fillRect(kMuteX, kMuteY - 2, 120, kMuteBox + 6, kPanel);
    // Match the PNG checkbox: rounded outline, cyan fill when on.
    d.drawRoundRect(kMuteX, kMuteY, kMuteBox, kMuteBox, 3, kText);
    if (idleMuted) {
      d.fillRoundRect(kMuteX + 4, kMuteY + 4, kMuteBox - 8, kMuteBox - 8, 2, kCyan);
    }
    d.setFont(&fonts::Font2);
    d.setTextColor(kText, kPanel);
    d.drawString("Mute", kMuteX + kMuteBox + 12, kMuteY + 2);
    idleMuteDrawn = idleMuted;
    markDirty();
  }
  if (force || idleVolDrawn != idleVolume) {
    d.fillRect(kVolX, kVolY - 18, kVolW, kVolH + 24, kPanel);
    d.setFont(&fonts::Font0);
    d.setTextColor(kDim, kPanel);
    d.setTextDatum(textdatum_t::middle_center);
    char buf[28];
    std::snprintf(buf, sizeof(buf), "Speaker volume  %d%%", idleVolume);
    d.drawString(buf, volCenterX(), kVolY - 10);
    d.setTextDatum(textdatum_t::top_left);
    d.drawRoundRect(kVolX, kVolY, kVolW, kVolH, 3, kDim);
    const int fill = (idleVolume * (kVolW - 4)) / 100;
    if (fill > 0) {
      d.fillRoundRect(kVolX + 2, kVolY + 2, fill, kVolH - 4, 2, volLive ? kCyan : kDim);
    }
    idleVolDrawn = idleVolume;
    markDirty();
  }
}

void drawOptionsTab(bool full) {
  if (!full) {
    drawSettingsMuteVolume(false);
    return;
  }
  auto& d = draw();
  d.fillRect(0, kListTop - 2, contentW(), kScreenH - (kListTop - 2), kPanel);
  constexpr int kBox = 22;
  constexpr int kBoxX = 16;
  constexpr int kBoxY = 56;
  d.drawRoundRect(kBoxX, kBoxY, kBox, kBox, 3, kText);
  if (savePngAlso) {
    d.fillRoundRect(kBoxX + 4, kBoxY + 4, kBox - 8, kBox - 8, 2, kCyan);
  }
  d.setFont(&fonts::Font2);
  d.setTextColor(kText, kPanel);
  d.drawString("Also save PNG", kBoxX + kBox + 12, kBoxY + 2);
  d.setFont(&fonts::Font0);
  d.setTextColor(kDim, kPanel);
  d.drawString("After each BMP, write a matching .png in /sstv.", kBoxX, kBoxY + 30);

  idleMuteDrawn = !idleMuted;
  idleVolDrawn = -1;
  idleInputDrawnMic = idleInput != AudioInput::Mic;
  drawSettingsInputSwitch();
  drawSettingsMuteVolume(true);

  const int btnW = contentW() - 32;
  d.fillRoundRect(kMuteX, kChargeBtnY, btnW, kChargeBtnH, 6, kTeal);
  d.setFont(&fonts::Font2);
  d.setTextColor(kBlack, kTeal);
  d.setTextDatum(textdatum_t::middle_center);
  d.drawString("Charging mode", kMuteX + btnW / 2, kChargeBtnY + kChargeBtnH / 2);
  d.setFont(&fonts::Font0);
  d.setTextColor(kDim, kPanel);
  d.drawString("Screen/mic off — tap anywhere to wake", kMuteX + btnW / 2,
               kChargeBtnY + kChargeBtnH + 12);
  d.setTextDatum(textdatum_t::top_left);
  markDirty();
}

void pollOptionsControls() {
  uint16_t tx = 0;
  uint16_t ty = 0;
  const bool down = readTouch(tx, ty);
  if (touchSuppressed(down)) {
    return;
  }
  const int x = static_cast<int>(tx);
  const int y = static_cast<int>(ty);
  if (!down) {
    if (wasDown && idleVolDragging) {
      idleVolDragging = false;
    }
    wasDown = false;
    return;
  }

#if defined(BOARD_HASYOND35)
  if (!wasDown && x >= railX() && millis() - lastTapMs > 220) {
    lastTapMs = millis();
    if (railBattHit(x, y)) {
      toggleBattDisplay();
    } else {
      selectRailTab(railTabAt(x, y));
    }
    wasDown = true;
    return;
  }
  if (x >= railX()) {
    wasDown = true;
    return;
  }
#endif

  if (idleVolDragging || (y >= kVolY - 8 && y <= kVolY + kVolH + 8 && x >= kVolX - 8 &&
                          x < contentW())) {
    idleVolDragging = true;
    setSettingsVolumeFromX(x);
    drawSettingsMuteVolume(false);
    wasDown = true;
    return;
  }

  if (!wasDown && millis() - lastTapMs > 220) {
    lastTapMs = millis();
#if !defined(BOARD_HASYOND35)
    if (x >= kScreenW - 48 && y <= 40) {
      enterIdle();
      wasDown = true;
      return;
    }
    if (y >= kTabY && y <= kTabSeam + 4) {
      const Tab next = tabAtX(x);
      if (next != tab) {
        tab = next;
        fileError[0] = 0;
        deleteConfirm = false;
        settingsDrawn = false;
      }
      wasDown = true;
      return;
    }
#endif
    constexpr int kBox = 22;
    constexpr int kBoxX = 16;
    constexpr int kBoxY = 56;
    if (y >= kBoxY - 4 && y <= kBoxY + kBox + 8 && x >= kBoxX && x < contentW() - 16) {
      savePngAlso = !savePngAlso;
      settingsDrawn = false;
      markDirty();
    } else if (audioInputHasMic() && audioInputHasLine() && y >= kInSwY - 4 &&
               y <= kInSwY + kInSwH + 8 && x >= kInSwX && x < kInSwX + kInSwW + 50) {
      idleInput = (idleInput == AudioInput::Mic) ? AudioInput::Line : AudioInput::Mic;
      audioSetInput(idleInput);
      applyIdleMonitor();
      settingsDrawn = false;
      markDirty();
    } else if (x >= kMuteX && x < kMuteX + 90 && y >= kMuteY - 4 && y < kMuteY + kMuteBox + 8) {
      idleMuted = !idleMuted;
      applyIdleMonitor();
      drawSettingsMuteVolume(true);
    } else if (y >= kChargeBtnY - 2 && y < kChargeBtnY + kChargeBtnH + 4 && x >= kMuteX &&
               x < contentW() - 16) {
      enterChargeMode();
    }
  }
  wasDown = true;
}

uint16_t rgb888to565(uint8_t r, uint8_t g, uint8_t b) {
  return packCanvas565(r, g, b);
}

// Stream a 24-bit BMP (top-down or bottom-up) scaled to fit the panel.
// If captureBottom is set, stash the final bottom kViewNameH rows so the
// filename overlay can be cleared with a tiny pushImage (no second SD read).
bool drawBmpScaled(const char* path, bool captureBottom = false) {
  File f = sstvFs().open(path, FILE_READ);
  if (!f) {
    return false;
  }
  uint8_t hdr[54];
  if (f.read(hdr, 54) != 54 || hdr[0] != 'B' || hdr[1] != 'M') {
    f.close();
    return false;
  }
  const uint32_t dataOff = static_cast<uint32_t>(hdr[10] | (hdr[11] << 8) | (hdr[12] << 16) | (hdr[13] << 24));
  const int32_t width = static_cast<int32_t>(hdr[18] | (hdr[19] << 8) | (hdr[20] << 16) | (hdr[21] << 24));
  int32_t heightSigned =
      static_cast<int32_t>(hdr[22] | (hdr[23] << 8) | (hdr[24] << 16) | (hdr[25] << 24));
  const uint16_t bpp = static_cast<uint16_t>(hdr[28] | (hdr[29] << 8));
  if (width < 1 || width > 640 || bpp != 24) {
    f.close();
    return false;
  }
  const bool topDown = heightSigned < 0;
  const int height = heightSigned < 0 ? -heightSigned : heightSigned;
  if (height < 1 || height > 640) {
    f.close();
    return false;
  }
  const uint32_t stride = (static_cast<uint32_t>(width) * 3u + 3u) & ~3u;
  if (stride > 2048) {
    f.close();
    return false;
  }

  float scale = static_cast<float>(kScreenW) / static_cast<float>(width);
  const float scaleH = static_cast<float>(kScreenH) / static_cast<float>(height);
  if (scaleH < scale) {
    scale = scaleH;
  }
  int dw = static_cast<int>(static_cast<float>(width) * scale + 0.5f);
  int dh = static_cast<int>(static_cast<float>(height) * scale + 0.5f);
  if (dw < 1) {
    dw = 1;
  }
  if (dh < 1) {
    dh = 1;
  }
  if (dw > kScreenW) {
    dw = kScreenW;
  }
  if (dh > kScreenH) {
    dh = kScreenH;
  }
  const int ox = (kScreenW - dw) / 2;
  const int oy = (kScreenH - dh) / 2;

  auto& d = draw();
  d.fillScreen(kBlack);
  viewBottomStripValid = false;
  if (captureBottom) {
    if (!ensureViewBottomStrip()) {
      captureBottom = false;
    } else {
      std::memset(viewBottomStrip, 0, sizeof(uint16_t) * kScreenW * kViewNameH);
    }
  }
  static uint8_t rowBuf[2048];
  static uint16_t line565[480];
  applySwapBytes();
  for (int dy = 0; dy < dh; ++dy) {
    int sy = (dy * height) / dh;
    if (sy >= height) {
      sy = height - 1;
    }
    if (!topDown) {
      sy = height - 1 - sy;
    }
    if (!f.seek(dataOff + static_cast<uint32_t>(sy) * stride) || f.read(rowBuf, stride) != static_cast<int>(stride)) {
      break;
    }
    for (int dx = 0; dx < dw; ++dx) {
      int sx = (dx * width) / dw;
      if (sx >= width) {
        sx = width - 1;
      }
      const uint8_t b = rowBuf[sx * 3 + 0];
      const uint8_t g = rowBuf[sx * 3 + 1];
      const uint8_t r = rowBuf[sx * 3 + 2];
      line565[dx] = rgb888to565(r, g, b);
    }
    const int screenY = oy + dy;
#if defined(BOARD_HASYOND35)
    if (gCanvasOk && screenY >= 0 && screenY < kScreenH) {
      gCanvas.setSwapBytes(true);
      gCanvas.pushImage(ox, screenY, dw, 1, line565);
      gCanvas.setSwapBytes(false);
    }
#else
    d.pushImage(ox, screenY, dw, 1, line565);
#endif
    if (captureBottom && screenY >= kScreenH - kViewNameH && screenY < kScreenH) {
      const int row = screenY - (kScreenH - kViewNameH);
      uint16_t* dst = &viewBottomStrip[row * kScreenW + ox];
      for (int dx = 0; dx < dw; ++dx) {
        dst[dx] = line565[dx];
      }
    }
  }
  if (captureBottom) {
    viewBottomStripValid = true;
  }
  // Restore swapBytes after gallery — live decode also uses pushImage with an
  // explicit setSwapBytes around each line on Hosyond.
  applySwapBytes();
  f.close();
  markDirty();
  return true;
}

void drawTrashIcon(lgfx::LovyanGFX& d, int cx, int cy) {
  // Simple trash can: lid + body + vertical slits.
  d.fillRect(cx - 7, cy - 9, 14, 2, kText);
  d.fillRect(cx - 3, cy - 11, 6, 2, kText);
  d.fillRect(cx - 6, cy - 6, 12, 14, kText);
  d.fillRect(cx - 4, cy - 4, 2, 10, kRed);
  d.fillRect(cx - 1, cy - 4, 2, 10, kRed);
  d.fillRect(cx + 2, cy - 4, 2, 10, kRed);
}

void drawImageViewerButtons() {
  auto& d = draw();
  // Trash (top-left) and close (top-right).
  d.fillRoundRect(4, 4, 32, 24, 4, kRed);
  drawTrashIcon(d, 20, 16);
  d.fillRoundRect(kScreenW - 36, 4, 32, 24, 4, kRed);
  d.setFont(&fonts::Font2);
  d.setTextColor(kText, kRed);
  d.drawString("X", kScreenW - 26, 6);
}

void drawImageViewerFilename() {
  auto& d = draw();
  d.fillRect(0, kScreenH - kViewNameH, kScreenW, kViewNameH, kBg);
  d.setFont(&fonts::Font0);
  d.setTextColor(kText, kBg);
  char shown[40];
  const char* name = (fileSel >= 0 && fileSel < fileCount) ? files[fileSel].name : "";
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
  d.drawString(shown, 6, kScreenH - 16);
}

void drawImageViewerChrome() {
  drawImageViewerButtons();
  drawImageViewerFilename();
  viewNameVisible = true;
  viewNameAt = millis();
  markDirty();
}

bool pathIsPng(const char* path) {
  const char* dot = path ? std::strrchr(path, '.') : nullptr;
  return dot && strcasecmp(dot, ".png") == 0;
}

bool drawPngScaled(const char* path) {
  File f = sstvFs().open(path, FILE_READ);
  if (!f) {
    return false;
  }
  auto& d = draw();
  d.fillScreen(kBlack);
  applySwapBytes();
  // maxW/maxH keeps aspect; black letterbox from fillScreen.
  const bool ok = d.drawPng(&f, 0, 0, kScreenW, kScreenH);
  f.close();
  return ok;
}

void pollImageViewerNameHide() {
  if (!viewNameVisible || screen != Screen::View) {
    return;
  }
  if (static_cast<int32_t>(millis() - viewNameAt) < 1000) {
    return;
  }
  viewNameVisible = false;
  // BMP: blit saved strip. PNG: quick full redraw (no strip capture).
  if (viewBottomStripValid && viewBottomStrip) {
#if defined(BOARD_HASYOND35)
    gCanvas.setSwapBytes(true);
    gCanvas.pushImage(0, kScreenH - kViewNameH, kScreenW, kViewNameH, viewBottomStrip);
    gCanvas.setSwapBytes(false);
#else
    applySwapBytes();
    draw().pushImage(0, kScreenH - kViewNameH, kScreenW, kViewNameH, viewBottomStrip);
#endif
    markDirty();
  } else if (viewIsPng && fileCount > 0 && fileSel >= 0 && fileSel < fileCount) {
    if (drawPngScaled(files[fileSel].path)) {
      drawImageViewerButtons();
      markDirty();
    }
  }
}

bool showSelectedImage() {
  if (fileCount <= 0 || fileSel < 0 || fileSel >= fileCount) {
    return false;
  }
  const char* path = files[fileSel].path;
  viewIsPng = pathIsPng(path);
  viewBottomStripValid = false;
  bool ok = false;
  if (viewIsPng) {
    // Prefer the sibling BMP for display — same pixels, reliable decoder.
    char bmpPath[80];
    if (pngSiblingBmpPath(bmpPath, sizeof(bmpPath), path) && sstvFs().exists(bmpPath)) {
      ok = drawBmpScaled(bmpPath, true);
      viewIsPng = false;  // strip-restore path
    } else {
      ok = drawPngScaled(path);
    }
  } else {
    ok = drawBmpScaled(path, true);
  }
  if (!ok) {
    return false;
  }
  drawImageViewerChrome();
  return true;
}

void leaveImageView() {
  screen = Screen::Settings;
  tab = Tab::Images;
  settingsDrawn = false;
}

void deleteViewedImage() {
  if (fileCount <= 0 || fileSel < 0 || fileSel >= fileCount) {
    leaveImageView();
    return;
  }
  const bool wasLast = (fileSel >= fileCount - 1);
  if (!pathIsPng(files[fileSel].path)) {
    deleteCompanionPng(files[fileSel].path);
  }
  if (!deleteStorageFile(files[fileSel].path)) {
    std::snprintf(fileError, sizeof(fileError), "Delete failed");
    leaveImageView();
    return;
  }
  // After removal, the former next slides into this index; wrap last → first.
  const int keepSel = wasLast ? 0 : fileSel;
  rescanImages();
  if (fileCount == 0) {
    fileError[0] = 0;
    leaveImageView();
    return;
  }
  fileSel = keepSel;
  clampFileSel();
  viewTouching = false;
  viewMoved = false;
  if (!showSelectedImage()) {
    std::snprintf(fileError, sizeof(fileError), "Cannot open image");
    leaveImageView();
  }
}

void enterImageView() {
  if (fileCount <= 0 || fileSel < 0 || fileSel >= fileCount) {
    return;
  }
  screen = Screen::View;
  viewTouching = false;
  viewMoved = false;
  if (!showSelectedImage()) {
    leaveImageView();
    std::snprintf(fileError, sizeof(fileError), "Cannot open image");
  }
}

void showAdjacentImage(int delta) {
  if (fileCount <= 0) {
    return;
  }
  fileSel += delta;
  if (fileSel < 0) {
    fileSel = fileCount - 1;
  } else if (fileSel >= fileCount) {
    fileSel = 0;
  }
  if (!showSelectedImage()) {
    std::snprintf(fileError, sizeof(fileError), "Cannot open image");
    leaveImageView();
  }
}

void pollImageViewerGesture() {
  uint16_t tx = 0;
  uint16_t ty = 0;
  const bool down = readTouch(tx, ty);
  const uint32_t now = millis();
  if (down) {
    if (!viewTouching) {
      viewTouching = true;
      viewMoved = false;
      viewStartX = static_cast<int16_t>(tx);
      viewStartY = static_cast<int16_t>(ty);
      viewGestureAt = now;
    }
    viewLastX = static_cast<int16_t>(tx);
    viewLastY = static_cast<int16_t>(ty);
    if (std::abs(viewLastX - viewStartX) > 14 || std::abs(viewLastY - viewStartY) > 14) {
      viewMoved = true;
    }
    wasDown = true;
    return;
  }
  if (!viewTouching) {
    wasDown = false;
    return;
  }
  viewTouching = false;
  wasDown = false;
  const int dx = static_cast<int>(viewLastX) - static_cast<int>(viewStartX);
  const int dy = static_cast<int>(viewLastY) - static_cast<int>(viewStartY);
  constexpr int kSwipe = 36;
  if (!viewMoved || (std::abs(dx) < kSwipe && std::abs(dy) < kSwipe)) {
    // Tap: trash deletes; X closes; elsewhere ignored.
    if (viewStartY <= 36) {
      if (viewStartX <= 44) {
        deleteViewedImage();
      } else if (viewStartX >= kScreenW - 44) {
        leaveImageView();
      }
    }
    return;
  }
  if (now - viewGestureAt < 80) {
    return;
  }
  // Swipe left/up → next; right/down → previous.
  if (std::abs(dx) >= std::abs(dy)) {
    showAdjacentImage(dx > 0 ? -1 : 1);
  } else {
    showAdjacentImage(dy > 0 ? -1 : 1);
  }
}

void drawFileNameRow(lgfx::LovyanGFX& d, int idx, int y, int listX, int listW) {
  const bool sel = idx == fileSel;
  const int rowH = kListRowH - 2;
  d.fillRoundRect(listX, y, listW, rowH, 3, sel ? 0x0451 : 0x18C3);
  d.setTextColor(kText, sel ? 0x0451 : 0x18C3);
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
  d.drawString(shown, listX + 6, y + 2);
}

void drawArrowUp(lgfx::LovyanGFX& d, int cx, int cy, uint16_t color) {
  d.fillTriangle(cx, cy - 14, cx - 16, cy + 12, cx + 16, cy + 12, color);
}

void drawArrowDown(lgfx::LovyanGFX& d, int cx, int cy, uint16_t color) {
  d.fillTriangle(cx, cy + 14, cx - 16, cy - 12, cx + 16, cy - 12, color);
}

void clampListWindow() {
  if (fileSel < fileTop) {
    fileTop = fileSel;
  }
  if (fileSel >= fileTop + kListRows) {
    fileTop = fileSel - kListRows + 1;
  }
  if (fileTop < 0) {
    fileTop = 0;
  }
}

void drawListArrowButtons(lgfx::LovyanGFX& d) {
  constexpr uint16_t kBtnFace = 0x2945;
  constexpr uint16_t kBtnDisabled = 0x14A3;
  const int upY = listArrowUpY();
  const int downY = listArrowDownY();
  const bool atTop = (fileSel <= 0);
  const bool atBottom = (fileCount > 0 && fileSel >= fileCount - 1);
  d.fillRoundRect(kBtnX, upY, kBtnW, kListArrowH, 3, atTop ? kBtnDisabled : kBtnFace);
  d.fillRoundRect(kBtnX, downY, kBtnW, kListArrowH, 3, atBottom ? kBtnDisabled : kBtnFace);
  drawArrowUp(d, kBtnX + kBtnW / 2, upY + kListArrowH / 2, atTop ? kDim : kText);
  drawArrowDown(d, kBtnX + kBtnW / 2, downY + kListArrowH / 2, atBottom ? kDim : kText);
}

// Fast path for up/down: repaint only the rows that changed (no SD rescan,
// no full-tab clear). Then flush the soft-rotate present in one shot.
void refreshListSelection(int oldSel, int oldTop) {
  auto& d = draw();
  d.setFont(&fonts::Font2);
  if (fileTop != oldTop) {
    d.fillRect(kListX, kListTop, kListW, kListRows * kListRowH, kPanel);
    for (int i = 0; i < kListRows; ++i) {
      const int idx = fileTop + i;
      if (idx >= fileCount) {
        break;
      }
      drawFileNameRow(d, idx, kListTop + i * kListRowH, kListX, kListW);
    }
  } else {
    auto paintIfVisible = [&](int idx) {
      if (idx < fileTop || idx >= fileTop + kListRows || idx < 0 || idx >= fileCount) {
        return;
      }
      drawFileNameRow(d, idx, kListTop + (idx - fileTop) * kListRowH, kListX, kListW);
    };
    paintIfVisible(oldSel);
    paintIfVisible(fileSel);
  }
  drawListArrowButtons(d);
  markDirty();
  presentFull();
}

void drawListTab(bool images) {
  auto& d = draw();
  d.fillRect(0, kListTop - 2, contentW(), kScreenH - (kListTop - 2), kPanel);
  d.setFont(&fonts::Font2);
  if (!storageReady()) {
    d.setTextColor(kText, kPanel);
    d.drawString("No SD card", 16, 100);
    d.setFont(&fonts::Font0);
    d.setTextColor(kDim, kPanel);
    d.drawString("Insert a card to save and browse files.", 16, 124);
    markDirty();
    return;
  }
  if (fileCount == 0) {
    deleteConfirm = false;
    d.setTextColor(kText, kPanel);
    d.drawString(images ? "No images found" : "No audio files found", 16, 96);
    d.setFont(&fonts::Font0);
    d.setTextColor(kDim, kPanel);
    d.drawString(images ? "BMP/PNG saves go in /sstv." : "WAV/MP3/M4A in / or /audio.", 16, 124);
    markDirty();
    return;
  }

  clampListWindow();

  constexpr uint16_t kBtnFace = 0x2945;
  const int actY = listActY();
  drawListArrowButtons(d);

  if (images && deleteConfirm) {
    // Confirmation copy in the list area; Yes/No on the right.
    d.fillRoundRect(kListX, kListTop, kListW, kListRows * kListRowH - 2, 4, 0x18C3);
    d.setFont(&fonts::Font2);
    d.setTextColor(kText, 0x18C3);
    d.drawString("Permanently delete", kListX + 8, kListTop + 10);
    const char* name = (fileSel >= 0 && fileSel < fileCount) ? files[fileSel].name : "";
    char shown[28];
    const size_t nameLen = std::strlen(name);
    if (nameLen + 1 < sizeof(shown)) {
      std::snprintf(shown, sizeof(shown), "%s?", name);
    } else {
      std::snprintf(shown, sizeof(shown), "%.20s~?", name);
    }
    d.setTextColor(kYellow, 0x18C3);
    d.drawString(shown, kListX + 8, kListTop + 36);
    d.setFont(&fonts::Font0);
    d.setTextColor(kDim, 0x18C3);
    d.drawString("This cannot be undone.", kListX + 8, kListTop + 66);

    constexpr int kHalf = 28;
    d.fillRoundRect(kBtnX, actY - kHalf - 4, kBtnW, kHalf, 4, kRed);
    d.fillRoundRect(kBtnX, actY, kBtnW, kListActH, 4, kBtnFace);
    d.setFont(&fonts::Font2);
    d.setTextDatum(textdatum_t::middle_center);
    d.setTextColor(kText, kRed);
    d.drawString("Yes", kBtnX + kBtnW / 2, actY - kHalf - 4 + kHalf / 2);
    d.setTextColor(kText, kBtnFace);
    d.drawString("No", kBtnX + kBtnW / 2, actY + kListActH / 2);
    d.setTextDatum(textdatum_t::top_left);
  } else {
    for (int i = 0; i < kListRows; ++i) {
      const int idx = fileTop + i;
      if (idx >= fileCount) {
        break;
      }
      drawFileNameRow(d, idx, kListTop + i * kListRowH, kListX, kListW);
    }

    d.fillRoundRect(kBtnX, actY, kBtnW, kListActH, 4, images ? kRed : kGreen);
    d.setFont(&fonts::Font2);
    d.setTextColor(images ? kText : kBlack, images ? kRed : kGreen);
    d.setTextDatum(textdatum_t::middle_center);
    d.drawString(images ? "Delete" : "Decode", kBtnX + kBtnW / 2, actY + kListActH / 2);
    d.setTextDatum(textdatum_t::top_left);
  }
  if (fileError[0] && !(images && deleteConfirm)) {
    d.setFont(&fonts::Font0);
    d.setTextColor(kRed, kPanel);
    d.drawString(fileError, 10, kScreenH - 12);
  }
  markDirty();
}

void drawSettings() {
  const bool fresh = !settingsDrawn;
  if (fresh) {
    if (tab == Tab::Files) {
      rescanFiles();
    } else if (tab == Tab::Images) {
      rescanImages();
    }
    drawSettingsChrome();
    settingsDrawn = true;
  }
#if defined(BOARD_HASYOND35)
  drawRailBattery(false);
#endif
  if (tab == Tab::Options) {
    drawOptionsTab(fresh);
  } else if (fresh) {
    drawListTab(tab == Tab::Images);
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
      constexpr int kToastH = 26;
      const int toastY = kScreenH - kToastH;
      d.fillRect(0, toastY, kScreenW, kToastH, kBg);
      d.setFont(&fonts::Font2);
      d.setTextColor(kText, kBg);
      d.drawString(toast[0] ? toast : "Done", 8, toastY + 4);
      toastPainted = true;
      presentFull();
    }
  } else if (offline.running() && emitted == 0) {
    const int pct = static_cast<int>(offline.progress() * 100.f);
    const bool scanning = offline.scanning();
    if (pct != readPct || scanning != readWasScan) {
      const bool labelChange = (readPct < 0 || scanning != readWasScan);
      if (labelChange) {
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
      // Full flush (throttled) — strip presents crawl on this panel.
      static uint32_t chromeAt = 0;
      const uint32_t now = millis();
      if (labelChange || static_cast<uint32_t>(now - chromeAt) >= 250u) {
        chromeAt = now;
        presentFull();
      }
    }
  }
}

void moveListSel(int delta) {
  if (fileCount <= 0) {
    return;
  }
  const int oldSel = fileSel;
  const int oldTop = fileTop;
  fileSel += delta;
  if (fileSel < 0) {
    fileSel = 0;
  } else if (fileSel >= fileCount) {
    fileSel = fileCount - 1;
  }
  const bool wasConfirm = deleteConfirm;
  deleteConfirm = false;
  clampListWindow();
  // Leaving delete-confirm still needs a full tab redraw. Otherwise update
  // only the highlight — avoids SD rescan + slice-by-slice soft present.
  if (wasConfirm || !settingsDrawn || fileSel == oldSel) {
    settingsDrawn = false;
    return;
  }
  refreshListSelection(oldSel, oldTop);
}

void confirmDeleteSelected() {
  fileError[0] = 0;
  if (fileCount <= 0 || fileSel < 0 || fileSel >= fileCount) {
    deleteConfirm = false;
    settingsDrawn = false;
    return;
  }
  if (!pathIsPng(files[fileSel].path)) {
    deleteCompanionPng(files[fileSel].path);
  }
  if (deleteStorageFile(files[fileSel].path)) {
    rescanImages();
    std::snprintf(fileError, sizeof(fileError), "Deleted");
  } else {
    std::snprintf(fileError, sizeof(fileError), "Delete failed");
  }
  deleteConfirm = false;
  settingsDrawn = false;
}

void onListTap(int x, int y) {
#if defined(BOARD_HASYOND35)
  if (x >= railX()) {
    if (railBattHit(x, y)) {
      toggleBattDisplay();
    } else {
      selectRailTab(railTabAt(x, y));
    }
    return;
  }
#else
  if (x >= kScreenW - 48 && y <= 40) {
    enterIdle();
    return;
  }
  if (y >= kTabY && y <= kTabSeam + 4) {
    const Tab next = tabAtX(x);
    if (next != tab) {
      tab = next;
      fileError[0] = 0;
      deleteConfirm = false;
      settingsDrawn = false;
    }
    return;
  }
#endif
  if (tab != Tab::Files && tab != Tab::Images) {
    return;
  }
  if (fileCount <= 0) {
    return;
  }

  const int upY = listArrowUpY();
  const int downY = listArrowDownY();
  const int actY = listActY();

  if (x >= kBtnX - 2 && x < contentW()) {
    if (y >= upY && y < upY + kListArrowH) {
      moveListSel(-1);
      return;
    }
    if (y >= downY && y < downY + kListArrowH) {
      moveListSel(1);
      return;
    }
    if (tab == Tab::Images && deleteConfirm) {
      constexpr int kHalf = 28;
      const int yesY = actY - kHalf - 4;
      if (y >= yesY && y < yesY + kHalf) {
        confirmDeleteSelected();
        return;
      }
      if (y >= actY && y < actY + kListActH) {
        deleteConfirm = false;
        settingsDrawn = false;
        return;
      }
    } else if (y >= actY - 4) {
      fileError[0] = 0;
      if (tab == Tab::Files) {
        if (offline.start(files[fileSel].path)) {
          enterDecode(true);
        } else {
          std::snprintf(fileError, sizeof(fileError), "%s", offline.error());
          settingsDrawn = false;
        }
      } else {
        deleteConfirm = true;
        settingsDrawn = false;
      }
      return;
    }
  }

  const int listBottom = kListTop + kListRows * kListRowH;
  if (x < kBtnX - 4 && y >= kListTop && y < listBottom) {
    const int row = (y - kListTop) / kListRowH;
    const int idx = fileTop + row;
    if (idx >= 0 && idx < fileCount) {
      fileSel = idx;
      deleteConfirm = false;
      if (tab == Tab::Images) {
        enterImageView();
      } else {
        settingsDrawn = false;
      }
    }
  }
}

int listArrowHitDir(int x, int y) {
  if (x < kBtnX - 2 || x >= contentW() || fileCount <= 0) {
    return 0;
  }
  const int upY = listArrowUpY();
  const int downY = listArrowDownY();
  if (y >= upY && y < upY + kListArrowH) {
    return -1;
  }
  if (y >= downY && y < downY + kListArrowH) {
    return 1;
  }
  return 0;
}

void pollListArrowHold(int x, int y, uint32_t now) {
  const int dir = listArrowHitDir(x, y);
  if (dir == 0) {
    listArrowDir = 0;
    listArrowRepeats = 0;
    return;
  }
  if (listArrowDir != dir) {
    listArrowDir = dir;
    listArrowRepeats = 0;
    listArrowNextAt = now + 320;  // pause before repeat
    listMoved = true;             // release must not re-fire onListTap
    moveListSel(dir);
    return;
  }
  if (static_cast<int32_t>(now - listArrowNextAt) < 0) {
    return;
  }
  // Accelerate: 1 step → then 2 → then 3, interval floors at 45 ms.
  listArrowRepeats += 1;
  int step = 1 + listArrowRepeats / 4;
  if (step > 4) {
    step = 4;
  }
  moveListSel(dir * step);
  uint32_t gap = 180u;
  if (listArrowRepeats >= 8) {
    gap = 45u;
  } else if (listArrowRepeats >= 3) {
    gap = 90u;
  }
  listArrowNextAt = now + gap;
}

void pollListGesture() {
  uint16_t tx = 0;
  uint16_t ty = 0;
  const bool down = readTouch(tx, ty);
  if (touchSuppressed(down)) {
    return;
  }
  const uint32_t now = millis();
  if (down) {
    if (!listTouching) {
      listTouching = true;
      listMoved = false;
      listStartX = static_cast<int16_t>(tx);
      listStartY = static_cast<int16_t>(ty);
      listGestureAt = now;
      listArrowDir = 0;
      listArrowRepeats = 0;
    }
    listLastX = static_cast<int16_t>(tx);
    listLastY = static_cast<int16_t>(ty);
    if (std::abs(listLastX - listStartX) > 12 || std::abs(listLastY - listStartY) > 12) {
      listMoved = true;
    }
    // Hold on up/down arrows: first step immediately, then accelerate.
    if (listArrowHitDir(listStartX, listStartY) != 0) {
      pollListArrowHold(listLastX, listLastY, now);
    }
    wasDown = true;
    return;
  }
  if (!listTouching) {
    wasDown = false;
    return;
  }
  const bool arrowHeld = listArrowDir != 0;
  listTouching = false;
  listArrowDir = 0;
  listArrowRepeats = 0;
  wasDown = false;
  if (arrowHeld) {
    return;  // already scrolled while held
  }
  const int dx = static_cast<int>(listLastX) - static_cast<int>(listStartX);
  const int dy = static_cast<int>(listLastY) - static_cast<int>(listStartY);
  constexpr int kSwipe = 28;
  const bool inList = listStartX < kBtnX - 4 && listStartY >= kListTop &&
                      listStartY < kListTop + kListRows * kListRowH;
  if (inList && listMoved && std::abs(dy) >= kSwipe && std::abs(dy) >= std::abs(dx)) {
    if (now - listGestureAt < 60) {
      return;
    }
    int steps = std::abs(dy) / kListRowH;
    if (steps < 1) {
      steps = 1;
    }
    if (steps > 4) {
      steps = 4;
    }
    // Finger up → later files; finger down → earlier files.
    moveListSel(dy < 0 ? steps : -steps);
    return;
  }
  if (!listMoved || (std::abs(dx) < kSwipe && std::abs(dy) < kSwipe)) {
    onListTap(listStartX, listStartY);
  }
}

void onTap(int x, int y) {
  if (screen == Screen::Idle) {
    return;  // handled by pollIdleControls()
  }
  if (screen == Screen::Settings) {
    // Files/Images list input is handled by pollListGesture().
#if defined(BOARD_HASYOND35)
    if (x >= railX()) {
      if (railBattHit(x, y)) {
        toggleBattDisplay();
      } else {
        selectRailTab(railTabAt(x, y));
      }
      return;
    }
#else
    if (x >= kScreenW - 48 && y <= 40) {
      enterIdle();
      return;
    }
    if (y >= kTabY && y <= kTabSeam + 4) {
      const Tab next = tabAtX(x);
      if (next != tab) {
        tab = next;
        fileError[0] = 0;
        deleteConfirm = false;
        settingsDrawn = false;
      }
      return;
    }
#endif
    return;  // Options handled by pollOptionsControls()
  }
  if (screen == Screen::View) {
    return;  // gestures handled in pollImageViewerGesture()
  }
  if (screen == Screen::Decode) {
    if (holding) {
      if (cameFromFile) {
        enterSettings(Tab::Files);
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

// Medium blue / yellow fill / magenta outline for splash branding.
constexpr uint16_t kSplashBg = 0x1A74;      // ~#1968A8
constexpr uint16_t kSplashYellow = 0xFFE0;
constexpr uint16_t kSplashMagenta = 0xF81F;

void drawStrokedString(lgfx::LovyanGFX& d, const char* text, int x, int y, uint16_t fill, uint16_t stroke,
                       int thick) {
  for (int dy = -thick; dy <= thick; ++dy) {
    for (int dx = -thick; dx <= thick; ++dx) {
      if (dx == 0 && dy == 0) {
        continue;
      }
      d.setTextColor(stroke);
      d.drawString(text, x + dx, y + dy);
    }
  }
  d.setTextColor(fill);
  d.drawString(text, x, y);
}

void showSplash() {
  auto& d = draw();
  const int cx = kScreenW / 2;
  const int cy = kScreenH / 2;
  d.fillScreen(kSplashBg);
  d.setTextDatum(textdatum_t::middle_center);
  d.setTextWrap(false);

  // Title — large bold; stroke reads clearly on 320x240 / 240x320.
  d.setFont(&fonts::FreeSansBold18pt7b);
  drawStrokedString(d, "CYD SSTV", cx, cy - 36, kSplashYellow, kSplashMagenta, 3);

  d.setFont(&fonts::FreeSansBold12pt7b);
  drawStrokedString(d, "by", cx, cy + 4, kSplashYellow, kSplashMagenta, 2);

  d.setFont(&fonts::FreeSansBold18pt7b);
  drawStrokedString(d, "KM7DOS", cx, cy + 44, kSplashYellow, kSplashMagenta, 3);

#if defined(BOARD_HASYOND35)
  d.setFont(&fonts::Font0);
  d.setTextColor(kText, kSplashBg);
  d.setTextDatum(textdatum_t::bottom_center);
  d.drawString("FW 2026-11-08g", cx, kScreenH - 6);
#endif

  d.setTextDatum(textdatum_t::top_left);
}

}  // namespace

void uiBegin() {
#if !defined(BOARD_HASYOND35)
  pinMode(kPinLedR, OUTPUT);
  pinMode(kPinLedG, OUTPUT);
  pinMode(kPinLedB, OUTPUT);
#endif
  ledSet(false, false, false);
  tft.init();
  tft.setRotation(kDisplayRotation);
  tft.setTextWrap(false);
  // CYD SPI needs byte-swap for pushImage; QSPI ST77922 does not.
  tft.setSwapBytes(
#if defined(BOARD_HASYOND35)
      false
#else
      true
#endif
  );
  tft.fillScreen(0x0000);
#if defined(BOARD_HASYOND35)
  // Reinforce invert after init — USB reset does not pulse the panel RST
  // (tied to CHIP_PU); a full power-cycle is still required after first flash.
  tft.invertDisplay(true);
  gCanvas.setColorDepth(16);
  gCanvas.setSwapBytes(false);
  // Default sprite alloc is internal RAM — 480×320×2 will not fit. Must use PSRAM.
  gCanvas.setPsram(true);
  gCanvasOk = gCanvas.createSprite(kScreenW, kScreenH) != nullptr;
  if (!gCanvasOk) {
    Serial.printf("canvas %dx%d alloc failed (heap=%u psram=%u)\n", kScreenW, kScreenH,
                  static_cast<unsigned>(ESP.getFreeHeap()), static_cast<unsigned>(ESP.getFreePsram()));
  } else {
    Serial.printf("canvas %dx%d ok buf=%p soft-rot %.0f deg\n", kScreenW, kScreenH, gCanvas.getBuffer(),
                  kPanelSoftRotateDeg);
  }
#endif
  Serial.printf("native UI rot %d  panel %d x %d  ui %d x %d  %s\n", kDisplayRotation, tft.width(),
                tft.height(), kScreenW, kScreenH,
#if defined(BOARD_HASYOND35)
                "ST77922"
#elif defined(CYD_PANEL_ILI9341)
                "ILI9341"
#else
                "ST7789"
#endif
  );

  loadIdleAudioPrefs();
  applyBrightness();

#if defined(BOARD_HASYOND35)
  boardTouchBegin();
#endif

  showSplash();
  present(true);
  const uint32_t splashAt = millis();
  // Always play the boot chirp on Hosyond so a muted NVS pref can't hide a
  // dead speaker path. Mute still gates live line-monitor afterwards.
  Serial.printf("AUD prefs mute=%d vol=%d capture=%d bl=%d\n", idleMuted ? 1 : 0, idleVolume,
                idleCapture ? 1 : 0, idleBrightness);
  audioPlayRobot36Intro(idleVolume > 0 ? idleVolume : 70);
  // Intro is ~2 s; keep the splash up a moment after the audio tails off.
  const int32_t remain = 3000 - static_cast<int32_t>(millis() - splashAt);
  if (remain > 0) {
    delay(static_cast<uint32_t>(remain));
  }
  enterIdle();
  // Boot transition — no finger down; make sure suppress is clear.
  suppressTouchUntilUp = false;
  wasDown = false;
  drawIdle(true);  // paint idle onto the canvas before the forced present
  present(true);
#if defined(BOARD_HASYOND35)
  // Splash / ES8311 I2C traffic can leave the shared bus odd — re-sync touch.
  boardTouchBegin();
#endif
}

void uiPollSerial() {
  while (Serial.available()) {
    handleSerialChar(static_cast<char>(Serial.read()));
  }
}

void uiLoop() {
  if (screen == Screen::Charge) {
    uiPollSerial();
    // Sparse battery sample only — skip GPS/SD/UI present while sleeping.
    static uint32_t batAt = 0;
    if (static_cast<uint32_t>(millis() - batAt) > 5000u) {
      batAt = millis();
      batteryPoll();
    }
    pollChargeMode();
    return;
  }

  // Flush deferred prefs once per second while not mid-tap.
  static uint32_t prefsAt = 0;
  if (!wasDown && !idleVolDragging && !idleBlDragging &&
      static_cast<uint32_t>(millis() - prefsAt) > 1000u) {
    prefsAt = millis();
    saveIdleAudioPrefs();
  }
  uiPollSerial();

  gpsPoll();
  batteryPoll();

  // No CD pin on the CYD — poll SPI to notice insert/remove.
  if (storagePoll(!offline.running())) {
    onStorageChanged();
  }

  PipeEvent ev;
  while (pipelinePoll(ev)) {
    handleEvent(ev);
  }

  if (screen == Screen::View) {
    pollImageViewerGesture();
    pollImageViewerNameHide();
  } else if (screen == Screen::Idle) {
    pollIdleControls();
  } else if (screen == Screen::Settings && (tab == Tab::Files || tab == Tab::Images)) {
    pollListGesture();
  } else if (screen == Screen::Settings && tab == Tab::Options) {
    pollOptionsControls();
  } else {
    int x = 0;
    int y = 0;
    if (takeTap(x, y)) {
      onTap(x, y);
    }
  }

  if (offline.running()) {
    // Scanning: several slices per tick. Once lines paint, column-present is
    // cheap enough to decode a few lines per tick without a soft-rotate crawl.
    const int passes = offline.scanning() ? 4 : 6;
    bool alive = true;
    for (int i = 0; i < passes && alive; ++i) {
      alive = offline.loop();
      while (pipelinePoll(ev)) {
        handleEvent(ev);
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
      enterSettings(Tab::Files);
    } else {
      enterIdle();
    }
  }

  if (screen == Screen::Idle) {
    drawIdle(!idleDrawn);
  } else if (screen == Screen::Settings) {
    drawSettings();
  } else if (screen == Screen::Decode) {
    drawDecodeChrome();
  }
  // View: image already painted; no chrome refresh each frame.

  present();

  const AudioLevels levels = audioLevels();
  if (screen == Screen::Decode && !holding) {
    ledSet(true, false, false);
  } else if (screen == Screen::Settings || screen == Screen::View) {
    ledSet(false, false, true);
  } else if (levels.clip) {
    ledSet(true, false, false);
  } else {
    ledSet(false, true, false);
  }
}
