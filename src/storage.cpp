#include "storage.hpp"

#include "config.h"
#include "gps_clock.hpp"
#include "sstv_fs.hpp"

#include <Arduino.h>
#include <SPI.h>

#include <cstdio>
#include <cstring>
#include <strings.h>

namespace {

#if !defined(BOARD_HASYOND35)
SPIClass gSd(VSPI);
#endif
bool gReady = false;

bool endsWithAudio(const char* name) {
  const char* dot = std::strrchr(name, '.');
  if (!dot) {
    return false;
  }
  return strcasecmp(dot, ".wav") == 0 || strcasecmp(dot, ".mp3") == 0 ||
         strcasecmp(dot, ".m4a") == 0 || strcasecmp(dot, ".aac") == 0 ||
         strcasecmp(dot, ".mp4") == 0;
}

bool endsWithBmp(const char* name) {
  const char* dot = std::strrchr(name, '.');
  return dot && strcasecmp(dot, ".bmp") == 0;
}

bool endsWithImage(const char* name) {
  const char* dot = std::strrchr(name, '.');
  return dot && (strcasecmp(dot, ".bmp") == 0 || strcasecmp(dot, ".png") == 0);
}

const char* basenameOf(const char* path) {
  const char* slash = std::strrchr(path, '/');
  return slash ? slash + 1 : path;
}

using NameFilter = bool (*)(const char*);

void consider(AudioFileInfo* out, int maxFiles, int& count, const char* dir, const char* rawName,
              NameFilter filter) {
  if (!rawName || count >= maxFiles) {
    return;
  }
  const char* base = basenameOf(rawName);
  if (base[0] == 0 || base[0] == '.' || !filter(base)) {
    return;
  }
  AudioFileInfo& slot = out[count];
  if (rawName[0] == '/') {
    std::snprintf(slot.path, sizeof(slot.path), "%s", rawName);
  } else if (std::strcmp(dir, "/") == 0) {
    std::snprintf(slot.path, sizeof(slot.path), "/%s", base);
  } else {
    std::snprintf(slot.path, sizeof(slot.path), "%s/%s", dir, base);
  }
  std::snprintf(slot.name, sizeof(slot.name), "%s", base);
  count += 1;
}

void scanDir(AudioFileInfo* out, int maxFiles, int& count, const char* dir, NameFilter filter) {
  File folder = sstvFs().open(dir);
  if (!folder || !folder.isDirectory()) {
    if (folder) {
      folder.close();
    }
    return;
  }
  for (;;) {
    File entry = folder.openNextFile();
    if (!entry) {
      break;
    }
    if (!entry.isDirectory()) {
      consider(out, maxFiles, count, dir, entry.name(), filter);
    }
    entry.close();
    if (count >= maxFiles) {
      break;
    }
  }
  folder.close();
}

void sortByName(AudioFileInfo* out, int count, bool descending) {
  for (int i = 1; i < count; ++i) {
    AudioFileInfo key = out[i];
    int j = i;
    while (j > 0) {
      const int cmp = strcasecmp(out[j - 1].name, key.name);
      if (descending ? cmp >= 0 : cmp <= 0) {
        break;
      }
      out[j] = out[j - 1];
      j -= 1;
    }
    out[j] = key;
  }
}

// Parse SSTV_<digits>.bmp → number, else 0. Ignores GPS timestamp names.
int sequenceFromName(const char* base) {
  if (!base || std::strncmp(base, "SSTV_", 5) != 0) {
    return 0;
  }
  const char* p = base + 5;
  if (*p < '0' || *p > '9') {
    return 0;
  }
  int value = 0;
  while (*p >= '0' && *p <= '9') {
    value = value * 10 + (*p - '0');
    p += 1;
  }
  if (strcasecmp(p, ".bmp") != 0 || value < 1) {
    return 0;
  }
  return value;
}

int nextSequence() {
  int maxN = 0;
  File folder = sstvFs().open("/sstv");
  if (!folder) {
    return 1;
  }
  for (;;) {
    File entry = folder.openNextFile();
    if (!entry) {
      break;
    }
    const int value = sequenceFromName(basenameOf(entry.name()));
    if (value > maxN) {
      maxN = value;
    }
    entry.close();
  }
  folder.close();
  return maxN + 1;
}

bool pickFreePath(char* out, size_t outLen, const char* stem) {
  std::snprintf(out, outLen, "%s.bmp", stem);
  if (!sstvFs().exists(out)) {
    return true;
  }
  for (int n = 2; n < 1000; ++n) {
    std::snprintf(out, outLen, "%s_%d.bmp", stem, n);
    if (!sstvFs().exists(out)) {
      return true;
    }
  }
  return false;
}

#if !defined(BOARD_HASYOND35)
bool tryMount(uint32_t hz) {
  if (SD.begin(kPinSdCs, gSd, hz)) {
    sstvFs().mkdir("/sstv");
    return true;
  }
  return false;
}
#endif

}  // namespace

bool storageBegin() {
#if defined(BOARD_HASYOND35)
  SD_MMC.setPins(kPinSdClk, kPinSdCmd, kPinSdD0, kPinSdD1, kPinSdD2, kPinSdD3);
  gReady = SD_MMC.begin("/sdcard", true);
  if (gReady) {
    sstvFs().mkdir("/sstv");
    Serial.println("SD_MMC mounted");
  } else {
    Serial.println("SD_MMC not found");
  }
#else
  gSd.begin(kPinSdSck, kPinSdMiso, kPinSdMosi, kPinSdCs);
  pinMode(kPinSdCs, OUTPUT);
  digitalWrite(kPinSdCs, HIGH);
  gReady = tryMount(20000000);
  if (!gReady) {
    gReady = tryMount(4000000);
  }
  if (gReady) {
    Serial.println("SD card mounted");
  } else {
    Serial.println("SD card not found");
  }
#endif
  return gReady;
}

bool storageReady() {
  return gReady;
}

bool storagePoll(bool allowMount) {
  static uint32_t lastMs = 0;
  const uint32_t now = millis();
  // Absent cards: retry about 1 Hz. Present: probe a bit faster for removal.
  const uint32_t interval = gReady ? 700u : 1000u;
  if (static_cast<uint32_t>(now - lastMs) < interval) {
    return false;
  }
  lastMs = now;

  const bool was = gReady;
  if (gReady) {
    File root = sstvFs().open("/");
    if (!root) {
#if defined(BOARD_HASYOND35)
      SD_MMC.end();
#else
      SD.end();
#endif
      gReady = false;
      Serial.println("SD card removed");
    } else {
      root.close();
    }
  } else if (allowMount) {
#if defined(BOARD_HASYOND35)
    if (SD_MMC.begin("/sdcard", true)) {
      gReady = true;
      sstvFs().mkdir("/sstv");
      Serial.println("SD_MMC mounted");
    }
#else
    // Hot-plug mount at the safer SPI rate; speed isn't critical for listing.
    if (tryMount(4000000)) {
      gReady = true;
      Serial.println("SD card mounted");
    }
#endif
  }
  return was != gReady;
}

bool makeImagePath(char* out, size_t outLen) {
  // /sstv/SSTV_YYYYMMDD_HHMMSSZ.bmp (+ optional _N) needs ~36 chars.
  if (!gReady || !out || outLen < 36) {
    return false;
  }
  sstvFs().mkdir("/sstv");
  int year, month, day, hour, minute, second;
  if (gpsClock(year, month, day, hour, minute, second)) {
    char stem[48];
    std::snprintf(stem, sizeof(stem), "/sstv/SSTV_%04d%02d%02d_%02d%02d%02dZ", year, month, day, hour, minute,
                  second);
    if (pickFreePath(out, outLen, stem)) {
      return true;
    }
  }
  // No GPS (or timestamp exhausted): SSTV_0001.bmp, SSTV_0002.bmp, …
  for (int n = nextSequence(); n < 100000; ++n) {
    std::snprintf(out, outLen, "/sstv/SSTV_%04d.bmp", n);
    if (!sstvFs().exists(out)) {
      return true;
    }
  }
  return false;
}

int listAudioFiles(AudioFileInfo* out, int maxFiles) {
  if (!gReady || !out || maxFiles <= 0) {
    return 0;
  }
  int count = 0;
  scanDir(out, maxFiles, count, "/", endsWithAudio);
  scanDir(out, maxFiles, count, "/audio", endsWithAudio);
  scanDir(out, maxFiles, count, "/sstv", endsWithAudio);
  sortByName(out, count, false);
  return count;
}

int listImageFiles(AudioFileInfo* out, int maxFiles) {
  if (!gReady || !out || maxFiles <= 0) {
    return 0;
  }
  int count = 0;
  scanDir(out, maxFiles, count, "/sstv", endsWithImage);
  sortByName(out, count, true);  // SSTV_0009 / newer timestamps first
  return count;
}

bool deleteStorageFile(const char* path) {
  if (!gReady || !path || path[0] == 0) {
    return false;
  }
  if (!sstvFs().exists(path)) {
    return false;
  }
  return sstvFs().remove(path);
}
