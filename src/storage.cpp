#include "storage.hpp"

#include "config.h"
#include "gps_clock.hpp"

#include <Arduino.h>
#include <SD.h>
#include <SPI.h>

#include <cstdio>
#include <cstring>
#include <strings.h>

namespace {

SPIClass gSd(VSPI);
bool gReady = false;

bool endsWithAudio(const char* name) {
  const char* dot = std::strrchr(name, '.');
  if (!dot) {
    return false;
  }
  return strcasecmp(dot, ".wav") == 0 || strcasecmp(dot, ".mp3") == 0 ||
         strcasecmp(dot, ".m4a") == 0 || strcasecmp(dot, ".aac") == 0;
}

const char* basenameOf(const char* path) {
  const char* slash = std::strrchr(path, '/');
  return slash ? slash + 1 : path;
}

void consider(AudioFileInfo* out, int maxFiles, int& count, const char* dir, const char* rawName) {
  if (!rawName || count >= maxFiles) {
    return;
  }
  const char* base = basenameOf(rawName);
  if (base[0] == 0 || base[0] == '.' || !endsWithAudio(base)) {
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

void scanDir(AudioFileInfo* out, int maxFiles, int& count, const char* dir) {
  File folder = SD.open(dir);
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
      consider(out, maxFiles, count, dir, entry.name());
    }
    entry.close();
    if (count >= maxFiles) {
      break;
    }
  }
  folder.close();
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
  File folder = SD.open("/sstv");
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
  if (!SD.exists(out)) {
    return true;
  }
  for (int n = 2; n < 1000; ++n) {
    std::snprintf(out, outLen, "%s_%d.bmp", stem, n);
    if (!SD.exists(out)) {
      return true;
    }
  }
  return false;
}

}  // namespace

bool storageBegin() {
  gSd.begin(kPinSdSck, kPinSdMiso, kPinSdMosi, kPinSdCs);
  pinMode(kPinSdCs, OUTPUT);
  digitalWrite(kPinSdCs, HIGH);
  gReady = SD.begin(kPinSdCs, gSd, 20000000);
  if (!gReady) {
    gReady = SD.begin(kPinSdCs, gSd, 4000000);
  }
  if (gReady) {
    SD.mkdir("/sstv");
    Serial.println("SD card mounted");
  } else {
    Serial.println("SD card not found");
  }
  return gReady;
}

bool storageReady() {
  return gReady;
}

bool makeImagePath(char* out, size_t outLen) {
  if (!gReady || !out || outLen < 28) {
    return false;
  }
  SD.mkdir("/sstv");
  int year, month, day, hour, minute, second;
  if (gpsClock(year, month, day, hour, minute, second)) {
    char stem[48];
    std::snprintf(stem, sizeof(stem), "/sstv/SSTV_%04d%02d%02d_%02d%02d%02d", year, month, day, hour, minute,
                  second);
    if (pickFreePath(out, outLen, stem)) {
      return true;
    }
  }
  // No GPS (or timestamp exhausted): SSTV_0001.bmp, SSTV_0002.bmp, …
  for (int n = nextSequence(); n < 100000; ++n) {
    std::snprintf(out, outLen, "/sstv/SSTV_%04d.bmp", n);
    if (!SD.exists(out)) {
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
  scanDir(out, maxFiles, count, "/");
  scanDir(out, maxFiles, count, "/audio");
  scanDir(out, maxFiles, count, "/sstv");
  for (int i = 1; i < count; ++i) {
    AudioFileInfo key = out[i];
    int j = i;
    while (j > 0 && strcasecmp(out[j - 1].name, key.name) > 0) {
      out[j] = out[j - 1];
      j -= 1;
    }
    out[j] = key;
  }
  return count;
}
