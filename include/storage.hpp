#pragma once

#include <stddef.h>
#include <stdint.h>

struct AudioFileInfo {
  char path[72];
  char name[40];
};

bool storageBegin();
bool storageReady();
// Poll for hotplug. CYD has no card-detect pin, so this probes the bus.
// Returns true when mounted/unmounted state changes. Pass allowMount=false
// while a decode/file read is in progress so we only notice removals.
bool storagePoll(bool allowMount = true);

// /sstv/SSTV_YYYYMMDD_HHMMSSZ.bmp when GPS UTC time is valid, otherwise
// /sstv/SSTV_0001.bmp and the next free number.
bool makeImagePath(char* out, size_t outLen);

int listAudioFiles(AudioFileInfo* out, int maxFiles);
// BMP/PNG under /sstv, newest names first (descending).
int listImageFiles(AudioFileInfo* out, int maxFiles);
bool deleteStorageFile(const char* path);
