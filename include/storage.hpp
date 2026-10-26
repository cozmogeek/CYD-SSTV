#pragma once

#include <stddef.h>
#include <stdint.h>

struct AudioFileInfo {
  char path[72];
  char name[40];
};

bool storageBegin();
bool storageReady();

// /sstv/SSTV_YYYYMMDD_HHMMSS.bmp when GPS time is valid, otherwise
// /sstv/SSTV_0001.bmp and the next free number.
bool makeImagePath(char* out, size_t outLen);

int listAudioFiles(AudioFileInfo* out, int maxFiles);
// BMPs under /sstv (newest names last after sort).
int listImageFiles(AudioFileInfo* out, int maxFiles);
bool deleteStorageFile(const char* path);
