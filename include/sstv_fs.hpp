#pragma once

#include <FS.h>

#if defined(BOARD_HASYOND35)
#include <SD_MMC.h>
inline fs::FS& sstvFs() { return SD_MMC; }
#else
#include <SD.h>
inline fs::FS& sstvFs() { return SD; }
#endif
