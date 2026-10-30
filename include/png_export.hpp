#pragma once

#include <stddef.h>

// Read a 24-bit BMP written by BmpWriter and encode a sibling .png beside it.
// e.g. /sstv/SSTV_0001.bmp → /sstv/SSTV_0001.png
bool savePngAlongsideBmp(const char* bmpPath);

// If path ends in .bmp and a matching .png exists, remove it too.
void deleteCompanionPng(const char* bmpPath);

// /sstv/foo.png → /sstv/foo.bmp (for viewing via the BMP when both exist).
bool pngSiblingBmpPath(char* out, size_t outLen, const char* pngPath);
