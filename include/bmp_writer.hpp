#pragma once

#include <stdint.h>

// Streams a 24-bit top-down BMP. Rows are written as they are decoded so the
// whole picture never has to sit in RAM. close() rewrites the height if the
// user stopped before the last line.

class BmpWriter {
 public:
  bool open(const char* path, int width, int height);
  bool writeRgb(const uint8_t* rgb, int width);
  // Keep the file (patch height if short). Deletes the file when rows == 0.
  void close();
  // Always delete the file — use when nothing useful was decoded.
  void abort();
  bool isOpen() const { return open_; }
  int rows() const { return rows_; }
  int height() const { return height_; }
  const char* path() const { return path_; }

 private:
  bool open_ = false;
  int width_ = 0;
  int height_ = 0;
  int rows_ = 0;
  uint32_t stride_ = 0;
  char path_[80] = {0};
  void* file_ = nullptr;

  void patchHeader();
};
