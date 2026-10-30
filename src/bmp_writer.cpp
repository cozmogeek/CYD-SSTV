#include "bmp_writer.hpp"

#include "sstv_fs.hpp"

#include <cstdio>
#include <cstring>

namespace {
constexpr uint32_t kRowBytes = 2048;
}

namespace {

void wr16(uint8_t* p, uint16_t v) {
  p[0] = static_cast<uint8_t>(v);
  p[1] = static_cast<uint8_t>(v >> 8);
}

void wr32(uint8_t* p, uint32_t v) {
  p[0] = static_cast<uint8_t>(v);
  p[1] = static_cast<uint8_t>(v >> 8);
  p[2] = static_cast<uint8_t>(v >> 16);
  p[3] = static_cast<uint8_t>(v >> 24);
}

}  // namespace

bool BmpWriter::open(const char* path, int width, int height) {
  close();
  if (!path || width < 1 || height < 1 || width > 2000) {
    return false;
  }
  File file = sstvFs().open(path, FILE_WRITE);
  if (!file) {
    return false;
  }
  // Truncate a leftover file with the same name.
  file.close();
  sstvFs().remove(path);
  file = sstvFs().open(path, FILE_WRITE);
  if (!file) {
    return false;
  }

  width_ = width;
  height_ = height;
  rows_ = 0;
  stride_ = (static_cast<uint32_t>(width) * 3u + 3u) & ~3u;
  std::snprintf(path_, sizeof(path_), "%s", path);

  uint8_t hdr[54];
  std::memset(hdr, 0, sizeof(hdr));
  hdr[0] = 'B';
  hdr[1] = 'M';
  const uint32_t imageBytes = stride_ * static_cast<uint32_t>(height);
  wr32(hdr + 2, 54u + imageBytes);
  wr32(hdr + 10, 54);
  wr32(hdr + 14, 40);
  wr32(hdr + 18, static_cast<uint32_t>(width));
  wr32(hdr + 22, static_cast<uint32_t>(-height));  // top-down, so we can stream
  wr16(hdr + 26, 1);
  wr16(hdr + 28, 24);
  wr32(hdr + 34, imageBytes);
  wr32(hdr + 38, 2835);
  wr32(hdr + 42, 2835);

  file_ = new File(file);
  File* out = static_cast<File*>(file_);
  if (out->write(hdr, sizeof(hdr)) != sizeof(hdr)) {
    close();
    sstvFs().remove(path);
    return false;
  }
  open_ = true;
  return true;
}

bool BmpWriter::writeRgb(const uint8_t* rgb, int width) {
  if (!open_ || !rgb || width != width_) {
    return false;
  }
  static uint8_t row[kRowBytes];
  if (stride_ > sizeof(row)) {
    return false;
  }
  std::memset(row, 0, stride_);
  for (int x = 0; x < width_; ++x) {
    row[x * 3 + 0] = rgb[x * 3 + 2];
    row[x * 3 + 1] = rgb[x * 3 + 1];
    row[x * 3 + 2] = rgb[x * 3 + 0];
  }
  File* out = static_cast<File*>(file_);
  if (out->write(row, stride_) != stride_) {
    return false;
  }
  rows_ += 1;
  return true;
}

void BmpWriter::patchHeader() {
  if (!file_ || rows_ <= 0) {
    return;
  }
  const uint32_t imageBytes = stride_ * static_cast<uint32_t>(rows_);
  const uint32_t fileBytes = 54u + imageBytes;
  uint8_t b[4];
  File* out = static_cast<File*>(file_);
  wr32(b, fileBytes);
  out->seek(2);
  out->write(b, 4);
  wr32(b, static_cast<uint32_t>(-rows_));
  out->seek(22);
  out->write(b, 4);
  wr32(b, imageBytes);
  out->seek(34);
  out->write(b, 4);
}

void BmpWriter::close() {
  if (!file_) {
    open_ = false;
    rows_ = 0;
    path_[0] = 0;
    return;
  }
  File* out = static_cast<File*>(file_);
  if (open_ && rows_ == 0) {
    out->close();
    delete out;
    file_ = nullptr;
    open_ = false;
    if (path_[0]) {
      sstvFs().remove(path_);
    }
    path_[0] = 0;
    return;
  }
  if (open_ && rows_ != height_) {
    patchHeader();
  }
  out->flush();
  out->close();
  delete out;
  file_ = nullptr;
  open_ = false;
}

void BmpWriter::abort() {
  if (file_) {
    File* out = static_cast<File*>(file_);
    out->close();
    delete out;
    file_ = nullptr;
  }
  open_ = false;
  rows_ = 0;
  if (path_[0]) {
    sstvFs().remove(path_);
    path_[0] = 0;
  }
}
