/*----------------------------------------------------------------------------/
  Lovyan GFX - Graphics library for embedded devices.

Original Source:
 https://github.com/lovyan03/LovyanGFX/

Licence:
 [FreeBSD](https://github.com/lovyan03/LovyanGFX/blob/master/license.txt)

ST77916 QSPI panel support (e.g. Guition JC3636W518C, 360x360 round).

 QSPI bus plumbing adapted from Panel_SH8601Z (author lovyan03 / ciniml /
 tobozo). Init register sequence adapted from Panel_ST77961 and the
 JC3636W518 manufacturer initialization code (scr_st77916.h).
/----------------------------------------------------------------------------*/

#if defined(BOARD_HASYOND35)

#define LGFX_USE_V1
#include "Panel_ST77922.hpp"
#include <lgfx/v1/Bus.hpp>
#include <lgfx/v1/platforms/common.hpp>
#include <lgfx/v1/misc/pixelcopy.hpp>
#include <lgfx/v1/misc/colortype.hpp>
#include "driver/spi_master.h"

#if defined LGFX_USE_QSPI

namespace lgfx
{
 inline namespace v1
 {
//----------------------------------------------------------------------------

  // ST779xx family command aliases
  static constexpr uint8_t CMD_SLPOUT   = 0x11;
  static constexpr uint8_t CMD_DISPON   = 0x29;
  static constexpr uint8_t CMD_CASET    = 0x2A;
  static constexpr uint8_t CMD_RASET    = 0x2B;
  static constexpr uint8_t CMD_RAMWR    = 0x2C;
  static constexpr uint8_t CMD_MADCTL   = 0x36;
  static constexpr uint8_t CMD_COLMOD   = 0x3A;
  static constexpr uint8_t CMD_INVOFF   = 0x20;
  static constexpr uint8_t CMD_INVON    = 0x21;

  // MADCTL bits
  static constexpr uint8_t MAD_MY  = 0x80;
  static constexpr uint8_t MAD_MX  = 0x40;
  static constexpr uint8_t MAD_MV  = 0x20;
  static constexpr uint8_t MAD_RGB = 0x00;
  static constexpr uint8_t MAD_BGR = 0x08;

  // Per-rotation MADCTL base (mirror/exchange bits, no color-order bit).
  static constexpr uint8_t madctl_table[8] = {
    MAD_RGB,                    // 0
    MAD_MV | MAD_MX,            // 1
    MAD_MX | MAD_MY,            // 2
    MAD_MV | MAD_MY,            // 3
    MAD_MY,                     // 4 (mirror)
    MAD_MV,                     // 5
    MAD_MX,                     // 6
    MAD_MV | MAD_MX | MAD_MY,   // 7
  };

  const uint8_t* Panel_ST77922::getInitCommands(uint8_t listno) const
  {
    // ES3C35P vendor table (trimmed) + SLPOUT / INVON / DISPON.
    static constexpr uint8_t list0[] = {
        0xF1, 1, 0x00,
        0x60, 3, 0x00, 0x00, 0x00,
        0x65, 1, 0x80,
        0x79, 1, 0x06,
        0x7B, 3, 0x00, 0x08, 0x08,
        0x80, 11, 0x55, 0x62, 0x2F, 0x17, 0xF0, 0x52, 0x70, 0xD2, 0x52, 0x62, 0xEA,
        0x81, 4, 0x26, 0x52, 0x72, 0x27,
        0x84, 2, 0x92, 0x25,
        0x87, 6, 0x10, 0x10, 0x58, 0x00, 0x02, 0x3A,
        0x88, 15, 0x00, 0x00, 0x2C, 0x10, 0x04, 0x00, 0x00, 0x00, 0x01, 0x01, 0x01, 0x01, 0x01, 0x00, 0x06,
        0x89, 3, 0x00, 0x00, 0x00,
        0x8A, 11, 0x13, 0x00, 0x2C, 0x00, 0x00, 0x2C, 0x10, 0x10, 0x00, 0x3E, 0x19,
        0x8B, 9, 0x15, 0xB1, 0xB1, 0x44, 0x96, 0x2C, 0x10, 0x97, 0x8E,
        0x8C, 13, 0x1D, 0xB1, 0xB1, 0x44, 0x96, 0x2C, 0x10, 0x50, 0x0F, 0x01, 0xC5, 0x12, 0x09,
        0x8D, 1, 0x0C,
        0x8E, 6, 0x33, 0x01, 0x0C, 0x13, 0x01, 0x01,
        0xB3, 2, 0x00, 0x30,
        0xF1, 1, 0x00,
        0x71, 1, 0xD0,
        0x66, 2, 0x02, 0x3F,
        0xBE, 3, 0x26, 0x00, 0x9D,
        0x70, 12, 0x01, 0xA6, 0x11, 0x40, 0xE0, 0x00, 0x11, 0x60, 0x11, 0x00, 0x00, 0x1A,
        0x90, 9, 0x04, 0x04, 0x55, 0x74, 0x00, 0x40, 0x43, 0x2D, 0x2D,
        0x91, 9, 0x04, 0x04, 0x55, 0x75, 0x00, 0x40, 0x42, 0x2D, 0x2D,
        0x92, 10, 0x04, 0x44, 0x55, 0xC0, 0x06, 0x00, 0x07, 0x05, 0x90, 0x2D,
        0x93, 10, 0x04, 0x43, 0x11, 0x00, 0x00, 0x00, 0x00, 0x05, 0x90, 0x2D,
        0x94, 6, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
        0x95, 5, 0x96, 0x16, 0x00, 0x00, 0xFF,
        0x96, 12, 0x44, 0x53, 0x03, 0x12, 0x23, 0x24, 0x06, 0x05, 0x9A, 0x2D, 0x00, 0x44,
        0x97, 12, 0x44, 0x53, 0x47, 0x56, 0x20, 0x20, 0x02, 0x01, 0x9A, 0x2D, 0x00, 0x44,
        0xBA, 5, 0x55, 0x9A, 0x2D, 0x9A, 0x2D,
        0x9A, 7, 0x40, 0x00, 0x06, 0x00, 0x00, 0x00, 0x00,
        0x9B, 7, 0x00, 0x00, 0x06, 0x00, 0x00, 0x00, 0x00,
        0x9C, 13, 0x5C, 0x12, 0x00, 0x00, 0x10, 0x12, 0x00, 0x00, 0x10, 0x02, 0x00, 0x00, 0x00,
        0x9D, 8, 0x8A, 0x51, 0x00, 0x00, 0x00, 0x80, 0x1E, 0x01,
        0x9E, 7, 0x51, 0x00, 0x00, 0x00, 0x80, 0x1E, 0x01,
        0xB4, 12, 0x1D, 0x1C, 0x1E, 0x0B, 0x14, 0x02, 0x13, 0x09, 0x1E, 0x00, 0x1E, 0x10,
        0xB5, 12, 0x1D, 0x1C, 0x1E, 0x0A, 0x15, 0x03, 0x11, 0x08, 0x1E, 0x01, 0x1E, 0x12,
        0xB6, 7, 0x77, 0x77, 0x00, 0x0A, 0xFF, 0x0A, 0xFF,
        0x86, 14, 0xC6, 0x04, 0xB1, 0x02, 0x58, 0x12, 0x58, 0x0C, 0x13, 0x01, 0xA5, 0x00, 0xA5, 0xA5,
        0xB7, 16, 0x07, 0x0A, 0x0E, 0x06, 0x05, 0x03, 0x2B, 0x03, 0x03, 0x42, 0x07, 0x10, 0x10, 0x2E, 0x3F, 0x0D,
        0xB8, 16, 0x07, 0x0A, 0x0D, 0x05, 0x05, 0x02, 0x2B, 0x02, 0x03, 0x42, 0x06, 0x10, 0x0F, 0x2E, 0x3F, 0x0D,
        0xB9, 2, 0x23, 0x23,
        0xBF, 6, 0x10, 0x14, 0x14, 0x0B, 0x0B, 0x0B,
        0xF2, 1, 0x00,
        0x73, 5, 0x04, 0xDA, 0x12, 0x54, 0x47,
        0x77, 5, 0x6B, 0x5B, 0xFD, 0xC3, 0xC5,
        0x7A, 2, 0x15, 0x27,
        0x7B, 2, 0x04, 0x57,
        0x7E, 2, 0x01, 0x0E,
        0xBF, 1, 0x36,
        0xE3, 2, 0x40, 0x40,
        0xF0, 1, 0x00,
        0xD0, 1, 0x00,
        0x2A, 4, 0x00, 0x00, 0x01, 0x3F,
        0x2B, 4, 0x00, 0x00, 0x01, 0xDF,
        0x11, CMD_INIT_DELAY, 120,
        // Vendor + xiaozhi bake INVON before DISPON on this module.
        0x21, 0,
        0x29, 0,
        0xFF, 0xFF,
    };
    switch (listno) {
    case 0: return list0;
    default: return nullptr;
    }
  }

  bool Panel_ST77922::init(bool use_reset)
  {
    if (!Panel_Device::init(use_reset)) {
      return false;
    }

    // Run the long vendor pre-configuration sequence
    command_list(getInitCommands(0));

    // Send MADCTL (color order + rotation) via command_list so it lands
    // reliably on QSPI panels. Inversion and color depth are applied by the
    // framework immediately after init() returns (invertDisplay / setColorDepth).
    uint8_t madctl = madctl_table[_internal_rotation & 7];
    madctl |= _cfg.rgb_order ? MAD_RGB : MAD_BGR;

    const uint8_t cmds[] =
    {
        CMD_MADCTL, 1, madctl,
        0xFF, 0xFF
    };
    command_list(cmds);

    setColorDepth(rgb565_2Byte);  // sends CMD_COLMOD (0x3A)

    // Seed _invert from cfg so the framework's invertDisplay() call in
    // init_impl() reinforces the right state.
    _invert = _cfg.invert;

    return true;
  }

  void Panel_ST77922::update_madctl(void)
  {
    uint8_t madctl = madctl_table[_internal_rotation & 7];
    madctl |= _cfg.rgb_order ? MAD_RGB : MAD_BGR;

    const uint8_t cmds[] = {
        CMD_MADCTL, 1, madctl,
        0xFF, 0xFF
    };
    command_list(cmds);
  }

  void Panel_ST77922::setRotation(uint_fast8_t r)
  {
    r &= 7;
    _rotation = r;
    _internal_rotation = ((r + _cfg.offset_rotation) & 3) | ((r & 4) ^ (_cfg.offset_rotation & 4));

    auto ox = _cfg.offset_x;
    auto oy = _cfg.offset_y;
    auto pw = _cfg.panel_width;
    auto ph = _cfg.panel_height;
    auto mw = _cfg.memory_width;
    auto mh = _cfg.memory_height;
    if (_internal_rotation & 1)
    {
      std::swap(ox, oy);
      std::swap(pw, ph);
      std::swap(mw, mh);
    }
    _width  = pw;
    _height = ph;
    _colstart = (_internal_rotation & 2) ? mw - (pw + ox) : ox;
    _rowstart = ((1 << _internal_rotation) & 0b10010110) ? mh - (ph + oy) : oy;
    _xs = _xe = _ys = _ye = INT16_MAX;

    update_madctl();
  }

  void Panel_ST77922::setInvert(bool invert)
  {
    _invert = invert;
    startWrite();
    cs_control(false);
    write_cmd(invert ? CMD_INVON : CMD_INVOFF);
    _bus->wait();
    cs_control(true);
    endWrite();
  }

  void Panel_ST77922::setSleep(bool flg)
  {
    startWrite();
    cs_control(false);
    if (flg) {
      write_cmd(0x10); // sleep in
    } else {
      write_cmd(CMD_SLPOUT);
      delay(120);
    }
    _bus->wait();
    cs_control(true);
    endWrite();
  }

  void Panel_ST77922::setPowerSave(bool) {}
  void Panel_ST77922::waitDisplay(void) {}
  bool Panel_ST77922::displayBusy(void) { return false; }

  color_depth_t Panel_ST77922::setColorDepth(color_depth_t depth)
  {
    uint8_t cmd_send = 0;
    // Vendor / xiaozhi / ESPHome use COLMOD 0x01 for RGB565 on this glass.
    // 0x55 is accepted by some ST779xx parts but yields purple garbage here.
    if (depth == rgb565_2Byte) { cmd_send = 0x01; }
    else if (depth == rgb666_3Byte) { cmd_send = 0x66; }
    else { return _write_depth; }
    _write_depth = depth;
    _read_depth = depth;
    _write_bits = ((int)depth & color_depth_t::bit_mask);
    _read_bits  = _write_bits;

    startWrite();
    cs_control(false);
    write_cmd(CMD_COLMOD);
    _bus->writeCommand(cmd_send, 8);
    _bus->wait();
    cs_control(true);
    endWrite();

    return _write_depth;
  }

  void Panel_ST77922::command_list(const uint8_t *addr)
  {
    startWrite();
    for (;;)
    {
      uint8_t cmd = *addr++;
      uint8_t num = *addr++;
      if (cmd == 0xFF && num == 0xFF) break;

      // write_cmd() handles CS cycling (deassert prev, assert for this cmd).
      this->write_cmd(cmd);
      uint_fast8_t ms = num & CMD_INIT_DELAY;
      num &= ~CMD_INIT_DELAY;
      if (num)
      {
        // Parameters follow the command with CS still asserted, on the data phase.
        do {
          _bus->writeCommand(*addr++, 8);
        } while (--num);
      }
      _bus->wait();

      if (ms)
      {
        ms = *addr++;
        cs_control(true);
        delay( (ms == 255 ? 500 : ms) );
        cs_control(false);
      }
    }
    _bus->wait();
    cs_control(true);
    endWrite();
  }

  void Panel_ST77922::write_cmd(uint8_t cmd)
  {
    // QSPI command frame: 0x02 opcode, then 8-bit cmd in the 3rd byte.
    // Bytes on wire: 0x02 0x00 <cmd> 0x00. Deassert/reassert CS around it so
    // the command phase is cleanly delimited from the following data phase.
    _bus->wait();
    cs_control(true);
    uint8_t cmd_buffer[4] = {0x02, 0x00, 0x00, 0x00};
    cmd_buffer[2] = cmd;
    cs_control(false);
    for (int i = 0; i < 4; i++) {
      _bus->writeCommand(cmd_buffer[i], 8);
    }
  }

  void Panel_ST77922::start_qspi(void)
  {
    // Begin pixel data transmission: single 32-bit command frame for RAMWR.
    // Bytes on wire: 0x32 0x00 0x2C 0x00 (0x32 opcode = 4-wire color write).
    // Sending it as ONE 32-bit writeCommand (not four 8-bit) is required so the
    // SPI peripheral delimits the command phase before the quad data phase.
    _bus->wait();
    cs_control(true);
    cs_control(false);
    _bus->writeCommand(0x002C0032, 32);
  }

  void Panel_ST77922::end_qspi(void)
  {
    // Intentionally empty: CS stays asserted after pixel data. The next
    // write_cmd()/start_qspi() deasserts CS, matching the working QSPI panels.
  }

  void Panel_ST77922::beginTransaction(void)
  {
    if (_in_transaction) return;
    _in_transaction = true;
    _bus->beginTransaction();
  }

  void Panel_ST77922::endTransaction(void)
  {
    if (!_in_transaction) return;
    _in_transaction = false;

    if (_has_align_data)
    {
      _has_align_data = false;
      _bus->writeData(0, 8);
    }
    _bus->endTransaction();
  }

  void Panel_ST77922::write_bytes(const uint8_t* data, uint32_t len, bool use_dma)
  {
    start_qspi();
    _bus->writeBytes(data, len, true, use_dma);
  }

  void Panel_ST77922::setWindow(uint_fast16_t xs, uint_fast16_t ys, uint_fast16_t xe, uint_fast16_t ye)
  {
    if ((xe - xs) >= _width)  { xs = 0; xe = _width  - 1; }
    if ((ye - ys) >= _height) { ys = 0; ye = _height - 1; }

    xs += _colstart; xe += _colstart;
    ys += _rowstart; ye += _rowstart;

    // CASET: send the 4 address bytes as ONE 32-bit data word (big-endian).
    write_cmd(CMD_CASET);
    _bus->writeCommand(__builtin_bswap32((uint32_t)xs << 16 | xe), 32);

    // RASET
    write_cmd(CMD_RASET);
    _bus->writeCommand(__builtin_bswap32((uint32_t)ys << 16 | ye), 32);
    _bus->wait();
  }

  void Panel_ST77922::writeBlock(uint32_t rawcolor, uint32_t len)
  {
    start_qspi();
    _bus->writeDataRepeat(rawcolor, _write_bits, len);
  }

  void Panel_ST77922::writePixels(pixelcopy_t* param, uint32_t len, bool use_dma)
  {
    start_qspi();
    if (param->no_convert) {
      _bus->writeBytes(reinterpret_cast<const uint8_t*>(param->src_data), len * _write_bits >> 3, true, use_dma);
    } else {
      _bus->writePixels(param, len);
    }
    if (_cfg.dlen_16bit && (_write_bits & 15) && (len & 1)) {
      _has_align_data = !_has_align_data;
    }
    _bus->wait();
  }

  void Panel_ST77922::drawPixelPreclipped(uint_fast16_t x, uint_fast16_t y, uint32_t rawcolor)
  {
    setWindow(x, y, x, y);
    if (_cfg.dlen_16bit) { _has_align_data = (_write_bits & 15); }
    start_qspi();
    _bus->writeData(rawcolor, _write_bits);
  }

  void Panel_ST77922::writeFillRectPreclipped(uint_fast16_t x, uint_fast16_t y, uint_fast16_t w, uint_fast16_t h, uint32_t rawcolor)
  {
    uint32_t len = w * h;
    uint_fast16_t xe = w + x - 1;
    uint_fast16_t ye = y + h - 1;

    setWindow(x, y, xe, ye);
    start_qspi();
    _bus->writeDataRepeat(rawcolor, _write_bits, len);
  }

  void Panel_ST77922::writeImage(uint_fast16_t x, uint_fast16_t y, uint_fast16_t w, uint_fast16_t h, pixelcopy_t* param, bool use_dma)
  {
    auto bytes = param->dst_bits >> 3;
    auto src_x = param->src_x;

    if (param->transp == pixelcopy_t::NON_TRANSP)
    {
      if (param->no_convert)
      {
        auto wb = w * bytes;
        uint32_t i = (src_x + param->src_y * param->src_bitwidth) * bytes;
        auto src = &((const uint8_t*)param->src_data)[i];
        setWindow(x, y, x + w - 1, y + h - 1);
        if (param->src_bitwidth == w || h == 1)
        {
          write_bytes(src, wb * h, use_dma);
        }
        else
        {
          auto add = param->src_bitwidth * bytes;
          if (use_dma)
          {
            if (_cfg.dlen_16bit && ((wb * h) & 1))
            {
              _has_align_data = !_has_align_data;
            }
            do
            {
              _bus->addDMAQueue(src, wb);
              src += add;
            } while (--h);
            _bus->execDMAQueue();
          }
          else
          {
            do
            {
              write_bytes(src, wb, false);
              src += add;
            } while (--h);
          }
        }
      }
      else
      {
        if (!_bus->busy())
        {
          static constexpr uint32_t WRITEPIXELS_MAXLEN = 32767;

          setWindow(x, y, x + w - 1, y + h - 1);
          bool nogap = (h == 1) || (param->src_y32_add == 0 && ((param->src_bitwidth << pixelcopy_t::FP_SCALE) == (w * param->src_x32_add)));
          if (nogap && (w * h <= WRITEPIXELS_MAXLEN))
          {
            writePixels(param, w * h, use_dma);
          }
          else
          {
            uint_fast16_t h_step = nogap ? WRITEPIXELS_MAXLEN / w : 1;
            uint_fast16_t h_len = (h_step > 1) ? ((h - 1) % h_step) + 1 : 1;
            writePixels(param, w * h_len, use_dma);
            if (h -= h_len)
            {
              param->src_y += h_len;
              do
              {
                param->src_x = src_x;
                writePixels(param, w * h_step, use_dma);
                param->src_y += h_step;
              } while (h -= h_step);
            }
          }
        }
        else
        {
          size_t wb = w * bytes;
          auto buf = _bus->getDMABuffer(wb);
          param->fp_copy(buf, 0, w, param);
          setWindow(x, y, x + w - 1, y + h - 1);
          write_bytes(buf, wb, true);
          _has_align_data = (_cfg.dlen_16bit && (_write_bits & 15) && (w & h & 1));
          while (--h)
          {
            param->src_x = src_x;
            param->src_y++;
            buf = _bus->getDMABuffer(wb);
            param->fp_copy(buf, 0, w, param);
            write_bytes(buf, wb, true);
          }
        }
      }
    }
    else
    {
      h += y;
      uint32_t wb = w * bytes;
      do
      {
        uint32_t i = 0;
        while (w != (i = param->fp_skip(i, w, param)))
        {
          auto buf = _bus->getDMABuffer(wb);
          int32_t len = param->fp_copy(buf, 0, w - i, param);
          setWindow(x + i, y, x + i + len - 1, y);
          write_bytes(buf, len * bytes, true);
          if (w == (i += len)) break;
        }
        param->src_x = src_x;
        param->src_y++;
      } while (++y != h);
    }
  }

  uint32_t Panel_ST77922::readCommand(uint_fast16_t, uint_fast8_t, uint_fast8_t) { return 0; }
  uint32_t Panel_ST77922::readData(uint_fast8_t, uint_fast8_t) { return 0; }
  void Panel_ST77922::readRect(uint_fast16_t, uint_fast16_t, uint_fast16_t, uint_fast16_t, void*, pixelcopy_t*) {}

//----------------------------------------------------------------------------
 }
}

#endif  // LGFX_USE_QSPI
#endif  // BOARD_HASYOND35