#pragma once

#define LGFX_USE_V1
#include <LovyanGFX.hpp>

#include "config.h"

// Two common CYD panels exist:
//   - Single micro-USB  → usually ILI9341 (offset_rotation 2)
//   - USB-C / dual-USB  → usually ST7789  (offset_rotation 0)
// Using the wrong one often leaves a blank strip on one side of the glass
// even when rotation "looks upright". Build with -DCYD_PANEL_ILI9341 for the
// micro-USB ILI9341 variant; default is ST7789.

class LGFX : public lgfx::LGFX_Device {
#if defined(CYD_PANEL_ILI9341)
  lgfx::Panel_ILI9341 panel_;
#else
  lgfx::Panel_ST7789 panel_;
#endif
  lgfx::Bus_SPI bus_;
  lgfx::Light_PWM light_;
  lgfx::Touch_XPT2046 touch_;

 public:
  LGFX() {
    {
      auto cfg = bus_.config();
      cfg.spi_host = HSPI_HOST;
      cfg.spi_mode = 0;
#if defined(CYD_PANEL_ILI9341)
      cfg.freq_write = 40000000;
#else
      cfg.freq_write = 80000000;
#endif
      cfg.freq_read = 16000000;
      cfg.spi_3wire = false;
      cfg.use_lock = true;
      cfg.dma_channel = 1;
      cfg.pin_sclk = kPinTftSclk;
      cfg.pin_mosi = kPinTftMosi;
      cfg.pin_miso = kPinTftMiso;
      cfg.pin_dc = kPinTftDc;
      bus_.config(cfg);
      panel_.setBus(&bus_);
    }
    {
      auto cfg = panel_.config();
      cfg.pin_cs = kPinTftCs;
      cfg.pin_rst = -1;
      cfg.pin_busy = -1;
      cfg.memory_width = 240;
      cfg.memory_height = 320;
      cfg.panel_width = 240;
      cfg.panel_height = 320;
      cfg.offset_x = 0;
      cfg.offset_y = 0;
#if defined(CYD_PANEL_ILI9341)
      cfg.offset_rotation = 2;
      cfg.dummy_read_pixel = 8;
#else
      cfg.offset_rotation = 0;
      cfg.dummy_read_pixel = 16;
#endif
      cfg.dummy_read_bits = 1;
      cfg.readable = false;
      cfg.invert = false;
      cfg.rgb_order = false;
      cfg.dlen_16bit = false;
      cfg.bus_shared = false;
      panel_.config(cfg);
    }
    {
      auto cfg = light_.config();
      cfg.pin_bl = kPinTftBl;
      cfg.invert = false;
      cfg.freq = 12000;
      cfg.pwm_channel = 7;
      light_.config(cfg);
      panel_.setLight(&light_);
    }
    {
      auto cfg = touch_.config();
      cfg.x_min = 300;
      cfg.x_max = 3900;
      cfg.y_min = 3700;
      cfg.y_max = 200;
      cfg.pin_int = kPinTpIrq;
      cfg.bus_shared = false;
#if defined(CYD_PANEL_ILI9341)
      cfg.offset_rotation = 0;
#else
      cfg.offset_rotation = 2;
#endif
      cfg.spi_host = -1;
      cfg.freq = 2500000;
      cfg.pin_sclk = kPinTpSclk;
      cfg.pin_mosi = kPinTpMosi;
      cfg.pin_miso = kPinTpMiso;
      cfg.pin_cs = kPinTpCs;
      touch_.config(cfg);
      panel_.setTouch(&touch_);
    }
    setPanel(&panel_);
  }
};
