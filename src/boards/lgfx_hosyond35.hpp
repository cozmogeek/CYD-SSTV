#pragma once

#define LGFX_USE_V1
#include <LovyanGFX.hpp>

#include "Panel_ST77922.hpp"
#include "config.h"

// ES3C35P / Hosyond 3.5": ST77922 over QSPI, backlight GPIO41, touch on I2C
// (polled separately — Sitronix @ 0x55 is not an XPT2046).

class LGFX : public lgfx::LGFX_Device {
  lgfx::Panel_ST77922 panel_;
  lgfx::Bus_SPI bus_;
  lgfx::Light_PWM light_;

 public:
  LGFX() {
    {
      auto cfg = bus_.config();
      cfg.spi_host = SPI2_HOST;
      cfg.spi_mode = 0;
      cfg.freq_write = 40000000UL;
      cfg.freq_read = 16000000UL;
      cfg.spi_3wire = true;
      cfg.use_lock = true;
      cfg.dma_channel = SPI_DMA_CH_AUTO;
      cfg.pin_sclk = kPinTftSclk;
      cfg.pin_io0 = kPinTftD0;
      cfg.pin_io1 = kPinTftD1;
      cfg.pin_io2 = kPinTftD2;
      cfg.pin_io3 = kPinTftD3;
      bus_.config(cfg);
      panel_.setBus(&bus_);
    }
    {
      auto cfg = panel_.config();
      cfg.pin_cs = kPinTftCs;
      cfg.pin_rst = -1;  // shared with CHIP_PU
      cfg.pin_busy = -1;
      cfg.memory_width = 320;
      cfg.memory_height = 480;
      cfg.panel_width = 320;
      cfg.panel_height = 480;
      cfg.offset_x = 0;
      cfg.offset_y = 0;
      cfg.offset_rotation = 0;
      cfg.dummy_read_pixel = 8;
      cfg.dummy_read_bits = 1;
      cfg.readable = false;
      // ESPHome: invert_colors true + RGB. xiaozhi bakes INVON then BGR;
      // COLMOD 0x01 + invert is what clears the purple cast on this glass.
      cfg.invert = true;
      cfg.rgb_order = true;
      cfg.dlen_16bit = false;
      cfg.bus_shared = false;
      panel_.config(cfg);
    }
    {
      auto cfg = light_.config();
      cfg.pin_bl = kPinTftBl;
      cfg.invert = false;
      cfg.freq = 5000;
      cfg.pwm_channel = 0;
      light_.config(cfg);
      panel_.setLight(&light_);
    }
    setPanel(&panel_);
  }
};
