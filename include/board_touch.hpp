#pragma once

#include <stdint.h>

#if defined(BOARD_HASYOND35)

// Sitronix ST7123 @ 0x55 (native panel coords 320×480). Call after Wire.begin.
void boardTouchBegin();

// Returns true while a finger is down. x/y are UI canvas coords (480×320),
// remapped for kPanelSoftRotateDeg.
bool boardTouchRead(int16_t& x, int16_t& y);

#endif
