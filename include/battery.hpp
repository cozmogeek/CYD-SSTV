#pragma once

#include <stdint.h>

// Hosyond ES3C35P: GPIO8 battery sense (÷2 divider). CYD: no hardware.
void batteryBegin();
void batteryPoll();

bool batteryAvailable();
// Smoothed pack voltage (V). 0 if unavailable.
float batteryVolts();
// 0–100 from a LiPo pillow discharge curve (not linear with voltage).
int batteryPercent();
