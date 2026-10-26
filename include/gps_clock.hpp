#pragma once

#include <stdint.h>

void gpsBegin();
void gpsPoll();

// True when a GPS is producing a plausible UTC time.
bool gpsClock(int& year, int& month, int& day, int& hour, int& minute, int& second);

// Bytes seen on the GPS serial port. Stays at 0 when no module is fitted.
uint32_t gpsChars();

// True once NMEA bytes have been seen (link up; fix may still be pending).
bool gpsLinkUp();
