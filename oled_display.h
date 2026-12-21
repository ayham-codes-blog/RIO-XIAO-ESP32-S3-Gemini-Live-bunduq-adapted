#pragma once

// Bunduq: the SSD1306 OLED is gone. Every oled*() function RIO calls now lives
// in tft_display.h (ST7789 320x240), with the same names and enums, so
// gemini_live.cpp, music.cpp and rio_assistant.ino compile unchanged.
//
// Delete oled_display.cpp from the repo: it would redefine these functions.
#include "tft_display.h"
