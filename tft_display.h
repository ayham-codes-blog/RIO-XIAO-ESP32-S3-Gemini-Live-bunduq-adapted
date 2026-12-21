#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

// Bunduq face on the ST7789 320x240 landscape TFT (SPI mode 0 @ 40 MHz, BGR,
// CS tied to GND, GPIO 3 hardware reset, 65% PWM backlight): sky-blue RoboEyes,
// live captions, now-playing strip, Pomodoro countdown and a status log.
//
// This keeps RIO's whole oled_* API (same names, same enums), so gemini_live.cpp,
// music.cpp and rio_assistant.ino compile unchanged: oled_display.h is now a
// one-line shim that includes this file.
//
// Like RIO's version, all drawing happens on ONE task started by oledBegin().
// Every function below only stamps shared state under a short mutex, so they are
// safe to call from micTask / spkTask / netTask / loop() and never block on SPI.

enum OledEyeMode {
    OLED_MODE_IDLE = 0,      // idle blink + glance
    OLED_MODE_LISTENING,     // wide, lighter eyes
    OLED_MODE_PROCESSING,    // eyes up and sweeping, "..." dots
    OLED_MODE_SPEAKING,      // happy lids bouncing with the output audio level
    OLED_MODE_ERROR,         // red, drooping eyes
    OLED_MODE_SLEEP,         // closed eyes, dimmed backlight (privacy / paused)
    OLED_MODE_COUNT
};

// One-shot overlays (~1.4 s). The camera ones are kept so existing call sites
// still compile; with no camera they just make the eyes pop wide.
enum OledEyeTool {
    OLED_TOOL_IMAGE = 0,
    OLED_TOOL_CAPTURE,
    OLED_TOOL_MUSIC,
    OLED_TOOL_PLAY,
    OLED_TOOL_COUNT
};

// ---- bring-up ---------------------------------------------------------------

// Pulses the TFT reset line (GPIO 3: LOW 50 ms, HIGH 150 ms) and keeps the
// backlight off. Call it FIRST in setup(), before Wi-Fi or anything heavy: it is
// what makes the panel immune to the white-screen power-up glitch.
// Idempotent; oledBegin() calls it too if you forgot.
void tftEarlyReset();

// Brings up the panel, starts the render task and fades the backlight to 65%.
// False if the framebuffer (153 KB PSRAM) could not be allocated; callers
// should carry on without a display rather than halt.
bool oledBegin();

// Backlight 0..100 %. Safe from any task.
void tftSetBacklight(uint8_t percent);

// ---- eyes -------------------------------------------------------------------

void oledSetMode(OledEyeMode mode);
OledEyeMode oledGetMode();
void oledTriggerTool(OledEyeTool tool);

// Feed the speaker path's PCM here (audio_out.cpp does it) so the Speaking eyes
// and Radio/Music eyes bounce with the real output level. Cheap; any task.
void tftNoteOutput(const int16_t* pcm, size_t samples);

// ---- subtitles --------------------------------------------------------------
// Fragments append and word-wrap; the last two lines stay on screen. The text is
// romanised to ASCII (Hindi -> Hinglish, Arabic -> arabizi) because the built-in
// 5x7 font cannot shape those scripts.

void oledSubtitleRio(const char* text);
void oledSubtitleUser(const char* text);
void oledSubtitleClear();

// ---- now playing / radio ------------------------------------------------------
// Persistent strip along the bottom with a scrolling title. While it is on and
// the mode is IDLE, the eyes sway lazily with the music.

void oledMusicStart(const char* title);
void oledMusicStop();

// ---- Pomodoro -----------------------------------------------------------------
// Countdown chip in the top-right corner with a progress bar. When it reaches
// zero the face turns happy, "TIME UP!" flashes and tftPomodoroTakeFinished()
// returns true exactly once, so loop() can play the chime. 1 s .. 99 min.

void     tftPomodoroStart(uint32_t seconds, const char* label);
void     tftPomodoroStop();                 // cancels a running timer or dismisses TIME UP
bool     tftPomodoroActive();               // true while counting down
uint32_t tftPomodoroRemainingSec();         // 0 when not running
bool     tftPomodoroTakeFinished();         // true once, after the countdown ends

// ---- status -----------------------------------------------------------------

void oledSetNet(bool up);                   // small "NO WIFI" tag while down
void oledLog(const char* fmt, ...);         // text over everything for ~2 s
void oledFatal(const char* fmt, ...);       // stays up permanently
float oledFps();
