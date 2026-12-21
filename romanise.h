#pragma once

#include <stdint.h>
#include <stddef.h>

// Turns UTF-8 text into plain ASCII that Adafruit_GFX's built-in 5x7 font can draw.
//
//   Devanagari  -> Hinglish ("आप कैसे हैं" -> "aap kaise hain"), RIO's original table
//   Arabic      -> Arabizi-style letters, no short vowels ("مرحبا" -> "mr7ba"):
//                  ع=3  ح=7  خ=kh  غ=gh  ش=sh  ث=th  ذ=dh
//   XML entities (&quot; &amp; ...) are unescaped
//   Anything else outside ASCII collapses to a single space.
//
// A single LEADING space is kept on purpose: transcripts arrive as fragments
// (" tarah", " ki") and eating that space would fuse words together.
//
// Returns the output length. `out` is always NUL-terminated (cap >= 1).
uint16_t romaniseText(const char* in, char* out, uint16_t cap);

// Remove leading and trailing spaces in place (for standalone strings, e.g. a song title).
void romaniseTrim(char* s);
