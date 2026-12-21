#include "romanise.h"

#include <string.h>

// Devanagari part is RIO's original table and state machine (oled_display.cpp),
// moved here unchanged so it can be shared by any display. Arabic is new.

enum DevClass : uint8_t {
    DV_SKIP = 0,   // accent and stress marks with nothing to say in Latin
    DV_CONS,       // consonant: carries an implicit 'a' unless a matra or virama follows
    DV_VOWEL,      // independent vowel
    DV_MATRA,      // dependent vowel sign: replaces the implicit 'a'
    DV_SIGN,       // anusvara / visarga / candrabindu: lands after the implicit 'a'
    DV_VIRAMA,     // halant: cancels the implicit 'a', which is what builds conjuncts
    DV_NUKTA,      // respells the consonant just emitted
    DV_PLAIN,      // digits and danda: pass straight through
};

struct DevGlyph { char s[4]; uint8_t cls; };

static const DevGlyph kDeva[128] = {
    /* 0900 */ { "n",   DV_SIGN  }, { "n",   DV_SIGN  }, { "n",   DV_SIGN  }, { "h",  DV_SIGN  },
    /* 0904 */ { "a",   DV_VOWEL }, { "a",   DV_VOWEL }, { "aa",  DV_VOWEL }, { "i",  DV_VOWEL },
    /* 0908 */ { "ee",  DV_VOWEL }, { "u",   DV_VOWEL }, { "oo",  DV_VOWEL }, { "ri", DV_VOWEL },
    /* 090C */ { "li",  DV_VOWEL }, { "e",   DV_VOWEL }, { "e",   DV_VOWEL }, { "e",  DV_VOWEL },
    /* 0910 */ { "ai",  DV_VOWEL }, { "o",   DV_VOWEL }, { "o",   DV_VOWEL }, { "o",  DV_VOWEL },
    /* 0914 */ { "au",  DV_VOWEL }, { "k",   DV_CONS  }, { "kh",  DV_CONS  }, { "g",  DV_CONS  },
    /* 0918 */ { "gh",  DV_CONS  }, { "ng",  DV_CONS  }, { "ch",  DV_CONS  }, { "chh", DV_CONS },
    /* 091C */ { "j",   DV_CONS  }, { "jh",  DV_CONS  }, { "ny",  DV_CONS  }, { "t",  DV_CONS  },
    /* 0920 */ { "th",  DV_CONS  }, { "d",   DV_CONS  }, { "dh",  DV_CONS  }, { "n",  DV_CONS  },
    /* 0924 */ { "t",   DV_CONS  }, { "th",  DV_CONS  }, { "d",   DV_CONS  }, { "dh", DV_CONS  },
    /* 0928 */ { "n",   DV_CONS  }, { "n",   DV_CONS  }, { "p",   DV_CONS  }, { "ph", DV_CONS  },
    /* 092C */ { "b",   DV_CONS  }, { "bh",  DV_CONS  }, { "m",   DV_CONS  }, { "y",  DV_CONS  },
    /* 0930 */ { "r",   DV_CONS  }, { "r",   DV_CONS  }, { "l",   DV_CONS  }, { "l",  DV_CONS  },
    /* 0934 */ { "l",   DV_CONS  }, { "v",   DV_CONS  }, { "sh",  DV_CONS  }, { "sh", DV_CONS  },
    /* 0938 */ { "s",   DV_CONS  }, { "h",   DV_CONS  }, { "e",   DV_MATRA }, { "o",  DV_MATRA },
    /* 093C */ { "",    DV_NUKTA }, { "",    DV_SKIP  }, { "aa",  DV_MATRA }, { "i",  DV_MATRA },
    /* 0940 */ { "ee",  DV_MATRA }, { "u",   DV_MATRA }, { "oo",  DV_MATRA }, { "ri", DV_MATRA },
    /* 0944 */ { "ri",  DV_MATRA }, { "e",   DV_MATRA }, { "e",   DV_MATRA }, { "e",  DV_MATRA },
    /* 0948 */ { "ai",  DV_MATRA }, { "o",   DV_MATRA }, { "o",   DV_MATRA }, { "o",  DV_MATRA },
    /* 094C */ { "au",  DV_MATRA }, { "",    DV_VIRAMA}, { "e",   DV_MATRA }, { "aw", DV_MATRA },
    /* 0950 */ { "om",  DV_VOWEL }, { "",    DV_SKIP  }, { "",    DV_SKIP  }, { "",   DV_SKIP  },
    /* 0954 */ { "",    DV_SKIP  }, { "e",   DV_MATRA }, { "u",   DV_MATRA }, { "oo", DV_MATRA },
    /* 0958 */ { "q",   DV_CONS  }, { "kh",  DV_CONS  }, { "g",   DV_CONS  }, { "z",  DV_CONS  },
    /* 095C */ { "r",   DV_CONS  }, { "rh",  DV_CONS  }, { "f",   DV_CONS  }, { "y",  DV_CONS  },
    /* 0960 */ { "ri",  DV_VOWEL }, { "li",  DV_VOWEL }, { "li",  DV_MATRA }, { "li", DV_MATRA },
    /* 0964 */ { ".",   DV_PLAIN }, { ".",   DV_PLAIN }, { "0",   DV_PLAIN }, { "1",  DV_PLAIN },
    /* 0968 */ { "2",   DV_PLAIN }, { "3",   DV_PLAIN }, { "4",   DV_PLAIN }, { "5",  DV_PLAIN },
    /* 096C */ { "6",   DV_PLAIN }, { "7",   DV_PLAIN }, { "8",   DV_PLAIN }, { "9",  DV_PLAIN },
    /* 0970 */ { ".",   DV_PLAIN }, { ".",   DV_PLAIN }, { "a",   DV_VOWEL }, { "o",  DV_VOWEL },
    /* 0974 */ { "o",   DV_VOWEL }, { "aw",  DV_VOWEL }, { "u",   DV_VOWEL }, { "oo", DV_VOWEL },
    /* 0978 */ { "d",   DV_CONS  }, { "zh",  DV_CONS  }, { "y",   DV_CONS  }, { "g",  DV_CONS  },
    /* 097C */ { "j",   DV_CONS  }, { "",    DV_SKIP  }, { "d",   DV_CONS  }, { "b",  DV_CONS  },
};
static_assert(sizeof(kDeva) / sizeof(kDeva[0]) == 128,
              "kDeva is indexed by cp - 0x0900 and must cover U+0900..U+097F exactly");

// Arabic letters U+0621..U+064A, arabizi-style (3 = ain, 7 = ha).
// Short vowels are not written in Arabic text, so none are invented here.
static const char* const kArab[0x64A - 0x621 + 1] = {
    /* 0621 */ "'",  "aa", "a",  "w",  "a",  "'",  "a",  "b",
    /* 0629 */ "a",  "t",  "th", "j",  "7",  "kh", "d",  "dh",
    /* 0631 */ "r",  "z",  "s",  "sh", "s",  "d",  "t",  "z",
    /* 0639 */ "3",  "gh", "",   "",   "",   "",   "",   "",
    /* 0641 */ "f",  "q",  "k",  "l",  "m",  "n",  "h",  "w",
    /* 0649 */ "a",  "y",
};
static_assert(sizeof(kArab) / sizeof(kArab[0]) == 42, "kArab covers U+0621..U+064A");

static const char* nuktaForm(uint32_t cons) {
    switch (cons) {
        case 0x0915: return "q";
        case 0x0916: return "kh";
        case 0x0917: return "g";
        case 0x091C: return "z";
        case 0x0921: return "r";
        case 0x0922: return "rh";
        case 0x092B: return "f";
        case 0x092F: return "y";
        default:     return nullptr;
    }
}

/** Decode one UTF-8 code point and step past it. Malformed input yields the
    lead byte (turned into a space by the caller); the pointer always advances. */
static const char* utf8Next(const char* p, uint32_t* cp) {
    const unsigned char b0 = (unsigned char)p[0];

    uint8_t  extra;
    uint32_t v;
    if (b0 < 0x80) {
        *cp = b0;
        return p + 1;
    } else if ((b0 & 0xE0) == 0xC0) {
        extra = 1; v = b0 & 0x1Fu;
    } else if ((b0 & 0xF0) == 0xE0) {
        extra = 2; v = b0 & 0x0Fu;
    } else if ((b0 & 0xF8) == 0xF0) {
        extra = 3; v = b0 & 0x07u;
    } else {
        *cp = b0;
        return p + 1;
    }

    for (uint8_t i = 1; i <= extra; i++) {
        const unsigned char b = (unsigned char)p[i];
        if ((b & 0xC0) != 0x80) {
            *cp = b0;
            return p + i;
        }
        v = (v << 6) | (b & 0x3Fu);
    }
    *cp = v;
    return p + extra + 1;
}

static void appendStr(char* out, uint16_t cap, uint16_t* n, const char* s) {
    while (*s != '\0' && *n + 1 < cap) {
        out[(*n)++] = *s++;
    }
}

/** Arabic-script code point -> ASCII, or nullptr if it is not Arabic-script. */
static const char* arabicGlyph(uint32_t cp) {
    if (cp >= 0x0621 && cp <= 0x064A) return kArab[cp - 0x0621];
    if (cp >= 0x064B && cp <= 0x065F) return "";     // harakat / tashkeel: skip
    if (cp >= 0x0660 && cp <= 0x0669) {              // Arabic-Indic digits
        static const char* const d[10] = {"0","1","2","3","4","5","6","7","8","9"};
        return d[cp - 0x0660];
    }
    if (cp >= 0x06F0 && cp <= 0x06F9) {              // Persian digits
        static const char* const d[10] = {"0","1","2","3","4","5","6","7","8","9"};
        return d[cp - 0x06F0];
    }
    switch (cp) {
        case 0x0640: return "";                      // tatweel
        case 0x060C: return ",";
        case 0x061B: return ";";
        case 0x061F: return "?";
        case 0x066A: return "%";
        case 0x067E: return "p";                     // pe
        case 0x0686: return "ch";
        case 0x0698: return "zh";
        case 0x06AF: return "g";
        case 0x06A9: return "k";
        case 0x06CC: return "y";
        case 0x0671: return "a";                     // alef wasla
        default:     return nullptr;
    }
}

uint16_t romaniseText(const char* in, char* out, uint16_t cap) {
    if (out == nullptr || cap == 0) {
        return 0;
    }
    if (in == nullptr) {
        out[0] = '\0';
        return 0;
    }

    uint16_t n        = 0;
    bool     pendingA = false;
    uint16_t consAt   = 0;
    uint32_t consCp   = 0;

    while (*in != '\0' && n + 1 < cap) {
        if (*in == '&') {
            struct { const char* ent; char ch; } kEnt[] = {
                { "&quot;", '"' }, { "&apos;", '\'' }, { "&amp;",  '&' },
                { "&lt;",   '<' }, { "&gt;",   '>' }, { "&#39;",  '\'' },
            };
            bool matched = false;
            for (const auto& e : kEnt) {
                const size_t l = strlen(e.ent);
                if (strncmp(in, e.ent, l) == 0) {
                    pendingA = false;
                    consCp   = 0;
                    out[n++] = e.ch;
                    in      += l;
                    matched  = true;
                    break;
                }
            }
            if (matched) {
                continue;
            }
        }

        uint32_t cp = 0;
        in = utf8Next(in, &cp);

        if (cp >= 0x0900 && cp <= 0x097F) {
            const DevGlyph& g = kDeva[cp - 0x0900];
            switch (g.cls) {
                case DV_CONS:
                    if (pendingA) {
                        appendStr(out, cap, &n, "a");
                    }
                    consAt   = n;
                    consCp   = cp;
                    appendStr(out, cap, &n, g.s);
                    pendingA = true;
                    break;

                case DV_NUKTA: {
                    const char* alt = nuktaForm(consCp);
                    if (alt != nullptr) {
                        n = consAt;
                        appendStr(out, cap, &n, alt);
                    }
                    break;
                }

                case DV_VIRAMA:
                    pendingA = false;
                    break;

                case DV_MATRA:
                    pendingA = false;
                    appendStr(out, cap, &n, g.s);
                    consCp   = 0;
                    break;

                case DV_VOWEL:
                case DV_SIGN:
                    if (pendingA) {
                        appendStr(out, cap, &n, "a");
                        pendingA = false;
                    }
                    appendStr(out, cap, &n, g.s);
                    consCp = 0;
                    break;

                case DV_PLAIN:
                    pendingA = false;
                    consCp   = 0;
                    appendStr(out, cap, &n, g.s);
                    break;

                default:                         // DV_SKIP
                    break;
            }
            continue;
        }

        if (cp == 0x200C || cp == 0x200D || cp == 0x200E || cp == 0x200F) {
            continue;                  // joiners and direction marks draw nothing
        }

        if (cp >= 0x0600 && cp <= 0x06FF) {
            const char* a = arabicGlyph(cp);
            if (a != nullptr) {
                pendingA = false;
                consCp   = 0;
                appendStr(out, cap, &n, a);
                continue;
            }
        }

        char c;
        if (cp >= 32 && cp < 127) {
            c = (char)cp;
        } else if (cp == '\n' || cp == '\t' || cp >= 0x80) {
            c = ' ';                   // control, or a script this cannot romanise
        } else {
            continue;
        }

        pendingA = false;
        consCp   = 0;

        // Collapse runs of whitespace. A single LEADING space survives on purpose.
        if (c == ' ' && n > 0 && out[n - 1] == ' ') {
            continue;
        }
        out[n++] = c;
    }

    out[n] = '\0';
    return n;
}

void romaniseTrim(char* s) {
    if (s == nullptr) {
        return;
    }
    char* first = s;
    while (*first == ' ') {
        first++;
    }
    if (first != s) {
        memmove(s, first, strlen(first) + 1);
    }
    for (size_t l = strlen(s); l > 0 && s[l - 1] == ' '; l--) {
        s[l - 1] = '\0';
    }
}
