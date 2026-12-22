#include "tft_display.h"
#include "romanise.h"
#include "config.h"

#include <Arduino.h>
#include <SPI.h>
#include <Adafruit_GFX.h>
#include <math.h>
#include <stdarg.h>
#include <string.h>
#include <esp_random.h>
#include <esp_heap_caps.h>
#include <driver/gpio.h>
#include <esp_rom_sys.h>

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

// =============================================================================
// Bunduq ST7789 face. Self-contained: own minimal ST7789 driver (so SPI mode 0,
// BGR and "no inversion" are exactly the settings that were proven on this
// panel), a 153 KB PSRAM framebuffer drawn with Adafruit_GFX primitives, and
// dirty-rectangle pushes so only the part of the screen that changed goes over SPI.
//
// Wiring/settings (from bunduq_config.h): MOSI=12 SCLK=48 DC=47 RST=3 BL=39,
// CS tied to GND, 320x240 landscape (MADCTL 0x28 = MV + BGR).
//
// Stability settings ported from the working Xiaozhi-Gemini build
// (gemini_app.cc / gemini_config.h):
//   * hardware reset of the panel (RST low 50 ms, high 150 ms, busy-wait) as
//     early as user code can run, BEFORE the panel is initialised, and never
//     again after that (a later reset would wipe the init)
//   * backlight 65 %
//   * SPI at 12 MHz: with CS tied to GND a single missed or extra clock edge
//     during a Wi-Fi burst shifts the byte framing and the panel is never
//     re-synchronised, so the bus runs well below the panel's limit for margin
//   * a tiny non-destructive register refresh (SLPOUT, INVOFF, MADCTL, DISPON;
//     NO hardware reset) on wake from SLEEP and every REG_REFRESH_MS while the
//     eyes are showing, so a corrupted panel register heals by itself
// =============================================================================

static const int SW = BUNDUQ_TFT_W;
static const int SH = BUNDUQ_TFT_H;

// Fixed here (they do not follow bunduq_config.h)
static const uint32_t kSpiHz        = 20000000;   // 20 MHz
static const uint8_t  kBacklightPct = 65;         // GEMINI_BACKLIGHT_PERCENT

// ---- colours: RGB565, byte-swapped so the framebuffer can be sent as-is --------
static inline uint16_t C(uint8_t r, uint8_t g, uint8_t b) {
    const uint16_t c = (uint16_t)(((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3));
    return (uint16_t)((c >> 8) | (c << 8));
}
#define COL_BLACK  ((uint16_t)0)
#define EYE_RGB    BUNDUQ_EYE_COLOR_RGB            // 0x3DB8FF sky blue

// ---- layout / timing ------------------------------------------------------------
#define EYE_W        84
#define EYE_H        104
#define EYE_GAP      52
#define EYE_R        30
#define STRIPS       10                 // vertical slices that make the slantable upper lid

#define FRAME_MS          33            // up to ~30 fps
#define FRAME_PLAYING_MS  50            // up to ~20 fps while audio plays
#define T_EMOTION         5000          // face hold; extended while speaking
#define SPLASH_MS         1600
#define LOG_MS            2000
#define STICKY            UINT32_MAX
#define T_TOOL            1400
#define SUB_HOLD_MS       4500
#define POMO_DONE_HOLD_MS 30000
#define REG_REFRESH_MS    3000          // panel register self-heal period

#define LOG_LINES    8
#define LOG_COLS     25
#define SUB_COLS     25                 // text size 2 = 12 px/char -> 300 px
#define SUB_BUF      192
#define STATUS_COLS  26                 // text size 2 = 12 px/char -> 312 px
#define MUS_TITLE_MAX 64
#define MUS_SCROLL_MS 40                // ms per pixel of marquee travel
#define MUS_GAP       60
#define MUS_X         48                // title starts right of the equalizer
#define STRIP_Y       212

#define POMO_LABEL_MAX 24

// =============================================================================
// ST7789 low level
// =============================================================================
static SPIClass     sSpi(HSPI);
static SPISettings  sSpiSet(kSpiHz, MSBFIRST, SPI_MODE0);   // mode 0 @ 12 MHz
static bool         sResetDone = false;
static bool         sBlReady   = false;
static bool         sCtorReset = false;   // panel already reset by the early constructor

static inline void dcCmd()  { digitalWrite(BUNDUQ_TFT_DC, LOW);  }
static inline void dcData() { digitalWrite(BUNDUQ_TFT_DC, HIGH); }

// These assume an open SPI transaction.
static void tftCmd(uint8_t c)  { dcCmd();  sSpi.write(c); }
static void tftData(uint8_t d) { dcData(); sSpi.write(d); }

static void tftWindow(int x0, int y0, int x1, int y1) {
    tftCmd(0x2A);                                   // CASET
    tftData(x0 >> 8); tftData(x0 & 0xFF); tftData(x1 >> 8); tftData(x1 & 0xFF);
    tftCmd(0x2B);                                   // RASET
    tftData(y0 >> 8); tftData(y0 & 0xFF); tftData(y1 >> 8); tftData(y1 & 0xFF);
    tftCmd(0x2C);                                   // RAMWR
    dcData();
}

// Hardware-reset the ST7789 (port of PulseLcdReset() from gemini_app.cc).
// CS is tied to GND on this TFT, so only the RST pin can bring the panel back to
// a known state. Busy-wait delays (esp_rom_delay_us) so it also works before the
// FreeRTOS scheduler is running.
static void lcdHardReset() {
    const gpio_num_t rst = (gpio_num_t)BUNDUQ_TFT_RST;   // GPIO 3
    gpio_reset_pin(rst);                  // take the pad back as a plain GPIO
    gpio_set_direction(rst, GPIO_MODE_OUTPUT);
    gpio_set_level(rst, 0);
    esp_rom_delay_us(50 * 1000);          // RST low 50 ms
    gpio_set_level(rst, 1);
    esp_rom_delay_us(150 * 1000);         // RST high 150 ms: panel finishes its internal reset
}

// Hardware-reset the panel as early as user code can run: before app_main and
// before any Arduino object exists (constructor priority 101, same as the
// working build). It must not run later than panel init: once the panel has been
// initialised, a reset would wipe orientation, colour order and display-on.
__attribute__((constructor(101))) static void tftCtorReset() {
    lcdHardReset();
    sCtorReset = true;
}

void tftEarlyReset() {
    if (sResetDone) {
        return;
    }
    sResetDone = true;

    // Backlight stays OFF until the first black frame is on the panel, so the
    // power-up garbage is never visible.
    pinMode(BUNDUQ_TFT_BL, OUTPUT);
    digitalWrite(BUNDUQ_TFT_BL, LOW);

    pinMode(BUNDUQ_TFT_DC, OUTPUT);
    digitalWrite(BUNDUQ_TFT_DC, HIGH);

    if (!sCtorReset) {
        lcdHardReset();                    // constructor did not run: pulse now (still before panel init)
    }
    pinMode(BUNDUQ_TFT_RST, OUTPUT);
    digitalWrite(BUNDUQ_TFT_RST, HIGH);
}

void tftSetBacklight(uint8_t percent) {
    if (!sBlReady) {
        return;
    }
    if (percent > 100) {
        percent = 100;
    }
    ledcWrite(BUNDUQ_TFT_BL, (uint32_t)percent * 255 / 100);
}

// =============================================================================
// Framebuffer with dirty-rectangle tracking
//
// `dirty` = everything touched this frame (what gets pushed over SPI).
// `ink`   = what the frame drew, excluding the erase of the previous frame; it
//           becomes the next frame's erase region, so the pushed area shrinks
//           again after a big overlay instead of ratcheting up.
// =============================================================================
struct Rect {
    int x0 = 100000, y0 = 100000, x1 = -1, y1 = -1;
    bool empty() const { return x1 < x0 || y1 < y0; }
    void add(int ax0, int ay0, int ax1, int ay1) {
        if (ax0 < x0) x0 = ax0;
        if (ay0 < y0) y0 = ay0;
        if (ax1 > x1) x1 = ax1;
        if (ay1 > y1) y1 = ay1;
    }
};

class Fb : public Adafruit_GFX {
public:
    Fb() : Adafruit_GFX(BUNDUQ_TFT_W, BUNDUQ_TFT_H) {}

    uint16_t* buf      = nullptr;
    Rect      dirty;
    Rect      ink;
    bool      clearing = false;

    void resetTracking() { dirty = Rect(); ink = Rect(); }

    inline void mark(int x0, int y0, int x1, int y1) {
        dirty.add(x0, y0, x1, y1);
        if (!clearing) {
            ink.add(x0, y0, x1, y1);
        }
    }

    void drawPixel(int16_t x, int16_t y, uint16_t c) override {
        if (buf == nullptr || x < 0 || y < 0 || x >= SW || y >= SH) {
            return;
        }
        buf[y * SW + x] = c;
        mark(x, y, x, y);
    }

    void fillRect(int16_t x, int16_t y, int16_t w, int16_t h, uint16_t c) override {
        if (buf == nullptr || w <= 0 || h <= 0) {
            return;
        }
        int x0 = x < 0 ? 0 : x;
        int y0 = y < 0 ? 0 : y;
        int x1 = x + w > SW ? SW : x + w;
        int y1 = y + h > SH ? SH : y + h;
        if (x0 >= x1 || y0 >= y1) {
            return;
        }
        for (int yy = y0; yy < y1; yy++) {
            uint16_t* row = buf + yy * SW;
            for (int xx = x0; xx < x1; xx++) {
                row[xx] = c;
            }
        }
        mark(x0, y0, x1 - 1, y1 - 1);
    }

    void drawFastHLine(int16_t x, int16_t y, int16_t w, uint16_t c) override { fillRect(x, y, w, 1, c); }
    void drawFastVLine(int16_t x, int16_t y, int16_t h, uint16_t c) override { fillRect(x, y, 1, h, c); }
    void fillScreen(uint16_t c) override { fillRect(0, 0, SW, SH, c); }
};

static Fb fb;

/** Send the rectangle [x0..x1] x [y0..y1] of the framebuffer to the panel. */
static void pushRect(const Rect& r) {
    int x0 = r.x0 < 0 ? 0 : r.x0;
    int y0 = r.y0 < 0 ? 0 : r.y0;
    int x1 = r.x1 >= SW ? SW - 1 : r.x1;
    int y1 = r.y1 >= SH ? SH - 1 : r.y1;
    if (x0 > x1 || y0 > y1) {
        return;
    }
    const uint32_t rowBytes = (uint32_t)(x1 - x0 + 1) * 2;

    sSpi.beginTransaction(sSpiSet);
    tftWindow(x0, y0, x1, y1);
    for (int y = y0; y <= y1; y++) {
        sSpi.writeBytes((const uint8_t*)(fb.buf + y * SW + x0), rowBytes);
    }
    sSpi.endTransaction();
}

static bool panelInit() {
    sSpi.begin(BUNDUQ_TFT_SCLK, -1, BUNDUQ_TFT_MOSI, -1);   // CS tied to GND: no SS pin

    sSpi.beginTransaction(sSpiSet);
    tftCmd(0x01); sSpi.endTransaction(); delay(150);        // SWRESET
    sSpi.beginTransaction(sSpiSet);
    tftCmd(0x11); sSpi.endTransaction(); delay(120);        // SLPOUT
    sSpi.beginTransaction(sSpiSet);
    tftCmd(0x3A); tftData(0x55);                            // COLMOD: 16 bit / pixel
    tftCmd(0x36); tftData(0x28);                            // MADCTL: MV (landscape) + BGR
    tftCmd(0x20);                                           // INVOFF (no colour inversion)
    tftCmd(0x13);                                           // NORON
    sSpi.endTransaction();
    delay(10);

    // Black out the whole RAM before the display is switched on.
    memset(fb.buf, 0, (size_t)SW * SH * 2);
    Rect all;
    all.add(0, 0, SW - 1, SH - 1);
    pushRect(all);

    sSpi.beginTransaction(sSpiSet);
    tftCmd(0x29);                                           // DISPON
    sSpi.endTransaction();
    delay(20);
    return true;
}

// Non-destructive register refresh. NO hardware reset, NO SWRESET, NO RAM or
// framebuffer change: it only re-states the four settings the panel must hold,
// so a register that got corrupted by a bus glitch is restored in place.
// Only called from tftTask between frames, i.e. when the SPI bus is idle (the
// render task is the only SPI user once oledBegin() has returned).
static void tftRefreshRegs() {
    sSpi.beginTransaction(sSpiSet);
    tftCmd(0x11);                                           // SLPOUT (ignored if already awake)
    sSpi.endTransaction();
    vTaskDelay(pdMS_TO_TICKS(6));                           // panel wants >= 5 ms after SLPOUT

    sSpi.beginTransaction(sSpiSet);
    tftCmd(0x20);                                           // INVOFF
    tftCmd(0x36); tftData(0x28);                            // MADCTL: MV + BGR
    tftCmd(0x29);                                           // DISPON
    sSpi.endTransaction();
}

// =============================================================================
// Shared state (same pattern as RIO: mutators stamp it under a short mutex, the
// render task copies it and draws from the copy with the lock released)
// =============================================================================
struct State {
    OledEyeMode mode;
    OledEyeTool tool;
    uint32_t    toolStart;
    bool        toolArmed;

    uint8_t     emotion;                       // Emo value from set_emotion
    uint32_t    emotionUntil;                  // 0 = none

    uint32_t    textUntil;
    char        lines[LOG_LINES][LOG_COLS + 1];

    char        sub[SUB_BUF];
    uint16_t    subLen;
    uint32_t    subUntil;
    bool        subFromRio;

    char        status[STATUS_COLS + 1];     // progress caption ("Connecting WiFi...")
    uint32_t    statusUntil;

    bool        musicOn;
    char        musicTitle[MUS_TITLE_MAX];

    bool        netUp;

    bool        pomoOn;
    uint32_t    pomoStart;
    uint32_t    pomoDurMs;
    char        pomoLabel[POMO_LABEL_MAX];
    bool        pomoDone;
    uint32_t    pomoDoneAt;
};

static State             sState;
static SemaphoreHandle_t sLock  = nullptr;
static volatile bool     sReady = false;
static uint32_t          sBootAt = 0;
static volatile bool     sFinishedLatch = false;

static volatile uint8_t  sLvlRaw = 0;
static volatile uint32_t sLvlAt  = 0;

static float    sFps        = 0.0f;
static uint32_t sFrameCount = 0;
static uint32_t sFpsStamp   = 0;

// =============================================================================
// Eye pose (ported from the working LVGL build, same numbers and colours)
// =============================================================================
struct Pose {
    float w = 0, h = 0, dx = 0, dy = 0;
    float lto = 0, lti = 0;       // upper lid cover at outer / inner side (fraction of eye height)
    float lb = 0;                 // lower lid cover (fraction of eye height)
    float scr = 1;                // right-eye scale
    float r = 0, g = 0, b = 0;
    bool  heart = false;          // "love": heart-shaped eyes
    float arch = 0;               // "happy": domed top, deeply arched lower lid
    float tilt = 0;               // "curious": vertical offset between the eyes (px)
};

enum Emo { EMO_NONE = 0, EMO_HAPPY, EMO_SURPRISED, EMO_SAD, EMO_ANGRY, EMO_LOVE,
           EMO_SLEEPY, EMO_CURIOUS };

static float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }
static void  setRgb(Pose& p, int r, int g, int b) { p.r = (float)r; p.g = (float)g; p.b = (float)b; }

static Pose targetPose(OledEyeMode mode, bool radio, Emo emo, float lvl, float t, float gdx, float gdy) {
    Pose p;
    p.w = EYE_W;
    p.h = EYE_H;
    setRgb(p, (EYE_RGB >> 16) & 0xFF, (EYE_RGB >> 8) & 0xFF, EYE_RGB & 0xFF);

    if (mode == OLED_MODE_LISTENING) {
        p.w *= 1.10f;
        p.h *= 1.22f;
        p.dy = -5.0f;
        p.dx = 2.0f * sinf(t * 1.7f);
        setRgb(p, 105, 205, 255);                  // lighter sky blue = attentive
        return p;
    }
    if (mode == OLED_MODE_PROCESSING) {
        p.w *= 0.95f;
        p.h *= 0.72f;
        p.dx = 12.0f * sinf(t * 1.1f) - 6.0f;
        p.dy = -14.0f;
        return p;
    }
    if (mode == OLED_MODE_ERROR) {
        p.lto = 0.42f;
        p.lti = 0.06f;
        p.dy = 8.0f;
        p.h *= 0.9f;
        setRgb(p, 255, 70, 70);
        return p;
    }
    if (mode == OLED_MODE_SLEEP) {
        p.lto = 0.5f;
        p.lti = 0.5f;
        p.dy = 8.0f;
        p.h *= 0.9f;
        setRgb(p, 45, 125, 195);
        return p;
    }

    if (mode == OLED_MODE_SPEAKING) {
        p.h *= 0.94f;
        p.lb = 0.18f + 0.30f * lvl;                // lower lid pulses with the voice
        p.dy = -lvl * 9.0f;                        // and the whole face bounces
    } else if (radio) {
        p.h *= 0.60f;
        p.lb = 0.45f + 0.10f * lvl;
        p.dx = 14.0f * sinf(t * 1.3f);             // sways with the music
        p.dy = 3.0f * sinf(t * 2.6f) - lvl * 6.0f;
    } else {                                       // idle
        p.dx = gdx;
        p.dy = gdy;
    }

    if (emo == EMO_HAPPY) {
        p.lb   = 0.56f;                            // smiling crescents
        p.arch = 1.0f;
        p.w   *= 1.08f;
        setRgb(p, 90, 215, 255);                   // brighter, sunnier
    } else if (emo == EMO_SURPRISED) {
        p.w *= 1.16f;
        p.h *= 1.40f;                              // tall and wide open
        p.lb = 0.0f;
        setRgb(p, 175, 228, 255);                  // almost white-blue
    } else if (emo == EMO_SAD) {
        p.lto = 0.40f;                             // outer corners droop
        p.lti = 0.02f;
        p.lb  = 0.0f;
        p.h  *= 0.86f;
        p.dy += 10.0f;
        setRgb(p, 55, 140, 215);
    } else if (emo == EMO_ANGRY) {
        p.lto = 0.0f;
        p.lti = 0.48f;                             // inner corners pressed down
        if (p.lb < 0.12f) p.lb = 0.12f;
        p.h  *= 0.88f;
        setRgb(p, 40, 160, 255);
    } else if (emo == EMO_LOVE) {
        p.heart = true;
        p.w  *= 1.12f;
        p.lb  = 0.0f;
        setRgb(p, 120, 208, 255);
    } else if (emo == EMO_SLEEPY) {
        p.lto = 0.52f;                             // heavy, level lids
        p.lti = 0.46f;
        p.h  *= 0.90f;
        p.dy += 7.0f;
        setRgb(p, 55, 135, 205);
    } else if (emo == EMO_CURIOUS) {
        p.w   *= 1.10f;
        p.h   *= 1.18f;
        p.scr  = 0.62f;                            // right eye clearly smaller
        p.tilt = 12.0f;                            // left eye up, right eye down
        p.lb   = 0.0f;
        p.dx -= 10.0f;
        p.dy -= 6.0f;
        setRgb(p, 105, 205, 255);
    }
    return p;
}

static void easePose(Pose& c, const Pose& t, float k) {
    c.w += (t.w - c.w) * k;     c.h += (t.h - c.h) * k;
    c.dx += (t.dx - c.dx) * k;  c.dy += (t.dy - c.dy) * k;
    c.lto += (t.lto - c.lto) * k;  c.lti += (t.lti - c.lti) * k;
    c.lb += (t.lb - c.lb) * k;  c.scr += (t.scr - c.scr) * k;
    c.r += (t.r - c.r) * k;  c.g += (t.g - c.g) * k;  c.b += (t.b - c.b) * k;
    c.heart = t.heart;
    c.arch += (t.arch - c.arch) * k;
    c.tilt += (t.tilt - c.tilt) * k;
}

// =============================================================================
// Drawing helpers
// =============================================================================
static void drawText(int x, int y, uint8_t size, uint16_t color, const char* s) {
    fb.setTextWrap(false);
    fb.setTextSize(size);
    fb.setTextColor(color);
    fb.setCursor(x, y);
    fb.print(s);
}

static void drawTextCentered(int y, uint8_t size, uint16_t color, const char* s) {
    const int w = (int)strlen(s) * 6 * size;
    drawText((SW - w) / 2, y, size, color, s);
}

/** Eyes. `ls` scales everything (compact pose), `ly` shifts it up. */
static void drawEyes(const Pose& P, float bs, float ls, float ly, bool dots, float t) {
    const uint16_t col = C((uint8_t)clampf(P.r, 0, 255), (uint8_t)clampf(P.g, 0, 255), (uint8_t)clampf(P.b, 0, 255));
    float cyLast = 0, hLast = 0;

    for (int i = 0; i < 2; i++) {
        const float sc = (i == 1) ? P.scr : 1.0f;
        const float w  = P.w * sc * ls;
        float h        = P.h * sc * bs * ls;
        if (h < 3.0f) h = 3.0f;
        const float half = (EYE_W + EYE_GAP) * 0.5f * ls;
        const float cx   = SW * 0.5f + (i == 0 ? -half : half) + P.dx * ls;
        const float cy   = SH * 0.5f + ly + (P.dy + (i == 0 ? -P.tilt : P.tilt)) * ls;
        cyLast = cy;
        hLast  = h;

        const int iw = (int)lroundf(w), ih = (int)lroundf(h);
        const int x  = (int)lroundf(cx - w * 0.5f), y = (int)lroundf(cy - h * 0.5f);
        if (P.heart) {
            const float hr   = fminf(w * 0.27f, h * 0.27f);
            const float topY = cy - h * 0.14f;
            fb.fillCircle((int)lroundf(cx - hr * 0.88f), (int)lroundf(topY), (int)lroundf(hr), col);
            fb.fillCircle((int)lroundf(cx + hr * 0.88f), (int)lroundf(topY), (int)lroundf(hr), col);
            const int sideY = (int)lroundf(topY + hr * 0.48f);
            fb.fillTriangle((int)lroundf(cx - hr * 1.76f), sideY,
                            (int)lroundf(cx + hr * 1.76f), sideY,
                            (int)lroundf(cx), (int)lroundf(cy + h * 0.40f), col);
            fb.fillRect((int)lroundf(cx - hr * 0.88f), (int)lroundf(topY),
                        (int)lroundf(hr * 1.76f), sideY - (int)lroundf(topY) + 1, col);
            continue;
        }
        int rad = (int)lroundf(EYE_R * ls + P.arch * (w * 0.5f - EYE_R * ls));
        if (rad > iw / 2) rad = iw / 2;
        if (rad > ih / 2) rad = ih / 2;

        fb.fillRoundRect(x, y, iw, ih, rad, col);

        // lower lid: a big black circle whose top edge arches up into the eye,
        // drawn column by column so it never leaves the eye's own width
        const int lbPx = (int)lroundf(P.lb * (float)ih);
        if (lbPx >= 1) {
            const float R  = w * (0.75f - 0.19f * P.arch);    // smaller circle = rounder arch
            const float ccy = (float)(y + ih - lbPx) + R;     // circle centre y
            for (int xx = x; xx < x + iw; xx++) {
                const float dxp = (float)xx + 0.5f - cx;
                const float d2  = R * R - dxp * dxp;
                if (d2 <= 0) continue;
                int top = (int)lroundf(ccy - sqrtf(d2));
                if (top < y) top = y;
                if (top < y + ih) fb.drawFastVLine(xx, top, y + ih - top, COL_BLACK);
            }
        }

        // upper lid: stepped black slices, outer side = left for the left eye
        for (int k = 0; k < STRIPS; k++) {
            const float f  = ((float)k + 0.5f) / (float)STRIPS;
            const float tt = (i == 0) ? f : 1.0f - f;          // 0 = outer, 1 = inner
            const float lt = P.lto + (P.lti - P.lto) * tt;
            const int hpx  = (int)lroundf(lt * (float)ih);
            if (hpx >= 1) {
                const int sx  = x + k * iw / STRIPS;
                const int sx2 = x + (k + 1) * iw / STRIPS;
                fb.fillRect(sx, y - 2, (sx2 - sx) > 1 ? (sx2 - sx) : 1, hpx + 2, COL_BLACK);
            }
        }
    }

    if (dots) {                                                 // thinking "..."
        const float baseY = cyLast + hLast * 0.5f + 30.0f * ls;
        for (int i = 0; i < 3; i++) {
            const float pulse = fmaxf(0.0f, sinf(t * 5.0f - (float)i * 1.1f));
            const int dd = (int)lroundf((5.0f + 7.0f * pulse) * ls);
            const int cx = (int)lroundf(SW * 0.5f + (float)(i - 1) * 26.0f * ls);
            fb.fillCircle(cx, (int)lroundf(baseY), dd / 2 + 1, col);
        }
    }
}

/** Greedy word wrap into at most `maxLines` lines (older lines scroll off). */
static int wrapText(const char* s, char lines[][SUB_COLS + 1], int maxLines) {
    int nl = 0, len = 0;
    lines[0][0] = '\0';

    auto newLine = [&]() {
        if (nl < maxLines - 1) {
            nl++;
        } else {
            for (int i = 0; i < maxLines - 1; i++) {
                memcpy(lines[i], lines[i + 1], SUB_COLS + 1);
            }
        }
        lines[nl][0] = '\0';
        len = 0;
    };

    const char* p = s;
    while (*p != '\0') {
        while (*p == ' ') p++;
        if (*p == '\0') break;
        const char* e = p;
        while (*e != '\0' && *e != ' ') e++;
        int wl = (int)(e - p);

        while (wl > 0) {
            const int room = SUB_COLS - len - (len > 0 ? 1 : 0);
            if (wl <= room) {
                if (len > 0) lines[nl][len++] = ' ';
                memcpy(&lines[nl][len], p, (size_t)wl);
                len += wl;
                lines[nl][len] = '\0';
                p += wl;
                wl = 0;
            } else if (len > 0) {
                newLine();
            } else {                                   // a single word longer than a line
                memcpy(lines[nl], p, SUB_COLS);
                lines[nl][SUB_COLS] = '\0';
                len = SUB_COLS;
                p += SUB_COLS;
                wl -= SUB_COLS;
                newLine();
            }
        }
        p = e;
    }
    return nl + 1;
}

static void drawCaption(const State& S) {
    char ln[12][SUB_COLS + 1];
    const int n = wrapText(S.sub, ln, 12);
    const int first = n > 2 ? n - 2 : 0;
    const uint16_t color = S.subFromRio ? C(255, 255, 255) : C(138, 180, 216);
    for (int i = first; i < n; i++) {
        drawTextCentered(158 + (i - first) * 24, 2, color, ln[i]);
    }
}

/** Progress caption at the bottom of the screen ("Connecting WiFi..." etc.). */
static void drawStatus(const State& S) {
    drawTextCentered(STRIP_Y + 4, 2, C(191, 230, 255), S.status);
}

static void drawMusicStrip(const State& S, uint32_t now) {
    const int textW = (int)strlen(S.musicTitle) * 12;
    const int availW = SW - MUS_X - 6;
    const uint16_t col = C(191, 230, 255);

    if (textW <= availW) {
        drawText(MUS_X, STRIP_Y + 4, 2, col, S.musicTitle);
    } else {
        const int span = textW + MUS_GAP;
        const int off  = (int)((now / MUS_SCROLL_MS) % (uint32_t)span);
        drawText(MUS_X - off, STRIP_Y + 4, 2, col, S.musicTitle);
        drawText(MUS_X - off + span, STRIP_Y + 4, 2, col, S.musicTitle);
    }

    // equalizer on top, so the scrolling title never runs under it
    fb.fillRect(0, STRIP_Y, MUS_X - 4, 28, COL_BLACK);
    const uint16_t sky = C(0x3D, 0xB8, 0xFF);
    for (int b = 0; b < 4; b++) {
        const float ph = sinf((float)now * 0.006f + (float)b * 1.7f) * 0.5f + 0.5f;
        const int bh = 6 + (int)(ph * 16.0f);
        fb.fillRect(8 + b * 9, STRIP_Y + 14 - bh / 2, 6, bh, sky);
    }
}

static void drawPomodoro(const State& S, uint32_t now) {
    const int chipX = SW - 6 - 5 * 18;                          // text size 3: 18 px per char
    char buf[8];
    uint32_t remMs = 0;
    float frac = 0.0f;

    if (S.pomoOn) {
        const uint32_t el = now - S.pomoStart;
        remMs = el >= S.pomoDurMs ? 0 : S.pomoDurMs - el;
        frac  = S.pomoDurMs ? (float)remMs / (float)S.pomoDurMs : 0.0f;
    }
    const uint32_t sec = (remMs + 999) / 1000;
    snprintf(buf, sizeof(buf), "%02u:%02u", (unsigned)(sec / 60), (unsigned)(sec % 60));

    // while TIME UP is showing, the chip blinks instead of counting
    if (S.pomoDone && ((now / 400) & 1)) {
        return;
    }
    const uint16_t col = S.pomoDone ? C(255, 255, 255) : C(0x3D, 0xB8, 0xFF);
    drawText(chipX, 6, 3, col, buf);

    const int barW = 5 * 18 - 6;
    fb.drawRect(chipX, 34, barW, 5, C(45, 125, 195));
    const int fill = (int)((float)(barW - 2) * frac);
    if (fill > 0) fb.fillRect(chipX + 1, 35, fill, 3, col);
}

// =============================================================================
// Render task
// =============================================================================
static void tftTask(void*) {
    Pose     cur;
    bool     poseInit = false;
    float    lvl = 0, lay = 0, gdx = 0, gdy = 0, blinkT = -1.0f;
    bool     dbl = false;
    uint32_t lastMs = millis();
    uint32_t nextBlink = lastMs + 1500, nextGlance = lastMs + 1200;
    Rect     prevInk;
    bool     first = true;
    uint8_t  blNow = kBacklightPct;
    OledEyeMode prevMode      = OLED_MODE_IDLE;   // for wake-from-SLEEP detection
    bool        wakeRefresh   = false;            // register refresh owed after waking
    uint32_t    lastRegRefresh = lastMs;          // last panel register refresh

    for (;;) {
        const uint32_t now = millis();
        float dt = (float)(now - lastMs);
        if (dt < 1.0f) dt = 1.0f;
        if (dt > 200.0f) dt = 200.0f;
        lastMs = now;
        const float t = (float)now / 1000.0f;

        State S;
        if (xSemaphoreTake(sLock, pdMS_TO_TICKS(20)) == pdTRUE) {
            if (sState.pomoOn && (uint32_t)(now - sState.pomoStart) >= sState.pomoDurMs) {
                sState.pomoOn     = false;
                sState.pomoDone   = true;
                sState.pomoDoneAt = now;
                sFinishedLatch    = true;
            }
            if (sState.pomoDone && (now - sState.pomoDoneAt) > POMO_DONE_HOLD_MS) {
                sState.pomoDone = false;
            }
            if (sState.toolArmed && (now - sState.toolStart) >= T_TOOL) {
                sState.toolArmed = false;
            }
            if (sState.emotionUntil != 0) {
                if (sState.mode == OLED_MODE_SPEAKING) {
                    sState.emotionUntil = now + 1500;          // keep it for the whole reply
                } else if ((int32_t)(now - sState.emotionUntil) >= 0) {
                    sState.emotionUntil = 0;
                }
            }
            S = sState;
            xSemaphoreGive(sLock);
        } else {
            vTaskDelay(pdMS_TO_TICKS(10));
            continue;
        }

        // ---- output level (fed by audio_out.cpp) ----
        const bool fresh = (now - sLvlAt) < 150;
        const float lvlT = fresh ? (float)sLvlRaw / 100.0f : 0.0f;
        lvl += (lvlT - lvl) * 0.45f;
        const bool audioBusy = lvlT > 0.03f;

        // ---- what is on screen ----
        const bool splashOn = (now - sBootAt) < SPLASH_MS;
        const bool textOn   = S.textUntil == STICKY || (S.textUntil != 0 && (int32_t)(S.textUntil - now) > 0);
        const bool subOn    = S.subUntil != 0 && (int32_t)(S.subUntil - now) > 0 && S.subLen > 0;
        const bool statusOn = S.status[0] != '\0'
                              && (S.statusUntil == STICKY
                                  || (S.statusUntil != 0 && (int32_t)(S.statusUntil - now) > 0));
        const bool musOn    = S.musicOn && !subOn;
        const bool toolOn   = S.toolArmed;
        const bool radio    = S.musicOn && S.mode == OLED_MODE_IDLE;

        Emo emo = EMO_NONE;
        if (S.emotionUntil != 0) {                 // includes neutral: no tool face over it
            emo = (Emo)S.emotion;
        } else if (toolOn) {
            emo = (S.tool == OLED_TOOL_IMAGE || S.tool == OLED_TOOL_CAPTURE) ? EMO_SURPRISED : EMO_HAPPY;
        } else if (S.pomoDone) {
            emo = EMO_HAPPY;
        }

        // ---- backlight: dim in SLEEP ----
        const uint8_t blWant = (S.mode == OLED_MODE_SLEEP) ? 12 : kBacklightPct;
        if (blWant != blNow) {
            tftSetBacklight(blWant);
            blNow = blWant;
        }

        // ---- layout transition (full <-> compact) ----
        const float layT = (subOn || S.musicOn) ? 1.0f : 0.0f;
        lay += (layT - lay) * (1.0f - expf(-dt / 90.0f));
        const float ls = 1.0f - 0.36f * lay;
        const float ly = -38.0f * lay;

        // ---- glance + blink ----
        const bool lively = (S.mode == OLED_MODE_IDLE) && !radio && !toolOn;
        if (lively && (int32_t)(now - nextGlance) >= 0) {
            if ((esp_random() % 100) < 30) { gdx = 0; gdy = 0; }
            else { gdx = (float)((int)(esp_random() % 33) - 16); gdy = (float)((int)(esp_random() % 19) - 9); }
            nextGlance = now + 1800 + (esp_random() % 2400);
        }
        if (!lively && S.mode != OLED_MODE_IDLE) { gdx = 0; gdy = 0; }

        const Pose tgt = targetPose(S.mode, radio, emo, lvl, t, gdx, gdy);
        if (!poseInit) { cur = tgt; poseInit = true; }
        const bool fast = (S.mode == OLED_MODE_SPEAKING) || radio;
        float k = 1.0f - expf(-dt / (fast ? 50.0f : 100.0f));
        if (audioBusy) k = fmaxf(k, fast ? 0.7f : 0.5f);       // fewer frames -> bigger step
        easePose(cur, tgt, clampf(k, 0.0f, 1.0f));

        const bool canBlink = S.mode != OLED_MODE_SLEEP && !radio && tgt.lb < 0.3f;
        if (blinkT < 0) {
            if (canBlink && (int32_t)(now - nextBlink) >= 0) {
                blinkT = 0;
                dbl = (esp_random() % 100) < 20;
            }
        } else {
            blinkT += dt / 230.0f;
            if (blinkT >= 1.0f) {
                blinkT = -1.0f;
                if (dbl) {
                    dbl = false;
                    nextBlink = now + 110;
                } else {
                    uint32_t span = 2200 + (esp_random() % 3000);
                    if (S.mode == OLED_MODE_LISTENING) span = span * 3 / 2;
                    nextBlink = now + span;
                }
            }
        }
        const float bs = blinkT >= 0 ? 1.0f - 0.92f * sinf(3.14159265f * blinkT) : 1.0f;

        // ---- draw ----
        fb.resetTracking();
        fb.clearing = true;
        if (first) {
            fb.fillRect(0, 0, SW, SH, COL_BLACK);
            first = false;
        } else if (!prevInk.empty()) {
            fb.fillRect(prevInk.x0, prevInk.y0, prevInk.x1 - prevInk.x0 + 1, prevInk.y1 - prevInk.y0 + 1, COL_BLACK);
        }
        fb.clearing = false;

        if (splashOn) {
            drawTextCentered(88, 5, C(0x3D, 0xB8, 0xFF), "BUNDUQ");
            drawTextCentered(140, 2, C(45, 125, 195), "desk assistant");
        } else if (textOn) {
            for (int i = 0; i < LOG_LINES; i++) {
                if (S.lines[i][0] != '\0') {
                    drawText(8, 6 + i * 28, 2, C(255, 255, 255), S.lines[i]);
                }
            }
        } else {
            drawEyes(cur, bs, ls, ly, S.mode == OLED_MODE_PROCESSING, t);

            if (subOn) {
                drawCaption(S);
            } else if (statusOn) {
                drawStatus(S);
            } else if (S.pomoDone) {
                if ((now / 500) & 1) drawTextCentered(190, 4, C(0x3D, 0xB8, 0xFF), "TIME UP!");
            } else if (musOn) {
                drawMusicStrip(S, now);
            } else if (!S.netUp) {
                drawTextCentered(SH - 14, 1, C(255, 190, 60), "NO WIFI");
            }

            if (S.pomoOn || S.pomoDone) {
                drawPomodoro(S, now);
            }
        }

        if (!fb.dirty.empty()) {
            pushRect(fb.dirty);
        }
        prevInk = fb.ink;

        // ---- panel register self-heal (SPI is idle here: the frame is pushed) ----
        // Owed after waking from SLEEP, and then every REG_REFRESH_MS while the
        // eyes (not the splash / boot log) are on screen. No reset, no RAM write.
        if (prevMode == OLED_MODE_SLEEP && S.mode != OLED_MODE_SLEEP) {
            wakeRefresh = true;
        }
        prevMode = S.mode;
        if (!splashOn && !textOn
            && (wakeRefresh || (uint32_t)(now - lastRegRefresh) >= REG_REFRESH_MS)) {
            tftRefreshRegs();
            wakeRefresh    = false;
            lastRegRefresh = millis();
        }

        sFrameCount++;
        if (now - sFpsStamp >= 1000) {
            sFps        = (float)sFrameCount * 1000.0f / (float)(now - sFpsStamp);
            sFrameCount = 0;
            sFpsStamp   = now;
        }

        const uint32_t frameMs = audioBusy ? FRAME_PLAYING_MS : FRAME_MS;
        const uint32_t spent   = millis() - now;        // count the render time in the period
        vTaskDelay(pdMS_TO_TICKS(spent + 2 < frameMs ? frameMs - spent : 2));
    }
}

// =============================================================================
// Public API
// =============================================================================
bool oledBegin() {
    if (sReady) {
        return true;
    }

    tftEarlyReset();                       // no-op if setup() already did it

    fb.buf = (uint16_t*)heap_caps_malloc((size_t)SW * SH * 2, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (fb.buf == nullptr) {
        Serial.println("[TFT] framebuffer alloc failed (PSRAM?)");
        return false;
    }

    panelInit();

    memset(&sState, 0, sizeof(sState));
    sState.mode  = OLED_MODE_IDLE;
    sState.netUp = true;                   // assume up so "NO WIFI" never flashes at boot

    sLock = xSemaphoreCreateMutex();
    if (sLock == nullptr) {
        return false;
    }

    // Backlight on only now: the panel already shows black.
    if (!ledcAttach(BUNDUQ_TFT_BL, 5000, 8)) {
        Serial.println("[TFT] backlight PWM attach failed; leaving it fully on");
        digitalWrite(BUNDUQ_TFT_BL, HIGH);
    } else {
        sBlReady = true;
        tftSetBacklight(kBacklightPct);
    }

    sBootAt   = millis();
    sFpsStamp = sBootAt;
    sReady    = true;

    // Priority 1 on core 1: below micTask (5) and spkTask (6), so audio always
    // preempts drawing and the eyes drop a frame rather than the mic dropping samples.
    if (xTaskCreatePinnedToCore(tftTask, "tft", 6144, nullptr, 1, nullptr, 1) != pdPASS) {
        sReady = false;
        return false;
    }

    Serial.printf("[TFT] ST7789 %dx%d live: SPI mode 0 @ %d MHz, BGR, backlight %d%%\n",
                  SW, SH, (int)(kSpiHz / 1000000), (int)kBacklightPct);
    return true;
}

void oledSetMode(OledEyeMode mode) {
    if (!sReady || mode >= OLED_MODE_COUNT) {
        return;
    }
    if (xSemaphoreTake(sLock, pdMS_TO_TICKS(10)) == pdTRUE) {
        sState.mode = mode;
        xSemaphoreGive(sLock);
    }
}

OledEyeMode oledGetMode() {
    return sReady ? sState.mode : OLED_MODE_IDLE;
}

void oledTriggerTool(OledEyeTool tool) {
    if (!sReady || tool >= OLED_TOOL_COUNT) {
        return;
    }
    if (xSemaphoreTake(sLock, pdMS_TO_TICKS(10)) == pdTRUE) {
        sState.tool      = tool;
        sState.toolStart = millis();
        sState.toolArmed = true;
        sState.textUntil = 0;
        xSemaphoreGive(sLock);
    }
}

/** Face for the model's set_emotion call. Unknown names mean neutral. */
void tftSetEmotion(const char* name) {
    if (!sReady || name == nullptr) {
        return;
    }
    static const struct { const char* n; Emo e; } kMap[] = {
        {"happy", EMO_HAPPY},   {"sad", EMO_SAD},       {"surprised", EMO_SURPRISED},
        {"angry", EMO_ANGRY},   {"love", EMO_LOVE},     {"sleepy", EMO_SLEEPY},
        {"curious", EMO_CURIOUS},
    };
    Emo e = EMO_NONE;
    for (const auto& m : kMap) {
        if (strcmp(name, m.n) == 0) e = m.e;
    }
    if (xSemaphoreTake(sLock, pdMS_TO_TICKS(10)) == pdTRUE) {
        sState.emotion      = (uint8_t)e;
        sState.emotionUntil = millis() + T_EMOTION;
        sState.toolArmed    = false;
        xSemaphoreGive(sLock);
    }
}

void tftNoteOutput(const int16_t* pcm, size_t n) {
    if (pcm == nullptr || n == 0) {
        return;
    }
    const size_t step = n > 128 ? n / 128 : 1;
    uint32_t acc = 0, cnt = 0;
    for (size_t i = 0; i < n; i += step) {
        const int v = pcm[i];
        acc += (uint32_t)(v < 0 ? -v : v);
        cnt++;
    }
    uint32_t lvl = (acc / cnt) * 100 / 2500;      // ~2500 mean |sample| = full bounce
    if (lvl > 100) lvl = 100;
    sLvlRaw = (uint8_t)lvl;
    sLvlAt  = millis();
}

void oledMusicStart(const char* title) {
    if (!sReady) {
        return;
    }
    if (xSemaphoreTake(sLock, pdMS_TO_TICKS(10)) == pdTRUE) {
        romaniseText(title != nullptr ? title : "", sState.musicTitle, MUS_TITLE_MAX);
        romaniseTrim(sState.musicTitle);
        sState.musicOn = true;
        xSemaphoreGive(sLock);
    }
}

void oledMusicStop() {
    if (!sReady) {
        return;
    }
    if (xSemaphoreTake(sLock, pdMS_TO_TICKS(10)) == pdTRUE) {
        sState.musicOn       = false;
        sState.musicTitle[0] = '\0';
        xSemaphoreGive(sLock);
    }
}

void oledSetNet(bool up) {
    if (!sReady || sState.netUp == up) {
        return;                            // called every loop; skip the lock churn
    }
    if (xSemaphoreTake(sLock, pdMS_TO_TICKS(10)) == pdTRUE) {
        sState.netUp = up;
        xSemaphoreGive(sLock);
    }
}

/**
 * One-line progress caption at the bottom of the screen, under the eyes
 * ("Connecting WiFi...", "WiFi OK", "Connecting Live...", "Listening").
 * holdMs = 0 keeps it until the next call; nullptr / "" clears it.
 * Live subtitles, the boot log and the splash take priority while they show.
 */
void tftStatus(const char* text, uint32_t holdMs) {
    if (!sReady) {
        return;
    }
    if (xSemaphoreTake(sLock, pdMS_TO_TICKS(10)) != pdTRUE) {
        return;
    }
    if (text == nullptr || *text == '\0') {
        sState.status[0]    = '\0';
        sState.statusUntil  = 0;
    } else {
        strncpy(sState.status, text, STATUS_COLS);
        sState.status[STATUS_COLS] = '\0';
        sState.statusUntil = (holdMs == 0) ? STICKY : millis() + holdMs;
    }
    xSemaphoreGive(sLock);
}

// ---- Pomodoro ----------------------------------------------------------------
void tftPomodoroStart(uint32_t seconds, const char* label) {
    if (!sReady) {
        return;
    }
    if (seconds < 1) seconds = 1;
    if (seconds > 99u * 60u) seconds = 99u * 60u;
    if (xSemaphoreTake(sLock, pdMS_TO_TICKS(10)) == pdTRUE) {
        sState.pomoOn     = true;
        sState.pomoDone   = false;
        sState.pomoStart  = millis();
        sState.pomoDurMs  = seconds * 1000u;
        romaniseText(label != nullptr ? label : "", sState.pomoLabel, POMO_LABEL_MAX);
        romaniseTrim(sState.pomoLabel);
        sFinishedLatch    = false;
        xSemaphoreGive(sLock);
    }
}

void tftPomodoroStop() {
    if (!sReady) {
        return;
    }
    if (xSemaphoreTake(sLock, pdMS_TO_TICKS(10)) == pdTRUE) {
        sState.pomoOn   = false;
        sState.pomoDone = false;
        sFinishedLatch  = false;
        xSemaphoreGive(sLock);
    }
}

bool tftPomodoroActive() {
    return sReady && sState.pomoOn;
}

uint32_t tftPomodoroRemainingSec() {
    if (!sReady || !sState.pomoOn) {
        return 0;
    }
    const uint32_t el = millis() - sState.pomoStart;
    return el >= sState.pomoDurMs ? 0 : (sState.pomoDurMs - el + 999) / 1000;
}

bool tftPomodoroTakeFinished() {
    if (!sFinishedLatch) {
        return false;
    }
    sFinishedLatch = false;
    return true;
}

// ---- subtitles -----------------------------------------------------------------
static void subtitlePush(const char* text, bool fromRio) {
    if (!sReady || text == nullptr || *text == '\0') {
        return;
    }

    // Romanisation expands (one Devanagari code point -> up to four letters), so
    // the scratch buffer is roomier than the fragment it is fed.
    char clean[256];
    romaniseText(text, clean, sizeof(clean));

    // Nothing renderable (a script with no mapping): do not blank a live caption.
    if (clean[strspn(clean, " ")] == '\0') {
        return;
    }

    if (xSemaphoreTake(sLock, pdMS_TO_TICKS(10)) != pdTRUE) {
        return;                            // drop the fragment rather than stall
    }

    // A speaker change starts a fresh caption.
    if (sState.subFromRio != fromRio || sState.subUntil == 0) {
        sState.sub[0]     = '\0';
        sState.subLen     = 0;
        sState.subFromRio = fromRio;
    }

    for (const char* p = clean; *p != '\0'; p++) {
        if (*p == ' ' && (sState.subLen == 0 || sState.sub[sState.subLen - 1] == ' ')) {
            continue;
        }
        if (sState.subLen >= SUB_BUF - 1) {            // full: drop the oldest third
            const uint16_t keep = (SUB_BUF - 1) * 2 / 3;
            memmove(sState.sub, sState.sub + (sState.subLen - keep), keep);
            sState.subLen = keep;
        }
        sState.sub[sState.subLen++] = *p;
        sState.sub[sState.subLen]   = '\0';
    }

    sState.subUntil  = millis() + SUB_HOLD_MS;
    sState.textUntil = 0;                  // a live caption outranks a stale log line
    xSemaphoreGive(sLock);
}

void oledSubtitleRio(const char* text)  { subtitlePush(text, true); }
void oledSubtitleUser(const char* text) { subtitlePush(text, false); }

void oledSubtitleClear() {
    if (!sReady) {
        return;
    }
    if (xSemaphoreTake(sLock, pdMS_TO_TICKS(10)) == pdTRUE) {
        sState.sub[0]   = '\0';
        sState.subLen   = 0;
        sState.subUntil = 0;
        xSemaphoreGive(sLock);
    }
}

// ---- log -------------------------------------------------------------------------
static void pushLine(const char* msg, uint32_t until) {
    if (xSemaphoreTake(sLock, pdMS_TO_TICKS(10)) != pdTRUE) {
        return;
    }
    for (int i = 0; i < LOG_LINES - 1; i++) {
        strcpy(sState.lines[i], sState.lines[i + 1]);
    }
    strncpy(sState.lines[LOG_LINES - 1], msg, LOG_COLS);
    sState.lines[LOG_LINES - 1][LOG_COLS] = '\0';
    sState.textUntil = until;
    xSemaphoreGive(sLock);
}

void oledLog(const char* fmt, ...) {
    if (!sReady) {
        return;
    }
    char raw[128], msg[128];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(raw, sizeof(raw), fmt, ap);
    va_end(ap);
    romaniseText(raw, msg, sizeof(msg));
    pushLine(msg, millis() + LOG_MS);
}

void oledFatal(const char* fmt, ...) {
    if (!sReady) {
        return;
    }
    char raw[128], msg[128];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(raw, sizeof(raw), fmt, ap);
    va_end(ap);
    romaniseText(raw, msg, sizeof(msg));
    pushLine(msg, STICKY);
}

float oledFps() {
    return sFps;
}
