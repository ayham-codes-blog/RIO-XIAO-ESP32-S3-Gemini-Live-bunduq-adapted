#include "music.h"
#include "gemini_live.h"   // bunduqRadioPlayUrl()
#include "jiosaavn.h"
#include "mp4aac.h"
#include "app_state.h"
#include "config.h"
#include "memmon.h"
#include "oled_display.h"
#include "secrets.h"

#include <WiFiClient.h>
#include <esp_heap_caps.h>
#include <esp_http_client.h>
#include <esp_crt_bundle.h>
#include <atomic>

// MP3 decoder for radio: single header from github.com/lieff/minimp3
#define MINIMP3_ONLY_MP3
#define MINIMP3_IMPLEMENTATION
#include "minimp3.h"

#define RADIO_URL_MAX      576
#define RADIO_IN_BYTES     (16 * 1024)
#define RADIO_OUT_SAMPLES  4096
#define RADIO_MAX_RETRIES  3
#define MUSIC_STACK_MIN    (24 * 1024)   // minimp3 needs about 16 KB of stack

typedef struct {
    char query[MUSIC_QUERY_MAX];
    char url[RADIO_URL_MAX];             // non-empty = radio
} MusicReq;

static QueueHandle_t sReqQ  = NULL;
static TaskHandle_t  sTask  = NULL;

static uint8_t* sMoov  = nullptr;
static uint8_t* sFrame = nullptr;

static mp3dec_t* sMp3    = nullptr;
static uint8_t*  sMp3In  = nullptr;
static int16_t*  sMp3Pcm = nullptr;
static int16_t*  sOutPcm = nullptr;

static std::atomic<bool> sActive(false);
static std::atomic<bool> sPlaying(false);
static std::atomic<bool> sStop(false);

static char              sNotice[160];
static std::atomic<bool> sNoticeReady(false);

static void postNotice(const char* fmt, ...) {
    if (sNoticeReady.load()) {
        return;
    }
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(sNotice, sizeof(sNotice), fmt, ap);
    va_end(ap);
    sNoticeReady.store(true);
}

static bool requestWaiting() {
    return sReqQ != NULL && uxQueueMessagesWaiting(sReqQ) > 0;
}

// A queued request counts as active, so the caller sees it immediately
bool musicIsActive() {
    return sActive.load() || requestWaiting();
}

bool musicIsPlaying() {
    return sPlaying.load();
}

void musicStop() {
    if (sReqQ != NULL) {
        xQueueReset(sReqQ);
    }
    if (sActive.load()) {
        sStop.store(true);
    }
}

bool musicTakeNotice(char* dst, size_t cap) {
    if (!sNoticeReady.load() || dst == nullptr || cap == 0) {
        return false;
    }
    snprintf(dst, cap, "%s", sNotice);
    sNoticeReady.store(false);
    return true;
}

// Don't wipe the strip that a newer request has just put up
static void hideStripIfIdle() {
    if (!requestWaiting()) {
        oledMusicStop();
    }
}

// -----------------------------------------------------------------------------
// CDN stream (songs)
// -----------------------------------------------------------------------------
static bool readLine(WiFiClient& c, char* out, size_t cap,
                     size_t* outLen, uint32_t deadline) {
    size_t n = 0;
    out[0] = '\0';

    for (;;) {
        if (millis() > deadline) {
            return false;
        }
        if (!c.available()) {
            if (!c.connected()) {
                return false;
            }
            delay(2);
            continue;
        }
        const int ch = c.read();
        if (ch < 0) {
            continue;
        }
        if (ch == '\n') {
            if (n > 0 && out[n - 1] == '\r') {
                n--;
            }
            out[n] = '\0';
            if (outLen != nullptr) *outLen = n;
            return true;
        }
        if (n + 1 < cap) {
            out[n++] = (char)ch;
            out[n]   = '\0';
        }
    }
}

static bool readExact(WiFiClient& c, uint8_t* dst, size_t n, uint32_t stallMs) {
    size_t   got  = 0;
    uint32_t last = millis();

    while (got < n) {
        if (sStop.load()) {
            return false;
        }
        if (millis() - last > stallMs) {
            return false;
        }

        const int avail = c.available();
        if (avail <= 0) {
            if (!c.connected()) {
                return false;
            }
            delay(2);
            continue;
        }

        size_t want = n - got;
        if ((size_t)avail < want) {
            want = (size_t)avail;
        }

        int rd;
        if (dst != nullptr) {
            rd = c.read(dst + got, want);
        } else {
            uint8_t sink[256];
            if (want > sizeof(sink)) want = sizeof(sink);
            rd = c.read(sink, want);
        }
        if (rd <= 0) {
            delay(2);
            continue;
        }
        got  += (size_t)rd;
        last  = millis();
    }
    return true;
}

static void scalePcm(int16_t* pcm, size_t samples, float gain) {
    if (gain == 1.0f) {
        return;
    }
    for (size_t i = 0; i < samples; i++) {
        float v = (float)pcm[i] * gain;
        if (v >  32767.0f) v =  32767.0f;
        if (v < -32768.0f) v = -32768.0f;
        pcm[i] = (int16_t)v;
    }
}

static size_t pushPcm(const int16_t* pcm, size_t samples) {
    const uint8_t* src   = (const uint8_t*)pcm;
    const size_t   bytes = samples * sizeof(int16_t);
    size_t         sent  = 0;

    while (sent < bytes && !sStop.load()) {
        const size_t w = xStreamBufferSend(gPcmOut, src + sent, bytes - sent,
                                           pdMS_TO_TICKS(200));
        if (w == 0) {
            continue;
        }
        sent += w;
    }
    return sent;
}

static bool splitUrl(const char* url, char* host, size_t hostCap,
                     const char** path) {
    const char* p = url;
    if (strncmp(p, "http://", 7) == 0) {
        p += 7;
    }
    const char* slash = strchr(p, '/');
    if (slash == nullptr) {
        return false;
    }
    const size_t hlen = (size_t)(slash - p);
    if (hlen == 0 || hlen + 1 > hostCap) {
        return false;
    }
    memcpy(host, p, hlen);
    host[hlen] = '\0';
    *path = slash;
    return true;
}

static bool cdnConnect(WiFiClient& c, const char* host, const char* path,
                       uint64_t rangeFrom) {
    c.stop();
    c.setTimeout(MUSIC_CONNECT_TIMEOUT_MS / 1000);

    if (!c.connect(host, MUSIC_CDN_PORT)) {
        Serial.printf("[MUSIC] CDN %s unreachable\n", host);
        return false;
    }

    char req[512];
    int  n = snprintf(req, sizeof(req),
        "GET %s HTTP/1.1\r\n"
        "Host: %s\r\n"
        "User-Agent: Mozilla/5.0\r\n", path, host);
    if (rangeFrom > 0 && n > 0 && (size_t)n < sizeof(req)) {
        n += snprintf(req + n, sizeof(req) - n,
                      "Range: bytes=%lu-\r\n", (unsigned long)rangeFrom);
    }
    if (n > 0 && (size_t)n < sizeof(req)) {
        n += snprintf(req + n, sizeof(req) - n, "Connection: close\r\n\r\n");
    }
    if (n <= 0 || (size_t)n >= sizeof(req)) {
        Serial.println("[MUSIC] CDN request did not fit");
        c.stop();
        return false;
    }

    if (c.print(req) == 0) {
        c.stop();
        return false;
    }

    const uint32_t deadline = millis() + MUSIC_HEADER_TIMEOUT_MS;

    char   line[256];
    size_t lineLen = 0;
    if (!readLine(c, line, sizeof(line), &lineLen, deadline)) {
        Serial.println("[MUSIC] CDN did not respond");
        c.stop();
        return false;
    }

    const char* sp     = strchr(line, ' ');
    const int   status = (sp != nullptr) ? atoi(sp + 1) : 0;
    const int   want   = (rangeFrom > 0) ? 206 : 200;
    if (status != want) {
        Serial.printf("[MUSIC] CDN returned HTTP %d (wanted %d)\n", status, want);
        c.stop();
        return false;
    }

    for (;;) {
        if (!readLine(c, line, sizeof(line), &lineLen, deadline)) {
            c.stop();
            return false;
        }
        if (lineLen == 0) {
            return true;
        }
    }
}

static bool streamFromCdn(const char* url, const char* title) {
    char        host[128];
    const char* path = nullptr;
    if (!splitUrl(url, host, sizeof(host), &path)) {
        postNotice("The song could not be played: the audio address was unusable.");
        return false;
    }

    WiFiClient c;
    if (!cdnConnect(c, host, path, 0)) {
        postNotice("The music service could not be reached, so the song cannot play.");
        return false;
    }

    Mp4AacInfo info;
    bool     opened  = false;
    uint64_t filePos = 0;

    for (;;) {
        uint8_t hdr[8];
        if (!readExact(c, hdr, sizeof(hdr), MUSIC_STALL_TIMEOUT_MS)) {
            c.stop();
            if (!sStop.load()) {
                Serial.println("[MUSIC] stream ended inside the container header");
                postNotice("The song could not be played: the audio file was incomplete.");
            }
            return false;
        }
        filePos += sizeof(hdr);

        const uint32_t boxSize = ((uint32_t)hdr[0] << 24) | ((uint32_t)hdr[1] << 16)
                               | ((uint32_t)hdr[2] << 8)  |  (uint32_t)hdr[3];
        const char* type = (const char*)(hdr + 4);

        if (boxSize < 8) {
            c.stop();
            Serial.printf("[MUSIC] bogus box size %u\n", (unsigned)boxSize);
            postNotice("The song could not be played: the audio file was malformed.");
            return false;
        }

        if (memcmp(type, "moov", 4) == 0) {
            if (boxSize > MUSIC_MOOV_MAX) {
                c.stop();
                Serial.printf("[MUSIC] moov is %u bytes, over the %u cap\n",
                              (unsigned)boxSize, (unsigned)MUSIC_MOOV_MAX);
                postNotice("The song is too long for this device to index, so it did not play.");
                return false;
            }
            memcpy(sMoov, hdr, sizeof(hdr));
            if (!readExact(c, sMoov + 8, boxSize - 8, MUSIC_STALL_TIMEOUT_MS)) {
                c.stop();
                if (!sStop.load()) {
                    postNotice("The song could not be played: the audio index was truncated.");
                }
                return false;
            }
            filePos += boxSize - 8;
            if (!mp4aacOpen(sMoov, boxSize, &info)) {
                c.stop();
                postNotice("The song could not be played: its audio format is unsupported.");
                return false;
            }
            opened = true;
            continue;
        }

        if (memcmp(type, "mdat", 4) == 0) {
            if (!opened) {
                c.stop();
                Serial.println("[MUSIC] mdat before moov — file is not faststart");
                postNotice("The song could not be played: the audio file is not streamable.");
                return false;
            }
            break;
        }

        if (!readExact(c, nullptr, boxSize - 8, MUSIC_STALL_TIMEOUT_MS)) {
            c.stop();
            return false;
        }
        filePos += boxSize - 8;
    }

    Serial.printf("[MUSIC] playing \"%s\"  (%s)\n", title, url);
    oledTriggerTool(OLED_TOOL_PLAY);
    oledMusicStart(title);

    sActive.store(true);

    bool          playedSomething = false;
    unsigned long pcmBytes        = 0;
    uint32_t      badRun          = 0;
    uint32_t      badTotal        = 0;
    uint32_t      resumes         = 0;
    const char*   why             = "reached the end of the track";
    uint32_t      lastFrame       = 0;

    for (uint32_t i = 0; i < info.frameCount && !sStop.load(); i++) {
        const uint32_t fsz = mp4aacFrameBytes(i);
        if (fsz == 0 || fsz > MUSIC_MAX_FRAME_BYTES) {
            Serial.printf("[MUSIC] frame %u has size %u — stopping\n",
                          (unsigned)i, (unsigned)fsz);
            why = "the frame table went out of range";
            break;
        }

        if (!readExact(c, sFrame, fsz, MUSIC_STALL_TIMEOUT_MS)) {
            if (sStop.load()) {
                why = "it was interrupted";
                break;
            }
            if (++resumes > MUSIC_MAX_RESUMES) {
                Serial.printf("[MUSIC] gave up after %u resume attempts at frame %u\n",
                              (unsigned)resumes, (unsigned)i);
                why = "the connection kept dropping";
                break;
            }
            Serial.printf("[MUSIC] stream broke at frame %u/%u — resuming from byte %lu "
                          "(attempt %u)\n",
                          (unsigned)i, (unsigned)info.frameCount,
                          (unsigned long)filePos, (unsigned)resumes);
            if (!cdnConnect(c, host, path, filePos)) {
                why = "the connection could not be re-established";
                break;
            }
            i--;
            continue;
        }
        filePos += fsz;

        const int16_t* pcm = nullptr;
        const int n = mp4aacDecodeFrame(sFrame, fsz, &pcm);
        if (n <= 0) {
            badTotal++;
            if (++badRun > MUSIC_MAX_DECODE_ERRORS) {
                Serial.printf("[MUSIC] %u consecutive decode errors at frame %u "
                              "— stopping\n", (unsigned)badRun, (unsigned)i);
                why = "the audio stream could not be decoded";
                break;
            }
            continue;
        }
        badRun = 0;

        scalePcm((int16_t*)pcm, (size_t)n, MUSIC_VOLUME);
        const size_t sent = pushPcm(pcm, (size_t)n);
        if (sent > 0) {
            playedSomething = true;
            sPlaying.store(true);
            pcmBytes += (unsigned long)sent;
        }
        lastFrame = i;

        vTaskDelay(1);   // feeds the core 0 watchdog

        if ((i % 512) == 0) {
            Serial.printf("[MUSIC] frame %u/%u  %lu s buffered  heap=%u\n",
                          (unsigned)i, (unsigned)info.frameCount,
                          pcmBytes / (2UL * SPK_SAMPLE_RATE),
                          (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL));
        }
    }

    c.stop();
    mp4aacClose();
    sPlaying.store(false);
    sActive.store(false);
    hideStripIfIdle();

    Serial.printf("[MUSIC] stopped at frame %u/%u after %lu s of audio "
                  "(%u decode errors, %u resumes): %s\n",
                  (unsigned)lastFrame, (unsigned)info.frameCount,
                  pcmBytes / (2UL * SPK_SAMPLE_RATE),
                  (unsigned)badTotal, (unsigned)resumes,
                  sStop.load() ? "it was interrupted" : why);

    if (!playedSomething) {
        postNotice("The song was found but no audio came back, so it did not play.");
        return false;
    }
    return true;
}

// -----------------------------------------------------------------------------
// Radio: live MP3 over http or https
// -----------------------------------------------------------------------------
static esp_http_client_handle_t radioOpen(const char* url) {
        esp_http_client_config_t cfg = {};
    cfg.url                         = url;
    cfg.timeout_ms                  = 10000;
    cfg.buffer_size                 = 4096;
    cfg.buffer_size_tx              = 1024;
    cfg.user_agent                  = "Bunduq-ESP32/1.0";
    cfg.skip_cert_common_name_check = true;
    cfg.max_redirection_count       = 8;

    esp_http_client_handle_t h = esp_http_client_init(&cfg);
    if (h == nullptr) {
        return nullptr;
    }

    for (int hop = 0; hop < 5 && !sStop.load(); hop++) {
        if (esp_http_client_open(h, 0) != ESP_OK) break;
        if (esp_http_client_fetch_headers(h) < 0) break;

        const int status = esp_http_client_get_status_code(h);
        if (status == 200) {
            return h;
        }
        if (status != 301 && status != 302 && status != 303
            && status != 307 && status != 308) {
            Serial.printf("[RADIO] HTTP %d\n", status);
            break;
        }
        esp_http_client_set_redirection(h);
        esp_http_client_close(h);
    }

    esp_http_client_close(h);
    esp_http_client_cleanup(h);
    return nullptr;
}

/** Linear resample to SPK_SAMPLE_RATE, keeping phase across frames. */
static size_t resample(const int16_t* in, int n, int hz, int16_t* out,
                       size_t cap, float* phase, int16_t* prev) {
    const float step = (float)hz / (float)SPK_SAMPLE_RATE;
    float  p = *phase;
    size_t o = 0;

    while (p < (float)n && o < cap) {
        const int   i = (int)p;
        const float a = (i == 0) ? (float)*prev : (float)in[i - 1];
        const float b = (float)in[i];
        out[o++] = (int16_t)(a + (b - a) * (p - (float)i));
        p += step;
    }
    *phase = p - (float)n;
    *prev  = in[n - 1];
    return o;
}

/** Let the spoken confirmation finish: speech would otherwise cancel the radio. */
static void waitForReplyToEnd() {
    const uint32_t t0 = millis();
    while (!sStop.load() && millis() - t0 < 12000) {
        const bool quiet = gConv.load() != CONV_SPEAKING
                           && xStreamBufferIsEmpty(gPcmOut) == pdTRUE;
        if (quiet && millis() - t0 > 3000) {
            break;
        }
        delay(100);
    }
}

static void streamRadio(const char* url) {
    waitForReplyToEnd();

    uint32_t retries  = 0;
    bool     playedAny = false;

    while (!sStop.load() && retries <= RADIO_MAX_RETRIES) {
        esp_http_client_handle_t h = radioOpen(url);
        if (h == nullptr) {
            retries++;
            delay(500);
            continue;
        }

        mp3dec_init(sMp3);
        size_t  have    = 0;
        size_t  skipped = 0;
        float   phase   = 0.0f;
        int16_t prev    = 0;

        while (!sStop.load()) {
            if (have < RADIO_IN_BYTES / 2) {
                const size_t room = RADIO_IN_BYTES - have;
                const int rd = esp_http_client_read(h, (char*)sMp3In + have,
                                                    room > 2048 ? 2048 : room);
                if (rd <= 0) {
                    break;
                }
                have += (size_t)rd;
                if (have < 4096) {
                    continue;
                }
            }

            mp3dec_frame_info_t info;
            int n = mp3dec_decode_frame(sMp3, sMp3In, (int)have, sMp3Pcm, &info);
            const size_t used = (size_t)info.frame_bytes;
            if (used == 0) {
                have = 0;   // no frame in a half-full buffer: resync
                continue;
            }

            if (n > 0 && info.hz > 0) {
                if (info.channels == 2) {
                    for (int i = 0; i < n; i++) {
                        sMp3Pcm[i] = (int16_t)(((int)sMp3Pcm[2 * i]
                                               + (int)sMp3Pcm[2 * i + 1]) / 2);
                    }
                }
                const size_t out = resample(sMp3Pcm, n, info.hz, sOutPcm,
                                            RADIO_OUT_SAMPLES, &phase, &prev);
                scalePcm(sOutPcm, out, MUSIC_VOLUME);
                if (pushPcm(sOutPcm, out) > 0) {
                    playedAny = true;
                    sPlaying.store(true);
                    retries = 0;
                }
                skipped = 0;
            } else {
                skipped += used;
                if (skipped > 64 * 1024) {
                    Serial.println("[RADIO] not an MP3 stream");
                    break;
                }
            }

            have -= used;
            memmove(sMp3In, sMp3In + used, have);
            vTaskDelay(1);
        }

        esp_http_client_close(h);
        esp_http_client_cleanup(h);
        if (!sStop.load()) {
            retries++;
            Serial.printf("[RADIO] stream broke (attempt %u)\n", (unsigned)retries);
            delay(500);
        }
    }

    sPlaying.store(false);
    sActive.store(false);
    hideStripIfIdle();

    if (!sStop.load()) {
        postNotice(playedAny ? "The radio connection was lost."
                             : "That radio station could not be played.");
    }
}

bool bunduqRadioPlayUrl(const char* url) {
    if (sReqQ == NULL || url == nullptr || *url == '\0'
        || strlen(url) >= RADIO_URL_MAX) {
        return false;
    }

    MusicReq req = {};
    strlcpy(req.url, url, sizeof(req.url));

    const bool wasPlaying = sPlaying.load();
    musicStop();
    if (wasPlaying) {
        gFlushPlayback.store(true);
    }
    return xQueueSend(sReqQ, &req, pdMS_TO_TICKS(50)) == pdTRUE;
}

// -----------------------------------------------------------------------------
// musicTask
// -----------------------------------------------------------------------------
static void musicTask(void* arg) {
    (void)arg;

    for (;;) {
        static MusicReq req;   // only this task uses it; keeps the stack free
        if (xQueuePeek(sReqQ, &req, portMAX_DELAY) != pdTRUE) {
            continue;
        }

        // Mark active before dequeuing, so there is no idle-looking gap
        sStop.store(false);
        sActive.store(true);
        if (xQueueReceive(sReqQ, &req, 0) != pdTRUE) {
            sActive.store(false);
            continue;
        }

        if (req.url[0] != '\0') {
            Serial.println("[RADIO] starting");
            memLog("before radio");
            streamRadio(req.url);
            memLog("after radio");
            continue;
        }

        Serial.printf("[MUSIC] looking up \"%s\"\n", req.query);

        if (!memHaveInternal(MUSIC_LOOKUP_INTERNAL_NEED, "song lookup")) {
            memLog("lookup declined");
            sActive.store(false);
            postNotice("There is not enough free memory to start a song right now. "
                       "Ask again in a moment.");
            continue;
        }

        static char url[JIOSAAVN_URL_MAX];
        static char title[MUSIC_TITLE_MAX];
        uint32_t    secs = 0;

        const bool found = jiosaavnResolve(req.query, url, sizeof(url),
                                           title, sizeof(title), &secs);

        if (sStop.load()) {
            sPlaying.store(false);
            sActive.store(false);
            Serial.println("[MUSIC] cancelled during lookup");
            continue;
        }

        if (!found) {
            sActive.store(false);
            postNotice("No song was found for %s, so nothing is playing.", req.query);
            continue;
        }

        Serial.printf("[MUSIC] resolved to \"%s\" (%u s)\n", title, (unsigned)secs);

        memLog("before stream");
        streamFromCdn(url, title);
        sPlaying.store(false);
        sActive.store(false);
        memLog("after stream");
    }
}

bool musicBegin() {
    if (sTask != NULL) {
        return true;
    }

    sReqQ = xQueueCreate(MUSIC_QUEUE_DEPTH, sizeof(MusicReq));
    if (sReqQ == NULL) {
        Serial.println("[MUSIC] request queue allocation failed");
        return false;
    }

    sMoov   = (uint8_t*)heap_caps_malloc(MUSIC_MOOV_MAX, MALLOC_CAP_SPIRAM);
    sFrame  = (uint8_t*)heap_caps_malloc(MUSIC_MAX_FRAME_BYTES, MALLOC_CAP_SPIRAM);
    sMp3    = (mp3dec_t*)heap_caps_malloc(sizeof(mp3dec_t), MALLOC_CAP_SPIRAM);
    sMp3In  = (uint8_t*)heap_caps_malloc(RADIO_IN_BYTES, MALLOC_CAP_SPIRAM);
    sMp3Pcm = (int16_t*)heap_caps_malloc(MINIMP3_MAX_SAMPLES_PER_FRAME * sizeof(int16_t),
                                         MALLOC_CAP_SPIRAM);
    sOutPcm = (int16_t*)heap_caps_malloc(RADIO_OUT_SAMPLES * sizeof(int16_t),
                                         MALLOC_CAP_SPIRAM);
    if (!sMoov || !sFrame || !sMp3 || !sMp3In || !sMp3Pcm || !sOutPcm) {
        Serial.println("[MUSIC] buffer allocation failed");
        return false;
    }

    if (!mp4aacBegin()) {
        return false;
    }

    const uint32_t stack = (MUSIC_TASK_STACK > MUSIC_STACK_MIN) ? MUSIC_TASK_STACK
                                                                : MUSIC_STACK_MIN;
    if (xTaskCreatePinnedToCore(musicTask, "music", stack,
                                NULL, 3, &sTask, 0) != pdPASS) {
        Serial.println("[MUSIC] task creation failed");
        sTask = NULL;
        return false;
    }
    return true;
}

bool musicRequest(const char* songName) {
    if (sReqQ == NULL || songName == nullptr || *songName == '\0') {
        return false;
    }

    MusicReq req = {};
    snprintf(req.query, sizeof(req.query), "%s", songName);

    musicStop();
    gFlushPlayback.store(true);

    return xQueueSend(sReqQ, &req, pdMS_TO_TICKS(50)) == pdTRUE;
}
