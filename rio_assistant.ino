// =============================================================================
// RIO / Bunduq: Gemini Live voice assistant
// ESP32-S3 N16R8 + INMP441 + MAX98357A + ST7789
// =============================================================================

#include <Arduino.h>
#include <WiFi.h>
#include <esp_wifi.h>
#include <esp_heap_caps.h>
#include <esp_random.h>
#include <esp_system.h>
#include <esp_ota_ops.h>
#include <esp_partition.h>
#include <math.h>
#include <atomic>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"

#include "config.h"        // pulls in bunduq_config.h
#include "app_state.h"
#include "audio_in.h"
#include "audio_out.h"
#include "aec.h"
#include "wifi_mgr.h"
#include "gemini_live.h"
#include "music.h"
#include "news.h"
#include "holiday.h"
#include "memmon.h"
#include "oled_display.h"  // shim for tft_display.h

// On-screen progress caption (defined in tft_display.cpp).
// holdMs = 0 keeps it until the next call; nullptr / "" clears it.
void tftStatus(const char* text, uint32_t holdMs);

#define BRINGUP_NONE      0
#define BRINGUP_TONE      1
#define BRINGUP_MIC       2
#define BRINGUP_LOOPBACK  3
#define BRINGUP_AEC       4

#define BRINGUP_MODE  BRINGUP_NONE

// Wi-Fi TX power cap from the working Xiaozhi-Gemini build
// (GEMINI_WIFI_TX_POWER_QDBM 58 = 14.5 dBm, unit 0.25 dBm). Fixed here, it does
// not follow BUNDUQ_WIFI_TX_QDBM from config.
#define GOLD_WIFI_TX_QDBM  58

// On-screen "Mic RMS: <val>" caption after Listening starts.
#define MIC_CAPTION_DELAY_MS   300     // let netTask's "Listening" caption land first
#define MIC_CAPTION_HOLD_MS    3000    // how long each Mic RMS caption stays up
#define MIC_CAPTION_ARM_MS     15000   // speech-level update is armed this long
#define MIC_CAPTION_SPEECH_RMS 50.0f   // frame RMS above this counts as speech

static std::atomic<uint32_t> sMutedChunks(0);
static std::atomic<bool>     sSleeping(false);    // mic not uploaded, speaker silent
static std::atomic<bool>     sDropReply(false);   // discard the rest of this reply

static SemaphoreHandle_t sSpkLock = NULL;         // spkTask vs. chime
static TaskHandle_t hMic = NULL;
static TaskHandle_t hSpk = NULL;
static TaskHandle_t hNet = NULL;

static void ledSet(bool on) {
    digitalWrite(STATUS_LED_PIN, on ? LOW : HIGH);
}

static void halt(const char* why) {
    Serial.printf("\n[FATAL] %s\n", why);
    Serial.println("[FATAL] halted — fix the above and reset.");
    oledFatal("FATAL: %s", why);
    pinMode(STATUS_LED_PIN, OUTPUT);
    for (;;) {
        ledSet(true);  delay(100);
        ledSet(false); delay(100);
    }
}

// =============================================================================
// Wi-Fi TX cap
// =============================================================================
static void capWifiTxPower() {
    int8_t now = 0;
    if (esp_wifi_get_max_tx_power(&now) == ESP_OK && now > GOLD_WIFI_TX_QDBM) {
        esp_wifi_set_max_tx_power(GOLD_WIFI_TX_QDBM);
    }
}

// =============================================================================
// BOOT button
// =============================================================================
static void onTap() {
    // First tap during a reply interrupts it
    if (!sSleeping.load() && !sDropReply.load() && gConv.load() == CONV_SPEAKING) {
        sDropReply.store(true);
        gFlushPlayback.store(true);
        Serial.println("[BTN] reply interrupted");
        tftStatus("Interrupted", 1200);
        return;
    }

    const bool sleep = !sSleeping.load();
    // Waking mid-reply: don't resume it from the middle
    if (!sleep && gConv.load() == CONV_SPEAKING) {
        sDropReply.store(true);
    }
    sSleeping.store(sleep);
    if (sleep) {
        gFlushPlayback.store(true);
        oledSetMode(OLED_MODE_SLEEP);
    } else {
        oledSetMode(gConv.load() == CONV_LISTENING ? OLED_MODE_LISTENING
                                                   : OLED_MODE_IDLE);
    }
    tftStatus(sleep ? "Sleeping" : "Awake", 1500);
    Serial.printf("[BTN] %s\n", sleep ? "sleep" : "awake");
}

static void hardRestart() {
    // Never reset while BOOT (GPIO 0) is still held: GPIO 0 low during reset
    // drops the chip into ROM download mode and the screen stays dead.
    Serial.println("[BTN] long hold: release BOOT to restart");
    tftStatus("Release BOOT...", 0);
    for (int i = 0; i < 150 && digitalRead(BUNDUQ_BOOT_BTN_PIN) == LOW; i++) {
        delay(20);                              // wait up to 3 s for release
    }
    delay(100);

    // Boot menu = ota_0; if that is us, the next other app slot. Never factory (RetroGo).
    const esp_partition_t* running = esp_ota_get_running_partition();
    const esp_partition_t* menu    = esp_partition_find_first(
        ESP_PARTITION_TYPE_APP, ESP_PARTITION_SUBTYPE_APP_OTA_0, NULL);
    if (menu != NULL && running != NULL && menu->address == running->address) {
        menu = NULL;
    }
    if (menu == NULL) {
        esp_partition_iterator_t it = esp_partition_find(
            ESP_PARTITION_TYPE_APP, ESP_PARTITION_SUBTYPE_ANY, NULL);
        while (it != NULL) {
            const esp_partition_t* p = esp_partition_get(it);
            if (p->subtype != ESP_PARTITION_SUBTYPE_APP_FACTORY
                && (running == NULL || p->address != running->address)) {
                menu = p;
                break;
            }
            it = esp_partition_next(it);
        }
        if (it != NULL) esp_partition_iterator_release(it);
    }
    esp_err_t err = ESP_ERR_NOT_FOUND;
    if (menu != NULL && (running == NULL || menu->address != running->address)) {
        err = esp_ota_set_boot_partition(menu);
    }
    if (err != ESP_OK) {
        Serial.printf("[BTN] boot menu not selected: %s\n", esp_err_to_name(err));
        tftStatus("Menu not found", 0);
        delay(1500);
    }

    Serial.println("[BTN] restarting");
    pinMode(BUNDUQ_TFT_RST, OUTPUT);
    digitalWrite(BUNDUQ_TFT_RST, LOW);
    delay(BUNDUQ_RESET_PULSE_LOW_MS);
    digitalWrite(BUNDUQ_TFT_RST, HIGH);
    delay(BUNDUQ_RESET_PULSE_HIGH_MS);
    esp_restart();
}

// Own task, so a blocking wifiEnsure() can't swallow presses.
// GPIO 0 is read with a 30 ms debounce (three equal 10 ms samples).
static void buttonTask(void* arg) {
    (void)arg;
    bool     armed   = false;   // must see it released once after boot
    bool     down    = false;
    uint32_t downAt  = 0;
    bool     stable  = false;   // debounced "pressed"
    bool     lastRaw = false;
    uint8_t  same    = 0;

    for (;;) {
        const bool raw = digitalRead(BUNDUQ_BOOT_BTN_PIN) == LOW;
        if (raw == lastRaw) {
            if (same < 255) {
                same++;
            }
        } else {
            lastRaw = raw;
            same    = 0;
        }
        if (same >= 3) {
            stable = raw;
        }
        const bool pressed = stable;

        if (!armed) {
            armed = !pressed;
        } else if (pressed && !down) {
            down   = true;
            downAt = millis();
            Serial.println("[BTN] down");
        } else if (pressed && millis() - downAt >= BUNDUQ_HOLD_RESTART_MS) {
            hardRestart();
        } else if (!pressed && down) {
            down = false;
            const uint32_t held = millis() - downAt;
            Serial.printf("[BTN] up after %u ms\n", (unsigned)held);
            if (held >= 30 && held < 1000) {
                onTap();
            }
        }
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

// =============================================================================
// Pomodoro chime
// =============================================================================
static void playChime() {
    static int16_t buf[256];
    const float    freqs[2] = {880.0f, 1320.0f};
    const uint32_t total    = SPK_SAMPLE_RATE / 4;   // 250 ms per note

    xSemaphoreTake(sSpkLock, portMAX_DELAY);
    audioOutAmpSet(true);
    for (int note = 0; note < 2; note++) {
        for (uint32_t pos = 0; pos < total; ) {
            size_t n = 0;
            for (; n < 256 && pos < total; n++, pos++) {
                const float fade = 1.0f - (float)pos / total;
                buf[n] = (int16_t)(9000.0f * fade *
                         sinf(2.0f * PI * freqs[note] * pos / SPK_SAMPLE_RATE));
            }
#if FULL_DUPLEX
            aecPushReference(buf, n);   // so the mic doesn't hear it as speech
#endif
            audioOutWriteMono(buf, n, 1000);
        }
    }
    xSemaphoreGive(sSpkLock);
}

// =============================================================================
// micTask
// =============================================================================
#if FULL_DUPLEX && MIC_SKIP_GATED_UPLOAD
static bool allZero(const int16_t* pcm, size_t samples) {
    for (size_t i = 0; i < samples; i++) {
        if (pcm[i] != 0) {
            return false;
        }
    }
    return true;
}
#endif

static bool micFlush(const int16_t* pcm, size_t samples) {
    uint8_t idx;
    if (xQueueReceive(gTxFree, &idx, pdMS_TO_TICKS(50)) != pdTRUE) {
        gDroppedChunks.fetch_add(1);
        return false;
    }

    char*  slot = (char*)(gTxSlots + (size_t)idx * TX_SLOT_BYTES);
    size_t len  = 0;
    if (!geminiBuildAudioMessage(pcm, samples, slot, TX_SLOT_BYTES, &len)) {
        static uint32_t lastGripe = 0;
        if (millis() - lastGripe > 5000) {
            lastGripe = millis();
            Serial.printf("[MIC] encode failed: %u samples do not fit TX_SLOT_BYTES=%u\n",
                          (unsigned)samples, (unsigned)TX_SLOT_BYTES);
        }
        xQueueSend(gTxFree, &idx, 0);
        gDroppedChunks.fetch_add(1);
        return false;
    }

    gTxSlotLen[idx] = len;
    if (xQueueSend(gTxReady, &idx, pdMS_TO_TICKS(50)) != pdTRUE) {
        xQueueSend(gTxFree, &idx, 0);
        gDroppedChunks.fetch_add(1);
        return false;
    }
    return true;
}

static void micTask(void* arg) {
    (void)arg;

#if FULL_DUPLEX
    const size_t frame = aecFrameSamples();
#else
    const size_t frame = MIC_CHUNK_SAMPLES;
#endif

    // Exactly MIC_CHUNK_SAMPLES: TX_SLOT_BYTES is sized for it
    const size_t flushAt = MIC_CHUNK_SAMPLES;

#if FULL_DUPLEX
    const size_t accumCap = flushAt + aecMaxOutputSamples();
    const size_t cleanCap = aecMaxOutputSamples();
#else
    const size_t accumCap = flushAt + frame;
    const size_t cleanCap = frame;
#endif

    int16_t* raw   = (int16_t*)heap_caps_malloc(frame * sizeof(int16_t), MALLOC_CAP_INTERNAL);
    int16_t* clean = (int16_t*)heap_caps_malloc(cleanCap * sizeof(int16_t), MALLOC_CAP_INTERNAL);
    int16_t* accum = (int16_t*)heap_caps_malloc(accumCap * sizeof(int16_t), MALLOC_CAP_INTERNAL);
    if (raw == nullptr || clean == nullptr || accum == nullptr) {
        Serial.println("[MIC] buffer allocation failed");
        vTaskDelete(NULL);
        return;
    }

    Serial.printf("[MIC] frame=%u samples, upload chunk=%u samples (%u ms), "
                  "encodes to ~%u of %u slot bytes\n",
                  (unsigned)frame, (unsigned)flushAt,
                  (unsigned)(flushAt * 1000 / MIC_SAMPLE_RATE),
                  (unsigned)(35 + 4 * ((flushAt * 2 + 2) / 3) + 38),
                  (unsigned)TX_SLOT_BYTES);

    size_t   accumN     = 0;
    uint32_t lastRmsLog = 0;
#if !FULL_DUPLEX
    uint8_t  lastState = CONV_BOOT;
#endif

    // "Mic RMS" on-screen caption state (see MIC_CAPTION_* above)
    uint8_t  capPrevConv    = CONV_BOOT;
    uint32_t capShowAt      = 0;       // first caption is due at this time
    uint32_t capArmedUntil  = 0;       // speech-level update armed until this time
    bool     capFirstShown  = false;
    bool     capSpeechShown = false;

    for (;;) {
        size_t got = 0;
        while (got < frame) {
            size_t n = audioInRead(raw + got, frame - got, 200);
            if (n == 0) {
                break;
            }
            got += n;
        }
        if (got < frame) {
            continue;
        }

#if FULL_DUPLEX
        AecStatus st;
        const size_t cleanN = aecProcess(raw, clean, &st);
        if (cleanN == 0) {
            continue;
        }
#else
        const size_t cleanN = frame;
        const uint8_t st = gConv.load();
        if (st != CONV_LISTENING) {
            lastState = st;
            accumN = 0;
            continue;
        }
        if (lastState != CONV_LISTENING) {
            audioInDrain();
            lastState = CONV_LISTENING;
            accumN = 0;
            continue;
        }
        memcpy(clean, raw, frame * sizeof(int16_t));
#endif

        // Asleep: keep the mic and AEC running, upload nothing
        if (sSleeping.load()) {
            accumN = 0;
            continue;
        }

        audioApplyGain(clean, cleanN, MIC_GAIN_FACTOR);

        // ---- on-screen "Mic RMS: <val>" (level of exactly what gets uploaded) ----
        {
            const uint32_t capNow  = millis();
            const uint8_t  capConv = gConv.load();
            if (capConv == CONV_LISTENING && capPrevConv != CONV_LISTENING) {
                capShowAt      = capNow + MIC_CAPTION_DELAY_MS;
                capArmedUntil  = capNow + MIC_CAPTION_ARM_MS;
                capFirstShown  = false;
                capSpeechShown = false;
            }
            capPrevConv = capConv;

            if (capConv == CONV_LISTENING && capArmedUntil != 0
                && (int32_t)(capArmedUntil - capNow) > 0) {
                const float capRms = audioRms(clean, cleanN);
                char cap[28];
                if (!capFirstShown) {
                    if ((int32_t)(capNow - capShowAt) >= 0) {
                        snprintf(cap, sizeof(cap), "Mic RMS: %d", (int)capRms);
                        tftStatus(cap, MIC_CAPTION_HOLD_MS);
                        capFirstShown = true;
                    }
                } else if (!capSpeechShown && capRms > MIC_CAPTION_SPEECH_RMS) {
                    snprintf(cap, sizeof(cap), "Mic RMS: %d", (int)capRms);
                    tftStatus(cap, MIC_CAPTION_HOLD_MS);
                    capSpeechShown = true;
                }
            }
        }

        memcpy(accum + accumN, clean, cleanN * sizeof(int16_t));
        accumN += cleanN;

#if LOG_MIC_LEVEL
        if (millis() - lastRmsLog > 2000) {
            lastRmsLog = millis();
#if FULL_DUPLEX
            Serial.printf("[MIC] rms=%.0f erle=%.1fdB %s%s\n",
                          audioRms(clean, cleanN), aecErleDb(),
                          st.playing ? "rio=speaking " : "",
                          st.gated ? "gate=shut" : (st.speech ? "gate=open speech" : "gate=open"));
#else
            Serial.printf("[MIC] rms=%.0f\n", audioRms(clean, cleanN));
#endif
        }
#else
        (void)lastRmsLog;
#endif

        while (accumN >= flushAt) {
#if FULL_DUPLEX && MIC_SKIP_GATED_UPLOAD
            const bool muted = st.playing && allZero(accum, flushAt);
            if (muted) {
                sMutedChunks.fetch_add(1);
            }
            if (!muted) {
                micFlush(accum, flushAt);
            }
#else
            micFlush(accum, flushAt);
#endif
            accumN -= flushAt;
            if (accumN > 0) {
                memmove(accum, accum + flushAt, accumN * sizeof(int16_t));
            }
        }
    }
}

// =============================================================================
// spkTask
// =============================================================================
#define SPK_CHUNK_SAMPLES 512

static void spkEndTurnIfDone() {
    if (gConv.load() != CONV_SPEAKING || !gTurnComplete.load()) {
        return;
    }

    uint8_t expect = CONV_SPEAKING;
#if FULL_DUPLEX
    if (gConv.compare_exchange_strong(expect, CONV_LISTENING)) {
        gTurnComplete.store(false);
        Serial.println("[STATE] listening");
        oledSetMode(OLED_MODE_LISTENING);
    }
#else
    if (gConv.compare_exchange_strong(expect, CONV_TAIL)) {
        audioOutWriteSilence(SPEAK_TAIL_MS);
        gTurnComplete.store(false);

        expect = CONV_TAIL;
        gConv.compare_exchange_strong(expect, CONV_LISTENING);
        Serial.println("[STATE] listening");
        oledSetMode(OLED_MODE_LISTENING);
    }
#endif
}

static void spkAmpIdleCheck(uint32_t lastWriteMs) {
    if (!audioOutAmpIsOn()) {
        return;
    }
    if (gConv.load() == CONV_SPEAKING || musicIsPlaying()) {
        return;
    }
    if (xStreamBufferIsEmpty(gPcmOut) != pdTRUE) {
        return;
    }
    if (millis() - lastWriteMs < AMP_MUTE_LINGER_MS) {
        return;
    }
    audioOutAmpSet(false);
}

static void spkTask(void* arg) {
    (void)arg;

    uint8_t* buf = (uint8_t*)heap_caps_malloc(SPK_CHUNK_SAMPLES * sizeof(int16_t),
                                              MALLOC_CAP_INTERNAL);
    if (buf == nullptr) {
        Serial.println("[SPK] chunk buffer allocation failed");
        vTaskDelete(NULL);
        return;
    }

    bool     haveOddByte = false;
    uint8_t  oddByte     = 0;
    bool     primed      = false;
    uint32_t primeStart  = 0;
    uint32_t lastWriteMs = 0;
    bool     refill      = false;   // ran dry mid-reply: resume on a smaller buffer

    for (;;) {
        if (gConv.load() != CONV_SPEAKING) {
            refill = false;
        }
        if (gFlushPlayback.exchange(false)) {
            refill = false;
            xStreamBufferReset(gPcmOut);
            haveOddByte = false;
            primed      = false;
            primeStart  = 0;
#if FULL_DUPLEX
            xSemaphoreTake(sSpkLock, portMAX_DELAY);
            aecFlushReference();
            xSemaphoreGive(sSpkLock);
#endif
        }

        // Interrupted or asleep: consume and discard incoming audio
        if (sSleeping.load() || sDropReply.load()) {
            const bool done = gTurnComplete.load();   // read before draining
            const size_t n = xStreamBufferReceive(gPcmOut, buf,
                                                  SPK_CHUNK_SAMPLES * sizeof(int16_t),
                                                  pdMS_TO_TICKS(20));
            haveOddByte = false;
            primed      = false;
            primeStart  = 0;
            if (n == 0) {
                if (done || gConv.load() != CONV_SPEAKING) {
                    sDropReply.store(false);
                }
                spkEndTurnIfDone();
                spkAmpIdleCheck(lastWriteMs);
            }
            continue;
        }

        if (!primed) {
            const size_t have = xStreamBufferBytesAvailable(gPcmOut);

            const size_t target = refill ? PLAYBACK_PREBUFFER_BYTES / 2
                                         : PLAYBACK_PREBUFFER_BYTES;
            if (have >= target) {
                primed = true;
            } else if (have > 0) {
                if (primeStart == 0) {
                    primeStart = millis();
                }
                if (gTurnComplete.load()
                    || millis() - primeStart >= PLAYBACK_PREBUFFER_MAX_WAIT_MS) {
                    primed = true;
                }
            } else {
                primeStart = 0;
            }

            if (!primed) {
                spkEndTurnIfDone();
                spkAmpIdleCheck(lastWriteMs);
                vTaskDelay(pdMS_TO_TICKS(have > 0 ? 5 : 20));
                continue;
            }
        }

        size_t off = 0;
        if (haveOddByte) {
            buf[0]      = oddByte;
            off         = 1;
            haveOddByte = false;
        }

        size_t got = xStreamBufferReceive(gPcmOut, buf + off,
                                          SPK_CHUNK_SAMPLES * sizeof(int16_t) - off,
                                          pdMS_TO_TICKS(
                                              gConv.load() == CONV_SPEAKING && !gTurnComplete.load()
                                                  ? 90 : 50));
        size_t total = got + off;

        if (total >= sizeof(int16_t)) {
            const size_t evenBytes = total & ~(size_t)1;
            const size_t want      = evenBytes / sizeof(int16_t);

            xSemaphoreTake(sSpkLock, portMAX_DELAY);
            audioOutAmpSet(true);
            lastWriteMs = millis();
#if FULL_DUPLEX
            aecPushReference((const int16_t*)buf, want);
#endif
            const size_t wrote = audioOutWriteMono((int16_t*)buf, want, 1000);
            xSemaphoreGive(sSpkLock);

            if (wrote < want) {
                static uint32_t lastShort = 0;
                if (millis() - lastShort > 5000) {
                    lastShort = millis();
                    Serial.printf("[SPK] short write: %u of %u samples reached I2S\n",
                                  (unsigned)wrote, (unsigned)want);
                }
                gUnderruns.fetch_add(1);
            }
            if (total != evenBytes) {
                oddByte     = buf[evenBytes];
                haveOddByte = true;
            }
            continue;
        }
        if (total == 1) {
            oddByte     = buf[0];
            haveOddByte = true;
        }

        primed     = false;
        primeStart = 0;
        if (!gTurnComplete.load() && gConv.load() == CONV_SPEAKING) {
            gUnderruns.fetch_add(1);
            refill = true;
        }

        spkEndTurnIfDone();
        spkAmpIdleCheck(lastWriteMs);
    }
}

// =============================================================================
// netTask: sole owner of the WebSocket
// =============================================================================
static void netTask(void* arg) {
    (void)arg;

    uint32_t backoff = 1000;

    for (;;) {
        if (!wifiIsConnected()) {
            vTaskDelay(pdMS_TO_TICKS(500));
            continue;
        }

        if (!geminiIsConnected()) {
            gConv.store(CONV_CONNECTING);
            gTurnComplete.store(false);
            gFlushPlayback.store(true);

            tftStatus("Connecting Live...", 0);
            if (geminiConnect()) {
                backoff = 1000;
                gConv.store(CONV_LISTENING);
                Serial.println("[STATE] listening — say something");
                oledSetMode(OLED_MODE_LISTENING);
                tftStatus("Listening", 3000);
            } else {
                gReconnects.fetch_add(1);
                tftStatus("Live failed, retrying", 3000);
                uint32_t jitter = backoff / 5;
                uint32_t wait   = backoff - jitter + (esp_random() % (2 * jitter + 1));
                Serial.printf("[NET] reconnect in %u ms\n", (unsigned)wait);
                vTaskDelay(pdMS_TO_TICKS(wait));
                backoff = (backoff * 2 > 30000) ? 30000 : backoff * 2;
                continue;
            }
        }

        uint8_t idx;
        while (xQueueReceive(gTxReady, &idx, 0) == pdTRUE) {
            const char* slot = (const char*)(gTxSlots + (size_t)idx * TX_SLOT_BYTES);
            bool ok = geminiSendRaw(slot, gTxSlotLen[idx]);
            xQueueSend(gTxFree, &idx, 0);
            if (!ok) {
                break;
            }
        }

        geminiPoll(gConv.load() == CONV_SPEAKING ? 5 : 20);
        geminiServicePendingToolCall();
        geminiPumpMusicNotices();
        geminiPumpNewsNotices();
        geminiPumpHolidayNotices();

        if (geminiShouldRecycle()
            && gConv.load() == CONV_LISTENING
            && xStreamBufferIsEmpty(gPcmOut) == pdTRUE) {
            Serial.println("[NET] recycling session");
            geminiDisconnect();
            gReconnects.fetch_add(1);
        }

        vTaskDelay(1);
    }
}

// =============================================================================
// setup / loop
// =============================================================================
void setup() {
    tftEarlyReset();   // must stay first

    Serial.begin(115200);
    uint32_t t0 = millis();
    while (!Serial && millis() - t0 < 3000) {
        delay(10);
    }
    delay(500);

    pinMode(STATUS_LED_PIN, OUTPUT);
    ledSet(false);

    audioOutAmpBegin();

    if (!oledBegin()) {
        Serial.println("[TFT] init failed — continuing without display");
    }

    pinMode(BUNDUQ_BOOT_BTN_PIN, INPUT_PULLUP);
    xTaskCreatePinnedToCore(buttonTask, "btn", 8192, NULL, 3, NULL, 1);

    Serial.println();
    Serial.println("=================================================");
    Serial.println(" RIO / Bunduq — Gemini Live voice assistant");
    Serial.println("=================================================");
    oledLog("RIO booting...");

    if (!psramFound() || ESP.getFreePsram() == 0) {
        halt("no PSRAM — set Tools > PSRAM to \"OPI PSRAM\"");
    }
    Serial.printf("[BOOT] PSRAM %u bytes free\n", (unsigned)ESP.getFreePsram());

    sSpkLock = xSemaphoreCreateMutex();
    if (sSpkLock == NULL) {
        halt("speaker mutex allocation failed");
    }

    if (!audioOutBegin()) {
        halt("speaker (I2S1) init failed — check BCLK/LRC/DIN wiring");
    }

#if BRINGUP_MODE == BRINGUP_TONE
    Serial.println("[BRINGUP] playing 440 Hz tone every 2 s");
    for (;;) {
        audioOutTestTone(440, 500);
        delay(1500);
    }
#endif

    if (!audioInBegin()) {
        halt("microphone (I2S0) init failed");
    }

#if BRINGUP_MODE == BRINGUP_MIC
    Serial.println("[BRINGUP] logging mic RMS — speak, and watch the numbers");
    {
        static int16_t buf[MIC_CHUNK_SAMPLES];
        for (;;) {
            size_t n = audioInRead(buf, MIC_CHUNK_SAMPLES, 500);
            if (n > 0) {
                audioApplyGain(buf, n, MIC_GAIN_FACTOR);
                Serial.printf("[BRINGUP] samples=%u rms=%.0f\n",
                              (unsigned)n, audioRms(buf, n));
            }
        }
    }
#endif

#if BRINGUP_MODE == BRINGUP_LOOPBACK
    Serial.println("[BRINGUP] mic -> speaker loopback (expect howling)");
    {
        static int16_t buf[MIC_CHUNK_SAMPLES];
        for (;;) {
            size_t n = audioInRead(buf, MIC_CHUNK_SAMPLES, 500);
            if (n > 0) {
                audioApplyGain(buf, n, MIC_GAIN_FACTOR);
                audioOutWriteMono(buf, n, 500);
            }
        }
    }
#endif

#if FULL_DUPLEX
    if (!aecBegin()) {
        halt("echo canceller init failed — full duplex cannot run without it");
    }
#endif

#if BRINGUP_MODE == BRINGUP_AEC
    Serial.println("[BRINGUP] AEC calibration — stay silent for about a minute.");
    {
        xTaskCreatePinnedToCore([](void*) {
            static int16_t noise[256];
            for (;;) {
                for (size_t i = 0; i < 256; i++) {
                    noise[i] = (int16_t)((esp_random() & 0x3FFF) - 0x2000);
                }
                aecPushReference(noise, 256);
                audioOutWriteMono(noise, 256, 1000);
            }
        }, "noise", 4096, NULL, 6, NULL, 1);

        const size_t frame = aecFrameSamples();
        int16_t* raw   = (int16_t*)heap_caps_malloc(frame * 2, MALLOC_CAP_INTERNAL);
        int16_t* clean = (int16_t*)heap_caps_malloc(frame * 2, MALLOC_CAP_INTERNAL);
        if (raw == nullptr || clean == nullptr) {
            halt("bring-up buffer allocation failed");
        }

        auto readFrame = [&](void) -> bool {
            size_t got = 0;
            while (got < frame) {
                size_t n = audioInRead(raw + got, frame - got, 200);
                if (n == 0) {
                    return false;
                }
                got += n;
            }
            return true;
        };

        const uint32_t SWEEP_MIN  = 0;
        const uint32_t SWEEP_MAX  = 600;
        const uint32_t SWEEP_STEP = 20;

        int   bestDelay = -1;
        float bestErle  = -1000.0f;

        Serial.println();
        Serial.println("   delay_ms   erle_dB   mic_rms   out_rms");
        Serial.println("   --------   -------   -------   -------");

        for (uint32_t d = SWEEP_MIN; d <= SWEEP_MAX; d += SWEEP_STEP) {
            aecSetRefDelayMs(d);
            aecResetErle();

            AecStatus st;
            for (int i = 0; i < 60 && readFrame(); i++) {
                aecProcess(raw, clean, &st);
            }

            float micAcc = 0, outAcc = 0;
            int   n      = 0;
            for (int i = 0; i < 30 && readFrame(); i++) {
                aecProcess(raw, clean, &st);
                micAcc += st.micRms;
                outAcc += st.outRms;
                n++;
            }
            if (n == 0) {
                continue;
            }

            const float erle = aecErleDb();
            Serial.printf("   %8u   %7.1f   %7.0f   %7.0f%s\n",
                          (unsigned)d, erle, micAcc / n, outAcc / n,
                          (erle > bestErle) ? "   <-- best so far" : "");
            if (erle > bestErle) {
                bestErle  = erle;
                bestDelay = (int)d;
            }
        }

        Serial.println();
        Serial.println("=================================================");
        Serial.printf ("  BEST: AEC_REF_DELAY_MS = %d   (erle %.1f dB)\n", bestDelay, bestErle);
        if (bestErle >= 20.0f) {
            Serial.println("  Healthy. Put that value in config.h, set BRINGUP_NONE.");
            Serial.println("  You may then raise VAD_START_SENSITIVITY to HIGH.");
        } else if (bestErle >= 10.0f) {
            Serial.println("  Marginal. Usable, but keep START_SENSITIVITY_LOW.");
            Serial.println("  Try AEC_MODE_FD_HIGH_PERF, or move the speaker off the mic.");
        } else {
            Serial.println("  TOO LOW — full duplex will not work with this.");
            Serial.println("  Decouple speaker and mic, drop the volume, or set FULL_DUPLEX 0.");
        }
        Serial.println("=================================================");
        for (;;) {
            delay(1000);
        }
    }
#endif

    if (!appStateBegin()) {
        halt("PSRAM buffer allocation failed — set Tools > PSRAM to \"OPI PSRAM\"");
    }

    // Wi-Fi. The TX cap (58 qdBm = 14.5 dBm) is hooked inside wifiBegin(): an
    // event handler is registered BEFORE the radio starts, and the cap is then
    // re-applied after WiFi.mode(), after WiFi.begin() and once connected.
    tftStatus("Connecting WiFi...", 0);
    const bool wifiOk = wifiBegin();
    capWifiTxPower();
    if (wifiOk) {
        tftStatus("WiFi OK", 0);
        delay(600);                       // long enough to read the caption
    } else {
        tftStatus("WiFi retrying...", 0);
    }

    timeSyncBegin();
    timeWaitSync(NTP_BOOT_WAIT_MS);

    if (!geminiBegin()) {
        halt("Gemini client init failed");
    }
    if (!musicBegin()) {
        Serial.println("[BOOT] music unavailable — songs will not play");
    }
    if (!newsBegin()) {
        Serial.println("[BOOT] news unavailable — lookups will not run");
    }
    if (!holidayBegin()) {
        Serial.println("[BOOT] holiday lookup unavailable");
    }

    xTaskCreatePinnedToCore(spkTask, "spk", 4096, NULL, 6, &hSpk, 1);
    xTaskCreatePinnedToCore(micTask, "mic", 6144, NULL, 5, &hMic, 1);
    xTaskCreatePinnedToCore(netTask, "net", 16384, NULL, 4, &hNet, 0);

    memLog("boot complete");
    Serial.println("[BOOT] tasks started");
    oledLog("tasks started");
}

void loop() {
    static uint32_t lastTelemetry = 0;

    wifiEnsure();
    capWifiTxPower();   // a driver restart resets the limit
    oledSetNet(wifiIsConnected());

    if (tftPomodoroTakeFinished()) {
        playChime();
    }

    const bool asleep = sSleeping.load();
    // Other tasks set eye modes too, so hold the sleep face
    if (asleep && oledGetMode() != OLED_MODE_SLEEP) {
        oledSetMode(OLED_MODE_SLEEP);
    }

    const uint8_t st = gConv.load();
    ledSet(!asleep && (st == CONV_LISTENING || st == CONV_SPEAKING));

    if (LOG_TELEMETRY && millis() - lastTelemetry > 10000) {
        lastTelemetry = millis();
        Serial.printf(
#if FULL_DUPLEX
            "[STAT] %-10s erle=%.0fdB gated=%u wifi=%s rssi=%ddBm heap=%u/%u min=%u psram=%u "
            "| stack mic=%u spk=%u net=%u | drops=%u under=%u ovf=%u recon=%u muted=%u amp=%s\n",
            convStateName(st),
            aecErleDb(),
            (unsigned)aecGatedFrames(),
#else
            "[STAT] %-10s wifi=%s rssi=%ddBm heap=%u/%u min=%u psram=%u | stack mic=%u spk=%u net=%u "
            "| drops=%u under=%u ovf=%u recon=%u amp=%s\n",
            convStateName(st),
#endif
            wifiIsConnected() ? "up" : "DOWN",
            wifiRssi(),
            (unsigned)ESP.getFreeHeap(),
            (unsigned)memLargestInternal(),
            (unsigned)ESP.getMinFreeHeap(),
            (unsigned)ESP.getFreePsram(),
            hMic ? (unsigned)uxTaskGetStackHighWaterMark(hMic) : 0u,
            hSpk ? (unsigned)uxTaskGetStackHighWaterMark(hSpk) : 0u,
            hNet ? (unsigned)uxTaskGetStackHighWaterMark(hNet) : 0u,
            (unsigned)gDroppedChunks.load(),
            (unsigned)gUnderruns.load(),
            (unsigned)gOverflows.load(),
            (unsigned)gReconnects.load()
#if FULL_DUPLEX
            , (unsigned)sMutedChunks.load()
#endif
            , audioOutAmpIsOn() ? "on" : "off"
            );

        // Heartbeat goes to Serial only: oledLog() would switch the TFT away
        // from the eyes to the text-log screen.
        Serial.printf("[HB] %s %s %ddBm h=%uK\n",
                      convStateName(st),
                      wifiIsConnected() ? "wifi" : "NOWIFI",
                      wifiRssi(),
                      (unsigned)(ESP.getFreeHeap() / 1024));
    }

    delay(200);
}
