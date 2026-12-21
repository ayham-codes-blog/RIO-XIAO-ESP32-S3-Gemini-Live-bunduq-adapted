#include "audio_in.h"
#include "config.h"
#include <math.h>

// INMP441 on I2S_NUM_0, standard (Philips) RX, 32-bit slots, STEREO capture.
// Both the Left and Right slots are read and summed, so speech is picked up
// no matter how the mic's L/R pin is wired (the unused slot reads ~0).
// Public API is identical to the PDM version, so micTask, aec.cpp and the
// bring-up modes need no changes: audioInRead() still returns MONO samples.

static i2s_chan_handle_t rx_chan = NULL;

// Per-slot right shift applied to each 32-bit word before summing L + R.
//
// The INMP441 sends a 24-bit sample left-justified in the 32-bit slot, so a
// plain 16-bit conversion would be >> 16. A SMALLER shift is LOUDER:
//   >> 14 = +0 dB (previous value, too quiet for normal room speech)
//   >> 12 = +12 dB
//   >> 11 = +18 dB
// convertFrame() clips to int16, so a loud close-talker cannot wrap around.
//
// Forced here (#undef) so a stale MIC_STEREO_SHIFT in config.h cannot silently
// win; the boot log line "[MIC] ... shift N" shows the value actually in use.
#undef MIC_STEREO_SHIFT
#define MIC_STEREO_SHIFT 12

// 32-bit staging area for the DMA read, interleaved L,R,L,R,...
// File-static: audioInRead() is only called from one task at a time
// (micTask, or the bring-up loop).
#define RX_STAGE_SAMPLES 256                      // int32 words
#define RX_STAGE_FRAMES  (RX_STAGE_SAMPLES / 2)   // stereo frames
static int32_t rxStage[RX_STAGE_SAMPLES];

#if MIC_DC_BLOCK
static int32_t dcPrevIn  = 0;
static int32_t dcPrevOut = 0;
#endif

// one stereo frame -> clipped int16 mono sample, with optional DC removal.
static inline int16_t convertFrame(int32_t L, int32_t R) {
    int32_t v = (int32_t)(L >> MIC_STEREO_SHIFT) + (int32_t)(R >> MIC_STEREO_SHIFT);
#if MIC_DC_BLOCK
    // y[n] = x[n] - x[n-1] + (1 - 1/128) * y[n-1]
    int32_t y = v - dcPrevIn + dcPrevOut - (dcPrevOut >> 7);
    dcPrevIn  = v;
    dcPrevOut = y;
    v = y;
#endif
    if (v > 32767)       v = 32767;
    else if (v < -32768) v = -32768;
    return (int16_t)v;
}

bool audioInBegin() {
    if (rx_chan != NULL) {
        return true;
    }

    // I2S_NUM_0 for the mic, I2S_NUM_1 for the speaker (same split as RIO).
    i2s_chan_config_t chan_cfg = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_0, I2S_ROLE_MASTER);
    chan_cfg.auto_clear   = true;
    // 6 * 256 = 1536 frames = 96 ms @ 16 kHz. A stereo frame is 8 bytes, so the
    // DMA buffer is twice the bytes of the mono build but the same duration,
    // and AEC_REF_DELAY_MS stays in the same range — but still re-measure with
    // BRINGUP_AEC on this hardware.
    chan_cfg.dma_desc_num  = 6;
    chan_cfg.dma_frame_num = 256;

    // i2s_new_channel(cfg, tx_handle, rx_handle) — RX is the THIRD argument.
    esp_err_t err = i2s_new_channel(&chan_cfg, NULL, &rx_chan);
    if (err != ESP_OK) {
        Serial.printf("[MIC] i2s_new_channel failed: 0x%X\n", err);
        rx_chan = NULL;
        return false;
    }

    i2s_std_config_t std_cfg = {
        .clk_cfg  = I2S_STD_CLK_DEFAULT_CONFIG(MIC_SAMPLE_RATE),
        .slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_32BIT,
                                                        I2S_SLOT_MODE_STEREO),
        .gpio_cfg = {
            .mclk = I2S_GPIO_UNUSED,              // INMP441 needs no MCLK
            .bclk = (gpio_num_t)I2S_MIC_CLK_PIN,  // SCK
            .ws   = (gpio_num_t)I2S_MIC_WS_PIN,   // WS
            .dout = I2S_GPIO_UNUSED,
            .din  = (gpio_num_t)I2S_MIC_DATA_PIN, // SD
            .invert_flags = {
                .mclk_inv = false,
                .bclk_inv = false,
                .ws_inv   = false,
            },
        },
    };
    // Stereo: read BOTH slots, whichever one the mic transmits in.
    std_cfg.slot_cfg.slot_mask = I2S_STD_SLOT_BOTH;

    err = i2s_channel_init_std_mode(rx_chan, &std_cfg);
    if (err != ESP_OK) {
        Serial.printf("[MIC] i2s_channel_init_std_mode failed: 0x%X\n", err);
        i2s_del_channel(rx_chan);
        rx_chan = NULL;
        return false;
    }

    err = i2s_channel_enable(rx_chan);
    if (err != ESP_OK) {
        Serial.printf("[MIC] i2s_channel_enable failed: 0x%X\n", err);
        i2s_del_channel(rx_chan);
        rx_chan = NULL;
        return false;
    }

    delay(200);   // INMP441 needs ~85 ms after the clock starts

    // Sanity check: prove DMA is actually delivering before we build on top of it.
    int32_t testBuf[64] = {0};
    size_t testBytes = 0;
    err = i2s_channel_read(rx_chan, testBuf, sizeof(testBuf), &testBytes, pdMS_TO_TICKS(500));
    if (err != ESP_OK || testBytes == 0) {
        Serial.printf("[MIC] post-init read failed (err=0x%X, bytes=%u). Check GPIO %d/%d/%d.\n",
                      err, (unsigned)testBytes,
                      I2S_MIC_CLK_PIN, I2S_MIC_WS_PIN, I2S_MIC_DATA_PIN);
        i2s_channel_disable(rx_chan);
        i2s_del_channel(rx_chan);
        rx_chan = NULL;
        return false;
    }

    Serial.printf("[MIC] I2S0 INMP441 STD RX live @ %d Hz, stereo L+R sum, shift %d "
                  "(SCK=%d WS=%d SD=%d, %u bytes in test read)\n",
                  MIC_SAMPLE_RATE, MIC_STEREO_SHIFT,
                  I2S_MIC_CLK_PIN, I2S_MIC_WS_PIN, I2S_MIC_DATA_PIN,
                  (unsigned)testBytes);
    return true;
}

size_t audioInRead(int16_t* dst, size_t maxSamples, uint32_t timeoutMs) {
    if (dst == nullptr || maxSamples == 0 || rx_chan == NULL) {
        return 0;
    }

    size_t total = 0;
    const uint32_t start = millis();

    while (total < maxSamples) {
        // Work in stereo frames (one frame = one L word + one R word).
        size_t want = maxSamples - total;
        if (want > RX_STAGE_FRAMES) {
            want = RX_STAGE_FRAMES;
        }

        uint32_t elapsed = millis() - start;
        uint32_t remain  = (elapsed >= timeoutMs) ? 0 : (timeoutMs - elapsed);
        if (remain == 0 && total > 0) {
            break;
        }

        size_t bytesRead = 0;
        esp_err_t err = i2s_channel_read(rx_chan, rxStage, want * 2 * sizeof(int32_t),
                                         &bytesRead, pdMS_TO_TICKS(remain));
        if (err != ESP_OK && err != ESP_ERR_TIMEOUT) {
            Serial.printf("[MIC] read failed: 0x%X\n", err);
            return total;
        }

        size_t got = bytesRead / (2 * sizeof(int32_t));   // frames
        for (size_t i = 0; i < got; i++) {
            dst[total + i] = convertFrame(rxStage[2 * i], rxStage[2 * i + 1]);
        }
        total += got;

        if (err == ESP_ERR_TIMEOUT || got < want) {
            break;   // short read: timed out, hand back what we have
        }
    }

    return total;
}

void audioInDrain() {
    if (rx_chan == NULL) {
        return;
    }

    int32_t scratch[128];
    size_t bytesRead = 0;
    // Zero timeout: pull only what is already buffered, then stop.
    while (i2s_channel_read(rx_chan, scratch, sizeof(scratch), &bytesRead, 0) == ESP_OK
           && bytesRead > 0) {
        bytesRead = 0;
    }
#if MIC_DC_BLOCK
    dcPrevIn  = 0;
    dcPrevOut = 0;
#endif
}

void audioApplyGain(int16_t* buf, size_t sampleCount, float gain) {
    if (buf == nullptr || gain == 1.0f) {
        return;
    }

    for (size_t i = 0; i < sampleCount; i++) {
        int32_t v = (int32_t)((float)buf[i] * gain);
        if (v > 32767)       v = 32767;
        else if (v < -32768) v = -32768;
        buf[i] = (int16_t)v;
    }
}

float audioRms(const int16_t* buf, size_t sampleCount) {
    if (buf == nullptr || sampleCount == 0) {
        return 0.0f;
    }

    double acc = 0.0;
    for (size_t i = 0; i < sampleCount; i++) {
        double s = (double)buf[i];
        acc += s * s;
    }
    return (float)sqrt(acc / (double)sampleCount);
}

void audioInEnd() {
    if (rx_chan != NULL) {
        i2s_channel_disable(rx_chan);
        i2s_del_channel(rx_chan);
        rx_chan = NULL;
    }
}
