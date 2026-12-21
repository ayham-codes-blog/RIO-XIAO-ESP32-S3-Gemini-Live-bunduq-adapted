#include "audio_in.h"
#include "config.h"
#include <math.h>

// INMP441 on I2S_NUM_0, standard (Philips) RX, 32-bit slots, mono.
// Public API is identical to the PDM version, so micTask, aec.cpp and the
// bring-up modes need no changes.

static i2s_chan_handle_t rx_chan = NULL;

// 32-bit staging area for the DMA read. File-static: audioInRead() is only
// called from one task at a time (micTask, or the bring-up loop).
#define RX_STAGE_SAMPLES 256
static int32_t rxStage[RX_STAGE_SAMPLES];

#if MIC_DC_BLOCK
static int32_t dcPrevIn  = 0;
static int32_t dcPrevOut = 0;
#endif

// raw 32-bit I2S word -> clipped int16, with optional DC removal.
static inline int16_t convertSample(int32_t raw) {
    int32_t v = raw >> MIC_I2S_SHIFT;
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
    // 6 * 256 = 1536 frames = 96 ms @ 16 kHz. Same duration as the PDM build
    // (one 32-bit mono frame is 4 bytes), so AEC_REF_DELAY_MS stays in the
    // same range — but still re-measure with BRINGUP_AEC on this hardware.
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
                                                        I2S_SLOT_MODE_MONO),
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
    // L/R pin on GND -> the mic transmits in the LEFT slot.
    std_cfg.slot_cfg.slot_mask = BUNDUQ_MIC_SLOT_RIGHT ? I2S_STD_SLOT_RIGHT
                                                       : I2S_STD_SLOT_LEFT;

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

    Serial.printf("[MIC] I2S0 INMP441 STD RX live @ %d Hz, %s slot, shift %d "
                  "(SCK=%d WS=%d SD=%d, %u bytes in test read)\n",
                  MIC_SAMPLE_RATE, BUNDUQ_MIC_SLOT_RIGHT ? "right" : "left",
                  MIC_I2S_SHIFT, I2S_MIC_CLK_PIN, I2S_MIC_WS_PIN, I2S_MIC_DATA_PIN,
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
        size_t want = maxSamples - total;
        if (want > RX_STAGE_SAMPLES) {
            want = RX_STAGE_SAMPLES;
        }

        uint32_t elapsed = millis() - start;
        uint32_t remain  = (elapsed >= timeoutMs) ? 0 : (timeoutMs - elapsed);
        if (remain == 0 && total > 0) {
            break;
        }

        size_t bytesRead = 0;
        esp_err_t err = i2s_channel_read(rx_chan, rxStage, want * sizeof(int32_t),
                                         &bytesRead, pdMS_TO_TICKS(remain));
        if (err != ESP_OK && err != ESP_ERR_TIMEOUT) {
            Serial.printf("[MIC] read failed: 0x%X\n", err);
            return total;
        }

        size_t got = bytesRead / sizeof(int32_t);
        for (size_t i = 0; i < got; i++) {
            dst[total + i] = convertSample(rxStage[i]);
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
