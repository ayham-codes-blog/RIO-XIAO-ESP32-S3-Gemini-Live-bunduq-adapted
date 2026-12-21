#ifndef BUNDUQ_CONFIG_H
#define BUNDUQ_CONFIG_H

// =============================================================================
// Bunduq (بندق) hardware + safety overrides for the RIO engine.
//
// Included as the LAST line inside config.h (just before its #endif), so every
// #undef/#define below wins over the XIAO values above it. RIO's own tunings
// (AEC, VAD, buffers, tools) stay exactly as they were.
//
// Board: ESP32-S3 N16R8   INMP441 mic   MAX98357A amp   ST7789 320x240 TFT
// =============================================================================

// -----------------------------------------------------------------------------
// Microphone: INMP441, I2S standard RX on I2S_NUM_0 (L/R pin = GND -> LEFT slot)
// -----------------------------------------------------------------------------
#undef  I2S_MIC_CLK_PIN
#undef  I2S_MIC_DATA_PIN
#define I2S_MIC_WS_PIN       4    // INMP441 WS
#define I2S_MIC_CLK_PIN      8    // INMP441 SCK  (kept under RIO's old name)
#define I2S_MIC_DATA_PIN     14   // INMP441 SD   (kept under RIO's old name)

// INMP441 delivers 24-bit data MSB-aligned in a 32-bit slot. Samples are
// shifted right by this much to reach 16 bit. 16 = plain truncation; 15 gives
// +6 dB. MIC_GAIN_FACTOR (2.0 in RIO) is applied on top of this in micTask.
// Tune with BRINGUP_MIC: quiet-room rms should be low (tens), speech in the
// hundreds to a few thousand. Too hot -> raise this number by 1.
#define MIC_I2S_SHIFT        15

// 1 = remove the INMP441's small DC offset (one-pole high-pass, ~20 Hz).
#define MIC_DC_BLOCK         1

// 0 = left slot (L/R pin on GND, as wired). Set to 1 only if rms stays at 0.
#define BUNDUQ_MIC_SLOT_RIGHT 0

// -----------------------------------------------------------------------------
// Speaker: MAX98357A, I2S standard TX on I2S_NUM_1
// -----------------------------------------------------------------------------
#undef  I2S_SPK_BCLK_PIN
#undef  I2S_SPK_LRC_PIN
#undef  I2S_SPK_DIN_PIN
#define I2S_SPK_BCLK_PIN     41
#define I2S_SPK_LRC_PIN      42
#define I2S_SPK_DIN_PIN      40

// SD is wired straight to 3V3, so there is no GPIO mute. At >1.4 V the part
// plays the LEFT channel only; audioOutWriteMono() writes the same sample to
// both slots, so level is unchanged.
#undef  AMP_MUTE_ENABLE
#undef  AMP_SD_PIN
#define AMP_MUTE_ENABLE      0
#define AMP_SD_PIN           -1   // unused while AMP_MUTE_ENABLE is 0

// Software volume cap so 3.3 V never dips. Applied in audio_out.cpp AFTER the
// AEC reference is taken, so the canceller sees the uncapped signal and its
// adaptive filter absorbs the gain difference.
#define SPK_VOLUME_PERCENT   65

// -----------------------------------------------------------------------------
// Power safety
// -----------------------------------------------------------------------------
// esp_wifi_set_max_tx_power() unit is 0.25 dBm: 58 = 14.5 dBm.
#define BUNDUQ_WIFI_TX_QDBM  58

// -----------------------------------------------------------------------------
// Model: live gateway only. gemini-live-duplex-1 / gemini-4-live reject
// BidiGenerateContent (closed 1007).
// -----------------------------------------------------------------------------
#undef  GEMINI_MODEL
#define GEMINI_MODEL         "models/gemini-live-1"

// -----------------------------------------------------------------------------
// No camera attached: camera.cpp becomes a stub in a later step.
// -----------------------------------------------------------------------------
#define BUNDUQ_CAMERA_ENABLED 0

// -----------------------------------------------------------------------------
// BOOT button (GPIO 0) and the screen's hardware reset line (GPIO 3)
// -----------------------------------------------------------------------------
#define BUNDUQ_BOOT_BTN_PIN        0
#define BUNDUQ_HOLD_RESTART_MS     5000   // long hold -> pulse GPIO 3 + esp_restart()
#define BUNDUQ_RESET_PULSE_LOW_MS  50
#define BUNDUQ_RESET_PULSE_HIGH_MS 150

// -----------------------------------------------------------------------------
// ST7789 320x240 landscape, SPI mode 0, BGR, CS tied to GND (used from step 2)
// -----------------------------------------------------------------------------
#define BUNDUQ_TFT_W          320
#define BUNDUQ_TFT_H          240
#define BUNDUQ_TFT_MOSI       12
#define BUNDUQ_TFT_SCLK       48
#define BUNDUQ_TFT_DC         47
#define BUNDUQ_TFT_RST        3
#define BUNDUQ_TFT_BL         39
#define BUNDUQ_TFT_CS         -1      // wired to GND
#define BUNDUQ_TFT_SPI_HZ     40000000
#define BUNDUQ_BACKLIGHT_PERCENT 65
#define BUNDUQ_EYE_COLOR_RGB  0x3DB8FF   // sky blue #3DB8FF

#endif  // BUNDUQ_CONFIG_H
