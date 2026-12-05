/*
 * ESP32-C3 + MAX98357A sine-wave test
 *
 * Minimal, self-contained audio bring-up firmware: no Wi-Fi, no decoder,
 * no PSRAM. It just clocks I2S at 48 kHz and plays a 440 Hz tone, so any
 * problem you hear/see is wiring, power, or amp configuration.
 *
 * Wiring (same pins as the radio build):
 *   ESP32-C3 GPIO5 -> MAX98357A BCLK
 *   ESP32-C3 GPIO4 -> MAX98357A LRC (WS)
 *   ESP32-C3 GPIO3 -> MAX98357A DIN
 *   ESP32-C3 5V    -> MAX98357A VIN
 *   ESP32-C3 GND   -> MAX98357A GND
 *
 * SD floating = (L+R)/2 mono. GAIN -> VIN = 3 dB, floating = 9 dB,
 * GAIN -> GND = 15 dB.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <math.h>
#include <stdint.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "driver/gpio.h"
#include "driver/i2s_std.h"
#include "esp_err.h"
#include "esp_log.h"

/* ---- change these if your wiring differs ---- */
#define I2S_BCLK_GPIO   GPIO_NUM_5
#define I2S_LRC_GPIO    GPIO_NUM_4
#define I2S_DIN_GPIO    GPIO_NUM_3

#define SAMPLE_RATE     48000
#define SINE_FREQ_HZ    440
#define SINE_AMPLITUDE  0.1f    /* 0.0 .. 1.0; keep this low!       */
#define CHUNK_FRAMES    512     /* stereo frames per I2S write        */

static const char *TAG = "sine";
static i2s_chan_handle_t s_tx;

/* The ESP32-C3 has no FPU, so calling sin() per sample is far too slow
 * to keep 48 kHz fed. Precompute one cycle once, then run the audio loop
 * with integer phase + linear interpolation. */
#define SINE_TABLE_BITS 11
#define SINE_TABLE_SIZE (1u << SINE_TABLE_BITS)
static int16_t s_sine_table[SINE_TABLE_SIZE];

static void sine_table_init(void)
{
    for (uint32_t i = 0; i < SINE_TABLE_SIZE; i++) {
        double a = 2.0 * M_PI * (double)i / (double)SINE_TABLE_SIZE;
        s_sine_table[i] = (int16_t)lrint((double)SINE_AMPLITUDE * 32767.0 * sin(a));
    }
}

static void i2s_init(void)
{
    i2s_chan_config_t chan_cfg = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_0, I2S_ROLE_MASTER);
    chan_cfg.auto_clear = true; /* write zeros instead of stale DMA data */
    ESP_ERROR_CHECK(i2s_new_channel(&chan_cfg, &s_tx, NULL));

    const i2s_std_config_t std_cfg = {
        .clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(SAMPLE_RATE),
        .slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_16BIT,
                                                        I2S_SLOT_MODE_STEREO),
        .gpio_cfg = {
            .mclk = I2S_GPIO_UNUSED,
            .bclk = I2S_BCLK_GPIO,
            .ws = I2S_LRC_GPIO,
            .dout = I2S_DIN_GPIO,
            .din = I2S_GPIO_UNUSED,
            .invert_flags = {
                .mclk_inv = false,
                .bclk_inv = false,
                .ws_inv = false,
            },
        },
    };
    ESP_ERROR_CHECK(i2s_channel_init_std_mode(s_tx, &std_cfg));
    ESP_ERROR_CHECK(i2s_channel_enable(s_tx));
}

void app_main(void)
{
    sine_table_init();
    i2s_init();

    ESP_LOGI(TAG, "ESP32-C3 sine test: %d Hz, %.0f%% amplitude",
             SINE_FREQ_HZ, SINE_AMPLITUDE * 100.0f);
    ESP_LOGI(TAG, "I2S %d Hz, BCLK=GPIO%d LRC=GPIO%d DIN=GPIO%d",
             SAMPLE_RATE, (int)I2S_BCLK_GPIO, (int)I2S_LRC_GPIO, (int)I2S_DIN_GPIO);

    /* Interleaved stereo: both slots carry the same tone, so it plays
     * whether the amp's SD pin selects left, right, or mono. */
    static int16_t samples[CHUNK_FRAMES * 2];
    /* 32-bit phase: one full cycle = 2^32. */
    const uint32_t step = (uint32_t)(((uint64_t)SINE_FREQ_HZ << 32) / SAMPLE_RATE);
    uint32_t phase = 0;
    uint32_t chunks = 0;

    while (true) {
        for (int i = 0; i < CHUNK_FRAMES; i++) {
            uint32_t idx = phase >> (32 - SINE_TABLE_BITS);
            uint32_t frac = (phase >> (32 - SINE_TABLE_BITS - 12)) & 0xFFF;
            int32_t s0 = s_sine_table[idx];
            int32_t s1 = s_sine_table[(idx + 1) & (SINE_TABLE_SIZE - 1)];
            int16_t v = (int16_t)(s0 + (((s1 - s0) * (int32_t)frac) >> 12));
            samples[2 * i] = v;
            samples[2 * i + 1] = v;
            phase += step;
        }

        size_t written = 0;
        esp_err_t err = i2s_channel_write(s_tx, samples, sizeof(samples),
                                          &written, pdMS_TO_TICKS(1000));
        if (err != ESP_OK || written != sizeof(samples)) {
            ESP_LOGW(TAG, "i2s write: err=%s written=%u/%u",
                     esp_err_to_name(err), (unsigned)written, (unsigned)sizeof(samples));
            vTaskDelay(pdMS_TO_TICKS(100));
        } else {
            /* Yield so the idle task can feed the task watchdog. The I2S
             * write blocks once the DMA is full, so this does not change
             * the audio pacing. */
            vTaskDelay(pdMS_TO_TICKS(1));
        }

        if (++chunks % 200 == 0) {
            ESP_LOGI(TAG, "tone running (%.1f s)",
                     (float)chunks * CHUNK_FRAMES / (float)SAMPLE_RATE);
        }
    }
}
