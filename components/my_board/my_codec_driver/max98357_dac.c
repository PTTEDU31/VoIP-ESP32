/*
 * ESPRESSIF MIT License
 *
 * Copyright (c) 2020 <ESPRESSIF SYSTEMS (SHANGHAI) CO., LTD>
 *
 * Permission is hereby granted for use on all ESPRESSIF SYSTEMS products, in which case,
 * it is free of charge, to any person obtaining a copy of this software and associated
 * documentation files (the "Software"), to deal in the Software without restriction, including
 * without limitation the rights to use, copy, modify, merge, publish, distribute, sublicense,
 * and/or sell copies of the Software, and to permit persons to whom the Software is furnished
 * to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in all copies or
 * substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY, FITNESS
 * FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE AUTHORS OR
 * COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER LIABILITY, WHETHER
 * IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM, OUT OF OR IN
 * CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE SOFTWARE.
 *
 */

#include <string.h>
#include "esp_log.h"
#include "driver/i2c.h"
#include "driver/gpio.h"
#include "board.h"

#include "max98357_dac.h"

static const char *TAG = "MAX98357_DAC";

/**
 * @brief Convert audio_hal_iface_samples_t enum to actual sample rate in Hz
 */
static int audio_hal_samples_to_hz(audio_hal_iface_samples_t samples)
{
    switch (samples) {
        case AUDIO_HAL_08K_SAMPLES:  return 8000;
        case AUDIO_HAL_11K_SAMPLES:  return 11025;
        case AUDIO_HAL_16K_SAMPLES:  return 16000;
        case AUDIO_HAL_22K_SAMPLES:  return 22050;
        case AUDIO_HAL_24K_SAMPLES:  return 24000;
        case AUDIO_HAL_32K_SAMPLES:  return 32000;
        case AUDIO_HAL_44K_SAMPLES:  return 44100;
        case AUDIO_HAL_48K_SAMPLES:  return 48000;
        default:                     return 0;
    }
}

static bool codec_init_flag = false;
static bool codec_mute_flag = false;
static int codec_volume = 80; // Default volume 80%

audio_hal_func_t AUDIO_CODEC_MAX98357_DAC_DEFAULT_HANDLE = {
    .audio_codec_initialize = max98357_dac_init,
    .audio_codec_deinitialize = max98357_dac_deinit,
    .audio_codec_ctrl = max98357_dac_ctrl_state,
    .audio_codec_config_iface = max98357_dac_config_i2s,
    .audio_codec_set_mute = max98357_dac_set_voice_mute,
    .audio_codec_set_volume = max98357_dac_set_voice_volume,
    .audio_codec_get_volume = max98357_dac_get_voice_volume,
};

bool max98357_dac_initialized(void)
{
    return codec_init_flag;
}

esp_err_t max98357_dac_init(audio_hal_codec_config_t *cfg)
{
    ESP_LOGI(TAG, "MAX98357 DAC initializing...");
    
    if (codec_init_flag) {
        ESP_LOGW(TAG, "MAX98357 DAC already initialized");
        return ESP_OK;
    }

    // MAX98357 doesn't require I2C configuration
    // It's controlled purely through I2S interface
    // The SD_MODE pin (if connected) can be used for shutdown control
    
    ESP_LOGI(TAG, "MAX98357 DAC configuration:");
    ESP_LOGI(TAG, "  - Sample Rate: %d Hz", MAX98357_SAMPLE_RATE);
    ESP_LOGI(TAG, "  - Bits per Sample: %d", MAX98357_BITS_PER_SAMPLE);
    ESP_LOGI(TAG, "  - Channels: %d (Mono)", MAX98357_CHANNELS);
    ESP_LOGI(TAG, "  - I2S WS Pin: %d", BOARD_I2S_WS);
    ESP_LOGI(TAG, "  - I2S BCK Pin: %d", BOARD_I2S_BCK);
    ESP_LOGI(TAG, "  - I2S DOUT Pin: %d", BOARD_I2S_DOUT);

    codec_init_flag = true;
    codec_mute_flag = false;
    codec_volume = 80;

    ESP_LOGI(TAG, "MAX98357 DAC initialized successfully");
    return ESP_OK;
}

esp_err_t max98357_dac_deinit(void)
{
    ESP_LOGI(TAG, "MAX98357 DAC deinitializing...");
    
    if (!codec_init_flag) {
        ESP_LOGW(TAG, "MAX98357 DAC not initialized");
        return ESP_OK;
    }

    codec_init_flag = false;
    codec_mute_flag = false;
    codec_volume = 0;

    ESP_LOGI(TAG, "MAX98357 DAC deinitialized");
    return ESP_OK;
}

esp_err_t max98357_dac_ctrl_state(audio_hal_codec_mode_t mode, audio_hal_ctrl_t ctrl_state)
{
    ESP_LOGD(TAG, "MAX98357 DAC ctrl_state: mode=%d, state=%d", mode, ctrl_state);
    
    // MAX98357 is always ready when I2S is running
    // No specific control needed for start/stop
    
    return ESP_OK;
}

esp_err_t max98357_dac_config_i2s(audio_hal_codec_mode_t mode, audio_hal_codec_i2s_iface_t *iface)
{
    ESP_LOGI(TAG, "MAX98357 DAC I2S config");
    
    if (!codec_init_flag) {
        ESP_LOGE(TAG, "MAX98357 DAC not initialized");
        return ESP_FAIL;
    }

    if (iface == NULL) {
        ESP_LOGE(TAG, "Invalid I2S interface config");
        return ESP_FAIL;
    }

    // Log the I2S configuration
    ESP_LOGI(TAG, "I2S Configuration:");
    ESP_LOGI(TAG, "  - Mode: %s", mode == AUDIO_HAL_CODEC_MODE_DECODE ? "DECODE (DAC)" : "ENCODE (ADC)");
    ESP_LOGI(TAG, "  - Sample Rate: %d Hz", audio_hal_samples_to_hz(iface->samples));
    ESP_LOGI(TAG, "  - Bits: %d", iface->bits);
    ESP_LOGI(TAG, "  - Format: %d", iface->fmt);

    // MAX98357 accepts standard I2S format
    // Recommended: 16-bit, 16kHz, Mono (as per specification)
    
    if (mode != AUDIO_HAL_CODEC_MODE_DECODE) {
        ESP_LOGW(TAG, "MAX98357 is a DAC only, decode mode expected");
    }

    return ESP_OK;
}

esp_err_t max98357_dac_set_voice_mute(bool mute)
{
    ESP_LOGI(TAG, "MAX98357 DAC mute: %s", mute ? "ON" : "OFF");
    
    if (!codec_init_flag) {
        ESP_LOGE(TAG, "MAX98357 DAC not initialized");
        return ESP_FAIL;
    }

    codec_mute_flag = mute;

    // Software mute implementation:
    // Option 1: Stop I2S transmission
    // Option 2: Send zero samples
    // Option 3: Use SD_MODE pin if connected (pull low to shutdown)
    
    // For MAX98357, muting is typically handled by:
    // - Stopping I2S clock (puts chip in shutdown)
    // - Or sending zero samples through I2S

    return ESP_OK;
}

esp_err_t max98357_dac_set_voice_volume(int volume)
{
    if (!codec_init_flag) {
        ESP_LOGE(TAG, "MAX98357 DAC not initialized");
        return ESP_FAIL;
    }

    if (volume < 0) {
        volume = 0;
    } else if (volume > 100) {
        volume = 100;
    }

    codec_volume = volume;
    
    ESP_LOGI(TAG, "MAX98357 DAC volume set to: %d%%", volume);

    // MAX98357 doesn't have hardware volume control via I2C
    // Volume must be controlled in software by:
    // 1. Scaling PCM samples before sending to I2S
    // 2. Using ESP32's I2S DAC volume control if available
    // 3. Adjusting gain in audio processing pipeline
    
    // Note: Actual volume scaling should be implemented in the audio pipeline
    // This function just stores the volume setting

    return ESP_OK;
}

esp_err_t max98357_dac_get_voice_volume(int *volume)
{
    if (!codec_init_flag) {
        ESP_LOGE(TAG, "MAX98357 DAC not initialized");
        return ESP_FAIL;
    }

    if (volume == NULL) {
        ESP_LOGE(TAG, "Invalid volume pointer");
        return ESP_FAIL;
    }

    *volume = codec_volume;
    
    ESP_LOGD(TAG, "MAX98357 DAC volume get: %d%%", codec_volume);

    return ESP_OK;
}
