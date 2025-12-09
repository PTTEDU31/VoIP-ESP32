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

#ifndef __MAX98357_DAC_H__
#define __MAX98357_DAC_H__

#include "audio_hal.h"

#ifdef __cplusplus
extern "C" {
#endif

/* MAX98357 Pin Configuration */
#define BOARD_I2S_WS        5
#define BOARD_I2S_BCK       7
#define BOARD_I2S_DOUT      6

#define BOARD_I2C_SDA       18
#define BOARD_I2C_SCL       8

/* Audio Configuration - Mono 16kHz 16bit */
#define MAX98357_SAMPLE_RATE    16000
#define MAX98357_BITS_PER_SAMPLE 16
#define MAX98357_CHANNELS        1  // Mono

/**
 * @brief Initialize MAX98357 DAC
 *
 * @param cfg configuration of MAX98357
 *
 * @return
 *     - ESP_OK
 *     - ESP_FAIL
 */
esp_err_t max98357_dac_init(audio_hal_codec_config_t *cfg);

/**
 * @brief Deinitialize MAX98357 DAC
 *
 * @return
 *     - ESP_OK
 *     - ESP_FAIL
 */
esp_err_t max98357_dac_deinit(void);

/**
 * @brief Control MAX98357 DAC state
 *
 * @param mode codec mode
 * @param ctrl_state start or stop decode or encode progress
 *
 * @return
 *     - ESP_FAIL Parameter error
 *     - ESP_OK   Success
 */
esp_err_t max98357_dac_ctrl_state(audio_hal_codec_mode_t mode, audio_hal_ctrl_t ctrl_state);

/**
 * @brief Configure MAX98357 codec mode and I2S interface
 *
 * @param mode codec mode
 * @param iface I2S config
 *
 * @return
 *     - ESP_FAIL Parameter error
 *     - ESP_OK   Success
 */
esp_err_t max98357_dac_config_i2s(audio_hal_codec_mode_t mode, audio_hal_codec_i2s_iface_t *iface);

/**
 * @brief Mute or unmute the MAX98357 DAC
 *
 * @param mute:  true, false
 *
 * @return
 *     - ESP_OK
 *     - ESP_FAIL
 */
esp_err_t max98357_dac_set_voice_mute(bool mute);

/**
 * @brief Set voice volume (software volume control)
 *
 * @param volume:  voice volume (0~100)
 *
 * @return
 *     - ESP_OK
 *     - ESP_FAIL
 */
esp_err_t max98357_dac_set_voice_volume(int volume);

/**
 * @brief Get voice volume
 *
 * @param[out] *volume:  voice volume (0~100)
 *
 * @return
 *     - ESP_OK
 *     - ESP_FAIL
 */
esp_err_t max98357_dac_get_voice_volume(int *volume);

/**
 * @brief Check if MAX98357 DAC is initialized
 *
 * @return true if initialized, false otherwise
 */
bool max98357_dac_initialized(void);

#ifdef __cplusplus
}
#endif

#endif // __MAX98357_DAC_H__
