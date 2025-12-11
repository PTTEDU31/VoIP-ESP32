/*
 * ESPRESSIF MIT License
 *
 * Copyright (c) 2021 <ESPRESSIF SYSTEMS (SHANGHAI) CO., LTD>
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

#ifndef _AUDIO_BOARD_DEFINITION_H_
#define _AUDIO_BOARD_DEFINITION_H_
#include "audio_hal.h"
/**
 * @brief LED Function Definition
 */
#define GREEN_LED_GPIO              -1
#define BLUE_LED_GPIO               BIT(7) // TCA9554_GPIO_NUM_7
#define RED_LED_GPIO                BIT(6) // TCA9554_GPIO_NUM_6


/**
 * @brief LCD SCREEN Function Definition
 */
#define FUNC_LCD_SCREEN_EN          (0)
#define LCD_CTRL_GPIO               BIT(1) // TCA9554_GPIO_NUM_1
#define LCD_RST_GPIO                BIT(2) // TCA9554_GPIO_NUM_2
#define LCD_CS_GPIO                 BIT(3) // TCA9554_GPIO_NUM_3
// LCD SPI Pins
#define LCD_DC_GPIO                 GPIO_NUM_2
#define LCD_CLK_GPIO                GPIO_NUM_1
#define LCD_MOSI_GPIO               GPIO_NUM_0
// The LCD pixel number in horizontal and vertical
#define LCD_H_RES                   320
#define LCD_V_RES                   240
#define LCD_SWAP_XY                 (false)
#define LCD_MIRROR_X                (true)
#define LCD_MIRROR_Y                (true)
#define LCD_COLOR_INV               (false)


/**
 * @brief SDCARD Function Definition
 */
#define FUNC_SDCARD_EN             (0)
#define SDCARD_OPEN_FILE_NUM_MAX    5
#define SDCARD_INTR_GPIO            -1
#define SDCARD_PWR_CTRL             -1

#define ESP_SD_PIN_CLK              GPIO_NUM_15
#define ESP_SD_PIN_CMD              GPIO_NUM_7
#define ESP_SD_PIN_D0               GPIO_NUM_4
#define ESP_SD_PIN_D1               -1
#define ESP_SD_PIN_D2               -1
#define ESP_SD_PIN_D3               -1
#define ESP_SD_PIN_D4               -1
#define ESP_SD_PIN_D5               -1
#define ESP_SD_PIN_D6               -1
#define ESP_SD_PIN_D7               -1
#define ESP_SD_PIN_CD               -1
#define ESP_SD_PIN_WP               -1


/**
 * @brief Camera Function Definition
 */
#define FUNC_CAMERA_EN              (1)
#define CAM_PIN_PWDN                -1
#define CAM_PIN_RESET               -1
#define CAM_PIN_XCLK                GPIO_NUM_NC
#define CAM_PIN_SIOD                GPIO_NUM_NC
#define CAM_PIN_SIOC                GPIO_NUM_NC

#define CAM_PIN_D7                  GPIO_NUM_NC
#define CAM_PIN_D6                  GPIO_NUM_NC
#define CAM_PIN_D5                  GPIO_NUM_NC
#define CAM_PIN_D4                  GPIO_NUM_NC
#define CAM_PIN_D3                  GPIO_NUM_NC
#define CAM_PIN_D2                  GPIO_NUM_NC
#define CAM_PIN_D1                  GPIO_NUM_NC
#define CAM_PIN_D0                  GPIO_NUM_NC
#define CAM_PIN_VSYNC               GPIO_NUM_NC
#define CAM_PIN_HREF                GPIO_NUM_NC
#define CAM_PIN_PCLK                GPIO_NUM_NC


/**
 * @brief LCD TOUCH PANEL Function Definition
 */
#define FUNC_LCD_TOUCH_EN          (0)
#define TOUCH_PANEL_SWAP_XY        (0)
#define TOUCH_PANEL_INVERSE_X      (0)
#define TOUCH_PANEL_INVERSE_Y      (0)

/**
 * @brief  Audio Codec Chip Function Definition
 */
#define FUNC_AUDIO_CODEC_EN       (1)

/* I2C Configuration */
// #define BOARD_I2C_SDA             GPIO_NUM_12
// #define BOARD_I2C_SCL             GPIO_NUM_13


// /* ES8311 ADC Configuration - I2S Port 0 */
// #define CODEC_ADC_I2S_PORT        ((i2s_port_t)0)
// #define CODEC_ADC_BITS_PER_SAMPLE ((i2s_data_bit_width_t)16)  /* 16bit */
// #define CODEC_ADC_SAMPLE_RATE     (16000) /* 16KHz */
// #define BOARD_ES8311_MCLK         GPIO_NUM_7
// #define BOARD_ES8311_LRCK         GPIO_NUM_10
// #define BOARD_ES8311_SCK          GPIO_NUM_8
// #define BOARD_ES8311_DIN          GPIO_NUM_9
// #define BOARD_ES8311_DOUT         GPIO_NUM_11

#define BOARD_I2C_SDA             GPIO_NUM_12
#define BOARD_I2C_SCL             GPIO_NUM_13


/* ES8311 ADC Configuration - I2S Port 0 */
#define CODEC_ADC_I2S_PORT        ((i2s_port_t)0)
#define CODEC_ADC_BITS_PER_SAMPLE ((i2s_data_bit_width_t)16)  /* 16bit */
#define CODEC_ADC_SAMPLE_RATE     (16000) /* 16KHz */
#define BOARD_ES8311_MCLK         GPIO_NUM_7
#define BOARD_ES8311_LRCK         GPIO_NUM_10
#define BOARD_ES8311_SCK          GPIO_NUM_8
#define BOARD_ES8311_DIN          GPIO_NUM_9
#define BOARD_ES8311_DOUT         GPIO_NUM_11
#define ES8311_MCLK_SOURCE           (1)   /* 0 From MCLK of esp32   1 From BCLK */

// #define ES8311_MIC_SELECT         (ES8311_INPUT_MIC1  | ES8311_INPUT_MIC3)
#define RECORD_HARDWARE_AEC       (true)

/* MAX98357 DAC Configuration - I2S Port 1 */
#define CODEC_DAC_I2S_PORT        ((i2s_port_t)0)
#define CODEC_DAC_BITS_PER_SAMPLE ((i2s_data_bit_width_t)16)  /* 16bit */
#define CODEC_DAC_SAMPLE_RATE     (16000) /* 16KHz */
#define CODEC_DAC_CHANNELS        (1)     /* Mono */
#define BOARD_I2S_WS              GPIO_NUM_5
#define BOARD_I2S_BCK             GPIO_NUM_7
#define BOARD_I2S_DOUT            GPIO_NUM_6

/* Board PA Configuration */
#define BOARD_PA_GAIN             (10)  /* Power amplifier gain defined by board (dB) */
#define HEADPHONE_DETECT          (-1)
#define PA_ENABLE_GPIO            GPIO_NUM_45

/**
 * @brief ADC input data format
 */
 #define AUDIO_ADC_INPUT_CH_FORMAT "MR"

extern audio_hal_func_t AUDIO_CODEC_MAX98357_DAC_DEFAULT_HANDLE;
extern audio_hal_func_t AUDIO_CODEC_ES8311_DEFAULT_HANDLE;


#define AUDIO_CODEC_DEFAULT_CONFIG(){                   \
        .adc_input  = AUDIO_HAL_ADC_INPUT_LINE1,        \
        .dac_output = AUDIO_HAL_DAC_OUTPUT_ALL,         \
        .codec_mode = AUDIO_HAL_CODEC_MODE_BOTH,      \
        .i2s_iface = {                                  \
            .mode = AUDIO_HAL_MODE_SLAVE,              \
            .fmt = AUDIO_HAL_I2S_NORMAL,                \
            .samples = AUDIO_HAL_16K_SAMPLES,           \
            .bits = AUDIO_HAL_BIT_LENGTH_16BITS,        \
        },                                              \
};

/**
 * @brief Button Function Definition
 */
#define FUNC_BUTTON_EN              (0)
#define INPUT_KEY_NUM               0
#define BUTTON_VOLUP_ID             0
#define BUTTON_VOLDOWN_ID           0
#define BUTTON_SET_ID               0
#define BUTTON_PLAY_ID              0
#define BUTTON_MODE_ID              0
#define BUTTON_REC_ID               0

#define INPUT_KEY_DEFAULT_INFO() {                      \
     {                                                  \
        .type = PERIPH_ID_ADC_BTN,                      \
        .user_id = INPUT_KEY_USER_ID_REC,               \
        .act_id = BUTTON_REC_ID,                        \
    },                                                  \
    {                                                   \
        .type = PERIPH_ID_ADC_BTN,                      \
        .user_id = INPUT_KEY_USER_ID_MUTE,              \
        .act_id = BUTTON_MODE_ID,                       \
    },                                                  \
    {                                                   \
        .type = PERIPH_ID_ADC_BTN,                      \
        .user_id = INPUT_KEY_USER_ID_SET,               \
        .act_id = BUTTON_SET_ID,                        \
    },                                                  \
    {                                                   \
        .type = PERIPH_ID_ADC_BTN,                      \
        .user_id = INPUT_KEY_USER_ID_PLAY,              \
        .act_id = BUTTON_PLAY_ID,                       \
    },                                                  \
    {                                                   \
        .type = PERIPH_ID_ADC_BTN,                      \
        .user_id = INPUT_KEY_USER_ID_VOLUP,             \
        .act_id = BUTTON_VOLUP_ID,                      \
    },                                                  \
    {                                                   \
        .type = PERIPH_ID_ADC_BTN,                      \
        .user_id = INPUT_KEY_USER_ID_VOLDOWN,           \
        .act_id = BUTTON_VOLDOWN_ID,                    \
    }                                                   \
}

#endif
