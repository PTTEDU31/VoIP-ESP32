/*
 * MIC → 16k → 8k → G711A → G711A DEC → 8k → 16k → SPK
 * ESP-ADF 2.8 + IDF 5.4 | ES7210 + MAX98357A
 */

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "esp_log.h"
#include "nvs_flash.h"
#include "driver/gpio.h"

#include "audio_pipeline.h"
#include "i2s_stream.h"
#include "filter_resample.h"
#include "g711_encoder.h"
#include "g711_decoder.h"
#include "board.h"
#include "es7210.h"

static const char *TAG = "VOIP_RESAMPLE";

/**
 * @brief Initialize board GPIO (pull GPIO 10 high)
 */
static void board_gpio_init(void)
{
  gpio_config_t io_conf = {
      .pin_bit_mask = (1ULL << GPIO_NUM_10),
      .mode = GPIO_MODE_OUTPUT,
      .pull_up_en = GPIO_PULLUP_DISABLE,
      .pull_down_en = GPIO_PULLDOWN_DISABLE,
      .intr_type = GPIO_INTR_DISABLE,
  };
  gpio_config(&io_conf);
  gpio_set_level(GPIO_NUM_10, 1); // Pull GPIO 10 high
  ESP_LOGI(TAG, "GPIO 10 pulled high");
}

void app_main(void)
{
  ESP_LOGI(TAG, "=== VoIP ESP32 | Resample 16k <-> 8k ===");

  // ---------------- NVS ----------------
  ESP_ERROR_CHECK(nvs_flash_init());

  // ---------------- GPIO INIT ----------------
  board_gpio_init();

  // ---------------- AUDIO BOARD INIT ----------------
  audio_board_handle_t board = audio_board_init();
  AUDIO_NULL_CHECK(TAG, board, return);

  audio_hal_ctrl_codec(board->adc_hal,
                       AUDIO_HAL_CODEC_MODE_ENCODE,
                       AUDIO_HAL_CTRL_START);

  es7210_adc_set_gain(ES7210_INPUT_MIC3 | ES7210_INPUT_MIC4, GAIN_24DB);
  es7210_adc_set_gain(ES7210_INPUT_MIC2 | ES7210_INPUT_MIC1, GAIN_33DB);

  audio_hal_ctrl_codec(board->audio_hal,
                       AUDIO_HAL_CODEC_MODE_DECODE,
                       AUDIO_HAL_CTRL_START);

  ESP_LOGI(TAG, "Audio HAL started (ES7210 + MAX98357A)");

  // ---------------- PIPELINE INIT ----------------
  audio_pipeline_cfg_t pipeline_cfg = DEFAULT_AUDIO_PIPELINE_CONFIG();
  audio_pipeline_handle_t pipeline = audio_pipeline_init(&pipeline_cfg);

  // ELEMENT HANDLES
  audio_element_handle_t mic_i2s = NULL;
  audio_element_handle_t rsp_16to8 = NULL;
  audio_element_handle_t g711a_enc = NULL;
  audio_element_handle_t g711a_dec = NULL;
  audio_element_handle_t rsp_8to16 = NULL;
  audio_element_handle_t spk_i2s = NULL;

  // ---------------- MIC (I2S @ 16 kHz TDM) - ES7210 ----------------
  // Use default TDM config but modify for MONO mode
  i2s_stream_cfg_t mic_cfg = I2S_STREAM_CFG_DEFAULT_WITH_PARA(CODEC_ADC_I2S_PORT, 16000, I2S_DATA_BIT_WIDTH_16BIT, AUDIO_STREAM_READER);
  // Override slot_cfg for MONO instead of default STEREO+4slots
  mic_cfg.task_stack = -1; // Use default stack size
  i2s_stream_set_channel_type(&mic_cfg, I2S_CHANNEL_TYPE_RIGHT_LEFT);
  mic_i2s = i2s_stream_init(&mic_cfg);
  // ---------------- RESAMPLE 16k → 8k ----------------
  ESP_LOGI(TAG, "Init resample 16k -> 8k");
  rsp_filter_cfg_t rsp_cfg_16to8 = DEFAULT_RESAMPLE_FILTER_CONFIG();
  rsp_cfg_16to8.src_rate = 16000;
  rsp_cfg_16to8.dest_rate = 8000;
  rsp_cfg_16to8.src_ch = 2;
  rsp_cfg_16to8.dest_ch = 1;
  rsp_16to8 = rsp_filter_init(&rsp_cfg_16to8);

  // ---------------- G711A ENCODER ----------------
  g711_encoder_cfg_t enc_cfg = DEFAULT_G711_ENCODER_CONFIG();
  g711a_enc = g711_encoder_init(&enc_cfg);

  // ---------------- G711A DECODER ----------------
  g711_decoder_cfg_t dec_cfg = DEFAULT_G711_DECODER_CONFIG();
  g711a_dec = g711_decoder_init(&dec_cfg);

  // ---------------- RESAMPLE 8k → 16k ----------------
  ESP_LOGI(TAG, "Init resample 8k -> 16k");
  rsp_filter_cfg_t rsp_cfg_8to16 = DEFAULT_RESAMPLE_FILTER_CONFIG();
  rsp_cfg_8to16.src_rate = 8000;
  rsp_cfg_8to16.dest_rate = 16000;
  rsp_cfg_8to16.src_ch = 1;
  rsp_cfg_8to16.dest_ch = 1;
  rsp_8to16 = rsp_filter_init(&rsp_cfg_8to16);

  // ---------------- SPEAKER I2S ----------------
  i2s_stream_cfg_t spk_cfg = I2S_STREAM_CFG_DEFAULT_WITH_TYLE_AND_CH(I2S_NUM_1, 16000, I2S_DATA_BIT_WIDTH_16BIT, AUDIO_STREAM_WRITER, I2S_SLOT_MODE_MONO);
  spk_i2s = i2s_stream_init(&spk_cfg);

  // ---------------- REGISTER ELEMENTS ----------------
  audio_pipeline_register(pipeline, mic_i2s, "mic");
  audio_pipeline_register(pipeline, rsp_16to8, "r16to8");
  audio_pipeline_register(pipeline, g711a_enc, "enc");
  audio_pipeline_register(pipeline, g711a_dec, "dec");
  audio_pipeline_register(pipeline, rsp_8to16, "r8to16");
  audio_pipeline_register(pipeline, spk_i2s, "spk");

  // ---------------- LINK PIPELINE ----------------
  const char *link_tag[] = {
      "mic",
      // "r16to8",
      // "enc",
      // "dec",
      // "r8to16",
      "spk"};

  audio_pipeline_link(pipeline, link_tag, 2);

  ESP_LOGI(TAG, "Pipeline: MIC → 16→8 → ENC → DEC → 8→16 → SPK");

  // ---------------- START PIPELINE ----------------
  audio_pipeline_run(pipeline);

  // ---------------- LOOP FOREVER ----------------
  while (1)
  {
    // ESP_LOGI(TAG, "RUNNING: MIC → G711A → SPK (with resample)");
    vTaskDelay(pdMS_TO_TICKS(2000));
  }
}
