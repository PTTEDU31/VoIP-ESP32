/*
 * VoIP ESP32 Main Application
 * Compatible with ESP-ADF 2.8 and ESP-IDF 5.4
 */

#include "audio_element.h"
#include "audio_io.h"
#include "audio_pipeline.h"
#include "board.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_system.h"
#include "filter_resample.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "i2s_stream.h"
#include "nvs_flash.h"
#include <string.h>

static const char *TAG = "VOIP_MAIN";

void app_main(void) {

  ESP_LOGI(TAG, "=== VoIP ESP32 Application Starting ===");
  ESP_LOGI(TAG, "ESP-ADF Version: 2.8");
  ESP_LOGI(TAG, "ESP-IDF Version: 5.4");

  // Initialize NVS
  esp_err_t ret = nvs_flash_init();
  if (ret == ESP_ERR_NVS_NO_FREE_PAGES ||
      ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
    ESP_ERROR_CHECK(nvs_flash_erase());
    ret = nvs_flash_init();
  }
  ESP_ERROR_CHECK(ret);
  ESP_LOGI(TAG, "✓ NVS initialized");

  // Configure GPIO 10 and set it high
  ESP_LOGI(TAG, "Configuring GPIO 10...");
  gpio_config_t io_conf = {
      .pin_bit_mask = (1ULL << 10),
      .mode = GPIO_MODE_OUTPUT,
      .pull_up_en = GPIO_PULLUP_DISABLE,
      .pull_down_en = GPIO_PULLDOWN_DISABLE,
      .intr_type = GPIO_INTR_DISABLE,
  };
  gpio_config(&io_conf);
  gpio_set_level(10, 1);
  ESP_LOGI(TAG, "✓ GPIO 10 set to HIGH");

  // Initialize Audio Board
  ESP_LOGI(TAG, "Initializing audio board...");

  audio_pipeline_handle_t pipeline;
  audio_element_handle_t i2s_stream_reader, audio_encoder;

  ESP_LOGI(TAG, "[1] Start codec chip");
  audio_board_handle_t board_handle = audio_board_init();
  audio_hal_ctrl_codec(board_handle->audio_hal, AUDIO_HAL_CODEC_MODE_BOTH,
                       AUDIO_HAL_CTRL_START);

  ESP_LOGI(TAG, "[ 2 ] Create audio pipeline, add all elements to pipeline, "
                "and subscribe pipeline event");
  audio_pipeline_cfg_t pipeline_cfg = DEFAULT_AUDIO_PIPELINE_CONFIG();
  pipeline = audio_pipeline_init(&pipeline_cfg);
  AUDIO_NULL_CHECK(TAG, pipeline, return);
  // Main loop
  while (1) {
    vTaskDelay(pdMS_TO_TICKS(1000));
    ESP_LOGI(TAG, "System running...");
  }
}
