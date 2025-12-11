/*
 * VoIP ESP32 - MIC Test Application
 * Test ES7210 microphone capture
 */

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "nvs_flash.h"
#include "driver/gpio.h"
#include "board.h"
#include "audio_io.h"

static const char *TAG = "MIC_TEST";

// Loopback task to transfer MIC data to speaker
void loopback_task(void *pvParameters)
{
    uint8_t frame[160]; // G711 frame size
    int bytes_read;
    
    ESP_LOGI(TAG, "Loopback task started");
    
    while (1) {
        // Read from MIC queue
        esp_err_t ret = audio_io_read_mic_frame(frame, sizeof(frame), &bytes_read, 100);
        if (ret == ESP_OK && bytes_read > 0) {
            // Write to SPK queue
            ret = audio_io_write_spk_frame(frame, bytes_read);
            if (ret != ESP_OK) {
                ESP_LOGW(TAG, "Failed to write to SPK queue");
            }
        } else {
            // Small delay if no data
            vTaskDelay(pdMS_TO_TICKS(10));
        }
    }
}

void app_main(void)
{
    ESP_LOGI(TAG, "=== VoIP ESP32 - MIC Test ===");

    // Initialize NVS
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);
    ESP_LOGI(TAG, "✓ NVS initialized");

    // Configure GPIO 10 (set HIGH)
    gpio_config_t io_conf = {
        .pin_bit_mask = (1ULL << 10),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config(&io_conf);
    gpio_set_level(10, 1);
    ESP_LOGI(TAG, "✓ GPIO 10 set HIGH");

    // Initialize Audio Board (ES7210 + MAX98357)
    ESP_LOGI(TAG, "Initializing audio board...");
    audio_board_handle_t board_handle = audio_board_init();
    
    if (board_handle == NULL) {
        ESP_LOGE(TAG, "✗ Failed to initialize audio board");
        return;
    }
    ESP_LOGI(TAG, "✓ Audio board initialized (ES7210 + MAX98357 ready)");

    // Initialize Audio I/O pipelines
    ESP_LOGI(TAG, "Initializing audio pipelines...");
    ret = audio_io_init();
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "✗ Failed to initialize audio I/O");
        return;
    }
    ESP_LOGI(TAG, "✓ Audio pipelines initialized");

    // Start MIC pipeline
    ESP_LOGI(TAG, "Starting MIC pipeline...");
    ret = audio_io_mic_start();
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "✗ Failed to start MIC pipeline");
        return;
    }
    ESP_LOGI(TAG, "✓ MIC pipeline started");

    // Start SPK pipeline (loopback test)
    ESP_LOGI(TAG, "Starting SPK pipeline (loopback)...");
    ret = audio_io_spk_start();
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "✗ Failed to start SPK pipeline");
        return;
    }
    ESP_LOGI(TAG, "✓ SPK pipeline started");

    // Start loopback task to transfer MIC data to speaker
    xTaskCreate(loopback_task, "loopback", 4096, NULL, 5, NULL);

    ESP_LOGI(TAG, "=== MIC Test Running ===");
    ESP_LOGI(TAG, "Audio flow: MIC → ES7210 (16k) → Resample (8k) → G711 → Queue → G711 Dec → Resample (16k) → MAX98357 → SPK");
    ESP_LOGI(TAG, "Speak into the microphone to test loopback...");

    // Reset statistics
    audio_io_reset_mic_stats();

    // Main loop - monitor status and display statistics
    int loop_count = 0;
    while (1) {
        vTaskDelay(pdMS_TO_TICKS(5000));
        loop_count++;
        
        // Get and display MIC statistics
        audio_stats_t stats;
        if (audio_io_get_mic_stats(&stats) == ESP_OK) {
            ESP_LOGI(TAG, "=== MIC Statistics (Loop %d) ===", loop_count);
            ESP_LOGI(TAG, "  Sample Rate: %.2f Hz (expected 8000 Hz)", stats.actual_sample_rate);
            ESP_LOGI(TAG, "  Total Frames: %lu", stats.total_frames);
            ESP_LOGI(TAG, "  Dropped Frames: %lu", stats.dropped_frames);
            ESP_LOGI(TAG, "  Throughput: %lu bytes/sec", stats.bytes_per_second);
            ESP_LOGI(TAG, "  Frame Interval: avg=%lu ms, min=%lu ms, max=%lu ms", 
                     stats.avg_frame_interval_ms, stats.min_frame_interval_ms, stats.max_frame_interval_ms);
            ESP_LOGI(TAG, "  Queue Usage: %lu%%", stats.queue_usage_percent);
        }
    }
}
