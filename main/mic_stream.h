#pragma once

#include "esp_err.h"
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Callback nhận dữ liệu audio từ mic
 * 
 * @param data Buffer chứa dữ liệu audio
 * @param len Độ dài dữ liệu (bytes)
 * @param user_ctx Context do người dùng truyền vào
 */
typedef void (*mic_data_callback_t)(uint8_t *data, size_t len, void *user_ctx);

/**
 * @brief Cấu hình mic stream
 */
typedef struct {
    int sample_rate;              // Tần số lấy mẫu (Hz): 8000, 16000, 44100, 48000
    int bits_per_sample;          // Số bit mỗi mẫu: 16, 24, 32
    int channels;                 // Số kênh: 1 (mono), 2 (stereo)
    int buffer_size;              // Kích thước buffer (bytes)
    mic_data_callback_t callback; // Callback nhận dữ liệu
    void *user_ctx;               // Context người dùng
} mic_stream_config_t;

/**
 * @brief Khởi tạo và bắt đầu stream mic
 * 
 * @param config Cấu hình mic stream
 * @return ESP_OK nếu thành công
 */
esp_err_t mic_stream_start(const mic_stream_config_t *config);

/**
 * @brief Dừng stream mic
 * 
 * @return ESP_OK nếu thành công
 */
esp_err_t mic_stream_stop(void);

/**
 * @brief Kiểm tra trạng thái stream
 * 
 * @return true nếu đang chạy
 */
bool mic_stream_is_running(void);

#ifdef __cplusplus
}
#endif
