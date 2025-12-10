#pragma once

#include "esp_err.h"
#include <stdint.h>
#include <stdlib.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Initialize audio I/O system
 * - Setup ES7210 MIC (16kHz TDM)
 * - Setup MAX98357 SPEAKER (16kHz)
 * - Create MIC pipeline (MIC -> Resample 16k->8k -> G711 Encode -> Buffer)
 * - Create SPEAKER pipeline (Buffer -> G711 Decode -> Resample 8k->16k -> SPEAKER)
 */
esp_err_t audio_io_init(void);

/**
 * @brief Deinitialize audio I/O
 */
esp_err_t audio_io_deinit(void);

/**
 * @brief Start MIC recording (push audio to ringbuffer)
 * Must be called before calling audio_io_read_mic_frame()
 */
esp_err_t audio_io_mic_start(void);

/**
 * @brief Stop MIC recording
 */
esp_err_t audio_io_mic_stop(void);

/**
 * @brief Read encoded audio from MIC pipeline (G711A encoded @ 8kHz)
 * 
 * @param buffer: output buffer for G711A encoded data (monoaural)
 * @param max_len: max bytes to read
 * @param bytes_read: actual bytes read
 * @param timeout_ms: timeout in milliseconds (portMAX_DELAY for blocking)
 * @return ESP_OK if data available, ESP_FAIL if timeout or error
 */
esp_err_t audio_io_read_mic_frame(uint8_t *buffer, int max_len, int *bytes_read, int timeout_ms);

/**
 * @brief Start SPEAKER playback
 * Must be called before calling audio_io_write_spk_frame()
 */
esp_err_t audio_io_spk_start(void);

/**
 * @brief Stop SPEAKER playback
 */
esp_err_t audio_io_spk_stop(void);

/**
 * @brief Write G711A encoded audio to SPEAKER pipeline for playback
 * 
 * @param buffer: input buffer with G711A encoded data (8kHz)
 * @param len: number of bytes to write
 * @return ESP_OK if written successfully
 */
esp_err_t audio_io_write_spk_frame(const uint8_t *buffer, int len);

/**
 * @brief Audio statistics structure
 */
typedef struct {
    float actual_sample_rate;      // Measured sample rate (Hz)
    uint32_t total_frames;          // Total frames processed
    uint32_t bytes_per_second;      // Bytes throughput per second
    uint32_t avg_frame_interval_ms; // Average time between frames (ms)
    uint32_t min_frame_interval_ms; // Minimum frame interval
    uint32_t max_frame_interval_ms; // Maximum frame interval
    uint32_t queue_usage_percent;   // Current queue usage (%)
    uint32_t dropped_frames;        // Number of dropped frames
} audio_stats_t;

/**
 * @brief Get current MIC audio statistics
 * 
 * @param stats: pointer to store statistics
 * @return ESP_OK on success
 */
esp_err_t audio_io_get_mic_stats(audio_stats_t *stats);

/**
 * @brief Reset MIC audio statistics counters
 */
void audio_io_reset_mic_stats(void);

/**
 * @brief Stop all pipelines and clear all buffers
 * 
 * This function should be called when ending a call to ensure
 * all audio buffers are cleared and pipelines are properly stopped.
 * 
 * @return ESP_OK on success
 */
esp_err_t audio_io_stop_all_and_clear_buffers(void);

/**
 * @brief Clear all audio buffers without stopping pipelines
 * 
 * This function clears all queued audio data and resets noise suppression
 * state while keeping the pipelines running. Useful for clearing echo
 * or unwanted audio during an active call.
 * 
 * @return ESP_OK on success
 */
esp_err_t audio_io_clear_buffers_only(void);

/**
 * @brief Get SPK queue information
 * 
 * @param items_waiting: pointer to store number of items waiting in SPK queue
 * @param queue_size: pointer to store total SPK queue size
 * @return ESP_OK on success
 */
esp_err_t audio_io_get_spk_queue_info(uint32_t *items_waiting, uint32_t *queue_size);

/**
 * @brief Get MIC queue information
 * 
 * @param items_waiting: pointer to store number of items waiting in MIC queue
 * @param queue_size: pointer to store total MIC queue size
 * @return ESP_OK on success
 */
esp_err_t audio_io_get_mic_queue_info(uint32_t *items_waiting, uint32_t *queue_size);

#ifdef __cplusplus
}
#endif
