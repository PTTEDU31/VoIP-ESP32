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

#ifdef __cplusplus
}
#endif
