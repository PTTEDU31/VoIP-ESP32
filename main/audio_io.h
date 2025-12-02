#pragma once

#include "esp_err.h"
#include <stddef.h>
#include <stdint.h>


#ifdef __cplusplus
extern "C" {
#endif

/**
 * Khởi tạo phần cứng audio:
 * - PDM mic (I2S-PDM RX)
 * - MAX98357 loa (I2S-STD TX)
 */
esp_err_t audio_io_init(void);

/**
 * Start audio tasks (speaker jitter buffer task)
 */
esp_err_t audio_io_start(void);

/**
 * Stop audio tasks
 */
esp_err_t audio_io_stop(void);

/**
 * Hàm được SIP gọi khi cần G711A để gửi lên mạng
 * (map với callback send_audio trong esp_rtc_config_t.data_cb)
 *
 * @param data    buffer để ghi G711A
 * @param max_len kích thước buffer
 * @return        số byte G711A thực tế đã ghi
 */
int audio_io_fill_g711(unsigned char *data, int max_len);

/**
 * Hàm được SIP gọi khi cần Opus để gửi lên mạng
 *
 * @param data    buffer để ghi Opus packet
 * @param max_len kích thước buffer
 * @return        số byte Opus thực tế đã ghi
 */
int audio_io_fill_opus(unsigned char *data, int max_len);

/**
 * Hàm được SIP gọi khi nhận được G711A từ RTP
 * (map với callback receive_audio trong esp_rtc_config_t.data_cb)
 *
 * @param data    buffer G711A nhận được
 * @param len     số byte G711A
 * @return        số byte đã xử lý
 */
int audio_io_play_g711(const unsigned char *data, int len);

#ifdef __cplusplus
}
#endif
