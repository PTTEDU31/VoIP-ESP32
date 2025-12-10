#include "sip_basic.h"
#include "audio_io.h"
#include "esp_log.h"
#include "media_lib_adapter.h"
#include "media_lib_netif.h"
#include <stdbool.h>
#include <string.h>

#ifndef true
#define true 1
#endif
#ifndef false
#define false 0
#endif
static const char *TAG = "SIP_BASIC";

// Throttle logging - only log every 5 seconds
static uint32_t g_last_tx_log = 0;
static uint32_t g_last_rx_log = 0;
static const uint32_t LOG_INTERVAL_MS = 5000;  // 5 seconds

static bool should_log(uint32_t *last_log_time) {
    uint32_t now = esp_log_timestamp();
    if (now - *last_log_time >= LOG_INTERVAL_MS) {
        *last_log_time = now;
        return true;
    }
    return false;
}

/* Lấy IP để SIP REGISTER */
static char *get_local_ip() {
  media_lib_ipv4_info_t info;
  media_lib_netif_get_ipv4_info(MEDIA_LIB_NET_TYPE_STA, &info);
  return media_lib_ipv4_ntoa(&info.ip);
}

static int send_audio_cb(unsigned char *data, int max_len, void *ctx) {
  (void)ctx; // không dùng đến

  // codec G711A → length = 160 bytes (20ms @ 8kHz)
  int need = 160;

  if (max_len < need) {
    ESP_LOGE("SIP", "TX buffer too small: %d (need %d)", max_len, need);
    return 0;
  }

  ESP_LOGD("SIP", "send_audio_cb: requesting %d bytes from MIC", need);

  // Đọc G.711 data từ MIC pipeline
  int bytes_read = 0;
  esp_err_t ret = audio_io_read_mic_frame(data, need, &bytes_read, 50); // 50ms timeout

  if (ret != ESP_OK || bytes_read != need) {
    // Không đủ audio → gửi frame silent
    ESP_LOGW("SIP",
             "TX underrun: got %d bytes (need %d) → sending silence frame",
             bytes_read, need);
    memset(data, 0xD5, need); // G.711 A-law silence
    return need;
  }

  // Log dữ liệu MIC gửi đi - throttled every 5 seconds
  if (should_log(&g_last_tx_log)) {
    ESP_LOGI("SIP", "MIC_TX: %d bytes | [0-15]: %02X %02X %02X %02X %02X %02X %02X %02X %02X %02X %02X %02X %02X %02X %02X %02X",
        bytes_read, data[0], data[1], data[2], data[3], data[4], data[5], data[6], data[7],
        data[8], data[9], data[10], data[11], data[12], data[13], data[14], data[15]);
    
    ESP_LOGI("SIP", "        [144-159]: %02X %02X %02X %02X %02X %02X %02X %02X %02X %02X %02X %02X %02X %02X %02X %02X",
        data[144], data[145], data[146], data[147], data[148], data[149], data[150], data[151],
        data[152], data[153], data[154], data[155], data[156], data[157], data[158], data[159]);
  }
  
  return need;
}

static int receive_audio_cb(unsigned char *data, int len, void *ctx) {
  (void)ctx;

  if (len == 6 && !strncasecmp((char *)data, "DTMF-", 5)) {
    ESP_LOGI("SIP", "Receive DTMF: %d", data[5]);
    return 0;
  }

  // len = 160 bytes G.711 A-law
  // In dữ liệu nhận được - throttled every 5 seconds
  if (should_log(&g_last_rx_log)) {
    ESP_LOGI("SIP", "RX: %d bytes | [0-15]: %02X %02X %02X %02X %02X %02X %02X %02X %02X %02X %02X %02X %02X %02X %02X %02X",
        len, data[0], data[1], data[2], data[3], data[4], data[5], data[6], data[7],
        data[8], data[9], data[10], data[11], data[12], data[13], data[14], data[15]);
    
    ESP_LOGI("SIP", "     [144-159]: %02X %02X %02X %02X %02X %02X %02X %02X %02X %02X %02X %02X %02X %02X %02X %02X",
        data[144], data[145], data[146], data[147], data[148], data[149], data[150], data[151],
        data[152], data[153], data[154], data[155], data[156], data[157], data[158], data[159]);
  }
  
  // Ghi vào speaker pipeline
  esp_err_t ret = audio_io_write_spk_frame(data, len);
  
  if (ret != ESP_OK) {
    ESP_LOGW("SIP", "RX: failed to write to speaker");
  } else {
    ESP_LOGD("SIP", "RX: wrote %d bytes to speaker", len);
  }
  
  return len;
}

/* KHÔNG XỬ LÝ AUDIO */
// static int send_audio_cb(unsigned char *data, int len, void *ctx) { return 0;
// } static int recv_audio_cb(unsigned char *data, int len, void *ctx) { return
// len; } static int recv_dtmf_cb(unsigned char *data, int len, void *ctx)
// {
//     ESP_LOGI(TAG, "DTMF received: %.*s", len, data);
//     return 0;
// }

/* EVENT HANDLER cơ bản */
static int rtc_event_handler(esp_rtc_event_t evt, void *ctx) {
  switch (evt) {
  case ESP_RTC_EVENT_REGISTERED:
    ESP_LOGI(TAG, "✔ SIP REGISTERED");
    break;

  case ESP_RTC_EVENT_UNREGISTERED:
    ESP_LOGI(TAG, "✔ SIP UNREGISTERED");
    break;

  case ESP_RTC_EVENT_INCOMING:
    ESP_LOGI(TAG, "📞 Incoming call...");
    break;

  case ESP_RTC_EVENT_CALLING:
    ESP_LOGI(TAG, "📤 Dialing...");
    break;

  case ESP_RTC_EVENT_HANGUP:
    ESP_LOGI(TAG, "❌ Call ended - clearing all buffers");
    // Stop both pipelines and clear all buffers when call ends
    audio_io_stop_all_and_clear_buffers();
    break;

  case ESP_RTC_EVENT_ERROR:
    ESP_LOGE(TAG, "🔥 SIP ERROR");
    break;

  case ESP_RTC_EVENT_AUDIO_SESSION_BEGIN:
    ESP_LOGI(TAG, "🔊 Audio session START - starting pipelines");
    // Start both pipelines when audio session begins
    audio_io_mic_start();
    audio_io_spk_start();
    break;

  case ESP_RTC_EVENT_AUDIO_SESSION_END:
    ESP_LOGI(TAG, "🔇 Audio session END - clearing all buffers");
    // Stop both pipelines and clear all buffers when audio session ends
    audio_io_stop_all_and_clear_buffers();
    break;

  default:
    ESP_LOGI(TAG, "Event: %d", evt);
    break;
  }

  return 0;
}

/* KHỞI TẠO SIP */
esp_rtc_handle_t sip_basic_start(const char *uri) {
  media_lib_add_default_adapter();

  // Initialize audio I/O module
  ESP_LOGI(TAG, "Initializing Audio I/O...");
  esp_err_t ret = audio_io_init();
  if (ret != ESP_OK) {
    ESP_LOGE(TAG, "Failed to initialize audio I/O");
    return NULL;
  }
  ESP_LOGI(TAG, "Audio I/O initialized successfully");

  static esp_rtc_data_cb_t cb = {
      .send_audio = send_audio_cb,
      .receive_audio = receive_audio_cb,
  };

  ESP_LOGI(TAG, "ip: %s", get_local_ip());
  esp_rtc_config_t cfg = {
      .ctx = NULL,
      .uri = uri,
      .local_addr = get_local_ip(),
      .acodec_type = RTC_ACODEC_G711A,
      .vcodec_info = NULL,
      .data_cb = &cb,
      .event_handler = rtc_event_handler,
      .use_public_addr = true,
      .send_options = true,
      .keepalive = 30,
      .register_interval = 3600,
      .user_agent = "ESP32-SIP/2.0",
      // .fixed_local_port = 12578,
      // .p2p_mode  = true,
  };

  esp_rtc_handle_t h = esp_rtc_service_init(&cfg);

  if (!h) {
    ESP_LOGE(TAG, "Failed to start SIP");
    audio_io_deinit();
    return NULL;
  }

  ESP_LOGI(TAG, "SIP client started with audio I/O");
  return h;
}

void sip_basic_call(esp_rtc_handle_t sip, const char *number) {
  if (!sip)
    return;
  ESP_LOGI(TAG, "📤 CALL → %s", number);
  esp_rtc_call(sip, number);
}

void sip_basic_answer(esp_rtc_handle_t h) {
  if (h)
    esp_rtc_answer(h);
}

void sip_basic_hangup(esp_rtc_handle_t h) {
  if (h)
    esp_rtc_bye(h);
}

void sip_basic_stop(esp_rtc_handle_t h) {
  if (h) {
    esp_rtc_service_deinit(h);
    // Cleanup audio I/O module
    audio_io_deinit();
    ESP_LOGI(TAG, "SIP service and audio I/O stopped");
  }
}
