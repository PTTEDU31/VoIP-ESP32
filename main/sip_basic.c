#include "sip_basic.h"
#include "es7210_to_g711_pipeline.h"
#include "g711_to_speaker_pipeline.h"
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

  ESP_LOGD("SIP", "send_audio_cb: requesting %d bytes from ES7210 pipeline", need);

  // Đọc G.711 data từ ES7210 pipeline
  int bytes = es7210_g711_pipeline_read(data, need, 50); // 50ms timeout

  if (bytes != need) {
    // Không đủ audio → gửi frame silent
    ESP_LOGW("SIP",
             "TX underrun: got %d bytes (need %d) → sending silence frame",
             bytes, need);
    memset(data, 0xD5, need); // G.711 A-law silence
    return need;
  }

  // Log dữ liệu gửi đi (chỉ 8 bytes đầu để tránh spam)
  ESP_LOGD(
      "SIP",
      "TX: sent %d bytes | data[0-7]: %02X %02X %02X %02X %02X %02X %02X %02X",
      bytes, data[0], data[1], data[2], data[3], data[4], data[5], data[6],
      data[7]);
  return need;
}

static int receive_audio_cb(unsigned char *data, int len, void *ctx) {
  (void)ctx;

  if (len == 6 && !strncasecmp((char *)data, "DTMF-", 5)) {
    ESP_LOGI("SIP", "Receive DTMF: %d", data[5]);
    return 0;
  }

  // len = 160 bytes G.711 A-law
  // Ghi vào speaker pipeline
  int written = g711_speaker_pipeline_write(data, len, 50); // 50ms timeout
  
  if (written != len) {
    ESP_LOGW("SIP", "RX: wrote %d/%d bytes to speaker pipeline", written, len);
  } else {
    ESP_LOGD("SIP", "RX: wrote %d bytes to speaker", written);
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
    ESP_LOGI(TAG, "❌ Call ended");
    // Stop both pipelines when call ends
    es7210_g711_pipeline_stop();
    g711_speaker_pipeline_stop();
    break;

  case ESP_RTC_EVENT_ERROR:
    ESP_LOGE(TAG, "🔥 SIP ERROR");
    break;

  case ESP_RTC_EVENT_AUDIO_SESSION_BEGIN:
    ESP_LOGI(TAG, "🔊 Audio session START - starting pipelines");
    // Start both pipelines when audio session begins
    es7210_g711_pipeline_start();
    g711_speaker_pipeline_start();
    break;

  case ESP_RTC_EVENT_AUDIO_SESSION_END:
    ESP_LOGI(TAG, "🔇 Audio session END - stopping pipelines");
    // Stop both pipelines when audio session ends
    es7210_g711_pipeline_stop();
    g711_speaker_pipeline_stop();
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

  // Initialize ES7210 to G.711 pipeline
  ESP_LOGI(TAG, "Initializing ES7210 to G.711 pipeline...");
  esp_err_t ret = es7210_g711_pipeline_init();
  if (ret != ESP_OK) {
    ESP_LOGE(TAG, "Failed to initialize ES7210 pipeline");
    return NULL;
  }
  ESP_LOGI(TAG, "ES7210 pipeline initialized successfully");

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
    es7210_g711_pipeline_deinit();
    return NULL;
  }

  ESP_LOGI(TAG, "SIP client started with ES7210 pipeline");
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
    // Cleanup both pipelines
    es7210_g711_pipeline_deinit();
    g711_speaker_pipeline_deinit();
    ESP_LOGI(TAG, "SIP service and all pipelines stopped");
  }
}
