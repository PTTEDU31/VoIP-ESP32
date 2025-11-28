#include "sip_basic.h"
#include "esp_log.h"
#include "media_lib_adapter.h"
#include "media_lib_netif.h"
#include <stdbool.h>
#include <string.h>
#include "audio_io.h"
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


static int send_audio_cb(unsigned char *data, int max_len, void *ctx)
{
    (void)ctx;  // không dùng đến

    // codec G711A → length = 160 bytes
    int need = 160;

    if (max_len < need) {
        ESP_LOGE("SIP", "TX buffer too small: %d (need %d)", max_len, need);
        return 0;
    }

    int bytes = audio_io_fill_g711(data, need);

    if (bytes != need) {
        // Không đủ audio → gửi frame silent
        memset(data, 0xD5, need);
        ESP_LOGW("SIP", "TX underrun → sending silence frame");
        return need;
    }

    return need;
}


static int receive_audio_cb(unsigned char *data, int len, void *ctx)
{
    (void)ctx;

    if (len == 6 && !strncasecmp((char *)data, "DTMF-", 5)) {
        ESP_LOGI("SIP", "Receive DTMF: %d", data[5]);
        return 0;
    }

    // len = 160 bytes g711
    audio_io_play_g711(data, len);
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
    break;

  case ESP_RTC_EVENT_ERROR:
    ESP_LOGE(TAG, "🔥 SIP ERROR");
    break;

  case ESP_RTC_EVENT_AUDIO_SESSION_BEGIN:
    ESP_LOGI(TAG, "🔊 Audio session START (ignored)");
    break;

  case ESP_RTC_EVENT_AUDIO_SESSION_END:
    ESP_LOGI(TAG, "🔇 Audio session END (ignored)");
    break;

  default:
    break;
  }

  return 0;
}

/* KHỞI TẠO SIP */
esp_rtc_handle_t sip_basic_start(const char *uri) {
  media_lib_add_default_adapter();

  static esp_rtc_data_cb_t cb = {
      .send_audio = send_audio_cb,
      .receive_audio = receive_audio_cb,
  };

  esp_rtc_config_t cfg = {
      .ctx = NULL,
      .uri = uri,
      .local_addr = get_local_ip(),
      .acodec_type = RTC_ACODEC_G711A, // bắt buộc có, dù không truyền audio
      .vcodec_info = NULL,
      .data_cb = &cb,
      .event_handler = rtc_event_handler,
      .use_public_addr = true,
      .send_options = false,
      .keepalive = 30,
      .register_interval = 3600,
      .user_agent = "ESP32-SIP/2.0",
      // .fixed_local_port = 42568,
      // .p2p_mode  = true,
  };

  esp_rtc_handle_t h = esp_rtc_service_init(&cfg);

  if (!h) {
    ESP_LOGE(TAG, "Failed to start SIP");
    return NULL;
  }

  ESP_LOGI(TAG, "SIP client started");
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
  if (h)
    esp_rtc_service_deinit(h);
}
