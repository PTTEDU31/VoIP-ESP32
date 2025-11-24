#pragma once

#include "esp_rtc.h"

#ifdef __cplusplus
extern "C" {
#endif

esp_rtc_handle_t sip_basic_start(const char *uri);
void sip_basic_call(esp_rtc_handle_t h, const char *remote_uri);
void sip_basic_answer(esp_rtc_handle_t h);
void sip_basic_hangup(esp_rtc_handle_t h);
void sip_basic_stop(esp_rtc_handle_t h);

#ifdef __cplusplus
}
#endif
