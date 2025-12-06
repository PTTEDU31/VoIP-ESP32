/* VoIP Example

   This example code is in the Public Domain (or CC0 licensed, at your option.)

   Unless required by applicable law or agreed to in writing, this
   software is distributed on an "AS IS" BASIS, WITHOUT WARRANTIES OR
   CONDITIONS OF ANY KIND, either express or implied.
*/

#include "esp_log.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "nvs_flash.h"
#include "freertos/task.h"
#include "freertos/event_groups.h"
#include "driver/gpio.h"
#include "sip_basic.h"
#include "audio_io.h"
#if (ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(4, 1, 0))
#include "esp_netif.h"
#else
#include "tcpip_adapter.h"
#endif

#if (ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(4, 1, 0))
#include "esp_netif.h"
#else
#include "tcpip_adapter.h"
#endif

static const char *TAG = "VoIP_EXAMPLE";

#define WIFI_SSID   "DatNguyen"
#define WIFI_PWD    "11111111"
// #define SIP_URI     CONFIG_SIP_URI
// #define SIP_URI  "udp://194767_bientest:Canada0826Dec%23eRe@toronto10.voip.ms:5060"

// #define SIP_URI  "udp://1000:1234@192.168.141.14"
#define SIP_URI  "udp://1009:1234@sip.myvpn.id.vn"


/* GPIO Buttons */
#define GPIO_ANSWER         11  // Nghe máy
#define GPIO_HANGUP         13  // Cúp máy
#define GPIO_CALL_1005      12  // Gọi đến 1005

static EventGroupHandle_t wifi_event_group;
static const int WIFI_CONNECTED_BIT = BIT0;

static esp_rtc_handle_t g_sip_handle = NULL;
static bool in_call = false;

static QueueHandle_t gpio_evt_queue = NULL;

/*************************************************************
 * WiFi EVENT HANDLER
 *************************************************************/
static void wifi_event_handler(void *arg, esp_event_base_t event_base,
                               int32_t event_id, void *event_data)
{
    if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_START) {
        ESP_LOGI(TAG, "WiFi starting...");
        esp_wifi_connect();
    }

    else if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_DISCONNECTED) {
        ESP_LOGW(TAG, "WiFi disconnected → retrying...");
        esp_wifi_connect();
    }

    else if (event_base == IP_EVENT && event_id == IP_EVENT_STA_GOT_IP) {
        ip_event_got_ip_t *event = (ip_event_got_ip_t *)event_data;
        ESP_LOGI(TAG, "Got IP: " IPSTR, IP2STR(&event->ip_info.ip));

        xEventGroupSetBits(wifi_event_group, WIFI_CONNECTED_BIT);

        /*************** AUDIO IO INIT *****************/
        ESP_LOGI(TAG, "[3] Init PDM mic + MAX98357 speaker...");
        audio_io_init();
        audio_io_start();

        /*************** SIP INIT *****************/
        ESP_LOGI(TAG, "[4] Start SIP...");
        ESP_LOGI(TAG, "SIP URI: %s", SIP_URI);
        g_sip_handle = sip_basic_start(SIP_URI);

        if (!g_sip_handle) {
            ESP_LOGE(TAG, "❌ Failed to start SIP");
        } else {
            ESP_LOGI(TAG, "✔ SIP service started");
        }
    }
}

/*************************************************************
 * WiFi INIT
 *************************************************************/
static esp_err_t wifi_init(void)
{
    wifi_event_group = xEventGroupCreate();

    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());

    esp_netif_create_default_wifi_sta();

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));

    ESP_ERROR_CHECK(esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, &wifi_event_handler, NULL));
    ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, &wifi_event_handler, NULL));

    wifi_config_t wifi_config = {
        .sta = {
            .ssid = WIFI_SSID,
            .password = WIFI_PWD,
        },
    };

    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &wifi_config));
    ESP_ERROR_CHECK(esp_wifi_start());

    return ESP_OK;
}

/*************************************************************
 * GPIO INTERRUPT HANDLER (ISR)
 *************************************************************/
static void IRAM_ATTR gpio_isr_handler(void *arg)
{
    uint32_t gpio_num = (uint32_t)arg;
    xQueueSendFromISR(gpio_evt_queue, &gpio_num, NULL);
}

/*************************************************************
 * GPIO BUTTON INIT
 *************************************************************/
static void gpio_button_init(void)
{
    gpio_config_t io_conf = {
        .pin_bit_mask = (1ULL << GPIO_ANSWER) | (1ULL << GPIO_HANGUP) | (1ULL << GPIO_CALL_1005),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_NEGEDGE,  // Ngắt cạnh xuống (nhấn button)
    };
    gpio_config(&io_conf);
    
    /* Tạo queue để nhận event từ ISR */
    gpio_evt_queue = xQueueCreate(10, sizeof(uint32_t));
    
    /* Install GPIO ISR service */
    gpio_install_isr_service(0);
    
    /* Gắn handler cho từng GPIO (IDF 5.x API) */
    gpio_isr_handler_add(GPIO_ANSWER, gpio_isr_handler, (void *)GPIO_ANSWER);
    gpio_isr_handler_add(GPIO_HANGUP, gpio_isr_handler, (void *)GPIO_HANGUP);
    gpio_isr_handler_add(GPIO_CALL_1005, gpio_isr_handler, (void *)GPIO_CALL_1005);
    
    ESP_LOGI(TAG, "GPIO interrupt: %d=Answer, %d=Hangup, %d=Call1003", 
             GPIO_ANSWER, GPIO_HANGUP, GPIO_CALL_1005);
}

/*************************************************************
 * BUTTON TASK - Xử lý event từ interrupt
 *************************************************************/
static void button_task(void *arg)
{
    uint32_t gpio_num;
    
    while (1) {
        /* Chờ event từ ISR */
        if (xQueueReceive(gpio_evt_queue, &gpio_num, portMAX_DELAY)) {
            
            /* Debounce: đợi 50ms */
            vTaskDelay(50 / portTICK_PERIOD_MS);
            
            /* Kiểm tra lại trạng thái (phải vẫn LOW) */
            if (gpio_get_level(gpio_num) == 0) {
                
                if (gpio_num == GPIO_ANSWER) {
                    /* GPIO 11: Answer */
                    if (g_sip_handle) {
                        ESP_LOGI(TAG, "✅ Button: Answer");
                        ESP_LOGI(TAG, "🔗 SIP Handle: %p", g_sip_handle);
                        sip_basic_answer(g_sip_handle);
                        in_call = true;
                    } else {
                        ESP_LOGW(TAG, "❌ Cannot answer: SIP not initialized");
                    }
                }
                else if (gpio_num == GPIO_HANGUP) {
                    /* GPIO 13: Hangup */
                    if (g_sip_handle && in_call) {
                        ESP_LOGI(TAG, "❌ Button: Hangup");
                        ESP_LOGI(TAG, "🔗 SIP Handle: %p", g_sip_handle);
                        sip_basic_hangup(g_sip_handle);
                        in_call = false;
                    } else {
                        ESP_LOGW(TAG, "❌ Cannot hangup: SIP=%p, in_call=%d", g_sip_handle, in_call);
                    }
                }
                else if (gpio_num == GPIO_CALL_1005) {
                    /* GPIO 12: Call 1005 */
                    if (g_sip_handle && !in_call) {
                        ESP_LOGI(TAG, "📞 Button: Call 1005");
                        ESP_LOGI(TAG, "🔗 SIP Handle: %p", g_sip_handle);
                        ESP_LOGI(TAG, "📤 Making call to 1005...");
                        sip_basic_call(g_sip_handle, "1005");
                        in_call = true;
                    } else {
                        ESP_LOGW(TAG, "❌ Cannot call: SIP=%p, in_call=%d", g_sip_handle, in_call);
                    }
                }
            }
        }
    }
}

/*************************************************************
 * MAIN
 *************************************************************/
void app_main(void)
{
    /*************** NVS *****************/
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES ||
        ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ESP_ERROR_CHECK(nvs_flash_init());
    }

    ESP_LOGI(TAG, "=== ESP32 VoIP (PDM MIC + MAX98357 SPEAKER) ===");

    /*************** WiFi *****************/
    ESP_LOGI(TAG, "[1] WiFi init...");
    wifi_init();

    ESP_LOGI(TAG, "[2] Wait IP...");
    ESP_LOGI(TAG, "Audio and SIP will start automatically when WiFi gets IP...");

    /*************** GPIO BUTTONS *****************/
    ESP_LOGI(TAG, "[3] Init GPIO buttons...");
    gpio_button_init();
    
    xTaskCreate(button_task, "button_task", 4096, NULL, 5, NULL);

    /*************** LOOP *****************/
    while (1) {
        vTaskDelay(10000 / portTICK_PERIOD_MS);
        ESP_LOGI(TAG, "VoIP running...");
    }
}