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
#include "board.h"

#if (ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(4, 1, 0))
#include "esp_netif.h"
#else
#include "tcpip_adapter.h"
#endif

static const char *TAG = "VoIP_EXAMPLE";

#define WIFI_SSID   CONFIG_WIFI_SSID
#define WIFI_PWD    CONFIG_WIFI_PASSWORD
// #define SIP_URI     CONFIG_SIP_URI
// #define SIP_URI  "udp://194767_bientPest:Canada0826Dec%23eRe@toronto10.voip.ms:5060"

// #define SIP_URI  "udp://1000:1234@192.168.141.14"
// #define SIP_URI  "udp://bientest:Nov2732%a@exact-a30c2ccd3196.sip.signalwire.com"
// #define SIP_URI  "tcp://bientest:Nov2732%a@sip.linphone.org:5060"
#define SIP_URI  "tcp://1002:1234@sip.myvpn.id.vn:5060"


/* GPIO Buttons */
#define GPIO_ANSWER_1       0   // Nghe máy (phím 0)
#define GPIO_ANSWER_2       1  // Nghe máy (phím 11)
#define GPIO_HANGUP         3  // Cúp máy
#define GPIO_CALL_1003      2  // Gọi đến 1003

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

        /*************** AUDIO BOARD INIT *****************/
        ESP_LOGI(TAG, "[3] Init Audio Board (ES7210 + MAX98357)...");
        audio_board_handle_t board_handle = audio_board_init();
        if (board_handle == NULL) {
            ESP_LOGE(TAG, "❌ Failed to initialize audio board");
            return;
        }
        ESP_LOGI(TAG, "✔ Audio board initialized");

        /*************** AUDIO IO INIT *****************/
        ESP_LOGI(TAG, "[4] Init Audio I/O pipelines...");
        
        esp_err_t audio_ret = audio_io_init();
        if (audio_ret != ESP_OK) {
            ESP_LOGE(TAG, "❌ Failed to initialize audio I/O: %s", esp_err_to_name(audio_ret));
        } else {
            ESP_LOGI(TAG, "✔ Audio I/O initialized successfully");
        }

        /*************** SIP INIT *****************/
        ESP_LOGI(TAG, "[5] Start SIP...");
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
            .ssid = CONFIG_WIFI_SSID,
            .password = CONFIG_WIFI_PASSWORD,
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
        .pin_bit_mask = (1ULL << GPIO_ANSWER_1) | (1ULL << GPIO_ANSWER_2) | (1ULL << GPIO_HANGUP) | (1ULL << GPIO_CALL_1003),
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
    gpio_isr_handler_add(GPIO_ANSWER_1, gpio_isr_handler, (void *)GPIO_ANSWER_1);
    gpio_isr_handler_add(GPIO_ANSWER_2, gpio_isr_handler, (void *)GPIO_ANSWER_2);
    gpio_isr_handler_add(GPIO_HANGUP, gpio_isr_handler, (void *)GPIO_HANGUP);
    gpio_isr_handler_add(GPIO_CALL_1003, gpio_isr_handler, (void *)GPIO_CALL_1003);
    
    ESP_LOGI(TAG, "GPIO interrupt: %d/%d=Answer, %d=Hangup, %d=Call1003", 
             GPIO_ANSWER_1, GPIO_ANSWER_2, GPIO_HANGUP, GPIO_CALL_1003);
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
                
                if (gpio_num == GPIO_ANSWER_1 || gpio_num == GPIO_ANSWER_2) {
                    /* GPIO 0 hoặc 11: Answer */
                    if (g_sip_handle) {
                        ESP_LOGI(TAG, "🟢 Button: Answer (GPIO %lu)", gpio_num);
                        sip_basic_answer(g_sip_handle);
                        // Start audio pipelines
                        audio_io_mic_start();
                        audio_io_spk_start();
                        in_call = true;
                    }
                }
                else if (gpio_num == GPIO_HANGUP) {
                    /* GPIO 13: Hangup */
                    if (g_sip_handle && in_call) {
                        ESP_LOGI(TAG, "🔴 Button: Hangup");
                        sip_basic_hangup(g_sip_handle);
                        // Stop audio pipelines
                        audio_io_mic_stop();
                        audio_io_spk_stop();
                        in_call = false;
                    }
                }
                else if (gpio_num == GPIO_CALL_1003) {
                    /* GPIO 12: Call 1003 */
                    if (g_sip_handle && !in_call) {
                        ESP_LOGI(TAG, "📞 Button: Call jkorenzvit");
                        sip_basic_call(g_sip_handle, "1006");
                        // Start audio pipelines
                        audio_io_mic_start();
                        audio_io_spk_start();
                        in_call = true;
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

    ESP_LOGI(TAG, "=== ESP32 VoIP (ES7210 MIC + MAX98357 SPEAKER) ===");

    // /*************** GPIO 10 INIT *****************/
    // ESP_LOGI(TAG, "[1] Init GPIO 10...");
    // gpio_config_t io_conf_gpio10 = {
    //     .pin_bit_mask = (1ULL << 10),
    //     .mode = GPIO_MODE_OUTPUT,
    //     .pull_up_en = GPIO_PULLUP_DISABLE,
    //     .pull_down_en = GPIO_PULLDOWN_DISABLE,
    //     .intr_type = GPIO_INTR_DISABLE,
    // };
    // gpio_config(&io_conf_gpio10);
    // gpio_set_level(10, 1);
    // ESP_LOGI(TAG, "✔ GPIO 10 set HIGH");

    /*************** WiFi *****************/
    ESP_LOGI(TAG, "[2] WiFi init...");
    wifi_init();

    ESP_LOGI(TAG, "Wait IP...");
    ESP_LOGI(TAG, "Audio board and SIP will start automatically when WiFi gets IP...");

    /*************** GPIO BUTTONS *****************/
    ESP_LOGI(TAG, "[6] Init GPIO buttons...");
    gpio_button_init();
    
    xTaskCreate(button_task, "button_task", 4096, NULL, 5, NULL);

    /*************** LOOP *****************/
    while (1) {
        vTaskDelay(10000 / portTICK_PERIOD_MS);
        ESP_LOGI(TAG, "VoIP running...");
    }
}