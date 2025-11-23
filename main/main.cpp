#include "asio.hpp"
#include "freertos/FreeRTOS.h"
#include "freertos/event_groups.h"
#include "freertos/task.h"

#include "driver/gpio.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "esp_system.h"
#include "esp_wifi.h"
#include "nvs_flash.h"

#include "sip_client/asio_udp_client.h"
#include "sip_client/mbedtls_md5.h"
#include "sip_client/sip_client.h"
#include "sip_client/sip_client_event.h"
#include "sip_client/sip_client_event_handler.h"

static EventGroupHandle_t wifi_event_group;
static const int CONNECTED_BIT = BIT0;

using SipClientT = SipClient<AsioUdpClient, MbedtlsMd5>;
static const char *TAG = "SIP_MAIN";

asio::io_context io(1);     // ⭐ IMPORTANT: GLOBAL io_context

// ============================================================
// Helper lấy IP
// ============================================================
static std::string ip_to_string(const esp_ip4_addr_t *ip)
{
    char buf[20];
    sprintf(buf, IPSTR, IP2STR(ip));
    return std::string(buf);
}

SipClientT *g_client = nullptr;

// ============================================================
// WiFi handler
// ============================================================
extern "C" void wifi_handler(void *arg, esp_event_base_t eb, int32_t id,
                             void *data) {

    if (eb == WIFI_EVENT && id == WIFI_EVENT_STA_START) {
        esp_wifi_connect();
    }
    else if (eb == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
        esp_wifi_connect();
        xEventGroupClearBits(wifi_event_group, CONNECTED_BIT);
    }
    else if (eb == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {

        ip_event_got_ip_t *event = (ip_event_got_ip_t *)data;

        std::string my_ip = ip_to_string(&event->ip_info.ip);
        ESP_LOGI(TAG, "My IP: %s", my_ip.c_str());

        if (g_client) g_client->set_my_ip(my_ip);

        xEventGroupSetBits(wifi_event_group, CONNECTED_BIT);
    }
}

void wifi_init(const char *ssid, const char *pass)
{
    wifi_event_group = xEventGroupCreate();

    esp_netif_init();
    esp_event_loop_create_default();
    esp_netif_create_default_wifi_sta();

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    esp_wifi_init(&cfg);

    wifi_config_t wc{};
    strcpy((char *)wc.sta.ssid, ssid);
    strcpy((char *)wc.sta.password, pass);

    esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, wifi_handler, NULL);
    esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, wifi_handler, NULL);

    esp_wifi_set_mode(WIFI_MODE_STA);
    esp_wifi_set_config(WIFI_IF_STA, &wc);
    esp_wifi_start();
}

// ============================================================
// SIP Task
// ============================================================
void sip_task(void *arg)
{
    SipClientT *client = (SipClientT *)arg;

    for (;;) {

        xEventGroupWaitBits(wifi_event_group, CONNECTED_BIT, false, true,
                            portMAX_DELAY);

        if (!client->is_initialized()) {
            ESP_LOGI(TAG, "[SIP] Initializing...");
            if (client->init()) {
                ESP_LOGI(TAG, "[SIP] REGISTER sent!");
            } else {
                ESP_LOGE(TAG, "[SIP] Init failed!");
            }
        }

        // ⭐ Run ASIO events
        io.run();
        io.restart();

        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

// ============================================================
// BUTTON TASK – gọi đến 5005
// ============================================================
void button_task(void *arg)
{
    SipClientT *client = (SipClientT *)arg;

    gpio_config_t io_conf = {};
    io_conf.intr_type = GPIO_INTR_DISABLE;
    io_conf.mode = GPIO_MODE_INPUT;
    io_conf.pin_bit_mask = (1ULL << GPIO_NUM_6);
    io_conf.pull_down_en = GPIO_PULLDOWN_DISABLE;
    io_conf.pull_up_en = GPIO_PULLUP_ENABLE;
    gpio_config(&io_conf);

    bool last = true;
    bool pressed = false;

    for (;;) {

        xEventGroupWaitBits(wifi_event_group, CONNECTED_BIT, false, true,
                            portMAX_DELAY);

        bool now = gpio_get_level(GPIO_NUM_6);

        if (last == true && now == false && !pressed) {
            ESP_LOGI(TAG, "Nút bấm → Gọi đến 5005");

            if (client->is_initialized()) {
                client->request_ring("5005", "ESP32");

            } else {
                ESP_LOGW(TAG, "SIP client chưa init");
            }

            pressed = true;
        }

        if (now == true)
            pressed = false;

        last = now;
        vTaskDelay(pdMS_TO_TICKS(50));
    }
}

// ============================================================
// MAIN
// ============================================================
extern "C" void app_main(void)
{
    nvs_flash_init();
    wifi_init("HIEN TRA_1", "hientra1973");

    static SipClientT client(
        io,
        "194767_bientest",
        "Canada0826Dec#eRe",
        "toronto10.voip.ms",
        "5060",
        ""   // my_ip sẽ được set khi WiFi có IP
    );

    g_client = &client;

    client.set_event_handler([](SipClientT &, const SipClientEvent &ev) {
        switch (ev.event) {

        case SipClientEvent::Event::CALL_START:
            ESP_LOGI(TAG, "[EVENT] CALL START");
            break;

        case SipClientEvent::Event::CALL_END:
            ESP_LOGI(TAG, "[EVENT] CALL END");
            break;

        case SipClientEvent::Event::CALL_CANCELLED:
            ESP_LOGI(TAG, "[EVENT] CALL CANCELLED");
            break;

        case SipClientEvent::Event::BUTTON_PRESS:
            ESP_LOGI(TAG, "[EVENT] BUTTON PRESS: %c", ev.button_signal);
            break;

        default:
            ESP_LOGI(TAG, "[EVENT] UNKNOWN");
            break;
        }
    });

    xTaskCreatePinnedToCore(sip_task, "sip_task", 8192, &client, 5, NULL, 0);
    xTaskCreatePinnedToCore(button_task, "button_task", 4096, &client, 4, NULL, 1);
}
