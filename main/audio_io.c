#include "audio_io.h"

#include <string.h>
#include <math.h>

#include "driver/i2s_pdm.h"
#include "driver/i2s_std.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "esp_log.h"
#include "hal/i2s_types.h"

// Nếu bạn đã tích hợp RNNoise, bỏ comment dòng dưới và link lib rnnoise:
// #include "rnnoise.h"

static const char *TAG = "AUDIO_IO";

/**************************************************************
 * AUDIO CONFIG
 **************************************************************/
#define SAMPLE_RATE     8000
#define FRAME_MS        20
#define PCM_SAMPLES     (SAMPLE_RATE * FRAME_MS / 1000)   // 160
#define PCM_BYTES       (PCM_SAMPLES * sizeof(int16_t))   // 320 bytes PCM16
#define G711_BYTES      (PCM_SAMPLES)                     // 160 bytes G711A

/**************************************************************
 * GPIO (CHỈNH THEO HARDWARE)
 **************************************************************/
#define PDM_CLK_GPIO    14
#define PDM_DIN_GPIO    15

#define SPK_BCLK_GPIO   17
#define SPK_WS_GPIO     16
#define SPK_DOUT_GPIO   18

/**************************************************************
 * HANDLE & STATE
 **************************************************************/
static i2s_chan_handle_t pdm_rx = NULL;
static i2s_chan_handle_t spk_tx = NULL;

static TaskHandle_t spk_task_hdl = NULL;

/**************************************************************
 * RNNOISE HOOK (OPTIONAL)
 **************************************************************/
// Nếu dùng RNNoise thực sự:
// static DenoiseState *rnnoise_state = NULL;
//
// static void rnnoise_init_if_needed(void)
// {
//     if (!rnnoise_state) {
//         rnnoise_state = rnnoise_create();
//         ESP_LOGI(TAG, "RNNoise initialized");
//     }
// }
//
// static void rnnoise_process_frame(int16_t *pcm, int samples)
// {
//     rnnoise_init_if_needed();
//
//     // RNNoise chuẩn nhận frame 480 mẫu @48kHz.
//     // Ở đây 8kHz, bạn có thể resample hoặc dùng approach khác.
//     // Để đơn giản, demo này chỉ là hook, tùy bạn mở rộng.
// }

/**************************************************************
 * JITTER BUFFER CHO PLAYBACK (SIP → LOA)
 *  - Hình thức: FreeRTOS queue, mỗi phần tử là 1 frame PCM16 (20ms)
 **************************************************************/
#define JITTER_BUFFER_FRAMES   8  // 8 * 20ms = 160ms buffer target

typedef struct {
    int16_t pcm[PCM_SAMPLES];
    int     samples;
} pcm_frame_t;

static QueueHandle_t s_jb_queue = NULL;

/**************************************************************
 * G.711 A-law encode / decode
 **************************************************************/
static uint8_t linear2alaw(int16_t pcm)
{
    uint8_t sign = 0;
    uint8_t exponent = 0;
    uint8_t mantissa = 0;
    uint8_t alaw = 0;

    int16_t sample = pcm;

    if (sample < 0) {
        sample = -sample;
        sign = 0x80;
    }

    if (sample > 0x7FF) sample = 0x7FF;
    sample += 0x84;

    if (sample >= 0x400) exponent = 7;
    else if (sample >= 0x200) exponent = 6;
    else if (sample >= 0x100) exponent = 5;
    else if (sample >= 0x080) exponent = 4;
    else if (sample >= 0x040) exponent = 3;
    else if (sample >= 0x020) exponent = 2;
    else if (sample >= 0x010) exponent = 1;
    else exponent = 0;

    mantissa = (sample >> (exponent + 3)) & 0x0F;

    alaw = sign | (exponent << 4) | mantissa;

    return alaw ^ 0xD5;
}

static int16_t alaw2linear(uint8_t a)
{
    a ^= 0xD5;

    int sign     = a & 0x80;
    int exponent = (a >> 4) & 0x07;
    int mantissa = a & 0x0F;

    int sample = (mantissa << 4) + 8;

    if (exponent != 0) {
        sample += 0x100;
        sample <<= (exponent - 1);
    }

    return sign ? -sample : sample;
}

/**************************************************************
 * TX PATH: PDM → PCM → (DC FILTER + AGC + NOISE GATE + RNNoise) → G.711A
 **************************************************************/
static float s_dc_offset = 0.0f;
static float s_agc_gain  = 1.0f;
#define AGC_MIN           0.2f
#define AGC_MAX           3.0f

// chỉnh volume output cho loa (post-decode)
static float s_spk_volume = 0.3f;   // 0.3 = 30% (giảm độ to)

int audio_io_fill_g711(unsigned char *data, int max_len)
{
    if (!pdm_rx) {
        ESP_LOGW(TAG, "PDM not initialized");
        return 0;
    }

    if (max_len < G711_BYTES) {
        ESP_LOGW(TAG, "Buffer too small: %d (need %d)", max_len, G711_BYTES);
        return 0;
    }

    int16_t pcm[PCM_SAMPLES];
    size_t br = 0;
    esp_err_t ret = i2s_channel_read(
        pdm_rx,
        pcm,
        PCM_BYTES,
        &br,
        pdMS_TO_TICKS(5)
    );

    if (ret != ESP_OK || br != PCM_BYTES) {
        // Không đọc được full frame thì không gửi
        ESP_LOGW(TAG, "PDM read error: ret=%d bytes=%d", ret, (int)br);
        return 0;
    }

    /************** DC BLOCK FILTER **************/
    for (int i = 0; i < PCM_SAMPLES; i++) {
        s_dc_offset = s_dc_offset * 0.995f + pcm[i] * 0.005f;
        pcm[i] -= (int16_t)s_dc_offset;
    }

    /************** SIMPLE PEAK DETECT **************/
    float peak = 0.0f;
    for (int i = 0; i < PCM_SAMPLES; i++) {
        float v = (float)pcm[i];
        if (fabsf(v) > peak) peak = fabsf(v);
    }

    /************** AGC (Automatic Gain Control) **************/
    if (peak < 2000.0f) {
        s_agc_gain += 0.005f;   // tăng gain nếu tín hiệu yếu
    } else if (peak > 8000.0f) {
        s_agc_gain -= 0.005f;   // giảm gain nếu tín hiệu mạnh
    }

    if (s_agc_gain < AGC_MIN) s_agc_gain = AGC_MIN;
    if (s_agc_gain > AGC_MAX) s_agc_gain = AGC_MAX;

    for (int i = 0; i < PCM_SAMPLES; i++) {
        float x = pcm[i] * s_agc_gain;
        if (x > 32767.0f) x = 32767.0f;
        if (x < -32768.0f) x = -32768.0f;
        pcm[i] = (int16_t)x;
    }

    /************** NOISE GATE **************/
    if (peak < 500.0f) {
        // Gần như im lặng → gửi frame "silent"
        memset(data, 0xD5, G711_BYTES);  // 0xD5 là code silence phổ biến trong G711A
        return G711_BYTES;
    }

    /************** OPIONAL: RNNoise NOISE SUPPRESSION **************/
    // Nếu bạn tích hợp RNNoise, có thể gọi:
    // rnnoise_process_frame(pcm, PCM_SAMPLES);

    /************** G711A ENCODE **************/
    for (int i = 0; i < PCM_SAMPLES; i++) {
        data[i] = linear2alaw(pcm[i]);
    }

    return G711_BYTES;
}

/**************************************************************
 * RX PATH: G.711A (SIP) → JITTER BUFFER → SPEAKER TASK → I2S
 **************************************************************/
int audio_io_play_g711(const unsigned char *data, int len)
{
    if (!spk_tx || !s_jb_queue) {
        ESP_LOGW(TAG, "Speaker or jitter buffer not ready");
        return 0;
    }

    if (len < G711_BYTES) {
        ESP_LOGW(TAG, "Received short G711 frame: %d", len);
        return 0;
    }

    pcm_frame_t frame = {0};
    frame.samples = PCM_SAMPLES;

    // Decode G711A -> PCM16
    for (int i = 0; i < PCM_SAMPLES; i++) {
        float x = (float)alaw2linear(data[i]);
        x *= s_spk_volume;
        if (x > 32767.0f) x = 32767.0f;
        if (x < -32768.0f) x = -32768.0f;
        frame.pcm[i] = (int16_t)x;
    }

    // Đưa vào jitter buffer (queue). Nếu full, drop frame cũ nhất.
    if (uxQueueMessagesWaiting(s_jb_queue) >= (JITTER_BUFFER_FRAMES - 1)) {
        // Drop 1 frame để tránh overflow
        pcm_frame_t dummy;
        xQueueReceive(s_jb_queue, &dummy, 0);
    }

    if (xQueueSend(s_jb_queue, &frame, 0) != pdPASS) {
        ESP_LOGW(TAG, "Jitter buffer full, drop frame");
        return 0;
    }

    return len;
}

/**************************************************************
 * SPEAKER TASK – ĐỌC JITTER BUFFER VỚI TỐC ĐỘ CỐ ĐỊNH 20ms/FRAME
 **************************************************************/
static void speaker_task(void *arg)
{
    pcm_frame_t frame;
    TickType_t frame_ticks = pdMS_TO_TICKS(FRAME_MS);

    ESP_LOGI(TAG, "Speaker task started, frame_ticks=%d", (int)frame_ticks);

    while (1) {
        // Nếu buffer trống, đợi 1 frame interval rồi tiếp
        if (xQueueReceive(s_jb_queue, &frame, frame_ticks) == pdPASS) {
            size_t bw = 0;
            esp_err_t ret = i2s_channel_write(
                spk_tx,
                frame.pcm,
                frame.samples * sizeof(int16_t),
                &bw,
                portMAX_DELAY
            );
            if (ret != ESP_OK) {
                ESP_LOGW(TAG, "Speaker write error: %d", ret);
            }
        } else {
            // Không có frame – phát im lặng để tránh click
            int16_t silence[PCM_SAMPLES] = {0};
            size_t bw;
            i2s_channel_write(spk_tx, silence, PCM_BYTES, &bw, portMAX_DELAY);
        }
    }
}

/**************************************************************
 * INIT HARDWARE
 **************************************************************/
esp_err_t audio_io_init(void)
{
    /**************** MIC PDM RX *******************/
    i2s_chan_config_t mic_cfg = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_0, I2S_ROLE_MASTER);
    ESP_ERROR_CHECK(i2s_new_channel(&mic_cfg, NULL, &pdm_rx));

    i2s_pdm_rx_config_t pdm_cfg = {
        .clk_cfg  = I2S_PDM_RX_CLK_DEFAULT_CONFIG(SAMPLE_RATE),
        .slot_cfg = I2S_PDM_RX_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_16BIT,I2S_SLOT_MODE_MONO),
        .gpio_cfg = {
            .clk = PDM_CLK_GPIO,
            .din = PDM_DIN_GPIO,
        },
    };

    ESP_ERROR_CHECK(i2s_channel_init_pdm_rx_mode(pdm_rx, &pdm_cfg));
    ESP_ERROR_CHECK(i2s_channel_enable(pdm_rx));

    /**************** SPEAKER MAX98357 *****************/
    i2s_chan_config_t spk_cfg = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_1, I2S_ROLE_MASTER);
    ESP_ERROR_CHECK(i2s_new_channel(&spk_cfg, &spk_tx, NULL));

    i2s_std_config_t tx_cfg = {
        .clk_cfg  = I2S_STD_CLK_DEFAULT_CONFIG(SAMPLE_RATE),
        .slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(
            I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_MONO
        ),
        .gpio_cfg = {
            .mclk = I2S_GPIO_UNUSED,
            .bclk = SPK_BCLK_GPIO,
            .ws   = SPK_WS_GPIO,
            .dout = SPK_DOUT_GPIO,
            .din  = I2S_GPIO_UNUSED,
        },
    };

    ESP_ERROR_CHECK(i2s_channel_init_std_mode(spk_tx, &tx_cfg));
    ESP_ERROR_CHECK(i2s_channel_enable(spk_tx));

    /**************** JITTER BUFFER *****************/
    s_jb_queue = xQueueCreate(JITTER_BUFFER_FRAMES, sizeof(pcm_frame_t));
    if (!s_jb_queue) {
        ESP_LOGE(TAG, "Failed to create jitter buffer queue");
        return ESP_FAIL;
    }

    ESP_LOGI(TAG, "Audio IO initialized (PDM mic + MAX98357 speaker + JB)");
    return ESP_OK;
}

/**************************************************************
 * START / STOP
 **************************************************************/
esp_err_t audio_io_start(void)
{
    if (!spk_task_hdl) {
        xTaskCreatePinnedToCore(
            speaker_task,
            "spk_task",
            4096,
            NULL,
            5,
            &spk_task_hdl,
            0
        );
    }
    return ESP_OK;
}

esp_err_t audio_io_stop(void)
{
    if (spk_task_hdl) {
        vTaskDelete(spk_task_hdl);
        spk_task_hdl = NULL;
    }
    if (s_jb_queue) {
        vQueueDelete(s_jb_queue);
        s_jb_queue = NULL;
    }
    return ESP_OK;
}
