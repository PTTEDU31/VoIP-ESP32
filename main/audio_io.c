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
 * AUDIO PROCESSING PARAMETERS (TUNABLE)
 **************************************************************/
// Microphone & Speaker Volume
#define MIC_SENSITIVITY         1.2f    // Độ nhạy mic (1.0 = 100%)
#define SPK_VOLUME              0.3f    // Âm lượng loa (0.0-1.0)

// AGC (Automatic Gain Control)
#define AGC_MIN                 0.5f    // Gain tối thiểu
#define AGC_MAX                 3.0f    // Gain tối đa
#define AGC_TARGET_PEAK         6000.0f // Mục tiêu peak
#define AGC_LOW_THRESHOLD       3000.0f // 0.5 * AGC_TARGET_PEAK
#define AGC_HIGH_THRESHOLD      7800.0f // 1.3 * AGC_TARGET_PEAK
#define AGC_SMOOTH_COEF         0.9f    // Hệ số làm mịn peak
#define AGC_GAIN_INCREASE       0.002f  // Tốc độ tăng gain
#define AGC_GAIN_DECREASE       0.003f  // Tốc độ giảm gain

// Spike Limiter
#define SPIKE_DELTA_LIMIT       4000    // Giới hạn delta giữa 2 sample
#define SPIKE_OVERSHOOT         0.2f    // Cho phép overshoot 20%

// Noise Profiling
#define NOISE_PROFILE_FRAMES    300     // 300 frames * 20ms = 6s calibration
#define NOISE_OUTLIER_THRESHOLD 2000.0f // Loại bỏ spike > 2000 RMS

// VAD (Voice Activity Detection)
#define VAD_OPEN_MULTIPLIER     3.5f    // Ngưỡng mở gate (x noise floor)
#define VAD_CLOSE_MULTIPLIER    2.5f    // Ngưỡng đóng gate (x noise floor)
#define VAD_OPEN_MIN_THRESHOLD  350.0f  // Ngưỡng tối thiểu để mở
#define VAD_CLOSE_MIN_THRESHOLD 250.0f  // Ngưỡng tối thiểu để đóng
#define VAD_OPEN_FRAMES         1       // Số frame để mở gate
#define VAD_CLOSE_FRAMES        20      // Số frame (400ms) để đóng gate

// Spectral Subtraction
#define NOISE_REDUCTION_FACTOR  0.4f    // Hệ số giảm nhiễu (0.0-1.0)
#define NOISE_GATE_FACTOR_STRONG 0.2f   // Giảm nhiễu tín hiệu mạnh
#define NOISE_GATE_FACTOR_MED   0.75f   // Giữ 75% tín hiệu trung bình
#define NOISE_GATE_FACTOR_WEAK  0.5f    // Giữ 50% tín hiệu yếu

// Low-Pass Filter
#define LPF_COEF_OPEN           0.75f   // Hệ số LPF khi gate mở
#define LPF_COEF_CLOSED         0.65f   // Hệ số LPF khi gate đóng

// DC Block Filter
#define DC_BLOCK_DECAY          0.995f  // Hệ số decay (0.0-1.0)
#define DC_BLOCK_INPUT          0.005f  // Hệ số input (1.0 - decay)

// Jitter Buffer
#define JITTER_BUFFER_FRAMES    8       // 8 * 20ms = 160ms buffer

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

/**************************************************************
 * NOISE PROFILING STATE
 **************************************************************/
static int s_noise_profile_count = 0;
static float s_noise_profile_sum = 0.0f;
static float s_calibrated_noise_floor = 0.0f;
static bool s_noise_calibration_done = false;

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
        pdMS_TO_TICKS(10)
    );

    if (ret != ESP_OK) {
        ESP_LOGW(TAG, "PDM read error: ret=%d bytes=%d", ret, (int)br);
    }
    if (br < PCM_BYTES) {
        // Điền phần còn thiếu bằng giá trị cuối cùng để tránh biên răng cưa
        int16_t last = (br >= (size_t)sizeof(int16_t)) ? pcm[(br/sizeof(int16_t)) - 1] : 0;
        for (size_t i = br/sizeof(int16_t); i < PCM_SAMPLES; ++i) {
            pcm[i] = last;
        }
    }

    /************** GIẢM ĐỘ NHẠY MIC NGAY ĐẦU **************/
    for (int i = 0; i < PCM_SAMPLES; i++) {
        pcm[i] = (int16_t)(pcm[i] * MIC_SENSITIVITY);
    }

    /************** DC BLOCK FILTER + PEAK DETECT (kết hợp) **************/
    float peak = 0.0f;
    for (int i = 0; i < PCM_SAMPLES; i++) {
        // DC block
        s_dc_offset = s_dc_offset * DC_BLOCK_DECAY + pcm[i] * DC_BLOCK_INPUT;
        pcm[i] -= (int16_t)s_dc_offset;
        
        // Peak detect
        float abs_v = fabsf((float)pcm[i]);
        if (abs_v > peak) peak = abs_v;
    }
    
    /************** NOISE PROFILING (3 giây đầu) - CẢI TIỆN **************/
    if (!s_noise_calibration_done) {
        // Tính RMS nhanh hơn
        float sum_sq = 0.0f;
        for (int i = 0; i < PCM_SAMPLES; i++) {
            int16_t v = pcm[i];
            sum_sq += (float)(v * v);  // Sử dụng int16 multiply nhanh hơn
        }
        float rms = sqrtf(sum_sq * (1.0f / PCM_SAMPLES));  // Nhân với reciprocal thay vì chia
        
        // Chỉ lấy samples không quá cao
        if (rms < NOISE_OUTLIER_THRESHOLD) {
            s_noise_profile_sum += rms;
            s_noise_profile_count++;
        }
        
        if (s_noise_profile_count >= NOISE_PROFILE_FRAMES) {
            s_calibrated_noise_floor = s_noise_profile_sum / s_noise_profile_count;
            s_noise_calibration_done = true;
            ESP_LOGI(TAG, "✅ Noise calibration done: floor=%.1f (RMS)", s_calibrated_noise_floor);
        } else {
            memset(data, 0xD5, G711_BYTES);
            return G711_BYTES;
        }
    }
    
    /************** SPIKE LIMITER (mềm hơn) **************/
    static int16_t prev_sample = 0;
    for (int i = 0; i < PCM_SAMPLES; i++) {
        int delta = pcm[i] - prev_sample;
        if (abs(delta) > SPIKE_DELTA_LIMIT) {
            // Soft limiting thay vì hard clamp
            float overshoot = (float)abs(delta) - SPIKE_DELTA_LIMIT;
            float limited_delta = SPIKE_DELTA_LIMIT + overshoot * SPIKE_OVERSHOOT;
            pcm[i] = prev_sample + (delta > 0 ? (int16_t)limited_delta : -(int16_t)limited_delta);
        }
        prev_sample = pcm[i];
    }

    /************** AGC (Automatic Gain Control) - OPTIMIZED **************/
    static const float AGC_SMOOTH_COEF = 0.9f;
    static const float AGC_TARGET = 6000.0f;
    static const float AGC_LOW_THRESHOLD = 3000.0f;   // 0.5 * 6000
    static const float AGC_HIGH_THRESHOLD = 7800.0f;  // 1.3 * 6000
    
    static float agc_smooth_peak = 0.0f;
    agc_smooth_peak = agc_smooth_peak * AGC_SMOOTH_COEF + peak * (1.0f - AGC_SMOOTH_COEF);
    
    if (agc_smooth_peak > 150.0f) {
        if (agc_smooth_peak < AGC_LOW_THRESHOLD) {
            s_agc_gain += 0.002f;
        } else if (agc_smooth_peak > AGC_HIGH_THRESHOLD) {
            s_agc_gain -= 0.003f;
        }
    }

    // Clamp gain
    if (s_agc_gain < AGC_MIN) s_agc_gain = AGC_MIN;
    if (s_agc_gain > AGC_MAX) s_agc_gain = AGC_MAX;

    // Áp dụng AGC với smoothing
    static float prev_agc_gain = 1.0f;
    float smooth_gain = prev_agc_gain * 0.8f + s_agc_gain * 0.2f;
    prev_agc_gain = smooth_gain;
    
    // Tối ưu hóa với integer operations
    int gain_fixed = (int)(smooth_gain * 65536.0f);  // Fixed-point 16.16
    for (int i = 0; i < PCM_SAMPLES; i++) {
        int temp = (pcm[i] * gain_fixed) >> 16;
        if (temp > 32767) temp = 32767;
        if (temp < -32768) temp = -32768;
        pcm[i] = (int16_t)temp;
    }

    /************** NOISE GATE + VAD (Voice Activity Detection) với hysteresis **************/
    static float s_noise_floor = 100.0f;  // Ước lượng noise floor động
    static int s_silence_counter = 0;
    static int s_active_counter = 0;
    
    // Sử dụng noise floor từ calibration nếu đã có
    float base_noise = s_calibrated_noise_floor > 0.0f ? s_calibrated_noise_floor : s_noise_floor;
    
    // Cập nhật noise floor động (chậm hơn)
    if (peak < base_noise * 1.1f) {
        s_noise_floor = s_noise_floor * 0.998f + peak * 0.002f;
    }
    
    // Ngưỡng VAD dựa trên calibrated noise floor (RMS-based)
    float open_threshold = base_noise * VAD_OPEN_MULTIPLIER;
    float close_threshold = base_noise * VAD_CLOSE_MULTIPLIER;
    if (open_threshold < VAD_OPEN_MIN_THRESHOLD) open_threshold = VAD_OPEN_MIN_THRESHOLD;
    if (close_threshold < VAD_CLOSE_MIN_THRESHOLD) close_threshold = VAD_CLOSE_MIN_THRESHOLD;

    static bool gate_open = false;
    
    // Reset gate sau calibration để bắt đầu ở trạng thái đóng
    static bool gate_reset_done = false;
    if (s_noise_calibration_done && !gate_reset_done) {
        gate_open = false;
        s_silence_counter = 0;
        s_active_counter = 0;
        gate_reset_done = true;
        ESP_LOGI(TAG, "🔒 Gate reset after calibration");
    }
    
    if (!gate_open) {
        if (peak > open_threshold) {
            s_active_counter++;
            if (s_active_counter >= VAD_OPEN_FRAMES) {
                gate_open = true;
                s_silence_counter = 0;
            }
        } else {
            s_active_counter = 0;
        }
    } else {
        if (peak < close_threshold) {
            s_silence_counter++;
            if (s_silence_counter >= VAD_CLOSE_FRAMES) {
                gate_open = false;
                s_active_counter = 0;
            }
        } else {
            s_silence_counter = 0;
        }
    }

    if (!gate_open) {
        // Fade-out rất chậm, giữ tín hiệu cao trong suốt
        float fade;
        if (s_silence_counter >= 18) {
            fade = 0.2f;
        } else if (s_silence_counter >= 15) {
            fade = 0.5f;
        } else if (s_silence_counter >= 12) {
            fade = 0.7f;
        } else {
            fade = 0.9f;  // Giữ 90% trong hầu hết thời gian
        }
        
        for (int i = 0; i < PCM_SAMPLES; i++) {
            pcm[i] = (int16_t)(pcm[i] * fade);
        }
        
        if (s_silence_counter >= VAD_CLOSE_FRAMES) {
            memset(data, 0xD5, G711_BYTES);
            return G711_BYTES;
        }
    } else {
        // Gate mở: spectral subtraction - OPTIMIZED
        if (s_calibrated_noise_floor > 50.0f) {
            // Precalculate thresholds
            static float noise_gate_cache = 0.0f;
            static float noise_floor_cache = 0.0f;
            
            if (noise_floor_cache != s_calibrated_noise_floor) {
                noise_floor_cache = s_calibrated_noise_floor;
                noise_gate_cache = s_calibrated_noise_floor * NOISE_REDUCTION_FACTOR;
            }
            
            float gate_2x = noise_gate_cache * 2.0f;
            int16_t gate_int = (int16_t)(noise_gate_cache * NOISE_GATE_FACTOR_STRONG);
            
            for (int i = 0; i < PCM_SAMPLES; i++) {
                int16_t v = pcm[i];
                int16_t abs_v = (v < 0) ? -v : v;
                
                if (abs_v > (int16_t)gate_2x) {
                    // Tín hiệu mạnh
                    pcm[i] = (v > 0) ? (v - gate_int) : (v + gate_int);
                } else if (abs_v > (int16_t)noise_gate_cache) {
                    // Tín hiệu trung bình: 0.75x
                    pcm[i] = (v * 3) >> 2;  // Bit shift nhanh hơn nhân 0.75
                } else {
                    // Tín hiệu yếu: 0.5x
                    pcm[i] = v >> 1;
                }
            }
        }
    }

    /************** LOW-PASS FILTER (Giảm nhiễu cao tần + smoothing) **************/
    static float s_lpf_prev = 0.0f;
    float a = gate_open ? LPF_COEF_OPEN : LPF_COEF_CLOSED;
    float b = 1.0f - a;
    for (int i = 0; i < PCM_SAMPLES; i++) {
        float filtered = a * pcm[i] + b * s_lpf_prev;
        s_lpf_prev = filtered;
        pcm[i] = (int16_t)filtered;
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
        x *= SPK_VOLUME;
        if (x > 32767.0f) x = 32767.0f;
        if (x < -32768.0f) x = -32768.0f;
        frame.pcm[i] = (int16_t)x;
    }

    // Đưa vào jitter buffer (queue). Nếu full, drop frame cũ nhất.
    if (uxQueueMessagesWaiting(s_jb_queue) >= (UBaseType_t)(JITTER_BUFFER_FRAMES - 1)) {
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
