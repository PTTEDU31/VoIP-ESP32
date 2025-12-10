/*
 * Audio I/O Module
 * MIC: ES7210 (48k) -> NS (noise suppression) -> Resample (48k->8k) -> G711 Encode -> Queue
 * SPK: Queue -> G711 Decode -> Resample (8k->16k) -> MAX98357 (16k)
 */

#include "esp_log.h"
#include "audio_io.h"
#include "audio_pipeline.h"
#include "audio_element.h"
#include "audio_mem.h"
#include "i2s_stream.h"
#include "filter_resample.h"
#include "g711_encoder.h"
#include "g711_decoder.h"
#include "freertos/queue.h"
#include "board.h"
// #include "esp_gmf_aec.h"  // Removed AEC
#include "esp_heap_caps.h"
#include <string.h>
#include <stdio.h>
#include <stdlib.h>

static const char *TAG = "AUDIO_IO";

// Logging enabled

// Global handles
static audio_pipeline_handle_t g_mic_pipeline = NULL;
static audio_pipeline_handle_t g_spk_pipeline = NULL;

// Statistics tracking
static struct {
    uint32_t total_frames;
    uint32_t total_bytes;
    uint32_t dropped_frames;
    uint32_t last_timestamp_ms;
    uint32_t first_timestamp_ms;
    uint32_t min_interval_ms;
    uint32_t max_interval_ms;
    uint32_t interval_sum_ms;
    bool first_frame;
} g_mic_stats = {0};

// MIC pipeline elements
static audio_element_handle_t g_mic_i2s = NULL;
static audio_element_handle_t g_mic_ns = NULL;        // Noise Suppression element
static audio_element_handle_t g_mic_resample = NULL;
static audio_element_handle_t g_mic_g711_enc = NULL;

// SPK pipeline elements
static audio_element_handle_t g_spk_g711_dec = NULL;
static audio_element_handle_t g_spk_resample = NULL;
static audio_element_handle_t g_spk_i2s = NULL;

// Separate queues for MIC and SPK to avoid loop
static QueueHandle_t g_mic_queue = NULL;  // MIC -> SIP (outgoing audio)
static QueueHandle_t g_spk_queue = NULL;  // SIP -> SPK (incoming audio)
static const int G711_QUEUE_SIZE = 64;  // 64 frame items
static const int G711_FRAME_SIZE = 160;  // G711 frame size at 8kHz (20ms)

// Throttle logging - only log every 5 seconds
static uint32_t g_last_q_read_log = 0;
static uint32_t g_last_q_write_log = 0;
static const uint32_t LOG_INTERVAL_MS = 5000;  // 5 seconds

// Noise Suppression parameters
#define NS_FRAME_SIZE 1920       // 20ms at 48kHz stereo (480 samples * 2 channels * 2 bytes)
#define NS_NOISE_GATE_THRESHOLD 500   // Threshold for noise gate
#define NS_GAIN_REDUCTION 0.3f   // Gain reduction factor for noise suppression

// NS state variables
static float g_ns_prev_sample_l = 0.0f;
static float g_ns_prev_sample_r = 0.0f;

static bool should_log(uint32_t *last_log_time) {
    uint32_t now = esp_log_timestamp();
    if (now - *last_log_time >= LOG_INTERVAL_MS) {
        *last_log_time = now;
        return true;
    }
    return false;
}

/**
 * @brief Clear all items from a queue
 */
static void clear_queue(QueueHandle_t queue)
{
    if (!queue) {
        return;
    }
    
    uint8_t dummy_buffer[G711_FRAME_SIZE];
    int cleared_items = 0;
    
    // Clear all items from queue
    while (xQueueReceive(queue, dummy_buffer, 0) == pdTRUE) {
        cleared_items++;
    }
    
    if (cleared_items > 0) {
        printf("[I] %s: Cleared %d items from queue\n", TAG, cleared_items);
    }
}

/**
 * @brief Simple high-pass filter to remove low frequency noise
 */
static float high_pass_filter(float input, float *prev_sample, float cutoff_freq, float sample_rate)
{
    // Simple high-pass filter: y[n] = a * (y[n-1] + x[n] - x[n-1])
    // where a = RC / (RC + dt), RC = 1 / (2 * pi * cutoff_freq)
    float dt = 1.0f / sample_rate;
    float rc = 1.0f / (2.0f * 3.14159f * cutoff_freq);
    float alpha = rc / (rc + dt);
    
    static float prev_output_l = 0.0f, prev_output_r = 0.0f;
    float *prev_output = (prev_sample == &g_ns_prev_sample_l) ? &prev_output_l : &prev_output_r;
    
    float output = alpha * (*prev_output + input - *prev_sample);
    *prev_sample = input;
    *prev_output = output;
    
    return output;
}

/**
 * @brief Simple noise gate
 */
static float noise_gate(float input, float threshold)
{
    float abs_input = (input < 0) ? -input : input;
    if (abs_input < threshold) {
        return input * NS_GAIN_REDUCTION;  // Reduce gain for low amplitude signals
    }
    return input;
}

/**
 * @brief Noise suppression processing function
 */
static int ns_process(audio_element_handle_t self, char *in_buffer, int in_len)
{
    if (in_len < NS_FRAME_SIZE) {
        return in_len;  // Not enough data to process
    }
    
    int16_t *samples = (int16_t *)in_buffer;
    int num_samples = in_len / sizeof(int16_t);
    
    // Process stereo samples (L, R, L, R, ...)
    for (int i = 0; i < num_samples; i += 2) {
        if (i + 1 < num_samples) {
            // Left channel
            float left = (float)samples[i];
            left = high_pass_filter(left, &g_ns_prev_sample_l, 80.0f, 16000.0f);  // 80Hz cutoff at 48kHz
            left = noise_gate(left, NS_NOISE_GATE_THRESHOLD);
            samples[i] = (int16_t)left;
            
            // Right channel  
            float right = (float)samples[i + 1];
            right = high_pass_filter(right, &g_ns_prev_sample_r, 80.0f, 16000.0f);  // 80Hz cutoff at 48kHz
            right = noise_gate(right, NS_NOISE_GATE_THRESHOLD);
            samples[i + 1] = (int16_t)right;
        }
    }
    
    return in_len;
}

/**
 * @brief NS element process callback
 */
static audio_element_err_t ns_process_cb(audio_element_handle_t self, char *buffer, int len)
{
    int processed_len = ns_process(self, buffer, len);
    return processed_len;
}

/**
 * @brief Queue read function for SPK pipeline (reads from SPK queue)
 */
static int spk_queue_read(audio_element_handle_t el, char *buf, int len, TickType_t wait_time, void *ctx)
{
    if (!g_spk_queue) {
        return 0;
    }
    
    uint8_t frame[G711_FRAME_SIZE];
    if (xQueueReceive(g_spk_queue, frame, wait_time) == pdTRUE) {
        int frame_len = (len < G711_FRAME_SIZE) ? len : G711_FRAME_SIZE;
        memcpy(buf, frame, frame_len);
        
        // Log dữ liệu đọc từ SPK queue - throttled every 5 seconds
        if (should_log(&g_last_q_read_log)) {
            // ESP_LOGI(TAG, "SPK_Q_READ: %d bytes", frame_len);
        }
        
        return frame_len;
    }
    return 0;
}

/**
 * @brief Queue write function for MIC pipeline (writes to MIC queue)
 */
static int mic_queue_write(audio_element_handle_t el, char *buf, int len, TickType_t wait_time, void *ctx)
{
    if (!g_mic_queue) {
        return 0;
    }
    
    // Update statistics
    uint32_t now_ms = esp_log_timestamp();
    
    if (g_mic_stats.first_frame) {
        g_mic_stats.first_frame = false;
        g_mic_stats.first_timestamp_ms = now_ms;
        g_mic_stats.last_timestamp_ms = now_ms;
        g_mic_stats.min_interval_ms = 0xFFFFFFFF;
        g_mic_stats.max_interval_ms = 0;
    } else {
        uint32_t interval = now_ms - g_mic_stats.last_timestamp_ms;
        if (interval > 0) {
            if (interval < g_mic_stats.min_interval_ms) {
                g_mic_stats.min_interval_ms = interval;
            }
            if (interval > g_mic_stats.max_interval_ms) {
                g_mic_stats.max_interval_ms = interval;
            }
            g_mic_stats.interval_sum_ms += interval;
        }
        g_mic_stats.last_timestamp_ms = now_ms;
    }
    
    // Handle multiple frames if len is larger than single frame
    int total_written = 0;
    int offset = 0;
    
    while (offset < len) {
        uint8_t frame[G711_FRAME_SIZE];
        int frame_len = (len - offset < G711_FRAME_SIZE) ? (len - offset) : G711_FRAME_SIZE;
        memcpy(frame, (uint8_t *)buf + offset, frame_len);
        
        // Pad frame if needed
        if (frame_len < G711_FRAME_SIZE) {
            memset(frame + frame_len, 0, G711_FRAME_SIZE - frame_len);
        }
        
        if (xQueueSend(g_mic_queue, frame, wait_time) == pdTRUE) {
            total_written += frame_len;
            offset += frame_len;
            g_mic_stats.total_frames++;
            g_mic_stats.total_bytes += frame_len;
            
            // Log dữ liệu ghi vào MIC queue - throttled every 5 seconds
            if (should_log(&g_last_q_write_log)) {
                // ESP_LOGI(TAG, "MIC_CAPTURE: %d bytes | items: %d/%d", frame_len, uxQueueMessagesWaiting(g_mic_queue), G711_QUEUE_SIZE);
            }
        } else {
            g_mic_stats.dropped_frames++;
            // ESP_LOGW(TAG, "Queue full, frame dropped (total: %lu)", g_mic_stats.dropped_frames);
            break;
        }
    }
    
    return total_written;
}

/**
 * @brief Create Noise Suppression audio element
 */
static audio_element_handle_t create_ns_element(void)
{
    audio_element_cfg_t cfg = DEFAULT_AUDIO_ELEMENT_CONFIG();
    cfg.process = ns_process_cb;
    cfg.task_stack = 8192;  // Tăng stack size
    cfg.task_prio = 5;
    cfg.tag = "noise_suppression";
    cfg.buffer_len = NS_FRAME_SIZE * 2;  // Buffer size
    
    audio_element_handle_t ns_el = audio_element_init(&cfg);
    if (!ns_el) {
        printf("[E] %s: Failed to create NS element\n", TAG);
        return NULL;
    }
    
    audio_element_info_t info = {0};
    info.sample_rates = 16000;
    info.channels = 2;
    info.bits = 16;
    audio_element_setinfo(ns_el, &info);
    
    printf("[I] %s: Noise Suppression element created\n", TAG);
    return ns_el;
}

esp_err_t audio_io_init(void)
{
    printf("[I] %s: Initializing Audio I/O...\n", TAG);
    
    // Print memory info before initialization
    printf("[I] %s: Free heap before init: %u bytes\n", TAG, (unsigned int)esp_get_free_heap_size());
    printf("[I] %s: Free SPIRAM before init: %u bytes\n", TAG, (unsigned int)heap_caps_get_free_size(MALLOC_CAP_SPIRAM));
    
    // Initialize statistics
    memset(&g_mic_stats, 0, sizeof(g_mic_stats));
    g_mic_stats.first_frame = true;
    
    // Create separate queues for MIC and SPK to avoid loop
    g_mic_queue = xQueueCreate(G711_QUEUE_SIZE, G711_FRAME_SIZE);
    if (!g_mic_queue) {
        // ESP_LOGE(TAG, "Failed to create MIC queue");
        return ESP_FAIL;
    }
    
    g_spk_queue = xQueueCreate(G711_QUEUE_SIZE, G711_FRAME_SIZE);
    if (!g_spk_queue) {
        // ESP_LOGE(TAG, "Failed to create SPK queue");
        vQueueDelete(g_mic_queue);
        g_mic_queue = NULL;
        return ESP_FAIL;
    }
    
    // Removed AEC reference queue creation
    
    // ======================== MIC PIPELINE ========================
    // ESP_LOGI(TAG, "Creating MIC pipeline...");
    audio_pipeline_cfg_t mic_cfg = DEFAULT_AUDIO_PIPELINE_CONFIG();
    g_mic_pipeline = audio_pipeline_init(&mic_cfg);
    if (!g_mic_pipeline) {
        return ESP_FAIL;
        return ESP_FAIL;
    }
    
    // MIC I2S (48kHz, 16-bit, STEREO from ES7210)
    i2s_stream_cfg_t mic_i2s_cfg = I2S_STREAM_CFG_DEFAULT_WITH_PARA(CODEC_ADC_I2S_PORT, 16000, 16, AUDIO_STREAM_READER);
    mic_i2s_cfg.task_stack = 8192;  // Tăng stack size
    g_mic_i2s = i2s_stream_init(&mic_i2s_cfg);
    if (!g_mic_i2s) {
        printf("[E] %s: Failed to init MIC I2S\n", TAG);
        return ESP_FAIL;
    }
    
    // Create Noise Suppression element
    g_mic_ns = create_ns_element();
    if (!g_mic_ns) {
        printf("[E] %s: Failed to create NS element\n", TAG);
        return ESP_FAIL;
    }
    
    // Resample 48k -> 8k (sau NS)
    rsp_filter_cfg_t mic_rsp_cfg = DEFAULT_RESAMPLE_FILTER_CONFIG();
    mic_rsp_cfg.src_rate = 16000;
    mic_rsp_cfg.dest_rate = 8000;
    mic_rsp_cfg.src_ch = 2;        // NS output is stereo
    mic_rsp_cfg.dest_ch = 1;       // Output mono cho G711
    mic_rsp_cfg.complexity = 3;    // Tăng complexity cho resample 48k->8k (tỷ lệ 6:1)
    mic_rsp_cfg.task_stack = 12288;  // Tăng stack size cho resample
    g_mic_resample = rsp_filter_init(&mic_rsp_cfg);
    if (!g_mic_resample) {
        printf("[E] %s: Failed to init MIC resample\n", TAG);
        return ESP_FAIL;
    }
    
    // G711A Encoder
    g711_encoder_cfg_t mic_enc_cfg = DEFAULT_G711_ENCODER_CONFIG();
    mic_enc_cfg.task_stack = 8192;  // Tăng stack size cho G711 encoder
    g_mic_g711_enc = g711_encoder_init(&mic_enc_cfg);
    if (!g_mic_g711_enc) {
        printf("[E] %s: Failed to init G711 encoder\n", TAG);
        return ESP_FAIL;
    }
    
    // Register MIC elements
    audio_pipeline_register(g_mic_pipeline, g_mic_i2s, "mic_i2s");
    // audio_pipeline_register(g_mic_pipeline, g_mic_ns, "mic_ns");
    audio_pipeline_register(g_mic_pipeline, g_mic_resample, "mic_rsp");
    audio_pipeline_register(g_mic_pipeline, g_mic_g711_enc, "mic_enc");
    
    // Link MIC pipeline: I2S(48kHz stereo) -> NS(noise suppression) -> Resample(48k->8k, stereo->mono) -> G711 -> Queue
    // const char *mic_link_tag[] = {"mic_i2s", "mic_ns", "mic_rsp", "mic_enc"};
    const char *mic_link_tag[] = {"mic_i2s", "mic_rsp", "mic_enc"};

    audio_pipeline_link(g_mic_pipeline, mic_link_tag, 3);
    
    // Set MIC queue as output for MIC G711 encoder
    audio_element_set_write_cb(g_mic_g711_enc, mic_queue_write, NULL);
    
    // ======================== SPK PIPELINE ========================
    // ESP_LOGI(TAG, "Creating SPK pipeline...");
    audio_pipeline_cfg_t spk_cfg = DEFAULT_AUDIO_PIPELINE_CONFIG();
    g_spk_pipeline = audio_pipeline_init(&spk_cfg);
    if (!g_spk_pipeline) {
        printf("[E] %s: Failed to create SPK pipeline\n", TAG);
        return ESP_FAIL;
    }
    
    // G711A Decoder (input from ringbuffer)
    g711_decoder_cfg_t spk_dec_cfg = DEFAULT_G711_DECODER_CONFIG();
    spk_dec_cfg.task_stack = 8192;  // Tăng stack size cho G711 decoder
    g_spk_g711_dec = g711_decoder_init(&spk_dec_cfg);
    if (!g_spk_g711_dec) {
        printf("[E] %s: Failed to init G711 decoder\n", TAG);
        return ESP_FAIL;
    }
    
    // Set SPK queue as input for SPK G711 decoder
    audio_element_set_read_cb(g_spk_g711_dec, spk_queue_read, NULL);
    
    // Resample 8k -> 16k
    rsp_filter_cfg_t spk_rsp_cfg = DEFAULT_RESAMPLE_FILTER_CONFIG();
    spk_rsp_cfg.src_rate = 8000;
    spk_rsp_cfg.dest_rate = 16000;
    spk_rsp_cfg.src_ch = 1;
    spk_rsp_cfg.dest_ch = 2;
    spk_rsp_cfg.task_stack = 12288;  // Tăng stack size cho SPK resample
    g_spk_resample = rsp_filter_init(&spk_rsp_cfg);
    if (!g_spk_resample) {
        printf("[E] %s: Failed to init SPK resample\n", TAG);
        return ESP_FAIL;
    }
    
    // SPK I2S (16kHz, 16-bit, mono to MAX98357)
    i2s_stream_cfg_t spk_i2s_cfg = I2S_STREAM_CFG_DEFAULT_WITH_TYLE_AND_CH(
        CODEC_DAC_I2S_PORT, 16000, I2S_DATA_BIT_WIDTH_16BIT, AUDIO_STREAM_WRITER, I2S_SLOT_MODE_STEREO);
    spk_i2s_cfg.task_stack = 8192;  // Tăng stack size cho SPK I2S
    g_spk_i2s = i2s_stream_init(&spk_i2s_cfg);
    if (!g_spk_i2s) {
        printf("[E] %s: Failed to init SPK I2S\n", TAG);
        return ESP_FAIL;
    }
    
    // Register SPK elements
    audio_pipeline_register(g_spk_pipeline, g_spk_g711_dec, "spk_dec");
    audio_pipeline_register(g_spk_pipeline, g_spk_resample, "spk_rsp");
    audio_pipeline_register(g_spk_pipeline, g_spk_i2s, "spk_i2s");
    
    // Link SPK: Ringbuf -> G711 Dec -> Resample -> I2S
    const char *spk_link_tag[] = {"spk_dec", "spk_rsp", "spk_i2s"};
    audio_pipeline_link(g_spk_pipeline, spk_link_tag, 3);
    
    // Print memory info after initialization
    printf("[I] %s: Free heap after init: %u bytes\n", TAG, (unsigned int)esp_get_free_heap_size());
    printf("[I] %s: Free SPIRAM after init: %u bytes\n", TAG, (unsigned int)heap_caps_get_free_size(MALLOC_CAP_SPIRAM));
    
    printf("[I] %s: Audio I/O initialized successfully (with Noise Suppression)\n", TAG);
    return ESP_OK;
}

esp_err_t audio_io_deinit(void)
{
    // ESP_LOGI(TAG, "Deinitializing Audio I/O...");
    
    audio_io_mic_stop();
    audio_io_spk_stop();
    
    // Cleanup pipelines
    if (g_mic_pipeline) {
        audio_pipeline_terminate(g_mic_pipeline);
        audio_pipeline_deinit(g_mic_pipeline);
        g_mic_pipeline = NULL;
    }
    
    if (g_spk_pipeline) {
        audio_pipeline_terminate(g_spk_pipeline);
        audio_pipeline_deinit(g_spk_pipeline);
        g_spk_pipeline = NULL;
    }
    
    // Cleanup queues
    if (g_mic_queue) {
        vQueueDelete(g_mic_queue);
        g_mic_queue = NULL;
    }
    
    if (g_spk_queue) {
        vQueueDelete(g_spk_queue);
        g_spk_queue = NULL;
    }
    
    // Removed AEC reference queue cleanup
    
    // ESP_LOGI(TAG, "Audio I/O deinitialized");
    return ESP_OK;
}

esp_err_t audio_io_mic_start(void)
{
    // ESP_LOGI(TAG, "Starting MIC pipeline...");
    if (!g_mic_pipeline) {
        printf("[E] %s: MIC pipeline not initialized\n", TAG);
        return ESP_FAIL;
    }
    
    int ret = audio_pipeline_run(g_mic_pipeline);
    if (ret != ESP_OK) {
        printf("[E] %s: Failed to run MIC pipeline: %d\n", TAG, ret);
        return ret;
    }
    
    // ESP_LOGI(TAG, "MIC pipeline started");
    return ESP_OK;
}

esp_err_t audio_io_mic_stop(void)
{
    printf("[I] %s: Stopping MIC pipeline and clearing buffers...\n", TAG);
    
    if (!g_mic_pipeline) {
        return ESP_OK;
    }
    
    // Stop pipeline first
    audio_pipeline_stop(g_mic_pipeline);
    audio_pipeline_wait_for_stop(g_mic_pipeline);
    
    // Clear MIC queue buffer
    clear_queue(g_mic_queue);
    
    // Reset NS state variables
    g_ns_prev_sample_l = 0.0f;
    g_ns_prev_sample_r = 0.0f;
    
    printf("[I] %s: MIC pipeline stopped and buffers cleared\n", TAG);
    return ESP_OK;
}

esp_err_t audio_io_read_mic_frame(uint8_t *buffer, int max_len, int *bytes_read, int timeout_ms)
{
    if (!buffer || !bytes_read) {
        return ESP_ERR_INVALID_ARG;
    }
    
    if (!g_mic_queue) {
        printf("[E] %s: MIC queue not initialized\n", TAG);
        return ESP_FAIL;
    }
    
    uint8_t frame[G711_FRAME_SIZE];
    if (xQueueReceive(g_mic_queue, frame, pdMS_TO_TICKS(timeout_ms)) == pdTRUE) {
        int frame_len = (max_len < G711_FRAME_SIZE) ? max_len : G711_FRAME_SIZE;
        memcpy(buffer, frame, frame_len);
        *bytes_read = frame_len;
        // ESP_LOGD(TAG, "MIC frame read: %d bytes", frame_len);
        return ESP_OK;
    }
    
    return ESP_FAIL;  // Timeout or error
}

esp_err_t audio_io_spk_start(void)
{
    // ESP_LOGI(TAG, "Starting SPK pipeline...");
    if (!g_spk_pipeline) {
        printf("[E] %s: SPK pipeline not initialized\n", TAG);
        return ESP_FAIL;
    }
    
    int ret = audio_pipeline_run(g_spk_pipeline);
    if (ret != ESP_OK) {
        printf("[E] %s: Failed to run SPK pipeline: %d\n", TAG, ret);
        return ret;
    }
    
    // ESP_LOGI(TAG, "SPK pipeline started");
    return ESP_OK;
}

esp_err_t audio_io_spk_stop(void)
{
    printf("[I] %s: Stopping SPK pipeline and clearing buffers...\n", TAG);
    
    if (!g_spk_pipeline) {
        return ESP_OK;
    }
    
    // Stop pipeline first
    audio_pipeline_stop(g_spk_pipeline);
    audio_pipeline_wait_for_stop(g_spk_pipeline);
    
    // Clear SPK queue buffer
    clear_queue(g_spk_queue);
    
    printf("[I] %s: SPK pipeline stopped and buffers cleared\n", TAG);
    return ESP_OK;
}

esp_err_t audio_io_write_spk_frame(const uint8_t *buffer, int len)
{
    if (!buffer || len <= 0) {
        return ESP_ERR_INVALID_ARG;
    }
    
    if (!g_spk_queue) {
        printf("[E] %s: SPK queue not initialized\n", TAG);
        return ESP_FAIL;
    }
    
    // Pad or truncate to frame size
    uint8_t frame[G711_FRAME_SIZE];
    int frame_len = (len < G711_FRAME_SIZE) ? len : G711_FRAME_SIZE;
    memcpy(frame, buffer, frame_len);
    
    // Pad with zeros if needed
    if (frame_len < G711_FRAME_SIZE) {
        memset(frame + frame_len, 0, G711_FRAME_SIZE - frame_len);
    }
    
    // Write to SPK queue for playback
    bool spk_success = (xQueueSend(g_spk_queue, frame, 0) == pdTRUE);
    
    // Removed AEC reference signal handling
    
    if (spk_success) {
        // ESP_LOGD(TAG, "SPK frame written: %d bytes (queue: %d/%d)", 
        //     frame_len, uxQueueMessagesWaiting(g_spk_queue), G711_QUEUE_SIZE);
        return ESP_OK;
    }
    
    printf("[W] %s: SPK queue full, frame dropped\n", TAG);
    return ESP_FAIL;
}

esp_err_t audio_io_get_mic_stats(audio_stats_t *stats)
{
    if (!stats) {
        return ESP_ERR_INVALID_ARG;
    }
    
    memset(stats, 0, sizeof(audio_stats_t));
    
    if (g_mic_stats.total_frames == 0) {
        return ESP_OK;
    }
    
    // Calculate elapsed time
    uint32_t elapsed_ms = g_mic_stats.last_timestamp_ms - g_mic_stats.first_timestamp_ms;
    
    if (elapsed_ms > 0) {
        // Calculate actual sample rate
        // Each G.711 frame = 160 bytes = 160 samples at 8kHz = 20ms
        float total_samples = g_mic_stats.total_frames * 160.0f;
        float elapsed_sec = elapsed_ms / 1000.0f;
        stats->actual_sample_rate = total_samples / elapsed_sec;
        
        // Bytes per second
        stats->bytes_per_second = (uint32_t)((float)g_mic_stats.total_bytes / elapsed_sec);
    }
    
    // Frame statistics
    stats->total_frames = g_mic_stats.total_frames;
    stats->dropped_frames = g_mic_stats.dropped_frames;
    
    // Interval statistics
    if (g_mic_stats.total_frames > 1) {
        stats->avg_frame_interval_ms = g_mic_stats.interval_sum_ms / (g_mic_stats.total_frames - 1);
        stats->min_frame_interval_ms = g_mic_stats.min_interval_ms;
        stats->max_frame_interval_ms = g_mic_stats.max_interval_ms;
    }
    
    // MIC Queue usage
    if (g_mic_queue) {
        uint32_t items = uxQueueMessagesWaiting(g_mic_queue);
        stats->queue_usage_percent = (items * 100) / G711_QUEUE_SIZE;
    }
    
    return ESP_OK;
}

void audio_io_reset_mic_stats(void)
{
    memset(&g_mic_stats, 0, sizeof(g_mic_stats));
    g_mic_stats.first_frame = true;
    // ESP_LOGI(TAG, "MIC statistics reset");
}

esp_err_t audio_io_stop_all_and_clear_buffers(void)
{
    printf("[I] %s: Stopping all pipelines and clearing all buffers...\n", TAG);
    
    // Stop both pipelines
    audio_io_mic_stop();
    audio_io_spk_stop();
    
    // Reset statistics
    audio_io_reset_mic_stats();
    
    printf("[I] %s: All pipelines stopped and buffers cleared\n", TAG);
    return ESP_OK;
}

esp_err_t audio_io_clear_buffers_only(void)
{
    printf("[I] %s: Clearing audio buffers (keeping pipelines running)...\n", TAG);
    
    // Clear queues without stopping pipelines
    clear_queue(g_mic_queue);
    clear_queue(g_spk_queue);
    
    // Reset NS state variables
    g_ns_prev_sample_l = 0.0f;
    g_ns_prev_sample_r = 0.0f;
    
    printf("[I] %s: Audio buffers cleared\n", TAG);
    return ESP_OK;
}

esp_err_t audio_io_get_spk_queue_info(uint32_t *items_waiting, uint32_t *queue_size)
{
    if (!items_waiting || !queue_size) {
        return ESP_ERR_INVALID_ARG;
    }
    
    if (!g_spk_queue) {
        *items_waiting = 0;
        *queue_size = 0;
        return ESP_FAIL;
    }
    
    *items_waiting = uxQueueMessagesWaiting(g_spk_queue);
    *queue_size = G711_QUEUE_SIZE;
    return ESP_OK;
}

esp_err_t audio_io_get_mic_queue_info(uint32_t *items_waiting, uint32_t *queue_size)
{
    if (!items_waiting || !queue_size) {
        return ESP_ERR_INVALID_ARG;
    }
    
    if (!g_mic_queue) {
        *items_waiting = 0;
        *queue_size = 0;
        return ESP_FAIL;
    }
    
    *items_waiting = uxQueueMessagesWaiting(g_mic_queue);
    *queue_size = G711_QUEUE_SIZE;
    return ESP_OK;
}
