/*
 * Audio I/O Module
 * MIC: ES7210 (16k) -> Resample (16k->8k) -> G711 Encode -> Ringbuffer
 * SPK: Ringbuffer -> G711 Decode -> Resample (8k->16k) -> MAX98357 (16k)
 */

#include "audio_io.h"
#include "esp_log.h"
#include "audio_pipeline.h"
#include "i2s_stream.h"
#include "filter_resample.h"
#include "g711_encoder.h"
#include "g711_decoder.h"
#include "board.h"
#include "freertos/queue.h"
#include <string.h>

static const char *TAG = "AUDIO_IO";

// Global handles
static audio_pipeline_handle_t g_mic_pipeline = NULL;
static audio_pipeline_handle_t g_spk_pipeline = NULL;

// MIC pipeline elements
static audio_element_handle_t g_mic_i2s = NULL;
static audio_element_handle_t g_mic_resample = NULL;
static audio_element_handle_t g_mic_g711_enc = NULL;

// SPK pipeline elements
static audio_element_handle_t g_spk_g711_dec = NULL;
static audio_element_handle_t g_spk_resample = NULL;
static audio_element_handle_t g_spk_i2s = NULL;

// Queue for G711 encoded audio frames (8kHz, mono)
static QueueHandle_t g_g711_queue = NULL;
static const int G711_QUEUE_SIZE = 64;  // 64 frame items
static const int G711_FRAME_SIZE = 160;  // G711 frame size at 8kHz (20ms)

// Throttle logging - only log every 5 seconds
static uint32_t g_last_q_read_log = 0;
static uint32_t g_last_q_write_log = 0;
static const uint32_t LOG_INTERVAL_MS = 5000;  // 5 seconds

static bool should_log(uint32_t *last_log_time) {
    uint32_t now = esp_log_timestamp();
    if (now - *last_log_time >= LOG_INTERVAL_MS) {
        *last_log_time = now;
        return true;
    }
    return false;
}

/**
 * @brief Queue read function for SPK pipeline
 */
static int g711_queue_read(audio_element_handle_t el, char *buf, int len, TickType_t wait_time, void *ctx)
{
    if (!g_g711_queue) {
        return 0;
    }
    
    uint8_t frame[G711_FRAME_SIZE];
    if (xQueueReceive(g_g711_queue, frame, wait_time) == pdTRUE) {
        int frame_len = (len < G711_FRAME_SIZE) ? len : G711_FRAME_SIZE;
        memcpy(buf, frame, frame_len);
        
        // Log dữ liệu đọc từ queue - throttled every 5 seconds
        if (should_log(&g_last_q_read_log)) {
            ESP_LOGI(TAG, "Q_READ: %d bytes | [0-15]: %02X %02X %02X %02X %02X %02X %02X %02X %02X %02X %02X %02X %02X %02X %02X %02X",
                frame_len, frame[0], frame[1], frame[2], frame[3], frame[4], frame[5], frame[6], frame[7],
                frame[8], frame[9], frame[10], frame[11], frame[12], frame[13], frame[14], frame[15]);
        }
        
        return frame_len;
    }
    return 0;
}

/**
 * @brief Queue write function for MIC pipeline
 */
static int g711_queue_write(audio_element_handle_t el, char *buf, int len, TickType_t wait_time, void *ctx)
{
    if (!g_g711_queue) {
        return 0;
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
        
        if (xQueueSend(g_g711_queue, frame, wait_time) == pdTRUE) {
            total_written += frame_len;
            offset += frame_len;
            
            // Log dữ liệu ghi vào queue - throttled every 5 seconds
            if (should_log(&g_last_q_write_log)) {
                ESP_LOGI(TAG, "MIC_CAPTURE: %d bytes | [0-15]: %02X %02X %02X %02X %02X %02X %02X %02X %02X %02X %02X %02X %02X %02X %02X %02X | items: %d/%d",
                    frame_len, frame[0], frame[1], frame[2], frame[3], frame[4], frame[5], frame[6], frame[7],
                    frame[8], frame[9], frame[10], frame[11], frame[12], frame[13], frame[14], frame[15],
                    uxQueueMessagesWaiting(g_g711_queue), G711_QUEUE_SIZE);
            }
        } else {
            ESP_LOGW(TAG, "Queue full, frame dropped");
            break;
        }
    }
    
    return total_written;
}

esp_err_t audio_io_init(void)
{
    ESP_LOGI(TAG, "Initializing Audio I/O...");
    
    // Create queue for G711 encoded audio frames
    g_g711_queue = xQueueCreate(G711_QUEUE_SIZE, G711_FRAME_SIZE);
    if (!g_g711_queue) {
        ESP_LOGE(TAG, "Failed to create audio queue");
        return ESP_FAIL;
    }
    
    // ======================== MIC PIPELINE ========================
    ESP_LOGI(TAG, "Creating MIC pipeline...");
    audio_pipeline_cfg_t mic_cfg = DEFAULT_AUDIO_PIPELINE_CONFIG();
    g_mic_pipeline = audio_pipeline_init(&mic_cfg);
    if (!g_mic_pipeline) {
        ESP_LOGE(TAG, "Failed to create MIC pipeline");
        return ESP_FAIL;
    }
    
    // MIC I2S (16kHz, 16-bit, mono from ES7210)
    i2s_stream_cfg_t mic_i2s_cfg = I2S_STREAM_CFG_DEFAULT_WITH_PARA(CODEC_ADC_I2S_PORT, 16000, 32, AUDIO_STREAM_READER);
    mic_i2s_cfg.task_stack = 4096;
    g_mic_i2s = i2s_stream_init(&mic_i2s_cfg);
    if (!g_mic_i2s) {
        ESP_LOGE(TAG, "Failed to init MIC I2S");
        return ESP_FAIL;
    }
    
    // Resample 16k -> 8k
    rsp_filter_cfg_t mic_rsp_cfg = DEFAULT_RESAMPLE_FILTER_CONFIG();
    mic_rsp_cfg.src_rate = 16000;
    mic_rsp_cfg.dest_rate = 8000;
    mic_rsp_cfg.src_ch = 2;
    mic_rsp_cfg.dest_ch = 1;
    mic_rsp_cfg.task_stack = 6144;  // Increased stack size
    g_mic_resample = rsp_filter_init(&mic_rsp_cfg);
    if (!g_mic_resample) {
        ESP_LOGE(TAG, "Failed to init MIC resample");
        return ESP_FAIL;
    }
    
    // G711A Encoder
    g711_encoder_cfg_t mic_enc_cfg = DEFAULT_G711_ENCODER_CONFIG();
    mic_enc_cfg.task_stack = 4096;  // Increased stack size
    g_mic_g711_enc = g711_encoder_init(&mic_enc_cfg);
    if (!g_mic_g711_enc) {
        ESP_LOGE(TAG, "Failed to init G711 encoder");
        return ESP_FAIL;
    }
    
    // Register MIC elements
    audio_pipeline_register(g_mic_pipeline, g_mic_i2s, "mic_i2s");
    audio_pipeline_register(g_mic_pipeline, g_mic_resample, "mic_rsp");
    audio_pipeline_register(g_mic_pipeline, g_mic_g711_enc, "mic_enc");
    
    // Link MIC: I2S -> Resample -> G711 -> Ringbuf
    const char *mic_link_tag[] = {"mic_i2s", "mic_rsp", "mic_enc"};
    audio_pipeline_link(g_mic_pipeline, mic_link_tag, 3);
    
    // Set queue as output for MIC G711 encoder
    audio_element_set_write_cb(g_mic_g711_enc, g711_queue_write, NULL);
    
    // ======================== SPK PIPELINE ========================
    ESP_LOGI(TAG, "Creating SPK pipeline...");
    audio_pipeline_cfg_t spk_cfg = DEFAULT_AUDIO_PIPELINE_CONFIG();
    g_spk_pipeline = audio_pipeline_init(&spk_cfg);
    if (!g_spk_pipeline) {
        ESP_LOGE(TAG, "Failed to create SPK pipeline");
        return ESP_FAIL;
    }
    
    // G711A Decoder (input from ringbuffer)
    g711_decoder_cfg_t spk_dec_cfg = DEFAULT_G711_DECODER_CONFIG();
    spk_dec_cfg.task_stack = 4096;  // Increased stack size
    g_spk_g711_dec = g711_decoder_init(&spk_dec_cfg);
    if (!g_spk_g711_dec) {
        ESP_LOGE(TAG, "Failed to init G711 decoder");
        return ESP_FAIL;
    }
    
    // Set queue as input for SPK G711 decoder
    audio_element_set_read_cb(g_spk_g711_dec, g711_queue_read, NULL);
    
    // Resample 8k -> 16k
    rsp_filter_cfg_t spk_rsp_cfg = DEFAULT_RESAMPLE_FILTER_CONFIG();
    spk_rsp_cfg.src_rate = 8000;
    spk_rsp_cfg.dest_rate = 16000;
    spk_rsp_cfg.src_ch = 1;
    spk_rsp_cfg.dest_ch = 1;
    spk_rsp_cfg.task_stack = 6144;  // Increased stack size
    g_spk_resample = rsp_filter_init(&spk_rsp_cfg);
    if (!g_spk_resample) {
        ESP_LOGE(TAG, "Failed to init SPK resample");
        return ESP_FAIL;
    }
    
    // SPK I2S (16kHz, 16-bit, mono to MAX98357)
    i2s_stream_cfg_t spk_i2s_cfg = I2S_STREAM_CFG_DEFAULT_WITH_TYLE_AND_CH(
        CODEC_DAC_I2S_PORT, 16000, I2S_DATA_BIT_WIDTH_16BIT, AUDIO_STREAM_WRITER, I2S_SLOT_MODE_MONO);
    spk_i2s_cfg.task_stack = 4096;
    g_spk_i2s = i2s_stream_init(&spk_i2s_cfg);
    if (!g_spk_i2s) {
        ESP_LOGE(TAG, "Failed to init SPK I2S");
        return ESP_FAIL;
    }
    
    // Register SPK elements
    audio_pipeline_register(g_spk_pipeline, g_spk_g711_dec, "spk_dec");
    audio_pipeline_register(g_spk_pipeline, g_spk_resample, "spk_rsp");
    audio_pipeline_register(g_spk_pipeline, g_spk_i2s, "spk_i2s");
    
    // Link SPK: Ringbuf -> G711 Dec -> Resample -> I2S
    const char *spk_link_tag[] = {"spk_dec", "spk_rsp", "spk_i2s"};
    audio_pipeline_link(g_spk_pipeline, spk_link_tag, 3);
    
    ESP_LOGI(TAG, "Audio I/O initialized successfully");
    return ESP_OK;
}

esp_err_t audio_io_deinit(void)
{
    ESP_LOGI(TAG, "Deinitializing Audio I/O...");
    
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
    
    // Cleanup queue
    if (g_g711_queue) {
        vQueueDelete(g_g711_queue);
        g_g711_queue = NULL;
    }
    
    ESP_LOGI(TAG, "Audio I/O deinitialized");
    return ESP_OK;
}

esp_err_t audio_io_mic_start(void)
{
    ESP_LOGI(TAG, "Starting MIC pipeline...");
    if (!g_mic_pipeline) {
        ESP_LOGE(TAG, "MIC pipeline not initialized");
        return ESP_FAIL;
    }
    
    int ret = audio_pipeline_run(g_mic_pipeline);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to run MIC pipeline: %d", ret);
        return ret;
    }
    
    ESP_LOGI(TAG, "MIC pipeline started");
    return ESP_OK;
}

esp_err_t audio_io_mic_stop(void)
{
    ESP_LOGI(TAG, "Stopping MIC pipeline...");
    if (!g_mic_pipeline) {
        return ESP_OK;
    }
    
    audio_pipeline_stop(g_mic_pipeline);
    audio_pipeline_wait_for_stop(g_mic_pipeline);
    
    return ESP_OK;
}

esp_err_t audio_io_read_mic_frame(uint8_t *buffer, int max_len, int *bytes_read, int timeout_ms)
{
    if (!buffer || !bytes_read) {
        return ESP_ERR_INVALID_ARG;
    }
    
    if (!g_g711_queue) {
        ESP_LOGE(TAG, "Audio queue not initialized");
        return ESP_FAIL;
    }
    
    uint8_t frame[G711_FRAME_SIZE];
    if (xQueueReceive(g_g711_queue, frame, pdMS_TO_TICKS(timeout_ms)) == pdTRUE) {
        int frame_len = (max_len < G711_FRAME_SIZE) ? max_len : G711_FRAME_SIZE;
        memcpy(buffer, frame, frame_len);
        *bytes_read = frame_len;
        ESP_LOGD(TAG, "MIC frame read: %d bytes", frame_len);
        return ESP_OK;
    }
    
    return ESP_FAIL;  // Timeout or error
}

esp_err_t audio_io_spk_start(void)
{
    ESP_LOGI(TAG, "Starting SPK pipeline...");
    if (!g_spk_pipeline) {
        ESP_LOGE(TAG, "SPK pipeline not initialized");
        return ESP_FAIL;
    }
    
    int ret = audio_pipeline_run(g_spk_pipeline);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to run SPK pipeline: %d", ret);
        return ret;
    }
    
    ESP_LOGI(TAG, "SPK pipeline started");
    return ESP_OK;
}

esp_err_t audio_io_spk_stop(void)
{
    ESP_LOGI(TAG, "Stopping SPK pipeline...");
    if (!g_spk_pipeline) {
        return ESP_OK;
    }
    
    audio_pipeline_stop(g_spk_pipeline);
    audio_pipeline_wait_for_stop(g_spk_pipeline);
    
    return ESP_OK;
}

esp_err_t audio_io_write_spk_frame(const uint8_t *buffer, int len)
{
    if (!buffer || len <= 0) {
        return ESP_ERR_INVALID_ARG;
    }
    
    if (!g_g711_queue) {
        ESP_LOGE(TAG, "Audio queue not initialized");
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
    
    if (xQueueSend(g_g711_queue, frame, 0) == pdTRUE) {
        ESP_LOGD(TAG, "SPK frame written: %d bytes (queue items: %d/%d)", frame_len, uxQueueMessagesWaiting(g_g711_queue), G711_QUEUE_SIZE);
        return ESP_OK;
    }
    
    ESP_LOGW(TAG, "SPK queue full, frame dropped");
    return ESP_FAIL;
}
