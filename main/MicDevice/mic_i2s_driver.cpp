#include "mic_i2s_driver.hpp"
#include <cstdint>
#include <esp_log.h>

static const char* TAG = "MicI2S";

// Task configuration defaults
#define TASK_MIC_I2S_STACK_SIZE 4096
#define TASK_MIC_I2S_PRIORITY 5
#define TASK_MIC_I2S_CORE 1

MicI2SDriver::MicI2SDriver(MicDevice* device, const MicConfig& cfg)
    : cfg_(cfg), device_(device) {}

bool MicI2SDriver::init() {
    i2s_chan_config_t chanCfg = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_0, I2S_ROLE_MASTER);
    chanCfg.auto_clear = true;

    ESP_ERROR_CHECK_WITHOUT_ABORT(i2s_new_channel(&chanCfg, NULL, &rxHandle_));

    if (cfg_.usePdm) {
        // PDM mode configuration
        i2s_pdm_rx_config_t pdm_cfg = {
            .clk_cfg = I2S_PDM_RX_CLK_DEFAULT_CONFIG(cfg_.sampleRate),
            .slot_cfg = I2S_PDM_RX_SLOT_DEFAULT_CONFIG(
                I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_MONO
            ),
            .gpio_cfg = {
                .clk = cfg_.pdmClkPin,
                .din = cfg_.pdmDinPin
            }
        };
        ESP_ERROR_CHECK_WITHOUT_ABORT(i2s_channel_init_pdm_rx_mode(rxHandle_, &pdm_cfg));
        ESP_LOGI(TAG, "Initialized PDM mode: CLK=GPIO%d, DIN=GPIO%d, SampleRate=%lu", 
                 cfg_.pdmClkPin, cfg_.pdmDinPin, cfg_.sampleRate);
    } else {
        // I2S standard mode configuration
        i2s_std_config_t std_cfg = {
            .clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(cfg_.sampleRate),
            .slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(
                I2S_DATA_BIT_WIDTH_32BIT, I2S_SLOT_MODE_MONO
            ),
            .gpio_cfg = {
                .mclk = I2S_GPIO_UNUSED,
                .bclk = cfg_.bclkPin,
                .ws   = cfg_.wsPin,
                .dout = I2S_GPIO_UNUSED,
                .din  = cfg_.dinPin
            }
        };
        std_cfg.slot_cfg.slot_mask = I2S_STD_SLOT_LEFT;
        std_cfg.clk_cfg.sample_rate_hz = cfg_.sampleRate;
        ESP_ERROR_CHECK_WITHOUT_ABORT(i2s_channel_init_std_mode(rxHandle_, &std_cfg));
        ESP_LOGI(TAG, "Initialized I2S standard mode: SampleRate=%lu", cfg_.sampleRate);
    }

    ESP_ERROR_CHECK_WITHOUT_ABORT(i2s_channel_enable(rxHandle_));
    return true;
}

void MicI2SDriver::start() {
    if (taskHandle_ == nullptr) {
        xTaskCreatePinnedToCore(taskEntry, 
                                "mic_i2s_task", 
                                TASK_MIC_I2S_STACK_SIZE,
                                this, 
                                TASK_MIC_I2S_PRIORITY, 
                                &taskHandle_, 
                                TASK_MIC_I2S_CORE
        );
    }
}

void MicI2SDriver::stop() {
    TaskHandle_t t = taskHandle_;
    taskHandle_ = nullptr;
    if (t) vTaskDelete(t);
}

void MicI2SDriver::taskEntry(void* arg) {
    static_cast<MicI2SDriver*>(arg)->taskLoop();
}

void MicI2SDriver::taskLoop() {
    size_t bufferSizeBytes;
    if (cfg_.usePdm) {
        // PDM mode: read 16-bit samples directly
        bufferSizeBytes = cfg_.chunkSamples * sizeof(int16_t);
    } else {
        // I2S standard mode: read 32-bit samples, convert to 16-bit
        bufferSizeBytes = cfg_.chunkSamples * sizeof(int32_t);
    }

    uint8_t* i2s_buffer = (uint8_t*) heap_caps_malloc(
        bufferSizeBytes,
        MALLOC_CAP_DMA | MALLOC_CAP_8BIT | MALLOC_CAP_INTERNAL
    );

    int16_t* pcm_buffer = nullptr;
    if (!cfg_.usePdm) {
        // Only need conversion buffer for I2S standard mode
        pcm_buffer = (int16_t*) heap_caps_malloc(
            cfg_.chunkSamples * sizeof(int16_t),
            MALLOC_CAP_DMA | MALLOC_CAP_8BIT | MALLOC_CAP_INTERNAL
        );
    }

    if (!i2s_buffer || (!cfg_.usePdm && !pcm_buffer)) {
        ESP_LOGE(TAG, "Failed to allocate buffers");
        if (i2s_buffer) heap_caps_free(i2s_buffer);
        if (pcm_buffer) heap_caps_free(pcm_buffer);
        return;
    }

    ESP_LOGI(TAG, "Mic task started: %zu samples (i16) per chunk, mode=%s",
             cfg_.chunkSamples, cfg_.usePdm ? "PDM" : "I2S");

    while (taskHandle_ != nullptr) {
        size_t bytesRead = 0;
        esp_err_t err = i2s_channel_read(
            rxHandle_, i2s_buffer,
            bufferSizeBytes,
            &bytesRead, portMAX_DELAY
        );

        if (err != ESP_OK || bytesRead == 0) {
            continue;
        }

        size_t samples;
        int16_t* dataToSend;

        if (cfg_.usePdm) {
            // PDM mode: data is already 16-bit
            samples = bytesRead / sizeof(int16_t);
            dataToSend = (int16_t*)i2s_buffer;
        } else {
            // I2S standard mode: convert 32-bit to 16-bit
            samples = bytesRead / sizeof(int32_t);
            convert32To16((int32_t*)i2s_buffer, samples, pcm_buffer);
            dataToSend = pcm_buffer;
        }

        if (device_ && samples > 0) {
            device_->onPcmData(dataToSend, samples);
        }
    }

    // clean up buffers
    if (i2s_buffer) { 
        heap_caps_free(i2s_buffer);
    }
    if (pcm_buffer) {
        heap_caps_free(pcm_buffer);
    }
}

void MicI2SDriver::convert32To16(const int32_t* src, size_t samples, int16_t* dst) {
    constexpr int SHIFT = 16;
    for (size_t i = 0; i < samples; i++) {
        dst[i] = (int16_t)(src[i] >> SHIFT);
    }
}