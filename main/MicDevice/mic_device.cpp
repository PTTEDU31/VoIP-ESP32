#include "mic_device.hpp"
#include "mic_i2s_driver.hpp"
#include <esp_log.h>

static const char *TAG = "MIC_DEV";

// Default configuration for VoIP
#define DEFAULT_SAMPLE_RATE 8000
#define DEFAULT_FRAME_DURATION_MS 20
#define DEFAULT_CHUNK_SIZE_BYTES 320  // 160 samples * 2 bytes

// Task configuration defaults
#define TASK_MIC_ENCODING_STACK_SIZE 4096
#define TASK_MIC_ENCODING_PRIORITY 5
#define TASK_MIC_ENCODING_CORE 1

static MicI2SDriver* g_i2s_driver = nullptr;

MicDevice* MicDevice::instance_ = nullptr;

MicDevice& MicDevice::getInstance(uint32_t subscribeEvents, int8_t core) {
    if (instance_ == nullptr) {
        instance_ = new MicDevice(subscribeEvents, core);
    }
    return *instance_;
}

MicDevice& MicDevice::getInstance(const MicProcessorConfig &cfg,
                                   uint32_t subscribeEvents,
                                   int8_t core) {
    if (instance_ == nullptr) {
        instance_ = new MicDevice(cfg, subscribeEvents, core);
    }
    return *instance_;
}

MicDevice::MicDevice(uint32_t subscribeEvents, int8_t core)
    : Device(subscribeEvents, core),
      cfg_({
          .inputSampleRate = DEFAULT_SAMPLE_RATE,
          .inputBitsPerSample = 16,
          .channels = 1,
          .opusSampleRate = DEFAULT_SAMPLE_RATE,
          .frameDurationMs = DEFAULT_FRAME_DURATION_MS,
          .chunkSizeBytes = DEFAULT_CHUNK_SIZE_BYTES,
      }),
      processor_(cfg_) {
        initialize();
        start();
}

// Constructor với config tùy chỉnh (private)
MicDevice::MicDevice(const MicProcessorConfig &cfg,
                     uint32_t subscribeEvents,
                     int8_t core)
    : Device(subscribeEvents, core),
      cfg_(cfg),
      processor_(cfg) {
        initialize();
        start();
}

bool MicDevice::initialize() {
    ESP_LOGI(TAG, "Initializing MicDevice with PDM");
    
    // Initialize processor
    if (!processor_.init()) {
        ESP_LOGE(TAG, "Failed to initialize processor");
        return false;
    }
    
    // Create and initialize I2S/PDM driver
    // Default config: PDM mode with GPIO 7 and 8 (from audio_io.c)
    MicConfig i2s_cfg;
    i2s_cfg.sampleRate = cfg_.inputSampleRate;
    i2s_cfg.chunkSamples = cfg_.chunkSizeBytes / sizeof(int16_t);
    i2s_cfg.channels = cfg_.channels;
    i2s_cfg.usePdm = true;
    i2s_cfg.pdmClkPin = GPIO_NUM_7;
    i2s_cfg.pdmDinPin = GPIO_NUM_8;
    
    g_i2s_driver = new MicI2SDriver(this, i2s_cfg);
    if (!g_i2s_driver) {
        ESP_LOGE(TAG, "Failed to create I2S driver");
        return false;
    }
    
    if (!g_i2s_driver->init()) {
        ESP_LOGE(TAG, "Failed to initialize I2S driver");
        return false;
    }

    ESP_LOGI(TAG, "MicDevice initialized successfully");
    return true;
}

int MicDevice::start() {
    ESP_LOGI(TAG, "Starting MicDevice");
    
    if (g_i2s_driver) {
        g_i2s_driver->start();
    }
    
    recording_ = false;
    ESP_LOGI(TAG, "MicDevice started, Opus encoding enabled");
    return DURATION_IMMEDIATELY;
}

void MicDevice::startRecording() {
    recording_ = true;
}

void MicDevice::stopRecording() {
    recording_ = false;
}

void MicDevice::onPcmData(const int16_t* data, size_t samples) {
    if (data == nullptr || samples == 0) return;
    processor_.feedPcmChunk(data, samples);
}

bool MicDevice::popRawSamples(std::vector<int16_t> &out, size_t maxSamples) {
    return processor_.popRawSamples(out, maxSamples);
}

bool MicDevice::popOpusPacket(std::vector<uint8_t> &out) {
    return processor_.popOpusPacket(out);
}

void MicDevice::enableOpus(bool enabled) {
    processor_.setOpusEnabled(enabled);
    
    if (enabled && !encodingTaskRunning_) {
        startEncodingTask();
    } else if (!enabled && encodingTaskRunning_) {
        stopEncodingTask();
    }
}

bool MicDevice::startEncodingTask() {
    if (encodingTaskRunning_) {
        ESP_LOGW(TAG, "Encoding task already running");
        return true;
    }
    
    BaseType_t ret = xTaskCreatePinnedToCore(
        encodingTaskEntry,
        "opus_enc",                                // Task name
        TASK_MIC_ENCODING_STACK_SIZE,             // Stack size
        this,                                      // Parameter (this pointer)
        TASK_MIC_ENCODING_PRIORITY,                // Priority
        &encodingTaskHandle_,
        TASK_MIC_ENCODING_CORE                     // Core
    );
    
    if (ret != pdPASS) {
        ESP_LOGE(TAG, "Failed to create encoding task: error code %d", ret);
        return false;
    }
    
    encodingTaskRunning_ = true;
    ESP_LOGI(TAG, "✅ Opus encoding task started on Core 1");
    return true;
}

void MicDevice::stopEncodingTask() {
    if (!encodingTaskRunning_) {
        return;
    }
    
    encodingTaskRunning_ = false;
    
    if (encodingTaskHandle_) {
        vTaskDelete(encodingTaskHandle_);
        encodingTaskHandle_ = nullptr;
    }
    
    ESP_LOGI(TAG, "Opus encoding task stopped");
}

void MicDevice::encodingTaskEntry(void* param) {
    MicDevice* device = static_cast<MicDevice*>(param);
    
    ESP_LOGI(TAG, "Opus encoding task running...");
    while (true) {
        // Chỉ encode khi enabled
        if (device->encodingTaskRunning_) {
            device->processor_.processEncodingQueue();
        }
        vTaskDelay(pdMS_TO_TICKS(20));
    }
}

void MicDevice::postEvents(uint32_t events) {
    pendingEvents_ |= events;
}

int MicDevice::event() {

    return DURATION_IGNORE;
}

int MicDevice::timeout() {
    if (!recording_ || !g_i2s_driver) {
        return DURATION_NEVER;
    }
       
    // Log buffer status if available
    if (processor_.isOpusEnabled()) {
        ESP_LOGI(TAG, "Recording active with Opus encoding");
    } else {
        ESP_LOGI(TAG, "Recording active (Opus disabled)");
    }
    
    // Check recording status every 10 seconds
    return 10000;
}