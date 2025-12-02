#pragma once

extern "C" {
#include "driver/i2s_std.h"
#include "driver/i2s_pdm.h"
#include "driver/gpio.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
}
#include "mic_device.hpp"


struct MicConfig {
    uint32_t sampleRate = 8000;  // 8kHz for VoIP
    size_t chunkSamples = 160;   // 20ms @ 8kHz = 160 samples
    uint8_t channels = 1;        // Mono

    // PDM mode pins (default from audio_io.c)
    gpio_num_t pdmClkPin = GPIO_NUM_7;
    gpio_num_t pdmDinPin = GPIO_NUM_8;
    
    // I2S standard mode pins (for backward compatibility)
    gpio_num_t bclkPin = GPIO_NUM_NC;
    gpio_num_t wsPin   = GPIO_NUM_NC;
    gpio_num_t dinPin  = GPIO_NUM_NC;
    
    bool usePdm = true;  // Use PDM mode by default
};

class MicI2SDriver {
public:
    explicit MicI2SDriver(MicDevice* device, const MicConfig& cfg);

    bool init();
    void start();
    void stop();


private:
    MicConfig cfg_;
    i2s_chan_handle_t rxHandle_ = nullptr;
    TaskHandle_t taskHandle_ = nullptr;
    MicDevice* device_ = nullptr;
    static void taskEntry(void* arg);
    void taskLoop();
    static void convert32To16(const int32_t* src, size_t samples, int16_t* dst);

};