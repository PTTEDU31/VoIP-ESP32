
#pragma once

#include <vector>
#include <cstdint>

#include "mic_processor.hpp"
#include "device.h"  // header chứa class Device & enum deviceEvent_t của bạn

// Định nghĩa thêm các event dành riêng cho MicDevice
// (hoặc copy các bit này vào enum deviceEvent_t gốc cho đồng bộ)
constexpr uint32_t EVENT_MIC_START        = (1u << 18);
constexpr uint32_t EVENT_MIC_STOP         = (1u << 19);
constexpr uint32_t EVENT_MIC_OPUS_ENABLE  = (1u << 20);
constexpr uint32_t EVENT_MIC_OPUS_DISABLE = (1u << 21);

class MicDevice : public Device {
public:
    static MicDevice& getInstance(uint32_t subscribeEvents = EVENT_CONNECTION_CHANGED, int8_t core = 1);
    
    static MicDevice& getInstance(const MicProcessorConfig &cfg,
                                   uint32_t subscribeEvents = EVENT_CONNECTION_CHANGED,
                                   int8_t core = 1);
    
    MicDevice(const MicDevice&) = delete;
    MicDevice& operator=(const MicDevice&) = delete;

    bool initialize() override;
    int  start() override;
    int  timeout() override;

    // Điều khiển start/stop ghi âm
    void startRecording();
    void stopRecording();
    bool isRecording() const { return recording_; }

    // Hàm này được gọi từ task DMA/I2S mỗi khi có 1 chunk PCM mới (4096 byte)
    void onPcmData(const int16_t* data, size_t samples);

    // Lấy data ra để đẩy lên WS / lưu file
    bool popRawSamples(std::vector<int16_t> &out, size_t maxSamples);
    bool popOpusPacket(std::vector<uint8_t> &out);

    void enableOpus(bool enabled);
    
    // Start/stop encoding task
    bool startEncodingTask();
    void stopEncodingTask();

    // Hook callback từ app (forward xuống MicProcessor)
    void setRawCallback(MicProcessor::RawCallback cb) { processor_.setRawCallback(std::move(cb)); }
    void setOpusCallback(MicProcessor::OpusCallback cb) { processor_.setOpusCallback(std::move(cb)); }

    // Read raw PCM data from buffer (for wakeword detection)
    size_t readRawPcm(int16_t* buffer, size_t bytes_to_read, TickType_t timeout) {
        return processor_.readRawPcm(buffer, bytes_to_read, timeout);
    }

    // Device event integration: DeviceManager có thể OR event và trước khi gọi event()
    void postEvents(uint32_t events);
    int  event() override;  // xử lý EVENT_MIC_START/STOP/... rồi trả DURATION_IGNORE

private:
    // Constructor mặc định với config default (private cho singleton)
    MicDevice(uint32_t subscribeEvents = EVENT_CONNECTION_CHANGED, int8_t core = 1);
    
    // Constructor với config tùy chỉnh (private cho singleton)
    explicit MicDevice(const MicProcessorConfig &cfg,
                       uint32_t subscribeEvents = EVENT_CONNECTION_CHANGED,
                       int8_t core = 1);
    
    // Static instance pointer
    static MicDevice* instance_;
    
    MicProcessorConfig cfg_;
    MicProcessor       processor_;
    bool               recording_ = false;
    uint32_t           pendingEvents_ = 0;  // OR các event cần xử lý
    
    // Encoding task
    TaskHandle_t       encodingTaskHandle_ = nullptr;
    bool               encodingTaskRunning_ = false;
    
    static void encodingTaskEntry(void* param);
};
