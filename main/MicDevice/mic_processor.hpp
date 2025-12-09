#pragma once

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <functional>
#include <memory>
#include <vector>


#include <freertos/FreeRTOS.h>
#include <freertos/portmacro.h>

#include <freertos/ringbuf.h>

// Forward declarations cho GMF (không include trong header vì C++ keyword
// conflict) Các types sẽ được include trong .cpp file Không định nghĩa typedef
// ở đây để tránh conflict với GMF headers

struct MicProcessorConfig {
  int inputSampleRate = 16000; // Hz, từ I2S/ADC
  int inputBitsPerSample = 16; // 16-bit PCM input
  int channels = 1;            // mono

  int opusSampleRate = 16000; // 8000 hoặc 16000
  int frameDurationMs = 40;   // 40ms/frame cho Opus

  size_t chunkSizeBytes = 4096; // chunk PCM input

  // Note: Buffer sizes are now fixed in constructor:
  // - encodePcmBuffer: 6KB (160ms encode queue, internal RAM)
  // - rawPcmBuffer: 128KB (4s raw PCM cache, PSRAM)
  // - opusOutputBuffer: 68KB (30s Opus packets, PSRAM)
  // These fields below are kept for backward compatibility but not used:
  // size_t maxRawSamples      = 16000 * 2;  // [DEPRECATED] Not used
  // size_t maxOpusPackets     = 100;        // [DEPRECATED] Not used
};

class MicProcessor {
public:
  using RawCallback = std::function<void(const int16_t *samples, size_t count)>;
  using OpusCallback = std::function<void(const uint8_t *data, size_t size)>;

  explicit MicProcessor(const MicProcessorConfig &cfg);
  ~MicProcessor();

  bool init();

  void setOpusEnabled(bool enabled);
  bool isOpusEnabled() const { return opusEnabled_; }

  // Feed 1 chunk PCM (16kHz, 32-bit mono) từ mic vào processor (4096 byte)
  void feedPcmChunk(const int16_t *data, size_t samples);

  // Pop tối đa maxSamples mẫu raw 16-bit (sau resample, ở opusSampleRate)
  bool popRawSamples(std::vector<int16_t> &out, size_t maxSamples);

  // Pop 1 gói opus (nếu có)
  bool popOpusPacket(std::vector<uint8_t> &out);

  void clear();

  int opusSampleRate() const { return cfg_.opusSampleRate; }
  int frameDurationMs() const { return cfg_.frameDurationMs; }
  size_t frameSamples() const { return frameSamples_; }

  // Callback hooks (zero-copy path nếu bạn muốn stream trực tiếp)
  void setRawCallback(RawCallback cb);
  void setOpusCallback(OpusCallback cb);

  // Read raw PCM data from buffer (for wakeword detection)
  size_t readRawPcm(int16_t *buffer, size_t bytes_to_read, TickType_t timeout);

private:
  MicProcessorConfig cfg_;

  // GMF Audio Effects - Bit Depth Conversion (32-bit → 16-bit)
  struct GmfBitCvtContext {
    void *handle = nullptr; // esp_ae_bit_cvt_handle_t
    bool initialized = false;
  };
  GmfBitCvtContext bitCvt_;

  // GMF Audio Effects - Sample Rate Conversion
  struct GmfRateCvtContext {
    void *handle = nullptr; // esp_ae_rate_cvt_handle_t
    bool initialized = false;
  };
  GmfRateCvtContext rateCvt_;

  // GMF Audio Effects - ALC (Automatic Level Control / AGC)
  struct GmfAlcContext {
    void *handle = nullptr; // esp_ae_alc_handle_t
    bool initialized = false;
  };
  GmfAlcContext alc_;

  // GMF Audio Effects - EQ (Equalizer for High/Low Pass)
  struct GmfEqContext {
    void *handle = nullptr; // esp_ae_eq_handle_t
    bool initialized = false;
  };
  GmfEqContext eq_;

  // GMF Opus Encoder
  struct GmfEncoderContext {
    void *encoder = nullptr; // esp_gmf_element_handle_t (dùng void* để tránh
                             // include GMF headers)
    uint32_t in_frame_size = 0;
    uint32_t out_frame_size = 0;
    bool initialized = false;
  };
  GmfEncoderContext gmfEncoder_;

  bool opusEnabled_ = false;

  // Buffer chuyển đổi & resample để tránh alloc mỗi lần (tối ưu copy)
  std::vector<uint8_t> bitCvtBuffer_;      // 32->16 bit conversion output
  std::vector<uint8_t> rateCvtBuffer_;     // resample output
  std::vector<int16_t> tempProcessBuffer_; // Buffer xử lý trung gian (EQ/ALC)

  size_t frameSamples_ = 0; // samples 16-bit cho 1 frame

  RawCallback rawCallback_;
  OpusCallback opusCallback_;

  // Spinlock for ISR-safe access (defined in .cpp to avoid header pollution)
  struct SpinlockWrapper;
  SpinlockWrapper *spinlock_;

  // Ring buffers trong PSRAM (declared after spinlock to match initialization
  // order) Ring buffers (FreeRTOS/ESP RingBuffer)
  RingbufHandle_t rawPcmBuffer_ = nullptr;
  RingbufHandle_t opusOutputBuffer_ = nullptr;
  RingbufHandle_t encodePcmBuffer_ = nullptr;

  // Storage for static buffers (PSRAM)
  uint8_t *rawPcmStorage_ = nullptr;
  StaticRingbuffer_t *rawPcmStruct_ = nullptr;

  uint8_t *opusOutputStorage_ = nullptr;
  StaticRingbuffer_t *opusOutputStruct_ = nullptr;

  // Internal RAM buffer storage (optional, can use dynamic if small)
  // Using dynamic xRingbufferCreate for internal RAM to keep it simple unless
  // we want static there too.

  // Temporary buffer cho encoding
  std::vector<int16_t> tempEncodeFrame_;

  void ensureBitCvtConfigured();
  void ensureRateCvtConfigured();
  void ensureAlcConfigured();
  void ensureEqConfigured();
  void ensureGmfEncoderConfigured();
  void cleanupGmfResources();

  void processAlc(int16_t *samples, int count);
  void processEq(int16_t *samples, int count);

  bool encodeWithGmf(const int16_t *pcm, size_t samples,
                     std::vector<uint8_t> &out);

public:
  // Process encoding queue - MUST be called from non-ISR context!
  void processEncodingQueue();
};
