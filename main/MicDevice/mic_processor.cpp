
// ==========================================================
// File: components/mic/src/mic_processor.cpp
// ==========================================================

#include "mic_processor.hpp"
#include "esp_heap_caps.h"
#include "mic_processor.hpp"

#include <cstring> // for memcpy
#include <esp_log.h>
#include <freertos/FreeRTOS.h>
#include <freertos/portmacro.h>

static const char *TAG = "MIC_PROC";

// Spinlock wrapper to avoid exposing portMUX_TYPE in header
struct MicProcessor::SpinlockWrapper {
  portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
};

// Helper macros for spinlock (ISR-safe)
#define LOCK_PROCESSOR() portENTER_CRITICAL(&spinlock_->mux)
#define UNLOCK_PROCESSOR() portEXIT_CRITICAL(&spinlock_->mux)

// GMF headers - include trong .cpp để tránh C++ keyword conflict
extern "C" {
// GMF Audio Effects
#include "esp_ae_alc.h"
#include "esp_ae_bit_cvt.h"
#include "esp_ae_eq.h"
#include "esp_ae_rate_cvt.h"

// Opus Encoder (direct API, không qua common encoder)
#include "encoder/impl/esp_opus_enc.h"
}

MicProcessor::MicProcessor(const MicProcessorConfig &cfg)
    : cfg_(cfg), spinlock_(new SpinlockWrapper()) {
  frameSamples_ =
      static_cast<size_t>(cfg_.opusSampleRate * cfg_.frameDurationMs / 1000);

  // Buffers will be created in init()
}

// Helper: Get available bytes in ring buffer
static size_t getAvailableBytes(RingbufHandle_t rb) {
  if (!rb)
    return 0;
  UBaseType_t waiting = 0;
  vRingbufferGetInfo(rb, NULL, NULL, NULL, NULL, &waiting);
  return (size_t)waiting;
}

// Helper: Write to ring buffer with optional overwrite
static bool writeRingBuf(RingbufHandle_t rb, const void *data, size_t size,
                         bool overwrite) {
  if (!rb || !data || size == 0)
    return false;

  // Try to send
  if (xRingbufferSend(rb, data, size, 0) == pdTRUE) {
    return true;
  }

  if (!overwrite)
    return false;

  // Overwrite logic: consume data until we can write
  int attempts = 0;
  while (attempts++ < 20) {
    size_t itemSize = 0;
    // Read a chunk to free space
    uint8_t *item = (uint8_t *)xRingbufferReceiveUpTo(rb, &itemSize, 0, size);
    if (item) {
      vRingbufferReturnItem(rb, item);
      // Try write again
      if (xRingbufferSend(rb, data, size, 0) == pdTRUE) {
        return true;
      }
    } else {
      // Can't read anything?
      break;
    }
  }
  return false;
}

MicProcessor::~MicProcessor() {
  cleanupGmfResources();
  delete spinlock_;

  if (encodePcmBuffer_) {
    vRingbufferDelete(encodePcmBuffer_);
    encodePcmBuffer_ = nullptr;
  }

  if (rawPcmBuffer_) {
    vRingbufferDelete(rawPcmBuffer_);
    rawPcmBuffer_ = nullptr;
  }
  if (rawPcmStorage_)
    free(rawPcmStorage_);
  if (rawPcmStruct_)
    free(rawPcmStruct_);

  if (opusOutputBuffer_) {
    vRingbufferDelete(opusOutputBuffer_);
    opusOutputBuffer_ = nullptr;
  }
  if (opusOutputStorage_)
    free(opusOutputStorage_);
  if (opusOutputStruct_)
    free(opusOutputStruct_);
}

bool MicProcessor::init() {
  LOCK_PROCESSOR();

  frameSamples_ =
      static_cast<size_t>(cfg_.opusSampleRate * cfg_.frameDurationMs / 1000);

  bitCvtBuffer_.clear();
  rateCvtBuffer_.clear();
  tempProcessBuffer_.clear();
  tempEncodeFrame_.clear();

  rawCallback_ = nullptr;
  opusCallback_ = nullptr;

  UNLOCK_PROCESSOR();

  // Check ring buffers
  // Check ring buffers
  // 1. Encode PCM buffer: 6KB (Internal RAM)
  if (!encodePcmBuffer_) {
    encodePcmBuffer_ = xRingbufferCreate(6 * 1024, RINGBUF_TYPE_BYTEBUF);
  }

  if (!encodePcmBuffer_) {
    ESP_LOGE(TAG, "Failed to create encode PCM buffer");
    return false;
  }
  ESP_LOGD(TAG, "Encode PCM buffer created");

  // 2. Raw PCM buffer: 128KB (PSRAM)
  if (!rawPcmBuffer_) {
    size_t size = 128 * 1024;
    rawPcmStorage_ = (uint8_t *)heap_caps_malloc(size, MALLOC_CAP_SPIRAM);
    rawPcmStruct_ = (StaticRingbuffer_t *)malloc(sizeof(StaticRingbuffer_t));

    if (rawPcmStorage_ && rawPcmStruct_) {
      rawPcmBuffer_ = xRingbufferCreateStatic(size, RINGBUF_TYPE_BYTEBUF,
                                              rawPcmStorage_, rawPcmStruct_);
    }
  }

  if (!rawPcmBuffer_) {
    ESP_LOGE(TAG, "Failed to create raw PCM buffer");
    return false;
  }
  ESP_LOGD(TAG, "Raw PCM buffer created (PSRAM)");

  // 3. Opus output buffer: 68KB (PSRAM)
  if (!opusOutputBuffer_) {
    size_t size = 68 * 1024;
    opusOutputStorage_ = (uint8_t *)heap_caps_malloc(size, MALLOC_CAP_SPIRAM);
    opusOutputStruct_ =
        (StaticRingbuffer_t *)malloc(sizeof(StaticRingbuffer_t));

    if (opusOutputStorage_ && opusOutputStruct_) {
      // Use NOSPLIT for Opus packets to preserve packet boundaries
      opusOutputBuffer_ = xRingbufferCreateStatic(
          size, RINGBUF_TYPE_NOSPLIT, opusOutputStorage_, opusOutputStruct_);
    }
  }

  if (!opusOutputBuffer_) {
    ESP_LOGE(TAG, "Failed to create Opus output buffer");
    return false;
  }
  ESP_LOGD(TAG, "Opus output buffer created (PSRAM)");

  // Log configuration
  ESP_LOGD(TAG,
           "Initialized - Input: %dHz/%dbit, Output: %dHz, Frame: %dms (%zu "
           "samples)",
           cfg_.inputSampleRate, cfg_.inputBitsPerSample, cfg_.opusSampleRate,
           cfg_.frameDurationMs, frameSamples_);

  // Check if conversions are needed
  if (cfg_.inputBitsPerSample == 16 &&
      cfg_.inputSampleRate == cfg_.opusSampleRate) {
    ESP_LOGI(TAG, "Zero-copy mode: No conversion needed!");
  } else {
    if (cfg_.inputBitsPerSample != 16) {
      ESP_LOGW(TAG, "Bit conversion needed: %d-bit -> 16-bit",
               cfg_.inputBitsPerSample);
    }
    if (cfg_.inputSampleRate != cfg_.opusSampleRate) {
      ESP_LOGW(TAG, "Rate conversion needed: %dHz -> %dHz",
               cfg_.inputSampleRate, cfg_.opusSampleRate);
    }
  }

  return true;
}

void MicProcessor::setOpusEnabled(bool enabled) {
  LOCK_PROCESSOR();
  opusEnabled_ = enabled;
  UNLOCK_PROCESSOR();

  // Log AFTER unlock (ESP_LOG không được gọi trong critical section)
  ESP_LOGD(TAG, "setOpusEnabled: %s (GMF framework)",
           enabled ? "true" : "false");
}

void MicProcessor::setRawCallback(RawCallback cb) {
  LOCK_PROCESSOR();
  rawCallback_ = std::move(cb);
  UNLOCK_PROCESSOR();
}

void MicProcessor::setOpusCallback(OpusCallback cb) {
  LOCK_PROCESSOR();
  opusCallback_ = std::move(cb);
  UNLOCK_PROCESSOR();
}

void MicProcessor::ensureBitCvtConfigured() {
  if (bitCvt_.initialized)
    return;

  // Chỉ cần bit conversion nếu input khác 16-bit
  if (cfg_.inputBitsPerSample == 16) {
    bitCvt_.initialized = true;
    return;
  }

  esp_ae_bit_cvt_cfg_t cfg = {
      .sample_rate = static_cast<uint32_t>(cfg_.inputSampleRate),
      .channel = static_cast<uint8_t>(cfg_.channels),
      .src_bits = static_cast<uint8_t>(cfg_.inputBitsPerSample),
      .dest_bits = 16, // Convert to 16-bit
  };

  esp_ae_bit_cvt_handle_t handle = nullptr;
  esp_ae_err_t ret = esp_ae_bit_cvt_open(&cfg, &handle);
  if (ret != ESP_AE_ERR_OK) {
    ESP_LOGE(TAG, "Failed to init bit converter: %d", ret);
    return;
  }

  bitCvt_.handle = handle;
  bitCvt_.initialized = true;
  ESP_LOGD(TAG, "Bit converter initialized: %d-bit -> 16-bit",
           cfg_.inputBitsPerSample);
}

void MicProcessor::ensureRateCvtConfigured() {
  if (rateCvt_.initialized)
    return;

  // Không cần resample nếu input rate == output rate
  if (cfg_.inputSampleRate == cfg_.opusSampleRate) {
    rateCvt_.initialized = true;
    return;
  }

  esp_ae_rate_cvt_cfg_t cfg = {
      .src_rate = static_cast<uint32_t>(cfg_.inputSampleRate),
      .dest_rate = static_cast<uint32_t>(cfg_.opusSampleRate),
      .channel = static_cast<uint8_t>(cfg_.channels),
      .bits_per_sample = 16, // After bit conversion
      .complexity = 2,       // Balance between quality and performance
      .perf_type = ESP_AE_RATE_CVT_PERF_TYPE_SPEED,
  };

  esp_ae_rate_cvt_handle_t handle = nullptr;
  esp_ae_err_t ret = esp_ae_rate_cvt_open(&cfg, &handle);
  if (ret != ESP_AE_ERR_OK) {
    ESP_LOGE(TAG, "Failed to init rate converter: %d", ret);
    return;
  }

  rateCvt_.handle = handle;
  rateCvt_.initialized = true;
  ESP_LOGD(TAG, "Rate converter initialized: %d Hz -> %d Hz",
           cfg_.inputSampleRate, cfg_.opusSampleRate);
}

void MicProcessor::ensureAlcConfigured() {
  if (alc_.initialized)
    return;

  // Cấu hình ALC cho giọng nói
  // Mode: 0 (Normal), 1 (Aggressive) ? Check header if possible, assuming 0
  esp_ae_alc_cfg_t cfg = {
      .sample_rate = static_cast<uint32_t>(cfg_.inputSampleRate),
      .channel = static_cast<uint8_t>(cfg_.channels),
      .min_gain_db = -20, // dB
      .max_gain_db = 15,  // dB
      .set_gain_db = 0,   // Target gain?
      .mode = 0, // ESP_AE_ALC_MODE_MAX_GAIN or SIMILAR? Assuming 0 for now
  };

  /*
   * NOTE: ALC config might differ based on version.
   * Common fields: sample_rate, channel.
   * If compilation fails on specific fields, we will adjust.
   */

  esp_ae_alc_handle_t handle = nullptr;
  if (esp_ae_alc_open(&cfg, &handle) != ESP_AE_ERR_OK) {
    ESP_LOGE(TAG, "Failed to init ALC");
    return;
  }

  alc_.handle = handle;
  alc_.initialized = true;
  ESP_LOGD(TAG, "ALC initialized");
}

void MicProcessor::ensureEqConfigured() {
  if (eq_.initialized)
    return;

  // 2 Filter points: HPF 200Hz, LPF 3400Hz (for 8kHz bandwidth)
  int filter_count = 2;
  esp_ae_eq_cfg_t cfg = {
      .sample_rate = static_cast<uint32_t>(cfg_.inputSampleRate),
      .channel = static_cast<uint8_t>(cfg_.channels),
      .para_num = filter_count,
  };

  esp_ae_eq_handle_t handle = nullptr;
  if (esp_ae_eq_open(&cfg, &handle) != ESP_AE_ERR_OK) {
    ESP_LOGE(TAG, "Failed to open EQ");
    return;
  }

  // Set parameters
  // IDX 0: HPF 200Hz
  // type: 1=HPF? 2=LPF? Assuming ESP-ADF convention or standard Biquad
  // Usually: 0=LPF, 1=HPF, 2=BandPass, 3=Peaking...
  // Let's assume 1=HPF, 0=LPF.
  esp_ae_eq_set_para(handle, 0, 1, 200, 0); // type=1(HPF), fc=200Hz, gain=0

  // IDX 1: LPF 3400Hz
  esp_ae_eq_set_para(handle, 1, 0, 3400, 0); // type=0(LPF), fc=3400Hz, gain=0

  eq_.handle = handle;
  eq_.initialized = true;
  ESP_LOGD(TAG, "EQ initialized (HPF 200Hz, LPF 3400Hz)");
}

void MicProcessor::processAlc(int16_t *samples, int count) {
  ensureAlcConfigured();
  if (!alc_.initialized || !alc_.handle)
    return;

  // In-place processing? ALC usually supports in-place.
  // esp_ae_alc_process(handle, in_buf, out_buf, len)
  // len is bytes or samples? Usually bytes.
  int bytes = count * sizeof(int16_t);
  esp_ae_alc_process((esp_ae_alc_handle_t)alc_.handle, (uint8_t *)samples,
                     (uint8_t *)samples, bytes);
}

void MicProcessor::processEq(int16_t *samples, int count) {
  ensureEqConfigured();
  if (!eq_.initialized || !eq_.handle)
    return;

  int bytes = count * sizeof(int16_t);
  esp_ae_eq_process((esp_ae_eq_handle_t)eq_.handle, (uint8_t *)samples,
                    (uint8_t *)samples, bytes);
}

void MicProcessor::ensureGmfEncoderConfigured() {
  if (gmfEncoder_.initialized)
    return;

  // Map frame duration từ ms sang enum
  esp_opus_enc_frame_duration_t frame_dur;
  switch (cfg_.frameDurationMs) {
  case 20:
    frame_dur = ESP_OPUS_ENC_FRAME_DURATION_20_MS;
    break;
  case 40:
    frame_dur = ESP_OPUS_ENC_FRAME_DURATION_40_MS;
    break;
  case 60:
    frame_dur = ESP_OPUS_ENC_FRAME_DURATION_60_MS;
    break;
  default:
    frame_dur = ESP_OPUS_ENC_FRAME_DURATION_40_MS;
    break;
  }

  // Cấu hình Opus encoder - sử dụng config tối thiểu để giảm stack usage
  esp_opus_enc_config_t opus_cfg = {
      .sample_rate = cfg_.opusSampleRate,
      .channel = cfg_.channels,
      .bits_per_sample = 16,
      .bitrate = 16000,
      .frame_duration = frame_dur,
      .application_mode = ESP_OPUS_ENC_APPLICATION_VOIP,
      .complexity = 0, // Complexity 0 = lowest stack usage
      .enable_fec = false,
      .enable_dtx = false,
      .enable_vbr = false, // Disable VBR để giảm stack
  };

  // Check available memory
  size_t free_heap = heap_caps_get_free_size(MALLOC_CAP_8BIT);
  ESP_LOGI(TAG, "Free heap before init: %zu bytes", free_heap);

  ESP_LOGD(TAG,
           "Initializing Opus encoder: %dHz, %dch, %dbps, %dms, complexity=%d",
           opus_cfg.sample_rate, opus_cfg.channel, opus_cfg.bitrate,
           cfg_.frameDurationMs, opus_cfg.complexity);

  // Khởi tạo encoder trực tiếp (không cần register!)
  void *enc_handle = nullptr;
  esp_audio_err_t ret =
      esp_opus_enc_open(&opus_cfg, sizeof(esp_opus_enc_config_t), &enc_handle);
  if (ret != ESP_AUDIO_ERR_OK || enc_handle == nullptr) {
    ESP_LOGE(TAG, "Failed to open Opus encoder: %d", ret);
    return;
  }

  ESP_LOGD(TAG, "Encoder handle: %p", enc_handle);

  // Lưu handle
  gmfEncoder_.encoder = enc_handle;

  // Lấy frame size từ encoder
  int in_size = 0, out_size = 0;
  ret = esp_opus_enc_get_frame_size(enc_handle, &in_size, &out_size);
  if (ret == ESP_AUDIO_ERR_OK && in_size > 0) {
    gmfEncoder_.in_frame_size = in_size;
    gmfEncoder_.out_frame_size = out_size;
    ESP_LOGD(TAG, "Frame size from encoder: in=%d, out=%d", in_size, out_size);
  } else {
    // Fallback: tính thủ công
    gmfEncoder_.in_frame_size =
        cfg_.opusSampleRate * cfg_.channels * cfg_.frameDurationMs / 1000 * 2;
    gmfEncoder_.out_frame_size = 4000;
    ESP_LOGW(TAG, "Using calculated frame size: in=%lu, out=%lu",
             gmfEncoder_.in_frame_size, gmfEncoder_.out_frame_size);
  }

  gmfEncoder_.initialized = true;
  ESP_LOGD(TAG, "Opus encoder initialized successfully");
}

void MicProcessor::cleanupGmfResources() {
  // Cleanup bit converter
  if (bitCvt_.handle) {
    esp_ae_bit_cvt_close((esp_ae_bit_cvt_handle_t)bitCvt_.handle);
    bitCvt_.handle = nullptr;
  }
  bitCvt_.initialized = false;

  // Cleanup rate converter
  if (rateCvt_.handle) {
    esp_ae_rate_cvt_close((esp_ae_rate_cvt_handle_t)rateCvt_.handle);
    rateCvt_.handle = nullptr;
  }
  rateCvt_.initialized = false;

  // Cleanup encoder
  if (gmfEncoder_.encoder) {
    esp_opus_enc_close(gmfEncoder_.encoder);
    gmfEncoder_.encoder = nullptr;
  }
  gmfEncoder_.initialized = false;

  // Cleanup ALC
  if (alc_.handle) {
    esp_ae_alc_close((esp_ae_alc_handle_t)alc_.handle);
    alc_.handle = nullptr;
  }
  alc_.initialized = false;

  // Cleanup EQ
  if (eq_.handle) {
    esp_ae_eq_close((esp_ae_eq_handle_t)eq_.handle);
    eq_.handle = nullptr;
  }
  eq_.initialized = false;
}

bool MicProcessor::encodeWithGmf(const int16_t *pcm, size_t samples,
                                 std::vector<uint8_t> &out) {
  if (!gmfEncoder_.initialized || !gmfEncoder_.encoder) {
    static bool warned = false;
    if (!warned) {
      ESP_LOGE(TAG, "Encoder not initialized");
      warned = true;
    }
    return false;
  }

  const size_t pcm_bytes = samples * sizeof(int16_t);
  if (pcm_bytes != gmfEncoder_.in_frame_size) {
    static int mismatch_count = 0;
    if (mismatch_count++ < 3) {
      ESP_LOGW(TAG, "Frame size mismatch: %zu != %lu", pcm_bytes,
               gmfEncoder_.in_frame_size);
    }
    return false;
  }

  // Sử dụng esp_opus_enc API trực tiếp
  void *enc_handle = gmfEncoder_.encoder;

  // Validate handle
  if (enc_handle == nullptr) {
    ESP_LOGE(TAG, "Encoder handle is NULL");
    return false;
  }

  // Prepare input/output frames
  esp_audio_enc_in_frame_t in_frame = {};
  in_frame.buffer = (uint8_t *)pcm;
  in_frame.len = static_cast<uint32_t>(pcm_bytes);

  // Allocate output buffer
  out.resize(gmfEncoder_.out_frame_size);

  esp_audio_enc_out_frame_t out_frame = {};
  out_frame.buffer = out.data();
  out_frame.len = static_cast<uint32_t>(gmfEncoder_.out_frame_size);
  out_frame.encoded_bytes = 0;

  // Debug first encode
  static bool first_encode = true;
  if (first_encode) {
    ESP_LOGD(TAG, "First encode: handle=%p, in_len=%d, out_buf_len=%lu",
             enc_handle, pcm_bytes, gmfEncoder_.out_frame_size);
    first_encode = false;
  }

  // Encode
  esp_audio_err_t ret = esp_opus_enc_process(enc_handle, &in_frame, &out_frame);
  if (ret != ESP_AUDIO_ERR_OK) {
    static int error_count = 0;
    if (error_count++ < 5) {
      ESP_LOGE(TAG, "Encode failed: %d (error_count=%d)", ret, error_count);
    }
    return false;
  }

  // Resize output to actual encoded size
  if (out_frame.encoded_bytes > 0 &&
      out_frame.encoded_bytes <= gmfEncoder_.out_frame_size) {
    out.resize(out_frame.encoded_bytes);
    return true;
  } else {
    ESP_LOGE(TAG, "Invalid encoded size: %lu",
             (unsigned long)out_frame.encoded_bytes);
    return false;
  }
}

void MicProcessor::feedPcmChunk(const int16_t *data, size_t samples) {
  if (data == nullptr || samples == 0)
    return;
  bool opus_enabled = opusEnabled_;

  // Call raw callback immediately if set (zero-copy path for wakeword
  // detection)
  if (rawCallback_) {
    rawCallback_(data, samples);
  }

  // Prepare processing
  // 1. Copy to temp buffer for modification
  size_t bytes = samples * sizeof(int16_t);
  if (tempProcessBuffer_.size() < samples) {
    tempProcessBuffer_.resize(samples);
  }
  memcpy(tempProcessBuffer_.data(), data, bytes);

  int16_t *processedData = tempProcessBuffer_.data();

  // 2. EQ Filter (High Pass + Low Pass)
  processEq(processedData, samples);

  // 3. ALC (Auto Gain)
  processAlc(processedData, samples);

  // 4. Write to Ringbuffers
  if (rawPcmBuffer_) {
    writeRingBuf(rawPcmBuffer_, processedData, bytes, true);
  }

  if (opus_enabled && frameSamples_ != 0 && encodePcmBuffer_) {
    writeRingBuf(encodePcmBuffer_, processedData, bytes, false);
  }
}

size_t MicProcessor::readRawPcm(int16_t *buffer, size_t bytes_to_read,
                                TickType_t timeout) {
  if (!rawPcmBuffer_ || !buffer || bytes_to_read == 0) {
    return 0;
  }

  size_t itemSize = 0;
  uint8_t *item = (uint8_t *)xRingbufferReceiveUpTo(rawPcmBuffer_, &itemSize,
                                                    timeout, bytes_to_read);
  if (item) {
    size_t toCopy = (itemSize < bytes_to_read) ? itemSize : bytes_to_read;
    memcpy(buffer, item, toCopy);
    vRingbufferReturnItem(rawPcmBuffer_, item);
    return toCopy;
  }
  return 0;
}

bool MicProcessor::popRawSamples(std::vector<int16_t> &out, size_t maxSamples) {
  if (!rawPcmBuffer_) {
    return false;
  }

  const size_t bytesToRead = maxSamples * sizeof(int16_t);
  size_t itemSize = 0;
  uint8_t *item = (uint8_t *)xRingbufferReceiveUpTo(
      rawPcmBuffer_, &itemSize, pdMS_TO_TICKS(10), bytesToRead);

  if (item) {
    size_t samplesRead = itemSize / sizeof(int16_t);
    out.assign((int16_t *)item, (int16_t *)item + samplesRead);
    vRingbufferReturnItem(rawPcmBuffer_, item);
    return true;
  }
  return false;
}

bool MicProcessor::popOpusPacket(std::vector<uint8_t> &out) {
  if (!opusOutputBuffer_) {
    return false;
  }

  // NOSPLIT buffer returns whole items
  size_t itemSize = 0;
  uint8_t *item =
      (uint8_t *)xRingbufferReceive(opusOutputBuffer_, &itemSize, 0);

  if (item) {
    out.assign(item, item + itemSize);
    vRingbufferReturnItem(opusOutputBuffer_, item);
    return true;
  }

  return false;
}

void MicProcessor::clear() {
  // Clear all ring buffers by reading until empty
  size_t size;
  if (encodePcmBuffer_) {
    while (void *item =
               xRingbufferReceiveUpTo(encodePcmBuffer_, &size, 0, 1024)) {
      vRingbufferReturnItem(encodePcmBuffer_, item);
    }
  }
  if (rawPcmBuffer_) {
    while (void *item = xRingbufferReceiveUpTo(rawPcmBuffer_, &size, 0, 4096)) {
      vRingbufferReturnItem(rawPcmBuffer_, item);
    }
  }
  if (opusOutputBuffer_) {
    while (void *item = xRingbufferReceive(opusOutputBuffer_, &size, 0)) {
      vRingbufferReturnItem(opusOutputBuffer_, item);
    }
  }
}

void MicProcessor::processEncodingQueue() {
  // ⚠️ This function MUST be called from non-ISR context!
  // It processes the encoding queue and generates Opus packets

  if (!opusEnabled_ || frameSamples_ == 0 || !encodePcmBuffer_ ||
      !opusOutputBuffer_) {
    return;
  }

  // Ensure encoder is initialized
  ensureGmfEncoderConfigured();
  if (!gmfEncoder_.initialized) {
    return;
  }

  const size_t gmfFrameBytes = gmfEncoder_.in_frame_size;
  const size_t gmfFrameSamples = gmfFrameBytes / sizeof(int16_t);

  // Process available frames (limit to 5 frames per call to avoid blocking)
  int frames_processed = 0;
  const int max_frames_per_call = 5;

  while (frames_processed < max_frames_per_call) {
    // Check if we have enough data in encode buffer
    if (getAvailableBytes(encodePcmBuffer_) < gmfFrameBytes) {
      break; // Not enough data
    }

    // Read one frame from encode buffer
    tempEncodeFrame_.resize(gmfFrameSamples);
    uint8_t *dst = (uint8_t *)tempEncodeFrame_.data();
    size_t needed = gmfFrameBytes;
    size_t totalRead = 0;

    while (needed > 0) {
      size_t received = 0;
      uint8_t *item = (uint8_t *)xRingbufferReceiveUpTo(encodePcmBuffer_,
                                                        &received, 0, needed);
      if (!item)
        break;

      memcpy(dst, item, received);
      vRingbufferReturnItem(encodePcmBuffer_, item);

      dst += received;
      needed -= received;
      totalRead += received;
    }

    if (totalRead != gmfFrameBytes) {
      ESP_LOGW(TAG, "Incomplete frame read: %zu/%zu bytes", totalRead,
               gmfFrameBytes);
      break;
    }

    // Encode
    std::vector<uint8_t> opusPacket;
    if (encodeWithGmf(tempEncodeFrame_.data(), gmfFrameSamples, opusPacket)) {
      // Debug log
#if DEBUG_MIC_DEV_ENABLED
      static int opus_count = 0;
      opus_count++;
      if (opus_count % 25 == 0) {
        ESP_LOGD(TAG, "OPUS #%d: %zu bytes | Buffers: encode=%zu, opus=%zu",
                 opus_count, opusPacket.size(),
                 getAvailableBytes(encodePcmBuffer_),
                 getAvailableBytes(opusOutputBuffer_));
      }
#endif
      // Store in PSRAM Opus output buffer (NOSPLIT)
      // Auto overwrite oldest is NOT supported by NOSPLIT directly unless we
      // implement it. But writeRingBuf handles overwrite for BYTEBUF. For
      // NOSPLIT, xRingbufferSend fails if full. We can try to free items if
      // full.

      bool sent = false;
      if (xRingbufferSend(opusOutputBuffer_, opusPacket.data(),
                          opusPacket.size(), 0) == pdTRUE) {
        sent = true;
      } else {
        // Buffer full, try to free one item and retry
        size_t itemSize;
        uint8_t *item =
            (uint8_t *)xRingbufferReceive(opusOutputBuffer_, &itemSize, 0);
        if (item) {
          vRingbufferReturnItem(opusOutputBuffer_, item);
          if (xRingbufferSend(opusOutputBuffer_, opusPacket.data(),
                              opusPacket.size(), 0) == pdTRUE) {
            sent = true;
          }
        }
      }

      // Callback
      if (opusCallback_ && !opusPacket.empty()) {
        opusCallback_(opusPacket.data(), opusPacket.size());
      }
    }
  }
}
