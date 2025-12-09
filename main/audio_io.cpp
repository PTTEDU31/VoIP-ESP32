#include "audio_io.h"

#include "MicDevice/mic_device.hpp"
#include "driver/i2s_pdm.h"
#include "driver/i2s_std.h"
#include "esp_err.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "hal/i2s_types.h"
#include <math.h>
#include <string.h>

// ESP-ADF Resample Filter
#include "filter_resample.h"

static const char *TAG = "AUDIO_IO";

/**************************************************************
 * AUDIO CONFIG
 **************************************************************/
#define SAMPLE_RATE 16000
#define FRAME_MS 20
#define PCM_SAMPLES (SAMPLE_RATE * FRAME_MS / 1000) // 160
#define PCM_BYTES (PCM_SAMPLES * sizeof(int16_t))   // 320 bytes PCM16
#define G711_BYTES (PCM_SAMPLES)                    // 160 bytes G711A

/**************************************************************
 * GPIO CONFIG
 **************************************************************/
#define PDM_CLK_GPIO 7
#define PDM_DIN_GPIO 8

#define SPK_BCLK_GPIO 47
#define SPK_WS_GPIO 38
#define SPK_DOUT_GPIO 48

/**************************************************************
 * HANDLE & STATE
 **************************************************************/
static i2s_chan_handle_t spk_tx = NULL;

static TaskHandle_t spk_task_hdl = NULL;

/**************************************************************
 * JITTER BUFFER
 **************************************************************/
#define JB_FRAMES 8 // 8 * 20 = 160 ms

typedef struct {
  int16_t pcm[PCM_SAMPLES];
  int samples;
} pcm_frame_t;

static QueueHandle_t s_jb_queue = NULL;

/**************************************************************
 * G.711 A-law
 **************************************************************/
static uint8_t linear2alaw(int16_t pcm) {
  uint8_t sign = 0;
  uint8_t exponent = 0;
  uint8_t mantissa = 0;
  uint8_t alaw = 0;

  int16_t sample = pcm;

  if (sample < 0) {
    sample = -sample;
    sign = 0x80;
  }

  if (sample > 0x7FF)
    sample = 0x7FF;
  sample += 0x84;

  if (sample >= 0x400)
    exponent = 7;
  else if (sample >= 0x200)
    exponent = 6;
  else if (sample >= 0x100)
    exponent = 5;
  else if (sample >= 0x080)
    exponent = 4;
  else if (sample >= 0x040)
    exponent = 3;
  else if (sample >= 0x020)
    exponent = 2;
  else if (sample >= 0x010)
    exponent = 1;
  else
    exponent = 0;

  mantissa = (sample >> (exponent + 3)) & 0x0F;
  alaw = sign | (exponent << 4) | mantissa;

  return alaw ^ 0xD5;
}

static int16_t alaw2linear(uint8_t a) {
  a ^= 0xD5;

  int sign = a & 0x80;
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
 * RESAMPLE STATE & FUNCTIONS (ESP-ADF rsp_filter)
 **************************************************************/

// Resample handles
static void *s_resample_mic_16k_to_8k_1 = NULL; // MIC resample 1
static void *s_resample_mic_16k_to_8k_2 = NULL; // MIC resample 2
static void *s_resample_spk_8k_to_16k = NULL;   // SPEAKER resample

// Initialize resamplers
static esp_err_t resample_init(void) {
  // MIC Resample 1: 16kHz → 8kHz (downsample)
  rsp_filter_cfg_t filter_cfg_1 = DEFAULT_RESAMPLE_FILTER_CONFIG();
  filter_cfg_1.src_ch = 1;
  filter_cfg_1.src_rate = 16000;
  filter_cfg_1.dest_ch = 1;
  filter_cfg_1.dest_rate = 8000;
  filter_cfg_1.complexity = 0;
  filter_cfg_1.stack_in_ext = true;
  filter_cfg_1.max_indata_bytes =
      1024; // 16kHz * 20ms * 2 bytes = 640, buffer 1024

  s_resample_mic_16k_to_8k_1 = rsp_filter_init(&filter_cfg_1);
  if (!s_resample_mic_16k_to_8k_1) {
    ESP_LOGE(TAG, "Failed to create mic resample 1");
    return ESP_FAIL;
  }

  // MIC Resample 2: 16kHz → 8kHz (downsample)
  rsp_filter_cfg_t filter_cfg_2 = DEFAULT_RESAMPLE_FILTER_CONFIG();
  filter_cfg_2.src_ch = 1;
  filter_cfg_2.src_rate = 16000;
  filter_cfg_2.dest_ch = 1;
  filter_cfg_2.dest_rate = 8000;
  filter_cfg_2.complexity = 0;
  filter_cfg_2.stack_in_ext = true;
  filter_cfg_2.max_indata_bytes = 1024;

  s_resample_mic_16k_to_8k_2 = rsp_filter_init(&filter_cfg_2);
  if (!s_resample_mic_16k_to_8k_2) {
    ESP_LOGE(TAG, "Failed to create mic resample 2");
    return ESP_FAIL;
  }

  // SPEAKER Resample: 8kHz → 16kHz (upsample)
  rsp_filter_cfg_t filter_cfg_spk = DEFAULT_RESAMPLE_FILTER_CONFIG();
  filter_cfg_spk.src_ch = 1;
  filter_cfg_spk.src_rate = 8000;
  filter_cfg_spk.dest_ch = 1;
  filter_cfg_spk.dest_rate = 16000;
  filter_cfg_spk.complexity = 0;
  filter_cfg_spk.stack_in_ext = true;
  filter_cfg_spk.max_indata_bytes =
      512; // 8kHz * 20ms * 2 bytes = 320, buffer 512

  s_resample_spk_8k_to_16k = rsp_filter_init(&filter_cfg_spk);
  if (!s_resample_spk_8k_to_16k) {
    ESP_LOGE(TAG, "Failed to create speaker resample");
    return ESP_FAIL;
  }

  ESP_LOGI(TAG, "Resamplers initialized (16k→8k x2, 8k→16k x1)");
  return ESP_OK;
}

// Cleanup resamplers
static void resample_cleanup(void) {
  if (s_resample_mic_16k_to_8k_1) {
    rsp_filter_destroy(s_resample_mic_16k_to_8k_1);
    s_resample_mic_16k_to_8k_1 = NULL;
  }
  if (s_resample_mic_16k_to_8k_2) {
    rsp_filter_destroy(s_resample_mic_16k_to_8k_2);
    s_resample_mic_16k_to_8k_2 = NULL;
  }
  if (s_resample_spk_8k_to_16k) {
    rsp_filter_destroy(s_resample_spk_8k_to_16k);
    s_resample_spk_8k_to_16k = NULL;
  }
}

// MIC: Resample 16kHz → 8kHz (using resample 1)
static int resample_mic_16k_to_8k_1(const int16_t *in, int in_samples,
                                    int16_t *out, int out_max_samples) {
  if (!s_resample_mic_16k_to_8k_1)
    return 0;

  int in_bytes = in_samples * sizeof(int16_t);
  int out_bytes = out_max_samples * sizeof(int16_t);

  int ret = rsp_filter_process(s_resample_mic_16k_to_8k_1, (unsigned char *)in,
                               in_bytes, (unsigned char *)out, &out_bytes);

  if (ret != 0) {
    ESP_LOGE(TAG, "Mic resample 1 failed: %d", ret);
    return 0;
  }

  return out_bytes / sizeof(int16_t);
}

// MIC: Resample 16kHz → 8kHz (using resample 2)
static int resample_mic_16k_to_8k_2(const int16_t *in, int in_samples,
                                    int16_t *out, int out_max_samples) {
  if (!s_resample_mic_16k_to_8k_2)
    return 0;

  int in_bytes = in_samples * sizeof(int16_t);
  int out_bytes = out_max_samples * sizeof(int16_t);

  int ret = rsp_filter_process(s_resample_mic_16k_to_8k_2, (unsigned char *)in,
                               in_bytes, (unsigned char *)out, &out_bytes);

  if (ret != 0) {
    ESP_LOGE(TAG, "Mic resample 2 failed: %d", ret);
    return 0;
  }

  return out_bytes / sizeof(int16_t);
}

// SPEAKER: Resample 8kHz → 16kHz
static int resample_spk_8k_to_16k(const int16_t *in, int in_samples,
                                  int16_t *out, int out_max_samples) {
  if (!s_resample_spk_8k_to_16k)
    return 0;

  int in_bytes = in_samples * sizeof(int16_t);
  int out_bytes = out_max_samples * sizeof(int16_t);

  int ret = rsp_filter_process(s_resample_spk_8k_to_16k, (unsigned char *)in,
                               in_bytes, (unsigned char *)out, &out_bytes);

  if (ret != 0) {
    ESP_LOGE(TAG, "Speaker resample failed: %d", ret);
    return 0;
  }

  return out_bytes / sizeof(int16_t);
}

/**************************************************************
 * FILTER STATE
 **************************************************************/
// Filter state moved to MicProcessor (ESP-ADF Pipeline)
#define MIC_PRE_GAIN 1.0f // ALC handles gain now
static float s_spk_volume = 1.0f;

/**************************************************************
 * TX PATH: PDM → PCM → FILTER → AGC → G.711A
 **************************************************************/
int audio_io_fill_g711(unsigned char *data, int max_len) {
  if (max_len < G711_BYTES)
    return 0;

  int16_t pcm[PCM_SAMPLES];

  // Read raw PCM from MicDevice
  // Timeout set to slightly more than frame duration to allow for jitter
  size_t bytesRead = MicDevice::getInstance().readRawPcm(
      pcm, PCM_BYTES, pdMS_TO_TICKS(FRAME_MS + 5));

  if (bytesRead != PCM_BYTES) {
    return 0;
  }

  /*************************************************
   * 6) Encode G.711A (MicProcessor already applied EQ & ALC)
   *************************************************/
  for (int i = 0; i < PCM_SAMPLES; i++) {
    // Optional: Soft clipper or just clamp
    int32_t val = (int32_t)pcm[i];

    // Apply optional makeup gain if needed (though ALC should handle it)
    // val = (int32_t)(val * MIC_PRE_GAIN);

    if (val > 32767)
      val = 32767;
    if (val < -32768)
      val = -32768;

    data[i] = linear2alaw((int16_t)val);
  }

  return G711_BYTES;
}

/**************************************************************
 * TX PATH: OPUS (Get encoded packet from MicDevice)
 **************************************************************/
int audio_io_fill_opus(unsigned char *data, int max_len) {
  if (data == nullptr || max_len <= 0) {
    return 0;
  }

  std::vector<uint8_t> packet;
  // Try to pop one Opus packet from the ring buffer
  if (MicDevice::getInstance().popOpusPacket(packet)) {
    if (packet.size() > (size_t)max_len) {
      ESP_LOGW(TAG, "Opus packet too large for buffer: %zu > %d", packet.size(),
               max_len);
      return 0; // Or handle truncation if acceptable
    }

    memcpy(data, packet.data(), packet.size());
    return (int)packet.size();
  }

  return 0; // No packet available
}

/**************************************************************
 * RX: G711A → PCM → queue → speaker task
 **************************************************************/

int audio_io_play_g711(const unsigned char *data, int len) {
  if (!spk_tx || !s_jb_queue)
    return 0;
  if (len < G711_BYTES)
    return 0;

  pcm_frame_t frame = {0};
  frame.samples = PCM_SAMPLES;

  for (int i = 0; i < PCM_SAMPLES; i++) {
    float x = alaw2linear(data[i]);
    // x *= s_spk_volume; // Remove old volume scaling or simplify
    frame.pcm[i] = (int16_t)x;
  }

  if (uxQueueMessagesWaiting(s_jb_queue) >= JB_FRAMES - 1) {
    pcm_frame_t old;
    xQueueReceive(s_jb_queue, &old, 0);
  }

  xQueueSend(s_jb_queue, &frame, 0);
  return len;
}

/**************************************************************
 * SPEAKER TASK – fixed 20ms rate
 **************************************************************/
static void speaker_task(void *arg) {
  pcm_frame_t frame;
  TickType_t delay = pdMS_TO_TICKS(FRAME_MS);

  while (1) {
    if (xQueueReceive(s_jb_queue, &frame, delay) == pdPASS) {
      size_t bw;
      i2s_channel_write(spk_tx, frame.pcm, PCM_BYTES, &bw, portMAX_DELAY);
    } else {
      int16_t silence[PCM_SAMPLES] = {0};
      size_t bw;
      i2s_channel_write(spk_tx, silence, PCM_BYTES, &bw, portMAX_DELAY);
    }
  }
}

/**************************************************************
 * INIT AUDIO
 **************************************************************/
esp_err_t audio_io_init(void) {
  /************* MIC DEVICE INIT *************/
  // Configure MicDevice for 8kHz, 16-bit, Mono (matching VoIP requirements)
  MicProcessorConfig mic_cfg = {.inputSampleRate = SAMPLE_RATE,
                                .inputBitsPerSample = 16,
                                .channels = 1,
                                .opusSampleRate = SAMPLE_RATE,
                                .frameDurationMs = FRAME_MS,
                                .chunkSizeBytes = 4096};

  // Initialize MicDevice
  // This will handle I2S PDM initialization internally via singleton
  // constructor
  MicDevice &mic = MicDevice::getInstance(mic_cfg);
  // Note: getInstance() creates the singleton which calls initialize() in its
  // constructor. We should NOT call mic.initialize() again here as it would try
  // to re-allocate I2S resources.

  /************* SPEAKER *************/
  i2s_chan_config_t spk_cfg =
      I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_1, I2S_ROLE_MASTER);
  ESP_ERROR_CHECK(i2s_new_channel(&spk_cfg, &spk_tx, NULL));

  i2s_std_config_t tx_cfg = {
      .clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(SAMPLE_RATE),
      .slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_16BIT,
                                                      I2S_SLOT_MODE_MONO),
      .gpio_cfg =
          {
              .mclk = I2S_GPIO_UNUSED,
              .bclk = (gpio_num_t)SPK_BCLK_GPIO,
              .ws = (gpio_num_t)SPK_WS_GPIO,
              .dout = (gpio_num_t)SPK_DOUT_GPIO,
              .din = I2S_GPIO_UNUSED,
          },
  };

  ESP_ERROR_CHECK(i2s_channel_init_std_mode(spk_tx, &tx_cfg));
  ESP_ERROR_CHECK(i2s_channel_enable(spk_tx));

  /************* JITTER BUFFER *************/
  s_jb_queue = xQueueCreate(JB_FRAMES, sizeof(pcm_frame_t));

  /************* RESAMPLERS *************/
  esp_err_t ret = resample_init();
  if (ret != ESP_OK) {
    ESP_LOGE(TAG, "Failed to initialize resamplers");
    return ret;
  }

  ESP_LOGI(TAG, "Audio IO Ready (Standard ESP-ADF Pipeline)");
  return ESP_OK;
}

/**************************************************************
 * START / STOP
 **************************************************************/
esp_err_t audio_io_start(void) {
  if (!spk_task_hdl) {
    xTaskCreatePinnedToCore(speaker_task, "spk_task", 4096, NULL, 5,
                            &spk_task_hdl, 0);
  }
  MicDevice::getInstance().startRecording();
  return ESP_OK;
}

esp_err_t audio_io_stop(void) {
  if (spk_task_hdl) {
    vTaskDelete(spk_task_hdl);
    spk_task_hdl = NULL;
  }

  // Stop recording
  MicDevice::getInstance().stopRecording();

  if (s_jb_queue) {
    vQueueDelete(s_jb_queue);
    s_jb_queue = NULL;
  }

  // Cleanup resamplers
  resample_cleanup();

  return ESP_OK;
}
