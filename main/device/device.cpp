#include "device.h"
#include "esp_log_level.h"

// ESP-IDF includes
#include <algorithm>
#include <esp_log.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <freertos/task.h>
#include <soc/soc_caps.h>

#define SOC_CPU_CORES_NUM 2
#define MULTICORE 1

static const char *TAG = "DEVICE";
#if MULTICORE
static TaskHandle_t xDeviceTask = NULL;
static SemaphoreHandle_t taskSemaphore;
static SemaphoreHandle_t completeSemaphore;
[[noreturn]] static void deviceTask(void *pvArgs);
#define CURRENT_CORE xPortGetCoreID()
#else
#define CURRENT_CORE -1
#endif

// Device class implementation
Device::Device(uint32_t subscribeEvents, int8_t core)
    : subscribeEvents(subscribeEvents), core(core) {}

// DeviceManager implementation
DeviceManager &DeviceManager::getInstance() {
  static DeviceManager instance;
  return instance;
}

void DeviceManager::registerDevices(Device **devs, uint8_t count) {
  devices = devs;
  deviceCount = count;

  ESP_LOGI("DeviceManager", "Registered %d devices:", count);
  for (uint8_t i = 0; i < count; i++) {
    ESP_LOGI("DeviceManager", "  Device %d: subscribeEvents=0x%08lx, core=%d", i,
             devs[i]->getSubscribeEvents(), devs[i]->getCore());
  }

#if MULTICORE
  ESP_LOGI("DeviceManager", "DeviceManager: Multicore enabled");
  taskSemaphore = xSemaphoreCreateBinary();
  completeSemaphore = xSemaphoreCreateBinary();
  xTaskCreatePinnedToCore(deviceTask, "deviceTask", 32768, NULL, 0,
                          &xDeviceTask, 1);
#endif
}

void DeviceManager::init() {
  int32_t core = CURRENT_CORE;

  for (size_t i = 0; i < deviceCount; i++) {
    if (devices[i]->getCore() == core || core == -1) {
      bool init_success = devices[i]->initialize();
      if (!init_success) {
        // Device initialization failed, disable it
        ESP_LOGE(TAG, "Device %zu initialization failed, disabling", i);
        devices[i]->setEnabled(false);
      }
    }
  }

#if MULTICORE
  if (core == 0) {
    xSemaphoreGive(taskSemaphore);
    xSemaphoreTake(completeSemaphore, portMAX_DELAY);
  }
#endif
}

void DeviceManager::start() {
  int32_t core = CURRENT_CORE;
  uint64_t now =
      esp_timer_get_time() / 1000; // Convert microseconds to milliseconds

  for (size_t i = 0; i < deviceCount; i++) {
    if ((devices[i]->getCore() == core || core == -1) && devices[i]->isEnabled()) {
      deviceTimeout[i] = 0xFFFFFFFF;
      int delay = devices[i]->start();
      deviceTimeout[i] = delay == DURATION_NEVER ? 0xFFFFFFFF : now + delay;
    }
  }

#if MULTICORE
  if (core == 0) {
    xSemaphoreGive(taskSemaphore);
    xSemaphoreTake(completeSemaphore, portMAX_DELAY);
  }
#endif
}

void DeviceManager::stop() {
#if MULTICORE
  if (xDeviceTask != NULL) {
    vTaskDelete(xDeviceTask);
    xDeviceTask = NULL;
  }
#endif
}

void DeviceManager::triggerEvent(uint32_t events) {
  eventFired[0] |= events;
  eventFired[1] |= events;

#if MULTICORE
  // Release the semaphore so the tasks on core 0 run now
  xSemaphoreGive(taskSemaphore);
#endif
}

int DeviceManager::devicesUpdate(uint64_t now) {
  const int32_t core = CURRENT_CORE;
  const int32_t coreMulti = (core == -1) ? 0 : core;

  uint32_t events = eventFired[coreMulti];
  eventFired[coreMulti] = 0;
  bool handleEvents = events != 0;

  // Handle events
  if (handleEvents) {
    for (size_t i = 0; i < deviceCount; i++) {
      if ((devices[i]->getCore() == core || core == -1) &&
          devices[i]->isEnabled() &&
          (devices[i]->getSubscribeEvents() & events) != 0) {
        int delay = devices[i]->event();
        if (delay != DURATION_IGNORE) {
          deviceTimeout[i] = delay == DURATION_NEVER ? 0xFFFFFFFF : now + delay;
        }
      }
    }
  }

  // Handle timeouts
  int smallest_delay = DURATION_NEVER;
  for (size_t i = 0; i < deviceCount; i++) {
    if ((devices[i]->getCore() == core || core == -1) && devices[i]->isEnabled()) {
      int delay = deviceTimeout[i] == 0xFFFFFFFF
                      ? DURATION_NEVER
                      : (int)(deviceTimeout[i] - now);

      if (now >= deviceTimeout[i]) {
        delay = devices[i]->timeout();
        deviceTimeout[i] = delay == DURATION_NEVER ? 0xFFFFFFFF : now + delay;
      }

      if (delay != DURATION_NEVER) {
        smallest_delay =
            (smallest_delay == DURATION_NEVER)
                ? delay
                : (smallest_delay < delay ? smallest_delay : delay);
      }
    }
  }

  return smallest_delay;
}

void DeviceManager::update(uint64_t now) { devicesUpdate(now); }

#if MULTICORE
[[noreturn]] static void deviceTask(void *pvArgs) {
  DeviceManager &manager = DeviceManager::getInstance();
  xSemaphoreTake(taskSemaphore, portMAX_DELAY);
  manager.init();
  xSemaphoreGive(completeSemaphore);

  xSemaphoreTake(taskSemaphore, portMAX_DELAY);
  manager.start();
  xSemaphoreGive(completeSemaphore);
  for (;;) {
    int delay = manager.devicesUpdate(esp_timer_get_time() / 1000);
    // sleep the core until the desired time, or it's awakened by an event
    xSemaphoreTake(taskSemaphore, delay == DURATION_NEVER
                                      ? portMAX_DELAY
                                      : (delay / portTICK_PERIOD_MS));
  }
}
#endif
