#include "can_driver.h"

#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>

#include "config.h"
#include "net_log.h"

namespace can {
namespace {

SemaphoreHandle_t lock() {
  static SemaphoreHandle_t m = xSemaphoreCreateRecursiveMutex();
  return m;
}

struct Guard {
  Guard() { xSemaphoreTakeRecursive(lock(), portMAX_DELAY); }
  ~Guard() { xSemaphoreGiveRecursive(lock()); }
};

bool installed = false;
uint16_t currentKbps = 0;
bool currentListenOnly = true;

}  // namespace

bool start(uint16_t kbps, bool listenOnly) {
  Guard g;
  if (installed) {
    twai_stop();
    twai_driver_uninstall();
    installed = false;
  }
  twai_general_config_t gc = TWAI_GENERAL_CONFIG_DEFAULT(
      (gpio_num_t)kCanTxGpio, (gpio_num_t)kCanRxGpio,
      listenOnly ? TWAI_MODE_LISTEN_ONLY : TWAI_MODE_NORMAL);
  gc.rx_queue_len = kTwaiRxQueueLen;
  twai_timing_config_t tc = kbps == 250 ? (twai_timing_config_t)TWAI_TIMING_CONFIG_250KBITS()
                                        : (twai_timing_config_t)TWAI_TIMING_CONFIG_500KBITS();
  // Open filter: 11- and 29-bit IDs, no masking (SPEC.md §3).
  twai_filter_config_t fc = TWAI_FILTER_CONFIG_ACCEPT_ALL();
  esp_err_t err = twai_driver_install(&gc, &tc, &fc);
  if (err == ESP_OK) err = twai_start();
  if (err != ESP_OK) {
    netLog.printf("[can] TWAI start failed: %s\n", esp_err_to_name(err));
    if (err != ESP_ERR_INVALID_STATE) twai_driver_uninstall();
    return false;
  }
  installed = true;
  currentKbps = kbps == 250 ? 250 : 500;
  currentListenOnly = listenOnly;
  netLog.printf("[can] TWAI %s, %u kbit/s\n", listenOnly ? "listen-only" : "normal (ACK)", currentKbps);
  return true;
}

uint16_t bitrate() { return currentKbps; }
bool listenOnly() { return currentListenOnly; }

bool receive(twai_message_t& msg, uint32_t timeoutMs) {
  // Never blocks while holding the lock: the capture task runs at a higher
  // priority and would otherwise keep the request task from transmitting.
  // Polls every tick instead; a burst is drained one call after another.
  TickType_t start = xTaskGetTickCount();
  for (;;) {
    {
      Guard g;
      if (installed && twai_receive(&msg, 0) == ESP_OK) return true;
    }
    if (xTaskGetTickCount() - start >= pdMS_TO_TICKS(timeoutMs)) return false;
    vTaskDelay(1);
  }
}

bool transmit(const twai_message_t& msg) {
  Guard g;
  if (!installed || currentListenOnly) return false;
  return twai_transmit(&msg, pdMS_TO_TICKS(10)) == ESP_OK;
}

bool status(twai_status_info_t& st) {
  Guard g;
  return installed && twai_get_status_info(&st) == ESP_OK;
}

void recoverIfBusOff() {
  Guard g;
  twai_status_info_t st{};
  if (!installed || twai_get_status_info(&st) != ESP_OK) return;
  if (st.state == TWAI_STATE_BUS_OFF) {
    if (twai_initiate_recovery() == ESP_OK) netLog.print("[can] bus-off, recovering\n");
  } else if (st.state == TWAI_STATE_STOPPED) {
    if (twai_start() == ESP_OK) netLog.print("[can] recovered, restarted\n");
  }
}

}  // namespace can
