// A short history kept in flash, so problems seen away from the PC can be read
// later: the whole list is printed at every start.
#pragma once
#include <cstdint>

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "nvs.h"

enum class Ev : uint8_t {
  None, Start, PadFound, PadConnectFail, PadSecureFail, PadNoInput, PadOk,
  PadGone, Locked, Forgot, ConsoleUp, ConsoleDown, NewPairing,
  PadBattery
};

struct Event {
  uint16_t boot;    // which start of the board
  uint16_t seconds; // since that start
  int16_t value;    // error / reason code, reset reason, or end of pad address
  Ev code;
  uint8_t repeats;
};

namespace events {
constexpr int kCount = 60;
inline Event list[kCount]{}; // oldest first
inline uint16_t boot = 0;
inline QueueHandle_t queue = nullptr;

// Safe from any task, Bluetooth callbacks included.
inline void add(Ev code, int value = 0) {
  if (!queue)
    return;
  Event e{boot, uint16_t(xTaskGetTickCount() / configTICK_RATE_HZ), int16_t(value), code, 0};
  xQueueSend(queue, &e, 0);
}

// Flash writes happen here, from the main loop only.
inline void flush() {
  Event e;
  bool dirty = false;
  while (queue && xQueueReceive(queue, &e, 0)) {
    Event &last = list[kCount - 1];
    if (last.code == e.code && last.value == e.value && last.boot == e.boot) {
      if (last.repeats == 255)
        continue;
      ++last.repeats;
    } else {
      for (int i = 0; i + 1 < kCount; ++i)
        list[i] = list[i + 1];
      last = e;
    }
    dirty = true;
  }
  nvs_handle_t h;
  if (dirty && nvs_open("bridge", NVS_READWRITE, &h) == ESP_OK) {
    nvs_set_blob(h, "events", list, sizeof(list));
    nvs_commit(h);
    nvs_close(h);
  }
}

inline void begin(int reset_reason) {
  nvs_handle_t h;
  if (nvs_open("bridge", NVS_READWRITE, &h) == ESP_OK) {
    size_t n = sizeof(list);
    if (nvs_get_blob(h, "events", list, &n) != ESP_OK || n != sizeof(list))
      for (auto &e : list)
        e = {};
    nvs_get_u16(h, "boot", &boot);
    nvs_set_u16(h, "boot", ++boot);
    nvs_commit(h);
    nvs_close(h);
  }
  static const char *const names[] = {"-", "start, reset reason", "pad found", "pad connect failed",
                                      "pad pairing failed", "pad has no input", "pad ok",
                                      "pad gone, reason", "locked to pad", "forgot pad",
                                      "console connected", "console disconnected",
                                      "new console pairing", "pad battery %"};
  for (const auto &e : list)
    if (e.code != Ev::None)
      ESP_LOGI("history", "start %u +%us: %s %d (0x%04x)%s", e.boot, e.seconds,
               size_t(e.code) < sizeof(names) / sizeof(names[0]) ? names[size_t(e.code)] : "unknown",
               e.value, uint16_t(e.value), e.repeats ? " repeated" : "");
  queue = xQueueCreate(16, sizeof(Event));
  add(Ev::Start, reset_reason);
}
} // namespace events
