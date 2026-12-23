// Xbox BLE pad -> emulated Switch 2 Pro Controller, both on one ESP32-S3.
// Order: pad first, then the console; when the pad goes, the board leaves too.
// The board locks to the first pad that pairs with it (put it in pairing mode).
// BOOT: tap = wake the console (or, when connected, toggle detailed logging);
// hold 3 s and release = forget the pad; hold 8 s and release = pair a new console.
// A tap during console pairing cancels it (so do 2 minutes), if there was an old
// console to go back to.
// LED: blue blink = looking for a pad (fast: any pad, slow: its own pad),
// yellow = pad ok, no console; green = both ok; purple blink = console pairing.
#include <atomic>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <mutex>

#include "NimBLEDevice.h"
#include "driver/gpio.h"
#include "esp_system.h"
#include "events.hpp"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "led_strip.h"
#include "nvs.h"
#include "nvs.hpp"
#include "switch2_pro.hpp"

static const char *TAG = "bridge";

// Latest pad state, exactly as sent in its 16-byte report.
struct Pad {
  int lx = 0, ly = 0, rx = 0, ry = 0; // centred on 0, +y is down
  int lt = 0, rt = 0;                 // 0..1023
  uint8_t hat = 0;                    // 0 none, 1 up, then clockwise to 8
  uint32_t buttons = 0;
};

static std::mutex mtx; // guards pad, hold_lr and the hand-off to the controller
static Pad pad;
static bool hold_lr = false;
static espp::Switch2Pro *controller = nullptr;
static std::atomic<uint32_t> pad_reports{0};
static std::atomic<uint8_t> pad_battery{100}; // percent; 100 until the pad says

// What the console last asked for: strong motor << 8 | weak motor, 0..100 each.
static std::atomic<uint16_t> rumble_wanted{0};
static std::atomic<uint32_t> rumble_tick{0}; // when the console last said so

// Set when a pairing handshake finishes; a normal reconnect does not set it.
static std::atomic<bool> new_pairing{false};
static void on_paired() { new_pairing = true; }

// NimBLE host task: only store it, the pad task does the writing.
static void on_rumble(const espp::switch2::Pro2Rumble &r) {
  auto pct = [](uint16_t v) { return uint16_t((v * 100 + 1022) / 1023); };
  const uint16_t strong = pct(std::max(r.left.low, r.right.low));
  const uint16_t weak = pct(std::max(r.left.high, r.right.high));
  rumble_tick = xTaskGetTickCount();
  rumble_wanted = uint16_t(strong << 8 | weak);
}

static void stick(int x, int y, float &ox, float &oy) {
  constexpr float kDead = 0.12f;
  const float fx = x / 32767.f, fy = -y / 32767.f; // Switch: +y is up
  const float m = std::hypot(fx, fy);
  const float s = m <= kDead ? 0.f : (m - kDead) / (1.f - kDead) / m;
  ox = fx * s;
  oy = fy * s;
}

// Caller holds mtx.
static void publish() {
  espp::switch2::Pro2InputReport r;
  r.set_battery_percent(pad_battery);
  auto b = [](int bit) { return (pad.buttons & (1u << bit)) != 0; };
  // Mapped by position: Xbox A (bottom) is Switch B, and so on.
  r.set_b(b(0));
  r.set_a(b(1));
  r.set_y(b(3));
  r.set_x(b(4));
  r.set_l(b(6) || hold_lr);
  r.set_r(b(7) || hold_lr);
  r.set_minus(b(10));
  r.set_plus(b(11));
  r.set_home(b(12));
  r.set_lstick(b(13));
  r.set_rstick(b(14));
  r.set_capture(b(16));
  r.set_zl(pad.lt > 256);
  r.set_zr(pad.rt > 256);
  const uint8_t h = pad.hat;
  r.set_up(h == 8 || h == 1 || h == 2);
  r.set_right(h >= 2 && h <= 4);
  r.set_down(h >= 4 && h <= 6);
  r.set_left(h >= 6 && h <= 8);
  float x, y;
  stick(pad.lx, pad.ly, x, y);
  r.set_left_stick(x, y);
  stick(pad.rx, pad.ry, x, y);
  r.set_right_stick(x, y);
  controller->set_input_report(r);
}

static void on_report(NimBLERemoteCharacteristic *, uint8_t *d, size_t len, bool) {
  if (len < 16)
    return;
  ++pad_reports;
  auto u16 = [d](int i) { return int(d[i] | (d[i + 1] << 8)); };
  std::lock_guard<std::mutex> lk(mtx);
  pad = {u16(0) - 32768, u16(2) - 32768, u16(4) - 32768,
         u16(6) - 32768, u16(8),         u16(10),
         d[12],          uint32_t(d[13] | (d[14] << 8) | (d[15] << 16))};
  publish();
}

static void on_battery(NimBLERemoteCharacteristic *, uint8_t *d, size_t len, bool) {
  if (len < 1)
    return;
  ESP_LOGI(TAG, "pad battery %u%%", d[0]);
  std::lock_guard<std::mutex> lk(mtx);
  pad_battery = d[0];
  publish();
}

static NimBLEAddress target;
static std::atomic<bool> found{false};
static std::atomic<uint16_t> pad_interval{0}; // units of 1.25 ms, 0 = no pad

// The one pad this board belongs to, kept in flash.
static std::atomic<bool> locked{false};
static std::atomic<bool> forget_request{false};
static std::atomic<bool> pad_ready{false};
// Set by the 8 s hold: that console may stay connected without a pad.
static std::atomic<bool> console_by_hand{false};
static NimBLEAddress own_pad; // written by the pad task only
static NimBLEAddress ignored_pad; // just forgotten, so it can't re-lock at once
static TickType_t ignore_until = 0;

struct StoredPad {
  uint8_t type;
  uint8_t val[6];
};

static void load_pad() {
  nvs_handle_t h;
  if (nvs_open("bridge", NVS_READONLY, &h) != ESP_OK)
    return;
  StoredPad p;
  size_t n = sizeof(p);
  if (nvs_get_blob(h, "pad", &p, &n) == ESP_OK && n == sizeof(p)) {
    ble_addr_t a{};
    a.type = p.type;
    memcpy(a.val, p.val, 6);
    own_pad = NimBLEAddress(a);
    locked = true;
    ESP_LOGI(TAG, "locked to pad %s", own_pad.toString().c_str());
  }
  nvs_close(h);
}

static void store_pad(const NimBLEAddress *addr) { // nullptr = forget
  nvs_handle_t h;
  if (nvs_open("bridge", NVS_READWRITE, &h) != ESP_OK) {
    ESP_LOGE(TAG, "cannot open flash storage");
    return;
  }
  esp_err_t e;
  if (addr) {
    StoredPad p{addr->getType(), {}};
    memcpy(p.val, addr->getBase()->val, 6);
    e = nvs_set_blob(h, "pad", &p, sizeof(p));
  } else {
    e = nvs_erase_key(h, "pad");
  }
  if (e == ESP_OK)
    e = nvs_commit(h);
  if (e != ESP_OK && e != ESP_ERR_NVS_NOT_FOUND)
    ESP_LOGE(TAG, "saving the pad failed: %s", esp_err_to_name(e));
  nvs_close(h);
}

class ScanCb : public NimBLEScanCallbacks {
  void onResult(const NimBLEAdvertisedDevice *d) override {
    if (found) // the pad task may be reading target
      return;
    if (locked) { // only our own pad, which may advertise without its name
      if (d->getAddress() != own_pad)
        return;
    } else {
      if (d->getName().rfind("Xbox", 0) != 0)
        return;
      if (d->getAddress() == ignored_pad && xTaskGetTickCount() < ignore_until)
        return;
    }
    target = d->getAddress();
    found = true;
    NimBLEDevice::getScan()->stop();
  }
} scan_cb;

class ClientCb : public NimBLEClientCallbacks {
  // Hold the pad at 10 ms: twice the console's 5 ms, so the two links do not
  // keep drifting into each other. Refuse anything that excludes 10 ms.
  bool onConnParamsUpdateRequest(NimBLEClient *, const ble_gap_upd_params *p) override {
    ESP_LOGI(TAG, "pad asks for interval %.2f-%.2f ms", p->itvl_min * 1.25f, p->itvl_max * 1.25f);
    return p->itvl_min <= 8 && p->itvl_max >= 8;
  }
  void onDisconnect(NimBLEClient *, int reason) override {
    ESP_LOGI(TAG, "pad gone, reason %d", reason);
    events::add(Ev::PadGone, reason);
  }
} client_cb;

static int tail(const NimBLEAddress &a) {
  const uint8_t *v = a.getBase()->val;
  return v[0] | (v[1] << 8);
}

static bool fail(Ev what, NimBLEClient *c) {
  ESP_LOGW(TAG, "pad setup step %d failed, error %d", int(what), c->getLastError());
  events::add(what, c->getLastError());
  return false;
}

// Like a real controller, the board is on the console only while it has a pad.
static void join_console() {
  console_by_hand = false;
  if (controller->bonded_console_address())
    controller->wake_console(); // reconnects, waking the console if asleep
  else
    controller->start_pairing(); // never paired: show up as a new controller
}

static void leave_console() {
  controller->stop_advertising(); // first, so the disconnect doesn't re-advertise
  controller->disconnect();
}

// The console link can come back just as the pad drops. Called while there is no pad.
static void leave_if_stray() {
  if (controller->is_pairing() || console_by_hand)
    return;
  if (controller->is_connected() || controller->is_advertising()) {
    ESP_LOGI(TAG, "no pad: leaving the console again");
    leave_console();
  }
}

// Optional: a pad without the standard Battery Service just shows as full.
static void setup_battery(NimBLEClient *c) {
  NimBLERemoteService *s = c->getService(NimBLEUUID((uint16_t)0x180f));
  NimBLERemoteCharacteristic *chr = s ? s->getCharacteristic(NimBLEUUID((uint16_t)0x2a19)) : nullptr;
  NimBLEAttValue v;
  if (chr && chr->canRead())
    v = chr->readValue();
  if (v.size() < 1) {
    ESP_LOGW(TAG, "pad reports no battery level");
    return;
  }
  on_battery(chr, const_cast<uint8_t *>(v.data()), v.size(), false);
  events::add(Ev::PadBattery, v.data()[0]);
  if (chr->canNotify() && !chr->subscribe(true, on_battery))
    ESP_LOGW(TAG, "no battery updates from the pad");
}

static NimBLERemoteCharacteristic *rumble_chr = nullptr; // pad task only

// The HID report that takes rumble: report id 3, type "output".
static bool is_rumble_report(NimBLERemoteCharacteristic *chr) {
  if (!chr->canWrite() && !chr->canWriteNoResponse())
    return false;
  NimBLERemoteDescriptor *ref = chr->getDescriptor(NimBLEUUID((uint16_t)0x2908));
  if (!ref)
    return false;
  const NimBLEAttValue v = ref->readValue();
  return v.size() >= 2 && v.data()[0] == 3 && v.data()[1] == 2;
}

// Pad task, every 20 ms. Each command runs for 500 ms on the pad and is renewed
// while the console keeps asking, so a lost "stop" cannot leave it buzzing.
static void send_rumble() {
  static uint16_t sent = 0;
  static TickType_t sent_at = 0;
  if (!rumble_chr)
    return;
  // Read the console's tick before "now": the other way round, a newer tick makes
  // the unsigned difference underflow.
  const TickType_t said = rumble_tick;
  const TickType_t now = xTaskGetTickCount();
  uint16_t want = rumble_wanted;
  if (!controller->is_connected() || now - said > pdMS_TO_TICKS(500))
    want = 0;
  const TickType_t age = now - sent_at;
  if (want == sent ? (!want || age < pdMS_TO_TICKS(300)) : age < pdMS_TO_TICKS(30))
    return;
  // motors on, triggers, strong, weak, duration (x10 ms), delay, repeats
  const uint8_t cmd[8] = {0x03, 0, 0, uint8_t(want >> 8), uint8_t(want), 50, 0, 0};
  if (rumble_chr->writeValue(cmd, sizeof(cmd), !rumble_chr->canWriteNoResponse())) {
    if (!sent != !want)
      ESP_LOGI(TAG, "rumble %s (strong %u, weak %u)", want ? "on" : "off", want >> 8, want & 0xff);
    sent = want;
    sent_at = now;
  }
}

static bool setup_pad(NimBLEClient *c) {
  rumble_chr = nullptr;
  rumble_wanted = 0;
  events::add(Ev::PadFound, tail(target));
  if (!c->connect(target))
    return fail(Ev::PadConnectFail, c);
  // The emulator turns bonding off chip-wide (the console pairs its own way),
  // but the pad needs it. Turn it on only while securing the pad's link.
  NimBLEDevice::setSecurityAuth(true, false, true);
  const bool secured = c->secureConnection();
  NimBLEDevice::setSecurityAuth(false, false, false);
  if (!secured)
    return fail(Ev::PadSecureFail, c);
  NimBLERemoteService *hid = c->getService(NimBLEUUID((uint16_t)0x1812));
  if (!hid)
    return fail(Ev::PadNoInput, c);
  int subscribed = 0;
  for (auto *chr : hid->getCharacteristics(true)) {
    if (chr->canRead())
      chr->readValue();
    if (chr->getUUID() == NimBLEUUID((uint16_t)0x2a4d) && chr->canNotify())
      subscribed += chr->subscribe(true, on_report);
    if (chr->getUUID() == NimBLEUUID((uint16_t)0x2a4d) && is_rumble_report(chr))
      rumble_chr = chr;
  }
  if (!rumble_chr)
    ESP_LOGW(TAG, "pad has no rumble output");
  if (subscribed == 0)
    return fail(Ev::PadNoInput, c);
  setup_battery(c);
  events::add(Ev::PadOk, tail(target));
  return true;
}

static void pad_task(void *) {
  NimBLEScan *scan = NimBLEDevice::getScan();
  scan->setScanCallbacks(&scan_cb);
  scan->setActiveScan(true);
  scan->setInterval(100);
  scan->setWindow(40); // leave radio time for the console
  NimBLEClient *client = NimBLEDevice::createClient();
  client->setClientCallbacks(&client_cb, false);
  client->setConnectionParams(8, 8, 0, 100); // 10 ms, give up after 1 s of silence
  client->setConnectTimeout(5000); // ms; the default is 30 s
  int since_param_check = 0;
  bool joined = false;
  while (true) {
    if (forget_request.exchange(false) && locked) {
      ignored_pad = own_pad;
      ignore_until = xTaskGetTickCount() + pdMS_TO_TICKS(30000);
      if (client->isConnected())
        client->disconnect();
      pad_ready = false;
      NimBLEDevice::deleteBond(own_pad);
      store_pad(nullptr);
      locked = false;
      events::add(Ev::Forgot, tail(ignored_pad));
      ESP_LOGI(TAG, "forgot pad %s", ignored_pad.toString().c_str());
      vTaskDelay(pdMS_TO_TICKS(500));
    }
    if (client->isConnected() && pad_ready) {
      send_rumble();
      // The radio may have settled on a slower interval: ask again.
      if (++since_param_check >= 150) {
        since_param_check = 0;
        const uint16_t interval = client->getConnInfo().getConnInterval();
        pad_interval = interval;
        if (interval > 8)
          client->updateConnParams(8, 8, 0, 100);
      }
      vTaskDelay(pdMS_TO_TICKS(20));
      continue;
    }
    pad_ready = false;
    pad_interval = 0;
    if (joined) {
      ESP_LOGI(TAG, "pad gone: leaving the console");
      leave_console();
      joined = false;
    }
    {
      std::lock_guard<std::mutex> lk(mtx);
      pad = {}; // release everything when the pad goes away
      pad_battery = 100;
      publish();
    }
    found = false;
    scan->start(3000);
    while (scan->isScanning())
      vTaskDelay(pdMS_TO_TICKS(100));
    if (found) {
      bool ok = setup_pad(client);
      // The radio refuses to open a new link while the console's 5 ms link is
      // up (HCI 0x0D). Only possible here after pairing the console by hand.
      constexpr int kNoResources = 0x200 + 0x0D;
      if (!ok && client->getLastError() == kNoResources && controller->is_connected()) {
        ESP_LOGI(TAG, "making room: leaving the console while the pad connects");
        leave_console();
        for (int i = 0; i < 100 && controller->is_connected(); ++i)
          vTaskDelay(pdMS_TO_TICKS(10));
        ok = setup_pad(client);
      }
      ESP_LOGI(TAG, "pad %s", ok ? "connected" : "setup failed");
      if (ok && !locked) {
        own_pad = client->getPeerAddress();
        store_pad(&own_pad);
        locked = true;
        events::add(Ev::Locked, tail(own_pad));
        ESP_LOGI(TAG, "locked to pad %s", own_pad.toString().c_str());
      }
      pad_ready = ok;
      if (ok) {
        join_console();
        joined = true;
      }
      if (!ok && client->isConnected())
        client->disconnect();
    } else {
      leave_if_stray();
    }
    vTaskDelay(pdMS_TO_TICKS(500));
  }
}

static led_strip_handle_t led;

static void led_set(uint8_t r, uint8_t g, uint8_t b) {
  static uint32_t last = 0xffffffff;
  const uint32_t c = (r << 16) | (g << 8) | b;
  if (!led || c == last)
    return;
  last = c;
  led_strip_set_pixel(led, 0, r, g, b);
  led_strip_refresh(led);
}

static void led_init() {
  led_strip_config_t strip = {};
  strip.strip_gpio_num = 21; // Waveshare ESP32-S3-Zero
  strip.max_leds = 1;
  strip.led_model = LED_MODEL_WS2812;
  strip.color_component_format = LED_STRIP_COLOR_COMPONENT_FMT_RGB;
  led_strip_rmt_config_t rmt = {};
  rmt.resolution_hz = 10 * 1000 * 1000;
  if (led_strip_new_rmt_device(&strip, &rmt, &led) != ESP_OK) {
    ESP_LOGW(TAG, "LED init failed");
    led = nullptr;
    return;
  }
  // Power-on check, in this order: red, green, blue.
  led_set(30, 0, 0);
  vTaskDelay(pdMS_TO_TICKS(600));
  led_set(0, 30, 0);
  vTaskDelay(pdMS_TO_TICKS(600));
  led_set(0, 0, 30);
  vTaskDelay(pdMS_TO_TICKS(600));
}

extern "C" void app_main(void) {
  espp::Nvs nvs;
  std::error_code ec;
  nvs.init(ec);
  if (ec) {
    ESP_LOGE(TAG, "NVS init failed");
    return;
  }
  led_init();
  static espp::Switch2Pro sw({.device_name = "Pro Controller",
                              .wake_console_on_boot_enabled = false,
                              .callbacks = {.on_paired = on_paired, .on_rumble = on_rumble},
                              .log_level = espp::Logger::Verbosity::INFO});
  controller = &sw;
  if (!sw.init()) {
    ESP_LOGE(TAG, "controller init failed");
    return;
  }
  leave_console(); // stay off the air until the pad is connected
  events::begin(esp_reset_reason());
  load_pad();
  xTaskCreatePinnedToCore(pad_task, "pad", 8192, nullptr, 4, nullptr, 0);

  gpio_set_direction(GPIO_NUM_0, GPIO_MODE_INPUT);
  gpio_set_pull_mode(GPIO_NUM_0, GPIO_PULLUP_ONLY);
  int boot_ticks = 0, lr_ticks = 0, tick = 0;
  bool debug_log = false; // detailed stream counters, toggled by a BOOT tap
  bool was_streaming = false, was_active = false, was_console = false;
  uint32_t last_reports = 0;
  bool can_cancel = false; // console pairing has an old console to go back to
  TickType_t pairing_since = 0;
  while (true) {
    const bool boot = gpio_get_level(GPIO_NUM_0) == 0;
    bool active; // any pad button down
    {
      std::lock_guard<std::mutex> lk(mtx);
      active = pad.buttons != 0;
    }
    const bool released = !boot && boot_ticks > 3;
    bool tap = released && boot_ticks < 300;
    if (!sw.is_pairing()) {
      can_cancel = false;
    } else if (can_cancel && !sw.is_connected() &&
               (tap || xTaskGetTickCount() - pairing_since > pdMS_TO_TICKS(120000))) {
      ESP_LOGI(TAG, "console pairing cancelled: back to the previous console");
      can_cancel = false;
      console_by_hand = false;
      if (sw.cancel_pairing() && pad_ready)
        sw.wake_console();
      tap = false; // used up
    }
    // A pad button or a BOOT tap wakes a sleeping console.
    if (((active && !was_active) || tap) && pad_ready && !sw.is_connected())
      sw.wake_console();
    was_active = active;
    // A BOOT tap while connected switches the detailed logging off and on.
    if (tap && sw.is_connected()) {
      debug_log = !debug_log;
      sw.set_log_level(debug_log ? espp::Logger::Verbosity::DEBUG
                                 : espp::Logger::Verbosity::INFO);
      ESP_LOGI(TAG, "detailed logging %s", debug_log ? "ON" : "OFF");
    }
    if (released && boot_ticks >= 800) {
      ESP_LOGI(TAG, "advertising for a new console pairing");
      if (!sw.is_pairing()) // a repeated hold keeps the first answer
        can_cancel = sw.bonded_console_address().has_value();
      pairing_since = xTaskGetTickCount();
      sw.disconnect();
      console_by_hand = true;
      sw.start_pairing();
      events::add(Ev::NewPairing);
    } else if (released && boot_ticks >= 300) {
      forget_request = true;
    }
    boot_ticks = boot ? boot_ticks + 1 : 0;
    // Hold L+R for 1 s when input starts after a new pairing, to answer the console's
    // prompt. Only then, so a reconnect does not press L+R in a game.
    const bool streaming = sw.is_input_streaming();
    if (streaming && !was_streaming && new_pairing.exchange(false))
      lr_ticks = 100;
    was_streaming = streaming;
    {
      std::lock_guard<std::mutex> lk(mtx);
      const bool hold = lr_ticks > 0;
      if (hold != hold_lr) {
        hold_lr = hold;
        publish();
      }
    }
    if (lr_ticks > 0)
      --lr_ticks;
    if (++tick % 500 == 0) {
      const uint32_t n = pad_reports.load();
      ESP_LOGI(TAG, "console connected=%d streaming=%d, %lu pad reports in 5 s", sw.is_connected(),
               streaming, (unsigned long)(n - last_reports));
      last_reports = n;
      if (const uint16_t interval = pad_interval)
        ESP_LOGI(TAG, "pad interval %.2f ms", interval * 1.25f);
    }
    if (boot_ticks >= 800)
      led_set(25, 0, 25); // release: new console pairing
    else if (boot_ticks >= 300)
      led_set(30, 18, 0); // release: forget the pad
    else if (boot_ticks > 0)
      led_set(20, 20, 20);
    else if (sw.is_pairing())
      led_set((tick / 25) % 2 ? 25 : 0, 0, (tick / 25) % 2 ? 25 : 0);
    else if (!pad_ready)
      led_set(0, 0, (tick / (locked ? 100 : 20)) % 2 ? 30 : 0);
    else if (!streaming)
      led_set(30, 18, 0);
    else
      led_set(0, 8, 0);
    if (sw.is_connected() != was_console) {
      was_console = !was_console;
      if (!was_console && !sw.is_pairing())
        console_by_hand = false;
      events::add(was_console ? Ev::ConsoleUp : Ev::ConsoleDown);
    }
    events::flush();
    vTaskDelay(pdMS_TO_TICKS(10));
  }
}
