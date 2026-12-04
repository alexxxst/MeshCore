#pragma once

// ESP32 companion power management: BLE modem sleep, DFS and (on boards where
// the USB console can be kept alive) automatic light sleep.
//
// Only compiled when the companion target defines COMPANION_PM. The PM-enabled
// Arduino core is downloaded by the companion environments from the pm-cores
// release; see docs/power_saving.md.

#ifdef COMPANION_PM

#include <Arduino.h>
#include <Mesh.h>
#include <esp_pm.h>
#include <esp_bt.h>

// Automatic light sleep is only safe when the USB console is a HW CDC and can
// be kept alive with a PM lock. USBCDC and UART boards keep BLE modem sleep and
// DFS but stay out of light sleep so their console is not disturbed.
#if defined(ARDUINO_USB_CDC_ON_BOOT) && ARDUINO_USB_CDC_ON_BOOT == 1 && defined(ARDUINO_USB_MODE) && ARDUINO_USB_MODE == 1
#define COMPANION_PM_LIGHT_SLEEP 1
#else
#define COMPANION_PM_LIGHT_SLEEP 0
#endif

inline void companionPmBegin() {
  esp_err_t bt_err = esp_bt_sleep_enable();
  if (bt_err != ESP_OK) {
    MESH_DEBUG_PRINTLN("PM: esp_bt_sleep_enable failed: %d", (int)bt_err);
  }

  const bool light_sleep = COMPANION_PM_LIGHT_SLEEP != 0;
#if CONFIG_IDF_TARGET_ESP32S3
  esp_pm_config_esp32s3_t pm_config = {
    .max_freq_mhz = 80,
    .min_freq_mhz = 10,
    .light_sleep_enable = light_sleep
  };
#elif CONFIG_IDF_TARGET_ESP32C3
  esp_pm_config_esp32c3_t pm_config = {
    .max_freq_mhz = 80,
    .min_freq_mhz = 10,
    .light_sleep_enable = light_sleep
  };
#elif CONFIG_IDF_TARGET_ESP32
  esp_pm_config_esp32_t pm_config = {
    .max_freq_mhz = 80,
    .min_freq_mhz = 10,
    .light_sleep_enable = light_sleep
  };
#else
  #error "COMPANION_PM: unsupported ESP32 target"
#endif

  esp_err_t pm_err = esp_pm_configure(&pm_config);
  if (pm_err != ESP_OK) {
    MESH_DEBUG_PRINTLN("PM: esp_pm_configure failed: %d", (int)pm_err);
  }
}

// Call from loop(). Light sleep stops the USB CDC console and can race with
// WiFi transfers, so hold a NO_LIGHT_SLEEP lock while either is active. BLE
// modem sleep and frequency scaling still run. On battery with WiFi off the
// lock is released and the idle delay lets auto light sleep run.
inline void companionPmLoop(bool wifi_active, bool idle) {
  static esp_pm_lock_handle_t lock = NULL;
  static bool held = false;

  if (lock == NULL && esp_pm_lock_create(ESP_PM_NO_LIGHT_SLEEP, 0, "companion_no_ls", &lock) != ESP_OK) {
    return;
  }

  bool keep_awake = wifi_active;
#if defined(ARDUINO_USB_CDC_ON_BOOT) && ARDUINO_USB_CDC_ON_BOOT == 1
  #if defined(ARDUINO_USB_MODE) && ARDUINO_USB_MODE == 1
    keep_awake = keep_awake || Serial.isPlugged();
  #else
    keep_awake = keep_awake || (bool)Serial;
  #endif
#endif

  if (keep_awake && !held) {
    esp_pm_lock_acquire(lock);
    held = true;
  } else if (!keep_awake && held) {
    esp_pm_lock_release(lock);
    held = false;
  }

  if (idle) {
    vTaskDelay(pdMS_TO_TICKS(10)); // let auto light sleep run
  }
}

#endif // COMPANION_PM
