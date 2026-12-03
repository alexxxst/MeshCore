#pragma once

#include <stdint.h>

// BLE interval units: advertising is 0.625 ms, connections are 1.25 ms.
static constexpr float BLE_ADV_UNIT_MS = 0.625f;
static constexpr float BLE_CONN_UNIT_MS = 1.25f;

// BLE forbids anything below 7.5 ms (6 units).
static constexpr uint16_t BLE_MIN_INTERVAL_UNITS = 6;

// Converts milliseconds to BLE interval units, rounding to nearest.
// Returns 0 for 0 so callers can keep "leave the stack default" semantics.
inline uint16_t bleIntervalUnits(uint16_t ms, float unit_ms) {
  if (ms == 0) return 0;
  uint16_t units = (uint16_t)(ms / unit_ms + 0.5f);
  return units < BLE_MIN_INTERVAL_UNITS ? BLE_MIN_INTERVAL_UNITS : units;
}

// Supervision timeout in 10 ms units, derived from the max connection interval
// and slave latency. The result is kept inside the 4-6 s window that both iOS
// and Android accept for an idle peripheral link.
inline uint16_t bleConnTimeoutUnits(uint16_t max_interval_units, uint8_t latency) {
  uint32_t period_ms = (uint32_t)max_interval_units * 5 / 4;
  uint32_t timeout = period_ms * 2 * (uint32_t)(1 + latency) / 10;
  timeout += timeout / 4;
  if (timeout < 400) timeout = 400;
  if (timeout > 600) timeout = 600;
  return (uint16_t)timeout;
}

// Chooses between the fast profile (the app is talking) and the idle profile.
// A burst is three frames from the central close enough together to be a sync,
// not an idle poll. While fast, a quiet period drops the link back to idle.
class BleLinkProfile {
public:
  static constexpr uint32_t BURST_WINDOW_MS = 2000;
  static constexpr uint8_t BURST_FRAMES = 3;

  void reset(uint32_t now_ms, bool fast) {
    _fast = fast;
    _burst = 0;
    _last_activity = now_ms;
  }

  void onWrite(uint32_t now_ms) {
    _last_activity = now_ms;
    if (_fast) return;
    if (++_burst >= BURST_FRAMES) {
      _fast = true;
      _burst = 0;
    }
  }

  // Returns true when the selected profile changed and the new parameters
  // should be requested from the central.
  bool poll(uint32_t now_ms, uint32_t quiet_ms) {
    if (_fast) {
      if ((uint32_t)(now_ms - _last_activity) <= quiet_ms) return false;
      _fast = false;
      return true;
    }
    if (_burst && (uint32_t)(now_ms - _last_activity) > BURST_WINDOW_MS) {
      _burst = 0;
    }
    return false;
  }

  bool fast() const { return _fast; }

private:
  bool _fast = false;
  uint8_t _burst = 0;
  uint32_t _last_activity = 0;
};
