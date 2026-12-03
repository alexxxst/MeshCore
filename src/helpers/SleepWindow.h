#pragma once

#include <stdint.h>

// Wrap-safe "is this deadline still in the future?" check. A deadline of zero
// means "not set", so an unset inhibit never blocks sleeping even after the
// millis() counter passes 2^31.
inline bool sleepInhibitActive(uint32_t now_ms, uint32_t until_ms) {
  return until_ms != 0 && (int32_t)(until_ms - now_ms) > 0;
}
