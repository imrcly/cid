#pragma once
#include <stdint.h>
/*
 * Runtime operating mode. One firmware image:
 *   FIELD -- normal cave-survey UI (shot flow, fore/back).
 *   TEST  -- design / bring-up: raw sensor streams, console.
 * The mode is chosen at runtime (e.g. from a menu); no reflash in a cave.
 */
namespace mode {

enum class Mode : uint8_t { FIELD, TEST };

// RAM-only, and DELIBERATELY so: the instrument always boots FIELD. Coming up in
// the normal survey mode after a battery pull is the field-safe default -- you
// never want to power on mid-cave stuck in TEST. What survives a reboot instead is
// the display-units blob, persisted by the app via storage::saveBlob("units").
inline Mode& _state() { static Mode m = Mode::FIELD; return m; }

inline Mode get()       { return _state(); }
inline void set(Mode m) { _state() = m; }

}  // namespace mode
