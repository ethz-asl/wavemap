#ifndef WAVEMAP_CORE_UTILS_TIME_MAP_TIME_H_
#define WAVEMAP_CORE_UTILS_TIME_MAP_TIME_H_

#include <optional>

#include "wavemap/core/utils/time/time.h"

namespace wavemap {
/**
 * Get the time used to track when parts of a map were last updated, and to
 * decide when map operations are due. Returns the current time by default.
 */
Timestamp getMapTime();

/**
 * Set the time returned by getMapTime(), for all maps and threads. Can be used
 * to process recorded measurements repeatably, regardless of how fast they are
 * processed.
 * @param time The time to use until the next call, for example the time at
 * which a measurement was recorded. Pass std::nullopt to use the current time
 * again.
 */
void setMapTime(std::optional<Timestamp> time);
}  // namespace wavemap

#endif  // WAVEMAP_CORE_UTILS_TIME_MAP_TIME_H_
