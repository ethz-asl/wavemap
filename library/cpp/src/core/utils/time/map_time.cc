#include "wavemap/core/utils/time/map_time.h"

#include <atomic>
#include <optional>

namespace wavemap {
namespace {
// NOTE: We store durations, since std::atomic<std::optional> is not lock-free.
constexpr Duration kUseCurrentTime = Duration::min();
std::atomic<Duration> map_time{kUseCurrentTime};
}  // namespace

Timestamp getMapTime() {
  const Duration time = map_time;
  return time == kUseCurrentTime ? Time::now() : Timestamp{time};
}

void setMapTime(std::optional<Timestamp> time) {
  map_time = time ? time->time_since_epoch() : kUseCurrentTime;
}
}  // namespace wavemap
