#ifndef WAVEMAP_ROS_CONVERSIONS_TIME_CONVERSIONS_H_
#define WAVEMAP_ROS_CONVERSIONS_TIME_CONVERSIONS_H_

#include <cstdint>

#include <builtin_interfaces/msg/time.hpp>

namespace wavemap::convert {
inline builtin_interfaces::msg::Time nanoSecondsToRosTime(uint64_t nsec) {
  constexpr uint64_t kSecToNsec = 1000000000ull;
  builtin_interfaces::msg::Time msg;
  msg.sec = static_cast<int32_t>(nsec / kSecToNsec);
  msg.nanosec = static_cast<uint32_t>(nsec % kSecToNsec);
  return msg;
}

inline double nanoSecondsToSeconds(uint64_t nsec) {
  constexpr double kNsecToSec = 1e-9;
  return static_cast<double>(nsec) * kNsecToSec;
}

inline uint64_t rosTimeToNanoSeconds(
    const builtin_interfaces::msg::Time& time) {
  constexpr uint64_t kSecToNsec = 1000000000ull;
  return time.sec * kSecToNsec + time.nanosec;
}
}  // namespace wavemap::convert

#endif  // WAVEMAP_ROS_CONVERSIONS_TIME_CONVERSIONS_H_
