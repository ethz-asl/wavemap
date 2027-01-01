#include "wavemap/core/utils/profile/resource_monitor.h"

#include <unistd.h>

#include <fstream>
#include <iomanip>
#include <optional>
#include <sstream>
#include <string>

// Borrowed from BOOST_HAS_CLOCK_GETTIME
// NOTE: This is predicated on _POSIX_TIMERS (also on _XOPEN_REALTIME
//       but at least one platform - linux - defines that flag without
//       defining clock_gettime):
#if (defined(_POSIX_TIMERS) && (_POSIX_TIMERS + 0 >= 0))
#define HAS_CLOCK_GETTIME
#endif

namespace wavemap {
void ResourceMonitor::start() {
  if (running_) {
    WAVEMAP_LOG(Warning) << "Tried to start timer that was already running.";
    return;
  }

#ifdef HAS_CLOCK_GETTIME
  clock_gettime(CLOCK_PROCESS_CPUTIME_ID, &episode_start_cpu_time_);
#else
  WAVEMAP_LOG(Warning)
      << "Measuring CPU time has not yet been implemented for the "
         "current platform.";
#endif
  episode_start_wall_time_ = Time::now();
  running_ = true;
}

void ResourceMonitor::stop() {
  if (!running_) {
    WAVEMAP_LOG(Warning) << "Tried to stop timer that was not running.";
    return;
  }

  std::timespec episode_stop_cpu_time{};
#ifdef HAS_CLOCK_GETTIME
  clock_gettime(CLOCK_PROCESS_CPUTIME_ID, &episode_stop_cpu_time);
#else
  WAVEMAP_LOG(Warning)
      << "Measuring CPU time has not yet been implemented for the "
         "current platform.";
#endif
  const Timestamp episode_stop_wall_time = Time::now();
  running_ = false;

  last_episode_cpu_duration_ =
      computeDuration(episode_start_cpu_time_, episode_stop_cpu_time);
  last_episode_wall_duration_ =
      episode_stop_wall_time - episode_start_wall_time_;
  total_cpu_duration_ += last_episode_cpu_duration_;
  total_wall_duration_ += last_episode_wall_duration_;
}

std::optional<size_t> ResourceMonitor::getCurrentRamUsageInKB() {
  std::ifstream file("/proc/self/status");
  std::string line;
  while (std::getline(file, line)) {
    if (line.rfind("VmRSS", 0) == 0) {
      break;
    }
  }
  if (file.eof()) {
    WAVEMAP_LOG(Error)
        << "Failed to read RAM usage. Could not find VmRSS entry in "
           "\"/proc/self/status\".";
    return std::nullopt;
  }

  std::string quantity;
  size_t ram_usage;
  std::string unit;
  if (std::istringstream iss(line); !(iss >> quantity >> ram_usage >> unit)) {
    WAVEMAP_LOG(Error)
        << "Failed to read RAM usage. Could not parse VmRSS line "
           "in \"/proc/self/status\".";
    return std::nullopt;
  }

  if (unit != "kB") {
    WAVEMAP_LOG(Error) << "Failed to read RAM usage. Expected VmRSS entry in "
                          "\"/proc/self/status\" to be specified in kB, got "
                       << unit << ".";
    return std::nullopt;
  }

  return ram_usage;
}

std::string ResourceMonitor::getLastEpisodeResourceUsageStats() const {
  std::ostringstream oss;
  oss << std::fixed << std::setprecision(2);  // Print with two decimals
  oss << "* CPU time: " << getLastEpisodeCpuTime() << " s\n"
      << "* Wall time: " << getLastEpisodeWallTime() << " s\n";
  if (const auto ram_usage = getCurrentRamUsageInKB(); ram_usage) {
    oss << "* RAM total: " << *ram_usage << " kB";
  } else {
    oss << "* RAM total: Unknown";
  }
  return oss.str();
}

std::string ResourceMonitor::getTotalResourceUsageStats() const {
  std::ostringstream oss;
  oss << std::fixed << std::setprecision(2);  // Print with two decimals
  oss << "* CPU time: " << getTotalCpuTime() << " s\n"
      << "* Wall time: " << getTotalWallTime() << " s\n";
  if (const auto ram_usage = getCurrentRamUsageInKB(); ram_usage) {
    oss << "* RAM total: " << *ram_usage << " kB";
  } else {
    oss << "* RAM total: Unknown";
  }
  return oss.str();
}

Duration ResourceMonitor::computeDuration(const std::timespec& start,
                                          const std::timespec& stop) {
  return std::chrono::seconds(stop.tv_sec - start.tv_sec) +
         std::chrono::nanoseconds(stop.tv_nsec - start.tv_nsec);
}
}  // namespace wavemap
