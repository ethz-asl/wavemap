#include "wavemap/core/utils/logging.h"

#include <atomic>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <string>

namespace wavemap::logging {
namespace {
std::atomic<Sink> current_sink{&logToStderr};
std::atomic<Level> min_level{Level::kInfo};
}  // namespace

void logToStderr(Level level, const char* file, int line,
                 const std::string& message) {
  constexpr const char* kLevelNames[] = {"INFO", "WARNING", "ERROR", "FATAL"};
  // NOTE: Messages from different threads don't get mixed, since each fprintf
  //       call locks the stream.
  std::fprintf(stderr, "[%s] %s:%d: %s\n", kLevelNames[static_cast<int>(level)],
               std::filesystem::path(file).filename().c_str(), line,
               message.c_str());
}

void setSink(Sink sink) { current_sink = sink ? sink : &logToStderr; }

void setLevel(Level level) { min_level = level; }

Message::Message(Level level, const char* file, int line)
    : level_(level), file_(file), line_(line) {}

Message::~Message() {
  log();
  if (level_ == Level::kFatal) {
    std::abort();
  }
}

void Message::log() const {
  if (min_level <= level_) {
    current_sink.load()(level_, file_, line_, stream_.str());
  }
}

void detail::FailCheck::operator&(const Message& message) {
  message.log();
  std::abort();
}
}  // namespace wavemap::logging
