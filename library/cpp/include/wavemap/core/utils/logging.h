#ifndef WAVEMAP_CORE_UTILS_LOGGING_H_
#define WAVEMAP_CORE_UTILS_LOGGING_H_

#include <cmath>
#include <functional>
#include <sstream>
#include <string>
#include <utility>

namespace wavemap::logging {
enum class Level { kInfo, kWarning, kError, kFatal };

// Function that receives each message at or above the minimum level
// NOTE: Sinks can be called from multiple threads at once.
using Sink = void (*)(Level level, const char* file, int line,
                      const std::string& message);

// Default sink, which prints messages to stderr
void logToStderr(Level level, const char* file, int line,
                 const std::string& message);

// Set where messages are sent. Pass nullptr to restore the default (stderr).
void setSink(Sink sink);

// Set the minimum level below which messages are ignored
void setLevel(Level level);

// Collects a message through operator<< and logs it upon destruction. If the
// message's level is kFatal, the program is then aborted.
class Message {
 public:
  Message(Level level, const char* file, int line);
  Message(const Message&) = delete;
  Message& operator=(const Message&) = delete;
  ~Message();

  template <typename T>
  Message& operator<<(const T& value) {
    stream_ << value;
    return *this;
  }

  void log() const;

 private:
  const Level level_;
  const char* const file_;
  const int line_;
  std::ostringstream stream_;
};

namespace detail {
// Ends a failed check by logging its message and aborting the program
// NOTE: We use an operator with lower precedence than <<, such that it's called
//       after the message is complete. Marking it as noreturn lets the compiler
//       assume that the check's condition holds in the code that follows.
struct FailCheck {
  [[noreturn]] void operator&(const Message& message);
};

template <typename T>
T checkNotNull(const char* file, int line, const char* name, T&& ptr) {
  if (ptr == nullptr) {
    FailCheck() & Message(Level::kFatal, file, line)
                      << "Check failed: " << name << " != nullptr";
  }
  return std::forward<T>(ptr);
}
}  // namespace detail
}  // namespace wavemap::logging

// Log a message, e.g. WAVEMAP_LOG(Warning) << "Could not open " << file_path;
#define WAVEMAP_LOG(level)                                               \
  wavemap::logging::Message(wavemap::logging::Level::k##level, __FILE__, \
                            __LINE__)

// Checks that abort the program if they fail
// NOTE: Just like for WAVEMAP_LOG, additional info can be appended with <<.
#define CHECK(condition) WAVEMAP_CHECK_(condition, #condition)
#define CHECK_NOTNULL(ptr) \
  wavemap::logging::detail::checkNotNull(__FILE__, __LINE__, #ptr, ptr)
// NOTE: The arguments are evaluated a second time if the check fails.
#define CHECK_EQ(a, b) WAVEMAP_CHECK_OP_(std::equal_to<>, ==, a, b)
#define CHECK_NE(a, b) WAVEMAP_CHECK_OP_(std::not_equal_to<>, !=, a, b)
#define CHECK_LT(a, b) WAVEMAP_CHECK_OP_(std::less<>, <, a, b)
#define CHECK_LE(a, b) WAVEMAP_CHECK_OP_(std::less_equal<>, <=, a, b)
#define CHECK_GT(a, b) WAVEMAP_CHECK_OP_(std::greater<>, >, a, b)
#define CHECK_GE(a, b) WAVEMAP_CHECK_OP_(std::greater_equal<>, >=, a, b)
#define CHECK_NEAR(a, b, tolerance) CHECK_LE(std::abs((a) - (b)), tolerance)
#define WAVEMAP_CHECK_OP_(ComparisonOp, op, a, b)         \
  WAVEMAP_CHECK_(ComparisonOp()(a, b), #a " " #op " " #b) \
      << "(" << (a) << " vs. " << (b) << ") "
#define WAVEMAP_CHECK_(condition, text)                 \
  (condition) ? void(0)                                 \
              : wavemap::logging::detail::FailCheck() & \
                    WAVEMAP_LOG(Fatal) << "Check failed: " text " "

// Debug checks, which are type-checked but never evaluated in release builds
#if !defined(NDEBUG) || defined(DCHECK_ALWAYS_ON)
#define WAVEMAP_DEBUG_ONLY_
#else
#define WAVEMAP_DEBUG_ONLY_ while (false)
#endif
#define DCHECK(condition) WAVEMAP_DEBUG_ONLY_ CHECK(condition)
#define DCHECK_NOTNULL(ptr) WAVEMAP_DEBUG_ONLY_ CHECK_NOTNULL(ptr)
#define DCHECK_EQ(a, b) WAVEMAP_DEBUG_ONLY_ CHECK_EQ(a, b)
#define DCHECK_NE(a, b) WAVEMAP_DEBUG_ONLY_ CHECK_NE(a, b)
#define DCHECK_LT(a, b) WAVEMAP_DEBUG_ONLY_ CHECK_LT(a, b)
#define DCHECK_LE(a, b) WAVEMAP_DEBUG_ONLY_ CHECK_LE(a, b)
#define DCHECK_GT(a, b) WAVEMAP_DEBUG_ONLY_ CHECK_GT(a, b)
#define DCHECK_GE(a, b) WAVEMAP_DEBUG_ONLY_ CHECK_GE(a, b)

#endif  // WAVEMAP_CORE_UTILS_LOGGING_H_
