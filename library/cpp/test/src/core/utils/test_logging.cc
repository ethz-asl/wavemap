#include <string>
#include <vector>

#include <gtest/gtest.h>

#include "wavemap/core/common.h"
#include "wavemap/core/utils/data/eigen_checks.h"
#include "wavemap/core/utils/logging.h"

namespace wavemap {
class LoggingTest : public ::testing::Test {
 protected:
  struct Entry {
    logging::Level level;
    std::string file;
    int line;
    std::string message;
  };
  inline static std::vector<Entry> entries;

  void SetUp() override {
    entries.clear();
    logging::setSink([](logging::Level level, const char* file, int line,
                        const std::string& message) {
      entries.push_back({level, file, line, message});
    });
  }

  void TearDown() override {
    logging::setSink(nullptr);
    logging::setLevel(logging::Level::kInfo);
  }
};

// NOTE: Death tests match against stderr, so they use the default sink.
using LoggingDeathTest = ::testing::Test;

TEST_F(LoggingTest, ForwardsMessagesToSink) {
  const int line = __LINE__ + 1;
  WAVEMAP_LOG(Warning) << "Value " << 42 << " is " << std::string("invalid");
  ASSERT_EQ(entries.size(), 1u);
  EXPECT_EQ(entries[0].level, logging::Level::kWarning);
  EXPECT_EQ(entries[0].file, __FILE__);
  EXPECT_EQ(entries[0].line, line);
  EXPECT_EQ(entries[0].message, "Value 42 is invalid");
}

TEST_F(LoggingTest, IgnoresMessagesBelowMinimumLevel) {
  logging::setLevel(logging::Level::kError);
  WAVEMAP_LOG(Info) << "Ignored";
  WAVEMAP_LOG(Warning) << "Ignored";
  WAVEMAP_LOG(Error) << "Logged";
  ASSERT_EQ(entries.size(), 1u);
  EXPECT_EQ(entries[0].level, logging::Level::kError);
}

TEST_F(LoggingTest, PrintsToStderrByDefault) {
  logging::setSink(nullptr);
  testing::internal::CaptureStderr();
  const int line = __LINE__ + 1;
  WAVEMAP_LOG(Error) << "Message";
  EXPECT_EQ(testing::internal::GetCapturedStderr(),
            "[ERROR] test_logging.cc:" + std::to_string(line) + ": Message\n");
  EXPECT_TRUE(entries.empty());
}

TEST_F(LoggingTest, PassingChecksAreSilentAndEvaluateArgumentsOnce) {
  int num_calls = 0;
  auto count_calls = [&num_calls]() { return ++num_calls; };
  CHECK(count_calls() == 1) << "Unused";
  CHECK_EQ(count_calls(), 2);
  CHECK_NEAR(count_calls(), 3.1, 0.2);
  EXPECT_EQ(CHECK_NOTNULL(&num_calls), &num_calls);
  EXPECT_EQ(num_calls, 3);
  EXPECT_TRUE(entries.empty());
}

TEST_F(LoggingDeathTest, FailingChecksAbort) {
  EXPECT_DEATH(WAVEMAP_LOG(Fatal) << "Reason", "FATAL.*Reason");

  const int one = 1;
  const int* null_ptr = nullptr;
  EXPECT_DEATH(CHECK(one == 2) << "Reason", "Check failed: one == 2 Reason");
  EXPECT_DEATH(CHECK_EQ(one, 2), "Check failed: one == 2 \\(1 vs. 2\\)");
  EXPECT_DEATH(CHECK_NEAR(one, 2, 0.5), "Check failed: .*\\(1 vs. 0.5\\)");
  EXPECT_DEATH(CHECK_NOTNULL(null_ptr), "Check failed: null_ptr != nullptr");
  EXPECT_DEATH(CHECK_EIGEN_EQ(Index2D(1, 2), Index2D(1, 3)),
               "Expected \\[1, 2\\] == \\[1, 3\\]");
}

TEST_F(LoggingDeathTest, DebugChecks) {
  int num_calls = 0;
#if !defined(NDEBUG) || defined(DCHECK_ALWAYS_ON)
  DCHECK_EQ(++num_calls, 1);
  EXPECT_EQ(num_calls, 1);
  EXPECT_DEATH(DCHECK(num_calls == 2), "Check failed: num_calls == 2");
#else
  DCHECK_EQ(++num_calls, 100);
  DCHECK(num_calls == 100);
  EXPECT_EQ(num_calls, 0);
#endif
}
}  // namespace wavemap
