#include <array>

#include <gtest/gtest.h>

#include "wavemap/core/utils/meta/preprocessor.h"

namespace wavemap {
#define WAVEMAP_TEST_MULTIPLY(data, arg) (data) * (arg),

TEST(PreprocessorUtilsTest, NumArgs) {
  static_assert(WAVEMAP_PP_NUM_ARGS(a) == 1);
  static_assert(WAVEMAP_PP_NUM_ARGS(a, b) == 2);
  static_assert(WAVEMAP_PP_NUM_ARGS(1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13,
                                    14, 15, 16, 17, 18, 19, 20, 21, 22, 23, 24,
                                    25, 26, 27, 28, 29, 30, 31, 32) == 32);
}

TEST(PreprocessorUtilsTest, ForEach) {
  // Store the results in arrays to also check the order of the calls
  constexpr std::array one_arg{
      WAVEMAP_PP_FOR_EACH(WAVEMAP_TEST_MULTIPLY, 2, 5)};
  EXPECT_EQ(one_arg, (std::array{10}));

  constexpr std::array two_args{
      WAVEMAP_PP_FOR_EACH(WAVEMAP_TEST_MULTIPLY, 2, 5, 3)};
  EXPECT_EQ(two_args, (std::array{10, 6}));

  constexpr std::array max_args{WAVEMAP_PP_FOR_EACH(
      WAVEMAP_TEST_MULTIPLY, 2, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14,
      15, 16, 17, 18, 19, 20, 21, 22, 23, 24, 25, 26, 27, 28, 29, 30, 31, 32)};
  ASSERT_EQ(max_args.size(), 32u);
  for (int i = 0; i < 32; ++i) {
    EXPECT_EQ(max_args[i], 2 * (i + 1)) << "For argument " << i;
  }
}
}  // namespace wavemap
