#include <gtest/gtest.h>

#include "wavemap/core/utils/meta/preprocessor.h"

namespace wavemap {
#define WAVEMAP_TEST_ADD(data, arg) +(data * arg)

TEST(PreprocessorUtilsTest, NumArgs) {
  static_assert(WAVEMAP_PP_NUM_ARGS(a) == 1);
  static_assert(WAVEMAP_PP_NUM_ARGS(a, b) == 2);
  static_assert(WAVEMAP_PP_NUM_ARGS(1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13,
                                    14, 15, 16, 17, 18, 19, 20, 21, 22, 23, 24,
                                    25, 26, 27, 28, 29, 30, 31, 32) == 32);
}

TEST(PreprocessorUtilsTest, ForEach) {
  static_assert(0 WAVEMAP_PP_FOR_EACH(WAVEMAP_TEST_ADD, 2, 1) == 2);
  static_assert(0 WAVEMAP_PP_FOR_EACH(WAVEMAP_TEST_ADD, 2, 1, 2) == 6);
  static_assert(0 WAVEMAP_PP_FOR_EACH(WAVEMAP_TEST_ADD, 1, 1, 2, 3, 4, 5, 6, 7,
                                      8, 9, 10, 11, 12, 13, 14, 15, 16, 17, 18,
                                      19, 20, 21, 22, 23, 24, 25, 26, 27, 28,
                                      29, 30, 31, 32) == 528);
}
}  // namespace wavemap
