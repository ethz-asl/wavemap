#ifndef WAVEMAP_CORE_UTILS_META_PREPROCESSOR_H_
#define WAVEMAP_CORE_UTILS_META_PREPROCESSOR_H_

// Concatenate two tokens
// NOTE: The extra _IMPL step is needed because the preprocessor does not expand
//       macro arguments that are used directly with ##.
#define WAVEMAP_PP_CAT(a, b) WAVEMAP_PP_CAT_IMPL(a, b)
#define WAVEMAP_PP_CAT_IMPL(a, b) a##b

// Count the number of arguments passed to a variadic macro (1 to 32)
// The arguments push the numbers 32, 31, ..., 1 to the right, such that the
// 33rd argument is always equal to the number of arguments that were passed.
// NOTE: The trailing "unused" argument ensures the variadic part of
//       WAVEMAP_PP_GET_ARG_33 is never empty, which C++17 does not allow.
#define WAVEMAP_PP_NUM_ARGS(...)                                               \
  WAVEMAP_PP_GET_ARG_33(__VA_ARGS__, 32, 31, 30, 29, 28, 27, 26, 25, 24, 23,   \
                        22, 21, 20, 19, 18, 17, 16, 15, 14, 13, 12, 11, 10, 9, \
                        8, 7, 6, 5, 4, 3, 2, 1, unused)
#define WAVEMAP_PP_GET_ARG_33(_1, _2, _3, _4, _5, _6, _7, _8, _9, _10, _11, \
                              _12, _13, _14, _15, _16, _17, _18, _19, _20,  \
                              _21, _22, _23, _24, _25, _26, _27, _28, _29,  \
                              _30, _31, _32, arg, ...)                      \
  arg

// Call macro(data, arg) for each argument passed to a variadic macro (1 to 32)
// Macros cannot call themselves recursively, so there is one macro for each
// number of arguments. Each one handles its first argument and passes the
// remaining ones on to the next.
#define WAVEMAP_PP_FOR_EACH(macro, data, ...)                            \
  WAVEMAP_PP_CAT(WAVEMAP_PP_FOR_EACH_, WAVEMAP_PP_NUM_ARGS(__VA_ARGS__)) \
  (macro, data, __VA_ARGS__)
#define WAVEMAP_PP_FOR_EACH_1(macro, data, arg) macro(data, arg)
#define WAVEMAP_PP_FOR_EACH_2(macro, data, arg, ...) \
  macro(data, arg) WAVEMAP_PP_FOR_EACH_1(macro, data, __VA_ARGS__)
#define WAVEMAP_PP_FOR_EACH_3(macro, data, arg, ...) \
  macro(data, arg) WAVEMAP_PP_FOR_EACH_2(macro, data, __VA_ARGS__)
#define WAVEMAP_PP_FOR_EACH_4(macro, data, arg, ...) \
  macro(data, arg) WAVEMAP_PP_FOR_EACH_3(macro, data, __VA_ARGS__)
#define WAVEMAP_PP_FOR_EACH_5(macro, data, arg, ...) \
  macro(data, arg) WAVEMAP_PP_FOR_EACH_4(macro, data, __VA_ARGS__)
#define WAVEMAP_PP_FOR_EACH_6(macro, data, arg, ...) \
  macro(data, arg) WAVEMAP_PP_FOR_EACH_5(macro, data, __VA_ARGS__)
#define WAVEMAP_PP_FOR_EACH_7(macro, data, arg, ...) \
  macro(data, arg) WAVEMAP_PP_FOR_EACH_6(macro, data, __VA_ARGS__)
#define WAVEMAP_PP_FOR_EACH_8(macro, data, arg, ...) \
  macro(data, arg) WAVEMAP_PP_FOR_EACH_7(macro, data, __VA_ARGS__)
#define WAVEMAP_PP_FOR_EACH_9(macro, data, arg, ...) \
  macro(data, arg) WAVEMAP_PP_FOR_EACH_8(macro, data, __VA_ARGS__)
#define WAVEMAP_PP_FOR_EACH_10(macro, data, arg, ...) \
  macro(data, arg) WAVEMAP_PP_FOR_EACH_9(macro, data, __VA_ARGS__)
#define WAVEMAP_PP_FOR_EACH_11(macro, data, arg, ...) \
  macro(data, arg) WAVEMAP_PP_FOR_EACH_10(macro, data, __VA_ARGS__)
#define WAVEMAP_PP_FOR_EACH_12(macro, data, arg, ...) \
  macro(data, arg) WAVEMAP_PP_FOR_EACH_11(macro, data, __VA_ARGS__)
#define WAVEMAP_PP_FOR_EACH_13(macro, data, arg, ...) \
  macro(data, arg) WAVEMAP_PP_FOR_EACH_12(macro, data, __VA_ARGS__)
#define WAVEMAP_PP_FOR_EACH_14(macro, data, arg, ...) \
  macro(data, arg) WAVEMAP_PP_FOR_EACH_13(macro, data, __VA_ARGS__)
#define WAVEMAP_PP_FOR_EACH_15(macro, data, arg, ...) \
  macro(data, arg) WAVEMAP_PP_FOR_EACH_14(macro, data, __VA_ARGS__)
#define WAVEMAP_PP_FOR_EACH_16(macro, data, arg, ...) \
  macro(data, arg) WAVEMAP_PP_FOR_EACH_15(macro, data, __VA_ARGS__)
#define WAVEMAP_PP_FOR_EACH_17(macro, data, arg, ...) \
  macro(data, arg) WAVEMAP_PP_FOR_EACH_16(macro, data, __VA_ARGS__)
#define WAVEMAP_PP_FOR_EACH_18(macro, data, arg, ...) \
  macro(data, arg) WAVEMAP_PP_FOR_EACH_17(macro, data, __VA_ARGS__)
#define WAVEMAP_PP_FOR_EACH_19(macro, data, arg, ...) \
  macro(data, arg) WAVEMAP_PP_FOR_EACH_18(macro, data, __VA_ARGS__)
#define WAVEMAP_PP_FOR_EACH_20(macro, data, arg, ...) \
  macro(data, arg) WAVEMAP_PP_FOR_EACH_19(macro, data, __VA_ARGS__)
#define WAVEMAP_PP_FOR_EACH_21(macro, data, arg, ...) \
  macro(data, arg) WAVEMAP_PP_FOR_EACH_20(macro, data, __VA_ARGS__)
#define WAVEMAP_PP_FOR_EACH_22(macro, data, arg, ...) \
  macro(data, arg) WAVEMAP_PP_FOR_EACH_21(macro, data, __VA_ARGS__)
#define WAVEMAP_PP_FOR_EACH_23(macro, data, arg, ...) \
  macro(data, arg) WAVEMAP_PP_FOR_EACH_22(macro, data, __VA_ARGS__)
#define WAVEMAP_PP_FOR_EACH_24(macro, data, arg, ...) \
  macro(data, arg) WAVEMAP_PP_FOR_EACH_23(macro, data, __VA_ARGS__)
#define WAVEMAP_PP_FOR_EACH_25(macro, data, arg, ...) \
  macro(data, arg) WAVEMAP_PP_FOR_EACH_24(macro, data, __VA_ARGS__)
#define WAVEMAP_PP_FOR_EACH_26(macro, data, arg, ...) \
  macro(data, arg) WAVEMAP_PP_FOR_EACH_25(macro, data, __VA_ARGS__)
#define WAVEMAP_PP_FOR_EACH_27(macro, data, arg, ...) \
  macro(data, arg) WAVEMAP_PP_FOR_EACH_26(macro, data, __VA_ARGS__)
#define WAVEMAP_PP_FOR_EACH_28(macro, data, arg, ...) \
  macro(data, arg) WAVEMAP_PP_FOR_EACH_27(macro, data, __VA_ARGS__)
#define WAVEMAP_PP_FOR_EACH_29(macro, data, arg, ...) \
  macro(data, arg) WAVEMAP_PP_FOR_EACH_28(macro, data, __VA_ARGS__)
#define WAVEMAP_PP_FOR_EACH_30(macro, data, arg, ...) \
  macro(data, arg) WAVEMAP_PP_FOR_EACH_29(macro, data, __VA_ARGS__)
#define WAVEMAP_PP_FOR_EACH_31(macro, data, arg, ...) \
  macro(data, arg) WAVEMAP_PP_FOR_EACH_30(macro, data, __VA_ARGS__)
#define WAVEMAP_PP_FOR_EACH_32(macro, data, arg, ...) \
  macro(data, arg) WAVEMAP_PP_FOR_EACH_31(macro, data, __VA_ARGS__)

#endif  // WAVEMAP_CORE_UTILS_META_PREPROCESSOR_H_
