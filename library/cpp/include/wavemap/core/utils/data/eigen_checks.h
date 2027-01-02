#ifndef WAVEMAP_CORE_UTILS_DATA_EIGEN_CHECKS_H_
#define WAVEMAP_CORE_UTILS_DATA_EIGEN_CHECKS_H_

#include <functional>

#include "wavemap/core/common.h"
#include "wavemap/core/utils/data/comparisons.h"
#include "wavemap/core/utils/logging.h"
#include "wavemap/core/utils/print/eigen.h"

// Define regular checks
#define CHECK_EIGEN_EQ(MatrixA, MatrixB)                              \
  CHECK(wavemap::data::EigenCwise<std::equal_to<>>(MatrixA, MatrixB)) \
      << "Expected" << print::eigen::oneLine(MatrixA)                 \
      << " ==" << print::eigen::oneLine(MatrixB)

#define CHECK_EIGEN_NE(MatrixA, MatrixB)                                  \
  CHECK(wavemap::data::EigenCwise<std::not_equal_to<>>(MatrixA, MatrixB)) \
      << "Expected" << print::eigen::oneLine(MatrixA)                     \
      << " !=" << print::eigen::oneLine(MatrixB)

#define CHECK_EIGEN_LE(MatrixA, MatrixB)                                \
  CHECK(wavemap::data::EigenCwise<std::less_equal<>>(MatrixA, MatrixB)) \
      << "Expected" << print::eigen::oneLine(MatrixA)                   \
      << " <=" << print::eigen::oneLine(MatrixB)

#define CHECK_EIGEN_LT(MatrixA, MatrixB)                          \
  CHECK(wavemap::data::EigenCwise<std::less<>>(MatrixA, MatrixB)) \
      << "Expected" << print::eigen::oneLine(MatrixA) << " <"     \
      << print::eigen::oneLine(MatrixB)

#define CHECK_EIGEN_GE(MatrixA, MatrixB)                                   \
  CHECK(wavemap::data::EigenCwise<std::greater_equal<>>(MatrixA, MatrixB)) \
      << "Expected" << print::eigen::oneLine(MatrixA)                      \
      << " >=" << print::eigen::oneLine(MatrixB)

#define CHECK_EIGEN_GT(MatrixA, MatrixB)                             \
  CHECK(wavemap::data::EigenCwise<std::greater<>>(MatrixA, MatrixB)) \
      << "Expected" << print::eigen::oneLine(MatrixA) << " >"        \
      << print::eigen::oneLine(MatrixB)

#define CHECK_EIGEN_NEAR(MatrixA, MatrixB, Tolerance)               \
  CHECK(wavemap::data::EigenCwiseNear(MatrixA, MatrixB, Tolerance)) \
      << "Expected" << print::eigen::oneLine(MatrixA) << " near"    \
      << print::eigen::oneLine(MatrixB) << " with tolerance " << Tolerance

// Define debug checks
#define DCHECK_EIGEN_EQ(MatrixA, MatrixB) \
  WAVEMAP_DEBUG_ONLY_ CHECK_EIGEN_EQ(MatrixA, MatrixB)
#define DCHECK_EIGEN_NE(MatrixA, MatrixB) \
  WAVEMAP_DEBUG_ONLY_ CHECK_EIGEN_NE(MatrixA, MatrixB)
#define DCHECK_EIGEN_LE(MatrixA, MatrixB) \
  WAVEMAP_DEBUG_ONLY_ CHECK_EIGEN_LE(MatrixA, MatrixB)
#define DCHECK_EIGEN_LT(MatrixA, MatrixB) \
  WAVEMAP_DEBUG_ONLY_ CHECK_EIGEN_LT(MatrixA, MatrixB)
#define DCHECK_EIGEN_GE(MatrixA, MatrixB) \
  WAVEMAP_DEBUG_ONLY_ CHECK_EIGEN_GE(MatrixA, MatrixB)
#define DCHECK_EIGEN_GT(MatrixA, MatrixB) \
  WAVEMAP_DEBUG_ONLY_ CHECK_EIGEN_GT(MatrixA, MatrixB)
#define DCHECK_EIGEN_NEAR(MatrixA, MatrixB, Tolerance) \
  WAVEMAP_DEBUG_ONLY_ CHECK_EIGEN_NEAR(MatrixA, MatrixB, Tolerance)

#endif  // WAVEMAP_CORE_UTILS_DATA_EIGEN_CHECKS_H_
