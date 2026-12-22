#include "curb_detection_ros/core/types.h"

#include <cstddef>
#include <vector>

#include <gtest/gtest.h>

namespace {

using curb_detection::toMatrix;
using curb_detection::toPointVector;

TEST(PointConversion, RoundTrip) {
  const std::vector<Eigen::Vector2f> points = {{1.0f, 2.0f}, {-3.5f, 4.25f}, {0.0f, -1.0f}};
  const Eigen::Matrix2Xf matrix = toMatrix(points);
  ASSERT_EQ(matrix.rows(), 2);
  ASSERT_EQ(matrix.cols(), 3);
  for (std::size_t i = 0; i < points.size(); ++i) {
    const auto col = static_cast<Eigen::Index>(i);
    EXPECT_EQ(matrix(0, col), points[i].x());
    EXPECT_EQ(matrix(1, col), points[i].y());
  }
  const std::vector<Eigen::Vector2f> back = toPointVector(matrix);
  ASSERT_EQ(back.size(), points.size());
  for (std::size_t i = 0; i < points.size(); ++i) {
    EXPECT_EQ(back[i].x(), points[i].x());
    EXPECT_EQ(back[i].y(), points[i].y());
  }
}

TEST(PointConversion, MatrixColumnsBecomePoints) {
  Eigen::Matrix2Xf matrix(2, 2);
  matrix << 1.0f, 2.0f,
            3.0f, 4.0f;
  const std::vector<Eigen::Vector2f> points = toPointVector(matrix);
  ASSERT_EQ(points.size(), 2u);
  EXPECT_EQ(points[0].x(), 1.0f);
  EXPECT_EQ(points[0].y(), 3.0f);
  EXPECT_EQ(points[1].x(), 2.0f);
  EXPECT_EQ(points[1].y(), 4.0f);
}

TEST(PointConversion, EmptyInput) {
  const Eigen::Matrix2Xf matrix = toMatrix(std::vector<Eigen::Vector2f>());
  EXPECT_EQ(matrix.rows(), 2);
  EXPECT_EQ(matrix.cols(), 0);
  EXPECT_TRUE(toPointVector(Eigen::Matrix2Xf(2, 0)).empty());
}

}  // namespace
