#include "curb_detection_ros/core/types.h"

#include <cstddef>

namespace curb_detection {

Eigen::Matrix2Xf toMatrix(const std::vector<Eigen::Vector2f>& points) {
  Eigen::Matrix2Xf matrix(2, static_cast<Eigen::Index>(points.size()));
  for (std::size_t i = 0; i < points.size(); ++i) {
    matrix.col(static_cast<Eigen::Index>(i)) = points[i];
  }
  return matrix;
}

std::vector<Eigen::Vector2f> toPointVector(const Eigen::Matrix2Xf& points) {
  std::vector<Eigen::Vector2f> result;
  result.reserve(static_cast<std::size_t>(points.cols()));
  for (Eigen::Index i = 0; i < points.cols(); ++i) {
    result.emplace_back(points.col(i));
  }
  return result;
}

}  // namespace curb_detection
