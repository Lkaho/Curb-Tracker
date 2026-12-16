#include "curb_detection_ros/core/tracking_path.h"

#include "curb_detection_ros/core/polynomial.h"

namespace curb_detection {

std::optional<Eigen::Matrix2Xf> generateTrackingPath(const Eigen::Matrix2Xf& track_positions,
                                                     int order, float sample_interval) {
  if (track_positions.cols() == 0) {
    return std::nullopt;
  }
  const std::optional<Eigen::VectorXf> fit = fitPolynomial(track_positions, order);
  // B10: no path instead of the former zero-coefficient (y = 0) path.
  if (!fit) {
    return std::nullopt;
  }
  Eigen::Matrix2Xf path = samplePolynomial(*fit, track_positions.row(0).minCoeff(),
                                           track_positions.row(0).maxCoeff(), sample_interval);
  if (path.cols() == 0) {
    return std::nullopt;
  }
  return path;
}

}  // namespace curb_detection
