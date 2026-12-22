#include "curb_detection_ros/core/tracking_path.h"

#include "curb_detection_ros/core/bezier.h"

namespace curb_detection {

std::optional<Eigen::Matrix2Xf> generateTrackingPath(const Eigen::Matrix2Xf& track_positions,
                                                     float sample_interval) {
  const std::optional<CubicBezier> curve = fitCubicBezier(track_positions);
  if (!curve) {
    return std::nullopt;
  }
  Eigen::Matrix2Xf path = sampleBezier(*curve, sample_interval);
  if (path.cols() == 0) {
    return std::nullopt;
  }
  return path;
}

}  // namespace curb_detection
