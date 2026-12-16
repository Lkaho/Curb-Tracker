#include "curb_detection_ros/node/parameters.h"

#include <sstream>
#include <stdexcept>

#include <ros/console.h>

namespace curb_detection {

namespace {

/// Formats a value with the default stream formatting (e.g. 0.0 -> "0", NaN -> "nan").
template <typename T>
std::string format(const T& value) {
  std::ostringstream stream;
  stream << value;
  return stream.str();
}

}  // namespace

NodeConfig loadNodeConfig(const ros::NodeHandle& nh) {
  NodeConfig config;
  DetectorConfig& detector = config.detector;

  // Keys, types and defaults of the original node. All other DetectorConfig
  // fields keep their defaults (e.g. max_track_age 5, process_noise 0.01,
  // measurement_noise_y 0.04, Cauchy loss scale 0.5).
  nh.param<std::string>("curb_detection/map_frame_id", config.map_frame_id, "map");
  nh.param<std::string>("curb_detection/base_frame_id", config.base_frame_id, "base_link");
  nh.param<double>("curb_detection/curb_detection_rate", config.detection_rate, 10);
  nh.param<double>("curb_detection/crop_x_low", detector.preprocess.crop.x_low, 0.0);
  nh.param<double>("curb_detection/crop_x_up", detector.preprocess.crop.x_up, 0.0);
  nh.param<double>("curb_detection/crop_y", detector.preprocess.crop.y, 0.0);
  nh.param<int>("curb_detection/fit_order", detector.fit.order, 3);
  nh.param<bool>("curb_detection/ENABLE_DBSCAN", detector.cluster.enable, true);
  nh.param<float>("curb_detection/dbscan_radius", detector.cluster.radius, 0.2);
  nh.param<int>("curb_detection/min_p_in_radius", detector.cluster.min_points, 100);
  nh.param<double>("curb_detection/distance_threshold", detector.tracker.distance_threshold, 0.2);
  nh.param<float>("curb_detection/waypoints_sample_interval", detector.path.sample_interval, 0.2);

  const std::vector<std::string> errors = validateNodeConfig(config);
  if (!errors.empty()) {
    std::string message = "Invalid curb_detection parameters:";
    for (const std::string& error : errors) {
      message += "\n  - " + error;
    }
    throw std::invalid_argument(message);
  }

  const CropConfig& crop = detector.preprocess.crop;
  if (crop.x_low + crop.x_up == 0.0 || crop.y == 0.0) {
    ROS_WARN(
        "The crop area is empty (crop_x_low + crop_x_up == 0 or crop_y == 0): no curb will be "
        "detected.");
  }
  return config;
}

std::vector<std::string> validateNodeConfig(const NodeConfig& config) {
  std::vector<std::string> errors = config.detector.validate();
  // Written as !(valid condition) so that NaN is rejected too.
  if (!(config.detection_rate > 0)) {
    errors.push_back("detection_rate (curb_detection_rate) must be > 0, got " +
                     format(config.detection_rate));
  }
  return errors;
}

}  // namespace curb_detection
