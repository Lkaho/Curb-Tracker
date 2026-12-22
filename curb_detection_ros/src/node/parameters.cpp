#include "curb_detection_ros/node/parameters.h"

#include <cmath>
#include <cstdint>
#include <limits>
#include <map>
#include <sstream>
#include <stdexcept>

#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <rclcpp/exceptions/exceptions.hpp>
#include <rclcpp/logging.hpp>
#include <rclcpp/parameter_value.hpp>

namespace curb_detection {

namespace {

using Descriptor = rcl_interfaces::msg::ParameterDescriptor;
using Errors = std::vector<std::string>;

/// Formats a value with the default stream formatting (e.g. 0.0 -> "0", NaN -> "nan").
template <typename T>
std::string format(const T& value) {
  std::ostringstream stream;
  stream << value;
  return stream.str();
}

/**
 * @brief Creates the descriptor of one parameter (port plan H12).
 *
 * The parameters are read only once, at startup, so they are read-only. No
 * range is set: rclcpp ranges cannot express the rules (> 0, NaN, sums,
 * conditions on ENABLE_DBSCAN), and a range violation would throw before all
 * errors are collected (B14). The rules are checked by validateNodeConfig().
 *
 * @param description Meaning, unit and default.
 * @param constraints Rule as text.
 */
Descriptor makeDescriptor(const std::string& description, const std::string& constraints) {
  Descriptor descriptor;
  descriptor.description = description;
  descriptor.additional_constraints = constraints;
  descriptor.read_only = true;
  return descriptor;
}

/**
 * @brief Returns the value given for @p name (parameter file, --ros-args -p or
 *        NodeOptions), or nullptr if there is none.
 */
const rclcpp::ParameterValue* findOverride(rclcpp::Node& node, const std::string& name) {
  const std::map<std::string, rclcpp::ParameterValue>& overrides =
      node.get_node_parameters_interface()->get_parameter_overrides();
  const auto it = overrides.find(name);
  return it == overrides.end() ? nullptr : &it->second;
}

/// Records a type mismatch reported by declare_parameter as "<name>: <text>".
void addTypeError(const std::string& name,
                  const rclcpp::exceptions::InvalidParameterTypeException& e, Errors& errors) {
  errors.push_back(name + ": " + e.what());
}

/**
 * @brief Declares a double parameter and returns its value.
 *
 * An integer value is accepted and converted, as by the former ROS1 node
 * (H13). Any other type mismatch is recorded in @p errors and the default is
 * returned.
 */
double declareDouble(rclcpp::Node& node, const std::string& name, double default_value,
                     const Descriptor& descriptor, Errors& errors) {
  const rclcpp::ParameterValue* given = findOverride(node, name);
  if (given != nullptr && given->get_type() == rclcpp::ParameterType::PARAMETER_INTEGER) {
    const double value = static_cast<double>(given->get<int64_t>());
    try {
      node.declare_parameter(name, rclcpp::ParameterValue(value), descriptor,
                             /*ignore_override=*/true);
    } catch (const rclcpp::exceptions::InvalidParameterTypeException& e) {
      addTypeError(name, e, errors);
      return default_value;
    }
    return value;
  }
  try {
    return node.declare_parameter<double>(name, default_value, descriptor);
  } catch (const rclcpp::exceptions::InvalidParameterTypeException& e) {
    addTypeError(name, e, errors);
    return default_value;
  }
}

/**
 * @brief Declares an integer parameter and returns its value.
 *
 * An integral floating-point value (e.g. 2.0) is accepted and converted, as
 * by the former ROS1 node (H13). A non-integral one (e.g. 2.5, which the
 * former node rounded silently) and any other type mismatch are recorded in
 * @p errors and the default is returned.
 */
int64_t declareInteger(rclcpp::Node& node, const std::string& name, int64_t default_value,
                       const Descriptor& descriptor, Errors& errors) {
  const rclcpp::ParameterValue* given = findOverride(node, name);
  if (given != nullptr && given->get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE) {
    const double value = given->get<double>();
    // The bound keeps the conversion to int64_t defined; the int range is
    // checked by the caller (H14).
    if (std::isfinite(value) && std::trunc(value) == value && std::abs(value) < 9.2e18) {
      const int64_t converted = static_cast<int64_t>(value);
      try {
        node.declare_parameter(name, rclcpp::ParameterValue(converted), descriptor,
                               /*ignore_override=*/true);
      } catch (const rclcpp::exceptions::InvalidParameterTypeException& e) {
        addTypeError(name, e, errors);
        return default_value;
      }
      return converted;
    }
    errors.push_back(name + " must be an integer, got " + format(value));
    try {
      node.declare_parameter(name, rclcpp::ParameterValue(default_value), descriptor,
                             /*ignore_override=*/true);
    } catch (const rclcpp::exceptions::InvalidParameterTypeException& e) {
      addTypeError(name, e, errors);
    }
    return default_value;
  }
  try {
    return node.declare_parameter<int64_t>(name, default_value, descriptor);
  } catch (const rclcpp::exceptions::InvalidParameterTypeException& e) {
    addTypeError(name, e, errors);
    return default_value;
  }
}

/**
 * @brief Declares a bool or string parameter and returns its value.
 *
 * Only a value of the same type is accepted; a mismatch (which the former
 * ROS1 node silently replaced by the default) is recorded in @p errors and
 * the default is returned (H13).
 */
template <typename T>
T declareExact(rclcpp::Node& node, const std::string& name, const T& default_value,
               const Descriptor& descriptor, Errors& errors) {
  try {
    return node.declare_parameter<T>(name, default_value, descriptor);
  } catch (const rclcpp::exceptions::InvalidParameterTypeException& e) {
    addTypeError(name, e, errors);
    return default_value;
  }
}

/**
 * @brief Assigns @p value to @p target if it is within the int range;
 *        otherwise records an error and leaves @p target unchanged (H14).
 */
void assignInt(const std::string& name, int64_t value, int& target, Errors& errors) {
  if (value < std::numeric_limits<int>::min() || value > std::numeric_limits<int>::max()) {
    errors.push_back(name + " must be within the int range, got " + format(value));
    return;
  }
  target = static_cast<int>(value);
}

const char kDoubleRule[] = " Integers are accepted.";
const char kIntegerRule[] =
    " Integral floating-point values such as 2.0 are accepted; the value must fit in int.";
const char kFrameRule[] =
    "String; not validated. The TF lookup ignores one leading '/'; message headers keep the "
    "configured string.";
const char kCropSumRule[] =
    "crop_x_low + crop_x_up must be >= 0; a sum of 0 gives an empty crop window (warning, no "
    "curb is detected).";

}  // namespace

NodeConfig loadNodeConfig(rclcpp::Node& node) {
  NodeConfig config;
  DetectorConfig& detector = config.detector;
  Errors errors;

  // Names (without the former "curb_detection/" prefix, H11), types and
  // defaults of the original node, in the order of the port plan (4.2). All
  // other DetectorConfig fields keep their defaults (e.g. max_track_age 5,
  // process_noise 0.01, measurement_noise_y 0.04, Cauchy loss scale 0.5).
  config.map_frame_id = declareExact<std::string>(
      node, "map_frame_id", "map",
      makeDescriptor("Map frame: source frame of the TF lookup (map_frame_id -> base_frame_id at "
                     "the grid map stamp), frame of /tracking_path and of the map-frame markers. "
                     "The grid map is assumed to be in this frame. Default: map.",
                     kFrameRule),
      errors);
  config.base_frame_id = declareExact<std::string>(
      node, "base_frame_id", "base_link",
      makeDescriptor("Robot base frame: target frame of the TF lookup and frame of the "
                     "base-frame markers. Default: base_link.",
                     kFrameRule),
      errors);
  config.detection_rate = declareDouble(
      node, "curb_detection_rate", 10.0,
      makeDescriptor("Frequency of the detection timer (ROS time) [Hz]. Every timer event "
                     "processes the last received grid map. Default: 10.0.",
                     std::string("Must be > 0 (NaN is rejected).") + kDoubleRule),
      errors);
  detector.preprocess.crop.x_low = declareDouble(
      node, "crop_x_low", 0.0,
      makeDescriptor("Extent of the crop window behind the base origin [m]. Default: 0.0.",
                     kCropSumRule + std::string(kDoubleRule)),
      errors);
  detector.preprocess.crop.x_up = declareDouble(
      node, "crop_x_up", 0.0,
      makeDescriptor("Extent of the crop window in front of the base origin [m]. Default: 0.0.",
                     kCropSumRule + std::string(kDoubleRule)),
      errors);
  detector.preprocess.crop.y = declareDouble(
      node, "crop_y", 0.0,
      makeDescriptor("Total width of the crop window, centred on the base x axis [m]. "
                     "Default: 0.0.",
                     std::string("Must be >= 0; 0 gives an empty crop window (warning, no curb is "
                                 "detected).") +
                         kDoubleRule),
      errors);
  assignInt("fit_order",
            declareInteger(node, "fit_order", 3,
                           makeDescriptor("Polynomial order of the single-frame robust fit, of the "
                                          "track prior fit and of the tracking path fit. "
                                          "Default: 3.",
                                          std::string("Integer, must be >= 0.") + kIntegerRule),
                           errors),
            detector.fit.order, errors);
  detector.cluster.enable = declareExact<bool>(
      node, "ENABLE_DBSCAN", true,
      makeDescriptor("Run DBSCAN on the curb feature points and keep one cluster (see "
                     "chamfer_distance_threshold); false keeps all feature points. Default: true.",
                     "Bool; not validated."),
      errors);
  detector.cluster.radius = static_cast<float>(declareDouble(
      node, "dbscan_radius", 0.2,
      makeDescriptor("DBSCAN neighbourhood radius [m], stored as float. Default: 0.2.",
                     std::string("Must be > 0 when ENABLE_DBSCAN is true.") + kDoubleRule),
      errors));
  assignInt("min_p_in_radius",
            declareInteger(node, "min_p_in_radius", 100,
                           makeDescriptor("Number of neighbours (the point itself excluded) a "
                                          "DBSCAN core point needs [points]. Default: 100.",
                                          std::string("Integer, must be >= 1 when ENABLE_DBSCAN "
                                                      "is true.") +
                                              kIntegerRule),
                           errors),
            detector.cluster.min_points, errors);
  // Added after the port: clusters that contradict the tracked curb are
  // rejected. 0 keeps the former dominant-cluster selection.
  detector.cluster.history_distance_threshold = declareDouble(
      node, "chamfer_distance_threshold", 0.15,
      makeDescriptor("Chamfer distance between a DBSCAN cluster and the tracked curb from "
                     "which the cluster is rejected [m]: while there are tracks, the largest "
                     "cluster that is not rejected is taken instead of the dominant cluster, "
                     "and a frame in which every cluster is rejected is skipped. 0 switches "
                     "the comparison off. Used only when ENABLE_DBSCAN is true. Default: 0.15.",
                     std::string("Must be >= 0 when ENABLE_DBSCAN is true (NaN is rejected).") +
                         kDoubleRule),
      errors);
  detector.tracker.distance_threshold = declareDouble(
      node, "distance_threshold", 0.2,
      makeDescriptor("Association gate between a measurement and its nearest track (strictly "
                     "less than) [m]. Default: 0.2.",
                     std::string("Not validated.") + kDoubleRule),
      errors);
  detector.path.sample_interval = static_cast<float>(declareDouble(
      node, "waypoints_sample_interval", 0.2,
      makeDescriptor("Spacing of the /tracking_path samples along x [m], stored as float. "
                     "Default: 0.2.",
                     std::string("Must be > 0.") + kDoubleRule),
      errors));
  // Added after the port: the reference cell was a hard-coded constant (Q5).
  // The defaults keep the former cell (30, 5).
  assignInt("curb_reference_row",
            declareInteger(node, "curb_reference_row", 30,
                           makeDescriptor("Row index of the grid map cell whose height (in the "
                                          "base frame) becomes the curb reference height when "
                                          "the reference heights are determined (once, at the "
                                          "first processed map) [cell]. Index (0, 0) is the "
                                          "+x/+y corner of a map with the default start index. "
                                          "Default: 30.",
                                          std::string("Integer, must be >= 0; a row outside the "
                                                      "map gives kReferenceUnavailable.") +
                                              kIntegerRule),
                           errors),
            detector.preprocess.curb_reference_row, errors);
  assignInt("curb_reference_col",
            declareInteger(node, "curb_reference_col", 5,
                           makeDescriptor("Column index of the grid map cell of the curb "
                                          "reference height (see curb_reference_row) [cell]. "
                                          "Default: 5.",
                                          std::string("Integer, must be >= 0; a column outside "
                                                      "the map gives kReferenceUnavailable.") +
                                              kIntegerRule),
                           errors),
            detector.preprocess.curb_reference_col, errors);

  // Type and range errors first, then the value errors; all are reported at
  // once (B14, H15).
  const std::vector<std::string> invalid = validateNodeConfig(config);
  errors.insert(errors.end(), invalid.begin(), invalid.end());
  if (!errors.empty()) {
    std::string message = "Invalid curb_detection parameters:";
    for (const std::string& error : errors) {
      message += "\n  - " + error;
    }
    throw std::invalid_argument(message);
  }

  const CropConfig& crop = detector.preprocess.crop;
  if (crop.x_low + crop.x_up == 0.0 || crop.y == 0.0) {
    RCLCPP_WARN(
        node.get_logger(),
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
