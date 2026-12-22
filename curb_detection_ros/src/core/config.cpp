#include "curb_detection_ros/core/config.h"

#include <sstream>

namespace curb_detection {

namespace {

/// Formats a value with the default stream formatting (e.g. 0.2f -> "0.2", NaN -> "nan").
template <typename T>
std::string format(const T& value) {
  std::ostringstream stream;
  stream << value;
  return stream.str();
}

}  // namespace

std::vector<std::string> DetectorConfig::validate() const {
  std::vector<std::string> errors;
  // Every check is written as !(valid condition) so that NaN is rejected too.
  if (fit.order < 0) {
    errors.push_back("fit.order (fit_order) must be >= 0, got " + format(fit.order));
  }
  if (!(fit.cauchy_loss_scale > 0)) {
    errors.push_back("fit.cauchy_loss_scale must be > 0, got " + format(fit.cauchy_loss_scale));
  }
  if (!(path.sample_interval > 0)) {
    errors.push_back("path.sample_interval (waypoints_sample_interval) must be > 0, got " +
                     format(path.sample_interval));
  }
  if (!(preprocess.crop.x_low + preprocess.crop.x_up >= 0)) {
    errors.push_back(
        "preprocess.crop.x_low + preprocess.crop.x_up (crop_x_low + crop_x_up) must be >= 0, got " +
        format(preprocess.crop.x_low) + " + " + format(preprocess.crop.x_up));
  }
  if (!(preprocess.crop.y >= 0)) {
    errors.push_back("preprocess.crop.y (crop_y) must be >= 0, got " + format(preprocess.crop.y));
  }
  if (cluster.enable && !(cluster.radius > 0)) {
    errors.push_back(
        "cluster.radius (dbscan_radius) must be > 0 when cluster.enable (ENABLE_DBSCAN) is true, "
        "got " +
        format(cluster.radius));
  }
  if (cluster.enable && cluster.min_points < 1) {
    errors.push_back(
        "cluster.min_points (min_p_in_radius) must be >= 1 when cluster.enable (ENABLE_DBSCAN) is "
        "true, got " +
        format(cluster.min_points));
  }
  if (cluster.enable && !(cluster.history_distance_threshold >= 0)) {
    errors.push_back(
        "cluster.history_distance_threshold (chamfer_distance_threshold) must be >= 0 when "
        "cluster.enable (ENABLE_DBSCAN) is true, got " +
        format(cluster.history_distance_threshold));
  }
  if (cluster.enable && cluster.max_history_misses < 0) {
    errors.push_back(
        "cluster.max_history_misses must be >= 0 when cluster.enable (ENABLE_DBSCAN) is true, "
        "got " +
        format(cluster.max_history_misses));
  }
  if (preprocess.median_kernel_size < 1) {
    errors.push_back("preprocess.median_kernel_size must be >= 1, got " +
                     format(preprocess.median_kernel_size));
  }
  if (preprocess.curb_reference_row < 0) {
    errors.push_back("preprocess.curb_reference_row must be >= 0, got " +
                     format(preprocess.curb_reference_row));
  }
  if (preprocess.curb_reference_col < 0) {
    errors.push_back("preprocess.curb_reference_col must be >= 0, got " +
                     format(preprocess.curb_reference_col));
  }
  if (tracker.max_track_age < 0) {
    errors.push_back("tracker.max_track_age must be >= 0, got " + format(tracker.max_track_age));
  }
  return errors;
}

}  // namespace curb_detection
