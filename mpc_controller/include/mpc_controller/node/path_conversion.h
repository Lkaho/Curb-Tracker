#pragma once

#include <string>
#include <vector>

#include <sensor_msgs/msg/point_cloud2.hpp>

namespace mpc_controller {

// PathParseResult::error of a cloud without points (width * height == 0).
inline constexpr char kEmptyCloudError[] = "empty";

struct PathParseResult {
  bool ok = false;
  std::string error;      // reason of the rejection, empty if ok
  std::vector<double> x;  // [m], empty unless ok
  std::vector<double> y;  // [m], empty unless ok
};

// Reads the x and y coordinates of all points of a tracking path cloud in
// row-major order, honouring row_step padding like pcl::fromROSMsg does;
// is_bigendian is ignored, as PCL does. For a valid cloud the values are the
// stored floats converted to double.
//
// Rejected (ok == false, x and y empty), checked in this order: no points
// (error == kEmptyCloudError); a missing x or y field (the first field with
// the name is used); a field that is not FLOAT32, has a count other than 0 or 1
// or does not fit in point_step; row_step < width * point_step;
// data.size() < height * row_step; any non-finite x or y.
PathParseResult pathFromCloud(const sensor_msgs::msg::PointCloud2& msg);

// Removes all leading '/' ("/map" -> "map", "//map" -> "map", "/" -> "").
std::string stripLeadingSlashes(const std::string& frame_id);

}  // namespace mpc_controller
