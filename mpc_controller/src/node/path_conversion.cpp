#include "mpc_controller/node/path_conversion.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <utility>

#include <sensor_msgs/msg/point_field.hpp>

namespace mpc_controller {

namespace {

// Checks the first field called name and returns its byte offset within a
// point, or sets error.
//
// sensor_msgs::PointCloud2ConstIterator is deliberately not used: it ignores
// row_step (padded rows would be misread) and calls data.front() on empty data.
bool findScalarFloatField(const sensor_msgs::msg::PointCloud2& msg, const std::string& name,
                          std::uint64_t* offset, std::string* error) {
  const auto field = std::find_if(
      msg.fields.begin(), msg.fields.end(),
      [&name](const sensor_msgs::msg::PointField& f) { return f.name == name; });
  if (field == msg.fields.end()) {
    *error = "missing field '" + name + "'";
    return false;
  }
  if (field->datatype != sensor_msgs::msg::PointField::FLOAT32) {
    *error = "field '" + name + "' has datatype " +
             std::to_string(static_cast<unsigned>(field->datatype)) + ", expected FLOAT32 (" +
             std::to_string(static_cast<unsigned>(sensor_msgs::msg::PointField::FLOAT32)) + ")";
    return false;
  }
  // PCL accepts count 0 for scalar fields as well.
  if (field->count > 1) {
    *error = "field '" + name + "' has count " + std::to_string(field->count) +
             ", expected 0 or 1";
    return false;
  }
  if (static_cast<std::uint64_t>(field->offset) + sizeof(float) > msg.point_step) {
    *error = "field '" + name + "' at offset " + std::to_string(field->offset) +
             " does not fit in point_step " + std::to_string(msg.point_step);
    return false;
  }
  *offset = field->offset;
  return true;
}

PathParseResult rejected(std::string error) {
  PathParseResult result;
  result.error = std::move(error);
  return result;
}

}  // namespace

PathParseResult pathFromCloud(const sensor_msgs::msg::PointCloud2& msg) {
  // All size and offset arithmetic in 64 bits: the products of two uint32
  // message fields cannot overflow.
  const std::uint64_t width = msg.width;
  const std::uint64_t height = msg.height;
  const std::uint64_t point_step = msg.point_step;
  const std::uint64_t row_step = msg.row_step;
  if (width * height == 0) {
    return rejected(kEmptyCloudError);
  }

  std::uint64_t x_offset = 0;
  std::uint64_t y_offset = 0;
  std::string error;
  if (!findScalarFloatField(msg, "x", &x_offset, &error) ||
      !findScalarFloatField(msg, "y", &y_offset, &error)) {
    return rejected(error);
  }

  if (row_step < width * point_step) {
    return rejected("row_step " + std::to_string(row_step) +
                    " is smaller than width * point_step = " + std::to_string(width * point_step));
  }
  if (msg.data.size() < height * row_step) {
    return rejected("truncated data: " + std::to_string(msg.data.size()) +
                    " bytes, expected at least " + std::to_string(height * row_step));
  }

  // With the checks above, base + offset + sizeof(float) <= height * row_step
  // <= data.size() for every point.
  std::vector<double> x;
  std::vector<double> y;
  x.reserve(width * height);
  y.reserve(width * height);
  for (std::uint64_t r = 0; r < height; ++r) {
    for (std::uint64_t c = 0; c < width; ++c) {
      const std::uint64_t base = r * row_step + c * point_step;
      float px = 0.0F;
      float py = 0.0F;
      std::memcpy(&px, &msg.data[base + x_offset], sizeof(float));
      std::memcpy(&py, &msg.data[base + y_offset], sizeof(float));
      if (!std::isfinite(px) || !std::isfinite(py)) {
        return rejected("non-finite point at index " + std::to_string(r * width + c));
      }
      x.push_back(static_cast<double>(px));
      y.push_back(static_cast<double>(py));
    }
  }

  PathParseResult result;
  result.ok = true;
  result.x = std::move(x);
  result.y = std::move(y);
  return result;
}

std::string stripLeadingSlashes(const std::string& frame_id) {
  const std::string::size_type first = frame_id.find_first_not_of('/');
  return first == std::string::npos ? std::string() : frame_id.substr(first);
}

}  // namespace mpc_controller
