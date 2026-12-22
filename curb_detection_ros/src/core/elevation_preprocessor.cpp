#include "curb_detection_ros/core/elevation_preprocessor.h"

#include <algorithm>
#include <cmath>
#include <utility>
#include <vector>

#include <Eigen/LU>

namespace curb_detection {

namespace {

/// Smallest |determinant| of the map x, y of the base-frame plane z = 0 for which
/// cropToBaseGrid() inverts it: cos of the tilt of the plane, so 1e-3 is 89.94 deg.
constexpr double kMinPlaneDeterminant = 1e-3;

}  // namespace

void replaceNaN(Eigen::MatrixXf& elevation, float value) {
  for (int i = 0; i < elevation.rows(); ++i) {
    for (int j = 0; j < elevation.cols(); ++j) {
      if (std::isnan(elevation(i, j))) {
        elevation(i, j) = value;
      }
    }
  }
}

Eigen::MatrixXf transformElevationToBase(const grid_map::GridMap& map,
                                         const Eigen::MatrixXf& elevation,
                                         const Eigen::Matrix4f& T_base_map) {
  Eigen::MatrixXf result = elevation;
  for (int i = 0; i < elevation.rows(); ++i) {
    for (int j = 0; j < elevation.cols(); ++j) {
      grid_map::Position position;
      map.getPosition(grid_map::Index(i, j), position);
      const Eigen::Vector4f point(static_cast<float>(position.x()),
                                  static_cast<float>(position.y()), elevation(i, j), 1.f);
      const Eigen::Vector4f transformed = T_base_map * point;
      result(i, j) = transformed(2);
    }
  }
  return result;
}

void binarizeHeights(Eigen::MatrixXf& elevation, float threshold, float low_value) {
  for (int i = 0; i < elevation.rows(); ++i) {
    for (int j = 0; j < elevation.cols(); ++j) {
      elevation(i, j) = elevation(i, j) >= threshold ? threshold : low_value;
    }
  }
}

void medianFilter(Eigen::MatrixXf& elevation, int kernel_size) {
  // A negative radius would leave the window empty.
  if (kernel_size < 1) {
    return;
  }
  const Eigen::MatrixXf source = elevation;
  const int radius = kernel_size / 2;
  std::vector<float> values;
  for (int i = 0; i < source.rows(); ++i) {
    for (int j = 0; j < source.cols(); ++j) {
      values.clear();
      for (int ki = -radius; ki <= radius; ++ki) {
        for (int kj = -radius; kj <= radius; ++kj) {
          const int ni = i + ki;
          const int nj = j + kj;
          if (ni >= 0 && ni < source.rows() && nj >= 0 && nj < source.cols()) {
            values.push_back(source(ni, nj));
          }
        }
      }
      std::sort(values.begin(), values.end());
      elevation(i, j) = values[values.size() / 2];
    }
  }
}

bool cropToBaseGrid(const grid_map::GridMap& map, const Eigen::MatrixXf& elevation_local,
                    const Eigen::Matrix4f& T_base_map, const CropConfig& crop, CropGrid& grid) {
  const double res = map.getResolution();
  if (!(res > 0.0)) {
    return false;
  }
  const int rows = static_cast<int>((crop.x_up + crop.x_low) / res);
  const int cols = static_cast<int>(crop.y / res);
  if (rows < 0 || cols < 0) {
    return false;
  }
  grid = CropGrid(rows, cols);

  // PartialPivLU is the algorithm Eigen uses for the inverse of a dynamic-size
  // matrix, so the result is bit-identical to the inverse of the node's former
  // Eigen::MatrixX4f transform (the fixed-size 4x4 inverse rounds differently).
  const Eigen::Matrix4f T_map_base = T_base_map.partialPivLu().inverse();
  // Map x, y of the base-frame point (x, y, 0): to_map * (x, y) + a constant.
  const Eigen::Matrix4d T_map_base_d = T_map_base.cast<double>();
  const Eigen::Matrix2d to_map = T_map_base_d.topLeftCorner<2, 2>();
  if (rows > 0 && cols > 0 && !(std::abs(to_map.determinant()) > kMinPlaneDeterminant)) {
    return false;
  }
  const Eigen::Matrix2d from_map = to_map.inverse();
  for (int i = 0; i < rows; ++i) {
    for (int j = 0; j < cols; ++j) {
      // Computed in double and stored as float.
      Eigen::Vector4f local;
      local(0) = static_cast<float>(-(i + 0.5) * res + crop.x_up);
      local(1) = static_cast<float>(-(j + 0.5) * res + crop.y / 2);
      local(2) = 0.f;
      local(3) = 1.f;
      const Eigen::Vector4f world = T_map_base * local;
      grid_map::Index index;
      if (!map.getIndex(grid_map::Position(world(0), world(1)), index)) {
        return false;
      }
      // The offset to the centre of the map cell is computed in double: far from
      // the map origin the float product above has rounding errors of micrometres.
      grid_map::Position centre;
      map.getPosition(index, centre);
      const Eigen::Vector4d sampled = T_map_base_d * local.cast<double>();
      const Eigen::Vector2d offset = from_map * (centre - sampled.head<2>());
      CropCell& cell = grid.at(i, j);
      cell.position = local.head<2>();
      cell.map_cell_centre = (local.head<2>().cast<double>() + offset).cast<float>();
      cell.height = elevation_local(index(0), index(1));
      cell.is_curb = false;
    }
  }
  return true;
}

ElevationPreprocessor::ElevationPreprocessor(PreprocessConfig config) : config_(std::move(config)) {}

ElevationPreprocessor::Status ElevationPreprocessor::process(const grid_map::GridMap& map,
                                                             const Eigen::Matrix4f& T_base_map,
                                                             const Eigen::Vector2d& robot_position,
                                                             Output& output) {
  const Eigen::MatrixXf& elevation = map[config_.elevation_layer];
  output.elevation_local = transformElevationToBase(map, elevation, T_base_map);

  if (!reference_) {
    const int row = config_.curb_reference_row;
    const int col = config_.curb_reference_col;
    if (row < 0 || row >= output.elevation_local.rows() || col < 0 ||
        col >= output.elevation_local.cols()) {
      return Status::kReferenceUnavailable;
    }
    const float curb = output.elevation_local(row, col);
    grid_map::Index robot_index;
    if (!map.getIndex(grid_map::Position(robot_position.x(), robot_position.y()), robot_index)) {
      return Status::kReferenceUnavailable;
    }
    reference_ = HeightReference{curb, output.elevation_local(robot_index(0), robot_index(1))};
  }

  Eigen::MatrixXf work = output.elevation_local;
  // float - double is evaluated in double and then rounded to float.
  binarizeHeights(work, static_cast<float>(reference_->curb - config_.curb_threshold_offset),
                  reference_->ground);
  medianFilter(work, config_.median_kernel_size);
  if (!cropToBaseGrid(map, work, T_base_map, config_.crop, output.crop_grid)) {
    return Status::kCropFailed;
  }
  return Status::kOk;
}

const std::optional<HeightReference>& ElevationPreprocessor::heightReference() const {
  return reference_;
}

const PreprocessConfig& ElevationPreprocessor::config() const { return config_; }

}  // namespace curb_detection
