#include "curb_detection_ros/core/elevation_preprocessor.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <utility>
#include <vector>

#include <Eigen/LU>

namespace curb_detection {

namespace {

/// Smallest |determinant| of the map x, y of the base-frame plane z = 0 for which
/// cropToBaseGrid() inverts it: cos of the tilt of the plane, so 1e-3 is 89.94 deg.
constexpr double kMinPlaneDeterminant = 1e-3;

/// Step that a vehicle can drive over, relative to the diameter of its wheels
/// (Sec. III-B1 of the paper).
constexpr double kMaxStepPerWheelDiameter = 0.3;

/// Half width of the height band of the ground in standard deviations (eq. 5).
constexpr float kGroundBandDeviations = 3.f;

/// Smallest half width of the height band of the ground [m]: 3 times the noise
/// of the cells of a LiDAR elevation map (about 0.01 m).
constexpr float kMinGroundBand = 0.03f;

/// Median of the known heights in column @p col of the nearer half of the rows
/// (row 0 is the far edge); NaN if there is none.
float medianStart(const CropGrid& grid, int col) {
  std::vector<float> heights;
  for (int row = grid.rows() / 2; row < grid.rows(); ++row) {
    const float height = grid.at(row, col).height;
    if (!std::isnan(height)) {
      heights.push_back(height);
    }
  }
  if (heights.empty()) {
    return std::numeric_limits<float>::quiet_NaN();
  }
  const auto middle = heights.begin() + static_cast<std::ptrdiff_t>(heights.size() / 2);
  std::nth_element(heights.begin(), middle, heights.end());
  return *middle;
}

/// Appends the heights of the ground cells of @p row from column @p begin in
/// steps of @p direction. @p start stands for the ground before the first cell.
void collectGround(const CropGrid& grid, int row, int begin, int direction, float start,
                   float max_step, std::vector<float>& ground) {
  double sum = 0.0;
  int count = 0;
  for (int col = begin; col >= 0 && col < grid.cols(); col += direction) {
    const float height = grid.at(row, col).height;
    if (std::isnan(height)) {
      continue;
    }
    const double level = count > 0 ? sum / count : start;
    if (std::abs(height - level) > max_step) {
      return;
    }
    sum += height;
    ++count;
    ground.push_back(height);
  }
}

}  // namespace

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

std::optional<GroundEstimate> estimateGround(const CropGrid& grid, float max_step) {
  if (grid.rows() == 0 || grid.cols() == 0) {
    return std::nullopt;
  }
  const int vehicle_col = grid.cols() / 2;
  float start = medianStart(grid, vehicle_col);
  if (std::isnan(start)) {
    return std::nullopt;
  }
  std::vector<float> ground;
  for (int row = grid.rows() - 1; row >= 0; --row) {
    const float height = grid.at(row, vehicle_col).height;
    if (!std::isnan(height)) {
      if (std::abs(height - start) > max_step) {
        continue;
      }
      start = height;
    }
    collectGround(grid, row, vehicle_col, 1, start, max_step, ground);
    collectGround(grid, row, vehicle_col - 1, -1, start, max_step, ground);
  }
  if (ground.empty()) {
    return std::nullopt;
  }

  const Eigen::Map<const Eigen::ArrayXf> values(ground.data(),
                                                static_cast<Eigen::Index>(ground.size()));
  const Eigen::ArrayXd heights = values.cast<double>();
  const double mean = heights.mean();
  GroundEstimate estimate;
  estimate.height = static_cast<float>(mean);
  estimate.deviation = static_cast<float>(std::sqrt((heights - mean).square().mean()));
  estimate.cells = static_cast<int>(ground.size());
  return estimate;
}

void binarizeHeights(Eigen::MatrixXf& elevation, const GroundEstimate& ground, float max_step) {
  const float band =
      std::min(std::max(kGroundBandDeviations * ground.deviation, kMinGroundBand), max_step);
  const float other = ground.height + max_step;
  for (int i = 0; i < elevation.rows(); ++i) {
    for (int j = 0; j < elevation.cols(); ++j) {
      if (std::isnan(elevation(i, j))) {
        continue;
      }
      const bool is_other = std::abs(elevation(i, j) - ground.height) >= band;
      elevation(i, j) = is_other ? other : ground.height;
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
      std::size_t cells = 0;
      for (int ki = -radius; ki <= radius; ++ki) {
        for (int kj = -radius; kj <= radius; ++kj) {
          const int ni = i + ki;
          const int nj = j + kj;
          if (ni >= 0 && ni < source.rows() && nj >= 0 && nj < source.cols()) {
            ++cells;
            if (!std::isnan(source(ni, nj))) {
              values.push_back(source(ni, nj));
            }
          }
        }
      }
      if (std::isnan(source(i, j)) && 2 * values.size() <= cells) {
        continue;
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
                                                             Output& output) const {
  output.elevation_local = transformElevationToBase(map, map[config_.elevation_layer], T_base_map);
  output.ground.reset();

  CropGrid heights;
  if (!cropToBaseGrid(map, output.elevation_local, T_base_map, config_.crop, heights)) {
    return Status::kCropFailed;
  }
  const auto max_step = static_cast<float>(kMaxStepPerWheelDiameter * config_.wheel_diameter);
  output.ground = estimateGround(heights, max_step);
  if (!output.ground) {
    return Status::kGroundUnavailable;
  }

  // The median filter runs on the map, so that the cells at the edge of the
  // crop window have all their neighbours.
  Eigen::MatrixXf work = output.elevation_local;
  binarizeHeights(work, *output.ground, max_step);
  medianFilter(work, config_.median_kernel_size);
  if (!cropToBaseGrid(map, work, T_base_map, config_.crop, output.crop_grid)) {
    return Status::kCropFailed;
  }
  return Status::kOk;
}

const PreprocessConfig& ElevationPreprocessor::config() const { return config_; }

}  // namespace curb_detection
