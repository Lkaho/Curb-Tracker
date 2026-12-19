#include "curb_sim/elevation_mapper.h"

#include <cmath>
#include <limits>
#include <sstream>

namespace curb_sim {

namespace {

template <typename T>
std::string describe(const std::string& rule, const T& value) {
  std::ostringstream out;
  out << rule << ", got " << value;
  return out.str();
}

}  // namespace

std::vector<std::string> validate(const ElevationMapperConfig& config) {
  std::vector<std::string> errors;
  if (config.layer.empty()) {
    errors.push_back("layer must not be empty");
  }
  if (!(config.resolution > 0.0)) {
    errors.push_back(describe("resolution must be > 0", config.resolution));
  }
  if (!(config.length_x > 0.0)) {
    errors.push_back(describe("length_x must be > 0", config.length_x));
  }
  if (!(config.length_y > 0.0)) {
    errors.push_back(describe("length_y must be > 0", config.length_y));
  }
  if (config.resolution > 0.0 &&
      (config.length_x < config.resolution || config.length_y < config.resolution)) {
    errors.push_back("length_x and length_y must be >= resolution");
  }
  if (!(config.min_height <= config.max_height)) {
    errors.push_back(describe("min_height must be <= max_height (" +
                                  std::to_string(config.max_height) + ")",
                              config.min_height));
  }
  if (!(config.fusion_weight > 0.0 && config.fusion_weight <= 1.0)) {
    errors.push_back(describe("fusion_weight must be in (0, 1]", config.fusion_weight));
  }
  if (config.hole_fill_passes < 0) {
    errors.push_back(describe("hole_fill_passes must be >= 0", config.hole_fill_passes));
  }
  if (config.hole_fill_min_neighbours < 1 || config.hole_fill_min_neighbours > 8) {
    errors.push_back(
        describe("hole_fill_min_neighbours must be in [1, 8]", config.hole_fill_min_neighbours));
  }
  return errors;
}

ElevationMapper::ElevationMapper(const ElevationMapperConfig& config, const std::string& frame_id)
    : config_(config), map_({config.layer}) {
  map_.setFrameId(frame_id);
  map_.setGeometry(grid_map::Length(config.length_x, config.length_y), config.resolution,
                   grid_map::Position(0.0, 0.0));
  map_.clearAll();
}

void ElevationMapper::moveTo(const grid_map::Position& centre) { map_.move(centre); }

std::size_t ElevationMapper::addScan(const std::vector<Eigen::Vector3f>& points) {
  constexpr float kNaN = std::numeric_limits<float>::quiet_NaN();
  const grid_map::Size size = map_.getSize();
  Eigen::MatrixXf scan_max = Eigen::MatrixXf::Constant(size(0), size(1), kNaN);

  std::size_t used = 0;
  for (const Eigen::Vector3f& point : points) {
    if (!point.allFinite() || point.z() < config_.min_height || point.z() > config_.max_height) {
      continue;
    }
    grid_map::Index index;
    if (!map_.getIndex(grid_map::Position(point.x(), point.y()), index)) {
      continue;
    }
    float& cell = scan_max(index(0), index(1));
    if (std::isnan(cell) || point.z() > cell) {
      cell = point.z();
    }
    ++used;
  }

  grid_map::Matrix& elevation = map_[config_.layer];
  const float weight = static_cast<float>(config_.fusion_weight);
  for (Eigen::Index i = 0; i < elevation.rows(); ++i) {
    for (Eigen::Index j = 0; j < elevation.cols(); ++j) {
      const float measured = scan_max(i, j);
      if (std::isnan(measured)) {
        continue;
      }
      float& cell = elevation(i, j);
      cell = std::isnan(cell) ? measured : (1.0f - weight) * cell + weight * measured;
    }
  }
  return used;
}

grid_map::GridMap ElevationMapper::exportMap() const {
  grid_map::GridMap result = map_;
  result.convertToDefaultStartIndex();
  fillHoles(result[config_.layer], config_.hole_fill_passes, config_.hole_fill_min_neighbours);
  return result;
}

void fillHoles(Eigen::MatrixXf& data, int passes, int min_neighbours) {
  for (int pass = 0; pass < passes; ++pass) {
    const Eigen::MatrixXf source = data;
    bool changed = false;
    for (Eigen::Index i = 0; i < source.rows(); ++i) {
      for (Eigen::Index j = 0; j < source.cols(); ++j) {
        if (!std::isnan(source(i, j))) {
          continue;
        }
        int count = 0;
        float sum = 0.0f;
        for (Eigen::Index di = -1; di <= 1; ++di) {
          for (Eigen::Index dj = -1; dj <= 1; ++dj) {
            const Eigen::Index ni = i + di;
            const Eigen::Index nj = j + dj;
            if ((di == 0 && dj == 0) || ni < 0 || nj < 0 || ni >= source.rows() ||
                nj >= source.cols() || std::isnan(source(ni, nj))) {
              continue;
            }
            sum += source(ni, nj);
            ++count;
          }
        }
        if (count >= min_neighbours) {
          data(i, j) = sum / static_cast<float>(count);
          changed = true;
        }
      }
    }
    if (!changed) {
      return;
    }
  }
}

}  // namespace curb_sim
