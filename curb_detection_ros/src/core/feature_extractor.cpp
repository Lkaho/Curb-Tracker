#include "curb_detection_ros/core/feature_extractor.h"

#include <algorithm>

namespace curb_detection {

namespace {

// Neighbour offsets (row, col) in scan order.
constexpr int kNeighbourCount = 8;
constexpr int kRowOffsets[kNeighbourCount] = {-1, -1, -1, 0, 0, 1, 1, 1};
constexpr int kColOffsets[kNeighbourCount] = {-1, 0, 1, -1, 1, -1, 0, 1};

bool isCurbCell(const CropGrid& grid, int row, int col) {
  const float height = grid.at(row, col).height;
  for (int k = 0; k < kNeighbourCount; ++k) {
    const int r = row + kRowOffsets[k];
    const int c = col + kColOffsets[k];
    if (r < 0 || r >= grid.rows() || c < 0 || c >= grid.cols()) {
      continue;
    }
    const float neighbour = grid.at(r, c).height;
    if (neighbour < height) {
      return true;
    }
    if (neighbour > height) {
      return false;
    }
  }
  return false;
}

}  // namespace

void classifyCurbCells(CropGrid& grid) {
  for (int i = 0; i < grid.rows(); ++i) {
    for (int j = 0; j < grid.cols(); ++j) {
      grid.at(i, j).is_curb = isCurbCell(grid, i, j);
    }
  }
}

std::vector<Eigen::Vector2f> collectCurbPoints(const CropGrid& grid) {
  std::vector<Eigen::Vector2f> points;
  for (const CropCell& cell : grid.cells()) {
    if (cell.is_curb) {
      points.push_back(cell.position);
    }
  }
  return points;
}

void removeFarEdgePoints(std::vector<Eigen::Vector2f>& points, double margin) {
  if (points.empty()) {
    return;
  }
  float x_max = points.front().x();
  for (const Eigen::Vector2f& point : points) {
    x_max = std::max(x_max, point.x());
  }
  const double limit = static_cast<double>(x_max) - margin;
  points.erase(std::remove_if(points.begin(), points.end(),
                              [limit](const Eigen::Vector2f& point) {
                                return static_cast<double>(point.x()) > limit;
                              }),
               points.end());
}

}  // namespace curb_detection
