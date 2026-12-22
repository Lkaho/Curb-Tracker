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

std::vector<CurbPoint> collectCurbPoints(const CropGrid& grid) {
  std::vector<CurbPoint> points;
  for (const CropCell& cell : grid.cells()) {
    if (cell.is_curb) {
      points.push_back({cell.position, cell.map_cell_centre});
    }
  }
  return points;
}

void removeFarEdgePoints(std::vector<CurbPoint>& points, double margin) {
  if (points.empty()) {
    return;
  }
  float x_max = points.front().cell.x();
  for (const CurbPoint& point : points) {
    x_max = std::max(x_max, point.cell.x());
  }
  const double limit = static_cast<double>(x_max) - margin;
  points.erase(std::remove_if(points.begin(), points.end(),
                              [limit](const CurbPoint& point) {
                                return static_cast<double>(point.cell.x()) > limit;
                              }),
               points.end());
}

std::vector<Eigen::Vector2f> cellCentres(const std::vector<CurbPoint>& points) {
  std::vector<Eigen::Vector2f> cells;
  cells.reserve(points.size());
  for (const CurbPoint& point : points) {
    cells.push_back(point.cell);
  }
  return cells;
}

std::vector<Eigen::Vector2f> positions(const std::vector<CurbPoint>& points) {
  std::vector<Eigen::Vector2f> result;
  result.reserve(points.size());
  for (const CurbPoint& point : points) {
    result.push_back(point.position);
  }
  return result;
}

}  // namespace curb_detection
