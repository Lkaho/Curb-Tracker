#include "curb_detection_ros/core/feature_extractor.h"

#include <algorithm>
#include <cmath>
#include <map>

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
    // Both comparisons are false if one of the heights is unknown (NaN).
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

std::vector<CurbPoint> nearestPointPerRow(const std::vector<CurbPoint>& points) {
  if (points.empty()) {
    return {};
  }
  const auto rearmost = std::min_element(
      points.begin(), points.end(), [](const CurbPoint& a, const CurbPoint& b) {
        if (a.cell.x() != b.cell.x()) {
          return a.cell.x() < b.cell.x();
        }
        return std::abs(a.cell.y()) < std::abs(b.cell.y());
      });
  const float side = rearmost->cell.y() >= 0.f ? 1.f : -1.f;
  // The cells of a row have the same x, bit for bit (cropToBaseGrid()).
  std::map<float, CurbPoint> rows;
  for (const CurbPoint& point : points) {
    const auto [row, inserted] = rows.emplace(point.cell.x(), point);
    if (!inserted && side * point.cell.y() < side * row->second.cell.y()) {
      row->second = point;
    }
  }
  std::vector<CurbPoint> nearest;
  nearest.reserve(rows.size());
  for (const auto& row : rows) {
    nearest.push_back(row.second);
  }
  return nearest;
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
