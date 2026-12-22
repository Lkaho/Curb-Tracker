#include "curb_detection_ros/core/feature_extractor.h"

#include <cstddef>
#include <random>
#include <utility>
#include <vector>

#include <gtest/gtest.h>

namespace {

using curb_detection::cellCentres;
using curb_detection::classifyCurbCells;
using curb_detection::collectCurbPoints;
using curb_detection::CropGrid;
using curb_detection::CurbPoint;
using curb_detection::nearestPointPerRow;
using curb_detection::positions;
using curb_detection::removeFarEdgePoints;

struct Cell {
  float height = 0.f;
  bool is_curb = false;
};

// Verbatim copy of the body of curbDetectionRos::getFeatureScore (cc3ae0d,
// src/curb_detection_ros.cpp:293-322), used as the reference implementation, as a
// free function: the members elevation_map_crop_, crop_map_rows_ and crop_map_cols_
// are parameters, the unused locals sum_of_neighbour_height and cnt are dropped and
// trailing whitespace is removed.
void getFeatureScore(std::vector<std::vector<Cell>>& elevation_map_crop_, int crop_map_rows_,
                     int crop_map_cols_, const int i, const int j)
{
  float centerHeight = elevation_map_crop_[i][j].height;
  int cnt1= 0;
  int dx[] = {-1, -1, -1, 0, 0, 1, 1, 1};
  int dy[] = {-1, 0, 1, -1, 1, -1, 0, 1};

  for (int k = 0; k < 8; ++k)
  {
    int x = i + dx[k];
    int y = j + dy[k];
    if (x >= 0 && x < crop_map_rows_ && y >= 0 && y < crop_map_cols_)
    {
      if (elevation_map_crop_[x][y].height < centerHeight)
      {
        cnt1++;
        if (cnt1 > 0)
        {
          elevation_map_crop_[i][j].is_curb = true;
          break;
        }
      } else if (elevation_map_crop_[x][y].height > centerHeight){
          elevation_map_crop_[i][j].is_curb = false;
          break;
      }
    }
  }
}

/// Grid with the given heights (row-major rows of equal length).
CropGrid makeGrid(const std::vector<std::vector<float>>& heights) {
  const int rows = static_cast<int>(heights.size());
  const int cols = rows > 0 ? static_cast<int>(heights.front().size()) : 0;
  CropGrid grid(rows, cols);
  for (int i = 0; i < rows; ++i) {
    for (int j = 0; j < cols; ++j) {
      grid.at(i, j).height = heights[static_cast<std::size_t>(i)][static_cast<std::size_t>(j)];
    }
  }
  return grid;
}

// ---------------------------------------------------------------------------
// CropGrid
// ---------------------------------------------------------------------------

TEST(CropGrid, RowMajorStorageAndDefaults) {
  const CropGrid empty;
  EXPECT_EQ(empty.rows(), 0);
  EXPECT_EQ(empty.cols(), 0);
  EXPECT_TRUE(empty.cells().empty());

  CropGrid grid(2, 3);
  EXPECT_EQ(grid.rows(), 2);
  EXPECT_EQ(grid.cols(), 3);
  ASSERT_EQ(grid.cells().size(), 6u);
  for (const auto& cell : grid.cells()) {
    EXPECT_EQ(cell.position.x(), 0.f);
    EXPECT_EQ(cell.position.y(), 0.f);
    EXPECT_EQ(cell.map_cell_centre.x(), 0.f);
    EXPECT_EQ(cell.map_cell_centre.y(), 0.f);
    EXPECT_EQ(cell.height, 0.f);
    EXPECT_FALSE(cell.is_curb);
  }
  grid.at(1, 2).height = 5.f;
  grid.at(0, 1).height = 7.f;
  EXPECT_EQ(grid.cells()[5].height, 5.f);
  EXPECT_EQ(grid.cells()[1].height, 7.f);
  const CropGrid& const_grid = grid;
  EXPECT_EQ(const_grid.at(1, 2).height, 5.f);
}

// ---------------------------------------------------------------------------
// classifyCurbCells
// ---------------------------------------------------------------------------

TEST(ClassifyCurbCells, StepEdgeMarksOnlyTheHighSide) {
  // Columns 0-2 high, columns 3-5 low.
  std::vector<std::vector<float>> heights(4, {1.f, 1.f, 1.f, 0.f, 0.f, 0.f});
  CropGrid grid = makeGrid(heights);
  classifyCurbCells(grid);
  for (int i = 0; i < grid.rows(); ++i) {
    for (int j = 0; j < grid.cols(); ++j) {
      EXPECT_EQ(grid.at(i, j).is_curb, j == 2) << "at (" << i << ", " << j << ")";
    }
  }
}

TEST(ClassifyCurbCells, FirstDifferingNeighbourDecides) {
  // Higher neighbour (-1,-1) comes first in the scan order, lower (1,1) later: not curb.
  CropGrid higher_first = makeGrid({{2.f, 1.f, 1.f}, {1.f, 1.f, 1.f}, {1.f, 1.f, 0.f}});
  classifyCurbCells(higher_first);
  EXPECT_FALSE(higher_first.at(1, 1).is_curb);

  // Lower neighbour first, higher later: curb.
  CropGrid lower_first = makeGrid({{0.f, 1.f, 1.f}, {1.f, 1.f, 1.f}, {1.f, 1.f, 2.f}});
  classifyCurbCells(lower_first);
  EXPECT_TRUE(lower_first.at(1, 1).is_curb);

  // Equal neighbours are skipped: (0,-1) equal, (0,1) lower decides before (1,0) higher.
  CropGrid equal_skipped = makeGrid({{1.f, 1.f, 1.f}, {1.f, 1.f, 0.f}, {1.f, 2.f, 1.f}});
  classifyCurbCells(equal_skipped);
  EXPECT_TRUE(equal_skipped.at(1, 1).is_curb);
}

TEST(ClassifyCurbCells, AllNeighboursEqualIsNotCurb) {
  CropGrid grid = makeGrid({{0.5f, 0.5f, 0.5f}, {0.5f, 0.5f, 0.5f}, {0.5f, 0.5f, 0.5f}});
  classifyCurbCells(grid);
  for (const auto& cell : grid.cells()) {
    EXPECT_FALSE(cell.is_curb);
  }
  CropGrid single = makeGrid({{3.f}});
  classifyCurbCells(single);
  EXPECT_FALSE(single.at(0, 0).is_curb);
}

TEST(ClassifyCurbCells, ResetsStaleFlags) {
  CropGrid grid = makeGrid({{0.5f, 0.5f, 0.5f}, {0.5f, 0.5f, 0.5f}, {0.5f, 0.5f, 0.5f}});
  for (int i = 0; i < grid.rows(); ++i) {
    for (int j = 0; j < grid.cols(); ++j) {
      grid.at(i, j).is_curb = true;
    }
  }
  classifyCurbCells(grid);
  for (const auto& cell : grid.cells()) {
    EXPECT_FALSE(cell.is_curb);
  }

  // A low cell next to a high one was flagged before: the flag is cleared.
  CropGrid step = makeGrid({{1.f, 0.f}});
  step.at(0, 1).is_curb = true;
  classifyCurbCells(step);
  EXPECT_TRUE(step.at(0, 0).is_curb);
  EXPECT_FALSE(step.at(0, 1).is_curb);
}

TEST(ClassifyCurbCells, EmptyGridIsNoOp) {
  CropGrid grid;
  classifyCurbCells(grid);
  EXPECT_TRUE(grid.cells().empty());
  CropGrid no_rows(0, 5);
  classifyCurbCells(no_rows);
  EXPECT_TRUE(no_rows.cells().empty());
}

TEST(ClassifyCurbCells, MatchesOriginalImplementationOnRandomGrids) {
  const std::vector<std::pair<int, int>> sizes = {{1, 1}, {1, 9}, {9, 1}, {2, 2},
                                                  {3, 4}, {9, 13}, {20, 17}};
  const std::vector<std::vector<float>> level_sets = {{0.f, 0.05f}, {-0.02f, 0.05f, 0.15f}};
  std::mt19937 rng(2024);
  std::bernoulli_distribution stale(0.5);
  for (const auto& levels : level_sets) {
    std::uniform_int_distribution<std::size_t> pick(0, levels.size() - 1);
    for (const auto& size : sizes) {
      for (int repeat = 0; repeat < 20; ++repeat) {
        SCOPED_TRACE(::testing::Message() << levels.size() << " levels, " << size.first << "x"
                                          << size.second << ", repeat " << repeat);
        const int rows = size.first;
        const int cols = size.second;
        // Reference cells start with is_curb = false, as cropElevationMap() left them.
        std::vector<std::vector<Cell>> reference(static_cast<std::size_t>(rows),
                                                 std::vector<Cell>(static_cast<std::size_t>(cols)));
        CropGrid grid(rows, cols);
        for (int i = 0; i < rows; ++i) {
          for (int j = 0; j < cols; ++j) {
            const float height = levels[pick(rng)];
            reference[static_cast<std::size_t>(i)][static_cast<std::size_t>(j)].height = height;
            grid.at(i, j).height = height;
            grid.at(i, j).is_curb = stale(rng);
          }
        }
        for (int i = 0; i < rows; ++i) {
          for (int j = 0; j < cols; ++j) {
            getFeatureScore(reference, rows, cols, i, j);
          }
        }
        classifyCurbCells(grid);
        for (int i = 0; i < rows; ++i) {
          for (int j = 0; j < cols; ++j) {
            EXPECT_EQ(grid.at(i, j).is_curb,
                      reference[static_cast<std::size_t>(i)][static_cast<std::size_t>(j)].is_curb)
                << "at (" << i << ", " << j << ")";
          }
        }
      }
    }
  }
}

// ---------------------------------------------------------------------------
// collectCurbPoints
// ---------------------------------------------------------------------------

/// The map cell centre that the tests give the crop cell at @p position.
Eigen::Vector2f centreOf(const Eigen::Vector2f& position) {
  return position + Eigen::Vector2f(0.25f, -0.125f);
}

TEST(CollectCurbPoints, ReturnsCurbCellsInRowMajorOrder) {
  CropGrid grid(3, 4);
  for (int i = 0; i < grid.rows(); ++i) {
    for (int j = 0; j < grid.cols(); ++j) {
      grid.at(i, j).position = Eigen::Vector2f(static_cast<float>(10 * i + j), static_cast<float>(-j));
      grid.at(i, j).map_cell_centre = centreOf(grid.at(i, j).position);
    }
  }
  grid.at(2, 0).is_curb = true;
  grid.at(0, 3).is_curb = true;
  grid.at(1, 1).is_curb = true;
  grid.at(0, 1).is_curb = true;

  const std::vector<CurbPoint> points = collectCurbPoints(grid);
  const std::vector<Eigen::Vector2f> expected = {
      Eigen::Vector2f(1.f, -1.f), Eigen::Vector2f(3.f, -3.f), Eigen::Vector2f(11.f, -1.f),
      Eigen::Vector2f(20.f, 0.f)};
  ASSERT_EQ(points.size(), expected.size());
  for (std::size_t k = 0; k < expected.size(); ++k) {
    EXPECT_EQ(points[k].cell, expected[k]) << "at " << k;
    EXPECT_EQ(points[k].position, centreOf(expected[k])) << "at " << k;
  }
}

TEST(CollectCurbPoints, NoCurbCellsGivesEmptyVector) {
  EXPECT_TRUE(collectCurbPoints(CropGrid(3, 3)).empty());
  EXPECT_TRUE(collectCurbPoints(CropGrid()).empty());
}

// ---------------------------------------------------------------------------
// removeFarEdgePoints
// ---------------------------------------------------------------------------

/// Curb points with the given crop cell centres and the map cell centres of centreOf().
std::vector<CurbPoint> makePoints(const std::vector<Eigen::Vector2f>& cells) {
  std::vector<CurbPoint> points;
  for (const Eigen::Vector2f& cell : cells) {
    points.push_back({cell, centreOf(cell)});
  }
  return points;
}

/// Expects the points of makePoints(@p cells), in that order.
void expectPoints(const std::vector<CurbPoint>& points, const std::vector<Eigen::Vector2f>& cells) {
  ASSERT_EQ(points.size(), cells.size());
  for (std::size_t k = 0; k < cells.size(); ++k) {
    EXPECT_EQ(points[k].cell, cells[k]) << "at " << k;
    EXPECT_EQ(points[k].position, centreOf(cells[k])) << "at " << k;
  }
}

TEST(RemoveFarEdgePoints, EmptyInputIsNoOp) {
  std::vector<CurbPoint> points;
  removeFarEdgePoints(points, 0.8);
  EXPECT_TRUE(points.empty());
}

TEST(RemoveFarEdgePoints, KeepsTheBoundaryAndTheOrder) {
  // x_max = 2.0f, margin 0.5: the limit is exactly 1.5.
  std::vector<CurbPoint> points = makePoints(
      {Eigen::Vector2f(0.f, 0.f), Eigen::Vector2f(1.5000001f, 1.f), Eigen::Vector2f(1.5f, 2.f),
       Eigen::Vector2f(2.0f, 3.f), Eigen::Vector2f(-1.f, 4.f), Eigen::Vector2f(1.9f, 5.f),
       Eigen::Vector2f(1.4f, 6.f)});
  removeFarEdgePoints(points, 0.5);
  expectPoints(points, {Eigen::Vector2f(0.f, 0.f), Eigen::Vector2f(1.5f, 2.f),
                        Eigen::Vector2f(-1.f, 4.f), Eigen::Vector2f(1.4f, 6.f)});
}

TEST(RemoveFarEdgePoints, ComparesInDouble) {
  // double(1.2f) = 1.2000000476... > 2.0 - 0.8 = 1.19999999999999996: removed
  // (a float comparison 1.2f > 2.0f - 0.8f would keep it).
  std::vector<CurbPoint> points = makePoints(
      {Eigen::Vector2f(2.0f, 0.f), Eigen::Vector2f(1.2f, 1.f), Eigen::Vector2f(1.1f, 2.f)});
  removeFarEdgePoints(points, 0.8);
  expectPoints(points, {Eigen::Vector2f(1.1f, 2.f)});
}

TEST(RemoveFarEdgePoints, ZeroMarginKeepsEverything) {
  std::vector<CurbPoint> points = makePoints(
      {Eigen::Vector2f(2.0f, 0.f), Eigen::Vector2f(2.0f, 1.f), Eigen::Vector2f(1.0f, 2.f)});
  removeFarEdgePoints(points, 0.0);
  EXPECT_EQ(points.size(), 3u);
}

// The band is a number of rows of the crop grid, whatever map cells lie under them.
TEST(RemoveFarEdgePoints, GoesByTheCropCellNotByTheMapCell) {
  std::vector<CurbPoint> points = {
      {Eigen::Vector2f(2.0f, 0.f), Eigen::Vector2f(0.f, 0.f)},
      {Eigen::Vector2f(1.0f, 0.f), Eigen::Vector2f(5.f, 0.f)},
      {Eigen::Vector2f(1.6f, 0.f), Eigen::Vector2f(-5.f, 0.f)}};
  removeFarEdgePoints(points, 0.5);
  ASSERT_EQ(points.size(), 1u);
  EXPECT_EQ(points[0].cell, Eigen::Vector2f(1.0f, 0.f));
  EXPECT_EQ(points[0].position, Eigen::Vector2f(5.f, 0.f));
}

// ---------------------------------------------------------------------------
// nearestPointPerRow
// ---------------------------------------------------------------------------

TEST(NearestPointPerRow, KeepsTheEdgeOnTheSideOfTheVehicle) {
  // Curb on the left: near edge at y = 0.8, far edge at y = 1.1, unordered.
  const std::vector<CurbPoint> left = makePoints(
      {Eigen::Vector2f(2.f, 1.1f), Eigen::Vector2f(1.f, 0.8f), Eigen::Vector2f(2.f, 0.8f),
       Eigen::Vector2f(1.f, 1.1f), Eigen::Vector2f(3.f, 0.9f)});
  const std::vector<CurbPoint> nearest = nearestPointPerRow(left);
  ASSERT_EQ(nearest.size(), 3u);
  EXPECT_EQ(nearest[0].cell, Eigen::Vector2f(1.f, 0.8f));
  EXPECT_EQ(nearest[1].cell, Eigen::Vector2f(2.f, 0.8f));
  EXPECT_EQ(nearest[2].cell, Eigen::Vector2f(3.f, 0.9f));
  // The point keeps its map cell.
  EXPECT_EQ(nearest[0].position, centreOf(Eigen::Vector2f(1.f, 0.8f)));

  const std::vector<CurbPoint> right = makePoints(
      {Eigen::Vector2f(1.f, -1.1f), Eigen::Vector2f(1.f, -0.8f), Eigen::Vector2f(2.f, -0.9f)});
  const std::vector<CurbPoint> nearest_right = nearestPointPerRow(right);
  ASSERT_EQ(nearest_right.size(), 2u);
  EXPECT_EQ(nearest_right[0].cell, Eigen::Vector2f(1.f, -0.8f));
  EXPECT_EQ(nearest_right[1].cell, Eigen::Vector2f(2.f, -0.9f));
}

// The side comes from the rearmost row: a curb on the left that crosses the
// heading of the vehicle in a bend is still seen from the right.
TEST(NearestPointPerRow, CurbThatCrossesTheHeadingKeepsItsSide) {
  const std::vector<CurbPoint> points = makePoints(
      {Eigen::Vector2f(3.f, -0.5f), Eigen::Vector2f(3.f, -0.2f), Eigen::Vector2f(2.f, 0.3f),
       Eigen::Vector2f(1.f, 0.9f), Eigen::Vector2f(1.f, 0.7f)});
  const std::vector<CurbPoint> nearest = nearestPointPerRow(points);
  ASSERT_EQ(nearest.size(), 3u);
  EXPECT_EQ(nearest[0].cell, Eigen::Vector2f(1.f, 0.7f));
  EXPECT_EQ(nearest[1].cell, Eigen::Vector2f(2.f, 0.3f));
  EXPECT_EQ(nearest[2].cell, Eigen::Vector2f(3.f, -0.5f));
}

TEST(NearestPointPerRow, NoPointsGiveNoPoints) { EXPECT_TRUE(nearestPointPerRow({}).empty()); }

// ---------------------------------------------------------------------------
// cellCentres, positions
// ---------------------------------------------------------------------------

TEST(CurbPointVectors, SplitThePointsInOrder) {
  const std::vector<Eigen::Vector2f> cells = {Eigen::Vector2f(1.f, 2.f), Eigen::Vector2f(-3.f, 4.f),
                                              Eigen::Vector2f(5.f, -6.f)};
  const std::vector<CurbPoint> points = makePoints(cells);
  const std::vector<Eigen::Vector2f> split_cells = cellCentres(points);
  const std::vector<Eigen::Vector2f> split_positions = positions(points);
  ASSERT_EQ(split_cells.size(), cells.size());
  ASSERT_EQ(split_positions.size(), cells.size());
  for (std::size_t k = 0; k < cells.size(); ++k) {
    EXPECT_EQ(split_cells[k], cells[k]) << "at " << k;
    EXPECT_EQ(split_positions[k], centreOf(cells[k])) << "at " << k;
  }
  EXPECT_TRUE(cellCentres({}).empty());
  EXPECT_TRUE(positions({}).empty());
}

}  // namespace
