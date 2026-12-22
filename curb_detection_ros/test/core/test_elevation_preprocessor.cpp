#include "curb_detection_ros/core/elevation_preprocessor.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <optional>
#include <random>
#include <string>
#include <utility>
#include <vector>

#include <Eigen/Geometry>
#include <Eigen/LU>
#include <gtest/gtest.h>

namespace {

using curb_detection::binarizeHeights;
using curb_detection::CropConfig;
using curb_detection::CropGrid;
using curb_detection::cropToBaseGrid;
using curb_detection::ElevationPreprocessor;
using curb_detection::estimateGround;
using curb_detection::GroundEstimate;
using curb_detection::medianFilter;
using curb_detection::PreprocessConfig;
using curb_detection::transformElevationToBase;
using Status = curb_detection::ElevationPreprocessor::Status;

constexpr float kNaN = std::numeric_limits<float>::quiet_NaN();

// Verbatim copy of the original median filter (cc3ae0d, include/cv_operation.hpp,
// member of class cv_operation), used as the reference implementation.
void medianFilterElevationMap(Eigen::MatrixXf& matrix, int kernelSize) {
    Eigen::MatrixXf filteredMatrix = matrix;

    int kernelRadius = kernelSize / 2;
    for (int i = 0; i < matrix.rows(); ++i) {
        for (int j = 0; j < matrix.cols(); ++j) {
            std::vector<float> values;
            for (int ki = -kernelRadius; ki <= kernelRadius; ++ki) {
                for (int kj = -kernelRadius; kj <= kernelRadius; ++kj) {
                    int ni = i + ki;
                    int nj = j + kj;
                    if (ni >= 0 && ni < matrix.rows() && nj >= 0 && nj < matrix.cols()) {
                        values.push_back(matrix(ni, nj));
                    }
                }
            }
            std::sort(values.begin(), values.end());
            filteredMatrix(i, j) = values[values.size() / 2];
        }
    }
    matrix = filteredMatrix;
}

/// Map with one "elevation" layer set to @p value; index (0, 0) is the +x/+y corner.
grid_map::GridMap makeMap(double length_x, double length_y, double resolution, float value) {
  grid_map::GridMap map({"elevation"});
  map.setGeometry(grid_map::Length(length_x, length_y), resolution, grid_map::Position(0.0, 0.0));
  map["elevation"].setConstant(value);
  return map;
}

/// 10 m x 10 m map (100 x 100 cells, resolution 0.1) centred at the origin.
grid_map::GridMap makeMap(float value = 0.f) { return makeMap(10.0, 10.0, 0.1, value); }

/// Map whose cell (i, j) holds 1000 * i + j (exact in float).
grid_map::GridMap makeIndexedMap() {
  grid_map::GridMap map = makeMap();
  Eigen::MatrixXf& elevation = map["elevation"];
  for (int i = 0; i < elevation.rows(); ++i) {
    for (int j = 0; j < elevation.cols(); ++j) {
      elevation(i, j) = static_cast<float>(1000 * i + j);
    }
  }
  return map;
}

Eigen::Matrix4f translation(float x, float y, float z) {
  Eigen::Matrix4f T = Eigen::Matrix4f::Identity();
  T(0, 3) = x;
  T(1, 3) = y;
  T(2, 3) = z;
  return T;
}

Eigen::MatrixXf randomMatrix(int rows, int cols, bool discrete, std::mt19937& rng) {
  std::uniform_int_distribution<int> level(0, 3);
  std::uniform_real_distribution<float> value(-1.f, 1.f);
  Eigen::MatrixXf matrix(rows, cols);
  for (int i = 0; i < rows; ++i) {
    for (int j = 0; j < cols; ++j) {
      matrix(i, j) = discrete ? 0.25f * static_cast<float>(level(rng)) : value(rng);
    }
  }
  return matrix;
}

void expectMatrixEq(const Eigen::MatrixXf& actual, const Eigen::MatrixXf& expected) {
  ASSERT_EQ(actual.rows(), expected.rows());
  ASSERT_EQ(actual.cols(), expected.cols());
  for (int i = 0; i < expected.rows(); ++i) {
    for (int j = 0; j < expected.cols(); ++j) {
      if (std::isnan(expected(i, j))) {
        EXPECT_TRUE(std::isnan(actual(i, j))) << "at (" << i << ", " << j << ")";
        continue;
      }
      EXPECT_EQ(actual(i, j), expected(i, j)) << "at (" << i << ", " << j << ")";
    }
  }
}

TEST(MapHelper, IndexZeroIsThePositiveCorner) {
  const grid_map::GridMap map = makeMap();
  EXPECT_EQ(map.getSize()(0), 100);
  EXPECT_EQ(map.getSize()(1), 100);
  grid_map::Position position;
  ASSERT_TRUE(map.getPosition(grid_map::Index(0, 0), position));
  EXPECT_NEAR(position.x(), 4.95, 1e-9);
  EXPECT_NEAR(position.y(), 4.95, 1e-9);
}

// ---------------------------------------------------------------------------
// transformElevationToBase
// ---------------------------------------------------------------------------

TEST(TransformElevationToBase, IdentityKeepsHeights) {
  const grid_map::GridMap map = makeIndexedMap();
  const Eigen::MatrixXf& elevation = map["elevation"];
  const Eigen::MatrixXf result =
      transformElevationToBase(map, elevation, Eigen::Matrix4f::Identity());
  expectMatrixEq(result, elevation);
}

TEST(TransformElevationToBase, UnknownHeightStaysUnknown) {
  grid_map::GridMap map = makeMap(0.1f);
  map["elevation"](3, 4) = kNaN;
  const Eigen::MatrixXf result =
      transformElevationToBase(map, map["elevation"], translation(0.f, 0.f, 0.5f));
  EXPECT_TRUE(std::isnan(result(3, 4)));
  EXPECT_FLOAT_EQ(result(3, 5), 0.6f);
}

TEST(TransformElevationToBase, ZTranslationAddsOffset) {
  grid_map::GridMap map = makeMap();
  std::mt19937 rng(3);
  map["elevation"] = randomMatrix(100, 100, false, rng);
  const Eigen::MatrixXf& elevation = map["elevation"];
  const Eigen::MatrixXf result = transformElevationToBase(map, elevation, translation(0.f, 0.f, 0.25f));
  ASSERT_EQ(result.rows(), 100);
  ASSERT_EQ(result.cols(), 100);
  for (int i = 0; i < 100; ++i) {
    for (int j = 0; j < 100; ++j) {
      EXPECT_FLOAT_EQ(result(i, j), elevation(i, j) + 0.25f);
    }
  }
}

TEST(TransformElevationToBase, XYTranslationKeepsHeights) {
  grid_map::GridMap map = makeMap();
  std::mt19937 rng(4);
  map["elevation"] = randomMatrix(100, 100, false, rng);
  const Eigen::MatrixXf& elevation = map["elevation"];
  const Eigen::MatrixXf result = transformElevationToBase(map, elevation, translation(1.7f, -0.6f, 0.f));
  for (int i = 0; i < 100; ++i) {
    for (int j = 0; j < 100; ++j) {
      EXPECT_FLOAT_EQ(result(i, j), elevation(i, j));
    }
  }
}

TEST(TransformElevationToBase, PitchMixesXIntoHeight) {
  grid_map::GridMap map = makeMap(0.2f);
  const double angle = 0.1;
  // Rotation about y: z' = -sin(angle) * x + cos(angle) * z.
  Eigen::Matrix4f T = Eigen::Matrix4f::Identity();
  T(0, 0) = static_cast<float>(std::cos(angle));
  T(0, 2) = static_cast<float>(std::sin(angle));
  T(2, 0) = static_cast<float>(-std::sin(angle));
  T(2, 2) = static_cast<float>(std::cos(angle));
  const Eigen::MatrixXf result = transformElevationToBase(map, map["elevation"], T);
  // Cell (0, 0) is at x = 4.95, cell (99, 0) at x = -4.95.
  EXPECT_NEAR(result(0, 0), -std::sin(angle) * 4.95 + std::cos(angle) * 0.2, 1e-5);
  EXPECT_NEAR(result(99, 0), std::sin(angle) * 4.95 + std::cos(angle) * 0.2, 1e-5);
  // y does not enter the height.
  EXPECT_FLOAT_EQ(result(0, 0), result(0, 99));
}

// ---------------------------------------------------------------------------
// binarizeHeights
// ---------------------------------------------------------------------------

/// Estimate with a deviation; the number of cells is not used by binarizeHeights().
GroundEstimate makeGround(float height, float deviation) {
  GroundEstimate ground;
  ground.height = height;
  ground.deviation = deviation;
  ground.cells = 100;
  return ground;
}

TEST(BinarizeHeights, CellsOutsideThreeDeviationsAreNotGround) {
  // The band is 1.0 +- 0.06; lower cells (a drop) are no ground either.
  Eigen::MatrixXf elevation(1, 6);
  elevation << 1.f, 1.05f, 0.95f, 1.07f, 0.93f, kNaN;
  binarizeHeights(elevation, makeGround(1.f, 0.02f), 0.1f);
  Eigen::MatrixXf expected(1, 6);
  expected << 1.f, 1.f, 1.f, 1.1f, 1.1f, kNaN;
  expectMatrixEq(elevation, expected);
}

TEST(BinarizeHeights, BandOfAFlatRoadIsThreeCentimetres) {
  // Without the lower limit the noise of a flat road would be an obstacle.
  Eigen::MatrixXf elevation(1, 4);
  elevation << 0.025f, -0.025f, 0.035f, -0.035f;
  binarizeHeights(elevation, makeGround(0.f, 0.f), 0.1f);
  Eigen::MatrixXf expected(1, 4);
  expected << 0.f, 0.f, 0.1f, 0.1f;
  expectMatrixEq(elevation, expected);
}

TEST(BinarizeHeights, BandIsNeverWiderThanTheLargestStep) {
  // 3 deviations are 0.3 m, more than the curb is high.
  Eigen::MatrixXf elevation(1, 2);
  elevation << 0.09f, 0.15f;
  binarizeHeights(elevation, makeGround(0.f, 0.1f), 0.1f);
  Eigen::MatrixXf expected(1, 2);
  expected << 0.f, 0.1f;
  expectMatrixEq(elevation, expected);
}

// ---------------------------------------------------------------------------
// estimateGround
// ---------------------------------------------------------------------------

/// Grid of the given heights; row 0 is the far edge, column 0 the left edge.
CropGrid makeGrid(const Eigen::MatrixXf& heights) {
  CropGrid grid(static_cast<int>(heights.rows()), static_cast<int>(heights.cols()));
  for (int i = 0; i < grid.rows(); ++i) {
    for (int j = 0; j < grid.cols(); ++j) {
      grid.at(i, j).height = heights(i, j);
    }
  }
  return grid;
}

constexpr float kMaxStep = 0.1f;

TEST(EstimateGround, MeanAndDeviationOfAFlatRoad) {
  // Half of the cells 1 cm above, half 1 cm below the mean.
  Eigen::MatrixXf heights(4, 6);
  for (int i = 0; i < heights.rows(); ++i) {
    for (int j = 0; j < heights.cols(); ++j) {
      heights(i, j) = (i + j) % 2 == 0 ? 0.21f : 0.19f;
    }
  }
  const std::optional<GroundEstimate> ground = estimateGround(makeGrid(heights), kMaxStep);
  ASSERT_TRUE(ground.has_value());
  EXPECT_NEAR(ground->height, 0.2, 1e-6);
  EXPECT_NEAR(ground->deviation, 0.01, 1e-6);
  EXPECT_EQ(ground->cells, 24);
}

TEST(EstimateGround, CellsBehindTheFirstStepOfARowAreNotGround) {
  // Column 4 is the vehicle. Row 0: curb in column 1, a cell at road height
  // behind it. Row 1: an obstacle in column 6 as well. Row 2: a drop in column 3.
  Eigen::MatrixXf heights(3, 8);
  heights << 0.f, 0.15f, 0.f, 0.f, 0.f, 0.f, 0.f, 0.f,
             0.f, 0.15f, 0.f, 0.f, 0.f, 0.f, 0.3f, 0.f,
             0.f, 0.f, 0.f, -0.2f, 0.f, 0.f, 0.f, 0.f;
  const std::optional<GroundEstimate> ground = estimateGround(makeGrid(heights), kMaxStep);
  ASSERT_TRUE(ground.has_value());
  EXPECT_EQ(ground->height, 0.f);
  EXPECT_EQ(ground->deviation, 0.f);
  EXPECT_EQ(ground->cells, 6 + 4 + 4);
}

TEST(EstimateGround, SlopeAcrossTheRoadIsGround) {
  // 5 % over 30 cells of 0.1 m: 0.15 m between the sides, more than kMaxStep,
  // and a curb of 0.15 m on the higher side.
  Eigen::MatrixXf heights(5, 30);
  for (int i = 0; i < heights.rows(); ++i) {
    for (int j = 0; j < heights.cols(); ++j) {
      heights(i, j) = -0.005f * static_cast<float>(j) + (j < 4 ? 0.15f : 0.f);
    }
  }
  const std::optional<GroundEstimate> ground = estimateGround(makeGrid(heights), kMaxStep);
  ASSERT_TRUE(ground.has_value());
  EXPECT_EQ(ground->cells, 5 * 26);
}

TEST(EstimateGround, UnknownCellsAreSkipped) {
  // Row 1 starts at an unknown cell and uses the start of row 2.
  Eigen::MatrixXf heights(3, 5);
  heights << 0.2f, 0.f, kNaN, 0.f, 0.f,
             0.2f, kNaN, kNaN, 0.f, kNaN,
             0.2f, 0.f, 0.f, 0.f, 0.f;
  const std::optional<GroundEstimate> ground = estimateGround(makeGrid(heights), kMaxStep);
  ASSERT_TRUE(ground.has_value());
  EXPECT_EQ(ground->height, 0.f);
  EXPECT_EQ(ground->cells, 3 + 1 + 4);
}

TEST(EstimateGround, RowsWhoseStartIsCoveredAreLeftOut) {
  // An object covers the column of the vehicle (2) in the nearest row and in
  // row 1; the curb crosses it in row 0.
  Eigen::MatrixXf heights(6, 4);
  heights.setZero();
  heights.row(0).setConstant(0.15f);
  heights(1, 2) = 0.4f;
  heights(5, 2) = 0.4f;
  const std::optional<GroundEstimate> ground = estimateGround(makeGrid(heights), kMaxStep);
  ASSERT_TRUE(ground.has_value());
  EXPECT_EQ(ground->height, 0.f);
  EXPECT_EQ(ground->cells, 3 * 4);
}

TEST(EstimateGround, UnknownColumnOfTheVehicleGivesNoEstimate) {
  EXPECT_FALSE(estimateGround(CropGrid(), kMaxStep).has_value());
  EXPECT_FALSE(estimateGround(CropGrid(0, 4), kMaxStep).has_value());
  Eigen::MatrixXf heights = Eigen::MatrixXf::Zero(4, 4);
  heights.col(2).tail(2).setConstant(kNaN);
  // Known only in the farther half.
  EXPECT_FALSE(estimateGround(makeGrid(heights), kMaxStep).has_value());
  heights(2, 2) = 0.f;
  EXPECT_TRUE(estimateGround(makeGrid(heights), kMaxStep).has_value());
}

// ---------------------------------------------------------------------------
// medianFilter
// ---------------------------------------------------------------------------

TEST(MedianFilter, MatchesOriginalImplementationOnRandomMatrices) {
  const std::vector<std::pair<int, int>> sizes = {{1, 1}, {1, 7}, {7, 1}, {2, 2}, {3, 3},
                                                  {2, 5}, {7, 9}, {12, 10}};
  std::mt19937 rng(42);
  for (const auto& size : sizes) {
    for (int kernel_size : {1, 3, 5}) {
      for (bool discrete : {true, false}) {
        for (int repeat = 0; repeat < 5; ++repeat) {
          SCOPED_TRACE(::testing::Message() << size.first << "x" << size.second << " kernel "
                                            << kernel_size << (discrete ? " discrete" : " continuous")
                                            << " repeat " << repeat);
          const Eigen::MatrixXf input = randomMatrix(size.first, size.second, discrete, rng);
          Eigen::MatrixXf expected = input;
          medianFilterElevationMap(expected, kernel_size);
          Eigen::MatrixXf actual = input;
          medianFilter(actual, kernel_size);
          expectMatrixEq(actual, expected);
        }
      }
    }
  }
}

TEST(MedianFilter, EvenBorderWindowTakesUpperMedian) {
  Eigen::MatrixXf elevation(3, 3);
  elevation << 1.f, 2.f, 9.f,
               3.f, 4.f, 9.f,
               9.f, 9.f, 9.f;
  medianFilter(elevation, 3);
  // Corner window {1, 2, 3, 4}: values[2] = 3 (the lower median would be 2).
  EXPECT_EQ(elevation(0, 0), 3.f);
  // Edge window {1, 2, 3, 4, 9, 9}: values[3] = 4.
  EXPECT_EQ(elevation(0, 1), 4.f);
  // Full window {1, 2, 3, 4, 9, 9, 9, 9, 9}: values[4] = 9.
  EXPECT_EQ(elevation(1, 1), 9.f);
}

TEST(MedianFilter, UnknownCellsAreFilledInHolesOnly) {
  Eigen::MatrixXf elevation(5, 6);
  elevation << 1.f, 1.f, 1.f, 1.f, kNaN, kNaN,
               1.f, kNaN, 1.f, 1.f, kNaN, kNaN,
               1.f, 1.f, 2.f, 1.f, kNaN, kNaN,
               1.f, 1.f, 1.f, 1.f, kNaN, kNaN,
               1.f, 1.f, 1.f, 1.f, kNaN, kNaN;
  medianFilter(elevation, 3);
  Eigen::MatrixXf expected = Eigen::MatrixXf::Ones(5, 6);
  expected.rightCols(2).setConstant(kNaN);
  expectMatrixEq(elevation, expected);
}

TEST(MedianFilter, KernelSizeOneIsIdentity) {
  std::mt19937 rng(5);
  const Eigen::MatrixXf input = randomMatrix(4, 6, false, rng);
  Eigen::MatrixXf elevation = input;
  medianFilter(elevation, 1);
  expectMatrixEq(elevation, input);
}

TEST(MedianFilter, NonPositiveKernelSizeLeavesInputUnchanged) {
  std::mt19937 rng(6);
  const Eigen::MatrixXf input = randomMatrix(4, 6, false, rng);
  for (int kernel_size : {0, -1, -3}) {
    Eigen::MatrixXf elevation = input;
    medianFilter(elevation, kernel_size);
    expectMatrixEq(elevation, input);
  }
}

// ---------------------------------------------------------------------------
// cropToBaseGrid
// ---------------------------------------------------------------------------

TEST(CropToBaseGrid, SizeAndCellPositionsWithIdentity) {
  const grid_map::GridMap map = makeIndexedMap();
  const Eigen::MatrixXf& elevation = map["elevation"];
  const CropConfig crop{2.0, 3.0, 4.0};
  CropGrid grid;
  ASSERT_TRUE(cropToBaseGrid(map, elevation, Eigen::Matrix4f::Identity(), crop, grid));

  EXPECT_EQ(grid.rows(), static_cast<int>((crop.x_up + crop.x_low) / 0.1));
  EXPECT_EQ(grid.cols(), static_cast<int>(crop.y / 0.1));
  EXPECT_EQ(grid.rows(), 50);
  EXPECT_EQ(grid.cols(), 40);
  EXPECT_EQ(grid.cells().size(), 50u * 40u);

  const auto& first = grid.at(0, 0);
  EXPECT_EQ(first.position.x(), static_cast<float>(-(0.5) * 0.1 + 3.0));
  EXPECT_EQ(first.position.y(), static_cast<float>(-(0.5) * 0.1 + 2.0));
  const auto& last = grid.at(49, 39);
  EXPECT_EQ(last.position.x(), static_cast<float>(-(49.5) * 0.1 + 3.0));
  EXPECT_EQ(last.position.y(), static_cast<float>(-(39.5) * 0.1 + 2.0));

  // The crop cell centres coincide with map cell centres: crop (i, j) lies in map cell
  // (20 + i, 30 + j) (x = 2.95 is the centre of map row 20, y = 1.95 of map column 30).
  for (int i = 0; i < grid.rows(); ++i) {
    for (int j = 0; j < grid.cols(); ++j) {
      const auto& cell = grid.at(i, j);
      EXPECT_EQ(cell.position.x(), static_cast<float>(-(i + 0.5) * 0.1 + 3.0));
      EXPECT_EQ(cell.position.y(), static_cast<float>(-(j + 0.5) * 0.1 + 2.0));
      EXPECT_EQ(cell.height, elevation(20 + i, 30 + j)) << "at (" << i << ", " << j << ")";
      EXPECT_FALSE(cell.is_curb);
      // The centre of the crop cell is the centre of the map cell under it.
      EXPECT_NEAR(cell.map_cell_centre.x(), cell.position.x(), 1e-6);
      EXPECT_NEAR(cell.map_cell_centre.y(), cell.position.y(), 1e-6);
    }
  }
}

TEST(CropToBaseGrid, TranslatedTransformShiftsTheSampledCells) {
  const grid_map::GridMap map = makeIndexedMap();
  const Eigen::MatrixXf& elevation = map["elevation"];
  const CropConfig crop{2.0, 3.0, 4.0};
  // Robot at map position (1.0, -0.5): p_base = p_map - (1.0, -0.5).
  const Eigen::Matrix4f T_base_map = translation(-1.0f, 0.5f, 0.3f);
  CropGrid grid;
  ASSERT_TRUE(cropToBaseGrid(map, elevation, T_base_map, crop, grid));
  ASSERT_EQ(grid.rows(), 50);
  ASSERT_EQ(grid.cols(), 40);
  for (int i = 0; i < grid.rows(); ++i) {
    for (int j = 0; j < grid.cols(); ++j) {
      const auto& cell = grid.at(i, j);
      // Positions stay in the base frame.
      EXPECT_EQ(cell.position.x(), static_cast<float>(-(i + 0.5) * 0.1 + 3.0));
      EXPECT_EQ(cell.position.y(), static_cast<float>(-(j + 0.5) * 0.1 + 2.0));
      // Map-frame centre (3.95 - 0.1 i, 1.45 - 0.1 j) lies in map cell (10 + i, 35 + j).
      EXPECT_EQ(cell.height, elevation(10 + i, 35 + j)) << "at (" << i << ", " << j << ")";
      // The shift is a whole number of cells: the centres still coincide.
      EXPECT_NEAR(cell.map_cell_centre.x(), cell.position.x(), 1e-5);
      EXPECT_NEAR(cell.map_cell_centre.y(), cell.position.y(), 1e-5);
    }
  }
}

/// Transform from the map frame to the base frame of a vehicle at map position
/// (x, y) with the heading yaw and the pitch angle pitch [rad].
Eigen::Matrix4f baseFromMap(float x, float y, float yaw, float pitch = 0.f) {
  Eigen::Matrix4f T_map_base = Eigen::Matrix4f::Identity();
  T_map_base.topLeftCorner<3, 3>() = (Eigen::AngleAxisf(yaw, Eigen::Vector3f::UnitZ()) *
                                      Eigen::AngleAxisf(pitch, Eigen::Vector3f::UnitY()))
                                         .toRotationMatrix();
  T_map_base(0, 3) = x;
  T_map_base(1, 3) = y;
  return T_map_base.inverse();
}

/// Map position of the base-frame point (point, 0).
grid_map::Position toMap(const Eigen::Matrix4f& T_base_map, const Eigen::Vector2f& point) {
  const Eigen::Vector4d mapped = T_base_map.cast<double>().inverse() *
                                 Eigen::Vector4d(point.x(), point.y(), 0.0, 1.0);
  return grid_map::Position(mapped.x(), mapped.y());
}

/// Distance of a map coordinate from the nearest cell centre of makeMap() [m]
/// (the centres are at 0.05 + 0.1 n, the cell borders 0.05 from them).
double distanceFromCellCentre(double value) {
  const double cells = value / 0.1 - 0.5;
  return std::abs(cells - std::round(cells)) * 0.1;
}

// map_cell_centre is the point of the base-frame plane z = 0 over the centre of
// the map cell that the height comes from, for any pose.
TEST(CropToBaseGrid, MapCellCentreIsTheCentreOfTheSampledMapCell) {
  const grid_map::GridMap map = makeIndexedMap();
  const Eigen::MatrixXf& elevation = map["elevation"];
  const CropConfig crop{2.0, 3.0, 4.0};
  const std::vector<Eigen::Matrix4f> poses = {
      baseFromMap(0.03f, -0.02f, 0.f),     baseFromMap(1.03f, -0.52f, 0.f),
      baseFromMap(0.47f, 0.31f, 0.3f),     baseFromMap(-0.21f, 0.48f, -1.2f),
      baseFromMap(0.1f, -0.3f, 2.9f),      baseFromMap(0.36f, 0.14f, 0.4f, 0.2f),
      baseFromMap(-0.4f, 0.2f, -0.7f, -0.15f)};
  for (std::size_t k = 0; k < poses.size(); ++k) {
    SCOPED_TRACE("pose " + std::to_string(k));
    CropGrid grid;
    ASSERT_TRUE(cropToBaseGrid(map, elevation, poses[k], crop, grid));
    ASSERT_EQ(grid.cells().size(), 50u * 40u);
    double largest_offset = 0.0;
    int on_a_border = 0;
    for (const auto& cell : grid.cells()) {
      // toMap() rounds differently than cropToBaseGrid(): a cell centre on a border
      // of two map cells may be in either of them.
      const grid_map::Position sampled = toMap(poses[k], cell.position);
      if (0.05 - std::max(distanceFromCellCentre(sampled.x()),
                          distanceFromCellCentre(sampled.y())) < 1e-4) {
        ++on_a_border;
        continue;
      }
      grid_map::Index index;
      ASSERT_TRUE(map.getIndex(sampled, index));
      grid_map::Position centre;
      ASSERT_TRUE(map.getPosition(index, centre));
      EXPECT_EQ(cell.height, elevation(index(0), index(1)));
      const grid_map::Position mapped = toMap(poses[k], cell.map_cell_centre);
      EXPECT_NEAR(mapped.x(), centre.x(), 1e-5);
      EXPECT_NEAR(mapped.y(), centre.y(), 1e-5);
      largest_offset = std::max(
          largest_offset, static_cast<double>((cell.map_cell_centre - cell.position).norm()));
    }
    EXPECT_LT(on_a_border, 20);
    // Never further than the half diagonal of a map cell (seen in the tilted plane).
    EXPECT_LT(largest_offset, 0.5 * std::sqrt(2.0) * 0.1 / std::cos(0.2) + 1e-5);
    // The poses are not on the map grid: somewhere the two centres differ.
    EXPECT_GT(largest_offset, 0.02);
  }
}

// The regression that the map cell centres are there for: when the vehicle
// moves by less than a cell, the centres of the crop cells move with it in the
// map frame and the map cell centres do not.
TEST(CropToBaseGrid, MapCellCentresDoNotMoveWithTheVehicle) {
  const grid_map::GridMap map = makeIndexedMap();
  const Eigen::MatrixXf& elevation = map["elevation"];
  const CropConfig crop{2.0, 3.0, 4.0};
  double largest_cell_offset = 0.0;
  for (const Eigen::Matrix4f& pose :
       {baseFromMap(0.f, 0.f, 0.f), baseFromMap(0.013f, 0.027f, 0.f),
        baseFromMap(0.013f, 0.027f, 0.004f), baseFromMap(-0.031f, 0.044f, -0.012f)}) {
    CropGrid grid;
    ASSERT_TRUE(cropToBaseGrid(map, elevation, pose, crop, grid));
    for (const auto& cell : grid.cells()) {
      const grid_map::Position on_map = toMap(pose, cell.map_cell_centre);
      EXPECT_LT(distanceFromCellCentre(on_map.x()), 1e-5);
      EXPECT_LT(distanceFromCellCentre(on_map.y()), 1e-5);
      const grid_map::Position cell_on_map = toMap(pose, cell.position);
      largest_cell_offset =
          std::max(largest_cell_offset, distanceFromCellCentre(cell_on_map.y()));
    }
  }
  EXPECT_GT(largest_cell_offset, 0.04);
}

TEST(CropToBaseGrid, VerticalBasePlaneFails) {
  const grid_map::GridMap map = makeIndexedMap();
  CropGrid grid;
  // Pitched by 90 degrees: the base-frame plane z = 0 has no map cell under its points.
  EXPECT_FALSE(cropToBaseGrid(map, map["elevation"],
                              baseFromMap(0.f, 0.f, 0.f, static_cast<float>(M_PI / 2)),
                              CropConfig{2.0, 3.0, 4.0}, grid));
  // An empty grid needs no inverse.
  EXPECT_TRUE(cropToBaseGrid(map, map["elevation"],
                             baseFromMap(0.f, 0.f, 0.f, static_cast<float>(M_PI / 2)),
                             CropConfig{0.0, 0.0, 4.0}, grid));
}

TEST(CropToBaseGrid, ReplacesThePreviousGrid) {
  const grid_map::GridMap map = makeIndexedMap();
  CropGrid grid(3, 3);
  grid.at(0, 0).is_curb = true;
  ASSERT_TRUE(cropToBaseGrid(map, map["elevation"], Eigen::Matrix4f::Identity(),
                             CropConfig{0.0, 0.2, 0.4}, grid));
  EXPECT_EQ(grid.rows(), 2);
  EXPECT_EQ(grid.cols(), 4);
  EXPECT_FALSE(grid.at(0, 0).is_curb);
}

TEST(CropToBaseGrid, FailsWhenTheCropLeavesTheMap) {
  const grid_map::GridMap map = makeIndexedMap();
  CropGrid grid;
  // x_up = 6: the first row is centred at x = 5.95, outside the 10 m map.
  EXPECT_FALSE(cropToBaseGrid(map, map["elevation"], Eigen::Matrix4f::Identity(),
                              CropConfig{2.0, 6.0, 4.0}, grid));
  // Inside the map in the base frame, but the robot is shifted by 4 m.
  EXPECT_FALSE(cropToBaseGrid(map, map["elevation"], translation(0.f, -4.f, 0.f),
                              CropConfig{2.0, 3.0, 4.0}, grid));
}

TEST(CropToBaseGrid, EmptyGridIsValid) {
  const grid_map::GridMap map = makeIndexedMap();
  CropGrid grid(2, 2);
  EXPECT_TRUE(cropToBaseGrid(map, map["elevation"], Eigen::Matrix4f::Identity(),
                             CropConfig{0.0, 0.0, 0.0}, grid));
  EXPECT_EQ(grid.rows(), 0);
  EXPECT_EQ(grid.cols(), 0);
  EXPECT_TRUE(grid.cells().empty());
  // Zero rows but 40 columns: nothing to sample, still valid.
  EXPECT_TRUE(cropToBaseGrid(map, map["elevation"], Eigen::Matrix4f::Identity(),
                             CropConfig{0.0, 0.0, 4.0}, grid));
  EXPECT_EQ(grid.rows(), 0);
  EXPECT_EQ(grid.cols(), 40);
  EXPECT_TRUE(grid.cells().empty());
}

TEST(CropToBaseGrid, NegativeSizesFail) {
  const grid_map::GridMap map = makeIndexedMap();
  CropGrid grid;
  EXPECT_FALSE(cropToBaseGrid(map, map["elevation"], Eigen::Matrix4f::Identity(),
                              CropConfig{-5.0, 1.0, 4.0}, grid));
  EXPECT_FALSE(cropToBaseGrid(map, map["elevation"], Eigen::Matrix4f::Identity(),
                              CropConfig{2.0, 3.0, -4.0}, grid));
}

TEST(CropToBaseGrid, NonPositiveResolutionFails) {
  const grid_map::GridMap map({"elevation"});  // no geometry: resolution 0
  ASSERT_EQ(map.getResolution(), 0.0);
  CropGrid grid;
  EXPECT_FALSE(cropToBaseGrid(map, map["elevation"], Eigen::Matrix4f::Identity(),
                              CropConfig{2.0, 3.0, 4.0}, grid));
}

// ---------------------------------------------------------------------------
// ElevationPreprocessor
// ---------------------------------------------------------------------------

constexpr float kGround = -0.02f;

PreprocessConfig makeConfig() {
  PreprocessConfig config;
  config.crop = CropConfig{2.0, 3.0, 4.0};
  return config;
}

/// Largest step of the ground with the default wheel diameter.
const float kDefaultStep = static_cast<float>(0.3 * 0.33);

/// Step map: @p ground + 0.17 where the cell centre has y > 1 m, @p ground
/// elsewhere, plus a 0.4 m obstacle at map cell (40, 35), which is on the curb.
grid_map::GridMap makeStepMap(float ground = kGround) {
  grid_map::GridMap map = makeMap(ground);
  Eigen::MatrixXf& elevation = map["elevation"];
  for (int i = 0; i < elevation.rows(); ++i) {
    for (int j = 0; j < elevation.cols(); ++j) {
      grid_map::Position position;
      map.getPosition(grid_map::Index(i, j), position);
      if (position.y() > 1.0) {
        elevation(i, j) = ground + 0.17f;
      }
    }
  }
  elevation(40, 35) = 0.4f;
  return map;
}

/// Expects the crop grid of makeStepMap(): @p ground on the road, one step above it on the curb.
void expectBinarizedStep(const CropGrid& grid, float ground, float step) {
  ASSERT_EQ(grid.rows(), 50);
  ASSERT_EQ(grid.cols(), 40);
  for (int i = 0; i < grid.rows(); ++i) {
    for (int j = 0; j < grid.cols(); ++j) {
      const auto& cell = grid.at(i, j);
      const float expected = cell.position.y() > 1.0f ? ground + step : ground;
      EXPECT_FLOAT_EQ(cell.height, expected) << "at (" << i << ", " << j << ")";
    }
  }
}

TEST(ElevationPreprocessor, BinarizesAroundTheEstimatedGround) {
  const grid_map::GridMap map = makeStepMap();
  const ElevationPreprocessor preprocessor(makeConfig());
  ElevationPreprocessor::Output output;
  ASSERT_EQ(preprocessor.process(map, Eigen::Matrix4f::Identity(), output), Status::kOk);

  ASSERT_TRUE(output.ground.has_value());
  EXPECT_FLOAT_EQ(output.ground->height, kGround);
  EXPECT_NEAR(output.ground->deviation, 0.f, 1e-6f);
  // 50 rows of 3 m between the right edge of the window and the curb.
  EXPECT_EQ(output.ground->cells, 50 * 30);
  // elevation_local: base-frame heights before binarization (identity: the map itself).
  expectMatrixEq(output.elevation_local, map["elevation"]);
  // The straight step survives the median filter; the obstacle is no higher than the curb.
  expectBinarizedStep(output.crop_grid, kGround, kDefaultStep);
}

TEST(ElevationPreprocessor, GroundIsInTheBaseFrame) {
  const grid_map::GridMap map = makeStepMap();
  const ElevationPreprocessor preprocessor(makeConfig());
  ElevationPreprocessor::Output output;
  ASSERT_EQ(preprocessor.process(map, translation(0.f, 0.f, 0.5f), output), Status::kOk);
  ASSERT_TRUE(output.ground.has_value());
  EXPECT_FLOAT_EQ(output.ground->height, kGround + 0.5f);
  EXPECT_FLOAT_EQ(output.elevation_local(30, 5), kGround + 0.17f + 0.5f);
}

// The road climbs by 0.6 m between two maps: a threshold that is kept from the
// first map would call the whole second one curb.
TEST(ElevationPreprocessor, GroundIsEstimatedInEveryMap) {
  const ElevationPreprocessor preprocessor(makeConfig());
  ElevationPreprocessor::Output output;
  for (const float ground : {0.f, 0.6f, -0.3f}) {
    SCOPED_TRACE(ground);
    ASSERT_EQ(preprocessor.process(makeStepMap(ground), Eigen::Matrix4f::Identity(), output),
              Status::kOk);
    ASSERT_TRUE(output.ground.has_value());
    EXPECT_NEAR(output.ground->height, ground, 1e-6f);
    expectBinarizedStep(output.crop_grid, output.ground->height, kDefaultStep);
  }
}

// The step of 0.17 m is a curb for wheels of 0.33 m (0.099 m) and part of the
// road for wheels of 1 m (0.3 m).
TEST(ElevationPreprocessor, WheelDiameterDecidesWhatIsGround) {
  PreprocessConfig config = makeConfig();
  config.wheel_diameter = 1.0;
  const ElevationPreprocessor preprocessor(config);
  ElevationPreprocessor::Output output;
  ASSERT_EQ(preprocessor.process(makeStepMap(), Eigen::Matrix4f::Identity(), output), Status::kOk);
  ASSERT_TRUE(output.ground.has_value());
  // All but the obstacle in column 5 of its row and the cells behind it, where
  // the search does not get to.
  EXPECT_EQ(output.ground->cells, 50 * 40 - 6);
  for (const auto& cell : output.crop_grid.cells()) {
    EXPECT_EQ(cell.height, output.ground->height);
  }
}

TEST(ElevationPreprocessor, UnknownCellsStayUnknown) {
  grid_map::GridMap map = makeStepMap();
  // 0.4 m x 0.4 m without a measurement on the road, larger than the median filter.
  map["elevation"].block(45, 50, 4, 4).setConstant(kNaN);
  const ElevationPreprocessor preprocessor(makeConfig());
  ElevationPreprocessor::Output output;
  ASSERT_EQ(preprocessor.process(map, Eigen::Matrix4f::Identity(), output), Status::kOk);
  ASSERT_TRUE(output.ground.has_value());
  EXPECT_EQ(output.ground->cells, 50 * 30 - 16);
  EXPECT_TRUE(std::isnan(output.elevation_local(46, 51)));
  // The filter fills no more than the corners of the hole.
  int unknown = 0;
  for (int i = 0; i < output.crop_grid.rows(); ++i) {
    for (int j = 0; j < output.crop_grid.cols(); ++j) {
      if (std::isnan(output.crop_grid.at(i, j).height)) {
        ++unknown;
        output.crop_grid.at(i, j).height = output.ground->height;
      }
    }
  }
  EXPECT_EQ(unknown, 12);
  expectBinarizedStep(output.crop_grid, output.ground->height, kDefaultStep);
}

TEST(ElevationPreprocessor, UnknownMapHasNoGround) {
  const grid_map::GridMap map = makeMap(kNaN);
  const ElevationPreprocessor preprocessor(makeConfig());
  ElevationPreprocessor::Output output;
  EXPECT_EQ(preprocessor.process(map, Eigen::Matrix4f::Identity(), output),
            Status::kGroundUnavailable);
  EXPECT_FALSE(output.ground.has_value());
  EXPECT_EQ(output.elevation_local.rows(), 100);
}

TEST(ElevationPreprocessor, CropFailureGivesNoGround) {
  const grid_map::GridMap map = makeStepMap();
  PreprocessConfig config = makeConfig();
  config.crop.x_up = 6.0;
  const ElevationPreprocessor preprocessor(config);
  ElevationPreprocessor::Output output;
  EXPECT_EQ(preprocessor.process(map, Eigen::Matrix4f::Identity(), output), Status::kCropFailed);
  EXPECT_FALSE(output.ground.has_value());
  expectMatrixEq(output.elevation_local, map["elevation"]);
}

TEST(ElevationPreprocessor, KeepsConfig) {
  PreprocessConfig config = makeConfig();
  config.median_kernel_size = 5;
  config.wheel_diameter = 0.5;
  const ElevationPreprocessor preprocessor(config);
  EXPECT_EQ(preprocessor.config().median_kernel_size, 5);
  EXPECT_EQ(preprocessor.config().elevation_layer, "elevation");
  EXPECT_EQ(preprocessor.config().wheel_diameter, 0.5);
  EXPECT_EQ(preprocessor.config().crop.x_up, 3.0);
}

}  // namespace
