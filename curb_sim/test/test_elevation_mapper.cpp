#include <cmath>
#include <limits>
#include <vector>

#include <gtest/gtest.h>

#include "curb_sim/elevation_mapper.h"

namespace curb_sim {
namespace {

constexpr float kNaN = std::numeric_limits<float>::quiet_NaN();

float heightAt(const grid_map::GridMap& map, double x, double y) {
  return map.atPosition("elevation", grid_map::Position(x, y));
}

TEST(ElevationMapperConfig, DefaultsAreValid) {
  EXPECT_TRUE(validate(ElevationMapperConfig{}).empty());
}

TEST(ElevationMapperConfig, EveryBrokenRuleIsReported) {
  ElevationMapperConfig config;
  config.layer = "";
  config.resolution = 0.0;
  config.length_x = -1.0;
  config.min_height = 2.0;  // > max_height
  config.fusion_weight = 1.5;
  config.hole_fill_passes = -1;
  config.hole_fill_min_neighbours = 9;
  EXPECT_EQ(validate(config).size(), 7u);
}

TEST(ElevationMapper, StartsEmpty) {
  ElevationMapper mapper(ElevationMapperConfig{}, "odom");
  const grid_map::GridMap& map = mapper.map();
  EXPECT_EQ(map.getFrameId(), "odom");
  EXPECT_EQ(map.getSize()(0), 100);
  EXPECT_EQ(map.getSize()(1), 100);
  EXPECT_TRUE(map["elevation"].array().isNaN().all());
}

TEST(ElevationMapper, ScanTakesTheHighestPointPerCellAndFuses) {
  ElevationMapper mapper(ElevationMapperConfig{}, "odom");
  EXPECT_EQ(mapper.addScan({{0.05f, 0.05f, 0.1f}, {0.06f, 0.04f, 0.2f}}), 2u);
  EXPECT_FLOAT_EQ(heightAt(mapper.map(), 0.05, 0.05), 0.2f);
  // Exponential moving average with weight 0.5.
  mapper.addScan({{0.05f, 0.05f, 0.0f}});
  EXPECT_FLOAT_EQ(heightAt(mapper.map(), 0.05, 0.05), 0.1f);
}

TEST(ElevationMapper, PointsOutsideTheLimitsAreDropped) {
  ElevationMapper mapper(ElevationMapperConfig{}, "odom");
  const std::vector<Eigen::Vector3f> points = {
      {6.0f, 0.0f, 0.0f},    // outside the map
      {0.0f, 0.0f, 2.0f},    // above max_height
      {0.0f, 0.0f, -2.0f},   // below min_height
      {kNaN, 0.0f, 0.0f},    // not finite
      {0.25f, 0.25f, 0.5f},  // used
  };
  EXPECT_EQ(mapper.addScan(points), 1u);
  EXPECT_EQ((!mapper.map()["elevation"].array().isNaN()).count(), 1);
}

TEST(ElevationMapper, MovingKeepsTheDataInTheMapFrame) {
  ElevationMapper mapper(ElevationMapperConfig{}, "odom");
  mapper.addScan({{1.05f, 0.05f, 0.3f}, {-4.95f, 0.05f, 0.4f}});
  mapper.moveTo(grid_map::Position(2.0, 0.0));
  EXPECT_DOUBLE_EQ(mapper.map().getPosition().x(), 2.0);
  EXPECT_FLOAT_EQ(heightAt(mapper.map(), 1.05, 0.05), 0.3f);
  // The cell at x = -4.95 left the map; the cells that entered are empty.
  EXPECT_FALSE(mapper.map().isInside(grid_map::Position(-4.95, 0.05)));
  EXPECT_TRUE(std::isnan(heightAt(mapper.map(), 6.95, 0.05)));
  // Moves snap to whole cells.
  mapper.moveTo(grid_map::Position(2.04, 0.0));
  EXPECT_NEAR(mapper.map().getPosition().x(), 2.0, 1e-9);
}

// The curb detector reads its curb reference cell by storage index
// (curb_reference_row/col): the exported map must have the default start
// index, so that cell (row, col) is centred at
// c + (lx/2 - (row + 0.5) res, ly/2 - (col + 0.5) res).
TEST(ElevationMapper, ExportedMapHasTheDefaultStartIndex) {
  ElevationMapperConfig config;
  config.resolution = 0.05;   // as in config/elevation_map.yaml
  ElevationMapper mapper(config, "odom");
  mapper.moveTo(grid_map::Position(2.5, 0.0));
  ASSERT_FALSE(mapper.map().getStartIndex().isZero());
  // Cell (105, 82) of config/curb_detection_sim.yaml: 2.225 m ahead, 0.875 m left of the origin.
  mapper.addScan({{2.225f, 0.875f, 0.15f}});
  const grid_map::GridMap exported = mapper.exportMap();
  EXPECT_TRUE(exported.getStartIndex().isZero());
  EXPECT_EQ(exported.getFrameId(), "odom");
  EXPECT_FLOAT_EQ(exported["elevation"](105, 82), 0.15f);
  grid_map::Position centre;
  ASSERT_TRUE(exported.getPosition(grid_map::Index(105, 82), centre));
  EXPECT_NEAR(centre.x(), 2.225, 1e-6);
  EXPECT_NEAR(centre.y(), 0.875, 1e-6);
}

TEST(ElevationMapper, ExportFillsHolesButKeepsTheFusedMap) {
  ElevationMapperConfig config;
  config.length_x = 0.3;
  config.length_y = 0.3;
  ElevationMapper mapper(config, "odom");
  std::vector<Eigen::Vector3f> ring;
  for (float x : {-0.1f, 0.0f, 0.1f}) {
    for (float y : {-0.1f, 0.0f, 0.1f}) {
      if (x != 0.0f || y != 0.0f) {
        ring.emplace_back(x, y, 1.0f);
      }
    }
  }
  mapper.addScan(ring);
  EXPECT_FLOAT_EQ(mapper.exportMap()["elevation"](1, 1), 1.0f);
  EXPECT_TRUE(std::isnan(heightAt(mapper.map(), 0.0, 0.0)));
}

TEST(FillHoles, NeedsEnoughNeighbours) {
  Eigen::MatrixXf data(1, 3);
  data << 1.0f, kNaN, 3.0f;
  Eigen::MatrixXf copy = data;
  fillHoles(copy, 1, 3);
  EXPECT_TRUE(std::isnan(copy(0, 1)));
  fillHoles(data, 1, 2);
  EXPECT_FLOAT_EQ(data(0, 1), 2.0f);
}

TEST(FillHoles, EachPassGrowsOneCell) {
  Eigen::MatrixXf data(1, 5);
  data << 1.0f, kNaN, kNaN, kNaN, 1.0f;
  Eigen::MatrixXf one_pass = data;
  fillHoles(one_pass, 1, 1);
  EXPECT_FLOAT_EQ(one_pass(0, 1), 1.0f);
  EXPECT_TRUE(std::isnan(one_pass(0, 2)));
  EXPECT_FLOAT_EQ(one_pass(0, 3), 1.0f);
  fillHoles(data, 2, 1);
  EXPECT_FLOAT_EQ(data(0, 2), 1.0f);
}

TEST(FillHoles, ZeroPassesChangeNothing) {
  Eigen::MatrixXf data(1, 3);
  data << 1.0f, kNaN, 1.0f;
  fillHoles(data, 0, 1);
  EXPECT_TRUE(std::isnan(data(0, 1)));
}

}  // namespace
}  // namespace curb_sim
