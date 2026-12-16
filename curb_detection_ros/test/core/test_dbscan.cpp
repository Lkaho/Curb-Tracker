#include "curb_detection_ros/core/dbscan.h"

#include <algorithm>
#include <cstdint>
#include <limits>
#include <vector>

#include <gtest/gtest.h>

namespace {

using curb_detection::DbscanResult;
using curb_detection::gatherPoints;
using curb_detection::runDbscan;
using curb_detection::selectDominantCluster;
using Indices = std::vector<std::size_t>;
using Points = std::vector<Eigen::Vector2f>;

// Hand-built cases keep every pairwise distance clearly inside or outside the
// radius, because the kd-tree prunes with a strict per-axis test.

Indices sorted(Indices indices) {
  std::sort(indices.begin(), indices.end());
  return indices;
}

Indices allIndices(std::size_t n) {
  Indices indices(n);
  for (std::size_t i = 0; i < n; ++i) {
    indices[i] = i;
  }
  return indices;
}

/// Golden dataset: a 16 x 10 grid with spacing 0.1, columns 6..9 removed and
/// about one third of the remaining cells dropped by an LCG.
Points makeGoldenPoints(std::uint32_t seed) {
  Points pts;
  std::uint32_t s = seed;
  for (int i = 0; i < 16; ++i) {
    for (int j = 0; j < 10; ++j) {
      s = s * 1103515245u + 12345u;
      const std::uint32_t r = (s >> 16) & 0x7fffu;
      if (i >= 6 && i < 10) {
        continue;
      }
      if (r % 3 != 0) {
        pts.emplace_back(static_cast<float>(-(i + 0.5) * 0.1 + 3.0),
                         static_cast<float>(-(j + 0.5) * 0.1 + 1.5));
      }
    }
  }
  return pts;
}

TEST(RunDbscan, TwoSeparatedGroups) {
  const Points points = {{0.0f, 0.0f},   {0.1f, 0.0f},   {0.0f, 0.1f},   {0.1f, 0.1f},
                         {10.0f, 10.0f}, {10.1f, 10.0f}, {10.0f, 10.1f}, {10.1f, 10.1f}};
  const DbscanResult result = runDbscan(points, 0.5f, 3);
  ASSERT_EQ(result.clusters.size(), 2u);
  EXPECT_EQ(sorted(result.clusters[0]), (Indices{0, 1, 2, 3}));
  EXPECT_EQ(sorted(result.clusters[1]), (Indices{4, 5, 6, 7}));
  EXPECT_TRUE(result.noise.empty());
}

TEST(RunDbscan, SelfIsNotCountedAsNeighbor) {
  // The centre has exactly 3 other points within the radius; the satellites
  // are 1.41 or 2.0 apart and only see the centre.
  const Points points = {{0.0f, 0.0f}, {1.0f, 0.0f}, {-1.0f, 0.0f}, {0.0f, 1.0f}};
  const float radius = 1.2f;

  const DbscanResult core = runDbscan(points, radius, 3);
  ASSERT_EQ(core.clusters.size(), 1u);
  EXPECT_EQ(core.clusters[0], (Indices{0}));
  EXPECT_EQ(core.noise, (Indices{1, 2, 3}));

  const DbscanResult not_core = runDbscan(points, radius, 4);
  EXPECT_TRUE(not_core.clusters.empty());
  EXPECT_EQ(not_core.noise, (Indices{0, 1, 2, 3}));
}

TEST(RunDbscan, BorderPointIsNoise) {
  // Unit square of core points (diagonal 1.41) plus point 4, which is 1.5 from
  // point 1 but 1.80 / 2.5 / 2.69 from the others, so it is not core.
  const Points points = {{0.0f, 0.0f}, {1.0f, 0.0f}, {0.0f, 1.0f}, {1.0f, 1.0f}, {2.5f, 0.0f}};
  const DbscanResult result = runDbscan(points, 1.65f, 3);
  ASSERT_EQ(result.clusters.size(), 1u);
  EXPECT_EQ(sorted(result.clusters[0]), (Indices{0, 1, 2, 3}));
  EXPECT_EQ(result.noise, (Indices{4}));
}

TEST(RunDbscan, DuplicatePointsAreNeighbors) {
  const Points points = {{0.0f, 0.0f}, {0.0f, 0.0f}, {0.0f, 0.0f}, {10.0f, 10.0f}};

  // Each copy sees the two other copies.
  const DbscanResult result = runDbscan(points, 0.5f, 2);
  ASSERT_EQ(result.clusters.size(), 1u);
  EXPECT_EQ(sorted(result.clusters[0]), (Indices{0, 1, 2}));
  EXPECT_EQ(result.noise, (Indices{3}));

  // Self is excluded by index even when the coordinates are identical.
  const DbscanResult too_few = runDbscan(points, 0.5f, 3);
  EXPECT_TRUE(too_few.clusters.empty());
  EXPECT_EQ(too_few.noise, (Indices{0, 1, 2, 3}));
}

TEST(RunDbscan, InvalidInputGivesAllNoise) {
  const Points points = {{0.0f, 0.0f}, {0.1f, 0.0f}, {0.0f, 0.1f}, {0.1f, 0.1f}};
  ASSERT_EQ(runDbscan(points, 0.5f, 3).clusters.size(), 1u);

  const DbscanResult empty = runDbscan({}, 0.5f, 3);
  EXPECT_TRUE(empty.clusters.empty());
  EXPECT_TRUE(empty.noise.empty());

  const float bad_radii[] = {0.0f, -0.5f, std::numeric_limits<float>::quiet_NaN()};
  for (const float radius : bad_radii) {
    const DbscanResult result = runDbscan(points, radius, 3);
    EXPECT_TRUE(result.clusters.empty()) << "radius " << radius;
    EXPECT_EQ(result.noise, allIndices(points.size())) << "radius " << radius;
  }

  const DbscanResult zero_min = runDbscan(points, 0.5f, 0);
  EXPECT_TRUE(zero_min.clusters.empty());
  EXPECT_EQ(zero_min.noise, allIndices(points.size()));
}

TEST(SelectDominantCluster, NoneWhenAllClustersSmallerThanNoise) {
  DbscanResult result;
  result.clusters = {{0, 1}, {2, 3}};
  result.noise = {4, 5, 6};
  EXPECT_EQ(selectDominantCluster(result), -1);
}

TEST(SelectDominantCluster, NoneWithoutClusters) {
  DbscanResult result;
  EXPECT_EQ(selectDominantCluster(result), -1);
  result.noise = {0, 1};
  EXPECT_EQ(selectDominantCluster(result), -1);
}

TEST(SelectDominantCluster, LastOfEqualLargestWins) {
  DbscanResult result;
  result.clusters = {{0, 1, 2}, {3}, {4, 5, 6}, {7, 8}};
  result.noise = {9};
  EXPECT_EQ(selectDominantCluster(result), 2);
}

TEST(SelectDominantCluster, ClusterEqualToNoiseCountIsAccepted) {
  DbscanResult result;
  result.clusters = {{0, 1}};
  result.noise = {2, 3};
  EXPECT_EQ(selectDominantCluster(result), 0);
}

TEST(GatherPoints, KeepsGivenOrder) {
  const Points points = {{0.0f, 0.5f}, {1.0f, 1.5f}, {2.0f, 2.5f}, {3.0f, 3.5f}};
  const Points gathered = gatherPoints(points, {3, 0, 2});
  ASSERT_EQ(gathered.size(), 3u);
  EXPECT_EQ(gathered[0], points[3]);
  EXPECT_EQ(gathered[1], points[0]);
  EXPECT_EQ(gathered[2], points[2]);
  EXPECT_TRUE(gatherPoints(points, {}).empty());
}

// Expected values below were produced by SimpleDBSCAN@80c244f7 (kd-tree mode).

TEST(RunDbscanGolden, Seed12345) {
  // Contains 7 queries where kd-tree pruning differs from a brute-force search.
  const Points points = makeGoldenPoints(12345u);
  ASSERT_EQ(points.size(), 83u);
  const DbscanResult result = runDbscan(points, 0.3f, 5);
  ASSERT_EQ(result.clusters.size(), 2u);
  EXPECT_EQ(result.clusters[0],
            (Indices{0,  1,  13, 16, 15, 14, 9,  8,  7,  3,  2,  23, 17, 29, 22,
                     10, 19, 18, 37, 31, 30, 25, 24, 6,  5,  4,  20, 12, 11, 38,
                     32, 26, 21, 40, 34, 33, 27, 39, 41, 35, 28, 42, 43}));
  EXPECT_EQ(result.clusters[1],
            (Indices{44, 55, 57, 46, 56, 50, 45, 80, 73, 64, 75, 66, 74, 65, 59, 76,
                     68, 47, 67, 58, 48, 77, 51, 62, 79, 70, 61, 78, 69, 60, 52, 49,
                     81, 53, 54, 63, 82, 72, 71}));
  EXPECT_EQ(result.noise, (Indices{36}));
  EXPECT_EQ(selectDominantCluster(result), 0);
}

TEST(RunDbscanGolden, Seed777) {
  // Contains border points and a single-point cluster.
  const Points points = makeGoldenPoints(777u);
  ASSERT_EQ(points.size(), 86u);
  const DbscanResult result = runDbscan(points, 0.15f, 3);
  ASSERT_EQ(result.clusters.size(), 4u);
  EXPECT_EQ(result.clusters[0],
            (Indices{1,  2,  9,  8,  7,  18, 17, 16, 15, 6,  10, 19, 26, 25, 24,
                     23, 14, 11, 20, 29, 28, 27, 4,  12, 21, 34, 35, 5,  13, 22}));
  EXPECT_EQ(result.clusters[1], (Indices{30, 31, 38, 37, 32, 39}));
  EXPECT_EQ(result.clusters[2], (Indices{41}));
  EXPECT_EQ(result.clusters[3],
            (Indices{43, 49, 51, 50, 55, 56, 57, 58, 52, 44, 62, 63, 64, 65, 66, 59,
                     53, 45, 68, 69, 70, 71, 72, 73, 74, 67, 60, 46, 77, 78, 79, 80,
                     81, 82, 83, 84, 75, 61, 54}));
  EXPECT_EQ(result.noise, (Indices{0, 3, 33, 36, 40, 42, 47, 48, 76, 85}));
  EXPECT_EQ(selectDominantCluster(result), 3);
}

}  // namespace
