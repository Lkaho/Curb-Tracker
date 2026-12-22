#include "curb_detection_ros/core/history_matching.h"

#include <cmath>
#include <cstddef>
#include <limits>
#include <optional>
#include <vector>

#include <Eigen/Core>
#include <gtest/gtest.h>

namespace {

using curb_detection::chamferDistance;
using curb_detection::DbscanResult;
using curb_detection::HistorySelection;
using curb_detection::selectClusterNearHistory;
using Points = std::vector<Eigen::Vector2f>;

/// @p count points at height @p y on the grid x = 0.1 * i, from i = @p first.
/// Lines that share grid positions have bit-identical x there.
Points line(int first, float y, int count) {
  Points points;
  for (int i = 0; i < count; ++i) {
    points.emplace_back(0.1f * static_cast<float>(first + i), y);
  }
  return points;
}

/// The clusters one after the other as points, with the matching DBSCAN result.
struct Frame {
  Points points;
  DbscanResult result;
};

Frame makeFrame(const std::vector<Points>& clusters) {
  Frame frame;
  for (const Points& cluster : clusters) {
    std::vector<std::size_t> indices;
    for (const Eigen::Vector2f& point : cluster) {
      indices.push_back(frame.points.size());
      frame.points.push_back(point);
    }
    frame.result.clusters.push_back(indices);
  }
  return frame;
}

HistorySelection select(const std::vector<Points>& clusters, const Points& history,
                        float max_distance = 0.15f, std::size_t min_points = 3) {
  const Frame frame = makeFrame(clusters);
  return selectClusterNearHistory(frame.points, frame.result, history, max_distance, min_points);
}

// ----- chamferDistance -----

TEST(ChamferDistance, IdenticalSetsHaveDistanceZero) {
  const Points a = line(0, 1.f, 11);
  const std::optional<float> distance = chamferDistance(a, a, 3);
  ASSERT_TRUE(distance.has_value());
  EXPECT_EQ(*distance, 0.f);
}

TEST(ChamferDistance, ParallelLinesGiveTheirOffset) {
  const std::optional<float> distance = chamferDistance(line(0, 0.f, 11), line(0, 0.25f, 11), 3);
  ASSERT_TRUE(distance.has_value());
  EXPECT_FLOAT_EQ(*distance, 0.25f);
}

TEST(ChamferDistance, IsTheMeanOfBothDirections) {
  // a -> b: both points of a are points of b, mean 0.
  // b -> a: (0.5, 0.4) is hypot(0.5, 0.4) from both points of a, mean over 3 points.
  const Points a = {{0.f, 0.f}, {1.f, 0.f}};
  const Points b = {{0.f, 0.f}, {0.5f, 0.4f}, {1.f, 0.f}};
  const float expected = 0.5f * (0.f + std::hypot(0.5f, 0.4f) / 3.f);
  const std::optional<float> ab = chamferDistance(a, b, 2);
  const std::optional<float> ba = chamferDistance(b, a, 2);
  ASSERT_TRUE(ab.has_value());
  ASSERT_TRUE(ba.has_value());
  EXPECT_NEAR(*ab, expected, 1e-6f);
  EXPECT_NEAR(*ba, expected, 1e-6f);
}

TEST(ChamferDistance, OnlyTheCommonRangeAlongXCounts) {
  // a covers x 0..1, b covers x 0.5..3: only x 0.5..1 is compared. The points
  // of b ahead of a lie far from the line and must not change the result.
  const Points a = line(0, 0.f, 11);
  Points b = line(5, 0.1f, 6);
  const Points ahead = line(15, 5.f, 16);
  b.insert(b.end(), ahead.begin(), ahead.end());
  const std::optional<float> distance = chamferDistance(a, b, 3);
  ASSERT_TRUE(distance.has_value());
  EXPECT_NEAR(*distance, 0.1f, 1e-5f);
}

TEST(ChamferDistance, SetsThatDoNotOverlapAlongXHaveNoDistance) {
  EXPECT_FALSE(chamferDistance(line(0, 0.f, 11), line(20, 0.f, 11), 1).has_value());
  EXPECT_FALSE(chamferDistance(line(20, 0.f, 11), line(0, 0.f, 11), 1).has_value());
}

TEST(ChamferDistance, TooFewPointsInTheCommonRangeHaveNoDistance) {
  // Common range x 0.9..1.0: two points of each set.
  const Points a = line(0, 0.f, 11);
  const Points b = line(9, 0.f, 11);
  EXPECT_FALSE(chamferDistance(a, b, 3).has_value());
  EXPECT_TRUE(chamferDistance(a, b, 2).has_value());
}

TEST(ChamferDistance, EmptySetsHaveNoDistance) {
  const Points a = line(0, 0.f, 5);
  EXPECT_FALSE(chamferDistance({}, a, 0).has_value());
  EXPECT_FALSE(chamferDistance(a, {}, 0).has_value());
  EXPECT_FALSE(chamferDistance({}, {}, 0).has_value());
}

TEST(ChamferDistance, MinPointsZeroStillNeedsOnePointOfEachSet) {
  const std::optional<float> distance = chamferDistance({{0.f, 0.f}}, {{0.f, 1.f}}, 0);
  ASSERT_TRUE(distance.has_value());
  EXPECT_FLOAT_EQ(*distance, 1.f);
  // b has no point at the only x of a.
  EXPECT_FALSE(chamferDistance({{0.f, 0.f}}, {{-1.f, 0.f}, {1.f, 0.f}}, 0).has_value());
}

// ----- selectClusterNearHistory -----

TEST(SelectClusterNearHistory, LargestClusterOnTheHistory) {
  const Points history = line(0, 1.f, 31);
  const HistorySelection selection = select({line(0, 1.02f, 10), line(10, 1.f, 20)}, history);
  ASSERT_TRUE(selection.cluster.has_value());
  EXPECT_EQ(*selection.cluster, std::size_t{1});
  ASSERT_TRUE(selection.distance.has_value());
  EXPECT_EQ(*selection.distance, 0.f);
  EXPECT_EQ(selection.rejected, std::size_t{0});
}

// The case the comparison is for: the far edge of the curb gives more points
// than the near one. selectDominantCluster() would take it.
TEST(SelectClusterNearHistory, LargerClusterBesideTheHistoryIsRejected) {
  const Points history = line(0, 1.f, 31);
  const HistorySelection selection = select({line(0, 1.3f, 30), line(5, 1.f, 12)}, history);
  ASSERT_TRUE(selection.cluster.has_value());
  EXPECT_EQ(*selection.cluster, std::size_t{1});
  EXPECT_EQ(selection.rejected, std::size_t{1});
}

TEST(SelectClusterNearHistory, DistanceEqualToTheThresholdIsRejected) {
  const Points history = line(0, 0.f, 11);
  const std::vector<Points> clusters = {line(0, 0.25f, 11)};
  const HistorySelection at_threshold = select(clusters, history, 0.25f);
  EXPECT_FALSE(at_threshold.cluster.has_value());
  EXPECT_FALSE(at_threshold.distance.has_value());
  EXPECT_EQ(at_threshold.rejected, std::size_t{1});

  const HistorySelection below_threshold = select(clusters, history, 0.26f);
  ASSERT_TRUE(below_threshold.cluster.has_value());
  EXPECT_EQ(*below_threshold.cluster, std::size_t{0});
  ASSERT_TRUE(below_threshold.distance.has_value());
  EXPECT_FLOAT_EQ(*below_threshold.distance, 0.25f);
  EXPECT_EQ(below_threshold.rejected, std::size_t{0});
}

// The curb behind a gap: ahead of the tracked part, so the history has
// nothing to say about it, wherever it lies.
TEST(SelectClusterNearHistory, LargestClusterAheadOfTheHistoryIsTakenOnTrust) {
  const Points history = line(0, 1.f, 11);
  const HistorySelection selection = select({line(0, 1.f, 5), line(20, 1.5f, 12)}, history);
  ASSERT_TRUE(selection.cluster.has_value());
  EXPECT_EQ(*selection.cluster, std::size_t{1});
  EXPECT_FALSE(selection.distance.has_value());
  EXPECT_EQ(selection.rejected, std::size_t{0});
}

TEST(SelectClusterNearHistory, EqualSizePrefersTheClusterWithADistance) {
  const Points history = line(0, 1.f, 11);
  const Points on_history = line(0, 1.f, 8);
  const Points ahead = line(20, 1.f, 8);
  const HistorySelection first = select({on_history, ahead}, history);
  ASSERT_TRUE(first.cluster.has_value());
  EXPECT_EQ(*first.cluster, std::size_t{0});
  EXPECT_TRUE(first.distance.has_value());

  const HistorySelection second = select({ahead, on_history}, history);
  ASSERT_TRUE(second.cluster.has_value());
  EXPECT_EQ(*second.cluster, std::size_t{1});
  EXPECT_TRUE(second.distance.has_value());
}

TEST(SelectClusterNearHistory, EqualSizePrefersTheSmallerDistance) {
  const Points history = line(0, 1.f, 11);
  const Points near = line(0, 1.02f, 8);
  const Points less_near = line(0, 0.95f, 8);
  const HistorySelection first = select({near, less_near}, history);
  ASSERT_TRUE(first.cluster.has_value());
  EXPECT_EQ(*first.cluster, std::size_t{0});

  const HistorySelection second = select({less_near, near}, history);
  ASSERT_TRUE(second.cluster.has_value());
  EXPECT_EQ(*second.cluster, std::size_t{1});
  ASSERT_TRUE(second.distance.has_value());
  EXPECT_NEAR(*second.distance, 0.02f, 1e-5f);
}

TEST(SelectClusterNearHistory, EqualSizeAndDistanceKeepsTheEarlierCluster) {
  const Points history = line(0, 1.f, 11);
  const HistorySelection compared = select({line(0, 1.f, 8), line(0, 1.f, 8)}, history);
  ASSERT_TRUE(compared.cluster.has_value());
  EXPECT_EQ(*compared.cluster, std::size_t{0});

  const HistorySelection ahead = select({line(20, 1.f, 8), line(30, 1.f, 8)}, history);
  ASSERT_TRUE(ahead.cluster.has_value());
  EXPECT_EQ(*ahead.cluster, std::size_t{0});
}

TEST(SelectClusterNearHistory, LargerClusterWinsOverASmallerDistance) {
  const Points history = line(0, 1.f, 31);
  const HistorySelection selection = select({line(0, 1.f, 8), line(10, 1.1f, 9)}, history);
  ASSERT_TRUE(selection.cluster.has_value());
  EXPECT_EQ(*selection.cluster, std::size_t{1});
  ASSERT_TRUE(selection.distance.has_value());
  EXPECT_NEAR(*selection.distance, 0.1f, 1e-5f);
}

TEST(SelectClusterNearHistory, ClustersBelowMinPointsAreIgnored) {
  const Points history = line(0, 1.f, 31);
  // Two points on the history: too few for a fit of order 2.
  const HistorySelection only_small = select({line(0, 1.f, 2)}, history);
  EXPECT_FALSE(only_small.cluster.has_value());
  EXPECT_EQ(only_small.rejected, std::size_t{0});

  // The small clusters do not stand in for the rejected large one, and they
  // are not counted as rejected, whether they lie on the history or beside it.
  const HistorySelection with_rejected =
      select({line(0, 1.f, 2), line(0, 1.5f, 20), line(5, 2.f, 2)}, history);
  EXPECT_FALSE(with_rejected.cluster.has_value());
  EXPECT_EQ(with_rejected.rejected, std::size_t{1});
}

// Once the history has rejected a cluster, a smaller or equally large cluster
// that it cannot check is not taken in its place.
TEST(SelectClusterNearHistory, UnconfirmedClusterNeedsMorePointsThanEveryRejectedOne) {
  const Points history = line(0, 1.f, 11);
  const Points beside = line(0, 1.5f, 10);
  const HistorySelection smaller = select({beside, line(20, 1.f, 9)}, history);
  EXPECT_FALSE(smaller.cluster.has_value());
  EXPECT_EQ(smaller.rejected, std::size_t{1});

  const HistorySelection equal = select({beside, line(20, 1.f, 10)}, history);
  EXPECT_FALSE(equal.cluster.has_value());
  EXPECT_EQ(equal.rejected, std::size_t{1});

  const HistorySelection larger = select({beside, line(20, 1.f, 11)}, history);
  ASSERT_TRUE(larger.cluster.has_value());
  EXPECT_EQ(*larger.cluster, std::size_t{1});
  EXPECT_FALSE(larger.distance.has_value());
  EXPECT_EQ(larger.rejected, std::size_t{1});
}

// A confirmed cluster needs no such majority, and it wins over a larger
// unconfirmed cluster that the rejected one rules out.
TEST(SelectClusterNearHistory, ConfirmedClusterIsTakenWhateverWasRejected) {
  const Points history = line(0, 1.f, 11);
  const HistorySelection selection =
      select({line(20, 1.f, 9), line(0, 1.5f, 10), line(0, 1.f, 4)}, history);
  ASSERT_TRUE(selection.cluster.has_value());
  EXPECT_EQ(*selection.cluster, std::size_t{2});
  EXPECT_TRUE(selection.distance.has_value());
  EXPECT_EQ(selection.rejected, std::size_t{1});
}

TEST(SelectClusterNearHistory, AllClustersRejected) {
  const Points history = line(0, 1.f, 31);
  const HistorySelection selection = select({line(0, 1.3f, 20), line(10, 0.5f, 10)}, history);
  EXPECT_FALSE(selection.cluster.has_value());
  EXPECT_FALSE(selection.distance.has_value());
  EXPECT_EQ(selection.rejected, std::size_t{2});
}

TEST(SelectClusterNearHistory, NanThresholdRejectsEveryClusterWithADistance) {
  const Points history = line(0, 1.f, 11);
  const float nan = std::numeric_limits<float>::quiet_NaN();
  const HistorySelection selection = select({line(0, 1.f, 11), line(20, 1.f, 12)}, history, nan);
  ASSERT_TRUE(selection.cluster.has_value());
  EXPECT_EQ(*selection.cluster, std::size_t{1});
  EXPECT_FALSE(selection.distance.has_value());
  EXPECT_EQ(selection.rejected, std::size_t{1});
}

TEST(SelectClusterNearHistory, NoClusters) {
  const HistorySelection selection = select({}, line(0, 1.f, 11));
  EXPECT_FALSE(selection.cluster.has_value());
  EXPECT_FALSE(selection.distance.has_value());
  EXPECT_EQ(selection.rejected, std::size_t{0});
}

// The noise points of the DBSCAN result play no role, unlike in selectDominantCluster().
TEST(SelectClusterNearHistory, NoisePointsPlayNoRole) {
  Frame frame = makeFrame({line(0, 1.f, 5)});
  for (int i = 0; i < 20; ++i) {
    frame.result.noise.push_back(frame.points.size());
    frame.points.emplace_back(0.1f * static_cast<float>(i), 3.f);
  }
  const HistorySelection selection =
      selectClusterNearHistory(frame.points, frame.result, line(0, 1.f, 11), 0.15f, 3);
  ASSERT_TRUE(selection.cluster.has_value());
  EXPECT_EQ(*selection.cluster, std::size_t{0});
}

}  // namespace
