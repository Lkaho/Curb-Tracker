#include "curb_detection_ros/core/curb_detector.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <optional>
#include <string>

#include <Eigen/Core>
#include <Eigen/LU>
#include <grid_map_core/GridMap.hpp>
#include <gtest/gtest.h>

namespace {

using curb_detection::CurbDetector;
using curb_detection::CurbTrack;
using curb_detection::DetectionResult;
using curb_detection::DetectionStatus;
using curb_detection::DetectorConfig;

constexpr float kCurbHeight = 0.15f;
/// y of the curb cells: the high cells next to the step at y = 1.0.
constexpr double kCurbY = 1.05;

/// Map centred at the origin with one "elevation" layer: kCurbHeight where the
/// cell centre has y > 1.0 (curb) or, if @p flat, 0 everywhere. No NaN.
grid_map::GridMap makeMap(double length = 10.0, bool flat = false) {
  grid_map::GridMap map({"elevation"});
  map.setGeometry(grid_map::Length(length, length), 0.1, grid_map::Position(0.0, 0.0));
  grid_map::Matrix& elevation = map["elevation"];
  for (Eigen::Index i = 0; i < elevation.rows(); ++i) {
    for (Eigen::Index j = 0; j < elevation.cols(); ++j) {
      grid_map::Position position;
      map.getPosition(grid_map::Index(i, j), position);
      elevation(i, j) = !flat && position.y() > 1.0 ? kCurbHeight : 0.f;
    }
  }
  return map;
}

/// 10 m x 10 m map of zeros.
grid_map::GridMap makeFlatMap() { return makeMap(10.0, true); }

/// 10 m x 10 m map with kCurbHeight in the cells whose centre (x, y) @p high accepts.
template <typename Predicate>
grid_map::GridMap makeMapWith(Predicate high) {
  grid_map::GridMap map = makeFlatMap();
  grid_map::Matrix& elevation = map["elevation"];
  for (Eigen::Index i = 0; i < elevation.rows(); ++i) {
    for (Eigen::Index j = 0; j < elevation.cols(); ++j) {
      grid_map::Position position;
      map.getPosition(grid_map::Index(i, j), position);
      elevation(i, j) = high(position.x(), position.y()) ? kCurbHeight : 0.f;
    }
  }
  return map;
}

/// A step like the curb of makeMap(), 0.3 m further from the road: its curb
/// cells lie at y = 1.35, beside the tracks of a curb at kCurbY.
grid_map::GridMap makeFarStepMap() {
  return makeMapWith([](double, double y) { return y > 1.3; });
}

/// Two ridges of two cells width: a short one next to the curb of makeMap()
/// (cells at y = 1.05 and 1.15, x from -1.45 to -0.55) and a long one 0.5 m
/// further from the road (y = 1.55 and 1.65, every x).
grid_map::GridMap makeTwoRidgesMap() {
  return makeMapWith([](double x, double y) {
    const bool near_ridge = y > 1.0 && y < 1.2 && x > -1.5 && x < -0.5;
    const bool far_ridge = y > 1.5 && y < 1.7;
    return near_ridge || far_ridge;
  });
}

/// Parameters of the smoke test.
DetectorConfig baseConfig() {
  DetectorConfig config;
  config.preprocess.crop.x_low = 2.0;
  config.preprocess.crop.x_up = 3.0;
  config.preprocess.crop.y = 4.0;
  config.cluster.radius = 0.25f;
  config.cluster.min_points = 3;
  config.tracker.distance_threshold = 0.1;
  config.path.sample_interval = 0.2f;
  return config;
}

/// Homogeneous translation by (x, y, z).
Eigen::Matrix4f translation(float x, float y, float z) {
  Eigen::Matrix4f T = Eigen::Matrix4f::Identity();
  T(0, 3) = x;
  T(1, 3) = y;
  T(2, 3) = z;
  return T;
}

/// Transform from the map frame to the base frame of a vehicle at the map
/// position (x, y) with the heading yaw [rad].
Eigen::Matrix4f baseFromMap(float x, float y, float yaw) {
  Eigen::Matrix4f T_map_base = Eigen::Matrix4f::Identity();
  T_map_base(0, 0) = std::cos(yaw);
  T_map_base(0, 1) = -std::sin(yaw);
  T_map_base(1, 0) = std::sin(yaw);
  T_map_base(1, 1) = std::cos(yaw);
  T_map_base(0, 3) = x;
  T_map_base(1, 3) = y;
  return T_map_base.inverse();
}

/// The base-frame points @p points in the map frame.
Eigen::Matrix2Xf toMapFrame(const Eigen::Matrix2Xf& points, const Eigen::Matrix4f& T_base_map) {
  const Eigen::Matrix4f T_map_base = T_base_map.inverse();
  Eigen::Matrix2Xf mapped(2, points.cols());
  for (Eigen::Index k = 0; k < points.cols(); ++k) {
    mapped.col(k) = (T_map_base * Eigen::Vector4f(points(0, k), points(1, k), 0.f, 1.f)).head<2>();
  }
  return mapped;
}

const Eigen::Matrix4f kIdentity = Eigen::Matrix4f::Identity();

/// Expects every path point at y = kCurbY (within 1e-3).
void expectPathOnCurb(const Eigen::Matrix2Xf& path) {
  ASSERT_GT(path.cols(), 0);
  for (Eigen::Index k = 0; k < path.cols(); ++k) {
    EXPECT_NEAR(path(1, k), kCurbY, 1e-3) << "sample " << k;
  }
}

/// Expects a frame that the history skipped: features only, no selected cluster.
void expectSkippedByHistory(const DetectionResult& result) {
  EXPECT_EQ(result.status, DetectionStatus::kNoClusterNearHistory);
  EXPECT_FALSE(result.history_dropped);
  EXPECT_FALSE(result.history_distance.has_value());
  ASSERT_TRUE(result.feature_points.has_value());
  EXPECT_GT(result.feature_points->cols(), 0);
  ASSERT_TRUE(result.clustered_points.has_value());
  EXPECT_EQ(result.clustered_points->cols(), 0);
  EXPECT_FALSE(result.frame_curb_points.has_value());
  EXPECT_FALSE(result.predicted_track_points.has_value());
  EXPECT_FALSE(result.tracking_path.has_value());
}

/// Expects the fields after the crop grid to be absent.
void expectNoFeatureStages(const DetectionResult& result) {
  EXPECT_FALSE(result.feature_points.has_value());
  EXPECT_FALSE(result.clustered_points.has_value());
  EXPECT_FALSE(result.frame_curb_points.has_value());
  EXPECT_FALSE(result.predicted_track_points.has_value());
  EXPECT_FALSE(result.tracking_path.has_value());
}

TEST(CurbDetector, FirstFrameGivesTheCurbPath) {
  CurbDetector detector(baseConfig());
  const DetectionResult result = detector.process(makeMap(), kIdentity);
  ASSERT_EQ(result.status, DetectionStatus::kOk);
  ASSERT_TRUE(result.elevation_local.has_value());
  EXPECT_EQ(result.elevation_local->rows(), 100);
  EXPECT_EQ(result.elevation_local->cols(), 100);
  ASSERT_TRUE(result.crop_grid.has_value());
  EXPECT_EQ(result.crop_grid->rows(), 50);
  EXPECT_EQ(result.crop_grid->cols(), 40);
  ASSERT_TRUE(result.feature_points.has_value());
  EXPECT_GT(result.feature_points->cols(), 0);
  ASSERT_TRUE(result.clustered_points.has_value());
  EXPECT_GT(result.clustered_points->cols(), 0);
  ASSERT_TRUE(result.frame_curb_points.has_value());
  EXPECT_GT(result.frame_curb_points->cols(), 0);
  // The first tracker update only creates tracks.
  EXPECT_FALSE(result.predicted_track_points.has_value());
  EXPECT_EQ(detector.tracker().tracks().size(),
            static_cast<std::size_t>(result.frame_curb_points->cols()));

  ASSERT_TRUE(result.tracking_path.has_value());
  const Eigen::Matrix2Xf& path = *result.tracking_path;
  // From the rearmost to the farthest curb point.
  ASSERT_EQ(path.cols(), 20);
  EXPECT_NEAR(path(0, 0), -1.85, 1e-4);
  EXPECT_NEAR(path(0, path.cols() - 1), 1.95, 1e-4);
  for (Eigen::Index k = 1; k < path.cols(); ++k) {
    EXPECT_GT(path(0, k), path(0, k - 1)) << "sample " << k;
    EXPECT_NEAR(path(0, k) - path(0, k - 1), 0.2, 1e-4) << "sample " << k;
  }
  expectPathOnCurb(path);

  ASSERT_TRUE(result.ground.has_value());
  EXPECT_NEAR(result.ground->height, 0.0, 1e-6);
  EXPECT_NEAR(result.ground->deviation, 0.0, 1e-6);

  // Without tracks there is no history to compare the cluster with.
  EXPECT_FALSE(result.history_distance.has_value());
  EXPECT_FALSE(result.history_dropped);
}

// The second frame has many-to-one matches and a far-end distance of about 0.1
// against the strict < 0.1 gate; the tracker's predict(I) rule (B7) must keep
// every state finite either way.
TEST(CurbDetector, SecondFrameAfterForwardMotionKeepsTheCurb) {
  CurbDetector detector(baseConfig());
  ASSERT_EQ(detector.process(makeMap(), kIdentity).status, DetectionStatus::kOk);

  const DetectionResult result =
      detector.process(makeMap(), translation(-0.5f, 0.f, 0.f));
  ASSERT_EQ(result.status, DetectionStatus::kOk);
  EXPECT_TRUE(result.predicted_track_points.has_value());
  ASSERT_TRUE(result.tracking_path.has_value());
  expectPathOnCurb(*result.tracking_path);
  // The cluster lies on the tracks of the first frame.
  ASSERT_TRUE(result.history_distance.has_value());
  EXPECT_LT(*result.history_distance, 1e-3f);
  EXPECT_FALSE(result.history_dropped);

  ASSERT_FALSE(detector.tracker().tracks().empty());
  for (const CurbTrack& track : detector.tracker().tracks()) {
    EXPECT_TRUE(track.position.allFinite());
    EXPECT_TRUE(track.filter.state().allFinite());
    EXPECT_TRUE(track.filter.covariance().allFinite());
  }
}

// B11: with clustering disabled the feature points are used as they are; with
// DBSCAN, radius 0 would give no cluster at all.
TEST(CurbDetector, DisabledClusteringKeepsAllFeaturePoints) {
  DetectorConfig config = baseConfig();
  config.cluster.enable = false;
  config.cluster.radius = 0.f;
  config.cluster.min_points = 0;
  CurbDetector detector(config);
  const DetectionResult result = detector.process(makeMap(), kIdentity);
  ASSERT_EQ(result.status, DetectionStatus::kOk);
  ASSERT_TRUE(result.feature_points.has_value());
  ASSERT_TRUE(result.clustered_points.has_value());
  ASSERT_GT(result.feature_points->cols(), 0);
  ASSERT_EQ(result.clustered_points->cols(), result.feature_points->cols());
  EXPECT_TRUE(*result.clustered_points == *result.feature_points);
  ASSERT_TRUE(result.tracking_path.has_value());
  expectPathOnCurb(*result.tracking_path);
}

TEST(CurbDetector, TooFewClusterPoints) {
  DetectorConfig config = baseConfig();
  config.cluster.min_points = 1000;
  CurbDetector detector(config);
  const DetectionResult result = detector.process(makeMap(), kIdentity);
  EXPECT_EQ(result.status, DetectionStatus::kNotEnoughClusterPoints);
  EXPECT_TRUE(result.elevation_local.has_value());
  EXPECT_TRUE(result.crop_grid.has_value());
  ASSERT_TRUE(result.feature_points.has_value());
  EXPECT_GT(result.feature_points->cols(), 0);
  ASSERT_TRUE(result.clustered_points.has_value());
  EXPECT_EQ(result.clustered_points->cols(), 0);
  EXPECT_FALSE(result.frame_curb_points.has_value());
  EXPECT_FALSE(result.predicted_track_points.has_value());
  EXPECT_FALSE(result.tracking_path.has_value());
  EXPECT_TRUE(detector.tracker().tracks().empty());
}

// Q11: the last pose is stored only after a successful single-frame fit, so the
// motion of the third call is measured from the first one (-0.5, not -0.3).
TEST(CurbDetector, MotionIsRelativeToTheLastSuccessfulFrame) {
  CurbDetector detector(baseConfig());
  ASSERT_EQ(detector.process(makeMap(), kIdentity).status, DetectionStatus::kOk);
  const Eigen::Matrix2Xf first_tracks = detector.tracker().trackPositions();
  ASSERT_GT(first_tracks.cols(), 0);

  const DetectionResult failed =
      detector.process(makeFlatMap(), translation(-0.2f, 0.f, 0.f));
  ASSERT_EQ(failed.status, DetectionStatus::kNotEnoughFeaturePoints);
  EXPECT_TRUE(detector.tracker().trackPositions() == first_tracks);

  const DetectionResult result =
      detector.process(makeMap(), translation(-0.5f, 0.f, 0.f));
  ASSERT_EQ(result.status, DetectionStatus::kOk);
  ASSERT_TRUE(result.predicted_track_points.has_value());
  const Eigen::Matrix2Xf& predicted = *result.predicted_track_points;
  ASSERT_EQ(predicted.cols(), first_tracks.cols());
  for (Eigen::Index i = 0; i < predicted.cols(); ++i) {
    EXPECT_NEAR(predicted(0, i), first_tracks(0, i) - 0.5f, 1e-5) << "track " << i;
    EXPECT_NEAR(predicted(1, i), first_tracks(1, i), 1e-5) << "track " << i;
  }
}

// The case the comparison with the tracks is for: the largest cluster of the
// frame is not the curb.
TEST(CurbDetector, LargerClusterBesideTheTrackedCurbIsNotSelected) {
  CurbDetector detector(baseConfig());
  ASSERT_EQ(detector.process(makeMap(), kIdentity).status, DetectionStatus::kOk);

  const DetectionResult result = detector.process(makeTwoRidgesMap(), kIdentity);
  ASSERT_EQ(result.status, DetectionStatus::kOk);
  EXPECT_FALSE(result.history_dropped);
  // The first point of each row lies on the tracks; the others are not compared.
  ASSERT_TRUE(result.history_distance.has_value());
  EXPECT_NEAR(*result.history_distance, 0.f, 5e-3f);
  ASSERT_TRUE(result.feature_points.has_value());
  ASSERT_TRUE(result.clustered_points.has_value());
  ASSERT_GT(result.clustered_points->cols(), 0);
  // The far ridge has more points, but only the near one was taken.
  EXPECT_GT(result.feature_points->cols(), 3 * result.clustered_points->cols());
  EXPECT_LT(result.clustered_points->row(1).maxCoeff(), 1.2f);
  EXPECT_GT(result.clustered_points->row(0).minCoeff(), -1.5f);
  EXPECT_LT(result.clustered_points->row(0).maxCoeff(), -0.5f);

  ASSERT_TRUE(result.tracking_path.has_value());
  const Eigen::Matrix2Xf& path = *result.tracking_path;
  ASSERT_GT(path.cols(), 0);
  for (Eigen::Index k = 0; k < path.cols(); ++k) {
    EXPECT_NEAR(path(1, k), kCurbY, 0.1) << "sample " << k;
  }
}

// What stands behind a narrow curb and touches it (walls every 0.4 m, so that their
// edges fill the 0.7 m behind the curb) is in one cluster with the curb. Only the
// first point of each row is compared with the tracks, so the cluster stays "on
// the tracked curb"; the mean over all its points is far beside it.
TEST(CurbDetector, PointsBehindTheCurbAreNotComparedWithTheTracks) {
  CurbDetector detector(baseConfig());
  ASSERT_EQ(detector.process(makeMap(), kIdentity).status, DetectionStatus::kOk);

  const DetectionResult result = detector.process(
      makeMapWith([](double x, double y) {
        const bool wall = static_cast<int>(std::floor((x + 5.0) / 0.2)) % 2 == 0;
        return y > 1.0 && y < (wall ? 1.9 : 1.2);
      }),
      kIdentity);
  ASSERT_EQ(result.status, DetectionStatus::kOk);
  ASSERT_TRUE(result.clustered_points.has_value());
  EXPECT_GT(result.clustered_points->row(1).mean(),
            static_cast<float>(kCurbY + baseConfig().cluster.history_distance_threshold));
  ASSERT_TRUE(result.history_distance.has_value());
  EXPECT_NEAR(*result.history_distance, 0.f, 0.05f);
  ASSERT_TRUE(result.tracking_path.has_value());
  expectPathOnCurb(*result.tracking_path);
}

// chamfer_distance_threshold = 0 is the original selection: the dominant cluster.
TEST(CurbDetector, WithoutTheComparisonTheLargestClusterIsSelected) {
  DetectorConfig config = baseConfig();
  config.cluster.history_distance_threshold = 0.0;
  CurbDetector detector(config);
  ASSERT_EQ(detector.process(makeMap(), kIdentity).status, DetectionStatus::kOk);

  const DetectionResult result = detector.process(makeTwoRidgesMap(), kIdentity);
  ASSERT_EQ(result.status, DetectionStatus::kOk);
  EXPECT_FALSE(result.history_distance.has_value());
  EXPECT_FALSE(result.history_dropped);
  ASSERT_TRUE(result.clustered_points.has_value());
  ASSERT_GT(result.clustered_points->cols(), 0);
  EXPECT_GT(result.clustered_points->row(1).minCoeff(), 1.4f);

  // The path is pulled off the curb, towards the far ridge.
  ASSERT_TRUE(result.tracking_path.has_value());
  EXPECT_GT(result.tracking_path->row(1).maxCoeff(), kCurbY + 0.1);

  // Nor is a frame ever skipped.
  CurbDetector other(config);
  ASSERT_EQ(other.process(makeMap(), kIdentity).status, DetectionStatus::kOk);
  const DetectionResult far_step = other.process(makeFarStepMap(), kIdentity);
  EXPECT_EQ(far_step.status, DetectionStatus::kOk);
  EXPECT_FALSE(far_step.history_dropped);
}

// A frame whose clusters all lie beside the tracks changes nothing; after
// max_history_misses (3) such frames in a row the next one starts again.
TEST(CurbDetector, FramesBesideTheTrackedCurbAreSkippedThenTheTracksAreDropped) {
  CurbDetector detector(baseConfig());
  ASSERT_EQ(detector.config().cluster.max_history_misses, 3);
  ASSERT_EQ(detector.process(makeMap(), kIdentity).status, DetectionStatus::kOk);
  const Eigen::Matrix2Xf first_tracks = detector.tracker().trackPositions();
  ASSERT_GT(first_tracks.cols(), 0);

  const grid_map::GridMap far_step = makeFarStepMap();
  for (int miss = 1; miss <= 3; ++miss) {
    SCOPED_TRACE(miss);
    expectSkippedByHistory(detector.process(far_step, kIdentity));
    EXPECT_TRUE(detector.tracker().trackPositions() == first_tracks);
  }

  const DetectionResult restart = detector.process(far_step, kIdentity);
  ASSERT_EQ(restart.status, DetectionStatus::kOk);
  EXPECT_TRUE(restart.history_dropped);
  EXPECT_FALSE(restart.history_distance.has_value());
  // Like a first frame: the tracker only creates tracks, now on the far step.
  EXPECT_FALSE(restart.predicted_track_points.has_value());
  ASSERT_TRUE(restart.tracking_path.has_value());
  ASSERT_GT(restart.tracking_path->cols(), 0);
  for (Eigen::Index k = 0; k < restart.tracking_path->cols(); ++k) {
    EXPECT_NEAR((*restart.tracking_path)(1, k), 1.35, 1e-3) << "sample " << k;
  }

  // The new tracks are the history of the next frame.
  const DetectionResult next = detector.process(far_step, kIdentity);
  ASSERT_EQ(next.status, DetectionStatus::kOk);
  EXPECT_FALSE(next.history_dropped);
  ASSERT_TRUE(next.history_distance.has_value());
  EXPECT_LT(*next.history_distance, 1e-3f);
}

TEST(CurbDetector, FrameOnTheTrackedCurbResetsTheMissCounter) {
  CurbDetector detector(baseConfig());
  const grid_map::GridMap curb = makeMap();
  const grid_map::GridMap far_step = makeFarStepMap();
  ASSERT_EQ(detector.process(curb, kIdentity).status, DetectionStatus::kOk);
  expectSkippedByHistory(detector.process(far_step, kIdentity));
  expectSkippedByHistory(detector.process(far_step, kIdentity));
  ASSERT_EQ(detector.process(curb, kIdentity).status, DetectionStatus::kOk);
  // Three more misses are skipped; without the reset the second one would
  // already drop the tracks.
  for (int miss = 1; miss <= 3; ++miss) {
    SCOPED_TRACE(miss);
    expectSkippedByHistory(detector.process(far_step, kIdentity));
  }
  EXPECT_TRUE(detector.process(far_step, kIdentity).history_dropped);
}

TEST(CurbDetector, ZeroHistoryMissesDropsTheTracksAtOnce) {
  DetectorConfig config = baseConfig();
  config.cluster.max_history_misses = 0;
  CurbDetector detector(config);
  ASSERT_EQ(detector.process(makeMap(), kIdentity).status, DetectionStatus::kOk);
  const DetectionResult result = detector.process(makeFarStepMap(), kIdentity);
  EXPECT_EQ(result.status, DetectionStatus::kOk);
  EXPECT_TRUE(result.history_dropped);
}

// Like Q11 for a skipped frame: it has no fit, so the motion of the next
// frame is measured from the frame before it (-0.5, not -0.3).
TEST(CurbDetector, SkippedFrameKeepsTheMotionReference) {
  CurbDetector detector(baseConfig());
  ASSERT_EQ(detector.process(makeMap(), kIdentity).status, DetectionStatus::kOk);
  const Eigen::Matrix2Xf first_tracks = detector.tracker().trackPositions();
  ASSERT_GT(first_tracks.cols(), 0);

  expectSkippedByHistory(
      detector.process(makeFarStepMap(), translation(-0.2f, 0.f, 0.f)));

  const DetectionResult result =
      detector.process(makeMap(), translation(-0.5f, 0.f, 0.f));
  ASSERT_EQ(result.status, DetectionStatus::kOk);
  ASSERT_TRUE(result.predicted_track_points.has_value());
  const Eigen::Matrix2Xf& predicted = *result.predicted_track_points;
  ASSERT_EQ(predicted.cols(), first_tracks.cols());
  for (Eigen::Index i = 0; i < predicted.cols(); ++i) {
    EXPECT_NEAR(predicted(0, i), first_tracks(0, i) - 0.5f, 1e-5) << "track " << i;
    EXPECT_NEAR(predicted(1, i), first_tracks(1, i), 1e-5) << "track " << i;
  }
}

// The curb behind a gap: the only cluster lies ahead of the tracked part, so
// the tracks cannot contradict it, although it is not in line with them.
TEST(CurbDetector, ClusterAheadOfTheTrackedCurbIsTakenOnTrust) {
  CurbDetector detector(baseConfig());
  ASSERT_EQ(detector.process(makeMap(), kIdentity).status, DetectionStatus::kOk);
  // Largest x of the tracks after the motion of 1.5 m.
  const float history_end = detector.tracker().trackPositions().row(0).maxCoeff() - 1.5f;

  const grid_map::GridMap ahead =
      makeMapWith([](double x, double y) { return x > 3.0 && y > 1.5 && y < 1.7; });
  const DetectionResult result =
      detector.process(ahead, translation(-1.5f, 0.f, 0.f));
  ASSERT_EQ(result.status, DetectionStatus::kOk);
  EXPECT_FALSE(result.history_dropped);
  EXPECT_FALSE(result.history_distance.has_value());
  ASSERT_TRUE(result.clustered_points.has_value());
  ASSERT_GT(result.clustered_points->cols(), 0);
  EXPECT_GT(result.clustered_points->row(0).minCoeff(), history_end);
  EXPECT_GT(result.clustered_points->row(1).minCoeff(), 1.4f);
}

// A frame without any cluster to fit is no verdict of the history: it fails as
// it did before, and it is not counted as a miss.
TEST(CurbDetector, FrameWithoutClustersIsNotAHistoryMiss) {
  DetectorConfig config = baseConfig();
  // Only a ridge, with its two rows of curb cells, has core points now.
  config.cluster.min_points = 6;
  CurbDetector detector(config);
  const grid_map::GridMap ridge =
      makeMapWith([](double, double y) { return y > 1.0 && y < 1.2; });
  const grid_map::GridMap far_ridge =
      makeMapWith([](double, double y) { return y > 1.5 && y < 1.7; });
  ASSERT_EQ(detector.process(ridge, kIdentity).status, DetectionStatus::kOk);
  const Eigen::Matrix2Xf first_tracks = detector.tracker().trackPositions();

  // One row of curb cells: no point has six neighbours.
  const DetectionResult no_cluster = detector.process(makeMap(), kIdentity);
  EXPECT_EQ(no_cluster.status, DetectionStatus::kNotEnoughClusterPoints);
  EXPECT_FALSE(no_cluster.history_dropped);
  ASSERT_TRUE(no_cluster.clustered_points.has_value());
  EXPECT_EQ(no_cluster.clustered_points->cols(), 0);
  EXPECT_TRUE(detector.tracker().trackPositions() == first_tracks);

  for (int miss = 1; miss <= 3; ++miss) {
    SCOPED_TRACE(miss);
    expectSkippedByHistory(detector.process(far_ridge, kIdentity));
  }
  EXPECT_TRUE(detector.process(far_ridge, kIdentity).history_dropped);
}

// The road climbs between two frames: the threshold follows it. (With heights
// taken once, from the first map, the second map would be one high area.)
TEST(CurbDetector, GroundFollowsTheRoadFromFrameToFrame) {
  CurbDetector detector(baseConfig());
  ASSERT_EQ(detector.process(makeMap(), kIdentity).status, DetectionStatus::kOk);
  for (const float rise : {0.3f, 0.6f, -0.2f}) {
    SCOPED_TRACE(rise);
    grid_map::GridMap map = makeMap();
    map["elevation"].array() += rise;
    const DetectionResult result = detector.process(map, kIdentity);
    ASSERT_EQ(result.status, DetectionStatus::kOk);
    ASSERT_TRUE(result.ground.has_value());
    EXPECT_NEAR(result.ground->height, rise, 1e-6);
    ASSERT_TRUE(result.tracking_path.has_value());
    expectPathOnCurb(*result.tracking_path);
  }
}

// Curbs of any height above 0.3 wheel diameters (0.099 m) are found with the
// same parameters; a lower step is part of the road.
TEST(CurbDetector, CurbHeightIsNotAParameter) {
  for (const float height : {0.11f, 0.2f, 0.35f}) {
    SCOPED_TRACE(height);
    grid_map::GridMap map = makeMap();
    map["elevation"] *= height / kCurbHeight;
    CurbDetector detector(baseConfig());
    const DetectionResult result = detector.process(map, kIdentity);
    ASSERT_EQ(result.status, DetectionStatus::kOk);
    expectPathOnCurb(*result.tracking_path);
  }
  grid_map::GridMap map = makeMap();
  map["elevation"] *= 0.08f / kCurbHeight;
  CurbDetector detector(baseConfig());
  EXPECT_EQ(detector.process(map, kIdentity).status, DetectionStatus::kNotEnoughFeaturePoints);
}

// Both edges of a narrow curb are in the cluster; the path follows the one that
// the vehicle sees.
TEST(CurbDetector, PathFollowsTheEdgeOnTheSideOfTheVehicle) {
  CurbDetector detector(baseConfig());
  const DetectionResult result = detector.process(
      makeMapWith([](double, double y) { return y > 1.0 && y < 1.2; }), kIdentity);
  ASSERT_EQ(result.status, DetectionStatus::kOk);
  ASSERT_TRUE(result.clustered_points.has_value());
  EXPECT_NEAR(result.clustered_points->row(1).maxCoeff(), kCurbY + 0.1, 1e-3);
  ASSERT_TRUE(result.tracking_path.has_value());
  expectPathOnCurb(*result.tracking_path);
}

TEST(CurbDetector, UnknownCellsAreNoCurb) {
  grid_map::GridMap map = makeMap();
  // A hole in the road of 0.5 m x 0.5 m and one of 0.3 m x 0.3 m in the curb.
  map["elevation"].block(45, 50, 5, 5).setConstant(std::numeric_limits<float>::quiet_NaN());
  map["elevation"].block(55, 34, 3, 3).setConstant(std::numeric_limits<float>::quiet_NaN());
  CurbDetector detector(baseConfig());
  const DetectionResult result = detector.process(map, kIdentity);
  ASSERT_EQ(result.status, DetectionStatus::kOk);
  ASSERT_TRUE(result.feature_points.has_value());
  EXPECT_GT(result.feature_points->row(1).minCoeff(), 1.0f);
  ASSERT_TRUE(result.tracking_path.has_value());
  EXPECT_NEAR(result.tracking_path->row(1).mean(), kCurbY, 0.05);
}

// Before the vehicle has moved, the LiDAR has not seen the ground next to it: the
// map begins on an arc across the pavement, which is not a curb.
TEST(CurbDetector, BorderOfTheMappedAreaIsNoCurb) {
  grid_map::GridMap map = makeMap();
  grid_map::Matrix& elevation = map["elevation"];
  for (Eigen::Index i = 0; i < elevation.rows(); ++i) {
    for (Eigen::Index j = 0; j < elevation.cols(); ++j) {
      grid_map::Position position;
      map.getPosition(grid_map::Index(i, j), position);
      if ((position - grid_map::Position(-2.0, 0.0)).norm() < 2.2) {
        elevation(i, j) = std::numeric_limits<float>::quiet_NaN();
      }
    }
  }
  CurbDetector detector(baseConfig());
  const DetectionResult result = detector.process(map, kIdentity);
  ASSERT_EQ(result.status, DetectionStatus::kOk);
  ASSERT_TRUE(result.feature_points.has_value());
  EXPECT_LT(result.feature_points->row(1).maxCoeff(), kCurbY + 0.01);
  ASSERT_TRUE(result.tracking_path.has_value());
  expectPathOnCurb(*result.tracking_path);
}

TEST(CurbDetector, UnknownMapHasNoGround) {
  grid_map::GridMap map = makeFlatMap();
  map["elevation"].setConstant(std::numeric_limits<float>::quiet_NaN());
  CurbDetector detector(baseConfig());
  const DetectionResult result = detector.process(map, kIdentity);
  EXPECT_EQ(result.status, DetectionStatus::kGroundUnavailable);
  EXPECT_TRUE(result.elevation_local.has_value());
  EXPECT_FALSE(result.ground.has_value());
  EXPECT_FALSE(result.crop_grid.has_value());
  expectNoFeatureStages(result);
}

TEST(CurbDetector, CropFailedOnSmallMap) {
  // The crop window of 5 m x 4 m does not fit into a map of 2 m x 2 m.
  CurbDetector detector(baseConfig());
  const DetectionResult result = detector.process(makeMap(2.0), kIdentity);
  EXPECT_EQ(result.status, DetectionStatus::kCropFailed);
  ASSERT_TRUE(result.elevation_local.has_value());
  EXPECT_EQ(result.elevation_local->rows(), 20);
  EXPECT_FALSE(result.ground.has_value());
  EXPECT_FALSE(result.crop_grid.has_value());
  expectNoFeatureStages(result);
}

TEST(CurbDetector, FlatMapHasNoFeaturePoints) {
  CurbDetector detector(baseConfig());
  const DetectionResult result = detector.process(makeFlatMap(), kIdentity);
  EXPECT_EQ(result.status, DetectionStatus::kNotEnoughFeaturePoints);
  EXPECT_TRUE(result.elevation_local.has_value());
  EXPECT_TRUE(result.crop_grid.has_value());
  expectNoFeatureStages(result);
  EXPECT_TRUE(detector.tracker().tracks().empty());
}

// A step across the road is one row of cells: no curve along the road.
TEST(CurbDetector, StepAcrossTheRoadIsNoCurb) {
  DetectorConfig config = baseConfig();
  // Keep the far edge, which is the whole step here.
  config.feature.far_edge_margin = -1.0;
  CurbDetector detector(config);
  const DetectionResult result =
      detector.process(makeMapWith([](double x, double) { return x > 1.0; }), kIdentity);
  EXPECT_EQ(result.status, DetectionStatus::kNotEnoughClusterPoints);
  ASSERT_TRUE(result.clustered_points.has_value());
  EXPECT_GT(result.clustered_points->cols(), 4);
  EXPECT_FALSE(result.frame_curb_points.has_value());
  EXPECT_FALSE(result.tracking_path.has_value());
  EXPECT_TRUE(detector.tracker().tracks().empty());
}

// B10: no path instead of an empty one. DetectorConfig::validate() rejects this
// interval, but the detector does not check its configuration.
TEST(CurbDetector, InvalidSampleIntervalGivesNoTrackingPath) {
  DetectorConfig config = baseConfig();
  config.path.sample_interval = 0.f;
  CurbDetector detector(config);
  const DetectionResult result = detector.process(makeMap(), kIdentity);
  EXPECT_EQ(result.status, DetectionStatus::kTrackingPathUnavailable);
  EXPECT_TRUE(result.frame_curb_points.has_value());
  EXPECT_FALSE(result.tracking_path.has_value());
  EXPECT_FALSE(detector.tracker().tracks().empty());
}

// The curb points are centres of map cells: a curb that stands still in the map
// is measured at the same place wherever the vehicle is within a cell. (At the
// centres of the crop grid, which is laid out in the vehicle's frame, the path
// would lie at y = kCurbY in the base frame for all of these poses: the measured
// curb would move with the vehicle.)
TEST(CurbDetector, PathIsWhereTheMapCellsAreForAnyOffsetOfTheVehicle) {
  for (const float offset : {-0.12f, -0.04f, -0.02f, 0.013f, 0.03f, 0.045f, 0.07f}) {
    SCOPED_TRACE("offset " + std::to_string(offset));
    CurbDetector detector(baseConfig());
    const Eigen::Matrix4f T_base_map = baseFromMap(0.021f, offset, 0.f);
    const DetectionResult result =
        detector.process(makeMap(), T_base_map);
    ASSERT_EQ(result.status, DetectionStatus::kOk);
    ASSERT_TRUE(result.feature_points.has_value());
    ASSERT_TRUE(result.clustered_points.has_value());
    ASSERT_TRUE(result.frame_curb_points.has_value());
    ASSERT_TRUE(result.tracking_path.has_value());
    for (const Eigen::Matrix2Xf* points :
         {&*result.feature_points, &*result.clustered_points, &*result.frame_curb_points,
          &*result.tracking_path}) {
      ASSERT_GT(points->cols(), 0);
      for (Eigen::Index k = 0; k < points->cols(); ++k) {
        EXPECT_NEAR((*points)(1, k), kCurbY - offset, 1e-3) << "point " << k;
      }
    }
    // The feature points are centres of map cells in x as well.
    const Eigen::Matrix2Xf on_map = toMapFrame(*result.feature_points, T_base_map);
    for (Eigen::Index k = 0; k < on_map.cols(); ++k) {
      const float cells = on_map(0, k) / 0.1f - 0.5f;
      EXPECT_NEAR(cells, std::round(cells), 1e-3) << "point " << k;
    }
  }
}

// The regression of the heading oscillation on straights: while the vehicle
// drives along the curb and sways by less than a cell, the path does not move
// in the map frame.
TEST(CurbDetector, PathStandsStillInTheMapWhileTheVehicleSways) {
  CurbDetector detector(baseConfig());
  const grid_map::GridMap map = makeMap(30.0);
  const float sway[] = {0.f, 0.03f, 0.044f, 0.02f, -0.015f, -0.04f, -0.03f, 0.01f, 0.035f, 0.f};
  const float heading[] = {0.f, 0.008f, 0.002f, -0.009f, -0.012f, -0.003f, 0.006f, 0.011f, 0.f, -0.01f};
  float largest_sway = 0.f;
  for (int frame = 0; frame < 10; ++frame) {
    SCOPED_TRACE("frame " + std::to_string(frame));
    const float x = -4.f + 0.5f * static_cast<float>(frame);
    const Eigen::Matrix4f T_base_map = baseFromMap(x, sway[frame], heading[frame]);
    const DetectionResult result = detector.process(map, T_base_map);
    ASSERT_EQ(result.status, DetectionStatus::kOk);
    ASSERT_TRUE(result.tracking_path.has_value());
    const Eigen::Matrix2Xf path = toMapFrame(*result.tracking_path, T_base_map);
    ASSERT_GT(path.cols(), 10);
    for (Eigen::Index k = 0; k < path.cols(); ++k) {
      EXPECT_NEAR(path(1, k), kCurbY, 0.01) << "sample " << k;
    }
    // In the base frame the path is where the sway puts it.
    const Eigen::Index middle = result.tracking_path->cols() / 2;
    EXPECT_NEAR((*result.tracking_path)(1, middle), kCurbY - sway[frame], 0.02);
    largest_sway = std::max(largest_sway, std::abs(sway[frame]));
  }
  EXPECT_GT(largest_sway, 0.04f);
}

}  // namespace
