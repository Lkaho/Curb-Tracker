#include "curb_detection_ros/core/curb_detector.h"

#include <cstddef>
#include <optional>

#include <Eigen/Core>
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

/// Parameters of the smoke test.
DetectorConfig baseConfig() {
  DetectorConfig config;
  config.preprocess.crop.x_low = 2.0;
  config.preprocess.crop.x_up = 3.0;
  config.preprocess.crop.y = 4.0;
  config.fit.order = 2;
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

const Eigen::Matrix4f kIdentity = Eigen::Matrix4f::Identity();
const Eigen::Vector2d kOrigin = Eigen::Vector2d::Zero();

/// Expects every path point at y = kCurbY (within 1e-3).
void expectPathOnCurb(const Eigen::Matrix2Xf& path) {
  ASSERT_GT(path.cols(), 0);
  for (Eigen::Index k = 0; k < path.cols(); ++k) {
    EXPECT_NEAR(path(1, k), kCurbY, 1e-3) << "sample " << k;
  }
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
  EXPECT_FALSE(detector.heightReference().has_value());
  const DetectionResult result = detector.process(makeMap(), kIdentity, kOrigin);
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
  ASSERT_EQ(path.cols(), 19);
  EXPECT_NEAR(path(0, 0), -1.85, 1e-4);
  EXPECT_NEAR(path(0, path.cols() - 1), 1.75, 1e-4);
  for (Eigen::Index k = 1; k < path.cols(); ++k) {
    EXPECT_GT(path(0, k), path(0, k - 1)) << "sample " << k;
    EXPECT_NEAR(path(0, k) - path(0, k - 1), 0.2, 1e-4) << "sample " << k;
  }
  expectPathOnCurb(path);

  ASSERT_TRUE(detector.heightReference().has_value());
  EXPECT_NEAR(detector.heightReference()->curb, 0.15, 1e-6);
  EXPECT_NEAR(detector.heightReference()->ground, 0.0, 1e-6);
}

// The second frame has many-to-one matches and a far-end distance of about 0.1
// against the strict < 0.1 gate; the tracker's predict(I) rule (B7) must keep
// every state finite either way.
TEST(CurbDetector, SecondFrameAfterForwardMotionKeepsTheCurb) {
  CurbDetector detector(baseConfig());
  ASSERT_EQ(detector.process(makeMap(), kIdentity, kOrigin).status, DetectionStatus::kOk);
  ASSERT_TRUE(detector.heightReference().has_value());
  const curb_detection::HeightReference reference = *detector.heightReference();

  const DetectionResult result =
      detector.process(makeMap(), translation(-0.5f, 0.f, 0.f), Eigen::Vector2d(0.5, 0.0));
  ASSERT_EQ(result.status, DetectionStatus::kOk);
  EXPECT_TRUE(result.predicted_track_points.has_value());
  ASSERT_TRUE(result.tracking_path.has_value());
  expectPathOnCurb(*result.tracking_path);

  ASSERT_FALSE(detector.tracker().tracks().empty());
  for (const CurbTrack& track : detector.tracker().tracks()) {
    EXPECT_TRUE(track.position.allFinite());
    EXPECT_TRUE(track.filter.state().allFinite());
    EXPECT_TRUE(track.filter.covariance().allFinite());
  }

  ASSERT_TRUE(detector.heightReference().has_value());
  EXPECT_EQ(detector.heightReference()->curb, reference.curb);
  EXPECT_EQ(detector.heightReference()->ground, reference.ground);
}

// B11: with clustering disabled the feature points are used as they are; with
// DBSCAN, radius 0 would give no cluster at all.
TEST(CurbDetector, DisabledClusteringKeepsAllFeaturePoints) {
  DetectorConfig config = baseConfig();
  config.cluster.enable = false;
  config.cluster.radius = 0.f;
  config.cluster.min_points = 0;
  CurbDetector detector(config);
  const DetectionResult result = detector.process(makeMap(), kIdentity, kOrigin);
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
  const DetectionResult result = detector.process(makeMap(), kIdentity, kOrigin);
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
  ASSERT_EQ(detector.process(makeMap(), kIdentity, kOrigin).status, DetectionStatus::kOk);
  const Eigen::Matrix2Xf first_tracks = detector.tracker().trackPositions();
  ASSERT_GT(first_tracks.cols(), 0);

  const DetectionResult failed =
      detector.process(makeFlatMap(), translation(-0.2f, 0.f, 0.f), Eigen::Vector2d(0.2, 0.0));
  ASSERT_EQ(failed.status, DetectionStatus::kNotEnoughFeaturePoints);
  EXPECT_TRUE(detector.tracker().trackPositions() == first_tracks);

  const DetectionResult result =
      detector.process(makeMap(), translation(-0.5f, 0.f, 0.f), Eigen::Vector2d(0.5, 0.0));
  ASSERT_EQ(result.status, DetectionStatus::kOk);
  ASSERT_TRUE(result.predicted_track_points.has_value());
  const Eigen::Matrix2Xf& predicted = *result.predicted_track_points;
  ASSERT_EQ(predicted.cols(), first_tracks.cols());
  for (Eigen::Index i = 0; i < predicted.cols(); ++i) {
    EXPECT_NEAR(predicted(0, i), first_tracks(0, i) - 0.5f, 1e-5) << "track " << i;
    EXPECT_NEAR(predicted(1, i), first_tracks(1, i), 1e-5) << "track " << i;
  }
}

TEST(CurbDetector, ReferenceUnavailableOnSmallMap) {
  // 20 x 20 cells: the curb reference cell (30, 5) is outside the map.
  CurbDetector detector(baseConfig());
  const DetectionResult result = detector.process(makeMap(2.0), kIdentity, kOrigin);
  EXPECT_EQ(result.status, DetectionStatus::kReferenceUnavailable);
  ASSERT_TRUE(result.elevation_local.has_value());
  EXPECT_EQ(result.elevation_local->rows(), 20);
  EXPECT_FALSE(result.crop_grid.has_value());
  expectNoFeatureStages(result);
  EXPECT_FALSE(detector.heightReference().has_value());
}

TEST(CurbDetector, CropFailedKeepsTheReferenceHeights) {
  DetectorConfig config = baseConfig();
  config.preprocess.crop.x_up = 20.0;
  CurbDetector detector(config);
  const DetectionResult result = detector.process(makeMap(), kIdentity, kOrigin);
  EXPECT_EQ(result.status, DetectionStatus::kCropFailed);
  EXPECT_TRUE(result.elevation_local.has_value());
  EXPECT_FALSE(result.crop_grid.has_value());
  expectNoFeatureStages(result);
  // Q5: the reference heights are set even though a later step failed.
  EXPECT_TRUE(detector.heightReference().has_value());
}

TEST(CurbDetector, FlatMapHasNoFeaturePoints) {
  CurbDetector detector(baseConfig());
  const DetectionResult result = detector.process(makeFlatMap(), kIdentity, kOrigin);
  EXPECT_EQ(result.status, DetectionStatus::kNotEnoughFeaturePoints);
  EXPECT_TRUE(result.elevation_local.has_value());
  EXPECT_TRUE(result.crop_grid.has_value());
  expectNoFeatureStages(result);
  EXPECT_TRUE(detector.tracker().tracks().empty());
}

// B10: a curb across the x axis gives single-frame points with one x only, so
// the first frame creates one track, too few for the order-2 path fit.
TEST(CurbDetector, TooFewTracksGiveNoTrackingPath) {
  grid_map::GridMap map = makeFlatMap();
  grid_map::Matrix& elevation = map["elevation"];
  for (Eigen::Index i = 0; i < elevation.rows(); ++i) {
    for (Eigen::Index j = 0; j < elevation.cols(); ++j) {
      grid_map::Position position;
      map.getPosition(grid_map::Index(i, j), position);
      elevation(i, j) = position.x() > 1.0 ? kCurbHeight : 0.f;
    }
  }
  DetectorConfig config = baseConfig();
  // Keep the far edge, which is the whole curb here.
  config.feature.far_edge_margin = -1.0;
  CurbDetector detector(config);
  const DetectionResult result = detector.process(map, kIdentity, kOrigin);
  EXPECT_EQ(result.status, DetectionStatus::kTrackingPathUnavailable);
  ASSERT_TRUE(result.frame_curb_points.has_value());
  EXPECT_EQ(result.frame_curb_points->cols(), 1);
  EXPECT_FALSE(result.predicted_track_points.has_value());
  EXPECT_FALSE(result.tracking_path.has_value());
  EXPECT_EQ(detector.tracker().tracks().size(), std::size_t{1});
}

TEST(CurbDetector, FitOrderIsPassedToTheTracker) {
  DetectorConfig config = baseConfig();
  config.fit.order = 2;
  config.tracker.fit_order = 7;
  const CurbDetector detector(config);
  EXPECT_EQ(detector.config().fit.order, 2);
  EXPECT_EQ(detector.config().tracker.fit_order, 2);
  EXPECT_EQ(detector.tracker().config().fit_order, 2);
}

}  // namespace
