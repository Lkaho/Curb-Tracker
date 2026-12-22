#include "curb_detection_ros/core/curb_tracker.h"

#include <cmath>
#include <cstddef>
#include <vector>

#include <Eigen/Core>
#include <gtest/gtest.h>

namespace {

using curb_detection::CurbTrack;
using curb_detection::CurbTracker;
using curb_detection::TrackerConfig;
using Points = std::vector<Eigen::Vector2f>;

const Eigen::Matrix4f kIdentity = Eigen::Matrix4f::Identity();

/// Kalman gain of y after predict(I4) of a fresh track: P_yy / (P_yy + R_yy) = 0.0116 / 0.0132.
constexpr double kGainY = 0.0116 / 0.0132;

/// Homogeneous translation by (x, y, z).
Eigen::Matrix4f translation(float x, float y, float z) {
  Eigen::Matrix4f T = Eigen::Matrix4f::Identity();
  T(0, 3) = x;
  T(1, 3) = y;
  T(2, 3) = z;
  return T;
}

/// Expects position == the first two filter state entries (cast to float) and a finite state.
void expectConsistent(const CurbTrack& track) {
  const Eigen::VectorXd& state = track.filter.state();
  ASSERT_EQ(state.size(), 4);
  EXPECT_TRUE(state.allFinite());
  EXPECT_EQ(track.position.x(), static_cast<float>(state(0)));
  EXPECT_EQ(track.position.y(), static_cast<float>(state(1)));
}

TEST(CurbTracker, FirstUpdateCreatesOneTrackPerMeasurement) {
  CurbTracker tracker(TrackerConfig{});
  EXPECT_FALSE(tracker.lastPredictedPositions().has_value());
  const Points measurements = {Eigen::Vector2f(0.0f, 0.5f), Eigen::Vector2f(1.0f, 0.6f),
                               Eigen::Vector2f(2.0f, 0.7f)};
  tracker.update(measurements, kIdentity);
  ASSERT_EQ(tracker.tracks().size(), std::size_t{3});
  for (std::size_t i = 0; i < measurements.size(); ++i) {
    const CurbTrack& track = tracker.tracks()[i];
    EXPECT_EQ(track.position.x(), measurements[i].x()) << "track " << i;
    EXPECT_EQ(track.position.y(), measurements[i].y()) << "track " << i;
    EXPECT_EQ(track.age, 0) << "track " << i;
    EXPECT_EQ(track.filter.state()(2), 0.0) << "track " << i;
    EXPECT_EQ(track.filter.state()(3), 1.0) << "track " << i;
    expectConsistent(track);
  }
  EXPECT_FALSE(tracker.lastPredictedPositions().has_value());
  const Eigen::Matrix2Xf positions = tracker.trackPositions();
  ASSERT_EQ(positions.cols(), 3);
  for (std::size_t i = 0; i < measurements.size(); ++i) {
    const auto col = static_cast<Eigen::Index>(i);
    EXPECT_EQ(positions(0, col), measurements[i].x()) << "column " << i;
    EXPECT_EQ(positions(1, col), measurements[i].y()) << "column " << i;
  }
}

// Q6: the age counts the updates since creation and is not reset by a match; a
// track with age > max_track_age (5) is erased at the start of an update.
TEST(CurbTracker, TrackAgeIsNotResetByMatches) {
  CurbTracker tracker(TrackerConfig{});
  const Points measurement = {Eigen::Vector2f(1.0f, 1.0f)};
  for (int call = 1; call <= 7; ++call) {
    tracker.update(measurement, kIdentity);
    ASSERT_EQ(tracker.tracks().size(), std::size_t{1}) << "call " << call;
    EXPECT_EQ(tracker.tracks()[0].age, call - 1) << "call " << call;
  }
  // 8th call: the track (age 6) is erased and recreated from the measurement
  // (no fit is available, so the prior is the measurement itself).
  tracker.update(measurement, kIdentity);
  ASSERT_EQ(tracker.tracks().size(), std::size_t{1});
  const CurbTrack& track = tracker.tracks()[0];
  EXPECT_EQ(track.age, 0);
  EXPECT_NEAR(track.position.x(), 1.0f, 1e-6);
  EXPECT_NEAR(track.position.y(), 1.0f, 1e-6);
  expectConsistent(track);
  ASSERT_TRUE(tracker.lastPredictedPositions().has_value());
  EXPECT_EQ(tracker.lastPredictedPositions()->cols(), 0);
}

TEST(CurbTracker, MotionCompensationMovesTracks) {
  CurbTracker tracker(TrackerConfig{});
  tracker.update({Eigen::Vector2f(1.0f, 1.0f)}, kIdentity);
  tracker.update({}, translation(-0.5f, 0.0f, 0.0f));
  ASSERT_TRUE(tracker.lastPredictedPositions().has_value());
  const Eigen::Matrix2Xf& predicted = *tracker.lastPredictedPositions();
  ASSERT_EQ(predicted.cols(), 1);
  EXPECT_NEAR(predicted(0, 0), 0.5f, 1e-6);
  EXPECT_NEAR(predicted(1, 0), 1.0f, 1e-6);
  ASSERT_EQ(tracker.tracks().size(), std::size_t{1});
  const CurbTrack& track = tracker.tracks()[0];
  EXPECT_NEAR(track.position.x(), 0.5f, 1e-6);
  EXPECT_NEAR(track.position.y(), 1.0f, 1e-6);
  expectConsistent(track);
}

// B7 regression: two measurements match one track; the motion is applied once.
// The former code predicted with T for every match and gives about (0.01, 0.5562);
// predicting once and then updating twice without the extra predict(I4) gives NaN.
TEST(CurbTracker, ManyToOneMatchAppliesMotionOnce) {
  CurbTracker tracker(TrackerConfig{});
  tracker.update({Eigen::Vector2f(0.0f, 0.5f)}, kIdentity);
  tracker.update({Eigen::Vector2f(0.0f, 0.55f), Eigen::Vector2f(0.01f, 0.55f)},
                 translation(0.0f, 0.05f, 0.0f));
  ASSERT_EQ(tracker.tracks().size(), std::size_t{1});
  const CurbTrack& track = tracker.tracks()[0];
  EXPECT_TRUE(track.filter.state().allFinite());
  EXPECT_NEAR(track.position.x(), 0.01f, 1e-4);
  EXPECT_NEAR(track.position.y(), 0.55f, 1e-4);
  expectConsistent(track);
}

// B7 regression: one track matched by three measurements under rotation and
// translation keeps a finite state (each extra update is preceded by predict(I4)).
TEST(CurbTracker, ManyToOneMatchUnderRotationStaysFinite) {
  CurbTracker tracker(TrackerConfig{});
  tracker.update({Eigen::Vector2f(1.0f, 0.5f)}, kIdentity);

  const float angle = 10.0f * static_cast<float>(EIGEN_PI) / 180.0f;
  Eigen::Matrix4f T = translation(-0.2f, 0.05f, 0.0f);
  T(0, 0) = std::cos(angle);
  T(0, 1) = -std::sin(angle);
  T(1, 0) = std::sin(angle);
  T(1, 1) = std::cos(angle);
  const Eigen::Vector2f p = (T * Eigen::Vector4f(1.0f, 0.5f, 0.0f, 1.0f)).head<2>();
  EXPECT_NEAR(p.x(), 0.697984f, 1e-5);
  EXPECT_NEAR(p.y(), 0.716052f, 1e-5);
  const Points measurements = {p, p + Eigen::Vector2f(0.05f, 0.02f),
                               p + Eigen::Vector2f(-0.04f, 0.01f)};
  tracker.update(measurements, T);

  ASSERT_EQ(tracker.tracks().size(), std::size_t{1});
  const CurbTrack& track = tracker.tracks()[0];
  const Eigen::VectorXd& state = track.filter.state();
  ASSERT_EQ(state.size(), 4);
  EXPECT_TRUE(state.allFinite());
  EXPECT_NEAR(state(0), measurements.back().x(), 1e-5);
  EXPECT_NEAR(state(1), 0.726980, 1e-4);
  EXPECT_NEAR(state(2), 0.0, 1e-9);
  EXPECT_NEAR(state(3), 1.0, 1e-9);
  expectConsistent(track);

  tracker.update({track.position}, kIdentity);
  ASSERT_FALSE(tracker.tracks().empty());
  for (const CurbTrack& t : tracker.tracks()) {
    EXPECT_TRUE(t.filter.state().allFinite());
  }
}

// B7 regression: the filter state of an unmatched track is motion-compensated too.
TEST(CurbTracker, UnmatchedTrackIsCompensated) {
  CurbTracker tracker(TrackerConfig{});
  tracker.update({Eigen::Vector2f(0.0f, 0.5f), Eigen::Vector2f(3.0f, 0.5f)}, kIdentity);
  tracker.update({Eigen::Vector2f(-0.5f, 0.52f)}, translation(-0.5f, 0.0f, 0.0f));
  ASSERT_EQ(tracker.tracks().size(), std::size_t{2});

  const CurbTrack& matched = tracker.tracks()[0];
  EXPECT_NEAR(matched.position.x(), -0.5f, 1e-4);
  EXPECT_NEAR(matched.position.y(), 0.5 + kGainY * 0.02, 1e-4);  // 0.517576
  expectConsistent(matched);

  const CurbTrack& unmatched = tracker.tracks()[1];
  EXPECT_NEAR(unmatched.position.x(), 2.5f, 1e-6);
  EXPECT_NEAR(unmatched.position.y(), 0.5f, 1e-6);
  EXPECT_NEAR(unmatched.filter.state()(0), 2.5, 1e-6);
  EXPECT_NEAR(unmatched.filter.state()(1), 0.5, 1e-6);
  expectConsistent(unmatched);
}

// B8 regression: the prior of a new track is the track fit at the measurement x.
// The curb is sloped (y = 0.1 x + 0.5), so the prior at x = 5 is 1.0; the former
// code evaluated the fit at x = 0 (prior 0.5) and gives about 0.9569697.
TEST(CurbTracker, NewTrackPriorUsesFitAtMeasurementX) {
  TrackerConfig config;
  config.fit_order = 1;
  CurbTracker tracker(config);
  tracker.update({Eigen::Vector2f(0.0f, 0.5f), Eigen::Vector2f(1.0f, 0.6f),
                  Eigen::Vector2f(2.0f, 0.7f)},
                 kIdentity);
  tracker.update({Eigen::Vector2f(5.0f, 1.02f)}, kIdentity);
  ASSERT_EQ(tracker.tracks().size(), std::size_t{4});
  const CurbTrack& track = tracker.tracks().back();
  EXPECT_EQ(track.age, 0);
  EXPECT_NEAR(track.position.x(), 5.0f, 1e-6);
  EXPECT_NEAR(track.position.y(), 1.0 + kGainY * 0.02, 1e-4);  // 1.0175758
  expectConsistent(track);
}

// B9 regression: without a fit (fewer than fit_order + 1 tracks) the prior is the
// measurement; the former code used zero coefficients (prior y = 0).
TEST(CurbTracker, NewTrackPriorWithoutFitIsMeasurement) {
  TrackerConfig config;
  config.fit_order = 3;
  CurbTracker tracker(config);
  tracker.update({Eigen::Vector2f(0.0f, 0.5f)}, kIdentity);
  tracker.update({Eigen::Vector2f(4.0f, 1.0f)}, kIdentity);
  ASSERT_EQ(tracker.tracks().size(), std::size_t{2});
  const CurbTrack& track = tracker.tracks().back();
  EXPECT_NEAR(track.position.x(), 4.0f, 1e-6);
  EXPECT_NEAR(track.position.y(), 1.0f, 1e-6);
  expectConsistent(track);
}

// Q7: a measurement equidistant to two tracks is associated with the lower index.
TEST(CurbTracker, AssociationTieGoesToLowerIndex) {
  TrackerConfig config;
  config.distance_threshold = 1.0;
  CurbTracker tracker(config);
  tracker.update({Eigen::Vector2f(0.0f, 0.0f), Eigen::Vector2f(0.0f, 1.0f)}, kIdentity);
  tracker.update({Eigen::Vector2f(0.0f, 0.5f)}, kIdentity);
  ASSERT_EQ(tracker.tracks().size(), std::size_t{2});
  EXPECT_NEAR(tracker.tracks()[0].position.y(), kGainY * 0.5, 1e-6);
  EXPECT_EQ(tracker.tracks()[1].position.y(), 1.0f);
}

TEST(CurbTracker, PredictPositionsWithoutTracksIsEmpty) {
  const CurbTracker tracker(TrackerConfig{});
  EXPECT_EQ(tracker.predictPositions(kIdentity).cols(), 0);
}

// The comparison of a new frame with the tracks needs what update() will
// associate the frame with, before update() is called.
TEST(CurbTracker, PredictPositionsEqualsThePredictionOfTheNextUpdate) {
  CurbTracker tracker(TrackerConfig{});
  const Points measurements = {Eigen::Vector2f(0.0f, 0.5f), Eigen::Vector2f(1.0f, 0.6f),
                               Eigen::Vector2f(2.0f, 0.7f)};
  tracker.update(measurements, kIdentity);

  // A forward motion with a turn.
  Eigen::Matrix4f T = translation(-0.5f, 0.1f, 0.0f);
  const float angle = 0.1f;
  T(0, 0) = std::cos(angle);
  T(0, 1) = std::sin(angle);
  T(1, 0) = -std::sin(angle);
  T(1, 1) = std::cos(angle);
  const Eigen::Matrix2Xf predicted = tracker.predictPositions(T);
  ASSERT_EQ(predicted.cols(), 3);
  for (std::size_t i = 0; i < measurements.size(); ++i) {
    const auto col = static_cast<Eigen::Index>(i);
    const Eigen::Vector2f expected =
        T.topLeftCorner<2, 2>() * measurements[i] + T.topRightCorner<2, 1>();
    EXPECT_NEAR(predicted(0, col), expected.x(), 1e-6) << "track " << i;
    EXPECT_NEAR(predicted(1, col), expected.y(), 1e-6) << "track " << i;
  }

  // The tracker is unchanged.
  ASSERT_EQ(tracker.tracks().size(), std::size_t{3});
  for (std::size_t i = 0; i < measurements.size(); ++i) {
    const CurbTrack& track = tracker.tracks()[i];
    EXPECT_EQ(track.position.x(), measurements[i].x()) << "track " << i;
    EXPECT_EQ(track.position.y(), measurements[i].y()) << "track " << i;
    EXPECT_EQ(track.age, 0) << "track " << i;
    expectConsistent(track);
  }
  EXPECT_FALSE(tracker.lastPredictedPositions().has_value());

  tracker.update({}, T);
  ASSERT_TRUE(tracker.lastPredictedPositions().has_value());
  const Eigen::Matrix2Xf& of_update = *tracker.lastPredictedPositions();
  ASSERT_EQ(of_update.cols(), predicted.cols());
  for (Eigen::Index col = 0; col < predicted.cols(); ++col) {
    EXPECT_FLOAT_EQ(predicted(0, col), of_update(0, col)) << "track " << col;
    EXPECT_FLOAT_EQ(predicted(1, col), of_update(1, col)) << "track " << col;
  }
}

// Tracks that the next update() erases are no part of the history.
TEST(CurbTracker, PredictPositionsLeavesOutTracksThatTheNextUpdateErases) {
  TrackerConfig config;
  config.max_track_age = 1;
  CurbTracker tracker(config);
  const Points old_point = {Eigen::Vector2f(1.0f, 1.0f)};
  tracker.update(old_point, kIdentity);
  tracker.update(old_point, kIdentity);
  ASSERT_EQ(tracker.tracks().size(), std::size_t{1});
  EXPECT_EQ(tracker.tracks()[0].age, 1);
  EXPECT_EQ(tracker.predictPositions(kIdentity).cols(), 1);

  // The old track reaches age 2; the second measurement becomes a new track.
  tracker.update({Eigen::Vector2f(1.0f, 1.0f), Eigen::Vector2f(5.0f, 1.0f)}, kIdentity);
  ASSERT_EQ(tracker.tracks().size(), std::size_t{2});
  EXPECT_EQ(tracker.tracks()[0].age, 2);
  EXPECT_EQ(tracker.tracks()[1].age, 0);
  const Eigen::Matrix2Xf predicted = tracker.predictPositions(kIdentity);
  ASSERT_EQ(predicted.cols(), 1);
  EXPECT_NEAR(predicted(0, 0), 5.0f, 1e-6);
  EXPECT_NEAR(predicted(1, 0), 1.0f, 1e-6);

  tracker.update({}, kIdentity);
  ASSERT_TRUE(tracker.lastPredictedPositions().has_value());
  EXPECT_EQ(tracker.lastPredictedPositions()->cols(), 1);
}

TEST(CurbTracker, ResetClearsTracksAndPrediction) {
  CurbTracker tracker(TrackerConfig{});
  tracker.update({Eigen::Vector2f(1.0f, 1.0f)}, kIdentity);
  tracker.update({Eigen::Vector2f(1.0f, 1.0f)}, kIdentity);
  ASSERT_FALSE(tracker.tracks().empty());
  ASSERT_TRUE(tracker.lastPredictedPositions().has_value());
  tracker.reset();
  EXPECT_TRUE(tracker.tracks().empty());
  EXPECT_FALSE(tracker.lastPredictedPositions().has_value());
  EXPECT_EQ(tracker.trackPositions().cols(), 0);
}

}  // namespace
