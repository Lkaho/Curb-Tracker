#include "curb_detection_ros/core/kalman_filter.h"

#include <cmath>

#include <Eigen/Core>
#include <gtest/gtest.h>

namespace {

using curb_detection::KalmanFilter;

/// Filter with the CurbTracker noise model: x0 = (1, 2, 0, 1), R = diag(0, 0.04^2, 0, 0),
/// P0 = R and Q = 0.01 I4.
KalmanFilter makeTrackerLikeFilter() {
  Eigen::VectorXd x0(4);
  x0 << 1.0, 2.0, 0.0, 1.0;
  Eigen::MatrixXd R = Eigen::MatrixXd::Zero(4, 4);
  R(1, 1) = 0.0016;
  const Eigen::MatrixXd Q = 0.01 * Eigen::MatrixXd::Identity(4, 4);
  return KalmanFilter(x0, R, Q, R);
}

TEST(KalmanFilter, StartsWithInitialStateAndCovariance) {
  const KalmanFilter filter = makeTrackerLikeFilter();
  ASSERT_EQ(filter.state().size(), 4);
  EXPECT_EQ(filter.state()(0), 1.0);
  EXPECT_EQ(filter.state()(1), 2.0);
  EXPECT_EQ(filter.state()(2), 0.0);
  EXPECT_EQ(filter.state()(3), 1.0);
  ASSERT_EQ(filter.covariance().rows(), 4);
  ASSERT_EQ(filter.covariance().cols(), 4);
  Eigen::MatrixXd expected = Eigen::MatrixXd::Zero(4, 4);
  expected(1, 1) = 0.0016;
  EXPECT_TRUE(filter.covariance() == expected);
}

TEST(KalmanFilter, IdentityPredictAddsProcessNoiseOnly) {
  KalmanFilter filter = makeTrackerLikeFilter();
  const Eigen::VectorXd& x = filter.predict(Eigen::MatrixXd::Identity(4, 4));
  EXPECT_NEAR(x(0), 1.0, 1e-12);
  EXPECT_NEAR(x(1), 2.0, 1e-12);
  EXPECT_NEAR(x(2), 0.0, 1e-12);
  EXPECT_NEAR(x(3), 1.0, 1e-12);
  const Eigen::MatrixXd expected = Eigen::Vector4d(0.01, 0.0116, 0.01, 0.01).asDiagonal();
  EXPECT_LT((filter.covariance() - expected).cwiseAbs().maxCoeff(), 1e-12);
}

// Caller contract: R is zero in the x, z and w directions, so after an update the
// covariance is (numerically) zero there. The predict before the update adds Q,
// which keeps S = P + R invertible; a second update needs another predict first.
TEST(KalmanFilter, UpdateAfterPredictLeavesSingularCovariance) {
  KalmanFilter filter = makeTrackerLikeFilter();
  filter.predict(Eigen::MatrixXd::Identity(4, 4));
  Eigen::VectorXd z(4);
  z << 1.1, 2.1, 0.0, 1.0;
  const Eigen::VectorXd& x = filter.update(Eigen::MatrixXd::Identity(4, 4), z);
  const double gain_y = 0.0116 / 0.0132;  // P_yy / (P_yy + R_yy)
  EXPECT_NEAR(x(0), 1.1, 1e-12);
  EXPECT_NEAR(x(1), 2.0 + 0.1 * gain_y, 1e-12);
  EXPECT_NEAR(x(2), 0.0, 1e-12);
  EXPECT_NEAR(x(3), 1.0, 1e-12);
  const Eigen::MatrixXd& P = filter.covariance();
  EXPECT_NEAR(P(1, 1), 0.0116 * (1.0 - gain_y), 1e-12);
  EXPECT_LT(std::abs(P(0, 0)), 1e-12);
  EXPECT_LT(std::abs(P(2, 2)), 1e-12);
  EXPECT_LT(std::abs(P(3, 3)), 1e-12);
  EXPECT_TRUE(x.allFinite());
}

TEST(KalmanFilter, PredictAppliesTransitionMatrix) {
  KalmanFilter filter = makeTrackerLikeFilter();
  Eigen::MatrixXd A = Eigen::MatrixXd::Identity(4, 4);
  A(0, 3) = 0.5;
  A(1, 3) = -0.25;
  const Eigen::VectorXd& x = filter.predict(A);
  EXPECT_NEAR(x(0), 1.5, 1e-12);
  EXPECT_NEAR(x(1), 1.75, 1e-12);
  EXPECT_NEAR(x(2), 0.0, 1e-12);
  EXPECT_NEAR(x(3), 1.0, 1e-12);
  EXPECT_EQ(&x, &filter.state());
}

// Measurement dimension m = 1 differs from the state dimension n = 2.
TEST(KalmanFilter, UpdateWithFewerMeasurementsThanStates) {
  Eigen::VectorXd x0(2);
  x0 << 0.0, 0.0;
  const Eigen::MatrixXd R = Eigen::MatrixXd::Identity(1, 1);
  KalmanFilter filter(x0, Eigen::MatrixXd::Identity(2, 2), Eigen::MatrixXd::Zero(2, 2), R);
  Eigen::MatrixXd H(1, 2);
  H << 1.0, 0.0;
  Eigen::VectorXd z(1);
  z << 2.0;
  const Eigen::VectorXd& x = filter.update(H, z);
  // S = 2, K = (0.5, 0).
  EXPECT_NEAR(x(0), 1.0, 1e-12);
  EXPECT_NEAR(x(1), 0.0, 1e-12);
  EXPECT_NEAR(filter.covariance()(0, 0), 0.5, 1e-12);
  EXPECT_NEAR(filter.covariance()(1, 1), 1.0, 1e-12);
  EXPECT_NEAR(filter.covariance()(0, 1), 0.0, 1e-12);
  EXPECT_NEAR(filter.covariance()(1, 0), 0.0, 1e-12);
}

}  // namespace
