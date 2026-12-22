#include "mpc_controller/node/qos.h"

#include <gtest/gtest.h>

#include <cstddef>

#include <rmw/types.h>

namespace {

// Expects KeepLast(depth), reliable, volatile (the former ROS1 queue semantics, H19).
void expectKeepLastReliableVolatile(const rclcpp::QoS& qos, std::size_t depth) {
  const rmw_qos_profile_t profile = qos.get_rmw_qos_profile();
  EXPECT_EQ(profile.history, RMW_QOS_POLICY_HISTORY_KEEP_LAST);
  EXPECT_EQ(profile.depth, depth);
  EXPECT_EQ(profile.reliability, RMW_QOS_POLICY_RELIABILITY_RELIABLE);
  EXPECT_EQ(profile.durability, RMW_QOS_POLICY_DURABILITY_VOLATILE);
}

TEST(Qos, MatchesBaselineQueues) {
  {
    // The values are the constants of curb_detection::trackingPathQoS(), the
    // publisher side of the /tracking_path contract. The compatibility of both
    // ends is tested end to end by the contract test (port plan T7).
    SCOPED_TRACE("trackingPathQoS");
    expectKeepLastReliableVolatile(mpc_controller::trackingPathQoS(), 1);
  }
  {
    SCOPED_TRACE("odometryQoS");
    expectKeepLastReliableVolatile(mpc_controller::odometryQoS(), 1);
  }
  {
    SCOPED_TRACE("commandQoS");
    expectKeepLastReliableVolatile(mpc_controller::commandQoS(), 200);
  }
  {
    SCOPED_TRACE("markerQoS");
    expectKeepLastReliableVolatile(mpc_controller::markerQoS(), 100);
  }
}

}  // namespace
