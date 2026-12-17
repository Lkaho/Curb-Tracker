#include "curb_detection_ros/node/qos.h"

#include <gtest/gtest.h>

#include <cstddef>

#include <rmw/types.h>

namespace {

/// Expects KeepLast(@p depth), reliable, volatile (the former ROS1 queue semantics, H19).
void expectKeepLastReliableVolatile(const rclcpp::QoS& qos, std::size_t depth) {
  const rmw_qos_profile_t profile = qos.get_rmw_qos_profile();
  EXPECT_EQ(profile.history, RMW_QOS_POLICY_HISTORY_KEEP_LAST);
  EXPECT_EQ(profile.depth, depth);
  EXPECT_EQ(profile.reliability, RMW_QOS_POLICY_RELIABILITY_RELIABLE);
  EXPECT_EQ(profile.durability, RMW_QOS_POLICY_DURABILITY_VOLATILE);
}

TEST(Qos, MatchesBaselineQueues) {
  {
    SCOPED_TRACE("trackingPathQoS");
    expectKeepLastReliableVolatile(curb_detection::trackingPathQoS(), 1);
  }
  {
    SCOPED_TRACE("inputQoS");
    expectKeepLastReliableVolatile(curb_detection::inputQoS(), 1);
  }
  {
    SCOPED_TRACE("markerQoS");
    expectKeepLastReliableVolatile(curb_detection::markerQoS(), 100);
  }
}

}  // namespace
