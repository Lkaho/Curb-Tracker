#include "mpc_controller/node/mpc_controller_node.h"

#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <set>
#include <string>
#include <vector>

#include <builtin_interfaces/msg/time.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <visualization_msgs/msg/marker.hpp>

#include "mpc_controller/core/config_loader.h"

#ifndef MPCC_SOURCE_DIR
#error "MPCC_SOURCE_DIR must be defined as the source directory of mpc_controller"
#endif

// MpcControllerNode in one process (port plan 10.3): the closed loop from
// synthetic odometry and a straight tracking path to commands and markers,
// configuration errors and the interface summary. Together with the launch
// tests (port plan T6), which take over its launch-level assertions (command
// rate, exit codes), it replaces the former ROS1 smoke test.
//
// No test publishes on /cmd_vel (H34): every node that is spun has /cmd_vel
// remapped to /mpc_test/cmd_vel.

namespace {

using geometry_msgs::msg::Twist;
using nav_msgs::msg::Odometry;
using sensor_msgs::msg::PointCloud2;
using visualization_msgs::msg::Marker;
using SteadyClock = std::chrono::steady_clock;

const char kExampleConfig[] = MPCC_SOURCE_DIR "/config/example/config.json";
const char kFrame[] = "test_map";
constexpr double kInitialVelocity = 0.3;  // config/example/model.json
// Commands checked in the closed loop: 1 s of control at the 20 Hz timer rate.
constexpr std::size_t kMinCommands = 20;

// Node options of MpcControllerNode: the given config_file, map_frame_id
// test_map and, if remap is true, the three absolute topics remapped to test
// names.
rclcpp::NodeOptions mpcOptions(const std::string& config_file, bool remap) {
  rclcpp::NodeOptions options;
  options.parameter_overrides({{"config_file", config_file}, {"map_frame_id", kFrame}});
  if (remap) {
    options.arguments({"--ros-args", "-r", "/cmd_vel:=/mpc_test/cmd_vel", "-r",
                       "/odometry/filtered:=/mpc_test/odom", "-r",
                       "/tracking_path:=/mpc_test/tracking_path"});
  }
  return options;
}

void expectContains(const std::string& text, const std::string& part) {
  EXPECT_NE(text.find(part), std::string::npos)
      << "'" << text << "' does not contain '" << part << "'";
}

// Returns what() of the mpcc::ConfigError thrown by the constructor, or "" (and fails).
std::string constructionError(const rclcpp::NodeOptions& options, const std::string& share_dir) {
  try {
    std::make_shared<mpc_controller::MpcControllerNode>(options, share_dir);
  } catch (const mpcc::ConfigError& e) {
    return e.what();
  }
  ADD_FAILURE() << "MpcControllerNode() did not throw mpcc::ConfigError";
  return std::string();
}

// Robot at (0, -0.8) heading along +x: 0.8 m to the right of the path.
Odometry makeOdometry() {
  Odometry odom;
  odom.header.frame_id = kFrame;
  odom.pose.pose.position.x = 0.0;
  odom.pose.pose.position.y = -0.8;
  odom.pose.pose.position.z = 0.0;
  odom.pose.pose.orientation.w = 1.0;
  return odom;
}

// Straight path y = 0, x = -2 ... 10 every 0.05 m (241 points), x/y/z FLOAT32.
PointCloud2 makePath() {
  constexpr int kPoints = 241;
  PointCloud2 cloud;
  cloud.header.frame_id = kFrame;
  sensor_msgs::PointCloud2Modifier modifier(cloud);
  modifier.setPointCloud2FieldsByString(1, "xyz");
  modifier.resize(kPoints);
  sensor_msgs::PointCloud2Iterator<float> it_x(cloud, "x");
  sensor_msgs::PointCloud2Iterator<float> it_y(cloud, "y");
  sensor_msgs::PointCloud2Iterator<float> it_z(cloud, "z");
  for (int i = 0; i < kPoints; ++i, ++it_x, ++it_y, ++it_z) {
    *it_x = static_cast<float>(-2.0 + 0.05 * i);
    *it_y = 0.0F;
    *it_z = 0.0F;
  }
  return cloud;
}

std::int64_t nanoseconds(const builtin_interfaces::msg::Time& stamp) {
  return rclcpp::Time(stamp).nanoseconds();
}

// The remapped controller node and a driver node in one SingleThreadedExecutor
// that is spun from the test thread.
//
// The driver subscribes to /mpc_test/cmd_vel, the real /cmd_vel and the three
// marker topics (reliable, depth 100, so that no message is lost between two
// executor turns) and, once started, publishes the odometry at 50 Hz and the
// path at 2 Hz from wall timers.
class Rig {
 public:
  Rig()
      : mpc_(std::make_shared<mpc_controller::MpcControllerNode>(mpcOptions(kExampleConfig, true))),
        driver_(std::make_shared<rclcpp::Node>("mpc_controller_test_driver")),
        odom_msg_(makeOdometry()),
        path_msg_(makePath()) {
    const rclcpp::QoS output_qos = rclcpp::QoS(rclcpp::KeepLast(100)).reliable();
    cmd_sub_ = driver_->create_subscription<Twist>(
        "/mpc_test/cmd_vel", output_qos,
        [this](Twist::ConstSharedPtr msg) { commands_.push_back(*msg); });
    real_cmd_sub_ = driver_->create_subscription<Twist>(
        "/cmd_vel", output_qos,
        [this](Twist::ConstSharedPtr msg) { real_commands_.push_back(*msg); });
    reference_sub_ = driver_->create_subscription<Marker>(
        "/reference", output_qos,
        [this](Marker::ConstSharedPtr msg) { reference_.push_back(*msg); });
    predict_path_sub_ = driver_->create_subscription<Marker>(
        "/predict_path", output_qos,
        [this](Marker::ConstSharedPtr msg) { predict_path_.push_back(*msg); });
    project_state_sub_ = driver_->create_subscription<Marker>(
        "/project_state", output_qos,
        [this](Marker::ConstSharedPtr msg) { project_state_.push_back(*msg); });

    const rclcpp::QoS input_qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable();
    odom_pub_ = driver_->create_publisher<Odometry>("/mpc_test/odom", input_qos);
    path_pub_ = driver_->create_publisher<PointCloud2>("/mpc_test/tracking_path", input_qos);

    executor_.add_node(mpc_);
    executor_.add_node(driver_);
  }

  Rig(const Rig&) = delete;
  Rig& operator=(const Rig&) = delete;

  const std::vector<Twist>& commands() const { return commands_; }
  const std::vector<Twist>& realCommands() const { return real_commands_; }
  const std::vector<Marker>& reference() const { return reference_; }
  const std::vector<Marker>& predictPath() const { return predict_path_; }
  const std::vector<Marker>& projectState() const { return project_state_; }
  // Stamps [ns] of all published paths.
  const std::set<std::int64_t>& pathStamps() const { return path_stamps_; }

  // Spins until the driver's subscriptions see the controller's publishers
  // (except the real /cmd_vel, which nobody publishes) and the controller's
  // subscriptions see the driver's publishers; false if this did not happen
  // within 10 s.
  bool waitForMatching() {
    return spinUntil(
        [this] {
          return cmd_sub_->get_publisher_count() >= 1 &&
                 reference_sub_->get_publisher_count() >= 1 &&
                 predict_path_sub_->get_publisher_count() >= 1 &&
                 project_state_sub_->get_publisher_count() >= 1 &&
                 odom_pub_->get_subscription_count() >= 1 &&
                 path_pub_->get_subscription_count() >= 1;
        },
        SteadyClock::now() + std::chrono::seconds(10));
  }

  // Starts the odometry (50 Hz) and path (2 Hz) wall timers of the driver,
  // both stamped with the current time.
  void startPublishing() {
    odom_timer_ = driver_->create_wall_timer(std::chrono::milliseconds(20), [this] {
      odom_msg_.header.stamp = driver_->now();
      odom_pub_->publish(odom_msg_);
    });
    path_timer_ = driver_->create_wall_timer(std::chrono::milliseconds(500), [this] {
      path_msg_.header.stamp = driver_->now();
      path_stamps_.insert(nanoseconds(path_msg_.header.stamp));
      path_pub_->publish(path_msg_);
    });
  }

  // Spins until done returns true; false if it did not before deadline.
  bool spinUntil(const std::function<bool()>& done, SteadyClock::time_point deadline) {
    while (!done()) {
      if (SteadyClock::now() >= deadline) {
        return false;
      }
      executor_.spin_once(std::chrono::milliseconds(10));
    }
    return true;
  }

 private:
  std::shared_ptr<mpc_controller::MpcControllerNode> mpc_;
  std::shared_ptr<rclcpp::Node> driver_;
  Odometry odom_msg_;
  PointCloud2 path_msg_;

  rclcpp::Subscription<Twist>::SharedPtr cmd_sub_;
  rclcpp::Subscription<Twist>::SharedPtr real_cmd_sub_;
  rclcpp::Subscription<Marker>::SharedPtr reference_sub_;
  rclcpp::Subscription<Marker>::SharedPtr predict_path_sub_;
  rclcpp::Subscription<Marker>::SharedPtr project_state_sub_;
  rclcpp::Publisher<Odometry>::SharedPtr odom_pub_;
  rclcpp::Publisher<PointCloud2>::SharedPtr path_pub_;
  rclcpp::TimerBase::SharedPtr odom_timer_;
  rclcpp::TimerBase::SharedPtr path_timer_;

  std::vector<Twist> commands_;
  std::vector<Twist> real_commands_;
  std::vector<Marker> reference_;
  std::vector<Marker> predict_path_;
  std::vector<Marker> project_state_;
  std::set<std::int64_t> path_stamps_;

  // Declared after the nodes, so that it is destroyed first.
  rclcpp::executors::SingleThreadedExecutor executor_;
};

void expectFrames(const std::vector<Marker>& markers, const std::string& topic) {
  for (const Marker& marker : markers) {
    EXPECT_EQ(marker.header.frame_id, kFrame) << "marker on " << topic;
  }
}

// reference and predict_path carry the stamp of the path they were computed from.
void expectPathStamps(const std::vector<Marker>& markers, const std::set<std::int64_t>& stamps,
                      const std::string& topic) {
  for (const Marker& marker : markers) {
    EXPECT_EQ(stamps.count(nanoseconds(marker.header.stamp)), 1u)
        << "marker on " << topic << " has a stamp of no published path";
  }
}

TEST(MpcControllerNode, PublishesFiniteCommandsAndMarkers) {
  Rig rig;
  ASSERT_TRUE(rig.waitForMatching()) << "the test endpoints did not match within 10 s";

  rig.startPublishing();
  const SteadyClock::time_point start = SteadyClock::now();
  ASSERT_TRUE(
      rig.spinUntil([&rig] { return !rig.commands().empty(); }, start + std::chrono::seconds(15)))
      << "no command on /mpc_test/cmd_vel within 15 s";
  ASSERT_TRUE(rig.spinUntil(
      [&rig] {
        return rig.commands().size() >= kMinCommands && !rig.reference().empty() &&
               !rig.predictPath().empty() && !rig.projectState().empty();
      },
      start + std::chrono::seconds(20)))
      << "within 20 s: commands " << rig.commands().size() << ", reference "
      << rig.reference().size() << ", predict_path " << rig.predictPath().size()
      << ", project_state " << rig.projectState().size();
  RecordProperty("commands", static_cast<int>(rig.commands().size()));

  for (const Twist& cmd : rig.commands()) {
    EXPECT_TRUE(std::isfinite(cmd.linear.x)) << cmd.linear.x;
    EXPECT_TRUE(std::isfinite(cmd.angular.z)) << cmd.angular.z;
    // The command never drops below initial_velocity (P3).
    EXPECT_GE(cmd.linear.x, kInitialVelocity - 1e-9);
  }
  EXPECT_EQ(rig.realCommands().size(), 0u) << "/cmd_vel is remapped to /mpc_test/cmd_vel";

  expectFrames(rig.reference(), "/reference");
  expectFrames(rig.predictPath(), "/predict_path");
  expectFrames(rig.projectState(), "/project_state");
  expectPathStamps(rig.reference(), rig.pathStamps(), "/reference");
  expectPathStamps(rig.predictPath(), rig.pathStamps(), "/predict_path");
  // project_state is stamped with the node clock (H27).
  for (const Marker& marker : rig.projectState()) {
    EXPECT_GT(nanoseconds(marker.header.stamp), 0);
  }
}

TEST(MpcControllerNode, MissingConfigFileThrows) {
  const std::string missing = "/nonexistent/mpc_controller_test/config.json";
  const rclcpp::NodeOptions options = mpcOptions(missing, true);
  EXPECT_THROW(std::make_shared<mpc_controller::MpcControllerNode>(options), mpcc::ConfigError);
  expectContains(constructionError(options, mpc_controller::packageShareDirectory()), missing);
}

// With no share directory, config_file must be given as an absolute path (H17).
TEST(MpcControllerNode, MissingShareDirectoryThrows) {
  const std::string error = constructionError(rclcpp::NodeOptions(), "");
  expectContains(error, "share directory of mpc_controller");
  expectContains(error, "/mpc_node.config_file");
}

TEST(MpcControllerNode, InterfaceSummaryNamesTopics) {
  {
    // Default topic names. This node is never spun and never added to an
    // executor, so its timer cannot fire and nothing is published on /cmd_vel.
    const auto node =
        std::make_shared<mpc_controller::MpcControllerNode>(mpcOptions(kExampleConfig, false));
    EXPECT_EQ(node->interfaceSummary(),
              "subscribes /odometry/filtered (nav_msgs/Odometry), /tracking_path "
              "(sensor_msgs/PointCloud2); publishes /cmd_vel (geometry_msgs/Twist), markers "
              "/predict_path, /reference, /project_state");
  }
  {
    // A separate scope, so that the two nodes never exist at the same time.
    const auto node =
        std::make_shared<mpc_controller::MpcControllerNode>(mpcOptions(kExampleConfig, true));
    const std::string summary = node->interfaceSummary();
    expectContains(summary, "subscribes /mpc_test/odom (nav_msgs/Odometry), ");
    expectContains(summary, "/mpc_test/tracking_path (sensor_msgs/PointCloud2)");
    expectContains(summary, "publishes /mpc_test/cmd_vel (geometry_msgs/Twist)");
    expectContains(summary, "markers /predict_path, /reference, /project_state");
  }
}

}  // namespace
