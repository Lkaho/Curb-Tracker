#include "mpc_controller/node/node_config.h"

#include <gtest/gtest.h>

#include <memory>
#include <string>
#include <vector>

#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <rcl_interfaces/msg/parameter_type.hpp>
#include <rclcpp/rclcpp.hpp>

#include "mpc_controller/core/config_loader.h"

// Parameter loading on plain rclcpp::Node instances (no MpcControllerNode), one
// node name per test case, with the injected share directory /tmp/mpc_share;
// port plan 2.3, 4.3, H11, H16, H17.

namespace {

using mpc_controller::loadNodeConfig;
using mpc_controller::NodeConfig;

const char kShareDir[] = "/tmp/mpc_share";

std::shared_ptr<rclcpp::Node> makeNode(const std::string& name,
                                       const std::vector<rclcpp::Parameter>& overrides = {}) {
  return std::make_shared<rclcpp::Node>(name, rclcpp::NodeOptions().parameter_overrides(overrides));
}

// Returns what() of the mpcc::ConfigError thrown by loadNodeConfig(), or "" (and fails).
std::string loadError(rclcpp::Node& node, const std::string& share_dir) {
  try {
    loadNodeConfig(node, share_dir);
  } catch (const mpcc::ConfigError& e) {
    return e.what();
  }
  ADD_FAILURE() << "loadNodeConfig() did not throw mpcc::ConfigError";
  return std::string();
}

void expectContains(const std::string& text, const std::string& part) {
  EXPECT_NE(text.find(part), std::string::npos)
      << "'" << text << "' does not contain '" << part << "'";
}

TEST(NodeConfig, DefaultsUseShareDirectory) {
  const auto node = makeNode("mpc_config_defaults");
  const NodeConfig config = loadNodeConfig(*node, kShareDir);
  EXPECT_EQ(config.config_file, "/tmp/mpc_share/config/config.json");
  EXPECT_EQ(config.map_frame_id, "odom");
}

TEST(NodeConfig, RelativeConfigFileIsResolvedAgainstShareDirectory) {
  const auto node = makeNode("mpc_config_relative", {{"config_file", "custom/my.json"}});
  EXPECT_EQ(loadNodeConfig(*node, kShareDir).config_file, "/tmp/mpc_share/custom/my.json");
}

TEST(NodeConfig, AbsoluteConfigFileIsNormalized) {
  const auto node = makeNode("mpc_config_absolute",
                             {{"config_file", "/tmp/a/../b/./c.json"}, {"map_frame_id", "map"}});
  const NodeConfig config = loadNodeConfig(*node, kShareDir);
  EXPECT_EQ(config.config_file, "/tmp/b/c.json");
  EXPECT_EQ(config.map_frame_id, "map");
}

TEST(NodeConfig, EmptyConfigFileIsRejected) {
  const auto node = makeNode("mpc_config_empty", {{"config_file", ""}});
  // Rejected by mpcc::resolveConfigFilePath, as in the former ROS1 node.
  expectContains(loadError(*node, kShareDir), "the configuration file path is empty");
}

TEST(NodeConfig, NonStringConfigFileIsRejected) {
  const auto node = makeNode("mpc_config_int_file", {{"config_file", 42}});
  const std::string error = loadError(*node, kShareDir);
  expectContains(error, "/mpc_config_int_file.config_file");
  expectContains(error, "must be a string");
}

TEST(NodeConfig, NonStringMapFrameIdIsRejected) {
  const auto node = makeNode("mpc_config_int_frame", {{"map_frame_id", 7}});
  const std::string error = loadError(*node, kShareDir);
  expectContains(error, "/mpc_config_int_frame.map_frame_id");
  expectContains(error, "must be a string");
}

TEST(NodeConfig, MissingShareDirectoryWithoutConfigFileIsRejected) {
  const auto node = makeNode("mpc_config_no_share_absent");
  const std::string error = loadError(*node, "");
  expectContains(error, "share directory of mpc_controller");
  expectContains(error, "/mpc_config_no_share_absent.config_file");
}

TEST(NodeConfig, MissingShareDirectoryWithRelativeConfigFileIsRejected) {
  const auto node = makeNode("mpc_config_no_share_relative", {{"config_file", "config.json"}});
  const std::string error = loadError(*node, "");
  expectContains(error, "share directory of mpc_controller");
  expectContains(error, "/mpc_config_no_share_relative.config_file");
}

TEST(NodeConfig, MissingShareDirectoryWithAbsoluteConfigFileWorks) {
  const auto node = makeNode("mpc_config_no_share_absolute", {{"config_file", "/tmp/x/../c.json"}});
  const NodeConfig config = loadNodeConfig(*node, "");
  EXPECT_EQ(config.config_file, "/tmp/c.json");
  EXPECT_EQ(config.map_frame_id, "odom");
}

TEST(NodeConfig, DescriptorsAreReadOnlyStrings) {
  const auto node = makeNode("mpc_config_descriptors");
  loadNodeConfig(*node, kShareDir);
  const std::vector<std::string> names = {"config_file", "map_frame_id"};
  for (const std::string& name : names) {
    SCOPED_TRACE(name);
    const rcl_interfaces::msg::ParameterDescriptor descriptor = node->describe_parameter(name);
    EXPECT_EQ(descriptor.name, name);
    EXPECT_EQ(descriptor.type, rcl_interfaces::msg::ParameterType::PARAMETER_STRING);
    EXPECT_TRUE(descriptor.read_only);
    EXPECT_FALSE(descriptor.description.empty());
    EXPECT_FALSE(descriptor.additional_constraints.empty());
    EXPECT_TRUE(descriptor.integer_range.empty());
    EXPECT_TRUE(descriptor.floating_point_range.empty());
  }
}

// colcon test puts the install prefix of the package on AMENT_PREFIX_PATH (port
// plan P6); a manual run needs the sourced install/setup.bash.
TEST(NodeConfig, PackageShareDirectoryIsFound) {
  const std::string share = mpc_controller::packageShareDirectory();
  const std::string suffix = "/share/mpc_controller";
  ASSERT_GE(share.size(), suffix.size()) << share;
  EXPECT_EQ(share.substr(share.size() - suffix.size()), suffix) << share;
}

}  // namespace
