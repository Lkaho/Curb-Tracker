#include "mpc_controller/node/node_config.h"

#include <filesystem>

#include <ament_index_cpp/get_package_prefix.hpp>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <rclcpp/exceptions/exceptions.hpp>

#include "mpc_controller/core/config_loader.h"

namespace mpc_controller {

namespace {

using Descriptor = rcl_interfaces::msg::ParameterDescriptor;

constexpr char kConfigFileName[] = "config_file";
constexpr char kMapFrameIdName[] = "map_frame_id";

// Descriptor of one parameter (port plan H12). The parameters are read only
// once, at startup, so they are read-only; no range is set.
Descriptor makeDescriptor(const std::string& description, const std::string& constraints) {
  Descriptor descriptor;
  descriptor.description = description;
  descriptor.additional_constraints = constraints;
  descriptor.read_only = true;
  return descriptor;
}

// Name of a parameter in error messages, e.g. "/mpc_node.config_file".
std::string qualifiedName(const rclcpp::Node& node, const std::string& name) {
  return std::string(node.get_fully_qualified_name()) + "." + name;
}

// Declares a string parameter and returns its value. Throws mpcc::ConfigError
// if the parameter is given with another type, as the former ROS1 node did.
std::string declareString(rclcpp::Node& node, const std::string& name,
                          const std::string& default_value, const Descriptor& descriptor) {
  try {
    return node.declare_parameter<std::string>(name, default_value, descriptor);
  } catch (const rclcpp::exceptions::InvalidParameterTypeException&) {
    throw mpcc::ConfigError("ROS parameter " + qualifiedName(node, name) + " must be a string");
  }
}

}  // namespace

std::string packageShareDirectory() {
  try {
    return ament_index_cpp::get_package_share_directory("mpc_controller");
  } catch (const ament_index_cpp::PackageNotFoundError&) {
    return std::string();
  }
}

NodeConfig loadNodeConfig(rclcpp::Node& node, const std::string& share_dir) {
  NodeConfig config;

  // Whether a value is given (parameter file, --ros-args -p or NodeOptions);
  // checked before the declaration, which would fill in the default.
  const bool config_file_given =
      node.get_node_parameters_interface()->get_parameter_overrides().count(kConfigFileName) != 0;
  const std::string config_file = declareString(
      node, kConfigFileName, share_dir.empty() ? std::string() : share_dir + "/config/config.json",
      makeDescriptor("JSON configuration of the controller (config.json, which names the model, "
                     "cost, bounds and normalization files). Default: config/config.json in the "
                     "share directory of mpc_controller.",
                     "Absolute path, or a path relative to the share directory of mpc_controller "
                     "(never to the working directory); must not be empty."));
  if (share_dir.empty() &&
      (!config_file_given || !std::filesystem::path(config_file).is_absolute())) {
    throw mpcc::ConfigError(
        "The share directory of mpc_controller was not found "
        "(ament_index_cpp::get_package_share_directory); set the ROS parameter " +
        qualifiedName(node, kConfigFileName) + " to the absolute path of config.json");
  }
  // An empty value is rejected here with mpcc::ConfigError.
  config.config_file = mpcc::resolveConfigFilePath(config_file, share_dir);

  config.map_frame_id = declareString(
      node, kMapFrameIdName, "odom",
      makeDescriptor("Frame of the markers predict_path, reference and project_state. Default: "
                     "odom.",
                     "String; used as is, not validated."));
  return config;
}

}  // namespace mpc_controller
