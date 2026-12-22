cmake_minimum_required(VERSION 3.16)
project(mpc_controller)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# Default to the standard Release flags (-O3 -DNDEBUG).
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(nlohmann_json 3.2.0 REQUIRED)
# ROS2 node layer (rclcpp).
find_package(rclcpp REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)

# QP solver, from the ROS package osqp_vendor.
find_package(osqp REQUIRED)

# ROS-independent algorithm library (namespace mpcc): types, typed configuration
# and its JSON loader, arc-length spline, model, integrator, cost, constraints,
# bounds, normalization, the OSQP interface, the SQP loop (Mpcc) and the
# controller state machine (MpccController).
add_library(mpcc_core STATIC
  src/core/types.cpp
  src/core/config_loader.cpp
  src/core/arc_spline.cpp
  src/core/model.cpp
  src/core/integrator.cpp
  src/core/cost.cpp
  src/core/constraints.cpp
  src/core/bounds.cpp
  src/core/normalization.cpp
  src/core/osqp_interface.cpp
  src/core/mpcc.cpp
  src/core/controller.cpp
)
target_include_directories(mpcc_core PUBLIC include)
# No public header needs nlohmann_json (only src/core/config_loader.cpp) or the
# OSQP headers (only src/core/osqp_interface.cpp).
target_link_libraries(mpcc_core
  PUBLIC Eigen3::Eigen
  PRIVATE nlohmann_json::nlohmann_json osqp::osqp
)
target_compile_options(mpcc_core PRIVATE -Wall -Wextra)

# Node layer as a static library, shared by the executable and the node tests;
# not installed (port plan H07). Every target_link_libraries call on it uses
# the keyword signature: ament_target_dependencies uses the keyword signature
# only when PUBLIC is given, and CMake rejects mixing both forms on one target.
# SYSTEM (first argument) keeps warnings from ROS headers out of the
# -Wall -Wextra build.
add_library(mpc_controller_ros STATIC
  src/node/mpc_controller_node.cpp
  src/node/node_config.cpp
  src/node/path_conversion.cpp
  src/node/visualizer.cpp
)
target_link_libraries(mpc_controller_ros PUBLIC mpcc_core)
ament_target_dependencies(mpc_controller_ros SYSTEM PUBLIC
  rclcpp
  ament_index_cpp
  std_msgs
  geometry_msgs
  nav_msgs
  sensor_msgs
  visualization_msgs
)
target_compile_options(mpc_controller_ros PRIVATE -Wall -Wextra)

# Plain signature (no PUBLIC/PRIVATE) for the executable.
add_executable(MPCC src/mpc_controller_main.cpp)
target_link_libraries(MPCC mpc_controller_ros)
target_compile_options(MPCC PRIVATE -Wall -Wextra)

#############
## Install ##
#############

install(TARGETS MPCC RUNTIME DESTINATION lib/${PROJECT_NAME})
# The default config_file is <share>/config/config.json (port plan H16). The
# directory is copied at build time as it is, so configuration files of the
# user that git does not track (the repository ignores *.json) are installed
# as well. launch holds run_mpc.launch.py (H07, H28).
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})

#############
## Testing ##
#############

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  # SKIP_LINKING_MAIN_LIBRARIES keeps the suite's own test/core/main.cpp.
  ament_add_gtest(mpcc_core_test
    test/core/main.cpp
    test/core/test_arc_spline.cpp
    test/core/test_model.cpp
    test/core/test_cost_constraints.cpp
    test/core/test_config_loader.cpp
    test/core/test_osqp_interface.cpp
    test/core/test_mpcc.cpp
    test/core/test_controller.cpp
    SKIP_LINKING_MAIN_LIBRARIES
    TIMEOUT 300
  )
  # Plain signature (no PUBLIC/PRIVATE): ament_add_gtest links the test target
  # with the plain form, and CMake rejects mixing both forms on one target.
  target_link_libraries(mpcc_core_test mpcc_core)
  # The loader and closed-loop tests read the shipped config/example files.
  target_compile_definitions(mpcc_core_test PRIVATE MPCC_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}")
  target_compile_options(mpcc_core_test PRIVATE -Wall -Wextra)

  # Node tests. ament_cmake_ros provides ament_add_ros_isolated_gtest, which
  # runs the test with its own ROS_DOMAIN_ID unless one is set (port plan
  # H34); ROS_LOCALHOST_ONLY=1 keeps the test traffic on this machine. The
  # launch tests (T6) use ${ament_cmake_ros_DIR}/run_test_isolated.py as their
  # RUNNER, so this find_package must stay before both.
  find_package(ament_cmake_ros REQUIRED)
  ament_add_ros_isolated_gtest(mpc_controller_node_test
    test/node/main.cpp
    test/node/test_path_conversion.cpp
    test/node/test_node_config.cpp
    test/node/test_qos.cpp
    test/node/test_mpc_controller_node.cpp
    ENV ROS_LOCALHOST_ONLY=1
    SKIP_LINKING_MAIN_LIBRARIES
    TIMEOUT 120
  )
  # Plain signature, as for the core test.
  target_link_libraries(mpc_controller_node_test mpc_controller_ros)
  # The in-process node test reads the shipped config/example files.
  target_compile_definitions(mpc_controller_node_test PRIVATE
    MPCC_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}"
  )
  target_compile_options(mpc_controller_node_test PRIVATE -Wall -Wextra)

  # Launch tests: they start the node through the installed launch file (or the
  # executable for the invalid-parameter cases). Each one runs with its own
  # ROS_DOMAIN_ID unless one is set, and with ROS_LOCALHOST_ONLY=1 (H34).
  # RUNNER and ENV must come before ARGS: ARGS takes every following value up
  # to the next keyword of add_launch_test (P19).
  find_package(launch_testing_ament_cmake REQUIRED)
  foreach(launch_test
      test_run_mpc_launch.py
      test_mpc_exit_codes.py
      test_mpc_sim_time.py)
    add_launch_test(test/launch/${launch_test}
      RUNNER "${ament_cmake_ros_DIR}/run_test_isolated.py"
      ENV ROS_LOCALHOST_ONLY=1
      ARGS
        "mpc_exe:=$<TARGET_FILE:MPCC>"
        "example_config:=${CMAKE_CURRENT_SOURCE_DIR}/config/example/config.json"
      TIMEOUT 120
    )
  endforeach()
endif()

ament_package()
