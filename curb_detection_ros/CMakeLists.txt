cmake_minimum_required(VERSION 3.16)
project(curb_detection_ros)

## C++17 (the core uses std::optional; newer Ceres and GTest releases require it)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(Ceres REQUIRED)
find_package(grid_map_core REQUIRED)

###########
## Build ##
###########

# Vendored kd-tree (BSD-3-Clause, see thirdparty/kdtree/README.md).
# Hidden visibility keeps its kd_* symbols out of the exported symbol table of
# libcurb_detection_core.so.
add_library(curb_detection_kdtree STATIC thirdparty/kdtree/kdtree.cpp)
set_target_properties(curb_detection_kdtree PROPERTIES
  POSITION_INDEPENDENT_CODE ON
  C_VISIBILITY_PRESET hidden
  CXX_VISIBILITY_PRESET hidden
)
target_include_directories(curb_detection_kdtree PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/thirdparty/kdtree)

# ROS-independent core algorithms.
# SHARED is explicit because ament does not enable BUILD_SHARED_LIBS: the
# former ROS1 build shipped libcurb_detection_core.so, and the library is
# exported to downstream packages as curb_detection_ros::curb_detection_core.
add_library(curb_detection_core SHARED
  src/core/config.cpp
  src/core/curb_detector.cpp
  src/core/curb_tracker.cpp
  src/core/dbscan.cpp
  src/core/elevation_preprocessor.cpp
  src/core/feature_extractor.cpp
  src/core/kalman_filter.cpp
  src/core/polynomial.cpp
  src/core/tracking_path.cpp
  src/core/types.cpp
)
# Headers are included as "curb_detection_ros/core/<name>.h" both in this
# source tree and after installation (see the install rules below).
target_include_directories(curb_detection_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
)
# Eigen and grid_map_core are part of the public API (Eigen types everywhere,
# GridMap in the preprocessing interface); the robust-fitting solver and the
# kd-tree are private. Include directories of imported targets are SYSTEM for
# their consumers, so warnings from third-party headers stay out of the
# -Wall -Wextra builds.
target_link_libraries(curb_detection_core
  PUBLIC Eigen3::Eigen grid_map_core::grid_map_core
  PRIVATE curb_detection_kdtree Ceres::ceres
)
target_compile_options(curb_detection_core PRIVATE -Wall -Wextra)

# ROS2 node layer (rclcpp).
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(grid_map_ros REQUIRED)
find_package(grid_map_msgs REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(PCL REQUIRED COMPONENTS common)

# Node layer as a static library, shared by the executable and the node tests;
# not installed. Every target_link_libraries call on it uses the keyword
# signature: ament_target_dependencies uses the keyword signature only when
# PUBLIC is given, and CMake rejects mixing both forms on one target. SYSTEM
# (first argument) keeps warnings from ROS and PCL headers out of the
# -Wall -Wextra build.
add_library(curb_detection_node_lib STATIC
  src/node/curb_detection_node.cpp
  src/node/parameters.cpp
  src/node/visualizer.cpp
)
target_link_libraries(curb_detection_node_lib PUBLIC curb_detection_core ${PCL_LIBRARIES})
target_include_directories(curb_detection_node_lib SYSTEM PUBLIC ${PCL_INCLUDE_DIRS})
ament_target_dependencies(curb_detection_node_lib SYSTEM PUBLIC
  rclcpp
  std_msgs
  sensor_msgs
  nav_msgs
  geometry_msgs
  visualization_msgs
  grid_map_core
  grid_map_ros
  grid_map_msgs
  pcl_conversions
  tf2
  tf2_ros
  tf2_eigen
)
target_compile_options(curb_detection_node_lib PRIVATE -Wall -Wextra)

# Plain signature (no PUBLIC/PRIVATE) for the executable.
add_executable(curb_detection src/curb_detection_main.cpp)
target_link_libraries(curb_detection curb_detection_node_lib)
target_compile_options(curb_detection PRIVATE -Wall -Wextra)

#############
## Install ##
#############

install(TARGETS curb_detection RUNTIME DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

# curb_detection_kdtree is a private static library with hidden symbols that is
# linked into libcurb_detection_core.so, so neither it nor its headers are
# installed.
install(TARGETS curb_detection_core
  EXPORT export_curb_detection_core
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
# Only the core headers are installed, to
# include/curb_detection_ros/curb_detection_ros/core (the per-package include
# directory layout recommended for Humble). Consumers link
# curb_detection_ros::curb_detection_core and keep writing
# #include "curb_detection_ros/core/<name>.h".
install(DIRECTORY include/curb_detection_ros/core
  DESTINATION include/${PROJECT_NAME}/curb_detection_ros
  FILES_MATCHING PATTERN "*.h"
)

ament_export_targets(export_curb_detection_core HAS_LIBRARY_TARGET)
ament_export_dependencies(Eigen3 grid_map_core)

#############
## Testing ##
#############

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  # SKIP_LINKING_MAIN_LIBRARIES keeps the suite's own test/core/main.cpp.
  ament_add_gtest(curb_detection_core_test
    test/core/main.cpp
    test/core/test_dbscan.cpp
    test/core/test_polynomial.cpp
    test/core/test_elevation_preprocessor.cpp
    test/core/test_feature_extractor.cpp
    test/core/test_kalman_filter.cpp
    test/core/test_curb_tracker.cpp
    test/core/test_config.cpp
    test/core/test_tracking_path.cpp
    test/core/test_curb_detector.cpp
    SKIP_LINKING_MAIN_LIBRARIES
  )
  # Plain signature (no PUBLIC/PRIVATE): ament_add_gtest links the test target
  # with the plain form, and CMake rejects mixing both forms on one target.
  target_link_libraries(curb_detection_core_test curb_detection_core)
  target_compile_options(curb_detection_core_test PRIVATE -Wall -Wextra)

  # Node tests: ament_cmake_ros provides ament_add_ros_isolated_gtest, which
  # runs the test with its own ROS_DOMAIN_ID unless one is set (port plan
  # H34). ROS_LOCALHOST_ONLY=1 keeps the test traffic on this machine.
  find_package(ament_cmake_ros REQUIRED)
  ament_add_ros_isolated_gtest(curb_detection_node_test
    test/node/main.cpp
    test/node/test_parameters.cpp
    test/node/test_qos.cpp
    test/node/test_curb_detection_node.cpp
    ENV ROS_LOCALHOST_ONLY=1
    SKIP_LINKING_MAIN_LIBRARIES
    TIMEOUT 120
  )
  # Plain signature, as for the core test.
  target_link_libraries(curb_detection_node_test curb_detection_node_lib)
  target_compile_definitions(curb_detection_node_test PRIVATE
    CURB_DETECTION_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}"
  )
  target_compile_options(curb_detection_node_test PRIVATE -Wall -Wextra)
endif()

ament_package()
