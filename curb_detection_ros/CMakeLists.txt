cmake_minimum_required(VERSION 3.10)
project(curb_detection_ros)

## C++17 (required by newer PCL, Ceres and GTest releases)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

find_package(catkin REQUIRED COMPONENTS
  roscpp
  std_msgs
  sensor_msgs
  nav_msgs
  geometry_msgs
  visualization_msgs
  grid_map_core
  grid_map_ros
  grid_map_msgs
  pcl_conversions
  tf2_ros
  tf2_eigen
)
## System dependencies are found with CMake's conventions
find_package(Eigen3 REQUIRED)
find_package(PCL REQUIRED COMPONENTS common)
find_package(Ceres REQUIRED)

catkin_package(
  INCLUDE_DIRS include
  LIBRARIES curb_detection_core
  CATKIN_DEPENDS
    roscpp
    std_msgs
    sensor_msgs
    nav_msgs
    geometry_msgs
    visualization_msgs
    grid_map_core
    grid_map_ros
    grid_map_msgs
    pcl_conversions
    tf2_ros
    tf2_eigen
  DEPENDS EIGEN3
)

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

# ROS-independent core algorithms
set(CURB_DETECTION_EIGEN_INCLUDE_DIRS ${EIGEN3_INCLUDE_DIRS})
if(NOT CURB_DETECTION_EIGEN_INCLUDE_DIRS)
  set(CURB_DETECTION_EIGEN_INCLUDE_DIRS ${EIGEN3_INCLUDE_DIR})
endif()
add_library(curb_detection_core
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
target_include_directories(curb_detection_core PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
# Eigen and grid_map_core are part of the public API (Eigen types everywhere,
# GridMap in the preprocessing interface). SYSTEM keeps warnings from their
# headers out of the -Wall -Wextra builds.
target_include_directories(curb_detection_core SYSTEM PUBLIC
  ${CURB_DETECTION_EIGEN_INCLUDE_DIRS}
  ${grid_map_core_INCLUDE_DIRS}
)
# The robust-fitting solver is a private dependency of the core.
target_include_directories(curb_detection_core SYSTEM PRIVATE ${CERES_INCLUDE_DIRS})
target_link_libraries(curb_detection_core
  PUBLIC ${grid_map_core_LIBRARIES}
  PRIVATE curb_detection_kdtree ${CERES_LIBRARIES}
)
target_compile_options(curb_detection_core PRIVATE -Wall -Wextra)

# ROS node
add_executable(curb_detection
  src/curb_detection_main.cpp
  src/node/curb_detection_node.cpp
  src/node/parameters.cpp
  src/node/visualizer.cpp
)
target_include_directories(curb_detection SYSTEM PRIVATE
  ${catkin_INCLUDE_DIRS}
  ${PCL_INCLUDE_DIRS}
)
target_link_libraries(curb_detection
  curb_detection_core
  ${catkin_LIBRARIES}
  ${PCL_LIBRARIES}
)
target_compile_options(curb_detection PRIVATE -Wall -Wextra)

#############
## Install ##
#############

install(TARGETS curb_detection RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
# curb_detection_kdtree is a private static library with hidden symbols that is
# linked into libcurb_detection_core.so, so neither it nor its headers are
# installed.
install(TARGETS curb_detection_core
  ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  RUNTIME DESTINATION ${CATKIN_GLOBAL_BIN_DESTINATION}
)
install(DIRECTORY include/curb_detection_ros/
  DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION}
  FILES_MATCHING PATTERN "*.h"
)
install(DIRECTORY launch config rviz DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})

if(CATKIN_ENABLE_TESTING)
  catkin_add_gtest(curb_detection_core_test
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
  )
  target_link_libraries(curb_detection_core_test curb_detection_core)
  target_compile_options(curb_detection_core_test PRIVATE -Wall -Wextra)
endif()
