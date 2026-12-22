cmake_minimum_required(VERSION 3.16)
project(curb_sim)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(grid_map_core REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(grid_map_ros REQUIRED)
find_package(grid_map_msgs REQUIRED)
find_package(message_filters REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_eigen REQUIRED)

# ROS-independent parts (command limits, odometry frame, elevation map
# fusion), shared by the nodes and the tests; not installed.
add_library(curb_sim_core STATIC
  src/vehicle_model.cpp
  src/elevation_mapper.cpp
)
target_include_directories(curb_sim_core PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(curb_sim_core PUBLIC Eigen3::Eigen grid_map_core::grid_map_core)
target_compile_options(curb_sim_core PRIVATE -Wall -Wextra)

add_executable(sim_vehicle src/sim_vehicle_node.cpp)
target_link_libraries(sim_vehicle curb_sim_core)
ament_target_dependencies(sim_vehicle rclcpp geometry_msgs nav_msgs tf2_ros)
target_compile_options(sim_vehicle PRIVATE -Wall -Wextra)

add_executable(elevation_map src/elevation_map_node.cpp)
target_link_libraries(elevation_map curb_sim_core)
ament_target_dependencies(elevation_map
  rclcpp sensor_msgs grid_map_core grid_map_ros grid_map_msgs message_filters tf2 tf2_ros tf2_eigen)
target_compile_options(elevation_map PRIVATE -Wall -Wextra)

install(TARGETS sim_vehicle elevation_map RUNTIME DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch meshes models scenarios urdf worlds
  DESTINATION share/${PROJECT_NAME})
# Scenarios, world generation, evaluation and video rendering (Python).
ament_python_install_package(curb_sim_tools)
# ros2 run curb_sim <script> ...; the usage is at the top of each script.
install(PROGRAMS
  scripts/evaluate_run.py
  scripts/make_worlds.py
  scripts/plot_results.py
  scripts/record_frames.py
  scripts/render_demo.py
  scripts/render_video.py
  scripts/stop_after.py
  DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(curb_sim_test
    test/test_vehicle_model.cpp
    test/test_elevation_mapper.cpp
  )
  target_link_libraries(curb_sim_test curb_sim_core)
  target_compile_options(curb_sim_test PRIVATE -Wall -Wextra)

  # Python tests; they create no ROS entities, so they need no isolation.
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_render_video test/test_render_video.py TIMEOUT 120)
  ament_add_pytest_test(test_tools test/test_tools.py TIMEOUT 120)
endif()

ament_package()
