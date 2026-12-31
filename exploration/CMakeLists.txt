cmake_minimum_required(VERSION 3.8)
project(exploration)

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# --------------------------------------------------
# Dependencies
# --------------------------------------------------
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(px4_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(octomap REQUIRED)
find_package(octomap_ros REQUIRED)
find_package(octomap_msgs REQUIRED)
find_package(OpenMP REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(std_msgs REQUIRED)

# --------------------------------------------------
# Mapper executable
# --------------------------------------------------
add_executable(mapper_node
  src/mapper_node.cpp
  src/frontier_detector.cpp
  src/frontier_clustering.cpp
  src/viewpoint_generation.cpp
  src/information_gain.cpp
)

# --------------------------------------------------
# Path Planner executable
# --------------------------------------------------
add_executable(path_planner_node
  src/path_planner_node.cpp
  src/astar.cpp
  src/safe_corridor.cpp
  src/path_smoother.cpp
)

# --------------------------------------------------
# Mission Controller executable
# --------------------------------------------------
add_executable(mission_controller_node
  src/mission_controller_node.cpp
)

# --------------------------------------------------
# TF Broadcaster executable
# --------------------------------------------------
add_executable(tf_broadcaster_node
  src/tf_broadcaster_node.cpp
)

# --------------------------------------------------
# Include directories
# --------------------------------------------------
target_include_directories(mapper_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

target_include_directories(path_planner_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

target_include_directories(mission_controller_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

target_include_directories(tf_broadcaster_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

# --------------------------------------------------
# Optimization flags
# --------------------------------------------------
target_compile_options(mapper_node PRIVATE -O3 -flto)
target_link_options(mapper_node PRIVATE -flto)

target_compile_options(path_planner_node PRIVATE -O3 -flto)
target_link_options(path_planner_node PRIVATE -flto)

target_compile_options(mission_controller_node PRIVATE -O3 -flto)
target_link_options(mission_controller_node PRIVATE -flto)

target_compile_options(tf_broadcaster_node PRIVATE -O3 -flto)
target_link_options(tf_broadcaster_node PRIVATE -flto)

# --------------------------------------------------
# ROS 2 dependencies
# --------------------------------------------------
ament_target_dependencies(mapper_node
  rclcpp
  sensor_msgs
  px4_msgs
  tf2
  tf2_ros
  geometry_msgs
  octomap
  octomap_msgs
  std_msgs
  nav_msgs
)

ament_target_dependencies(path_planner_node
  rclcpp
  geometry_msgs
  nav_msgs
  std_msgs
  octomap
  octomap_msgs
)

ament_target_dependencies(mission_controller_node
  rclcpp
  geometry_msgs
  nav_msgs
  std_msgs
  px4_msgs
  tf2
)

ament_target_dependencies(tf_broadcaster_node
  rclcpp
  px4_msgs
  tf2
  tf2_ros
  geometry_msgs
)

# --------------------------------------------------
# Link Libraries
# --------------------------------------------------
target_link_libraries(mapper_node
  octomap
  OpenMP::OpenMP_CXX
)

target_link_libraries(path_planner_node
  octomap
)

# --------------------------------------------------
# Install targets
# --------------------------------------------------
install(TARGETS
  mapper_node
  path_planner_node
  mission_controller_node
  tf_broadcaster_node
  DESTINATION lib/${PROJECT_NAME}
)

install(
  DIRECTORY include/
  DESTINATION include
)

install(
  DIRECTORY config/
  DESTINATION share/${PROJECT_NAME}/config
)

if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/launch")
  install(DIRECTORY launch
    DESTINATION share/${PROJECT_NAME}
  )
endif()

# --------------------------------------------------
# Testing
# --------------------------------------------------
if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()