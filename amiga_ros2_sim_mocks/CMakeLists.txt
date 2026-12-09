cmake_minimum_required(VERSION 3.8)
project(amiga_ros2_sim_mocks)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# Stand-ins for the arm's segmentation and harvest servers that move the
# simulated arm the way the real ones would. They fail the way the real
# servers do, through the behaviour tree's mocks/failure_modes.hpp.
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(kortex_interfaces REQUIRED)
find_package(amiga_ros2_behavior_tree REQUIRED)
find_package(nlohmann_json REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(trajectory_msgs REQUIRED)

add_executable(sim_segment_leaves_server src/sim_segment_leaves_server.cpp)
ament_target_dependencies(sim_segment_leaves_server
  rclcpp
  rclcpp_action
  kortex_interfaces
  amiga_ros2_behavior_tree
  trajectory_msgs
)

add_executable(sim_harvest_fruit_server src/sim_harvest_fruit_server.cpp)
ament_target_dependencies(sim_harvest_fruit_server
  rclcpp
  rclcpp_action
  kortex_interfaces
  amiga_ros2_behavior_tree
  nav_msgs
  sensor_msgs
  std_msgs
  trajectory_msgs
)
target_link_libraries(sim_harvest_fruit_server nlohmann_json::nlohmann_json)

install(TARGETS sim_segment_leaves_server sim_harvest_fruit_server
  DESTINATION lib/${PROJECT_NAME})

ament_package()
