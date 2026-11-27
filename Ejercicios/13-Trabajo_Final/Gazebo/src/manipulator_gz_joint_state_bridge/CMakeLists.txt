cmake_minimum_required(VERSION 3.16)
project(manipulator_gz_joint_state_bridge)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(gz-msgs10 REQUIRED)
find_package(gz-transport13 REQUIRED)

add_executable(gazebo_joint_state_bridge src/gazebo_joint_state_bridge.cpp)
target_compile_features(gazebo_joint_state_bridge PRIVATE cxx_std_17)
ament_target_dependencies(gazebo_joint_state_bridge rclcpp sensor_msgs)
target_link_libraries(gazebo_joint_state_bridge gz-transport13::gz-transport13)

install(TARGETS gazebo_joint_state_bridge
  DESTINATION lib/${PROJECT_NAME})

ament_package()
