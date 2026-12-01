cmake_minimum_required(VERSION 3.8)
project(manipulator_joint_trajectory)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(trajectory_msgs REQUIRED)

add_library(gen_tray_pol3 src/gen_tray_pol3.cpp)
target_include_directories(gen_tray_pol3 PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_compile_features(gen_tray_pol3 PUBLIC cxx_std_17)

add_executable(trajectory_generator src/trajectory_generator.cpp)
ament_target_dependencies(trajectory_generator
  rclcpp sensor_msgs std_msgs trajectory_msgs)
target_link_libraries(trajectory_generator gen_tray_pol3)

ament_python_install_package(${PROJECT_NAME})

install(TARGETS gen_tray_pol3 trajectory_generator
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})
install(PROGRAMS
  scripts/controller
  scripts/gui
  scripts/plot_log
  DESTINATION lib/${PROJECT_NAME})

ament_export_include_directories(include)
ament_export_libraries(gen_tray_pol3)
ament_package()
