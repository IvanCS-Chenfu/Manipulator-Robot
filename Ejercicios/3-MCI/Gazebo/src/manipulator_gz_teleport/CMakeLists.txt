cmake_minimum_required(VERSION 3.16)
project(manipulator_gz_teleport)

find_package(ament_cmake REQUIRED)
find_package(gz-sim8 REQUIRED)
find_package(gz-msgs10 REQUIRED)
find_package(gz-transport13 REQUIRED)

add_library(manipulator_gz_teleport SHARED src/joint_teleport.cpp)
target_compile_features(manipulator_gz_teleport PRIVATE cxx_std_17)
target_link_libraries(manipulator_gz_teleport
  gz-sim8::gz-sim8
  gz-msgs10::gz-msgs10
  gz-transport13::gz-transport13)

install(TARGETS manipulator_gz_teleport LIBRARY DESTINATION lib)
ament_package()
