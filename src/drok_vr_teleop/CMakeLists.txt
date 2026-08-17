cmake_minimum_required(VERSION 3.8)
project(drok_vr_teleop)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(drok_arm_kinematics REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)

add_executable(vr_teleop_node
  src/vr_teleop_node.cpp
)

target_include_directories(vr_teleop_node
  PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include
)

ament_target_dependencies(vr_teleop_node
  ament_index_cpp
  geometry_msgs
  rcl_interfaces
  rclcpp
  sensor_msgs
  std_msgs
)

target_link_libraries(vr_teleop_node
  Eigen3::Eigen
  drok_arm_kinematics::drok_arm_kinematics
)

install(
  TARGETS vr_teleop_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

ament_package()
