cmake_minimum_required(VERSION 3.8)
project(kakkoii_escape)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(angles REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)

include_directories(include)

add_executable(escape src/escape_node.cpp)
ament_target_dependencies(escape
  rclcpp
  moveit_ros_planning_interface
  geometry_msgs
  angles
  tf2_geometry_msgs
)

add_executable(chase src/chase_node.cpp)
ament_target_dependencies(chase
  rclcpp
  moveit_ros_planning_interface
  geometry_msgs
  angles
  tf2_geometry_msgs
)

add_executable(carry src/carry_node.cpp)
ament_target_dependencies(carry
  rclcpp
  moveit_ros_planning_interface
  geometry_msgs
  angles
  tf2_geometry_msgs
)

install(TARGETS escape chase carry
  DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY include/
  DESTINATION include
)
install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  # 逃げ先の決め方（ROS 非依存部分）の単体テスト
  ament_add_gtest(test_escape_planner test/test_escape_planner.cpp)
  target_include_directories(test_escape_planner PRIVATE include)
endif()

ament_package()
