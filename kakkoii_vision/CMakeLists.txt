cmake_minimum_required(VERSION 3.8)
project(kakkoii_vision)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclpy REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)

add_executable(vision_timer_test src/vision_timer_test.cpp)
ament_target_dependencies(vision_timer_test rclcpp geometry_msgs std_msgs)

install(TARGETS
  vision_timer_test
  DESTINATION lib/${PROJECT_NAME}
)

ament_python_install_package(${PROJECT_NAME})

install(PROGRAMS
  kakkoii_vision/test_mediapipe_publisher_realsense.py
  kakkoii_vision/grasp_vision_publisher_realsense.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
