cmake_minimum_required(VERSION 3.8)
project(jetcobot_ruckig_test)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(trajectory_msgs REQUIRED)

# 기본 테스트 (기존)
add_executable(basic_test src/basic_test.cpp)
target_include_directories(basic_test PRIVATE /opt/ros/jazzy/include)
target_link_libraries(basic_test /opt/ros/jazzy/lib/aarch64-linux-gnu/libruckig.so)

# ROS2 궤적 컨트롤러 (신규)
add_executable(ruckig_trajectory_controller src/ruckig_trajectory_controller.cpp)
target_include_directories(ruckig_trajectory_controller PRIVATE /opt/ros/jazzy/include)
target_link_libraries(ruckig_trajectory_controller /opt/ros/jazzy/lib/aarch64-linux-gnu/libruckig.so)
ament_target_dependencies(ruckig_trajectory_controller rclcpp sensor_msgs trajectory_msgs)

# install 설정
install(TARGETS
  basic_test
  ruckig_trajectory_controller
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
