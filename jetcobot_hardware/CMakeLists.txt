cmake_minimum_required(VERSION 3.8)
project(jetcobot_hardware)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)

include_directories(include)

# ✅ 여기에 SHARED 키워드 추가
add_library(${PROJECT_NAME} SHARED
  src/jetcobot_hardware.cpp
  src/robot_arm.cpp
)

target_include_directories(${PROJECT_NAME}
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
    ${rclcpp_INCLUDE_DIRS}
    ${hardware_interface_INCLUDE_DIRS}
    ${pluginlib_INCLUDE_DIRS}
)

ament_target_dependencies(${PROJECT_NAME}
  rclcpp
  hardware_interface
  pluginlib
)

# 플러그인 등록 (이미 올바름)
pluginlib_export_plugin_description_file(hardware_interface jetcobot_hardware.xml)

ament_export_libraries(${PROJECT_NAME})

install(TARGETS ${PROJECT_NAME}
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(
  DIRECTORY include/
  DESTINATION include
)

install(
  FILES ${CMAKE_CURRENT_SOURCE_DIR}/jetcobot_hardware.xml
  DESTINATION share/${PROJECT_NAME}
)

ament_package()