cmake_minimum_required(VERSION 3.5)
project(jetcobot_driver)

find_package(ament_cmake REQUIRED)

# launch 디렉토리 안의 모든 파일 설치
install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()