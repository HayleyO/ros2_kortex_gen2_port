cmake_minimum_required(VERSION 3.8)
project(kinova_j2s7s300_moveit_config)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
