cmake_minimum_required(VERSION 3.8)

project(pipeline_rover_description)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY
    urdf
    launch
    worlds
    config
    meshes
    scenarios
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
