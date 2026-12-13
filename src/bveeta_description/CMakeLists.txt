cmake_minimum_required(VERSION 3.8)
project(bveeta_description)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)

# Install all resource folders to the package share directory
install(DIRECTORY
  urdf
  meshes
  models
  gazebo
  launch
  config
  rviz
  worlds
  DESTINATION share/${PROJECT_NAME}
  OPTIONAL
)

ament_package()
