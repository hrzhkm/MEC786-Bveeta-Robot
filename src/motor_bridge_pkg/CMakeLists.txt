cmake_minimum_required(VERSION 3.8)
project(motor_bridge_pkg)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

# ==========================================
# 1. FIND DEPENDENCIES
# ==========================================
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED) # Add if you use Twist messages

# ==========================================
# 2. BUILD TUNING (EXECUTABLE EXPORTS)
# ==========================================
add_executable(motor_bridge src/motor_bridge.cpp)

# Target package dependencies for your executable source file
ament_target_dependencies(motor_bridge
  rclcpp
  std_msgs
  geometry_msgs
)

# ==========================================
# 3. INSTALL RULES (BUILD ARTIFACT EXPORTS)
# ==========================================

# Install binaries (targets) to the package's specific lib directory
install(TARGETS
  motor_bridge
  DESTINATION lib/${PROJECT_NAME}
)

# CRUCIAL: Install the launch directory so ROS2 can find your launch files
install(DIRECTORY
  launch
  DESTINATION share/${PROJECT_NAME}
)

# ==========================================
# 4. AMENT PACKAGING CALL
# ==========================================
ament_package()
