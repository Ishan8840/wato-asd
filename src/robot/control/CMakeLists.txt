cmake_minimum_required(VERSION 3.10)
project(control)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

# Find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)

# Create the executable directly from the node source
add_executable(control_node src/control_node.cpp)

# Include directories (looks in "include/" for headers)
target_include_directories(control_node PUBLIC include)

# Link the necessary ROS 2 libraries
ament_target_dependencies(control_node 
  rclcpp 
  geometry_msgs 
  nav_msgs
)

# Install the executable
install(TARGETS
  control_node
  DESTINATION lib/${PROJECT_NAME})

# Install config files (if any)
install(DIRECTORY
  config
  DESTINATION share/${PROJECT_NAME})

ament_package()