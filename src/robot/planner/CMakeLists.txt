cmake_minimum_required(VERSION 3.10)
project(planner)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
# Add these message packages!
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)

# We build a single executable node including the header path
add_executable(planner_node src/planner_node.cpp)
target_include_directories(planner_node PUBLIC include)

# Link dependencies
ament_target_dependencies(planner_node 
  rclcpp 
  nav_msgs 
  geometry_msgs
)

install(TARGETS
  planner_node
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY
  config
  DESTINATION share/${PROJECT_NAME})

ament_package()