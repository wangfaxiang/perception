cmake_minimum_required(VERSION 3.8)
project(lidar_status_monitor)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra)
endif()

# Find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)

# 监测节点：订阅雷达心跳，周期发布数据流是否存活（std_msgs/Bool）
add_executable(lidar_status_monitor_node
  src/lidar_status_monitor_node.cpp
)

ament_target_dependencies(lidar_status_monitor_node
  rclcpp
  std_msgs
)

# Install
install(TARGETS
  lidar_status_monitor_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
