cmake_minimum_required(VERSION 3.8)
project(autodth_perception_msgs)

find_package(ament_cmake REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/CliffEdgePoints.msg"
  DEPENDENCIES std_msgs geometry_msgs
)

ament_package()
