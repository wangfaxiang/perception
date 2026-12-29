cmake_minimum_required(VERSION 3.5)
project(pointcloud_preprocess)

# Default to C++17
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra)
endif()

# Find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(OpenMP REQUIRED)
find_package(PCL REQUIRED COMPONENTS common filters segmentation)

# 可选 CUDA（GPU 预处理加速）：找不到 CUDA 时自动退回 CPU 实现
find_package(CUDAToolkit QUIET)
if(CUDAToolkit_FOUND)
  include(CheckLanguage)
  check_language(CUDA)
  if(CMAKE_CUDA_COMPILER)
    enable_language(CUDA)
    set(PCP_HAVE_CUDA ON)
    add_compile_definitions(PCP_HAVE_CUDA=1)
    message(STATUS "pointcloud_preprocess: CUDA enabled (${CMAKE_CUDA_COMPILER})")
  else()
    message(STATUS "pointcloud_preprocess: CUDA toolkit found but nvcc not usable, GPU path disabled")
  endif()
else()
  message(STATUS "pointcloud_preprocess: CUDA toolkit not found, GPU path disabled")
endif()

include_directories(${PCL_INCLUDE_DIRS})
include_directories(${EIGEN3_INCLUDE_DIRS})

set(PREPROCESS_SOURCES src/pointcloud_preprocess_node.cpp)
if(PCP_HAVE_CUDA)
  list(APPEND PREPROCESS_SOURCES src/gpu_preprocess.cu)
endif()

# Build the node
add_executable(pointcloud_preprocess_node ${PREPROCESS_SOURCES})

target_include_directories(pointcloud_preprocess_node PRIVATE
  include
)

ament_target_dependencies(pointcloud_preprocess_node
  rclcpp
  sensor_msgs
  pcl_conversions
)

target_link_libraries(pointcloud_preprocess_node
  ${PCL_LIBRARIES}
  OpenMP::OpenMP_CXX
)

if(PCP_HAVE_CUDA)
  set_target_properties(pointcloud_preprocess_node PROPERTIES
    CUDA_STANDARD 17
    CUDA_STANDARD_REQUIRED ON
    CUDA_ARCHITECTURES 86          # RTX 3060 (sm_86)；如换卡请改这里
    CUDA_SEPARABLE_COMPILATION OFF
  )
  target_link_libraries(pointcloud_preprocess_node
    CUDA::cudart
  )
endif()

# Install
install(TARGETS pointcloud_preprocess_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
