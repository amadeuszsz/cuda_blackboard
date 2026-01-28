cmake_minimum_required(VERSION 3.14)
project(cuda_blackboard)

find_package(ament_cmake_auto REQUIRED)
find_package(CUDA)

if(NOT ${CUDA_FOUND})
  message(WARNING "CUDA was not found. The cuda_blackboard package will not be built.")
  return()
endif()

ament_auto_find_build_dependencies()

# Default to C++17
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic -Wunused-function)
endif()

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  find_package(ament_cmake_gtest REQUIRED)
  ament_lint_auto_find_test_dependencies()

  # Unit tests for CudaImage
  ament_add_gtest(test_cuda_image test/test_cuda_image.cpp)
  target_link_libraries(test_cuda_image cuda_blackboard ${CUDA_LIBRARIES})

  # Unit tests for CudaPointCloud2
  ament_add_gtest(test_cuda_pointcloud2 test/test_cuda_pointcloud2.cpp)
  target_link_libraries(test_cuda_pointcloud2 cuda_blackboard ${CUDA_LIBRARIES})

  # Unit tests for CudaBlackboard
  ament_add_gtest(test_cuda_blackboard test/test_cuda_blackboard.cpp)
  target_link_libraries(test_cuda_blackboard cuda_blackboard ${CUDA_LIBRARIES})
endif()

include_directories(
  include
  SYSTEM
  ${CUDA_INCLUDE_DIRS}
)

# Build cuda_blackboard as a shared library with hidden CUDA implementation
# This allows downstream projects to link against it without CUDA dev headers
ament_auto_add_library(cuda_blackboard SHARED
  src/cuda_image.cpp
  src/cuda_pointcloud2.cpp
  src/cuda_blackboard.cpp
  src/cuda_blackboard_publisher.cpp
  src/cuda_blackboard_subscriber.cpp
)

# Note: Symbol visibility settings removed for now
# The original design exposes CUDA headers anyway, so hiding symbols
# doesn't help with CUDA header dependency

target_link_libraries(cuda_blackboard
  ${CUDA_LIBRARIES}
)

####

ament_auto_add_library(cuda_blackboard_publisher_example SHARED
  src/cuda_blackboard_publisher_node.cpp
)

target_link_libraries(cuda_blackboard_publisher_example
  cuda_blackboard
)

rclcpp_components_register_node(cuda_blackboard_publisher_example
  PLUGIN "cuda_blackboard::CudaBlackboardPublisherNode"
  EXECUTABLE cuda_blackboard_publisher_node
)

ament_auto_add_library(cuda_blackboard_subscriber_example SHARED
  src/cuda_blackboard_subscriber_node.cpp
)

target_link_libraries(cuda_blackboard_subscriber_example
  cuda_blackboard
)

rclcpp_components_register_node(cuda_blackboard_subscriber_example
  PLUGIN "cuda_blackboard::CudaBlackboardSubscriberNode"
  EXECUTABLE cuda_blackboard_subscriber_node
)

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

ament_auto_package()

# Set ROS_DISTRO macros
set(ROS_DISTRO $ENV{ROS_DISTRO})
if(${ROS_DISTRO} STREQUAL "rolling")
  add_compile_definitions(ROS_DISTRO_ROLLING)
elseif(${ROS_DISTRO} STREQUAL "foxy")
  add_compile_definitions(ROS_DISTRO_FOXY)
elseif(${ROS_DISTRO} STREQUAL "galactic")
  add_compile_definitions(ROS_DISTRO_GALACTIC)
elseif(${ROS_DISTRO} STREQUAL "humble")
  add_compile_definitions(ROS_DISTRO_HUMBLE)
elseif(${ROS_DISTRO} STREQUAL "jazzy")
  add_compile_definitions(ROS_DISTRO_JAZZY)
endif()
