cmake_minimum_required(VERSION 3.8)
project(armor_detector)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# C++17 is required for TensorRT
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(image_transport REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(auto_aim_interfaces REQUIRED)
find_package(OpenCV REQUIRED)
find_package(CUDA REQUIRED)

# Find TensorRT
# TensorRT is typically installed in /usr/local/tensorrt or /usr
# Adjust these paths according to your TensorRT installation
set(TensorRT_ROOT "/usr/local/tensorrt" CACHE PATH "TensorRT installation directory")

find_path(TensorRT_INCLUDE_DIR NvInfer.h
  HINTS ${TensorRT_ROOT} ${CUDA_TOOLKIT_ROOT_DIR}
  PATH_SUFFIXES include
)

find_library(TensorRT_LIBRARY nvinfer
  HINTS ${TensorRT_ROOT} ${CUDA_TOOLKIT_ROOT_DIR}
  PATH_SUFFIXES lib lib64 lib/x64
)

if(NOT TensorRT_INCLUDE_DIR OR NOT TensorRT_LIBRARY)
  message(FATAL_ERROR "TensorRT not found. Please set TensorRT_ROOT to your TensorRT installation directory.")
endif()

message(STATUS "Found TensorRT:")
message(STATUS "  Include: ${TensorRT_INCLUDE_DIR}")
message(STATUS "  Library: ${TensorRT_LIBRARY}")

# Include directories
include_directories(
  include
  ${OpenCV_INCLUDE_DIRS}
  ${CUDA_INCLUDE_DIRS}
  ${TensorRT_INCLUDE_DIR}
)

# Create shared library for the detector
add_library(${PROJECT_NAME} SHARED
  src/detector.cpp
  src/detector_node.cpp
  src/TensorRtInfer.cpp
  src/pnp_solver.cpp
)

# Specify dependencies for the library
ament_target_dependencies(${PROJECT_NAME}
  rclcpp
  rclcpp_components
  sensor_msgs
  geometry_msgs
  visualization_msgs
  cv_bridge
  image_transport
  tf2
  tf2_ros
  tf2_geometry_msgs
  auto_aim_interfaces
)

# Link libraries
target_link_libraries(${PROJECT_NAME}
  ${OpenCV_LIBS}
  ${CUDA_LIBRARIES}
  ${TensorRT_LIBRARY}
)

# Include directories for the library
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

# Register the component
rclcpp_components_register_node(${PROJECT_NAME}
  PLUGIN "rm_auto_aim::ArmorDetectorNode"
  EXECUTABLE ${PROJECT_NAME}_node
)

# Install
install(TARGETS ${PROJECT_NAME}
  EXPORT ${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(DIRECTORY include/
  DESTINATION include
)

install(DIRECTORY launch config Model
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_export_include_directories(include)
ament_export_libraries(${PROJECT_NAME})
ament_export_dependencies(
  rclcpp
  rclcpp_components
  sensor_msgs
  geometry_msgs
  visualization_msgs
  cv_bridge
  image_transport
  tf2
  tf2_geometry_msgs
  auto_aim_interfaces
  OpenCV
  CUDA
)

ament_package()
