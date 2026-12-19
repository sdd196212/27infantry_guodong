cmake_minimum_required(VERSION 3.8)
project(hik_calibration)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(image_transport REQUIRED)
find_package(std_msgs REQUIRED)

# Find OpenCV (required for calibration)
find_package(OpenCV REQUIRED)

# Create executable
add_executable(calibration_node src/calibration_node.cpp)

# Link dependencies
ament_target_dependencies(calibration_node
  rclcpp
  sensor_msgs
  cv_bridge
  image_transport
  std_msgs
)

# Link OpenCV libraries
target_link_libraries(calibration_node ${OpenCV_LIBS})

# IMPORTANT: Install the executable so ros2 run can find it
install(TARGETS
  calibration_node
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()