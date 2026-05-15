cmake_minimum_required(VERSION 3.8)
project(laser)

set(CMAKE_BUILD_TYPE Release)
set(CMAKE_CXX_FLAGS_RELEASE "-O3 -DNDEBUG")

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
# uncomment the following section in order to fill in
# further dependencies manually.
# find_package(<dependency> REQUIRED)

find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(image_transport REQUIRED)
find_package(OpenCV REQUIRED)
find_package(yaml-cpp 0.6 REQUIRED)
find_package(deveice REQUIRED)
find_package(utils REQUIRED)

# Include directories
include_directories(
  include
  ${image_transport_INCLUDE_DIRS}
  ${rclcpp_INCLUDE_DIRS}
  ${OpenCV_INCLUDE_DIRS}
)

# Add executable
add_executable(detector_node
  src/main.cpp
  src/ModuleDetector.cpp
  src/KalmanFilter.cpp
)

target_include_directories(detector_node PRIVATE
  include
)

target_link_libraries(detector_node
  rclcpp::rclcpp
  cv_bridge::cv_bridge
  image_transport::image_transport
  ${OpenCV_LIBS}
  yaml-cpp
  ament_index_cpp::ament_index_cpp
  deveice::deveice
)

# Install targets
install(TARGETS detector_node
  DESTINATION lib/${PROJECT_NAME}
)

# Video source test node (reads from video/camera and publishes annotated images)
add_executable(video_detector_node
  src/video_detector_node.cpp
  src/ModuleDetector.cpp
)

target_include_directories(video_detector_node PRIVATE
  include
)

target_link_libraries(video_detector_node
  rclcpp::rclcpp
  cv_bridge::cv_bridge
  image_transport::image_transport
  ${OpenCV_LIBS}
  yaml-cpp
  deveice::deveice
  utils::utils
  ament_index_cpp::ament_index_cpp
)

install(TARGETS video_detector_node
  DESTINATION lib/${PROJECT_NAME}
)

# 
install(DIRECTORY include/
  DESTINATION include/
)

install(DIRECTORY launch/
  DESTINATION share/${PROJECT_NAME}/launch
)

install(DIRECTORY config/
  DESTINATION share/${PROJECT_NAME}/config
)


if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
