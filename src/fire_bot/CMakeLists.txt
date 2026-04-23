cmake_minimum_required(VERSION 3.8)
project(fire_bot)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(serial REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(OpenCV REQUIRED)
find_package(std_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)

# 添加头文件目录
include_directories(
  include
)

add_executable(uart_node src/uart_node.cpp)
add_executable(yolo_fire_detector_node src/yolo_fire_detector_node.cpp)
add_executable(fire_bot_controller_node src/fire_bot_state_machine.cpp)

# 链接依赖
ament_target_dependencies(
  uart_node
  rclcpp
  sensor_msgs
  nav_msgs
  geometry_msgs
  tf2_ros
  serial
)

ament_target_dependencies(
  yolo_fire_detector_node
  rclcpp
  sensor_msgs
  geometry_msgs
  std_msgs
  visualization_msgs
  cv_bridge
  OpenCV
  tf2_ros
  tf2_geometry_msgs
)

target_link_libraries(yolo_fire_detector_node
  pthread
)

ament_target_dependencies(
  fire_bot_controller_node
  rclcpp
  sensor_msgs
  nav_msgs
  geometry_msgs
  std_msgs
  visualization_msgs
  tf2_ros
  tf2_geometry_msgs
)

install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME}/)

# 安装RViz配置（如果存在）
install(DIRECTORY rviz/
        DESTINATION share/${PROJECT_NAME}/rviz
        OPTIONAL)

# 安装 C++ 可执行文件
install(TARGETS
      uart_node
      yolo_fire_detector_node
      fire_bot_controller_node
      DESTINATION lib/${PROJECT_NAME})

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