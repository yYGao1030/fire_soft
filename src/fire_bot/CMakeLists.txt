cmake_minimum_required(VERSION 3.8)
project(fire_bot)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# ======== 查找依赖（先找 ROS2 包）=======
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclpy REQUIRED)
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

# ======== 查找 LibTorch =======
set(TORCH_CMAKE_PREFIX_PATH "${CMAKE_CURRENT_SOURCE_DIR}/third_party/libtorch")
if(EXISTS "${TORCH_CMAKE_PREFIX_PATH}/share/cmake/Torch")
  set(CMAKE_PREFIX_PATH "${TORCH_CMAKE_PREFIX_PATH};${CMAKE_PREFIX_PATH}")
  find_package(Torch REQUIRED)
  message(STATUS "LibTorch found: ${TORCH_LIBRARIES}")
  set(USE_LIBTORCH TRUE)
else()
  message(WARNING "LibTorch not found, YOLO C++ node will not be built")
  set(USE_LIBTORCH FALSE)
endif()

# 头文件目录
include_directories(
  include
  ${TORCH_INCLUDE_DIRS}
  ${OpenCV_INCLUDE_DIRS}
)

# ======== C++ 可执行文件 =======
add_executable(uart_node src/uart_node.cpp)
add_executable(fire_bot_controller_node src/fire_bot_state_machine.cpp)

if(USE_LIBTORCH)
  add_executable(yolo_fire_detector_node src/yolo_fire_detector_node.cpp)
  ament_target_dependencies(yolo_fire_detector_node
    rclcpp
    sensor_msgs
    geometry_msgs
    std_msgs
    cv_bridge
  )
  target_link_libraries(yolo_fire_detector_node
    ${TORCH_LIBRARIES}
    ${OpenCV_LIBRARIES}
  )
endif()

ament_target_dependencies(uart_node
  rclcpp sensor_msgs nav_msgs geometry_msgs tf2_ros serial
)

ament_target_dependencies(fire_bot_controller_node
  rclcpp sensor_msgs nav_msgs geometry_msgs std_msgs
  visualization_msgs tf2_ros tf2_geometry_msgs
)

# ======== 安装 =======
install(TARGETS
  uart_node
  fire_bot_controller_node
  DESTINATION lib/${PROJECT_NAME}
)

if(USE_LIBTORCH)
  install(TARGETS yolo_fire_detector_node
    DESTINATION lib/${PROJECT_NAME}
  )
endif()

# 安装 Python 脚本（备用方案）
install(PROGRAMS
  scrips/yolo_fire_detector.py
  DESTINATION lib/${PROJECT_NAME}
  OPTIONAL
)

# 安装启动文件和配置
install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}/
)

# 安装 RViz 配置
install(DIRECTORY rviz/
  DESTINATION share/${PROJECT_NAME}/rviz
  OPTIONAL
)

# 安装模型文件
install(DIRECTORY models/
  DESTINATION share/${PROJECT_NAME}/models
  OPTIONAL
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
