cmake_minimum_required(VERSION 3.8)
project(mtc_server VERSION 1.0.0)

# 与 mtc_tutorial 一致：MoveIt 2 Humble 和 MTC 的公共 API 需要 C++17。
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(moveit_msgs REQUIRED)
find_package(shape_msgs REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)
find_package(moveit_task_constructor_core REQUIRED)
find_package(moveit_task_constructor_msgs REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(rosidl_default_generators REQUIRED)

# 自定义 action 接口：Pick（输入物体 xyz，反馈执行进度）。
rosidl_generate_interfaces(${PROJECT_NAME}
  "action/Pick.action"
  DEPENDENCIES builtin_interfaces
)

# PickTask 库：封装 MTC 抓取任务的组装、规划与执行（含执行进度回调）。
add_library(pick_task src/pick_task.cpp)
target_include_directories(pick_task PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(pick_task
  rclcpp
  rclcpp_action
  geometry_msgs
  moveit_msgs
  shape_msgs
  moveit_ros_planning_interface
  moveit_task_constructor_core
  moveit_task_constructor_msgs
)
target_link_libraries(pick_task Eigen3::Eigen)

# action server 可执行文件：持有 PickTask，把 goal 桥接到任务并反馈进度。
add_executable(pick_server src/pick_server.cpp)
target_link_libraries(pick_server pick_task)
ament_target_dependencies(pick_server
  rclcpp
  rclcpp_action
  moveit_task_constructor_core
  moveit_task_constructor_msgs
)
# 让 pick_server 链接自定义 Pick action 的 C++ typesupport。
rosidl_target_interfaces(pick_server ${PROJECT_NAME} "rosidl_typesupport_cpp")

install(TARGETS pick_server
  DESTINATION lib/${PROJECT_NAME}
)
install(TARGETS pick_task
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(DIRECTORY include/
  DESTINATION include
)
install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

ament_export_include_directories(include)
ament_export_libraries(pick_task)
ament_export_dependencies(rosidl_default_runtime)

ament_package()
