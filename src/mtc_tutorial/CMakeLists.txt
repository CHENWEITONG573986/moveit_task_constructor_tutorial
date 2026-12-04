cmake_minimum_required(VERSION 3.8)
project(mtc_tutorial VERSION 1.0.0)

# 所有 Demo 都使用 C++17：MoveIt 2 Humble 和 MTC 的公共 API 需要该标准。
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(moveit_msgs REQUIRED)
find_package(shape_msgs REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)
find_package(moveit_task_constructor_core REQUIRED)

# 每个目标对应一个可独立运行的章节示例，方便读者只关注当前知识点。
set(DEMO_TARGETS
  01_minimal
  02_cartesian
  03_pick
  04_pick_place
  05_alternatives
  06_merger
  07_pick_sphere
)

foreach(demo_target IN LISTS DEMO_TARGETS)
  add_executable(${demo_target} src/${demo_target}.cpp)
  ament_target_dependencies(${demo_target}
    rclcpp
    geometry_msgs
    moveit_msgs
    shape_msgs
    moveit_ros_planning_interface
    moveit_task_constructor_core
  )
  target_link_libraries(${demo_target} Eigen3::Eigen)
endforeach()

# ROS 2 约定：可执行文件安装到 lib/<package_name>，才能被 ros2 run/launch 找到。
install(TARGETS ${DEMO_TARGETS}
  DESTINATION lib/${PROJECT_NAME}
)

# launch 和 RViz 配置随功能包一起安装；课程文档保留在工作空间根目录 docs/。
install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)
install(FILES LICENSE NOTICE
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
