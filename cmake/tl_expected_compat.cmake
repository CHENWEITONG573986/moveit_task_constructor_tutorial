# Humble MoveIt 2.5.10 二进制包的打包问题修复。
#
# moveit_core 导出的 INTERFACE_LINK_LIBRARIES 引用了目标 "tl::expected"，
# 但系统安装的 tl_expected 包只提供 "tl_expected::tl_expected" 这个 imported target，
# 没有 "tl::expected" 别名，导致依赖 moveit_core 的目标在 CMake generate 阶段报错。
#
# 用法（通过 CMAKE_PROJECT_INCLUDE 注入，对所有依赖 moveit_core 的包生效）：
#   colcon build --cmake-args -DCMAKE_PROJECT_INCLUDE=/绝对路径/cmake/tl_expected_compat.cmake
find_package(tl_expected REQUIRED)
if(NOT TARGET tl::expected)
  add_library(tl::expected INTERFACE IMPORTED)
  set_target_properties(tl::expected PROPERTIES
    INTERFACE_LINK_LIBRARIES tl_expected::tl_expected)
endif()
