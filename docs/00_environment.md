# 第 00 章：环境准备与项目运行

> **给第一次接触 MTC 的你：** 环境搭好后，先别读文档，直接跑 `demo:=04_pick_place execute:=true` 看一遍机械臂“抓→搬→放”的完整过程，再看 RViz 左下角的 **Motion Planning Tasks** 面板。有了直观印象再回来读本章和[第 01 章](01_concepts.md)。`01_minimal` 动作很小，不适合建立第一印象。

## 学习目标

- 确认 ROS 2 Humble、MoveIt 2 和 MTC 的版本关系。
- 编译本项目并启动 Panda 仿真环境。
- 在 RViz 中查看 MTC 的 Stage 树和 Solution。
- 理解为什么“启动机器人环境”和“启动 MTC 任务”要分成两个终端。

## 1. 前置知识与环境

本教程固定使用：

| 组件 | 版本 |
|---|---|
| 操作系统 | Ubuntu 22.04 |
| ROS | ROS 2 Humble |
| C++ | C++17 |
| MoveIt | MoveIt 2 Humble |
| MTC | `moveit_task_constructor` 的 Humble 二进制包或 `humble` 源码分支 |
| 示例机器人 | `moveit_resources_panda` |

建议已经了解：`rclcpp::Node`、launch、colcon、URDF/SRDF、MoveIt 规划组和基本 RViz 操作。若不熟悉这些概念，仍可按步骤运行，但应先不要修改机器人配置。

检查环境：

```bash
source /opt/ros/humble/setup.bash
echo $ROS_DISTRO
ros2 pkg prefix moveit_ros_move_group
ros2 pkg prefix moveit_task_constructor_core
ros2 pkg prefix moveit_resources_panda_moveit_config
```

预期第一条打印 `humble`。后三条应输出安装路径；如果出现 `Package not found`，继续下一节安装依赖。

## 2. 从源码构建 MTC（推荐）

Humble 的 rosdep 规则中没有 `moveit_task_constructor_core` 这条定义，直接对本项目运行 `rosdep install` 会报：

```text
Cannot locate rosdep definition for [moveit_task_constructor_core]
```

因此本项目以 **源码构建 MTC** 作为首选方式。MTC 官方仓库本身依赖的 MoveIt、OMPL、控制器等仍通过 apt/rosdep 安装。

### 2.1 把 MTC 源码放入本工作空间

推荐把 humble 分支直接放在本工作空间的 `src/` 下，与 `mtc_tutorial` 同一个 colcon 工作空间（若已拉取可跳过）：

```bash
cd /home/rpp/cwt/demo/MTC_demo/src
git clone --recurse-submodules -b humble https://github.com/moveit/moveit_task_constructor.git
cd /home/rpp/cwt/demo/MTC_demo
```

MTC core 依赖 `pybind11`（smart_holder 分支）和 `scope_guard` 两个 git 子模块，必须一并克隆。若网络访问 GitHub 不稳定导致子模块失败，可在仓库内手动补全：

```bash
git -C src/moveit_task_constructor submodule update --init --recursive
```

若你的源码已放在其他目录，把下文的路径替换即可；放在 `~/ws_moveit` 等**独立工作空间**也能用，只是每个新终端都要额外 `source ~/ws_moveit/install/setup.bash`。

### 2.2 源码仓库包含哪些包

MTC 源码构建后提供：

| 包 | 作用 |
|---|---|
| `moveit_task_constructor_core` | Task/Stage/Solver 核心库（编译本项目必需） |
| `moveit_task_constructor_msgs` | 可视化与执行相关消息 |
| `moveit_task_constructor_capabilities` | `ExecuteTaskSolutionCapability` 等 move_group 插件 |
| `moveit_task_constructor_visualization` | RViz 的 Motion Planning Tasks 面板 |
| `moveit_task_constructor_demo` | 官方演示节点 |

其中 `capabilities` 是执行完整 Task 的关键：缺少它会出现“规划成功，但执行插件不存在”的报错。

### 2.3 安装依赖并统一构建

MTC 自身依赖的 `moveit_core`、`rclcpp`、Panda 资源和控制器等通过 rosdep 安装；同时跳过源码已提供的两个 MTC key：

```bash
cd /home/rpp/cwt/demo/MTC_demo
rosdep install --from-paths src --ignore-src -r -y --rosdistro humble \
  --skip-keys moveit_task_constructor_core \
  --skip-keys moveit_task_constructor_capabilities
colcon build --symlink-install \
  --cmake-args -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_PROJECT_INCLUDE=$(pwd)/cmake/tl_expected_compat.cmake
source install/setup.bash
```

`colcon` 会自动按依赖顺序先构建 MTC 各包，再构建 `mtc_tutorial`。构建完成后验证：

```bash
ros2 pkg prefix moveit_task_constructor_core
ros2 pkg prefix moveit_task_constructor_capabilities
```

应分别输出本工作空间 `install/` 下的对应目录，而不是 `/opt/ros/humble`（那意味着加载到了系统二进制包）。

### 2.4 关于 tl::expected 兼容文件

MoveIt 2.5.10 二进制包的 `moveit_core` 导出的链接目标引用了 `tl::expected`，但系统里的 `tl_expected` 包只提供 `tl_expected::tl_expected`，缺失 `tl::expected` 别名，会导致所有依赖 `moveit_core` 的包在 CMake generate 阶段报：

```text
Target "..." links to target "tl::expected" but the target was not found.
```

本仓库在 `cmake/tl_expected_compat.cmake` 里补上了这个别名，并通过上面的 `-DCMAKE_PROJECT_INCLUDE=...` 注入到 MTC 各包和 `mtc_tutorial` 的构建中。构建命令必须带上这个参数，否则 MTC core 仍会失败。

> 提示：只有当你的 apt 软件源确实提供了 Humble MTC 二进制包时才可考虑纯 apt 方式，例如安装 `ros-humble-moveit-task-constructor-core`。若 rosdep 无法解析，就以本章的源码方式为准，不要混用源码和同名二进制包。

**版本警告：** 无论源码还是二进制，Humble 都必须使用 MTC 的 `humble` 分支/版本。不要看到官方最新页面使用 `main` 或 `ros2` 分支就照搬到 Humble，跨分支常见表现是 MoveIt API、消息类型或 CMake 依赖不兼容。

## 3. 编译本项目

若 MTC 源码已和本项目处于同一工作空间，直接：

```bash
cd /home/rpp/cwt/demo/MTC_demo
source /opt/ros/humble/setup.bash
colcon build --symlink-install \
  --cmake-args -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_PROJECT_INCLUDE=$(pwd)/cmake/tl_expected_compat.cmake
source install/setup.bash
```

若 MTC 在独立工作空间 `~/ws_moveit`，则编译前要先 source 它的 install：

```bash
source /opt/ros/humble/setup.bash
source ~/ws_moveit/install/setup.bash
colcon build --symlink-install \
  --cmake-args -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_PROJECT_INCLUDE=$(pwd)/cmake/tl_expected_compat.cmake
source install/setup.bash
```

检查 6 个可执行文件是否安装：

```bash
ros2 pkg executables mtc_tutorial
```

预期包含：

```text
mtc_tutorial 01_minimal
mtc_tutorial 02_cartesian
mtc_tutorial 03_pick
mtc_tutorial 04_pick_place
mtc_tutorial 05_alternatives
mtc_tutorial 06_merger
```

只修改 launch 或 RViz 配置时，`--symlink-install` 通常能让修改直接生效；新增文件或修改 C++ 后仍应重新 build。

## 4. 终端 1：启动 Panda 环境

```bash
cd /home/rpp/cwt/demo/MTC_demo
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch mtc_tutorial bringup.launch.py
```

该 launch 启动以下组件：

1. `move_group`：维护 RobotModel、PlanningScene，提供规划和执行接口。
2. `ExecuteTaskSolutionCapability`：让 `move_group` 能执行完整 MTC Solution。
3. `ros2_control_node`：加载 Panda 的仿真硬件接口。
4. 手臂、夹爪控制器和 `joint_state_broadcaster`。
5. `robot_state_publisher`、静态 TF。
6. RViz 和 **Motion Planning Tasks** 面板。

可以另开检查终端：

```bash
ros2 control list_controllers
ros2 topic hz /joint_states
```

手臂和夹爪控制器应处于 `active`，`/joint_states` 应持续发布。

## 5. 终端 2：启动最小 Demo

```bash
cd /home/rpp/cwt/demo/MTC_demo
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch mtc_tutorial demo.launch.py demo:=01_minimal
```

默认 `execute=false`，所以机械臂不会主动执行轨迹。日志出现“规划成功”后，在 RViz 中：

1. 找到 **Motion Planning Tasks**。
2. 展开 `01 | minimal task`。
3. 选择 `current state` 或 `open hand`。
4. 在右侧 Solutions 区域选择成功解。
5. 播放或拖动时间轴，观察 Stage 的起止状态。

Demo 不会规划完就退出，因为 introspection 发布器需要继续存活。查看结束后，在终端 2 按 `Ctrl+C`，终端 1 的 Panda 环境可以保留。

## 6. 显式执行

确认 RViz 轨迹安全后，重新运行：

```bash
ros2 launch mtc_tutorial demo.launch.py demo:=01_minimal execute:=true
```

MTC 会选取 `task.solutions().front()`，也就是当前排序后的最低代价完整解，并调用 `task.execute()`。本项目使用 Panda 仿真控制器；接入真实机器人前必须阅读[第 09 章](09_custom_robot.md)。

## 7. RViz 配置缺失时手动恢复

如果插件已经安装，但面板没有正确显示：

1. **Global Options → Fixed Frame** 设为 `panda_link0`。
2. 左下角 **Add**。
3. 在 `moveit_task_constructor_visualization` 下选择 **Motion Planning Tasks**。
4. 将该 Display 的 **Task Solution Topic** 设为 `/solution`。
5. 若场景不可见，再添加 `moveit_rviz_plugin/PlanningScene`，Topic 设为 `/monitored_planning_scene`。

如果 **Add** 列表根本没有 MTC 插件，通常是 `moveit_task_constructor_visualization` 未安装，或安装后没有重新 source 环境。

## 8. 本章常见错误

| 现象 | 优先检查 |
|---|---|
| `Package 'mtc_tutorial' not found` | 是否 build 成功；当前终端是否 `source install/setup.bash` |
| `Package 'moveit_task_constructor_core' not found` | MTC 依赖是否安装，或源码工作空间是否已 source |
| RViz 没有 Motion Planning Tasks | MTC visualization 包和 RViz 插件环境 |
| `CurrentState` 一直等待 | `move_group` 是否运行，是否有独立 Executor spin 线程 |
| 规划成功但执行失败 | `ExecuteTaskSolutionCapability`、控制器 active 状态、控制器名称映射 |
| 启动第二个 Demo 看不到新任务 | 上一个 Demo 是否已退出；MTC 面板是否选择了旧任务 |

## 本章检查点

你能够独立完成：编译 → 启动 bringup → 启动 `01_minimal` → 在 RViz 找到两个 Stage → 默认不执行 → 显式执行。完成后进入[第 01 章](01_concepts.md)。
