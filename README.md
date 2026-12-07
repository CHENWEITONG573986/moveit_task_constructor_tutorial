# MoveIt Task Constructor（MTC）渐进式教学项目

本项目面向已经掌握 ROS 2 基础、希望系统学习 **MoveIt 2 Task Constructor** 的读者。内容依据 MoveIt 官方 Humble 教程和 MTC 官方示例重新组织，使用 **ROS 2 Humble + C++17 + Panda 仿真机器人**，提供逐章中文文档、可独立运行的 Demo 和详细中文注释。

> 默认所有 Demo **只规划，不执行**。确认 RViz 中的轨迹符合预期后，才显式添加 `execute:=true`。不要把 Panda 仿真参数直接用于真实机械臂。

## 0. 先看效果（1 分钟）

如果你是第一次接触 MTC，**先别急着读概念**，直接把完整抓取演示跑一遍，亲眼看看它到底在干什么：

1. 按[第 3 节快速开始](#3-快速开始)先把环境装好、`bringup.launch.py` 跑起来。
2. 另开一个终端执行：

   ```bash
   ros2 launch mtc_tutorial demo.launch.py demo:=04_pick_place execute:=true
   ```

3. 你会看到 Panda：**移动到物体上方 → 降下 → 抓住圆柱 → 抬起 → 搬到另一边 → 放下 → 退回原位**。
4. 再看 RViz **左下角** 的 **Motion Planning Tasks** 面板：那里是一棵“步骤树”，点开每一步能看到它的成功/失败解，还能拖动回放。

有了这个直观印象，再回头读[第 01 章 MTC 是什么](docs/01_concepts.md)（已经是通俗版），会容易得多。

> 注意：`01_minimal` 是故意做成“最小”的示例，动作很小，**不要用它来建立第一印象**。想看到明显运动，用 `02_cartesian` 或 `04_pick_place`。

## 1. 学习路线

| 章节 | 文档 | Demo | 核心内容 |
|---|---|---|---|
| 00 | [环境与运行方法](docs/00_environment.md) | — | 安装、编译、双终端启动、RViz |
| 01 | [MTC 核心概念](docs/01_concepts.md) | — | Task、Stage、InterfaceState、规划器、属性 |
| 02 | [最小 MTC 任务](docs/02_minimal_task.md) | `01_minimal` | `CurrentState`、`MoveTo`、规划与执行 |
| 03 | [笛卡尔相对运动](docs/03_cartesian.md) | `02_cartesian` | `FixedState`、`MoveRelative`、`CartesianPath` |
| 04 | [抓取：从接近到抬起](docs/04_pick.md) | `03_pick` | `Connect`、抓取采样、`ComputeIK`、附着物体 |
| 05 | [完整抓取与放置](docs/05_pick_place.md) | `04_pick_place` | `GeneratePlacePose`、属性继承、完整任务 |
| 06 | [备选解与代价](docs/06_alternatives_cost.md) | `05_alternatives` | `Alternatives`、`CostTerm`、多解比较 |
| 07 | [并行容器](docs/07_parallel_containers.md) | `06_merger` | `Merger`、`Fallbacks`、并行与串行的区别 |
| 08 | [RViz 与终端调试](docs/08_debugging.md) | 全部 | 失败定位、Stage 统计、碰撞与 IK 排查 |
| 09 | [迁移到自己的机器人](docs/09_custom_robot.md) | — | SRDF、控制器、坐标系、IK 与安全清单 |
| 10 | [抓取圆球并返回 home](docs/10_pick_sphere.md) | `07_pick_sphere` | 球体几何、只视觉 ACM、回 home、删除物体 |
| 11 | [封装为 action 服务](docs/11_action_server.md) | `mtc_server` | `/pick` action、进度 feedback、yaml 参数、适配机械臂 |

推荐按顺序学习，每章先读“学习目标”和“任务结构”，再运行 Demo，最后完成“动手练习”。

## 2. 项目结构

```text
MTC_demo/                         # colcon 工作空间根目录
├── README.md                     # 总体学习路线与快速开始
├── docs/                         # 分章节中文教程
├── src/
│   └── mtc_tutorial/             # ROS 2 ament_cmake 功能包
│       ├── CMakeLists.txt        # 一次性构建全部 Demo
│       ├── package.xml           # 编译和运行依赖
│       ├── src/
│       │   ├── 01_minimal.cpp
│       │   ├── 02_cartesian.cpp
│       │   ├── 03_pick.cpp
│       │   ├── 04_pick_place.cpp
│       │   ├── 05_alternatives.cpp
│       │   ├── 06_merger.cpp
│       │   └── 07_pick_sphere.cpp
│       ├── launch/
│       │   ├── bringup.launch.py # Panda、move_group、控制器、RViz
│       │   └── demo.launch.py    # 按名称启动任意章节 Demo
│       └── config/mtc.rviz       # Motion Planning Tasks 面板配置
│   └── mtc_server/               # 把 07 的抓取封装为 /pick action 服务
│       ├── CMakeLists.txt        # 生成 Pick action + 构建 server
│       ├── package.xml
│       ├── action/Pick.action    # Goal=xyz，Feedback=进度，Result=成功/说明
│       ├── src/
│       │   ├── pick_task.cpp     # MTC 抓取任务（组装/规划/执行）
│       │   └── pick_server.cpp   # /pick action server 节点
│       ├── include/mtc_server/
│       │   ├── pick_parameters.hpp          # 参数结构 + 加载
│       │   ├── generate_grasp_pose_range.hpp # 双轴限范围采样生成器
│       │   └── pick_task.hpp
│       ├── launch/pick_server.launch.py # 一键盘起 + action server
│       └── config/pick_server.yaml      # 适配不同机械臂的参数
├── cmake/
│   └── tl_expected_compat.cmake  # MoveIt 2.5.10 的 tl::expected 别名修复
├── .clang-format                 # Google C++ Style 格式化配置
├── LICENSE
└── NOTICE                        # 官方资料来源与改编说明
```

### 代码规范

- **代码风格**：Google C++ Style，已提供 `.clang-format`，可用 `clang-format -i src/mtc_tutorial/src/*.cpp` 一键格式化。
- **注释**：文件头、类、函数使用 **Doxygen 风格**（`@file` / `@brief` / `@param` / `@return`），关键实现处保留行内 `//` 说明。

## 3. 快速开始

以下命令以 Ubuntu 22.04、ROS 2 Humble 为例。先确保已经 `source /opt/ros/humble/setup.bash`。

### 3.1 拉取 MTC 源码

Humble 的 rosdep 规则没有 `moveit_task_constructor_core`，因此 MTC 采用源码构建。把 humble 分支放到本工作空间的 `src/` 下（若已拉取可跳过这一步）：

```bash
cd /home/rpp/cwt/demo/MTC_demo/src
git clone --recurse-submodules -b humble https://github.com/moveit/moveit_task_constructor.git
cd /home/rpp/cwt/demo/MTC_demo
```

> 若网络访问 GitHub 不稳定，`--recurse-submodules` 可能克隆失败。MTC core 依赖 `pybind11` 和 `scope_guard` 两个子模块；首次构建时 CMake 也会尝试自动补全，若失败请重试或改用代理后执行 `git -C src/moveit_task_constructor submodule update --init --recursive`。

MTC 源码仓库包含 `core`、`capabilities`、`visualization` 等包，其中 `moveit_task_constructor_capabilities` 是执行完整 Task 所必需的 move_group 插件。

### 3.2 安装依赖并编译

MTC 自身依赖的 MoveIt、OMPL 等通过 rosdep 安装，同时跳过源码已提供的两个 MTC key：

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

`colcon` 会自动按依赖顺序先构建 MTC 各包，再构建 `mtc_tutorial`。Humble 必须使用 MTC 的 `humble` 分支，不要直接编译面向新版本 ROS 的 `main`/`ros2` 分支。

`-DCMAKE_PROJECT_INCLUDE=$(pwd)/cmake/tl_expected_compat.cmake` 用于修复 MoveIt 2.5.10 二进制包的打包问题（`moveit_core` 引用了缺失的 `tl::expected` 别名）。该文件在仓库 `cmake/` 目录下，对所有依赖 `moveit_core` 的包都生效。

> 若你的 MTC 源码放在**独立工作空间**（例如 `~/ws_moveit/src`），则在编译和运行本项目前，每个新终端都要额外执行 `source ~/ws_moveit/install/setup.bash`。更详细的说明见[第 00 章](docs/00_environment.md)。

### 3.3 启动仿真环境（终端 1）

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch mtc_tutorial bringup.launch.py
```

等待 RViz、机械臂和控制器就绪。该终端保持运行。

### 3.4 启动一个 Demo（终端 2）

```bash
cd /home/rpp/cwt/demo/MTC_demo
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch mtc_tutorial demo.launch.py demo:=01_minimal
```

在 RViz 的 **Motion Planning Tasks** 面板中展开任务，选择 Stage 和 Solution 查看轨迹。Demo 进程会保持运行以继续提供可视化数据；切换示例前先在终端 2 按 `Ctrl+C`。

执行最优解（仍使用 Panda 仿真控制器）：

```bash
ros2 launch mtc_tutorial demo.launch.py demo:=01_minimal execute:=true
```

其他示例：

```bash
ros2 launch mtc_tutorial demo.launch.py demo:=02_cartesian
ros2 launch mtc_tutorial demo.launch.py demo:=03_pick
ros2 launch mtc_tutorial demo.launch.py demo:=04_pick_place
ros2 launch mtc_tutorial demo.launch.py demo:=05_alternatives
ros2 launch mtc_tutorial demo.launch.py demo:=06_merger
# 扩展示例：抓取半径 3.5cm 圆球 → 返回 home → 松开 → 删除
# 默认在 x∈[0.5,1.0]、y∈[-0.25,0.25]、z∈[0.5,1.0] 内随机生成圆球位置
ros2 launch mtc_tutorial demo.launch.py demo:=07_pick_sphere
# 固定种子可复现同一次位置；randomize_object:=false 改用 object_x/y/z
ros2 launch mtc_tutorial demo.launch.py demo:=07_pick_sphere object_seed:=1
ros2 launch mtc_tutorial demo.launch.py demo:=07_pick_sphere randomize_object:=false object_x:=0.55 object_y:=-0.1 object_z:=0.6
```

> 注意：`07_pick_sphere` 的随机范围上限（如 x=1.0、z=1.0）可能超出 Panda 约 0.855 m 的臂展，这类位置的抓取会规划失败。失败属于正常的“超出工作空间”，换一次运行或收紧 `object_x/object_z` 即可。

### 3.4 action 服务：`/pick`（mtc_server）

`mtc_server` 把 `07_pick_sphere` 的抓取任务封装成名为 `/pick` 的 ROS 2 action，输入物体 xyz，反馈执行进度。机械臂结构（group/frame/命名姿态）与抓取策略都从 `config/pick_server.yaml` 加载，便于适配不同机械臂。

一条命令拉起仿真、move_group 与 action server：

```bash
ros2 launch mtc_server pick_server.launch.py            # 带 RViz
ros2 launch mtc_server pick_server.launch.py use_rviz:=false   # 无界面
```

另一个终端发送目标（物体世界坐标 xyz，单位米）：

```bash
ros2 action send_goal /pick mtc_server/action/Pick \
  "{object_x: 0.567, object_y: -0.182, object_z: 0.726}" --feedback
```

feedback 会依次报告：初始化 → 规划中（已找到 N 个解）→ 执行中（第 i/共 n 条子轨迹）→ 完成；result 返回 `success` 与说明。

<details>
<summary>Pick action 接口</summary>

```text
# Goal
float64 object_x
float64 object_y
float64 object_z
---
# Result
bool success
string message
---
# Feedback
float32 progress       # 0.0 ~ 1.0
string stage           # 当前阶段描述
uint32 solutions_found # 规划阶段已找到的完整解数量
uint32 sub_id          # 执行阶段：当前子轨迹序号（0 起始）
uint32 sub_no          # 执行阶段：子轨迹总数
```
</details>

适配其他机械臂时，修改 `src/mtc_server/config/pick_server.yaml` 里的 `arm_group_name` / `hand_group_name` / `hand_frame_name` / `home_pose` / `open_pose` / `close_pose` 等即可，无需改代码。

## 4. 通用参数

| 参数 | 默认值 | 说明 |
|---|---:|---|
| `demo` | `01_minimal` | 要运行的 Demo 可执行文件名 |
| `execute` | `false` | 规划成功后是否执行代价最低的解 |
| `max_solutions` | `5` | 最多保留的成功解数量；`0` 表示不主动按数量停止 |
| `object_x` | `0.5` | 物体在 `world` 下的 x 坐标（`07` 固定模式用） |
| `object_y` | `-0.25` | 物体在 `world` 下的 y 坐标（`07` 固定模式用） |
| `object_z` | `0.0` | 物体在 `world` 下的 z 坐标（`07` 固定模式用） |
| `randomize_object` | `true` | 是否随机生成物体位置（仅 `07_pick_sphere`） |
| `object_seed` | `-1` | 随机种子；`<0` 用随机设备，`>=0` 可复现（仅 `07_pick_sphere`） |
| `grasp_z_range_deg` | `60.0` | 绕物体 z 轴的抓取朝向采样半范围（度，仅 `07_pick_sphere`） |
| `grasp_y_range_deg` | `60.0` | 绕物体 y 轴的抓取朝向采样半范围（度，仅 `07_pick_sphere`） |
| `place_y` | `0.5` | 完整示例中相对物体初始坐标系的放置偏移 |

修改物体位置后，必须重新启动 `03_pick` 或 `04_pick_place`，让新物体在 `CurrentState` 创建之前进入规划场景。

## 5. 官方资料

- [MoveIt Humble：Pick and Place with MTC](https://moveit.picknik.ai/humble/doc/tutorials/pick_and_place_with_moveit_task_constructor/pick_and_place_with_moveit_task_constructor.html)
- [MoveIt Humble：MTC 基本概念与官方 Demo](https://moveit.picknik.ai/humble/doc/examples/moveit_task_constructor/moveit_task_constructor_tutorial.html)
- [MTC 源码（humble 分支）](https://github.com/moveit/moveit_task_constructor/tree/humble)
- [MTC API 文档](https://moveit.github.io/moveit_task_constructor/)

更多概念文档链接见[参考资料](docs/references.md)。本项目不是逐行翻译官方教程，而是保留其任务结构，并增加安全执行开关、渐进示例、中文注释、实验和排错说明。

## 6. 许可

代码采用 [BSD-3-Clause](LICENSE)。官方来源与改编关系见 [NOTICE](NOTICE)。
