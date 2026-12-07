# 第 11 章：把抓取封装为 action 服务（mtc_server）

对应源码：`src/mtc_server/`

前 10 章都是一次性运行的 Demo 节点：启动、规划、执行、退出。实际工程里更常见的是把“抓取”做成一个可被反复调用的服务。本章把 `07_pick_sphere` 的任务**精简为“只把机械臂移动到物体的抓取位姿”**（不再开合夹爪、不附着物体、不返回原位、不删除物体），封装成标准的 ROS 2 action（名为 `/pick`），输入物体坐标，反馈执行进度，并通过 yaml 把机械臂相关参数抽出来，便于换成别的机械臂。

## 1. 为什么要用 action 而不是 service

抓取是**耗时且可中断**的任务：规划可能要几秒，执行要驱动机械臂运动。ROS 2 的 action 专为这类“长任务”设计：

- 有 **Goal**（输入）和 **Result**（最终结果）；
- 过程中可以持续发 **Feedback**（进度）；
- 支持取消。

service 只有一问一答，无法中途反馈进度；topic 又不像请求-响应。所以抓取天然适合 action。

## 2. action 接口设计

`action/Pick.action`：

```text
# Goal：待抓取圆球的目标位置（world 坐标系，米）
float64 object_x
float64 object_y
float64 object_z
---
# Result
bool success
string message
---
# Feedback：执行进度
float32 progress       # 0.0 ~ 1.0
string stage           # 当前阶段描述
uint32 solutions_found # 规划阶段已找到的完整解数量
uint32 sub_id          # 执行阶段：当前子轨迹序号（0 起始）
uint32 sub_no          # 执行阶段：子轨迹总数
```

Feedback 同时覆盖两个阶段：

- **规划阶段**：`stage` 形如“规划中，已找到 3 个解”，进度从 0.15 递增到 0.40；
- **执行阶段**：`sub_id / sub_no` 表示“第几条子轨迹 / 共几条”，进度从 0.40 递增到 1.0。

## 3. 任务结构与代码组织

本服务的任务只做一件事——把机械臂末端移动到物体处的抓取位姿：

```text
CurrentState
→ ModifyPlanningScene(allow sphere collisions, visual-only)
→ Connect(move to pick)          ← 自由空间运动到预抓取
→ SerialContainer(approach object)
   ├─ MoveRelative(approach)     ← 笛卡尔直线接近
   ├─ GenerateGraspPoseRange     ← 双轴 ±60° 采样抓取朝向
   └─ ComputeIK(grasp pose IK)   ← 末端到达抓取位姿
```

> 相比 `07_pick_sphere`，这里**删除了**开爪/合爪、附着物体、返回 home、松爪、删除物体等全部夹爪相关与收尾 Stage。夹爪保持当前状态不变：`Connect` 把 hand 组一并纳入规划组（其目标与当前状态一致，等于零运动），从而跳过 MTC 对“未规划关节”的一致性检查，避免 `Deviation in joint panda_finger_joint1` 报错。

把 `07_pick_sphere.cpp` 拆成三层：

| 文件 | 职责 |
|---|---|
| `include/mtc_server/pick_task.hpp` + `src/pick_task.cpp` | 封装 MTC 任务：组装 Stage、`init`、`plan`、`execute`，并通过回调报告进度 |
| `src/pick_server.cpp` | `/pick` action server：解析 Goal、把 `PickTask` 的进度回调桥接到 action Feedback |
| `include/mtc_server/generate_grasp_pose_range.hpp` | 从 07 迁来的双轴 ±60° 限范围采样生成器 |
| `include/mtc_server/pick_parameters.hpp` | 参数结构体 + 从 ROS 参数加载 |

`PickTask` 每次 goal 新建一次（因为物体位置不同、任务要重建），对外只暴露三个动作：`init()` / `plan()` / `execute()`，外加两个进度回调。

## 4. 进度反馈是怎么拿到的

这是本章的核心技巧。MTC 的两个阶段进度来源不同：

### 4.1 规划进度：SolutionCallback

`plan()` 里注册：

```cpp
task_.addSolutionCallback([this](const mtc::SolutionBase&) {
  if (solution_found_cb_) solution_found_cb_(task_.numSolutions());
});
```

每当规划找到一个**完整解**就回调一次，上层据此更新“已找到 N 个解”。

### 4.2 执行进度：自己调 execute_task_solution

MTC 的 `Task::execute()` 封装了执行 action，但**不暴露 feedback**。要拿“第几条子轨迹”，必须自己调用 `execute_task_solution` action，并订阅它的 feedback（`sub_id` / `sub_no`）：

```cpp
auto client = rclcpp_action::create_client<
    moveit_task_constructor_msgs::action::ExecuteTaskSolution>(
    exec_node, "execute_task_solution");

moveit_task_constructor_msgs::action::ExecuteTaskSolution::Goal goal;
solutions.front()->toMsg(goal.solution, &task_.introspection());

auto send_opts = ...::SendGoalOptions();
send_opts.feedback_callback = [this](auto, auto feedback) {
  if (execute_progress_cb_) execute_progress_cb_(feedback->sub_id, feedback->sub_no);
};
```

执行时用独立临时节点 + `spin_some` 等待结果，避免与主 executor 抢占，这是从 MTC 自己的 `Task::execute()` 继承来的稳妥写法。

## 5. 参数 yaml 化：适配不同机械臂

07 里这些是硬编码的：`panda_arm`、`hand`、`panda_hand`、`ready`、`open`、`close`、抓取偏移、采样范围……换成别的机械臂就得改代码。本章把它们全部搬进 `config/pick_server.yaml`：

```yaml
pick_server:
  ros__parameters:
    arm_group_name: "panda_arm"
    eef_name: "hand"             # 末端执行器（用于 IK 与预抓取；无 end_effector 时置空 ""）
    hand_group_name: "hand"      # Connect 一并规划的夹爪组；不走 MoveIt 时置空 ""
    hand_frame_name: "panda_hand"
    home_pose: "ready"
    open_pose: "open"
    # detect_pose_deg: [-180.0, 90.0, -90.0, 0.0, -90.0, 0.0]  # 可选起始关节位姿
    object_frame: "world"
    object_radius: 0.035
    object_point_to_gripper: true
    grasp_z_range_deg: 60.0
    grasp_y_range_deg: 60.0
    grasp_angle_delta_deg: 15.0
    grasp_frame_roll_deg: 90.0
    grasp_frame_pitch_deg: 90.0
    grasp_frame_yaw_deg: 90.0
    grasp_frame_offset: 0.10
    approach_min_dist: 0.10
    approach_max_dist: 0.15
    max_ik_solutions: 8
    min_solution_distance: 1.0
    planning_timeout: 5.0
    max_solutions: 5
    cartesian_step_size: 0.01
    cartesian_jump_threshold: 1.5
    cartesian_max_vel_scaling: 0.2
    cartesian_max_acc_scaling: 0.2
    action_name: "pick"
```

换成另一台机械臂时，只需改 `arm_group_name` / `hand_group_name` / `hand_frame_name` / 两个命名姿态名，以及按需调整采样范围与偏移，**无需改一行 C++**。仓库里附了一份实测可用的 MR600 示例：`config/pick_server_mr600.yaml`（`jaka_arm` + `gripper_link` + `grasp_frame_offset: 0.1` + `object_frame: base_link` + 空 `eef`/`hand_group`）。该例中 `gripper_link` 停在球心前方 10cm、指尖到球心；若希望法兰本身落在球心，可改成 `hand_frame_name: eef_link` + `offset: 0`。

> **夹爪不走 MoveIt 时**（没有夹爪规划组、finger 不由 MoveIt 控制，但碰撞模型里带夹爪）：把 `hand_group_name` 置空 `""`，并把 `eef_name` 也置空 `""`（SRDF 没有 `end_effector` 时不能把它设成空串以外的值）。此时 `Connect` 只规划机械臂，`hand_frame_name`（碰撞模型中的法兰/夹爪 link）仍用于抓取 IK 与碰撞检测。需保证 finger 固定、且与任务起点状态一致（通常指 finger 初始就固定不动），否则 `Connect` 的关节一致性检查会报 `Deviation in joint ...`。配置了 `hand_group_name`（如 Panda 的 `hand`）时，`Connect` 会一并规划该组，使 finger 与当前状态对齐，从而避免该报错。

> **`object_frame`**：物体位姿发布在哪个坐标系。Panda 仿真有 `virtual_joint`，可用 `world`；MR600 这类没有虚拟关节、根 link 为 `base_link` 的模型要改成 `base_link`，否则规划场景里会出现 `Unknown frame: world`。

> **`grasp_frame_*`**：抓取坐标系 = `Rx(roll)·Ry(pitch)·Rz(yaw)`，再沿物体 z 平移 `offset`。`90/90/90` 让工具 z 轴指向物体（与 `07_pick_sphere`、MR600 的 `MakeRadialPose` 一致）；`offset` 用来把法兰/手掌退到球心之外，使指腹落在球面附近。

### 5.1 一个容易漏掉的坑：MoveRelative 的 ik_frame

接近 Stage 必须显式设置 `ik_frame`：

```cpp
approach->setIKFrame(params_.hand_frame);
```

本仓库当前版本的 `MoveRelative` 通过 **`ik_frame`（PoseStamped）** 确定被移动的 link，并不存在 `link` 属性。旧写法 `properties().set("link", ...)` 只会创建一个没人读取的未声明属性；不设置 `ik_frame` 时会退化为“规划组的默认末端 tip”，而 SRDF 中未定义 `end_effector` 的机械臂（如 MR600 的 `jaka_arm`）没有唯一 tip，于是 `getRobotTipForFrame()` 直接返回 `missing ik_frame`，表现为 `03.1 approach sphere (0/N): missing ik_frame`。Panda 因为有 `end_effector` 才“碰巧”能跑通。


## 6. 一个必须踩的坑：automatically_declare

`pick_server.cpp` 的 `main` 里这一行**不能少**：

```cpp
rclcpp::NodeOptions options;
options.automatically_declare_parameters_from_overrides(true);
auto node = std::make_shared<rclcpp::Node>("pick_server", options);
```

否则会出现一个非常隐蔽的故障：

1. `--params-file` 传入的 `ompl.request_adapters` 等多行参数不会被声明、节点读不到；
2. `PipelinePlanner` 创建 `PlanningPipeline` 时，因读不到 `request_adapters`，**不加载任何 planning request adapter**；
3. 于是 `Add Time Optimal Parameterization` 没有运行，OMPL 生成的轨迹时间戳全是 0；
4. 执行时 `panda_arm_controller` 报 `Time between points 0 and 1 is not strictly increasing`，拒绝执行。

现象是“规划成功、执行失败”，而 move_group 和普通 Demo 节点都正常（它们用了自动声明）。日志里的 `It looks like the planning volume was not specified` 和缺失的 `Using planning request adapter ...` 就是线索。

> 本章把 `MoveItConfigsBuilder(...).to_dict()` 与 yaml 参数合并成一个 dict 传入，也是为了减少参数加载的不确定性。

## 7. 运行

一条命令拉起仿真、move_group 与 action server：

```bash
ros2 launch mtc_server pick_server.launch.py             # 带 RViz
ros2 launch mtc_server pick_server.launch.py use_rviz:=false   # 无界面
```

另一个终端发送目标：

```bash
ros2 action send_goal /pick mtc_server/action/Pick \
  "{object_x: 0.567, object_y: -0.182, object_z: 0.726}" --feedback
```

预期 feedback 序列（节选）：

```text
stage: 初始化            progress: 0.05
stage: 加载机器人模型并初始化 progress: 0.10
stage: 规划中            progress: 0.15
stage: 规划中，已找到 3 个解 progress: 0.30
stage: 规划完成，开始执行 progress: 0.40
stage: 执行中 (1/12)     progress: 0.40
...
stage: 执行中 (12/12)    progress: 1.00
stage: 完成
```

Result：`success: true`，`message: 已移动到物体抓取位姿`。

## 8. 动手练习

1. 把 `object_radius` 改成 0.05，观察抓取是否仍成功（超过夹爪最大开度会失败）。
2. 换一台机械臂（或改一个 group 名），只改 `pick_server.yaml`，验证无需改代码。
3. 给 Goal 增加一个可选的“抓取后是否返回 home”开关，并相应调整任务尾部。
4. 观察 `--feedback` 输出中规划与执行两段进度是如何衔接的，思考 0.40 这个分界点为何这样设计。
