# 第 02 章：最小 MTC 任务

对应源码：`src/mtc_tutorial/src/01_minimal.cpp`

## 学习目标

- 创建一个只有 `CurrentState + MoveTo` 的合法 Task。
- 理解 Node/Executor、Task 初始化、规划、发布解和执行的关系。
- 学会向 PlanningScene 添加圆柱碰撞物体。
- 在 RViz 中查看最小任务的 Stage 树。

## 1. 任务结构

```text
01 | minimal task
├── 01 current state     CurrentState（Generator）
├── 02 open hand         MoveTo + JointInterpolationPlanner（Propagator）
└── 03 move arm to ready MoveTo + PipelinePlanner（Propagator）
```

这个示例会做两件“看得见”的事：把夹爪打开、把机械臂移动到 SRDF 命名状态 `ready`。之所以叫“最小”，是因为它还没有抓取、IK、容器这些概念，但已包含所有 MTC 程序的共同骨架。

> 只有夹爪开合的动作非常小，容易误以为“没动”；真正明显的是 `03 move arm to ready` 这一段手臂运动。执行时请盯着整条手臂看。

## 2. 运行

终端 1：

```bash
ros2 launch mtc_tutorial bringup.launch.py
```

终端 2：

```bash
ros2 launch mtc_tutorial demo.launch.py demo:=01_minimal
```

默认只规划。若确认仿真环境和轨迹正常，可显式执行：

```bash
ros2 launch mtc_tutorial demo.launch.py demo:=01_minimal execute:=true
```

执行时预期看到：夹爪手指微微张开（约 3.5 cm，很小），**机械臂 7 个关节从当前姿态移动到 `ready` 姿态**（这段动作明显）。

修改物体初始位置：

```bash
ros2 launch mtc_tutorial demo.launch.py \
  demo:=01_minimal object_x:=0.45 object_y:=-0.20
```

最小任务不会与物体交互，但 RViz 的 PlanningScene 中应显示绿色圆柱。这一步用来确认场景接口工作正常（圆柱只是一个“摆在场景里的目标”，不参与本任务运动）。

## 3. 代码精读

### 3.1 为什么需要独立 spin 线程

源码 `main()` 创建 `MultiThreadedExecutor`，并在线程中调用 `executor.spin()`，主线程再执行 `setupPlanningScene()` 和 `doTask()`。

原因是 MTC 并不只是本地数学计算：

- `CurrentState` 需要通过 ROS 服务获取当前场景。
- PlanningSceneInterface 需要服务通信。
- `task.execute()` 需要 Action 反馈和结果回调。
- RobotModel 加载和参数访问也可能依赖节点接口。

如果没有 Executor 处理回调，规划线程可能一直等待响应。

### 3.2 添加碰撞物体

`setupPlanningScene()` 创建 `moveit_msgs::msg::CollisionObject`：

```cpp
object.id = "object";
object.header.frame_id = "world";
object.operation = moveit_msgs::msg::CollisionObject::ADD;
```

圆柱尺寸顺序是：

```cpp
object.primitives[0].dimensions = { 0.1, 0.02 };  // {高度, 半径}
```

`object.pose` 表示圆柱中心位姿。最后调用：

```cpp
planning_scene_interface.applyCollisionObject(object);
```

该操作发给 move_group 维护的场景。后续章节中 `GenerateGraspPose` 会根据对象 ID `"object"` 找到它。

**顺序很重要：**本程序先添加物体，再创建和初始化 Task。`CurrentState` 才能捕获包含该物体的场景。

### 3.3 创建 Task 并加载模型

```cpp
mtc::Task task;
task.stages()->setName("01 | minimal task");
task.loadRobotModel(node_);
```

`loadRobotModel()` 从 launch 传入的 `robot_description` 和 `robot_description_semantic` 等参数构造模型。Panda 的 `hand`、`open` 等名称最终来自 URDF/SRDF，而不是 MTC 内置常量。

### 3.4 CurrentState

```cpp
auto current_state = std::make_unique<mtc::stages::CurrentState>("01 current state");
task.add(std::move(current_state));
```

它完成两件事：

1. 获取当前机器人关节状态。
2. 获取当前 PlanningScene，包括刚加入的圆柱。

`std::move` 转移的是 Stage 所有权。加入后由 Task 管理其生命周期。

### 3.5 MoveTo 与命名状态

```cpp
auto interpolation = std::make_shared<mtc::solvers::JointInterpolationPlanner>();
auto open_hand = std::make_unique<mtc::stages::MoveTo>("02 open hand", interpolation);
open_hand->setGroup("hand");
open_hand->setGoal("open");
```

这里三个名称各有来源：

| 名称 | 来源 |
|---|---|
| `hand` | Panda SRDF 中的规划组 |
| `open` | `hand` 组的 SRDF 命名状态 |
| `JointInterpolationPlanner` | 本程序选择的 MTC Solver |

`MoveTo` 也支持关节 map、RobotState 或 PoseStamped，不只是命名状态。

### 3.6 让手臂动起来：第二个 MoveTo

夹爪开合幅度很小，为了让“最小任务”也能明显看到运动，代码里紧接着加了一步：

```cpp
auto pipeline = std::make_shared<mtc::solvers::PipelinePlanner>(node_);
auto move_arm = std::make_unique<mtc::stages::MoveTo>("03 move arm to ready", pipeline);
move_arm->setGroup("panda_arm");
move_arm->setGoal("ready");
task.add(std::move(move_arm));
```

这里换了 `PipelinePlanner`（默认 OMPL），因为它做的是机械臂自由空间避障规划，与夹爪的关节插值不同。`ready` 是 Panda SRDF 里 `panda_arm` 组的命名状态。

### 3.7 init、plan、publish 和 execute

```cpp
task_.init();
task_.plan(max_solutions_);
task_.introspection().publishSolution(*task_.solutions().front());
task_.execute(*task_.solutions().front());  // 仅 execute=true 时
```

四者不要混淆：

- `init()`：检查 Stage 结构、属性和模型。
- `plan()`：搜索完整成功解；不运动机器人。
- `publishSolution()`：把解发布给 RViz；不运动机器人。
- `execute()`：请求 move_group 执行轨迹；会驱动仿真/真实控制器。

访问 `front()` 前必须先确认 `plan()` 成功，否则空容器访问是错误用法。

## 4. RViz 观察步骤

1. 展开 Task，确认有三个 Stage。
2. 点击 `CurrentState`，查看其输出状态。
3. 点击 `open hand`，选择成功 Solution，看手指关节变化。
4. 点击 `move arm to ready`，选择成功 Solution，拖动时间轴回放——这一段手臂运动最明显。
5. 查看 Solution 的 cost。
6. 默认模式下再次点击 Solution 可重复回放，不会执行真实轨迹。

## 5. 动手实验

### 实验 A：把手臂目标改成别的命名状态

`move arm to ready` 已经演示了手臂运动。试着把目标改成 `extended`：

```cpp
move_arm->setGoal("extended");
```

重新编译运行，比较两者手臂轨迹差异。思考：关节插值和 OMPL 在这里有何差异？如果中间加入障碍物，关节插值是否仍能可靠避障？

### 实验 B：让规划失败

把目标改成 SRDF 中不存在的名字，例如：

```cpp
open_hand->setGoal("this_state_does_not_exist");
```

观察是初始化阶段还是规划阶段报错。实验后恢复为 `open`。

### 实验 C：增加第三个运动

在 `move arm to ready` 后再增加一步 `MoveTo("close hand")`，目标为 `close`。预期 Stage 树有四个节点，完整 Solution 包含先开、再移臂、再合三个子轨迹。

## 6. 常见错误

- **卡住没有规划结果：**确认 bringup 已启动，且代码保留 Executor spin 线程。
- **找不到 `open`：**确认加载的是 Panda SRDF，而不是另一台机器人的配置。
- **RViz 没有任务：**Demo 进程必须保持运行，且 Solution Topic 是 `/solution`。
- **规划成功、执行失败：**检查 ExecuteTaskSolutionCapability 和控制器，不要反复修改规划器。
- **物体不可见但规划成功：**最小任务不依赖物体；检查 PlanningScene Display 和物体添加日志。

## 本章检查点

你能解释 `CurrentState` 捕获的两类信息、`MoveTo` 三个关键配置、夹爪（关节插值）与手臂（OMPL）两种 Solver 的区别，以及 `plan()` 和 `execute()` 的本质区别。下一章将用 FixedState 构造可重复起点，并学习笛卡尔相对运动。
