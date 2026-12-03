# 第 01 章：MoveIt Task Constructor 核心概念

> 本章面向已经掌握 MoveIt 2 / MoveGroup 基本概念、希望深入理解 MTC 内部机制的读者，使用专业术语并给出精确定义。若你是第一次接触，建议先阅读 [MoveIt 官方 MTC 概念页](https://moveit.picknik.ai/humble/doc/examples/moveit_task_constructor/moveit_task_constructor_tutorial.html)与 ICRA 2019 论文，再回来看本章。

## 1. MTC 的定位与问题域

**MoveIt Task Constructor（MTC）** 是构建在 MoveIt 之上、用于求解**多阶段操作任务**（manipulation task）的规划框架。其核心思想源自 ICRA 2019 论文 *Task Constructor: A Framework for Hierarchical Decomposition of Manipulation Tasks*（Bielefeld University / PickNik）。

与 MoveGroup 的“单次运动规划”不同，MTC 要解决的是**一组相互依赖的子问题**。一个 pick-and-place 任务可分解为：

```text
current state → open gripper → move to pregrasp → approach → grasp IK
  → allow collision → close gripper → attach object → lift
  → move to place → place IK → open gripper → detach → retreat → home
```

这些子问题之间存在**因果依赖**（前一步的末端状态是后一步的起始状态）与**解空间耦合**（某个抓取朝向可能没有 IK 解，或无法被前一段自由空间运动连接）。MTC 通过以下机制统一表达并求解：

1. **Stage**：将每个子问题封装为可独立求解、可组合的阶段。
2. **PlanningScene 作为公共接口**：相邻 Stage 通过携带 `PlanningScene` 的中间状态交换解假设。
3. **层次化容器**：用 Container 表达串行、并行、回退、合并等组合语义。
4. **代价驱动**：为候选解赋予代价（cost），在组合空间内做启发式搜索。

## 2. 核心抽象

### 2.1 Task

`moveit::task_constructor::Task` 是顶层规划问题，本质上是 Stage 树的根节点。默认情况下 Task 自身表现为一个 `SerialContainer`。它负责：

- 加载 `RobotModel`（`loadRobotModel()`）。
- 维护根级公共属性（Property）。
- 初始化整棵 Stage 树（`init()`）。
- 调用 `plan(N)` 搜索完整解。
- 持有并排序 `solutions()`。
- 通过 introspection 发布任务结构与解，供 RViz 可视化。
- 通过 `execute(solution)` 执行完整解。

### 2.2 Stage

`Stage` 是任务的最小组合单元，代表一个可规划的子问题。每个 Stage 具有：

- 名称（name）与唯一 introspection id。
- 输入/输出接口（Interface）。
- 属性表（`PropertyMap`）。
- 解集合（successful / failed solutions）。
- 传播方向（propagation direction）。

Stage 的接口传播方向决定了它在组合中的合法位置，这是 MTC 区别于“命令式脚本”的关键约束。

### 2.3 PlanningScene

`planning_scene::PlanningScene` 是 MTC 各 Stage 之间传递的核心数据结构，包含：

- 机器人状态（robot state）与各 Link 的位姿。
- 世界碰撞物体（world collision objects）。
- 附着物体（AttachedBody）。
- 允许碰撞矩阵（Allowed Collision Matrix，ACM）。
- 场景约束与传感器/octomap 信息。

因此 `attachObject()` 之后的状态会携带“物体随手运动”的语义，供后续 Stage 的碰撞检查与位姿生成使用。

### 2.4 InterfaceState 与 Solution

- **InterfaceState**：Stage 接口之间的状态包装，可理解为“带 PlanningScene 的图节点”。
- **SubTrajectory**：连接两个 InterfaceState 的轨迹段（对应某规划组的一段关节轨迹）。
- **SolutionSequence**：多个子轨迹与场景修改按顺序组合成的完整候选解。
- **WrappedSolution**：Wrapper 对子解加工后的产物。

MTC 内部把任务看成一个图：节点是 InterfaceState，边是 SubTrajectory；完整解是从任务起点到终点的一条路径。

## 3. Stage 按结果流方向分类

MTC 根据 Stage **接收/产生解的方向**将其分为三类基本类型，外加包装器：

### 3.1 Generator（生成器）

Generator **不依赖相邻 Stage 提供输入**，独立计算候选结果，并向前、向后两个方向传播。

- `CurrentState`：通过 `get_planning_scene` 服务读取当前 PlanningScene，作为任务起点。
- `FixedState`：使用代码显式构造的 PlanningScene，输出完全确定的起始/目标状态。
- `GeneratePose` 族（见 3.5）：生成候选几何位姿。

Generator 之间不能直接串联，必须由 Connector 连接。

### 3.2 Propagator（传播器）

Propagator **接收一侧邻居的解**，求解子问题后把结果传播到另一侧。传播方向可为 forward、backward 或双向，部分实现支持 `restrictDirection()` 显式限制。

- `MoveTo`：移动到命名状态、关节状态、`RobotState` 或位姿目标。
- `MoveRelative`：做相对平移、旋转或关节偏移。
- `ModifyPlanningScene`：不改变机器人姿态，仅修改场景（碰撞许可、附着、增删物体）。
- `FixCollisionObjects`：检查并修正轻微碰撞（如按方向平移穿透物体）。

正向传播时 `approach` 可理解为“向前接近”，反向传播时同一 Stage 可用于从抓取状态反推预抓取状态——这是 MTC 与“自上而下脚本”的本质差异。

### 3.3 Connector（连接器）

Connector **同时接收左右两侧的接口状态**，规划一条连接轨迹，但**不将任何邻居状态继续向外传播**。

```text
CurrentState ──→ Connect ←── GenerateGraspPose/ComputeIK
```

两个 Generator 各自产生状态，中间用 `Connect`（通常配 `PipelinePlanner`）把两端接起来。缺少 Connect 时，两个 Generator 之间无法形成完整轨迹。

### 3.4 Wrapper（包装器）

Wrapper **包含单个子 Stage**，对子解进行转换或过滤，自身不引入新的运动规划。典型实现：

- `ComputeIK`：把子 Stage 输出的 `target_pose`（笛卡尔位姿）转换为带关节状态的解。

```text
GenerateGraspPose（输出 target_pose）
        ↓ 被包装
     ComputeIK
        ↓
输出带关节状态和 target_pose 的候选解
```

### 3.5 Monitoring Generator（监控生成器）

`GeneratePose` 及其派生类（`GenerateGraspPose` / `GeneratePlacePose` / `GenerateRandomPose`）是**监控生成器**：它们不依赖相邻 Stage，而是**监控另一个 Stage 的解**来获取信息。

- `GenerateGraspPose` 通常监控 `CurrentState`，从中读取物体位姿与形状，围绕物体 z 轴按 `angle_delta` 采样候选抓取朝向。
- `GeneratePlacePose` 通常监控 `attach_object` 阶段，据此获知物体附着关系，推导放置目标在世界系中的位姿。

监控关系通过裸指针建立（`setMonitoredStage(Stage*)`），因此必须保证被监控 Stage 的生命周期覆盖整个 Task。

## 4. Container 按层级组织分类

`ContainerBase` 是所有容器的基类，支持 `add()` / `insert()` / `remove()` / `findChild()` 及 `pruning` 剪枝开关。容器也是 Stage，因此可嵌套。

### 4.1 SerialContainer（串行容器）

按顺序串联子 Stage，**只输出端到端成功的完整子序列**。Task 根默认即为 SerialContainer。

### 4.2 ParallelContainerBase 及其派生

并行容器并非指多线程并发计算，而是**子 Stage 组合语义**：

| 派生类 | 语义 | 输出 |
|---|---|---|
| `Alternatives` | 各子分支都尝试，收集所有候选 | 按代价排序的所有解 |
| `Fallbacks` | 按优先级依次尝试，前一成功即停止后续 | 当前成功优先级的解 |
| `Merger` | 各子 Stage 作用于**互不重叠的规划组**，全部成功后再合并 | 合并到同一时间轴的单条轨迹 |

- **Alternatives** 适合“多规划器 / 多代价比较”。
- **Fallbacks** 适合“快速方法优先、失败后更强方法兜底”（如 Cartesian → OMPL）。
- **Merger** 适合“手臂与夹爪同时运动”，要求子解作用于不同规划组，否则同一时间戳上的关节状态会冲突。

### 4.3 WrapperBase

包装器基类，仅允许包裹单个子 Stage，子解通过 `onNewSolution()` 加工后提升到外部接口。

## 5. Solver（求解器）

`solvers::PlannerInterface` 是求解器基类。Stage 通过传入的 Solver 真正完成轨迹计算：

| Solver | 适用场景 | 关键参数 |
|---|---|---|
| `PipelinePlanner` | 机械臂自由空间避障规划（默认 OMPL 管线） | `pipeline_id`、`planner_id`、超时 |
| `JointInterpolationPlanner` | 已知关节目标间的简单插值（如夹爪开合） | 无避障能力 |
| `CartesianPath` | 末端直线/旋转的笛卡尔运动 | `step_size`、`jump_threshold`、速度/加速度缩放、路径完整率 |

一个 Task 可同时使用多个 Solver：自由运动用 OMPL，夹爪用关节插值，接近/抬起/后退用笛卡尔。

## 6. Property 系统

每个 Stage 持有 `PropertyMap`。属性既承载**配置**（规划组、IK 帧、超时等），也承载**接口数据**（如 ComputeIK 的 `target_pose`）。

- `setProperty(name, value)`：直接设置。
- `getProperty<T>(name)`：读取。
- `configureInitFrom(Stage::PARENT, {...})`：从**父容器**继承指定配置项。
- `configureInitFrom(Stage::INTERFACE, {...})`：从**相邻/被包装 Stage 的解接口**读取数据。
- `exposeTo(child->properties(), {...})`：把父容器的属性暴露给子容器。

典型例子：抓取任务在 Task 根设置

```cpp
task.setProperty("group", "panda_arm");
task.setProperty("eef", "hand");
task.setProperty("ik_frame", "panda_hand");
```

子 Stage 用 `configureInitFrom(PARENT, {"group"})` 继承 `group`；而 `ComputeIK` 的 `target_pose` 来自被包装的 `GenerateGraspPose`，因此使用 `configureInitFrom(INTERFACE, {"target_pose"})`。混淆 `PARENT` 与 `INTERFACE` 是最常见的配置错误。

## 7. Cost（代价）

`CostTerm` 是解的代价计算接口。轨迹类 Stage 默认使用路径长度，可用 `setCostTerm()` 替换。内置实现包括：

- `PathLength`：关节空间路径长度（可带关节权重）。
- `TrajectoryDuration`：轨迹执行时长。
- `LinkMotion`：指定 Link 的笛卡尔运动长度。
- `DistanceToReference`：到参考关节状态的加权距离。
- `Clearance`：与碰撞距离倒数相关的安全余量。
- `LambdaCostTerm`：自定义函数。
- `Constant`：固定惩罚/偏好。

完整任务的代价由各子解累积，`task.solutions().front()` 是当前最低总代价解。注意不同代价项的量纲不同，直接混比不等价于严谨的多目标优化。

## 8. 生命周期

标准调用顺序：

```text
创建 Node + 启动 Executor（处理服务/回调）
  → 准备 PlanningScene 中的物体（若使用 CurrentState）
  → createTask()：加载 RobotModel、创建 Solver、组装 Stage
  → task.init()：检查 Stage 结构、属性与模型（可能抛 InitStageException）
  → task.plan(N)：搜索并保留完整解
  → introspection().publishSolution()：RViz 可视化
  → （可选）task.execute(solution)：经 ExecuteTaskSolutionCapability 执行
  → 节点保持存活，introspection 持续发布
```

`plan()` 只搜索不执行；`execute()` 才经 move_group 的 `ExecuteTaskSolutionCapability` 把完整解翻译为 `MotionPlanRequest` 并交给控制器执行。

## 9. 完整抓取放置的 Stage 树

```text
Task（根 SerialContainer）
├── CurrentState                       Generator
├── MoveTo(open hand)                  Propagator
├── Connect(move to pick)              Connector
├── SerialContainer(pick object)
│   ├── MoveRelative(approach)         Propagator
│   ├── ComputeIK                      Wrapper
│   │   └── GenerateGraspPose          Monitoring Generator
│   ├── ModifyPlanningScene            allow hand-object collision
│   ├── MoveTo(close hand)             Propagator
│   ├── ModifyPlanningScene            attach object
│   └── MoveRelative(lift)             Propagator
├── Connect(move to place)             Connector
├── SerialContainer(place object)
│   ├── ComputeIK                      Wrapper
│   │   └── GeneratePlacePose          Monitoring Generator
│   ├── MoveTo(open hand)              Propagator
│   ├── ModifyPlanningScene            forbid hand-object collision
│   ├── ModifyPlanningScene            detach object
│   └── MoveRelative(retreat)          Propagator
└── MoveTo(return home)                Propagator
```

## 10. 术语对照表

| 术语 | 含义 |
|---|---|
| Task | 顶层规划问题，Stage 树根 |
| Stage | 一个可规划子问题 |
| PlanningScene | 机器人状态 + 世界物体 + 附着物体 + ACM 的场景快照 |
| InterfaceState | Stage 接口间传递的状态 |
| SubTrajectory | 一段关节轨迹 |
| SolutionSequence | 完整候选解 |
| Generator / Propagator / Connector | 按结果流方向划分的 Stage |
| Wrapper | 包裹单个子 Stage 并加工其解 |
| Monitoring Generator | 监控另一 Stage 解的生成器 |
| SerialContainer / Alternatives / Fallbacks / Merger | 容器组合语义 |
| Solver | 真正执行轨迹计算的算法实现 |
| Property | Stage 的配置或接口数据 |
| CostTerm | 解的代价计算 |
| introspection | MTC 的可视化/调试接口 |

## 延伸阅读

- ICRA 2019 论文：https://pub.uni-bielefeld.de/download/2918864/2933599/paper.pdf
- MTC 官方概念与示例：https://moveit.picknik.ai/humble/doc/examples/moveit_task_constructor/moveit_task_constructor_tutorial.html
- MTC API：https://moveit.github.io/moveit_task_constructor/
- 更多 Stage 细节：`references.md`
