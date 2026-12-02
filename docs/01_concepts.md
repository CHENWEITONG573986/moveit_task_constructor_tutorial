# 第 01 章：MTC 核心概念

## 学习目标

- 理解 MTC 为什么不是“按顺序调用几次 MoveGroup”。
- 区分 Generator、Propagator、Connector 和 Wrapper。
- 区分 Serial、Alternatives、Fallbacks 和 Merger。
- 理解 PlanningScene、InterfaceState、Property 和 Cost 在 Stage 间的作用。

## 1. MTC 解决什么问题

普通 MoveIt 接口适合回答一个局部问题，例如“从状态 A 规划到状态 B”。抓取放置则包含相互依赖的多个问题：

```text
当前状态 → 打开夹爪 → 移动到预抓取 → 直线接近 → 抓取 IK
        → 允许接触 → 闭合夹爪 → 附着物体 → 抬起
        → 移动到放置区 → 放置 IK → 松开 → 分离物体 → 后退 → 回 home
```

这里不能只规划一次，因为：

- 抓取位姿有多个候选，某些朝向没有 IK，某些 IK 无法被前一段路径连接。
- 附着物体后，碰撞模型发生变化，后续规划必须携带这个变化。
- 前一段的终点就是后一段的起点，局部成功不保证全局成功。
- 需要同时保留多个候选完整解，并按代价比较。

MTC 把每个局部问题封装为 **Stage**，让 Stage 通过状态接口交换候选解，最后搜索整条任务链。

## 2. Task、Stage 与 PlanningScene

### Task

`mtc::Task` 是顶层问题，也是一棵 Stage 树的根。它本身表现为串行容器，负责：

- 加载 `RobotModel`。
- 保存公共属性。
- 初始化 Stage 树。
- 调用 `plan()` 搜索完整解。
- 保存并排序 `solutions()`。
- 通过 introspection 发布任务结构和解。
- 通过 `execute()` 执行一个完整解。

### Stage

Stage 是一个可规划的子问题。`MoveTo`、`MoveRelative`、`Connect` 和 `ModifyPlanningScene` 都是 Stage。每个 Stage 可以有零个、一个或多个成功/失败候选。

### PlanningScene

PlanningScene 不只是机器人关节角，还包括：

- 机器人状态和 Link 位姿。
- 世界碰撞物体。
- AttachedBody，例如已经附着在手上的物体。
- Allowed Collision Matrix（ACM）。
- 场景相关属性。

MTC 的候选解会携带场景状态，所以 `attachObject()` 后的状态可以传给 `lift` 和 `place`。

### InterfaceState

InterfaceState 是 Stage 接口之间传递的状态包装。可以先把 MTC 想成在传递“带 PlanningScene 的图节点”，而轨迹是连接这些节点的边。

```text
InterfaceState --[SubTrajectory]--> InterfaceState --[SubTrajectory]--> InterfaceState
```

`SolutionSequence` 再把多个子轨迹和场景修改组合成完整 Solution。

## 3. 按结果传播方向分类

### 3.1 Generator：生成器

Generator 不依赖相邻 Stage 提供输入就能产生状态，并向前后输出。

常见类型：

| Stage | 用途 |
|---|---|
| `CurrentState` | 从 move_group 获取当前 PlanningScene 和机器人状态 |
| `FixedState` | 使用代码中构造好的固定 PlanningScene |
| `GenerateGraspPose` | 围绕物体生成多个候选抓取位姿 |
| `GeneratePlacePose` | 生成放置位姿候选 |

`GenerateGraspPose` 还是 Monitoring Generator：它监控另一个 Stage 的解，从中读取物体信息。因此它既有监控关系，又参与当前串行链的接口连接。

### 3.2 Propagator：传播器

Propagator 接收一侧状态，计算后向另一侧传播。

| Stage | 输入到输出的典型含义 |
|---|---|
| `MoveTo` | 从邻居状态规划到指定命名状态、关节状态或位姿 |
| `MoveRelative` | 从邻居状态做相对平移、旋转或关节偏移 |
| `ModifyPlanningScene` | 不改变机器人姿态，修改碰撞/附着/物体状态 |

很多 Propagator 支持双向传播。正向时 `approach` 可理解为“向前移动”，反向时同一个定义可用于从抓取状态反推预抓取状态。因此 MTC 不是简单的自上而下脚本执行器。

### 3.3 Connector：连接器

Connector 同时接收左右两侧的接口状态，规划一条连接轨迹，但不把某个邻居状态继续向外传播。

最常见的是：

```text
CurrentState → Connect ← GenerateGraspPose/ComputeIK
```

两个 Generator 都能独立产生状态，中间的 `Connect` 负责用 OMPL 等规划器把两端接起来。缺少它时，MTC 无法把当前状态与候选抓取状态连成完整轨迹。

### 3.4 Wrapper：包装器

Wrapper 包含一个子 Stage，并转换或筛选它的解。

`ComputeIK` 是最典型的 Wrapper：

```text
GenerateGraspPose 输出 target_pose
             ↓
        ComputeIK 包装
             ↓
输出带关节状态和 target_pose 的候选解
```

位姿生成器只回答“手应该在哪里”，`ComputeIK` 回答“关节应该怎样配置才能到那里”。

## 4. 按层级组织分类：Container

| 容器 | 子 Stage 的关系 | 成功条件/输出 |
|---|---|---|
| `SerialContainer` | 顺序串联 | 只输出端到端成功的完整子序列 |
| `Alternatives` | 多个替代分支 | 收集各分支解，按代价排序 |
| `Fallbacks` | 按优先级逐个尝试 | 前一个失败才尝试后一个 |
| `Merger` | 不同规划组的并行子问题 | 子问题都有解，并把轨迹合并到同一时间轴 |

“Parallel Container”描述的是**任务组合语义**，不要简单理解为一定使用多个 CPU 线程并行计算。

## 5. 三类常用 Solver

| Solver | 适合 | 不适合/注意事项 |
|---|---|---|
| `PipelinePlanner` | 机械臂自由空间规划、避障 | 依赖 OMPL 等 MoveIt 规划管线配置 |
| `JointInterpolationPlanner` | 夹爪开合、已知关节目标间简单插值 | 不会自动搜索复杂避障路径 |
| `CartesianPath` | 直线接近、抬起、后退、末端旋转 | 可能受 IK、关节限位、碰撞和路径完整率影响 |

一个 Task 可以同时使用多个 Solver。官方抓取示例正是：自由运动用 OMPL，夹爪用关节插值，接近和抬起用笛卡尔规划。

## 6. Property：公共配置与接口数据

属性既可存普通配置，也可存 Stage 接口上的数据。

```cpp
task.setProperty("group", "panda_arm");
task.setProperty("eef", "hand");
task.setProperty("ik_frame", "panda_hand");
```

子 Stage 从父级继承：

```cpp
stage->properties().configureInitFrom(mtc::Stage::PARENT, { "group" });
```

`ComputeIK` 的 `target_pose` 来自被包装 Stage 的接口，所以使用：

```cpp
wrapper->properties().configureInitFrom(mtc::Stage::INTERFACE, { "target_pose" });
```

`exposeTo()` 则把父容器的属性暴露给子容器。常见混淆：

- `PARENT`：从任务/容器层级继承配置。
- `INTERFACE`：从相邻或被包装 Stage 的解接口读取数据。
- `setProperty()`：直接设置属性值。
- `exposeTo()`：建立容器间的属性可见关系，不等同于给每个 Stage 自动赋值。

## 7. Solution 与 Cost

每个成功候选可以有代价。轨迹 Stage 常默认使用路径长度，其他 CostTerm 包括：

- `PathLength`：关节路径长度。
- `TrajectoryDuration`：轨迹时间。
- `LinkMotion`：指定 Link 的笛卡尔运动长度。
- `Clearance`：与碰撞距离的倒数相关。
- `DistanceToReference`：到参考关节状态的距离。
- `LambdaCostTerm`：自定义函数。

完整任务代价由各子解累积。`task.solutions().front()` 是当前最低总代价解，不保证是真实任务中语义上最好的解；代价设计本身就是任务设计的一部分。

## 8. 初始化和执行生命周期

推荐固定采用以下顺序：

```text
创建 Node + 启动 Executor
        ↓
准备 move_group 场景中的物体（若使用 CurrentState）
        ↓
createTask：加载模型、创建 Solver、组装 Stage
        ↓
task.init()：检查结构和属性
        ↓
task.plan(N)：搜索并保留完整解
        ↓
publishSolution：RViz 检查
        ↓
（可选）task.execute：执行一个完整解
        ↓
节点保持存活，供 RViz 继续读取 introspection
```

规划成功不等于已经改变机器人。只有执行阶段才会向控制器发送轨迹并应用相应场景更新。

## 9. 一张图记住完整任务

```text
Task（根 SerialContainer）
├── CurrentState                 Generator
├── MoveTo(open hand)            Propagator
├── Connect(move to pick)        Connector
├── SerialContainer(pick)
│   ├── MoveRelative(approach)
│   ├── ComputeIK                Wrapper
│   │   └── GenerateGraspPose    Monitoring Generator
│   ├── ModifyPlanningScene      允许手/物体碰撞
│   ├── MoveTo(close hand)
│   ├── ModifyPlanningScene      attach
│   └── MoveRelative(lift)
├── Connect(move to place)
├── SerialContainer(place)
│   ├── ComputeIK
│   │   └── GeneratePlacePose
│   ├── MoveTo(open hand)
│   ├── ModifyPlanningScene      恢复碰撞
│   ├── ModifyPlanningScene      detach
│   └── MoveRelative(retreat)
└── MoveTo(return home)
```

## 思考与练习

1. 为什么 `CurrentState` 后不能不加 `Connect` 就直接放 `GenerateGraspPose`？
2. `attachObject()` 和单纯把夹爪闭合相比，后续规划场景多出了什么信息？
3. `Alternatives` 与 `Fallbacks` 都会尝试多个分支，它们对计算顺序和结果保留有何不同？
4. 为什么 `ComputeIK` 的 `target_pose` 使用 `INTERFACE`，而 `group` 使用 `PARENT`？

带着这些问题运行后续 Demo，会比只复制完整代码更容易建立直觉。
