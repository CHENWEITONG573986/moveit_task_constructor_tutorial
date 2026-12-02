# 第 03 章：FixedState 与笛卡尔相对运动

对应源码：`src/mtc_tutorial/src/02_cartesian.cpp`

## 学习目标

- 用 `FixedState` 构造完全可重复的初始 PlanningScene。
- 使用 `MoveRelative` 表达平移和旋转。
- 理解 `Vector3Stamped`、`TwistStamped` 的坐标系含义。
- 配置 `CartesianPath`，并理解它为什么会失败。

## 1. 任务结构

```text
FixedState(ready)
  → MoveRelative(world x +0.10 m)
  → MoveRelative(world y -0.10 m)
  → MoveRelative(绕 world z 旋转 45°)
  → MoveTo(ready，关节插值)
```

前三个运动使用 `CartesianPath`，最后一个使用 `JointInterpolationPlanner`。同一个 Task 可以按运动目的切换 Solver。

## 2. 运行

```bash
# 终端 1 保持 Panda bringup 运行
ros2 launch mtc_tutorial demo.launch.py demo:=02_cartesian
```

在 RViz 中依次选择 5 个 Stage，观察：

- 前两个 Stage 的末端轨迹应分别沿世界 x、y 方向。
- 旋转 Stage 主要改变末端姿态。
- 最后的 `return ready` 回到 SRDF 命名状态，不要求末端走直线。

显式执行：

```bash
ros2 launch mtc_tutorial demo.launch.py demo:=02_cartesian execute:=true
```

注意：示例从 **FixedState(ready)** 规划，而不是读取当前状态。只有实际起点与规划起点相容时才应执行。

## 3. FixedState 与 CurrentState 的区别

源码先创建 PlanningScene：

```cpp
auto scene = std::make_shared<planning_scene::PlanningScene>(task.getRobotModel());
auto& state = scene->getCurrentStateNonConst();
state.setToDefaultValues();
state.setToDefaultValues(state.getJointModelGroup("panda_arm"), "ready");
state.update();
```

然后包装为 Stage：

```cpp
auto initial = std::make_unique<mtc::stages::FixedState>("01 fixed ready state");
initial->setState(scene);
```

| 对比项 | CurrentState | FixedState |
|---|---|---|
| 起点来源 | move_group 当前状态 | 代码显式构造 |
| 是否包含当前世界物体 | 通常会获取当前 PlanningScene | 只包含你加入该场景的内容 |
| 可重复性 | 受机器人当前状态影响 | 高 |
| 常见用途 | 实际任务起点 | 教学、测试、预定义双向规划 |

调用 `state.update()` 是为了在修改关节后更新正运动学缓存。构造场景时不要遗漏状态初始化，否则部分关节可能处于非预期值。

## 4. 平移：Vector3Stamped

```cpp
geometry_msgs::msg::Vector3Stamped direction;
direction.header.frame_id = "world";
direction.vector.x = 0.10;
move_x->setDirection(direction);
```

这里同时有两类信息：

1. **方向/增量数值：**`vector.x = 0.10`。
2. **表达坐标系：**`frame_id = "world"`。

若把 `frame_id` 改成 `panda_hand`，同样的 x 分量就变成“沿手的局部 x 轴”，轨迹会完全不同。方向向量不是单纯三个浮点数，坐标系是语义的一部分。

笛卡尔运动还涉及“哪个 Link 被移动”。复杂任务中可用 `setIKFrame()` 或相关 `link` 属性明确指定；不要默认所有机器人的 Solver 末端都恰好是期望工具尖点。

## 5. 旋转：TwistStamped

```cpp
geometry_msgs::msg::TwistStamped direction;
direction.header.frame_id = "world";
direction.twist.angular.z = M_PI / 4.0;
rotate_z->setDirection(direction);
```

只设置 `angular.z`，因此表达绕世界 z 轴的相对旋转。虽然消息名叫 `Twist`，在 `MoveRelative::setDirection()` 中它描述的是相对运动，不是直接下发给控制器的速度。

Twist 也可同时包含线性和角向分量，用来表达复合相对运动。实际使用时应检查机器人 IK 和路径跟踪能否同时满足两者。

## 6. CartesianPath 的关键参数

源码设置：

```cpp
cartesian->setStepSize(0.01);
cartesian->setJumpThreshold(1.5);
cartesian->setMaxVelocityScalingFactor(0.2);
cartesian->setMaxAccelerationScalingFactor(0.2);
```

| 参数 | 含义 | 调大/调小的影响 |
|---|---|---|
| `step_size` | 笛卡尔路径离散步长 | 小：更精细但计算量更大；大：可能漏掉约束问题 |
| `jump_threshold` | 相邻 IK 关节解跳变限制 | 过严会拒绝可行路径，过松可能产生关节突变 |
| 速度缩放 | 时间参数化后的最大速度比例 | 只影响运动快慢，不会把不可行路径变可行 |
| 加速度缩放 | 最大加速度比例 | 影响轨迹时间和执行平滑性 |

降速不是解决规划失败的通用方法。规划失败优先检查 IK、碰撞、限位、目标方向和步长。

## 7. 最后的 MoveTo

```cpp
auto interpolation = std::make_shared<mtc::solvers::JointInterpolationPlanner>();
return_ready->setGroup("panda_arm");
return_ready->setGoal("ready");
```

这里关注的是“回到指定关节状态”，不再要求末端直线，因此换成关节插值。若有障碍或复杂姿态约束，应使用 `PipelinePlanner` 或其他适合避障的 Solver，而不是盲目沿用关节插值。

## 8. 动手实验

### 实验 A：改变方向坐标系

把第一个平移改为：

```cpp
direction.header.frame_id = "panda_hand";
direction.vector.z = 0.10;
```

比较它与 `world +x` 的末端轨迹。记录：局部坐标系方向会不会随当前姿态改变？

### 实验 B：逐步放大位移

依次把 x 位移改为 `0.2`、`0.4`、`0.8`，重新编译运行。观察在哪个阶段出现：

- 超出工作空间。
- 关节限位。
- IK 不连续。
- 笛卡尔路径完整率不足。

失败是有价值的学习结果，应在 RViz 查看具体 Stage，而不是只看终端最后的“失败”。

### 实验 C：限制最小/最大距离

在抓取章节的接近运动中使用：

```cpp
stage->setMinMaxDistance(0.10, 0.15);
```

给本章 x 平移也加入最小/最大距离，思考这与只有一个方向向量时有何区别，以及 MTC 为什么能在一段距离区间内选择更容易连接的状态。

## 9. 常见错误

- **世界方向和夹爪方向混淆：**先检查 `header.frame_id`。
- **旋转方向不符合预期：**确认使用右手坐标系，并区分 world z 与工具 z。
- **规划只在某个相对运动失败：**查看该 Stage 的 IK、碰撞和关节限位信息，不要先改整个任务。
- **FixedState 执行时控制器报错或轨迹跳变：**实际机器人状态可能与固定起点不一致。
- **改大 jump threshold 后仍失败：**跳变阈值只处理一类问题，不能修复不可达目标。

## 本章检查点

你能独立构造一个 FixedState，用 world 和工具坐标系各写一段 MoveRelative，并解释 step size、jump threshold 和速度缩放分别控制什么。下一章把这些知识组合成真正的抓取序列。
