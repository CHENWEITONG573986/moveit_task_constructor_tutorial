# 第 04 章：抓取——从接近到抬起

对应源码：`src/mtc_tutorial/src/03_pick.cpp`

## 学习目标

- 理解完整 pick 序列中每个 Stage 的必要性。
- 学会用 `Connect` 连接当前状态与候选抓取状态。
- 使用 `GenerateGraspPose + ComputeIK` 生成关节空间抓取解。
- 正确使用碰撞许可、attach 和直线抬起。
- 理解 Monitoring Stage 和非拥有 Stage 指针。

## 1. 任务结构

```text
CurrentState
→ MoveTo(open hand)
→ Connect(move to pick)
→ SerialContainer(pick)
   ├─ MoveRelative(approach)
   ├─ ComputeIK(GenerateGraspPose)
   ├─ ModifyPlanningScene(allow hand-object collision)
   ├─ MoveTo(close hand)
   ├─ ModifyPlanningScene(attach object)
   └─ MoveRelative(lift)
```

本章没有 place。规划成功表示找到一条“从当前状态到物体被附着并抬起”的完整轨迹。

## 2. 运行

```bash
ros2 launch mtc_tutorial demo.launch.py demo:=03_pick
```

修改物体位置：

```bash
ros2 launch mtc_tutorial demo.launch.py \
  demo:=03_pick object_x:=0.45 object_y:=-0.20
```

默认只规划。先在 RViz 中检查：

1. `move to pick` 是否有从当前状态到预抓取状态的轨迹。
2. `grasp pose IK` 是否至少有一个成功候选。
3. 闭合夹爪前是否已经允许手和物体接触。
4. `attach object` 后，物体是否随手移动。
5. `lift object` 是否沿 world +z 抬起。

## 3. Task 根属性

```cpp
task.setProperty("group", "panda_arm");
task.setProperty("eef", "hand");
task.setProperty("ik_frame", "panda_hand");
```

三个属性分别服务于：

- `group`：默认机械臂规划组。
- `eef`：末端执行器组，用于抓取和 IK。
- `ik_frame`：IK 位姿对应的机器人 Link。

进入 pick 容器前：

```cpp
task.properties().exposeTo(pick->properties(), { "eef", "group", "ik_frame" });
pick->properties().configureInitFrom(mtc::Stage::PARENT, { "eef", "group", "ik_frame" });
```

这使子容器能够访问根 Task 的公共配置。子 Stage 再按需要从 `PARENT` 继承，而不是到处硬编码。

## 4. 为什么需要 Connect

`CurrentState` 和 `GenerateGraspPose` 都是 Generator。两者都会生成状态，但没有谁负责规划它们之间的自由运动。

```cpp
auto move_to_pick = std::make_unique<mtc::stages::Connect>(
    "03 move to pick",
    mtc::stages::Connect::GroupPlannerVector{ { "panda_arm", pipeline } });
```

`Connect` 使用 `PipelinePlanner`（默认 OMPL 管线）连接两侧。每个候选抓取状态都可能得到不同连接结果：有些可达，有些碰撞，有些超时。MTC 会保留可形成完整任务的组合。

`setTimeout(5.0)` 限制该 Stage 的规划时间。增加超时可能帮助困难场景，但不能修复错误坐标系或不可达物体。

## 5. 为什么使用 SerialContainer

Task 根本身就是串行结构，pick 容器不是绝对必需，但有三个教学/工程价值：

- RViz 中把抓取的 7 个步骤组织成一个模块。
- 只把完整成功的 pick 序列作为容器解向外输出。
- 可以在其他 Task 中复用相同模块，形成模块化任务设计。

容器中的 Stage 使用 `pick->insert()`，不是 `task.add()`。加入位置决定了串行接口关系。

## 6. Approach：沿工具方向接近

```cpp
approach->setMinMaxDistance(0.10, 0.15);
direction.header.frame_id = "panda_hand";
direction.vector.z = 1.0;
```

Panda 夹爪局部 +z 是指尖前进方向。使用工具坐标系后，无论手在当前候选抓取朝向下怎样旋转，接近方向都相对于手定义。

`setMinMaxDistance(0.10, 0.15)` 给求解器一段距离区间，而不是要求某个不可调整的精确预抓取距离。这与自由空间 Connect、抓取 IK 一起形成可搜索的候选组合。

## 7. GenerateGraspPose：采样抓取位姿

```cpp
generate_grasp->setObject("object");
generate_grasp->setPreGraspPose("open");
generate_grasp->setAngleDelta(M_PI / 12.0);
generate_grasp->setMonitoredStage(current_state_ptr);
```

- `object` 必须与 CollisionObject 的 ID 完全一致。
- `pregrasp=open` 指定生成抓取时的夹爪预状态。
- `angle_delta=π/12` 表示绕物体 z 轴每 15° 采样一个朝向。
- 更小的角度会产生更多候选，也增加 IK 和碰撞检查计算量。

### 监控关系

`current_state_ptr` 在 Stage 加入 Task 前保存：

```cpp
mtc::Stage* current_state_ptr = current_state.get();
task.add(std::move(current_state));
```

`unique_ptr` 移动后，Task 拥有 Stage；裸指针不拥有对象，只用于让抓取生成器访问 CurrentState 的解。必须保证被监控 Stage 的生命周期覆盖整个 Task 使用期。

生成器从 CurrentState 的 PlanningScene 读取物体位姿和形状。如果物体在 CurrentState 创建之后才加入，生成器可能看不到预期状态。

## 8. 抓取坐标变换

生成器输出的是相对物体的抓取位姿，而 Panda 的 IK 目标是 `panda_hand`。二者之间需要固定变换：

```cpp
Eigen::Isometry3d transform = Eigen::Isometry3d::Identity();
transform.linear() = orientation.toRotationMatrix();
transform.translation().z() = 0.10;
```

这里旋转和 10 cm 偏移是针对 Panda 示例工具定义设置的。换机器人或工具坐标系后，**不能原样照抄**。

建议用 RViz 的 TF/Axes 确认：

- 夹爪指尖方向是哪根局部轴。
- 手掌 Link 原点与工具尖点相距多少。
- 物体坐标系与生成器假设是否一致。

## 9. ComputeIK：位姿到关节状态

```cpp
auto ik = std::make_unique<mtc::stages::ComputeIK>(
    "04.3 grasp pose IK", std::move(generate_grasp));
ik->setMaxIKSolutions(8);
ik->setMinSolutionDistance(1.0);
ik->setIKFrame(transform, "panda_hand");
ik->properties().configureInitFrom(mtc::Stage::PARENT, { "eef", "group" });
ik->properties().configureInitFrom(mtc::Stage::INTERFACE, { "target_pose" });
```

- `max_ik_solutions` 限制每个位姿保留的 IK 解数量。
- `min_solution_distance` 过滤过于相近的关节解，避免候选看起来很多但本质重复。
- `target_pose` 来自被包装的 GenerateGraspPose，因此从 `INTERFACE` 初始化。
- `group/eef` 是公共配置，因此从 `PARENT` 初始化。

ComputeIK 成功只说明某个位姿有可用关节解；前后轨迹仍需由整个 Task 检查碰撞和连接性。

## 10. 接触、闭爪与 attach

### 允许局部碰撞

手指接触物体是抓取目标，不应被当作失败：

```cpp
allow->allowCollisions("object", hand_collision_links, true);
```

这里只修改物体与指定手部 Link 的 ACM，不是关闭整个规划场景碰撞检测。

### 闭合夹爪

`MoveTo(close)` 使用关节插值，到达 Panda SRDF 的 `close` 状态。

### attachObject

```cpp
attach->attachObject("object", "panda_hand");
```

attach 后：

- 物体成为 `panda_hand` 的 AttachedBody。
- 后续运动会让物体随手一起变换。
- 碰撞检查使用附着后的模型和 ACM。

Stage 中的 attach 是候选 PlanningScene 的状态转移。仅仅规划不会立刻把 move_group 当前场景中的真实物体附着；执行解时才会应用相应子轨迹/场景修改。

## 11. Lift：沿世界坐标系抬起

```cpp
direction.header.frame_id = "world";
direction.vector.z = 1.0;
lift->setIKFrame("panda_hand");
```

与 approach 的工具局部 +z 不同，lift 使用世界上方。附着关系保证物体随手一起向上运动。

## 12. 动手实验

1. **减少抓取采样：**把 `angle_delta` 改成 `M_PI/2`，比较候选数量和规划耗时。
2. **增加 IK 解：**把 `setMaxIKSolutions(8)` 改成 1，观察完整解数量变化。
3. **改变物体位置：**尝试 `object_x:=0.8`，观察是否因工作空间或碰撞失败。
4. **移除 attach：**注释 attach Stage 后运行，观察 lift 时物体是否还随手运动，以及任务结构是否仍合法。
5. **移除允许碰撞：**比较闭爪和接近阶段的失败原因，理解 ACM 的作用。

每次只改一个变量，并记录现象，才能建立可靠因果认识。

## 13. 常见错误

| 现象 | 优先检查 |
|---|---|
| 报 `object` 不存在 | CollisionObject ID、场景添加是否成功、CurrentState 的顺序 |
| GenerateGraspPose 有解，ComputeIK 全失败 | IK frame、抓取变换、运动学配置、工作空间 |
| move to pick 失败 | OMPL 配置、当前状态碰撞、Connect 超时、候选抓取状态 |
| approach 失败 | 工具坐标系、最小/最大距离、碰撞许可、Cartesian 参数 |
| close hand 成功但 lift 物体不动 | attach Stage 是否成功、附着 Link 是否正确 |
| 修改代码后毫无变化 | 是否重新 colcon build，当前终端是否 source 了正确 overlay |

## 本章检查点

你能从任意一个失败 Stage 反推它依赖的输入，并解释“抓取位姿候选”“IK 候选”“完整 Task 解”是三个不同层级。下一章增加 place，形成端到端任务。
