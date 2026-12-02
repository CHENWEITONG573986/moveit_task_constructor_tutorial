# 第 05 章：完整抓取与放置

对应源码：`src/mtc_tutorial/src/04_pick_place.cpp`

## 学习目标

- 把 pick 和 place 组合成一个完整 MTC Task。
- 使用 `GeneratePlacePose` 和 attach Stage 的监控关系。
- 理解放置目标位姿、碰撞恢复、detach、后退和回 home。
- 学会通过参数和 RViz 分析多解任务。

## 1. 完整 Stage 树

```text
Task
├── CurrentState
├── MoveTo(open hand)
├── Connect(move to pick)
├── SerialContainer(pick object)
│   ├── MoveRelative(approach)
│   ├── ComputeIK(GenerateGraspPose)
│   ├── ModifyPlanningScene(allow collision)
│   ├── MoveTo(close hand)
│   ├── ModifyPlanningScene(attach object)
│   └── MoveRelative(lift)
├── Connect(move to place)
├── SerialContainer(place object)
│   ├── ComputeIK(GeneratePlacePose)
│   ├── MoveTo(open hand)
│   ├── ModifyPlanningScene(forbid collision)
│   ├── ModifyPlanningScene(detach object)
│   └── MoveRelative(retreat)
└── MoveTo(return home)
```

与第 04 章相比，核心新增内容是第二个 Connect、place 容器和 return home。

## 2. 运行与参数实验

默认运行：

```bash
ros2 launch mtc_tutorial demo.launch.py demo:=04_pick_place
```

修改放置偏移：

```bash
ros2 launch mtc_tutorial demo.launch.py demo:=04_pick_place place_y:=0.35
```

同时修改物体和放置位置：

```bash
ros2 launch mtc_tutorial demo.launch.py \
  demo:=04_pick_place object_x:=0.45 object_y:=-0.20 place_y:=0.40
```

`place_y` 是官方示例中相对 `object` 坐标系的 y 偏移。默认物体初始 `y=-0.25`，偏移 `+0.5` 后，预期放置区域在世界 y 正侧附近。

完整任务候选较多，规划可能比前几章慢。`max_solutions` 默认 5；调试结构时可先设为 1：

```bash
ros2 launch mtc_tutorial demo.launch.py demo:=04_pick_place max_solutions:=1
```

## 3. attach 指针为什么跨容器使用

在 pick 中保存：

```cpp
mtc::Stage* attach_object_stage = nullptr;
// ...
attach_object_stage = attach.get();
```

在 place 中：

```cpp
generate_place->setMonitoredStage(attach_object_stage);
```

放置生成器不仅需要知道“物体是什么”，还需要知道：

- 物体附着在哪个 Link。
- 当前候选解中物体随手的变换关系。
- 如何从附着状态推导实际放置后的物体位姿。

这与抓取生成器监控 CurrentState 的思路相同，只是被监控的信息从“物体初始场景”变成“物体附着关系”。

## 4. Connect(move to place)

```cpp
mtc::stages::Connect::GroupPlannerVector{
  { "panda_arm", pipeline },
  { "hand", pipeline }
}
```

该连接器位于 pick 和 place 两个 SerialContainer 之间。它把某个成功抬起状态连接到某个成功放置预状态。

为什么这里不直接写一次 MoveTo？因为放置位姿由 GeneratePlacePose 产生多个候选，目标不是单个预先知道的关节状态。Connect 正好用于连接两侧接口状态。

## 5. GeneratePlacePose

```cpp
generate_place->setObject("object");
target_pose.header.frame_id = "object";
target_pose.pose.position.y = place_y_;
target_pose.pose.orientation.w = 1.0;
generate_place->setPose(target_pose);
generate_place->setMonitoredStage(attach_object_stage);
```

目标位姿的参考系写成 `object`，初学者最容易困惑：物体已经附着并运动了，为什么还能相对 object 设置目标？

关键是 `GeneratePlacePose` 与 attach Stage 的监控关系。它根据附着变换解释生成目标，并求出候选放置状态。不要把它简单理解为普通 MoveIt 的“给世界坐标系一个固定 PoseStamped”。

若你的应用有固定放置台，更常见的做法是用 `world` 或工作台坐标系明确描述目标，并根据工具/物体几何调整 z 和姿态，同时确认该 Stage 版本对参考系的要求。

## 6. Place 的 ComputeIK

```cpp
place_ik->setIKFrame("object");
place_ik->setMaxIKSolutions(2);
place_ik->properties().configureInitFrom(mtc::Stage::PARENT, { "eef", "group" });
place_ik->properties().configureInitFrom(mtc::Stage::INTERFACE, { "target_pose" });
```

这里沿用官方教程配置。`target_pose` 仍来自被包装生成器，而 `group/eef` 仍来自父级。

把抓取和放置的 IK 对比记忆：

| 项目 | Pick | Place |
|---|---|---|
| 被包装生成器 | GenerateGraspPose | GeneratePlacePose |
| 监控 Stage | CurrentState | attach object |
| 目的 | 找到抓住物体的手部位姿/关节状态 | 找到释放物体的手部位姿/关节状态 |
| 后续状态变化 | attach | detach |

## 7. 松手、碰撞恢复与 detach

place 容器后半段顺序为：

```text
open hand → forbid hand-object collision → detach object → retreat
```

### Open hand

夹爪回到 SRDF `open`，释放对物体的夹持。

### Forbid collision

```cpp
allowCollisions("object", hand_links, false);
```

`false` 表示不再允许这组碰撞，即恢复碰撞约束。它不是“禁止整个物体参与规划”，也不是删除物体。

### Detach object

```cpp
detach->detachObject("object", "panda_hand");
```

物体从 AttachedBody 恢复为世界中的 CollisionObject。之后 retreat 只移动手，不再带动物体。

### Retreat

沿 world -x 方向直线后退，并使用 `CartesianPath`。后退可以避免回 home 的自由运动立刻擦碰刚释放的物体。

## 8. Return home

```cpp
home->properties().configureInitFrom(mtc::Stage::PARENT, { "group" });
home->setGoal("ready");
```

这里用 `JointInterpolationPlanner` 回到 Panda 的 ready。真实系统若有障碍物或严格安全约束，可以改用 `PipelinePlanner`，但要重新验证整条任务。

## 9. 在 RViz 中按层调试

推荐不要一上来只播放完整 Solution，而是：

1. 展开 pick，确认最早失败点。
2. 选 `grasp pose IK`，比较不同抓取朝向。
3. 选 `attach object`，检查 AttachedBody。
4. 选 `move to place`，查看搬运自由轨迹。
5. 选 `place pose IK`，检查目标姿态和候选 IK。
6. 选 `detach object`，确认物体不再随手运动。
7. 最后播放完整解，检查子轨迹之间是否连续。

MTC 会尝试不同组合，因此某个子 Stage 出现失败解并不意味着整个 Task 失败。反过来，顶层失败时应从最早无法形成有效接口状态的 Stage 查起。

## 10. 动手实验

### 实验 A：工作空间边界

依次运行：

```bash
ros2 launch mtc_tutorial demo.launch.py demo:=04_pick_place place_y:=0.2
ros2 launch mtc_tutorial demo.launch.py demo:=04_pick_place place_y:=0.5
ros2 launch mtc_tutorial demo.launch.py demo:=04_pick_place place_y:=0.9
```

记录是 place IK、move to place 还是 retreat 先失败。

### 实验 B：物体不可达

把 `object_x` 逐步增大。观察 GenerateGraspPose 是否仍有几何位姿，而 ComputeIK 或 Connect 是否失败。这个实验能说明“生成目标”与“机器人可达”不是一回事。

### 实验 C：改变执行解

默认执行 `solutions().front()`。在 RViz 查看其他完整解的 cost 和运动，再思考怎样设计 CostTerm 才能让自动选解更符合你的偏好。

### 实验 D：增加桌面

在 `setupPlanningScene()` 添加 BOX 作为桌面，并调整物体和放置高度。一次只引入一个桌面物体，先保证 CurrentState 场景正确，再调抓取变换。不要同时修改桌面、物体、IK 和规划器，否则难以定位问题。

## 11. 常见错误

- **pick 成功、place 全失败：**检查 attach 监控指针、place_y、place IK frame 和工作空间。
- **放置后物体仍跟随手：**detach 是否成功，调用时物体名和 Link 是否与 attach 一致。
- **后退发生碰撞：**是否恢复手部碰撞、是否 detach、retreat 方向是否合理。
- **最优解不符合直觉：**cost 低不等于人类偏好；检查各 Stage 代价。
- **执行成功但 RViz 场景异常：**检查当前 PlanningScene Display、执行结果和是否运行了多个 Demo 同时修改场景。

## 本章检查点

你可以不看完整源码，独立画出 7 个顶层 Stage，并说明两个监控关系分别传递什么信息。下一章学习如何让多个规划分支竞争，并用 CostTerm 组织解的排序。
