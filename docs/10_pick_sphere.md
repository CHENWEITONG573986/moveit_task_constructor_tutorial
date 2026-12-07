# 第 10 章：抓取圆球并返回 home

对应源码：`src/mtc_tutorial/src/07_pick_sphere.cpp`

## 学习目标

- 把 `03_pick` 的圆柱物体改成半径 3.5 cm 的圆球（`SolidPrimitive::SPHERE`）。
- 抓取后**不做直线抬升**，而是直接让机械臂带着物体回到 `ready` 起始姿态。
- 回到 home 后打开夹爪释放物体，再先 `detach`、后 `removeObject` 把圆球从规划场景删除。
- 理解“物体只作视觉参考、不参与碰撞”的 ACM 做法，以及 MTC 中 monitored Stage 的 scene 数据流。
- 用自定义 Generator（`GenerateGraspPoseRange`）实现绕物体 z/y **两轴、限 ±60° 范围**的抓取朝向采样，替代原生只能绕单轴整圈的 `GenerateGraspPose`。

## 1. 任务结构

```text
CurrentState
→ ModifyPlanningScene(allow sphere collisions, visual-only)
→ MoveTo(open hand)
→ Connect(move to pick)
→ SerialContainer(pick)
   ├─ MoveRelative(approach)
   ├─ ComputeIK(GenerateGraspPoseRange)   ← 绕 z/y 两轴、±60° 内采样
   ├─ MoveTo(close hand)
   └─ ModifyPlanningScene(attach sphere)
→ MoveTo(ready)                 ← 不再直线抬升，直接回 home
→ MoveTo(open hand)             ← 松开
→ ModifyPlanningScene(detach sphere)
→ ModifyPlanningScene(remove sphere)
```

## 2. 运行

```bash
ros2 launch mtc_tutorial demo.launch.py demo:=07_pick_sphere
ros2 launch mtc_tutorial demo.launch.py demo:=07_pick_sphere execute:=true
```

默认在采样空间内**随机**生成圆球位置：`x∈[0.5, 1.0]`、`y∈[-0.25, 0.25]`、`z∈[0.5, 1.0]`。每次启动会打印本次位置，例如：

```text
随机物体位置: x=0.567 y=-0.182 z=0.726 (seed=1)
```

固定种子可复现同一次位置；也可以关掉随机、手动指定坐标：

```bash
ros2 launch mtc_tutorial demo.launch.py demo:=07_pick_sphere object_seed:=1
ros2 launch mtc_tutorial demo.launch.py demo:=07_pick_sphere \
  randomize_object:=false object_x:=0.55 object_y:=-0.1 object_z:=0.6
```

> 可达性：随机范围的上限（如 x=1.0、z=1.0）可能超出 Panda 约 0.855 m 的臂展，这些点抓取会规划失败，属于正常的“超出工作空间”。实测 seed 0/1/3/12 成功、seed 7（x=0.877, z=0.559 且离基座约 1.06 m）失败。需要稳定演示时建议用 `randomize_object:=false` 指定一个较近的位置，或收紧 `object_x` / `object_z`。

## 3. 圆球与圆柱的几何差异

`SolidPrimitive::SPHERE` 只有一个维度：半径（米），与圆柱的 `{高度, 半径}` 不同：

```cpp
object.primitives[0].type = shape_msgs::msg::SolidPrimitive::SPHERE;
object.primitives[0].dimensions = {0.035};  // 半径 3.5 cm
```

圆球直径 7 cm，比 `03_pick` 的圆柱（半径 2 cm）更“胖”。如果沿用侧面抓取并减小抓取偏移，`panda_hand` 的碰撞网格会压进球体，`ComputeIK` 会报 `eef in collision: object - panda_hand`，25 个候选全部被拒。

由于物体位姿在抓取前已随机确定，`GenerateGraspPose` 会以物体自身坐标系为基准生成抓取位姿，抓取点随物体位置一起平移，无需为每个随机位置手写坐标。

### 3.0 物体初始朝向：x 轴指向夹爪

物体初始姿态不再是世界姿态（单位四元数），而是让物体的 **x 轴指向「从夹爪 link 到物体」的方向**，使初始姿态天然对齐“夹爪朝向物体”：

```cpp
// 夹爪位置取 ready 姿态（任务开始时机器人所在姿态）下的 panda_hand 全局位姿，
// 与 01 current state 读取到的实际初始状态一致。
robot_model_loader::RobotModelLoader rml(node_, "robot_description", false);
const moveit::core::RobotModelPtr& kmodel = rml.getModel();
moveit::core::RobotState state(kmodel);
state.setToDefaultValues(kArmGroup, "ready");
const Eigen::Isometry3d& hand_pose = state.getGlobalLinkTransform(kHandFrame);

const Eigen::Vector3d object_pos(object_x_, object_y_, object_z_);
const Eigen::Vector3d x_dir = (object_pos - hand_pose.translation()).normalized();
// FromTwoVectors 返回把世界 x 轴转到 x_dir 的最短弧旋转，y/z 轴随之唯一确定。
const Eigen::Quaterniond orientation =
    Eigen::Quaterniond::FromTwoVectors(Eigen::Vector3d::UnitX(), x_dir);
```

要点：

- **只约束 x 轴**：物体 x 轴 = `normalize(物体位置 − 夹爪位置)`；y/z 轴由 `FromTwoVectors` 的最短弧旋转唯一确定，无需手动构造正交基。
- **夹爪位置用 ready 姿态**：任务从 `CurrentState` 开始，而 ros2_control 的初始关节角等于 SRDF 的 `ready` 命名状态，因此用 `setToDefaultValues(kArmGroup, "ready")` 求出的 `panda_hand` 位姿与实际初始状态一致。
- 圆球旋转对称，物体朝向不会改变“球心位置”与抓取点，只会改变 `GenerateGraspPoseRange` 的采样中心——于是“以初始姿态为中心的 ±60° 采样”天然围绕“夹爪朝向物体”的姿态展开。

### 3.1 双轴、限范围的抓取朝向采样

原生 `GenerateGraspPose` 只能绕单根轴整圈（0~360°）采样，无法绕 y、z 两轴组合、也无法限制范围。因此本章自定义了一个 `GenerateGraspPoseRange`（继承 `GeneratePose`，定义在 `07_pick_sphere.cpp` 顶部）：

```cpp
for (double az = -z_range; az <= z_range + 1e-9; az += delta) {   // 绕 z(yaw)
  for (double ay = -y_range; ay <= y_range + 1e-9; ay += delta) { // 绕 y(pitch)
    Eigen::Isometry3d target_pose(
        Eigen::AngleAxisd(az, Eigen::Vector3d::UnitZ()) *
        Eigen::AngleAxisd(ay, Eigen::Vector3d::UnitY()));
    // target_pose 的 frame = object，是“相对物体当前姿态”的旋转，0° 即初始朝向
    ...
  }
}
```

要点：

- **范围可限**：`z_range` / `y_range` 默认 `±60°`（约 `M_PI/3`），通过 launch 参数 `grasp_z_range_deg` / `grasp_y_range_deg` 调整。
- **步长**：`angle_delta = 15°`，候选数 = `(2×range/step + 1)²`，默认 `9×9 = 81` 个。
- **中心即物体初始姿态**：`target_pose.header.frame_id = object`，绕角 `az`/`ay` 都是相对物体当前朝向的偏移，所以“±60°”天然以物体初始朝向为中心。
- 每个候选照旧只设 `target_pose`，交给下游 `ComputeIK` 求关节解、做碰撞筛选，与原生流程完全一致。

## 4. 让物体“只显示、不挡碰撞”

MoveIt 的 `CollisionObject` 视觉与碰撞是绑定的，没有 Gazebo 那种独立的 `<visual>` / `<collision>` 开关。因此本示例保留圆球在规划场景中（RViz 正常显示、`GenerateGraspPose` 能引用它、后续能 `attach` / `remove`），但通过 ACM **允许它与机械臂所有 link 碰撞**，达到等效的“仅视觉”效果：

```cpp
auto allow_sphere = std::make_unique<mtc::stages::ModifyPlanningScene>(
    "allow sphere collisions (visual-only)");
allow_sphere->allowCollisions(
    kObjectName,
    task.getRobotModel()->getLinkModelNamesWithCollisionGeometry(), true);
```

关键点在于**放在哪里**。`GenerateGraspPose` 的 scene 直接来自 `setMonitoredStage(...)` 指定的 Stage，而不是抓取容器里排在前面的 Stage。因此：

- 把允许碰撞的 Stage 放在 `CurrentState` 之后、并让它作为 `GenerateGraspPose` 的 monitored stage，grasp IK、approach、close 用的 scene 都会带上这条 ACM 允许。
- 只把 ACM 修改放在抓取容器内（`approach` 之前）不会影响 grasp IK，因为它的 scene 不经过该 Stage。

> 不要用 `ComputeIK::setIgnoreCollisions(true)` 图省事：它会把**自碰撞**也一并忽略，导致返回穿模的坏位姿，随后 `approach` 的笛卡尔路径 `min_fraction` 直接变成 0。

## 5. 返回 home 而不是抬升

`03_pick` 用 `MoveRelative(lift)` 沿 world +z 抬起。本示例把这一步换成回到命名状态 `ready` 的自由空间规划：

```cpp
auto return_home = std::make_unique<mtc::stages::MoveTo>(
    "05 return home with sphere", pipeline);
return_home->setGroup(kArmGroup);
return_home->setGoal("ready");
```

此时圆球已 `attach` 到 `panda_hand`，会随手一起回到 home。

## 6. 删除物体

`removeObject` 只作用于世界物体。圆球此刻是**附着体**，必须先 `detach` 再 `remove`：

```cpp
detach->detachObject(kObjectName, kHandFrame);
remove->removeObject(kObjectName);
```

> 注意：这些场景变化只发生在该候选解携带的 `PlanningScene` 中。只有 `execute:=true` 执行整个解时，`attach` / `detach` / `remove` 才会应用到真实的 `move_group` 场景。仅规划（`execute:=false`）时，RViz 看到的是解内部的场景演化。

## 7. 动手练习

1. 把半径改成 0.05 m（直径 10 cm，超过夹爪最大开度），观察 `close hand` 与抓取结果如何变化。
2. 去掉 `allow sphere collisions` 这一 Stage，确认 `04.3 grasp pose IK` 是否因 `object - panda_hand` 碰撞报 0 个解。
3. 把 `05 return home with sphere` 换成 `MoveRelative`，对比“回 home”和“直线抬升”两种收尾。
4. 打开 RViz 的 Motion Planning Tasks 面板，逐步观察 `approach → grasp → close → attach → return home → release → remove` 的 marker 与场景变化。
