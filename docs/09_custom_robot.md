# 第 09 章：迁移到自己的机器人

## 学习目标

- 列出从 Panda 迁移到自定义机械臂必须修改的配置。
- 区分 URDF、SRDF、MoveIt 参数、MTC Stage 和控制器各自的职责。
- 按最小任务到完整任务的顺序验证迁移。
- 建立真实机器人执行前的安全检查清单。

> 本章不提供“只改几个名字就一定成功”的承诺。MTC Stage 结构可复用，但工具坐标系、抓取几何、运动学、碰撞和控制器都与具体机器人相关。

## 1. 先准备可用的 MoveIt 配置

在引入 MTC 前，机器人应该已经能够：

- 在 RViz 中显示正确模型和 TF。
- 通过 move_group 获取当前状态。
- 对机械臂规划组完成普通 MoveIt 规划和执行。
- 对夹爪规划组完成开合控制。
- 正确维护 PlanningScene 和碰撞物体。

如果普通 MoveIt 尚不能执行，先修基础配置。MTC 不会自动修复 URDF、SRDF 或控制器问题。

## 2. URDF / Xacro 检查

- Link/Joint 名称稳定且没有多余前缀误解。
- 碰撞几何与视觉几何位置一致。
- 关节限位正确。
- 工具 Link 或固定 TCP 坐标系已定义。
- 世界到机器人基座的 TF 明确。
- 仿真和真实硬件的 ros2_control 配置分开管理。

建议显式提供工具坐标系，例如 `tool0`、`gripper_tcp`，不要把某个视觉 Link 偶然当作 IK 目标。

## 3. SRDF 检查

至少需要：

| 配置 | Panda 示例 | 自定义机器人需要确认 |
|---|---|---|
| 机械臂 group | `panda_arm` | 包含正确关节和末端链 |
| 夹爪 group | `hand` | 只包含夹爪关节 |
| ready 状态 | `ready` | 无碰撞、适合作为起始/结束状态 |
| extended 状态 | `extended` | 仅第 03/06/07 章相关 Demo 使用 |
| 夹爪 open 状态 | `open` | 开合方向和关节值正确 |
| 夹爪 close 状态 | `close` | 不应导致自碰撞 |
| 末端 Link | `panda_hand` | 替换为实际手掌/工具 Link |

源码中的字符串不是 MTC 标准名称。必须与自己的 SRDF 一致。

## 4. 修改 launch 中的 MoveIt 配置

本项目使用：

```python
MoveItConfigsBuilder("moveit_resources_panda")
```

自定义机器人应改为自己的 MoveIt 配置包，并确认：

- robot description xacro 路径。
- SRDF。
- kinematics YAML。
- OMPL pipeline YAML。
- trajectory execution/controller YAML。
- ros2_controllers YAML。

`bringup.launch.py` 中还要替换：

- 控制器名称。
- `world -> panda_link0` 静态 TF。
- RViz Fixed Frame。
- 仿真硬件启动方式。

`demo.launch.py` 和 bringup 必须加载同一套机器人参数，避免 Demo 与 move_group 使用不同 RobotModel。

## 5. 修改 C++ 常量

第 04/05 章中重点替换：

```cpp
static constexpr const char* kArmGroup = "panda_arm";
static constexpr const char* kHandGroup = "hand";
static constexpr const char* kHandFrame = "panda_hand";
```

同时搜索整个源码中的：

- `ready`、`extended`、`open`、`close`。
- `panda_link4`、`panda_hand`。
- 世界/基座坐标系名称。
- Panda 专用 Eigen 抓取旋转和平移。

不要只替换 group 名就直接运行完整 pick/place。

## 6. 重新标定抓取变换

这是迁移中最关键的步骤之一：

```cpp
Eigen::Isometry3d grasp_frame_transform = Eigen::Isometry3d::Identity();
grasp_frame_transform.linear() = ...;
grasp_frame_transform.translation().z() = 0.10;
```

验证流程：

1. 在 RViz 显示 object、tool、hand 三个坐标系。
2. 确认工具的接近轴、夹爪中心点和期望抓取深度。
3. 用一个固定、简单、无遮挡物体测试。
4. 先只运行 GenerateGraspPose + ComputeIK，不执行。
5. 检查候选手部位姿是否围绕物体合理分布。
6. 再加入 approach、close、attach 和 lift。

不同夹爪可能需要不同旋转、偏移，甚至需要修改生成策略。Panda 的 `z=0.10` 不是通用“抓取高度”。

## 7. 重新检查运动学配置

ComputeIK 依赖 MoveIt 的 RobotModel 和运动学插件：

- group 是否有 solver。
- solver 支持的位置/姿态模式是否满足任务。
- 搜索离散化和超时是否合理。
- 工具 Link 是否属于运动链。
- 6/7 自由度机械臂的冗余解处理是否符合需求。
- 是否有关节限位、姿态约束或碰撞导致解析 IK 被过滤。

增加 `max_ik_solutions` 只能保留更多解，不能让错误运动学配置突然正确。

## 8. 重新设计场景与物体

官方教程只有一个圆柱，实际任务通常还有桌面和固定放置区：

- 桌面必须进入 PlanningScene。
- 物体中心高度与桌面高度一致。
- 抓取姿态不能穿桌。
- place 目标要考虑物体半高和放置面偏移。
- attach/detach 前后的 ACM 都要验证。
- 感知更新与规划执行之间要避免物体被意外覆盖或重复添加。

推荐所有几何参数集中管理，而不是散落在 Stage 代码里。

## 9. 控制器与执行映射

规划只需要 RobotModel 和场景，执行还需要：

- arm 和 hand 控制器 active。
- 控制器接受对应 JointTrajectory 关节名称。
- MoveIt trajectory execution YAML 的 controller 名称匹配。
- ExecuteTaskSolutionCapability 已加载。
- Merger 合并轨迹能分发到所有相关控制器。
- Action  Goal/Feedback/Result 通信正常。

先在 RViz 和普通 MoveIt 中验证单个控制器，再验证 MTC 多段轨迹。

## 10. 推荐迁移顺序

严格按以下里程碑推进，每一步失败都只修当前层：

1. **模型：**URDF、SRDF、TF、RViz 正确。
2. **普通 MoveIt：**机械臂 ready 目标规划和仿真执行成功。
3. **最小 MTC：**只保留 CurrentState + hand open。
4. **机械臂 MTC：**CurrentState + MoveTo(arm ready)。
5. **相对运动：**从当前状态做小幅 retreat，验证工具坐标系。
6. **抓取生成：**只生成位姿和 IK，默认不执行。
7. **完整 pick：**加入碰撞许可、闭爪、attach、lift。
8. **完整 place：**加入放置和 detach。
9. **多解/代价：**根据业务选择解，不盲目执行 front。
10. **真实机器人：**低速、空载、急停、限位和现场安全验证。

## 11. 真实机器人安全清单

在设置 `execute:=true` 前逐项确认：

- [ ] 当前是预期机器人，不是同名但配置不同的另一台设备。
- [ ] 机器人当前状态与 CurrentState/FixedState 规划起点一致。
- [ ] 工作空间内无人和未建模障碍物。
- [ ] 速度、加速度和关节限位已设为调试安全值。
- [ ] 急停、保护性停止和上位机停止方式可用。
- [ ] 已检查最优解和备选解，而非只看“规划成功”日志。
- [ ] 夹爪 open/close 方向没有反。
- [ ] 碰撞几何、负载和附着物体设置正确。
- [ ] 控制器模式、使能状态和通信正常。
- [ ] 第一次测试不抓取易碎、尖锐或危险物体。
- [ ] 有回退策略：规划失败、执行失败、感知丢失时系统如何停止。

## 12. 推荐的重构方向

学完本教程后，可以把工程代码演进为：

- `TaskBuilder`：只负责 Stage 组装。
- `RobotConfig`：集中 group、frame、named state。
- `SceneManager`：集中物体、桌面和 ACM。
- 参数 YAML：管理几何、超时、速度和放置位置。
- 单元测试：FixedState + 简单 Stage 的确定性测试。
- 集成测试：仿真中分别验证 plan 和 execute。
- 自定义 Stage/CostTerm：承载业务逻辑，而不是堆入 main()。

教学示例为了便于逐章阅读保留了部分重复代码；生产项目应在理解后做适度抽象，而不是过早隐藏所有 Stage 细节。
