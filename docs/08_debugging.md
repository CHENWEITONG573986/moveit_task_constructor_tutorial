# 第 08 章：RViz 与终端调试

## 学习目标

- 按“环境 → 初始化 → Stage → 完整解 → 执行”分层定位问题。
- 读懂 MTC Stage 统计和 RViz 失败解。
- 区分场景、IK、碰撞、笛卡尔路径、控制器五类常见故障。
- 建立可复现的调试记录方法。

## 1. 调试总原则

一次只改一个变量，并按以下顺序排查：

```text
ROS/MoveIt 环境
→ RobotModel/控制器
→ Task init
→ 最早失败 Stage
→ 完整 Solution
→ ExecuteTaskSolutionCapability/控制器执行
```

不要一看到“Task planning failed”就同时增加超时、改 IK、改障碍物、换规划器。那样即使偶然成功，也不知道真正原因。

## 2. 第一层：确认环境

```bash
echo $ROS_DISTRO
ros2 pkg prefix mtc_tutorial
ros2 pkg prefix moveit_task_constructor_core
ros2 node list
ros2 control list_controllers
ros2 topic hz /joint_states
```

检查点：

- 所有终端使用同一 ROS_DISTRO 和一致的 overlay 顺序。
- `move_group`、`ros2_control_node`、Demo 节点存在。
- 控制器 `active`。
- `/joint_states` 持续发布。
- 没有无意中运行多个 Demo 同时修改同名物体。

如果重新编译后行为没变：

```bash
which ros2
ros2 pkg prefix mtc_tutorial
```

确认当前 source 的是本项目 `install/setup.bash`，而不是旧工作空间中的同名包。

## 3. 第二层：Task 初始化异常

`task.init()` 抛出 `InitStageException` 时，优先看结构，不要先看规划参数。

常见原因：

- 必填属性 `group/eef/ik_frame` 未设置或无法继承。
- Stage 顺序不符合接口传播规则。
- 两个 Generator 之间缺少 Connect。
- ComputeIK 的 `target_pose` 没有从 INTERFACE 获取。
- SRDF 中规划组、命名状态或 Link 名不存在。
- Merger 子 Stage 不能形成兼容接口。

本项目所有 Demo 都把异常打印到终端。异常文本中的 Stage 名是首要线索。

## 4. 第三层：读懂 Stage 统计

官方 Humble 教程给出的典型终端图类似：

```text
1  - ←   1 →   -  0 / initial_state
-  0 →   0 →   -  0 / move_to_home
```

不同版本输出格式可能略有差异，但核心思想相同：

- 箭头表示解的传播方向。
- 中间数值与 Stage 自身生成的解有关。
- 两侧数值与向前/向后传播的解有关。
- 某个 Stage 没有收到输入，常常要查它前面的 Stage，而不是只查它自己。

不要死记一列数字在所有版本中的绝对位置；结合 RViz Stage 树和当前版本文档解读。

## 5. RViz 中的正确观察顺序

### 5.1 先看最早失败点

展开整个 Task，从上游向下游找：

- CurrentState 是否生成场景。
- GenerateGraspPose 是否生成几何候选。
- ComputeIK 是否至少部分成功。
- Connect 是否连接两侧。
- ModifyPlanningScene 是否成功应用。
- 后续 Stage 是否只是因为没有输入而失败。

### 5.2 同时看成功解和失败解

失败解通常带有原因注释。成功解也要检查是否“成功但不合理”，例如：

- 抓取朝向正确但手指撞桌。
- IK 可达但腕部接近限位。
- 轨迹成功但物体没有 attach。
- 合并轨迹成功但两个运动语义上不应同时发生。

### 5.3 分层播放

先播放单 Stage，再播放容器，再播放完整 Task。单 Stage 成功、容器失败，通常说明相邻 Stage 无法形成一致接口；完整 Task 成功但执行失败，则优先查执行层。

## 6. 典型故障矩阵

| 故障 | 典型检查项 | 不建议的“万能修改” |
|---|---|---|
| CurrentState 超时 | move_group、Executor、get_planning_scene 服务 | 无限增加 sleep |
| object not found | ID、frame、applyCollisionObject 返回值、添加顺序 | 直接关闭碰撞检测 |
| GenerateGraspPose 无候选 | 物体几何、angle_delta、eef/pregrasp | 一味增加 IK 数量 |
| ComputeIK 全失败 | IK frame、工具变换、工作空间、运动学插件 | 把 OMPL 超时调很大 |
| Connect 失败 | 起止状态碰撞、OMPL 配置、障碍物、超时 | 删除所有场景物体 |
| MoveRelative 失败 | 方向 frame、min/max 距离、IK 连续性、限位 | 只降低执行速度 |
| lift 时物体不动 | attach 是否成功、附着 Link、物体名 | 再给物体写一段轨迹 |
| place 全失败 | attach 监控、place pose 参考系、可达性 | 照抄其他机器人的姿态 |
| 规划成功执行失败 | ExecuteTaskSolutionCapability、控制器 active、关节映射 | 反复重新规划同一解 |
| RViz 不刷新 | Demo 是否退出、/solution topic、是否选中旧 Task | 重启所有系统而不看日志 |

## 7. 规划场景专项排查

在代码添加物体后立即检查返回值：

```cpp
bool ok = planning_scene_interface.applyCollisionObject(object);
```

再检查：

- `object.header.frame_id` 是否存在且有 TF。
- `object.operation` 是否为 ADD。
- primitive dimensions 的顺序和单位是否正确。
- 物体是否位于机器人内部或与桌面严重重叠。
- 同名物体是否被另一个 Demo 更新。
- `CurrentState` 是否在物体加入后采样。

修改 ACM 只针对指定对象/Link，不应把“允许碰撞”当作解决所有规划失败的捷径。

## 8. IK 与抓取变换专项排查

建议画三个坐标系：

```text
object frame → grasp/tool transform → panda_hand frame
```

逐项验证：

1. 物体中心/轴方向是否符合预期。
2. Panda 夹爪局部 +z 是否指向指尖。
3. 平移 `z=0.1` 是否把手放到正确一侧。
4. 旋转四元数/矩阵是否为单位变换。
5. MoveIt 运动学配置是否覆盖 `panda_arm`。
6. IK 解是否被碰撞或关节限位过滤。

换机器人时，官方 Eigen 旋转矩阵是最应该重新验证的部分之一。

## 9. 执行专项排查

确认 bringup 中有：

```python
{"capabilities": "move_group/ExecuteTaskSolutionCapability"}
```

再检查：

```bash
ros2 action list
ros2 control list_controllers
ros2 topic list | grep trajectory
```

如果单个 MoveIt 轨迹也不能执行，应先修复基础 MoveIt 控制器配置，不要把它当成 MTC 特有问题。

执行时若日志出现：

```text
The trajectory of stage '3' ... does not have any controllers specified
for trajectory execution. This might lead to unexpected controller selection.
```

这是提示该子轨迹未显式指定控制器，MoveIt 会自动按关节选择控制器。最小任务只有夹爪运动，属正常现象；若发现多控制器系统选中了错误控制器，可在任务属性里显式设置 `trajectory_execution_info`，列出各关节对应的控制器，而不是依赖自动发现。

## 10. 提高日志详细程度

可以在启动 Demo 前设置：

```bash
export RCUTILS_LOGGING_SEVERITY_THRESHOLD=DEBUG
ros2 launch mtc_tutorial demo.launch.py demo:=04_pick_place
```

DEBUG 日志可能很多。建议只用于一次复现，并保存完整输出：

```bash
ros2 launch mtc_tutorial demo.launch.py demo:=04_pick_place 2>&1 | tee /tmp/opencode/mtc_debug.log
```

正常学习时恢复默认日志级别，避免关键信息被淹没。

## 11. 可复现实验记录模板

每次报告问题至少记录：

```text
ROS / MoveIt / MTC 版本：
启动命令：
Demo 与修改过的源码：
object_x / object_y / place_y：
execute / max_solutions：
Task init 是否成功：
最早失败 Stage：
该 Stage 失败解的注释：
完整 Task 是否有解：
执行错误码与控制器状态：
完整终端日志：
RViz 截图：
```

## 12. 建议的故障注入练习

依次独立进行，每次后恢复：

1. 把物体 ID 改为 `object_typo`，但 Stage 仍引用 `object`。
2. 把 grasp 目标命名状态改为不存在的 SRDF 状态。
3. 把 approach 的 frame 从 hand 改为 world，观察轨迹差异。
4. 删除 attach，观察 lift。
5. 删除 bringup 中 ExecuteTaskSolutionCapability，只验证执行层错误。
6. 把 place_y 调到工作空间外，观察最早失败 Stage。

能预测每次故障在哪里出现，就说明已经不只是“运行过 Demo”，而是在掌握 MTC 的求解结构。
