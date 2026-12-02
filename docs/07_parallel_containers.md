# 第 07 章：Parallel Containers——Merger 与 Fallbacks

对应源码：`src/mtc_tutorial/src/06_merger.cpp`

## 学习目标

- 区分 Serial、Alternatives、Fallbacks 和 Merger 的组合语义。
- 用 Merger 同时规划手臂和夹爪运动。
- 理解 Merger 对规划组、场景状态和控制器的要求。
- 学会设计一个简单的 Fallback 策略。

## 1. 四种容器再次对比

| 容器 | 类比 | 输出 |
|---|---|---|
| SerialContainer | 步骤 A 然后 B | 串联后的完整序列 |
| Alternatives | 方案 A 或 B，候选都比较 | 多个替代解 |
| Fallbacks | 先试 A，不行再 B | 当前成功优先级的解 |
| Merger | A 与 B 同时发生，最后合并 | 一条合并轨迹 |

这里的“并行”首先是任务语义，不应简单等同于多线程执行规划算法。

## 2. Merger Demo 的任务结构

```text
FixedState(panda_arm=extended, hand=close)
→ Merger
   ├─ MoveTo(panda_arm, ready)
   └─ MoveTo(hand, open)
```

两条子轨迹分别作用于手臂和手指关节，Merger 将它们对齐到同一时间轴并合并。

运行：

```bash
ros2 launch mtc_tutorial demo.launch.py demo:=06_merger
```

在 RViz 中选择 Merger 和两个子 Stage：

- 子 Stage 分别只有本规划组的运动。
- Merger 的完整解同时包含手臂和夹爪关节。
- 播放完整解时，两者应同时变化，而不是先回 ready 再开爪。

## 3. 初始 FixedState

```cpp
state.setToDefaultValues(arm_group, "extended");
state.setToDefaultValues(hand_group, "close");
```

两个规划组在同一个 RobotState 上初始化，再构造 FixedState。这样 Merger 的每个子 Stage 都从同一个 PlanningScene 出发。

本章执行开关默认关闭。因为起点是人为指定的 extended/close，如果仿真机器人当前不处于该状态，不应直接执行。教学重点是规划结构。

## 4. Merger 子 Stage

```cpp
auto merger = std::make_unique<mtc::Merger>("move arm and open hand simultaneously");

auto move_arm = std::make_unique<mtc::stages::MoveTo>("arm to ready", interpolation);
move_arm->setGroup("panda_arm");
move_arm->setGoal("ready");
merger->add(std::move(move_arm));

auto open_hand = std::make_unique<mtc::stages::MoveTo>("open hand", interpolation);
open_hand->setGroup("hand");
open_hand->setGoal("open");
merger->add(std::move(open_hand));
```

Merger 不是从子 Stage 中挑一个，而是要求子问题都有可用解，再合并。

## 5. 为什么规划组应互不重叠

若两个子 Stage 同时控制同一个关节，可能出现：

- 相同时间戳上的关节位置冲突。
- 两条轨迹对同一状态给出不同终点。
- 无法构造一致的合并轨迹。

Panda 示例中 `panda_arm` 控制 7 个手臂关节，`hand` 控制手指关节，因此适合演示。换机器人时必须检查 SRDF 的 group 定义，而不能只看组名不同就认为关节不重叠。

还需保证：

- 子解的起止 PlanningScene 能一致合并。
- 一个分支的场景修改不会与另一个分支产生未处理冲突。
- 合并轨迹的关节能映射到正确执行控制器。

## 6. 与 SerialContainer 的运动差异

若把本章两个 MoveTo 依次放入 Task：

```text
arm to ready → open hand
```

执行语义是先手臂、后夹爪。Merger 则是两者同步。

选择依据不是“并行一定更快”，而是任务是否允许同时运动。例如：

- 回 home 时同时开爪：通常合理。
- 接近物体时同时闭爪：可能提前撞到物体。
- 搬运易碎物时同时做大幅手臂运动和开爪：显然不合理。

## 7. Fallbacks 设计模式

Fallbacks 按添加顺序尝试子 Stage。一个常见策略是：

1. 先试计算快的 CartesianPath。
2. 如果直线路径不可行，再试 OMPL 自由空间规划。

示意代码：

```cpp
auto cartesian = std::make_shared<mtc::solvers::CartesianPath>();
auto ompl = std::make_shared<mtc::solvers::PipelinePlanner>(node);
auto fallbacks = std::make_unique<mtc::Fallbacks>("reach target with fallback");

auto add_move_to = [&](const std::shared_ptr<mtc::solvers::PlannerInterface>& solver,
                       const std::string& name) {
  auto stage = std::make_unique<mtc::stages::MoveTo>(name, solver);
  stage->setGroup("panda_arm");
  stage->setGoal("ready");
  fallbacks->add(std::move(stage));
};
```

实际编写时，lambda 的参数类型可以按具体 Solver 类型使用模板/泛型 lambda，避免不同共享指针类型的转换问题；也可直接分别构造两个 MoveTo。核心是：**把最快但能力较弱的方法放前面，把更通用的方法放后面。**

Fallbacks 不适合“必须收集所有路径再按 cost 选最优”的需求，那种情况应使用 Alternatives。

## 8. 动手实验

1. **改成串行：**把两个 MoveTo 直接 `task.add()`，比较 RViz 中完整轨迹的子轨迹顺序。
2. **交换目标：**让初始 hand 为 open、目标为 close，观察合并是否仍成功。
3. **制造组冲突：**新建一个包含重叠关节的自定义 SRDF 规划组，只在独立测试配置中验证 Merger 如何报告冲突；不要破坏原 Panda 配置。
4. **加入第三个独立组：**若机器人有移动底盘，思考何时能把底盘和手臂轨迹合并，何时必须考虑耦合碰撞/动力学约束。
5. **写一个 Fallback：**分别构造 CartesianPath 和 PipelinePlanner 的 MoveTo，按顺序加入 Fallbacks，观察第一个成功时第二个是否仍需要计算。

## 9. 常见错误

| 现象 | 优先检查 |
|---|---|
| Merger 初始化失败 | 子 Stage 结构、规划组是否重叠、接口方向 |
| 子 Stage 各自成功但 Merger 失败 | 起止场景是否兼容，轨迹是否可合并 |
| 规划成功但执行只动一个组 | 合并轨迹内容和控制器映射 |
| execute 报错当前状态不匹配 | FixedState 与实际状态不同 |
| 把 Alternatives 换成 Merger 后结果全失败 | Merger 要合并所有子解，不是从替代解中选择 |

## 本章检查点

你能用一句话区分四个容器，并判断一个具体任务能否使用 Merger。下一章集中学习 RViz 和终端排错。
