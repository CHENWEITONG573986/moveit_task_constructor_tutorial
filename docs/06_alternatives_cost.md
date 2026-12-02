# 第 06 章：Alternatives 与 CostTerm

对应源码：`src/mtc_tutorial/src/05_alternatives.cpp`

## 学习目标

- 用 `FixedState → Connect → FixedState` 构造独立的路径规划实验。
- 使用 `Alternatives` 同时保留多个规划分支。
- 给 Stage 设置不同 `CostTerm` 并在 RViz 比较解。
- 理解“代价更低”不必然等于“业务上更好”。

## 1. 任务结构

```text
FixedState(extended)
→ Alternatives
   ├─ Connect + PathLength
   ├─ Connect + TrajectoryDuration
   ├─ Connect + LinkMotion(panda_hand)
   └─ Connect + LinkMotion(panda_link4)
→ FixedState(ready)
```

起点和终点固定，只有中间连接策略/评价方式不同。这样可以排除抓取采样、当前机器人状态等因素，专注观察备选解。

## 2. 运行

```bash
ros2 launch mtc_tutorial demo.launch.py demo:=05_alternatives
```

在 RViz 中：

1. 展开 `alternative costs`。
2. 分别选择 4 个 Connect 子 Stage。
3. 比较成功解数量、失败原因、计算时间和 cost。
4. 播放不同分支的轨迹，观察手部与 `panda_link4` 的运动差异。
5. 再选择顶层完整解，查看 MTC 最终排序。

OMPL 采样规划具有随机性，多次运行得到的路径和数值可能不同，这不是代码失效。

## 3. Alternatives 的语义

```cpp
auto alternatives = std::make_unique<mtc::Alternatives>("02 alternative costs");
alternatives->add(std::move(connect_1));
alternatives->add(std::move(connect_2));
```

它会收集可用子分支的解并按代价组织结果。它不会仅因为第一个子 Stage 成功就停止后续分支。

这与 Fallbacks 不同：

| 容器 | 尝试方式 | 典型用途 |
|---|---|---|
| Alternatives | 多个分支都可贡献解 | 多规划器、多抓取策略、多代价比较 |
| Fallbacks | 前一分支失败后再试下一分支 | 快速方法优先，失败后使用更强方法 |

## 4. 四种 CostTerm

### PathLength

```cpp
connect->setCostTerm(std::make_unique<mtc::cost::PathLength>());
```

衡量关节空间路径长度。它常是轨迹 Stage 的默认代价。短路径通常意味着关节总运动较少，但不一定时间最短，也不一定离障碍最远。

可构造带关节权重的 PathLength，使某些关节运动比其他关节更“昂贵”，例如希望减少腕部大角度旋转时提高腕关节权重。

### TrajectoryDuration

```cpp
connect->setCostTerm(std::make_unique<mtc::cost::TrajectoryDuration>());
```

衡量轨迹执行时长。它与时间参数化、速度/加速度限制有关，不只由几何长度决定。

### LinkMotion

```cpp
connect->setCostTerm(std::make_unique<mtc::cost::LinkMotion>("panda_hand"));
```

衡量指定 Link 的笛卡尔运动长度。适合表达“让末端少绕路”或“减少某个 Link 的大幅扫动”。

## 5. 不要直接混比不同量纲

本 Demo 沿用官方示例，把不同代价项放在 Alternatives 中便于观察。需要注意：

- PathLength 常是关节弧度累计。
- TrajectoryDuration 是秒。
- LinkMotion 是米。

这些数值的单位和尺度不同，把它们直接放在同一个总排序里，不代表完成了严谨的多目标优化。本示例的目的在于展示 API 和解树，不是给出通用最优控制策略。

真实应用可考虑：

- 对各项指标归一化。
- 给不同指标明确权重。
- 使用 `LambdaCostTerm` 实现经过业务验证的组合。
- 固定随机种子/重复实验，评价稳定性而非只看一次最低值。

## 6. 其他有用代价

| CostTerm | 用途 |
|---|---|
| `Constant` | 给某分支固定偏好或惩罚 |
| `DistanceToReference` | 偏向接近参考姿态的解 |
| `Clearance` | 偏向离碰撞更远的解 |
| `LambdaCostTerm` | 自定义轨迹评价函数 |

代价应尽可能对应可解释指标。例如“最小时间”和“最大间隙”可能互相冲突，权重需要结合任务风险和节拍确定。

## 7. 动手实验

### 实验 A：只保留两个分支

暂时删除两个 LinkMotion 分支，只比较 PathLength 与 Duration。多次运行并记录：路径更短的解是否总是时间更短？

### 实验 B：修改规划速度

调整机械臂的速度/加速度限制或时间参数化配置，再比较 Duration。思考：几何路径完全不变时，Duration 是否可能改变？

### 实验 C：偏向参考姿态

查阅 Humble MTC `cost_terms.h` 中 `DistanceToReference` 的构造函数，为一个分支设置 ready 参考姿态。观察它与 LinkMotion 的排序差异。

### 实验 D：把 Alternatives 换成 Fallbacks

仅替换容器类型并保持子 Stage 顺序。观察成功分支和后续分支的计算情况。思考为什么 Fallbacks 更适合“先 Cartesian，失败后 OMPL”，而不适合“收集所有候选并比较”。

## 8. 常见错误

- **每次结果不同：**采样规划正常现象，应比较多轮统计。
- **某分支没有解：**先检查该 Connect 的规划超时、碰撞和起止状态，不要直接归因于 CostTerm。
- **最低 cost 的轨迹看起来不是最短：**不同分支可能使用不同代价定义，先确认正在比较的指标。
- **plan(0) 长时间不停止：**0 不以解数量作为停止条件；教学调试可使用 1 或 5。
- **执行的分支不是 RViz 中手动选的分支：**代码固定执行 `solutions().front()`，RViz 手动选择与程序自动选择是两件事。

## 本章检查点

你能解释 Alternatives 和 Fallbacks 的区别，并列出至少三种 CostTerm 的指标及单位/尺度问题。下一章学习 Merger，把不同规划组的运动合并为一条并行轨迹。
