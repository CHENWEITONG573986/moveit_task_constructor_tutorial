# 官方参考资料

以下资料是本项目的主要依据。API 示例优先以 **Humble** 页面和 `humble` 源码分支为准；`main` 页面只用于补充通用概念，因为新版本接口可能与 Humble 不同。

核对日期：2026-12-02。

## MoveIt Humble 官方教程

1. **Pick and Place with MoveIt Task Constructor**  
   https://moveit.picknik.ai/humble/doc/tutorials/pick_and_place_with_moveit_task_constructor/pick_and_place_with_moveit_task_constructor.html  
   本项目最小任务、pick 和完整 pick/place 的主要依据。

2. **MoveIt Task Constructor 示例与基本概念**  
   https://moveit.picknik.ai/humble/doc/examples/moveit_task_constructor/moveit_task_constructor_tutorial.html  
   Generator、Propagator、Connector、Wrapper 和 Container 概念依据。

3. **MoveIt Getting Started（Humble）**  
   https://moveit.picknik.ai/humble/doc/tutorials/getting_started/getting_started.html

## MTC 官方源码

- Humble 分支：  
  https://github.com/moveit/moveit_task_constructor/tree/humble
- 官方 Demo 目录：  
  https://github.com/moveit/moveit_task_constructor/tree/humble/demo/src
- `cartesian.cpp`：  
  https://github.com/moveit/moveit_task_constructor/blob/humble/demo/src/cartesian.cpp
- `alternative_path_costs.cpp`：  
  https://github.com/moveit/moveit_task_constructor/blob/humble/demo/src/alternative_path_costs.cpp
- `fallbacks_move_to.cpp`：  
  https://github.com/moveit/moveit_task_constructor/blob/humble/demo/src/fallbacks_move_to.cpp
- `modular.cpp`：  
  https://github.com/moveit/moveit_task_constructor/blob/humble/demo/src/modular.cpp

## 概念扩展（新版本文档，阅读时注意版本差异）

- MTC 总览：  
  https://moveit.picknik.ai/main/doc/concepts/moveit_task_constructor/moveit_task_constructor.html
- Generating Stages：  
  https://moveit.picknik.ai/main/doc/concepts/moveit_task_constructor/generating_stages.html
- Propagating Stages：  
  https://moveit.picknik.ai/main/doc/concepts/moveit_task_constructor/propagating_stages.html
- Connecting Stages：  
  https://moveit.picknik.ai/main/doc/concepts/moveit_task_constructor/connecting_stages.html
- Wrappers：  
  https://moveit.picknik.ai/main/doc/concepts/moveit_task_constructor/wrappers.html
- Parallel Containers：  
  https://moveit.picknik.ai/main/doc/concepts/moveit_task_constructor/parallel_containers.html
- Debugging：  
  https://moveit.picknik.ai/main/doc/concepts/moveit_task_constructor/debugging_mtc_task.html

## API 与论文

- MTC API：  
  https://moveit.github.io/moveit_task_constructor/
- MTC 论文（ICRA 2019）：  
  https://pub.uni-bielefeld.de/download/2918864/2933599/paper.pdf

## Panda 配置源码

- MoveIt Resources：  
  https://github.com/moveit/moveit_resources
- Panda SRDF 等配置用于核对 `panda_arm`、`hand`、`ready`、`extended`、`open`、`close` 等名称。应同时参考本机安装的 Humble 包，因为不同分支名称或默认值可能变化。

## 阅读建议

1. 先读本项目对应章节并运行 Demo。
2. 再阅读官方教程相同 Stage 的原始解释。
3. 需要确认函数签名时，直接看本机安装头文件或 Humble 分支源码。
4. 不要把 main 分支示例中的新 API 不加核对地复制到 Humble。
