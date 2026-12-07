# mtc_server

把 MTC（MoveIt Task Constructor）抓取任务封装为 ROS 2 action 服务 `/pick`。机械臂结构与抓取策略全部通过 `config/*.yaml` 参数化，无需改代码即可适配不同机械臂（换 group / frame / 命名姿态即可）。

## 依赖

- MoveIt（Humble）
- MoveIt Task Constructor（`moveit_task_constructor_core` / `_msgs` / `_capabilities` / `_visualization`）
- `rviz_marker_tools`

> Humble 二进制版 `moveit_core` 存在 `tl::expected` 别名缺失的打包问题，编译时需注入 `cmake/tl_expected_compat.cmake`（见下方构建命令的 `-DCMAKE_PROJECT_INCLUDE`）。

## 构建

```bash
colcon build --symlink-install --packages-up-to mtc_server \
  --cmake-args -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_PROJECT_INCLUDE=$(pwd)/cmake/tl_expected_compat.cmake
```

## 运行

- Panda（自带仿真）：

  ```bash
  ros2 launch mtc_server pick_server.launch.py use_rviz:=true
  ```

- MR600（需先 source `CWT_MR600_WS`，提供 `mr600_3d_jaka_minicombo_moveit_config`）：

  ```bash
  ros2 launch mtc_server pick_server_mr600.launch.py use_rviz:=true
  ```

发一个抓取目标：

```bash
ros2 action send_goal /pick mtc_server/action/Pick \
  "{object_x: 0.5, object_y: -0.1, object_z: 0.6}" --feedback
```

## 参数文件

| 文件 | 说明 |
|---|---|
| `config/pick_server.yaml` | Panda 示例（默认） |
| `config/pick_server_mr600.yaml` | MR600 示例（`jaka_arm` + `gripper_link` + `object_frame: base_link`） |
| `config/pick.rviz` / `config/mr600_mtc.rviz` | 对应 RViz 配置（MR600 含 Motion Planning Tasks 面板） |

详细设计见教程文档 `docs/11_action_server.md`。
