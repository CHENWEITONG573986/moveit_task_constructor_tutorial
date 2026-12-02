// Copyright (c) 2026 MTC_demo contributors
// SPDX-License-Identifier: BSD-3-Clause

/**
 * @file 02_cartesian.cpp
 * @brief 第 03 章：FixedState、CartesianPath 与 MoveRelative 相对运动。
 * @details 任务结构：FixedState(ready) → x 平移 → y 平移 → 绕 z 旋转 →
 *          MoveTo(ready)。演示笛卡尔直线运动、世界/工具坐标系方向以及
 *          关节插值回位。
 */

#include <moveit/planning_scene/planning_scene.h>
#include <moveit/task_constructor/solvers.h>
#include <moveit/task_constructor/stages.h>
#include <moveit/task_constructor/task.h>

#include <cmath>
#include <cstddef>
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <thread>

namespace mtc = moveit::task_constructor;
static const rclcpp::Logger LOGGER = rclcpp::get_logger("mtc_02_cartesian");

namespace {
/**
 * @brief 组装笛卡尔相对运动任务。
 * @param node ROS 节点，用于加载 RobotModel 与规划参数。
 * @return 已填充 Stage 的 Task 对象。
 */
mtc::Task createTask(const rclcpp::Node::SharedPtr& node) {
  mtc::Task task;
  task.stages()->setName("02 | Cartesian relative motion");
  task.loadRobotModel(node);

  const std::string arm_group = "panda_arm";

  // FixedState 不读取机器人当前状态，而是显式构造一个可重复的起点。
  // 这样每次运行都得到相同输入，非常适合教学和单元实验。
  auto initial_scene =
      std::make_shared<planning_scene::PlanningScene>(task.getRobotModel());
  auto& initial_robot_state = initial_scene->getCurrentStateNonConst();
  initial_robot_state.setToDefaultValues();
  initial_robot_state.setToDefaultValues(
      initial_robot_state.getJointModelGroup(arm_group), "ready");
  initial_robot_state
      .update();  // 关节值变化后更新正运动学和所有 Link 的位姿缓存。

  auto initial_state =
      std::make_unique<mtc::stages::FixedState>("01 fixed ready state");
  initial_state->setState(initial_scene);
  task.add(std::move(initial_state));

  // CartesianPath 求解末端沿直线或绕轴旋转的轨迹。
  auto cartesian = std::make_shared<mtc::solvers::CartesianPath>();
  cartesian->setStepSize(0.01);      // 笛卡尔路径离散步长：1 cm。
  cartesian->setJumpThreshold(1.5);  // 限制相邻关节解的突变，过滤 IK 跳变。
  cartesian->setMaxVelocityScalingFactor(0.2);  // 教学演示降速，便于观察。
  cartesian->setMaxAccelerationScalingFactor(0.2);

  {
    auto move_x = std::make_unique<mtc::stages::MoveRelative>(
        "02 translate x +0.10 m", cartesian);
    move_x->setGroup(arm_group);
    // 不指定 IK frame 时，Stage 使用规划组默认的末端 Link。
    // Vector3Stamped 的 frame_id 决定方向在哪个坐标系表达，这里是世界 x 轴。
    geometry_msgs::msg::Vector3Stamped direction;
    direction.header.frame_id = "world";
    direction.vector.x = 0.10;
    move_x->setDirection(direction);
    task.add(std::move(move_x));
  }

  {
    auto move_y = std::make_unique<mtc::stages::MoveRelative>(
        "03 translate y -0.10 m", cartesian);
    move_y->setGroup(arm_group);
    geometry_msgs::msg::Vector3Stamped direction;
    direction.header.frame_id = "world";
    direction.vector.y = -0.10;
    move_y->setDirection(direction);
    task.add(std::move(move_y));
  }

  {
    auto rotate_z = std::make_unique<mtc::stages::MoveRelative>(
        "04 rotate world z +45 deg", cartesian);
    rotate_z->setGroup(arm_group);
    // TwistStamped 可同时表达线速度和角速度方向；这里只给
    // angular.z，因此平移分量为零。 该字段在 MoveRelative
    // 中表示“相对运动方向/增量”，并不是执行时的速度指令。
    geometry_msgs::msg::TwistStamped direction;
    direction.header.frame_id = "world";
    direction.twist.angular.z = M_PI / 4.0;
    rotate_z->setDirection(direction);
    task.add(std::move(rotate_z));
  }

  {
    // 最后回到 SRDF 的 ready 命名状态。这里改用关节插值，不再要求末端走直线。
    auto interpolation =
        std::make_shared<mtc::solvers::JointInterpolationPlanner>();
    auto return_ready =
        std::make_unique<mtc::stages::MoveTo>("05 return ready", interpolation);
    return_ready->setGroup(arm_group);
    return_ready->setGoal("ready");
    task.add(std::move(return_ready));
  }

  return task;
}
}  // namespace

/**
 * @brief 程序入口：构造节点、规划并（可选）执行笛卡尔运动任务。
 * @param argc 参数个数。
 * @param argv 参数列表。
 * @return 进程退出码。
 */
int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::NodeOptions options;
  options.automatically_declare_parameters_from_overrides(true);
  auto node = std::make_shared<rclcpp::Node>("mtc_02_cartesian", options);

  bool execute = false;
  int max_solutions = 5;
  node->get_parameter_or("execute", execute, false);
  node->get_parameter_or("max_solutions", max_solutions, 5);

  // 单独的 spin 线程负责参数、机器人模型和执行 Action 的回调。
  std::thread spin_thread([node]() { rclcpp::spin(node); });

  auto task = createTask(node);
  try {
    task.init();
    const auto solution_limit =
        max_solutions > 0 ? static_cast<std::size_t>(max_solutions) : 0;
    if (!task.plan(solution_limit)) {
      RCLCPP_ERROR(LOGGER,
                   "规划失败：检查 RViz 中具体是哪个 MoveRelative 失败");
    } else {
      RCLCPP_INFO(LOGGER, "规划成功，共 %zu 个完整解", task.solutions().size());
      task.introspection().publishSolution(*task.solutions().front());

      if (execute) {
        // FixedState 的起点是人为指定的
        // ready。执行前应确保真实/仿真机器人也处于兼容状态。
        const auto result = task.execute(*task.solutions().front());
        RCLCPP_INFO(LOGGER, "执行结果 MoveItErrorCode=%d", result.val);
      } else {
        RCLCPP_INFO(LOGGER, "execute=false：仅规划，不执行");
      }
    }
  } catch (const mtc::InitStageException& exception) {
    RCLCPP_ERROR_STREAM(LOGGER, "MTC 初始化失败：\n" << exception);
  }

  RCLCPP_INFO(LOGGER, "进程保持运行供 RViz 检查，按 Ctrl+C 退出");
  spin_thread.join();
  rclcpp::shutdown();
  return 0;
}
