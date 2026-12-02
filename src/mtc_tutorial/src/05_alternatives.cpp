// Copyright (c) 2026 MTC_demo contributors
// SPDX-License-Identifier: BSD-3-Clause

/**
 * @file 05_alternatives.cpp
 * @brief 第 06 章：Alternatives 容器与 CostTerm。
 * @details 在固定的起点（extended）和终点（ready）之间放置 4 个 Connect，
 *          分别使用 PathLength、TrajectoryDuration、LinkMotion(panda_hand)、
 *          LinkMotion(panda_link4) 作为代价，演示多候选解排序。
 */

#include <moveit/planning_scene/planning_scene.h>
#include <moveit/task_constructor/container.h>
#include <moveit/task_constructor/cost_terms.h>
#include <moveit/task_constructor/solvers.h>
#include <moveit/task_constructor/stages.h>
#include <moveit/task_constructor/task.h>

#include <cstddef>
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <string>
#include <thread>

namespace mtc = moveit::task_constructor;
static const rclcpp::Logger LOGGER = rclcpp::get_logger("mtc_05_alternatives");

namespace {
/**
 * @brief 组装“备选解与代价”任务。
 * @param node ROS 节点，用于加载 RobotModel 与规划参数。
 * @return 已填充 Stage 的 Task 对象。
 */
mtc::Task createTask(const rclcpp::Node::SharedPtr& node) {
  mtc::Task task;
  task.stages()->setName("05 | alternative path costs");
  task.loadRobotModel(node);

  const std::string arm_group = "panda_arm";

  // 起点：extended；终点：ready。两个 FixedState 使问题完全确定，方便只观察
  // Connect。
  auto initial_scene =
      std::make_shared<planning_scene::PlanningScene>(task.getRobotModel());
  auto& initial_robot_state = initial_scene->getCurrentStateNonConst();
  initial_robot_state.setToDefaultValues();
  initial_robot_state.setToDefaultValues(
      initial_robot_state.getJointModelGroup(arm_group), "extended");
  initial_robot_state.update();

  auto initial =
      std::make_unique<mtc::stages::FixedState>("01 initial extended");
  initial->setState(initial_scene);
  task.add(std::move(initial));

  auto pipeline = std::make_shared<mtc::solvers::PipelinePlanner>(node);

  // Alternatives
  // 会计算所有可用子分支，并按代价收集解；它不是“第一个成功就停止”。
  auto alternatives =
      std::make_unique<mtc::Alternatives>("02 alternative costs");
  {
    auto connect = std::make_unique<mtc::stages::Connect>(
        "02.1 minimize joint path length",
        mtc::stages::Connect::GroupPlannerVector{{arm_group, pipeline}});
    connect->setTimeout(5.0);
    // PathLength 是 Connect 的常见默认代价，这里显式写出以便教学。
    connect->setCostTerm(std::make_unique<mtc::cost::PathLength>());
    alternatives->add(std::move(connect));
  }
  {
    auto connect = std::make_unique<mtc::stages::Connect>(
        "02.2 minimize trajectory duration",
        mtc::stages::Connect::GroupPlannerVector{{arm_group, pipeline}});
    connect->setTimeout(5.0);
    connect->setCostTerm(std::make_unique<mtc::cost::TrajectoryDuration>());
    alternatives->add(std::move(connect));
  }
  {
    auto connect = std::make_unique<mtc::stages::Connect>(
        "02.3 minimize hand motion",
        mtc::stages::Connect::GroupPlannerVector{{arm_group, pipeline}});
    connect->setTimeout(5.0);
    // LinkMotion 衡量指定 Link 在笛卡尔空间的运动长度，而不是关节路径长度。
    connect->setCostTerm(std::make_unique<mtc::cost::LinkMotion>("panda_hand"));
    alternatives->add(std::move(connect));
  }
  {
    auto connect = std::make_unique<mtc::stages::Connect>(
        "02.4 minimize link4 motion",
        mtc::stages::Connect::GroupPlannerVector{{arm_group, pipeline}});
    connect->setTimeout(5.0);
    connect->setCostTerm(
        std::make_unique<mtc::cost::LinkMotion>("panda_link4"));
    alternatives->add(std::move(connect));
  }
  task.add(std::move(alternatives));

  // diff() 复制初始场景，随后只改变目标关节状态；场景物体和 ACM
  // 等其余内容保持一致。
  auto goal_scene = initial_scene->diff();
  auto& goal_robot_state = goal_scene->getCurrentStateNonConst();
  goal_robot_state.setToDefaultValues(
      goal_robot_state.getJointModelGroup(arm_group), "ready");
  goal_robot_state.update();

  auto goal = std::make_unique<mtc::stages::FixedState>("03 goal ready");
  goal->setState(goal_scene);
  task.add(std::move(goal));

  return task;
}
}  // namespace

/**
 * @brief 程序入口：构造节点、规划并（可选）执行备选解任务。
 * @param argc 参数个数。
 * @param argv 参数列表。
 * @return 进程退出码。
 */
int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::NodeOptions options;
  options.automatically_declare_parameters_from_overrides(true);
  auto node = std::make_shared<rclcpp::Node>("mtc_05_alternatives", options);

  bool execute = false;
  int max_solutions = 5;
  node->get_parameter_or("execute", execute, false);
  node->get_parameter_or("max_solutions", max_solutions, 5);
  std::thread spin_thread([node]() { rclcpp::spin(node); });

  auto task = createTask(node);
  try {
    task.init();
    const auto solution_limit =
        max_solutions > 0 ? static_cast<std::size_t>(max_solutions) : 0;
    if (!task.plan(solution_limit)) {
      RCLCPP_ERROR(LOGGER, "没有找到完整连接轨迹");
    } else {
      RCLCPP_INFO(LOGGER,
                  "规划成功，共 %zu 个完整解；请比较 RViz 中各分支的 cost",
                  task.solutions().size());
      task.introspection().publishSolution(*task.solutions().front());
      if (execute) {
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
