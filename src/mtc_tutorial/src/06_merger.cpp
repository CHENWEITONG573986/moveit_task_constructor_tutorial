// Copyright (c) 2026 MTC_demo contributors
// SPDX-License-Identifier: BSD-3-Clause
//
// 第 07 章：Merger 并行容器。
// 同一时间段内规划并合并：panda_arm 从 extended 到 ready，hand 从 close 到 open。

#include <moveit/planning_scene/planning_scene.h>
#include <moveit/task_constructor/container.h>
#include <moveit/task_constructor/solvers.h>
#include <moveit/task_constructor/stages.h>
#include <moveit/task_constructor/task.h>
#include <rclcpp/rclcpp.hpp>

#include <cstddef>
#include <memory>
#include <string>
#include <thread>

namespace mtc = moveit::task_constructor;
static const rclcpp::Logger LOGGER = rclcpp::get_logger("mtc_06_merger");

namespace
{
mtc::Task createTask(const rclcpp::Node::SharedPtr& node)
{
  mtc::Task task;
  task.stages()->setName("06 | merge arm and hand motions");
  task.loadRobotModel(node);

  const std::string arm_group = "panda_arm";
  const std::string hand_group = "hand";

  // 构造确定的起始状态：手臂伸出、夹爪关闭。
  auto initial_scene = std::make_shared<planning_scene::PlanningScene>(task.getRobotModel());
  auto& state = initial_scene->getCurrentStateNonConst();
  state.setToDefaultValues();
  state.setToDefaultValues(state.getJointModelGroup(arm_group), "extended");
  state.setToDefaultValues(state.getJointModelGroup(hand_group), "close");
  state.update();

  auto initial = std::make_unique<mtc::stages::FixedState>("01 arm extended + hand closed");
  initial->setState(initial_scene);
  task.add(std::move(initial));

  // Merger 与 Alternatives 完全不同：
  // - Alternatives 从多个替代方案中选解；
  // - Merger 要求各子 Stage 都成功，并把互不冲突的规划组轨迹合并为一个解。
  auto merger = std::make_unique<mtc::Merger>("02 move arm and open hand simultaneously");
  auto interpolation = std::make_shared<mtc::solvers::JointInterpolationPlanner>();

  {
    auto move_arm = std::make_unique<mtc::stages::MoveTo>("02.1 arm to ready", interpolation);
    move_arm->setGroup(arm_group);
    move_arm->setGoal("ready");
    move_arm->setTimeout(5.0);
    merger->add(std::move(move_arm));
  }
  {
    auto open_hand = std::make_unique<mtc::stages::MoveTo>("02.2 open hand", interpolation);
    open_hand->setGroup(hand_group);
    open_hand->setGoal("open");
    open_hand->setTimeout(5.0);
    merger->add(std::move(open_hand));
  }
  task.add(std::move(merger));

  // 合并后的轨迹同时包含手臂关节和手指关节，时间戳会对齐到同一时间轴。
  // 执行时仍需要 move_group 能正确把各关节映射到对应控制器。
  return task;
}
}  // namespace

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::NodeOptions options;
  options.automatically_declare_parameters_from_overrides(true);
  auto node = std::make_shared<rclcpp::Node>("mtc_06_merger", options);

  bool execute = false;
  int max_solutions = 5;
  node->get_parameter_or("execute", execute, false);
  node->get_parameter_or("max_solutions", max_solutions, 5);
  std::thread spin_thread([node]() { rclcpp::spin(node); });

  auto task = createTask(node);
  try
  {
    task.init();
    const auto solution_limit = max_solutions > 0 ? static_cast<std::size_t>(max_solutions) : 0;
    if (!task.plan(solution_limit))
    {
      RCLCPP_ERROR(LOGGER, "Merger 规划失败：检查两个子 Stage 是否都有解、规划组是否互不重叠");
    }
    else
    {
      RCLCPP_INFO(LOGGER, "合并轨迹规划成功，共 %zu 个解", task.solutions().size());
      task.introspection().publishSolution(*task.solutions().front());
      if (execute)
      {
        // 该任务起点是 FixedState；执行前应确认机器人实际状态与 extended/close 相容。
        const auto result = task.execute(*task.solutions().front());
        RCLCPP_INFO(LOGGER, "执行结果 MoveItErrorCode=%d", result.val);
      }
      else
      {
        RCLCPP_INFO(LOGGER, "execute=false：仅规划，不执行");
      }
    }
  }
  catch (const mtc::InitStageException& exception)
  {
    RCLCPP_ERROR_STREAM(LOGGER, "MTC 初始化失败：\n" << exception);
  }

  RCLCPP_INFO(LOGGER, "进程保持运行供 RViz 检查，按 Ctrl+C 退出");
  spin_thread.join();
  rclcpp::shutdown();
  return 0;
}
