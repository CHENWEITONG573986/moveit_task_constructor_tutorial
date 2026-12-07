// Copyright (c) 2026 MTC_demo contributors
// SPDX-License-Identifier: BSD-3-Clause

/**
 * @file pick_server.cpp
 * @brief 把 MTC 抓取任务暴露为名为 /pick 的 ROS 2 action 服务端。
 * @details Goal 是待抓取圆球的目标位置（xyz）；Feedback 报告各阶段进度
 *          （初始化 / 规划中 / 执行中 / 完成，含已找到解数量与执行子轨迹序号）；
 *          Result 返回成功标志与说明。机械臂结构与抓取策略从 yaml 参数加载。
 * @author 陈维桐 <qinkili@126.com>
 */

#include <algorithm>
#include <cstdint>
#include <memory>
#include <moveit_msgs/msg/move_it_error_codes.hpp>
#include <mtc_server/action/pick.hpp>
#include <mtc_server/pick_parameters.hpp>
#include <mtc_server/pick_task.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <string>

namespace mtc_server {

using PickAction = mtc_server::action::Pick;
using GoalHandle = rclcpp_action::ServerGoalHandle<PickAction>;

/**
 * @brief pick action 服务端。
 * @details 持有抓取参数，为每个 goal 新建一个 PickTask，并把任务进度桥接到
 *          action 的 feedback。
 */
class PickActionServer {
 public:
  /**
   * @brief 创建 /pick action server。
   * @param node ROS 节点，用于创建 action server 与发布日志。
   * @param params 抓取参数（含 action 名称）。
   */
  explicit PickActionServer(const rclcpp::Node::SharedPtr& node,
                            const PickParameters& params)
      : node_(node), params_(params) {
    using namespace std::placeholders;
    server_ = rclcpp_action::create_server<PickAction>(
        node_, params_.action_name,
        std::bind(&PickActionServer::handleGoal, this, _1, _2),
        std::bind(&PickActionServer::handleCancel, this, _1),
        std::bind(&PickActionServer::handleAccepted, this, _1));
  }

 private:
  /**
   * @brief 收到新 goal 时的回调。
   * @param goal 客户端发送的目标（物体 xyz）。
   * @return 接受并执行。
   */
  rclcpp_action::GoalResponse handleGoal(
      const rclcpp_action::GoalUUID&,
      std::shared_ptr<const PickAction::Goal> goal) {
    RCLCPP_INFO(node_->get_logger(), "收到 pick goal: x=%.3f y=%.3f z=%.3f",
                goal->object_x, goal->object_y, goal->object_z);
    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
  }

  /**
   * @brief 收到取消请求时的回调。
   * @param gh 目标句柄。
   * @return 接受取消请求。
   */
  rclcpp_action::CancelResponse handleCancel(std::shared_ptr<GoalHandle> gh) {
    RCLCPP_INFO(node_->get_logger(), "收到取消请求");
    (void)gh;
    return rclcpp_action::CancelResponse::ACCEPT;
  }

  /**
   * @brief goal 被接受后的回调，转入同步执行。
   * @param gh 目标句柄。
   */
  void handleAccepted(std::shared_ptr<GoalHandle> gh) {
    // 在 executor 线程里同步执行。MultiThreadedExecutor 的其他线程继续处理
    // move_group 服务与 action feedback 的回调，因此不会互相阻塞。
    execute(gh);
  }

  /**
   * @brief 执行一次抓取并发布进度 feedback。
   * @param gh 目标句柄，用于发布 feedback 与返回 result。
   * @details 阶段与进度划分：初始化 0.05、加载模型 0.10、规划 0.15~0.40、
   *          执行 0.40~1.00，最终返回成功或失败。
   */
  void execute(std::shared_ptr<GoalHandle> gh) {
    auto result = std::make_shared<PickAction::Result>();
    const auto goal = gh->get_goal();

    if (gh->is_canceling()) {
      result->success = false;
      result->message = "goal 在执行前被取消";
      gh->canceled(result);
      return;
    }

    publishFeedback(gh, 0.05f, "初始化");

    // 为本次 goal 新建任务，绑定进度回调到 action feedback。任务作为成员
    // 长期持有：其内部的 introspection（/solution 发布者）随任务存在，goal
    // 结束后 RViz 仍可点选查看各条解的轨迹（与 07 demo 的节点成员 task_ 一致）。
    pick_task_ = std::make_unique<PickTask>(node_, params_);
    pick_task_->setSolutionFoundCallback(
        [this, gh](std::size_t solutions_found) {
          const float frac = params_.max_solutions > 0
                                 ? static_cast<float>(solutions_found) /
                                       static_cast<float>(params_.max_solutions)
                                 : 0.0f;
          const float progress = 0.15f + 0.25f * std::min(frac, 1.0f);
          publishFeedback(
              gh, progress,
              "规划中，已找到 " + std::to_string(solutions_found) + " 个解",
              static_cast<std::uint32_t>(solutions_found));
        });
    pick_task_->setExecuteProgressCallback([this, gh](std::uint32_t sub_id,
                                                      std::uint32_t sub_no) {
      const float frac =
          sub_no > 0 ? static_cast<float>(sub_id) / static_cast<float>(sub_no)
                     : 0.0f;
      const float progress = 0.40f + 0.55f * std::min(frac, 1.0f);
      publishFeedback(gh, progress,
                      "执行中 (" + std::to_string(sub_id + 1) + "/" +
                          std::to_string(sub_no) + ")",
                      0, sub_id, sub_no);
    });

    // 添加圆球并初始化任务。
    pick_task_->setupPlanningScene(goal->object_x, goal->object_y,
                                   goal->object_z);
    publishFeedback(gh, 0.10f, "加载机器人模型并初始化");
    if (!pick_task_->init()) {
      result->success = false;
      result->message = "MTC 初始化失败";
      gh->abort(result);
      return;
    }

    // 规划。
    publishFeedback(gh, 0.15f, "规划中");
    if (!pick_task_->plan()) {
      result->success = false;
      result->message = "抓取规划失败：物体可能超出工作空间或不可达";
      gh->abort(result);
      return;
    }
    publishFeedback(gh, 0.40f, "规划完成，开始执行");

    // 执行。
    const auto code = pick_task_->execute();
    if (code == moveit_msgs::msg::MoveItErrorCodes::SUCCESS) {
      result->success = true;
      result->message = "已移动到物体抓取位姿";
      publishFeedback(gh, 1.0f, "完成");
      gh->succeed(result);
    } else {
      result->success = false;
      result->message = "执行失败，MoveItErrorCode=" + std::to_string(code.val);
      gh->abort(result);
    }
  }

  /**
   * @brief 发布一次 feedback。
   * @param gh 目标句柄。
   * @param progress 进度（0.0~1.0）。
   * @param stage 当前阶段描述。
   * @param solutions_found 规划阶段已找到的完整解数量。
   * @param sub_id 执行阶段当前子轨迹序号（0 起始）。
   * @param sub_no 执行阶段子轨迹总数。
   * @details 各字段带默认值，便于只更新部分信息。
   */
  void publishFeedback(std::shared_ptr<GoalHandle> gh, float progress,
                       const std::string& stage,
                       std::uint32_t solutions_found = 0,
                       std::uint32_t sub_id = 0, std::uint32_t sub_no = 0) {
    auto feedback = std::make_shared<PickAction::Feedback>();
    feedback->progress = progress;
    feedback->stage = stage;
    feedback->solutions_found = solutions_found;
    feedback->sub_id = sub_id;
    feedback->sub_no = sub_no;
    gh->publish_feedback(feedback);
  }

  rclcpp::Node::SharedPtr node_;  ///< 持有节点，用于创建 server 与日志。
  PickParameters params_;         ///< 抓取参数。
  rclcpp_action::Server<PickAction>::SharedPtr server_;  ///< action server。
  /// 当前/最近一次 goal 的抓取任务。作为成员长期持有，使 /solution 的
  /// introspection 在 goal 结束后依然存在，RViz 可持续点选查看轨迹。
  std::unique_ptr<PickTask> pick_task_;
};

}  // namespace mtc_server

/**
 * @brief 程序入口：创建节点、加载参数、启动 action server 并 spin。
 * @param argc 参数个数。
 * @param argv 参数列表。
 * @return 进程退出码。
 */
int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  // 必须启用自动声明：pick 参数与 MoveIt 的 ompl.* 等多行参数都通过
  // --params-file 传入，若不自动声明则节点读不到，PlanningPipeline 会缺少
  // 时间参数化 adapter，导致生成的时间戳为 0 的轨迹而执行失败。
  rclcpp::NodeOptions options;
  options.automatically_declare_parameters_from_overrides(true);
  auto node = std::make_shared<rclcpp::Node>("pick_server", options);

  const mtc_server::PickParameters params =
      mtc_server::loadPickParameters(node);
  auto server = std::make_shared<mtc_server::PickActionServer>(node, params);
  RCLCPP_INFO(node->get_logger(), "pick action server 已启动：/%s",
              params.action_name.c_str());

  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(node);
  executor.spin();

  rclcpp::shutdown();
  return 0;
}
