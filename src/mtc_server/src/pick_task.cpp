// Copyright (c) 2026 MTC_demo contributors
// SPDX-License-Identifier: BSD-3-Clause

/**
 * @file pick_task.cpp
 * @brief PickTask 的实现：组装 MTC 抓取任务并规划、执行。
 * @details 依次实现：构造时缓存 ready 姿态下夹爪位置；setupPlanningScene
 *          添加圆球并按“夹爪朝向物体”确定其姿态；createTask 组装与 07 一致的
 *          任务链；plan 规划并报告解数量；execute 自调 execute_task_solution
 *          以获取子轨迹进度。
 * @author 陈维桐 <qinkili@126.com>
 */

#include "mtc_server/pick_task.hpp"

#include <moveit/planning_scene_interface/planning_scene_interface.h>
#include <moveit/robot_model_loader/robot_model_loader.h>
#include <moveit/task_constructor/solvers.h>
#include <moveit/task_constructor/stages.h>

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <geometry_msgs/msg/vector3_stamped.hpp>
#include <memory>
#include <moveit_msgs/msg/collision_object.hpp>
#include <moveit_task_constructor_msgs/action/execute_task_solution.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <shape_msgs/msg/solid_primitive.hpp>
#include <string>

#include "mtc_server/generate_grasp_pose_range.hpp"

namespace mtc_server {

namespace {
constexpr double kDeg2Rad = M_PI / 180.0;
}

/**
 * @brief 构造任务并缓存 ready 姿态下夹爪 link 的全局位置。
 * @param node ROS 节点，用于读取 robot_description 等参数。
 * @param params 抓取参数（机械臂结构 + 抓取策略）。
 */
PickTask::PickTask(rclcpp::Node::SharedPtr node, const PickParameters& params)
    : node_(std::move(node)), params_(params) {
  // 缓存 ready 姿态下夹爪 link 的全局位置：任务从 CurrentState 开始，而
  // ros2_control 的初始关节角等于 SRDF 的 ready 命名状态，因此用它求出的
  // panda_hand 位姿与实际初始状态一致。setupPlanningScene 据此确定物体朝向。
  robot_model_loader::RobotModelLoader rml(node_, "robot_description", false);
  const moveit::core::RobotModelPtr& kmodel = rml.getModel();
  moveit::core::RobotState state(kmodel);
  state.setToDefaultValues(params_.arm_group, params_.home_pose);
  hand_position_ =
      state.getGlobalLinkTransform(params_.hand_frame).translation();
}

/**
 * @brief 向 PlanningScene 添加待抓取圆球，并让其 x 轴指向“夹爪 → 物体”。
 * @param x 物体 x 坐标（world，米）。
 * @param y 物体 y 坐标（world，米）。
 * @param z 物体 z 坐标（world，米）。
 */
void PickTask::setupPlanningScene(double x, double y, double z) {
  moveit_msgs::msg::CollisionObject object;
  object.id = kObjectName;
  object.header.frame_id = "world";
  object.operation = moveit_msgs::msg::CollisionObject::ADD;
  object.primitives.resize(1);
  object.primitives[0].type = shape_msgs::msg::SolidPrimitive::SPHERE;
  // SPHERE 只有一个维度：半径（米）。
  object.primitives[0].dimensions = {params_.object_radius};
  object.pose.position.x = x;
  object.pose.position.y = y;
  object.pose.position.z = z;

  // 物体 x 轴指向“从夹爪 link 到物体”的方向，使初始姿态天然对齐“夹爪朝向
  // 物体”。FromTwoVectors 返回把世界 x 轴转到 x_dir 的最短弧旋转，y/z 轴随之
  // 唯一确定。
  const Eigen::Vector3d object_pos(x, y, z);
  const Eigen::Vector3d x_dir = (object_pos - hand_position_).normalized();
  const Eigen::Quaterniond orientation =
      Eigen::Quaterniond::FromTwoVectors(Eigen::Vector3d::UnitX(), x_dir);
  object.pose.orientation.x = orientation.x();
  object.pose.orientation.y = orientation.y();
  object.pose.orientation.z = orientation.z();
  object.pose.orientation.w = orientation.w();

  moveit::planning_interface::PlanningSceneInterface planning_scene_interface;
  if (!planning_scene_interface.applyCollisionObject(object)) {
    RCLCPP_WARN(node_->get_logger(), "无法添加圆球，请确认 move_group 已运行");
  }
}

/**
 * @brief 组装任务并初始化（loadRobotModel + init）。
 * @return 初始化是否成功。
 */
bool PickTask::init() {
  task_ = createTask();
  try {
    task_.init();
  } catch (const mtc::InitStageException& exception) {
    RCLCPP_ERROR_STREAM(node_->get_logger(), "MTC 初始化失败：\n" << exception);
    return false;
  }
  return true;
}

/**
 * @brief 规划抓取任务，并通过 SolutionCallback 报告解数量。
 * @return 是否至少找到一个完整解。
 */
bool PickTask::plan() {
  // 每当找到新的完整解就向上层报告一次进度。
  task_.addSolutionCallback([this](const mtc::SolutionBase&) {
    if (solution_found_cb_) solution_found_cb_(task_.numSolutions());
  });

  const std::size_t max_solutions =
      params_.max_solutions > 0
          ? static_cast<std::size_t>(params_.max_solutions)
          : 0;
  if (!task_.plan(max_solutions)) {
    RCLCPP_ERROR(node_->get_logger(),
                 "抓取规划失败：重点检查 grasp pose IK、move to pick 和 return "
                 "home");
    return false;
  }
  return true;
}

/**
 * @brief 执行最优解，并通过 execute_task_solution 的 feedback 报告子轨迹进度。
 * @return MoveIt 错误码；SUCCESS 表示执行成功。
 */
moveit::core::MoveItErrorCode PickTask::execute() {
  const auto& solutions = task_.solutions();
  if (solutions.empty()) return moveit::core::MoveItErrorCode::FAILURE;

  // 用独立节点调用 execute_task_solution action，从而拿到每个子轨迹执行完成时
  // 发布的 feedback（sub_id / sub_no），向上层报告细粒度执行进度。
  auto exec_node = std::make_shared<rclcpp::Node>(
      "mtc_pick_execute_client_" +
      std::to_string(reinterpret_cast<std::size_t>(this)));
  auto client = rclcpp_action::create_client<
      moveit_task_constructor_msgs::action::ExecuteTaskSolution>(
      exec_node, "execute_task_solution");
  if (!client->wait_for_action_server(std::chrono::seconds(2))) {
    RCLCPP_ERROR(exec_node->get_logger(),
                 "无法连接 execute_task_solution action server");
    return moveit::core::MoveItErrorCode::FAILURE;
  }

  moveit_task_constructor_msgs::action::ExecuteTaskSolution::Goal goal;
  solutions.front()->toMsg(goal.solution, &task_.introspection());

  auto send_opts =
      rclcpp_action::Client<moveit_task_constructor_msgs::action::
                                ExecuteTaskSolution>::SendGoalOptions();
  send_opts.feedback_callback = [this](auto, auto feedback) {
    if (execute_progress_cb_)
      execute_progress_cb_(feedback->sub_id, feedback->sub_no);
  };

  auto goal_handle_future = client->async_send_goal(goal, send_opts);
  if (rclcpp::spin_until_future_complete(exec_node, goal_handle_future) !=
      rclcpp::FutureReturnCode::SUCCESS)
    return moveit::core::MoveItErrorCode::FAILURE;

  const auto goal_handle = goal_handle_future.get();
  if (!goal_handle) return moveit::core::MoveItErrorCode::FAILURE;

  auto result_future = client->async_get_result(goal_handle);
  while (result_future.wait_for(std::chrono::milliseconds(10)) !=
         std::future_status::ready) {
    rclcpp::spin_some(exec_node);
  }

  const auto result = result_future.get();
  if (result.code != rclcpp_action::ResultCode::SUCCEEDED)
    return moveit::core::MoveItErrorCode::FAILURE;
  return result.result->error_code;
}

/**
 * @brief 组装“抓取 → 返回 home → 松开 → 删除”任务。
 * @return 已填充各 Stage 的 MTC 任务对象。
 * @details 结构与 07_pick_sphere 一致，仅把硬编码常量替换为 params_ 中的配置。
 */
mtc::Task PickTask::createTask() {
  mtc::Task task;
  task.stages()->setName("pick sphere → return home → release → delete");
  task.loadRobotModel(node_);

  // 在 Task 根节点设置公共属性，子 Stage 通过 configureInitFrom(PARENT) 继承。
  task.setProperty("group", params_.arm_group);
  task.setProperty("eef", params_.hand_group);
  task.setProperty("ik_frame", params_.hand_frame);

  // 三种规划器分工：OMPL 自由避障 / 夹爪关节插值 / 笛卡尔直线接近。
  auto pipeline = std::make_shared<mtc::solvers::PipelinePlanner>(node_);
  auto interpolation =
      std::make_shared<mtc::solvers::JointInterpolationPlanner>();
  auto cartesian = std::make_shared<mtc::solvers::CartesianPath>();
  cartesian->setStepSize(params_.cartesian_step_size);
  cartesian->setJumpThreshold(params_.cartesian_jump_threshold);
  cartesian->setMaxVelocityScalingFactor(params_.cartesian_max_vel_scaling);
  cartesian->setMaxAccelerationScalingFactor(params_.cartesian_max_acc_scaling);

  // 保存非拥有指针供 GenerateGraspPoseRange 监控。
  auto current_state =
      std::make_unique<mtc::stages::CurrentState>("01 current state");
  task.add(std::move(current_state));

  // 圆球只作“视觉模型 + 位姿参考”，不参与与机械臂的碰撞检测。在任务源头
  // （CurrentState 之后）通过 ACM 允许球与所有带碰撞几何的 link 碰撞，并让该
  // Stage 作为 GenerateGraspPoseRange 的 monitored stage。
  auto allow_sphere = std::make_unique<mtc::stages::ModifyPlanningScene>(
      "allow sphere collisions (visual-only)");
  allow_sphere->allowCollisions(
      kObjectName,
      task.getRobotModel()->getLinkModelNamesWithCollisionGeometry(), true);
  mtc::Stage* allow_sphere_ptr = allow_sphere.get();
  task.add(std::move(allow_sphere));

  auto open_hand =
      std::make_unique<mtc::stages::MoveTo>("02 open hand", interpolation);
  open_hand->setGroup(params_.hand_group);
  open_hand->setGoal(params_.open_pose);
  task.add(std::move(open_hand));

  auto move_to_pick = std::make_unique<mtc::stages::Connect>(
      "03 move to pick",
      mtc::stages::Connect::GroupPlannerVector{{params_.arm_group, pipeline}});
  move_to_pick->setTimeout(params_.planning_timeout);
  move_to_pick->properties().configureInitFrom(mtc::Stage::PARENT);
  task.add(std::move(move_to_pick));

  // 抓取序列：接近 → 抓取 IK → 合爪 → 附着。
  auto pick = std::make_unique<mtc::SerialContainer>("04 pick sphere");
  task.properties().exposeTo(pick->properties(), {"eef", "group", "ik_frame"});
  pick->properties().configureInitFrom(mtc::Stage::PARENT,
                                       {"eef", "group", "ik_frame"});

  {
    auto approach = std::make_unique<mtc::stages::MoveRelative>(
        "04.1 approach sphere", cartesian);
    approach->properties().configureInitFrom(mtc::Stage::PARENT, {"group"});
    approach->properties().set("link", params_.hand_frame);
    approach->properties().set("marker_ns", "approach_sphere");
    approach->setMinMaxDistance(params_.approach_min_dist,
                                params_.approach_max_dist);

    geometry_msgs::msg::Vector3Stamped direction;
    direction.header.frame_id = params_.hand_frame;
    direction.vector.z = 1.0;  // 沿夹爪局部 +z（指尖方向）接近。
    approach->setDirection(direction);
    pick->insert(std::move(approach));
  }

  {
    // 绕圆球 z(yaw) × y(pitch) 两轴、各 ±range 内采样抓取朝向。
    auto generate_grasp =
        std::make_unique<GenerateGraspPoseRange>("04.2 generate grasp pose");
    generate_grasp->properties().configureInitFrom(mtc::Stage::PARENT);
    generate_grasp->properties().set("marker_ns", "grasp_pose");
    generate_grasp->setObject(kObjectName);
    generate_grasp->setAngleDelta(params_.grasp_angle_delta_deg * kDeg2Rad);
    generate_grasp->setZRange(params_.grasp_z_range_deg * kDeg2Rad);
    generate_grasp->setYRange(params_.grasp_y_range_deg * kDeg2Rad);
    generate_grasp->setMonitoredStage(allow_sphere_ptr);

    // 物体坐标系到夹爪 IK 坐标系的固定变换。与 03_pick 相同的朝向与 z 偏移。
    Eigen::Isometry3d grasp_frame_transform = Eigen::Isometry3d::Identity();
    const Eigen::Quaterniond orientation =
        Eigen::AngleAxisd(M_PI / 2.0, Eigen::Vector3d::UnitX()) *
        Eigen::AngleAxisd(M_PI / 2.0, Eigen::Vector3d::UnitY()) *
        Eigen::AngleAxisd(M_PI / 2.0, Eigen::Vector3d::UnitZ());
    grasp_frame_transform.linear() = orientation.toRotationMatrix();
    grasp_frame_transform.translation().z() = params_.grasp_frame_offset;

    auto grasp_ik = std::make_unique<mtc::stages::ComputeIK>(
        "04.3 grasp pose IK", std::move(generate_grasp));
    grasp_ik->setMaxIKSolutions(params_.max_ik_solutions);
    grasp_ik->setMinSolutionDistance(params_.min_solution_distance);
    grasp_ik->setIKFrame(grasp_frame_transform, params_.hand_frame);
    grasp_ik->properties().configureInitFrom(mtc::Stage::PARENT,
                                             {"eef", "group"});
    grasp_ik->properties().configureInitFrom(mtc::Stage::INTERFACE,
                                             {"target_pose"});
    pick->insert(std::move(grasp_ik));
  }

  {
    auto close_hand =
        std::make_unique<mtc::stages::MoveTo>("04.4 close hand", interpolation);
    close_hand->setGroup(params_.hand_group);
    close_hand->setGoal(params_.close_pose);
    pick->insert(std::move(close_hand));
  }

  {
    auto attach = std::make_unique<mtc::stages::ModifyPlanningScene>(
        "04.5 attach sphere");
    attach->attachObject(kObjectName, params_.hand_frame);
    pick->insert(std::move(attach));
  }

  task.add(std::move(pick));

  // 抓取后直接让机械臂带着圆球回到 home 起始姿态。
  auto return_home = std::make_unique<mtc::stages::MoveTo>(
      "05 return home with sphere", pipeline);
  return_home->setGroup(params_.arm_group);
  return_home->setGoal(params_.home_pose);
  task.add(std::move(return_home));

  auto release = std::make_unique<mtc::stages::MoveTo>(
      "06 open hand to release", interpolation);
  release->setGroup(params_.hand_group);
  release->setGoal(params_.open_pose);
  task.add(std::move(release));

  // 圆球当前仍是附着体，removeObject 只作用于世界物体，因此先 detach。
  auto detach =
      std::make_unique<mtc::stages::ModifyPlanningScene>("07 detach sphere");
  detach->detachObject(kObjectName, params_.hand_frame);
  task.add(std::move(detach));

  auto remove =
      std::make_unique<mtc::stages::ModifyPlanningScene>("08 remove sphere");
  remove->removeObject(kObjectName);
  task.add(std::move(remove));

  return task;
}

}  // namespace mtc_server
