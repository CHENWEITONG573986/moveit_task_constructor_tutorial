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
#include <iostream>
#include <map>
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
  object.header.frame_id = params_.object_frame;
  object.operation = moveit_msgs::msg::CollisionObject::ADD;
  object.primitives.resize(1);
  object.primitives[0].type = shape_msgs::msg::SolidPrimitive::SPHERE;
  // SPHERE 只有一个维度：半径（米）。
  object.primitives[0].dimensions = {params_.object_radius};
  object.pose.position.x = x;
  object.pose.position.y = y;
  object.pose.position.z = z;

  // 物体初始朝向：默认让物体 x 轴指向“从夹爪 link 到物体”的方向；也可关闭
  // （object_point_to_gripper=false）保持单位姿态，适配需要固定物体朝向的臂。
  Eigen::Quaterniond orientation = Eigen::Quaterniond::Identity();
  if (params_.object_point_to_gripper) {
    const Eigen::Vector3d object_pos(x, y, z);
    const Eigen::Vector3d x_dir = (object_pos - hand_position_).normalized();
    orientation =
        Eigen::Quaterniond::FromTwoVectors(Eigen::Vector3d::UnitX(), x_dir);
  }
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
    std::cerr << task_ << std::endl;  // 打印各 Stage 解数量，便于定位
    for (const auto& f : task_.failures()) {
      std::cerr << "[failure] " << f->comment() << std::endl;
    }
    task_.explainFailure(std::cerr);  // 打印失败原因（含 IK/碰撞）
    return false;
  }

  // 把规划结果发布到 /solution，供 RViz 的 Motion Planning Tasks 面板点选、
  // 查看各条解的轨迹。MTC 仅 plan() 不会自动外发，需要显式 publish。
  task_.publishAllSolutions(false);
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
 * @brief 组装“移动到物体抓取位姿”任务（不含夹爪开合与返回原位）。
 * @return 已填充各 Stage 的 MTC 任务对象。
 * @details 只负责把机械臂末端移动到物体处的抓取位姿：
 *          CurrentState → 允许球体碰撞 → Connect 自由运动 → approach 直线接近
 *          → 抓取 IK。不做开爪、合爪、附着、返回 home 或删除物体。
 */
mtc::Task PickTask::createTask() {
  mtc::Task task;
  task.stages()->setName("move to object grasp pose");
  task.loadRobotModel(node_);

  // 在 Task 根节点设置公共属性，子 Stage 通过 configureInitFrom(PARENT) 继承。
  task.setProperty("group", params_.arm_group);
  // eef 仅在配置了末端执行器时设置。若留空则完全不设置该属性，ComputeIK 会
  // 退化为用 group + ik_frame 求 IK——适用于 SRDF 没有 end_effector 的机械臂
  // （如 MR600）。注意：不能设置为空字符串，那会被判定为“Unknown end effector”。
  if (!params_.eef_name.empty()) {
    task.setProperty("eef", params_.eef_name);
  }
  task.setProperty("ik_frame", params_.hand_frame);

  // 规划器：OMPL 自由避障 / 夹爪关节插值 / 笛卡尔直线接近。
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

  // 可选：先移动到检测位姿（detect_pose_deg，按 arm_group 关节顺序给出），
  // 再开始抓取。关节角单位度，内部转弧度。
  if (!params_.detect_pose_deg.empty()) {
    const auto* jmg =
        task.getRobotModel()->getJointModelGroup(params_.arm_group);
    if (jmg) {
      const auto& joint_names = jmg->getActiveJointModelNames();
      std::map<std::string, double> detect_goal;
      for (std::size_t i = 0;
           i < joint_names.size() && i < params_.detect_pose_deg.size(); ++i) {
        detect_goal[joint_names[i]] = params_.detect_pose_deg[i] * kDeg2Rad;
      }
      auto detect = std::make_unique<mtc::stages::MoveTo>(
          "01.5 move to detect pose", pipeline);
      detect->setGroup(params_.arm_group);
      detect->setGoal(detect_goal);
      task.add(std::move(detect));
    }
  }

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

  // Connect：始终规划机械臂；若配置了夹爪规划组（hand_group 非空且存在），
  // 再一并规划，使 finger 与当前状态保持一致，避免 Connect 的关节一致性
  // 检查报错。夹爪不走 MoveIt 时可将 hand_group_name 留空，任务只规划机械臂。
  mtc::stages::Connect::GroupPlannerVector groups{
      {params_.arm_group, pipeline}};
  if (!params_.hand_group.empty() &&
      task.getRobotModel()->getJointModelGroup(params_.hand_group)) {
    groups.emplace_back(params_.hand_group, interpolation);
  }
  auto move_to_pick =
      std::make_unique<mtc::stages::Connect>("02 move to pick", groups);
  move_to_pick->setTimeout(params_.planning_timeout);
  move_to_pick->properties().configureInitFrom(mtc::Stage::PARENT);
  task.add(std::move(move_to_pick));

  // 接近序列：直线接近 → 抓取 IK（末端到达物体抓取位姿，不抓取）。
  auto pick = std::make_unique<mtc::SerialContainer>("03 approach object");
  if (params_.eef_name.empty()) {
    task.properties().exposeTo(pick->properties(), {"group", "ik_frame"});
    pick->properties().configureInitFrom(mtc::Stage::PARENT,
                                         {"group", "ik_frame"});
  } else {
    task.properties().exposeTo(pick->properties(),
                               {"eef", "group", "ik_frame"});
    pick->properties().configureInitFrom(mtc::Stage::PARENT,
                                         {"eef", "group", "ik_frame"});
  }

  {
    auto approach = std::make_unique<mtc::stages::MoveRelative>(
        "03.1 approach sphere", cartesian);
    approach->properties().configureInitFrom(mtc::Stage::PARENT, {"group"});
    // 显式把 ik_frame 设为 hand_frame（相对该 link 的单位位姿）。当前 MTC 的
    // MoveRelative 通过 ik_frame 属性确定被移动的 link，没有 "link" 属性；若不
    // 设置则退化为规划组的默认末端 tip——对于 SRDF 中未定义 end_effector 的
    // 机械臂（如 MR600 的 jaka_arm）会直接报 "missing ik_frame"。
    approach->setIKFrame(params_.hand_frame);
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
        std::make_unique<GenerateGraspPoseRange>("03.2 generate grasp pose");
    generate_grasp->properties().configureInitFrom(mtc::Stage::PARENT);
    generate_grasp->properties().set("marker_ns", "grasp_pose");
    // 显式设置 eef（可能为空串）：避免 eef 属性 undefined；空串时
    // getEndEffector("") 返回空，pregrasp 自动跳过（用于无 end_effector 的机械臂）。
    generate_grasp->properties().set("eef", params_.eef_name);
    // 抓取 IK 计算时夹爪预姿态（张开），仅为 IK 计算需要，不是任务动作。
    generate_grasp->properties().set("pregrasp", params_.open_pose);
    generate_grasp->setObject(kObjectName);
    generate_grasp->setAngleDelta(params_.grasp_angle_delta_deg * kDeg2Rad);
    generate_grasp->setZRange(params_.grasp_z_range_deg * kDeg2Rad);
    generate_grasp->setYRange(params_.grasp_y_range_deg * kDeg2Rad);
    generate_grasp->setMonitoredStage(allow_sphere_ptr);

    // 物体坐标系到夹爪 IK 坐标系的固定变换（RPY 与 z 偏移可配置）。
    Eigen::Isometry3d grasp_frame_transform = Eigen::Isometry3d::Identity();
    const Eigen::Quaterniond orientation =
        Eigen::AngleAxisd(params_.grasp_frame_roll_deg * kDeg2Rad,
                          Eigen::Vector3d::UnitX()) *
        Eigen::AngleAxisd(params_.grasp_frame_pitch_deg * kDeg2Rad,
                          Eigen::Vector3d::UnitY()) *
        Eigen::AngleAxisd(params_.grasp_frame_yaw_deg * kDeg2Rad,
                          Eigen::Vector3d::UnitZ());
    grasp_frame_transform.linear() = orientation.toRotationMatrix();
    grasp_frame_transform.translation().z() = params_.grasp_frame_offset;

    auto grasp_ik = std::make_unique<mtc::stages::ComputeIK>(
        "03.3 grasp pose IK", std::move(generate_grasp));
    grasp_ik->setMaxIKSolutions(params_.max_ik_solutions);
    grasp_ik->setMinSolutionDistance(params_.min_solution_distance);
    grasp_ik->setIKFrame(grasp_frame_transform, params_.hand_frame);
    grasp_ik->properties().configureInitFrom(mtc::Stage::PARENT,
                                             {"eef", "group"});
    grasp_ik->properties().configureInitFrom(mtc::Stage::INTERFACE,
                                             {"target_pose"});
    pick->insert(std::move(grasp_ik));
  }

  task.add(std::move(pick));

  return task;
}

}  // namespace mtc_server
