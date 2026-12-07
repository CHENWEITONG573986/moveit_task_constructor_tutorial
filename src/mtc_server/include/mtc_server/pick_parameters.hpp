// Copyright (c) 2026 MTC_demo contributors
// SPDX-License-Identifier: BSD-3-Clause

/**
 * @file pick_parameters.hpp
 * @brief pick action 服务端的参数结构体与加载函数。
 * @details 把 07_pick_sphere 中硬编码的机械臂结构（group / frame / 命名姿态）
 *          与抓取策略（采样范围、偏移、IK、规划器等）集中成 PickParameters，
 *          并从 ROS 参数（config/pick_server.yaml）加载，从而无需改代码即可
 *          适配不同机械臂。
 * @author 陈维桐 <qinkili@126.com>
 */

#ifndef MTC_SERVER__PICK_PARAMETERS_HPP_
#define MTC_SERVER__PICK_PARAMETERS_HPP_

#include <rclcpp/rclcpp.hpp>
#include <string>
#include <vector>

namespace mtc_server {

/**
 * @brief pick action 服务端使用的全部可配置参数。
 * @details 字段与 config/pick_server.yaml 一一对应；默认值即 Panda 的配置，
 *          适配其他机械臂时只需在 yaml 里覆盖 group/frame/命名姿态即可。
 */
struct PickParameters {
  // ---- 机械臂结构（适配不同机械臂的关键）----
  std::string arm_group{"panda_arm"};  ///< 机械臂规划组。
  std::string eef_name{"hand"};        ///< 末端执行器名（用于 IK 与预抓取）。
  std::string hand_group{
      "hand"};  ///< Connect 一并规划的夹爪组（不走 MoveIt 时置空）。
  std::string hand_frame{"panda_hand"};  ///< IK 目标 / 夹爪 link。
  std::string object_frame{
      "world"};  ///< 物体坐标 frame（无 virtual_joint 时用根 link）。
  std::string home_pose{"ready"};  ///< 参考姿态：算夹爪初始位置（物体朝向）。
  std::string open_pose{"open"};   ///< 抓取 IK 计算时夹爪预姿态（张开）。

  // ---- 起始检测位姿（可选）----
  std::vector<double>
      detect_pose_deg;  ///< 机械臂关节角（度），顺序同 arm_group。

  // ---- 物体 ----
  double object_radius{0.035};  ///< 圆球半径（米）。
  bool object_point_to_gripper{
      true};  ///< 物体 x 轴是否指向夹爪（否则单位姿态）。

  // ---- 抓取朝向采样（绕物体 z/y 双轴、限范围）----
  double grasp_z_range_deg{60.0};      ///< 绕 z 半范围（度）。
  double grasp_y_range_deg{60.0};      ///< 绕 y 半范围（度）。
  double grasp_angle_delta_deg{15.0};  ///< 采样步长（度）。

  // ---- 抓取位姿与接近 ----
  double grasp_frame_roll_deg{90.0};   ///< object 系到 IK 系绕 x 旋转（度）。
  double grasp_frame_pitch_deg{90.0};  ///< 绕 y 旋转（度）。
  double grasp_frame_yaw_deg{90.0};    ///< 绕 z 旋转（度）。
  double grasp_frame_offset{0.10};     ///< object 系到 IK 系沿 z 的偏移（米）。
  double approach_min_dist{0.10};      ///< 接近阶段最小直线距离（米）。
  double approach_max_dist{0.15};      ///< 接近阶段最大直线距离（米）。

  // ---- IK 求解 ----
  int max_ik_solutions{8};            ///< 每个位姿最多保留的 IK 解。
  double min_solution_distance{1.0};  ///< 丢弃过于相似的 IK 解的距离阈值。

  // ---- 规划 ----
  double planning_timeout{5.0};           ///< 单次规划超时（秒）。
  int max_solutions{5};                   ///< 最多保留的完整解数量。
  double cartesian_step_size{0.01};       ///< 笛卡尔插值步长（米）。
  double cartesian_jump_threshold{1.5};   ///< 笛卡尔允许的最大关节跳变。
  double cartesian_max_vel_scaling{0.2};  ///< 笛卡尔最大速度缩放。
  double cartesian_max_acc_scaling{0.2};  ///< 笛卡尔最大加速度缩放。

  // ---- action ----
  std::string action_name{"pick"};  ///< action server 名称。
};

/**
 * @brief 从节点参数加载抓取参数（覆盖默认值）。
 * @param node 已声明这些参数的 ROS 节点。
 * @return 填充后的参数结构体。
 * @details 只读不写参数，因此节点需要预先声明（或通过 launch 的 yaml 自动
 *          声明）这些参数。
 */
inline PickParameters loadPickParameters(const rclcpp::Node::SharedPtr& node) {
  PickParameters p;
  node->get_parameter_or("arm_group_name", p.arm_group, p.arm_group);
  node->get_parameter_or("eef_name", p.eef_name, p.eef_name);
  node->get_parameter_or("hand_group_name", p.hand_group, p.hand_group);
  node->get_parameter_or("hand_frame_name", p.hand_frame, p.hand_frame);
  node->get_parameter_or("object_frame", p.object_frame, p.object_frame);
  node->get_parameter_or("detect_pose_deg", p.detect_pose_deg,
                         p.detect_pose_deg);
  node->get_parameter_or("home_pose", p.home_pose, p.home_pose);
  node->get_parameter_or("open_pose", p.open_pose, p.open_pose);

  node->get_parameter_or("object_radius", p.object_radius, p.object_radius);
  node->get_parameter_or("object_point_to_gripper", p.object_point_to_gripper,
                         p.object_point_to_gripper);

  node->get_parameter_or("grasp_z_range_deg", p.grasp_z_range_deg,
                         p.grasp_z_range_deg);
  node->get_parameter_or("grasp_y_range_deg", p.grasp_y_range_deg,
                         p.grasp_y_range_deg);
  node->get_parameter_or("grasp_angle_delta_deg", p.grasp_angle_delta_deg,
                         p.grasp_angle_delta_deg);

  node->get_parameter_or("grasp_frame_roll_deg", p.grasp_frame_roll_deg,
                         p.grasp_frame_roll_deg);
  node->get_parameter_or("grasp_frame_pitch_deg", p.grasp_frame_pitch_deg,
                         p.grasp_frame_pitch_deg);
  node->get_parameter_or("grasp_frame_yaw_deg", p.grasp_frame_yaw_deg,
                         p.grasp_frame_yaw_deg);
  node->get_parameter_or("grasp_frame_offset", p.grasp_frame_offset,
                         p.grasp_frame_offset);
  node->get_parameter_or("approach_min_dist", p.approach_min_dist,
                         p.approach_min_dist);
  node->get_parameter_or("approach_max_dist", p.approach_max_dist,
                         p.approach_max_dist);

  node->get_parameter_or("max_ik_solutions", p.max_ik_solutions,
                         p.max_ik_solutions);
  node->get_parameter_or("min_solution_distance", p.min_solution_distance,
                         p.min_solution_distance);

  node->get_parameter_or("planning_timeout", p.planning_timeout,
                         p.planning_timeout);
  node->get_parameter_or("max_solutions", p.max_solutions, p.max_solutions);
  node->get_parameter_or("cartesian_step_size", p.cartesian_step_size,
                         p.cartesian_step_size);
  node->get_parameter_or("cartesian_jump_threshold", p.cartesian_jump_threshold,
                         p.cartesian_jump_threshold);
  node->get_parameter_or("cartesian_max_vel_scaling",
                         p.cartesian_max_vel_scaling,
                         p.cartesian_max_vel_scaling);
  node->get_parameter_or("cartesian_max_acc_scaling",
                         p.cartesian_max_acc_scaling,
                         p.cartesian_max_acc_scaling);

  node->get_parameter_or("action_name", p.action_name, p.action_name);
  return p;
}

}  // namespace mtc_server

#endif  // MTC_SERVER__PICK_PARAMETERS_HPP_
