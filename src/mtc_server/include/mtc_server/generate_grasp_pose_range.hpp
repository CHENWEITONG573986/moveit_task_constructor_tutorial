// Copyright (c) 2026 MTC_demo contributors
// SPDX-License-Identifier: BSD-3-Clause

/**
 * @file generate_grasp_pose_range.hpp
 * @brief 双轴、限范围的抓取位姿生成器 GenerateGraspPoseRange。
 * @details 原生 GenerateGraspPose 只能绕单根轴整圈（0~360°）采样；本类扩展为
 *          绕物体 z(yaw) × y(pitch) 两轴、各自 ±range 内采样，中心为物体当前
 *          姿态（0°），用于在物体初始朝向附近的有限邻域内枚举抓取方向。
 * @author 陈维桐 <qinkili@126.com>
 */

#ifndef MTC_SERVER__GENERATE_GRASP_POSE_RANGE_HPP_
#define MTC_SERVER__GENERATE_GRASP_POSE_RANGE_HPP_

#include <moveit/planning_scene/planning_scene.h>
#include <moveit/task_constructor/cost_terms.h>
#include <moveit/task_constructor/stages.h>
#include <rviz_marker_tools/marker_creation.h>

#include <Eigen/Geometry>
#include <cmath>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <memory>
#include <string>

namespace mtc = moveit::task_constructor;

namespace mtc_server {

/**
 * @brief 绕物体 z(yaw) × y(pitch) 两轴、各自 ±range 内采样的抓取位姿生成器。
 * @details 原生 GenerateGraspPose 只能绕单根轴整圈（0~360°）采样；本类扩展为
 *          双轴组合、且范围可限（中心为物体当前姿态，即 0°），用于在物体初始
 *          朝向附近的有限邻域内枚举抓取方向。候选代价取复合旋转的等价旋转角
 *          （越接近初始姿态代价越低），使 ComputeIK 优先尝试中心姿态。
 */
class GenerateGraspPoseRange : public mtc::stages::GeneratePose {
 public:
  /**
   * @brief 构造并声明采样相关属性。
   * @param name Stage 名称。
   */
  explicit GenerateGraspPoseRange(
      const std::string& name = "generate grasp pose range")
      : GeneratePose(name) {
    // GeneratePose 默认用 cost::Constant(0.0)，会在 spawn 时把每个候选的
    // cost 重新算成 0。这里换成 LambdaCostTerm，让 cost 保留我们在 compute()
    // 里 setCost 设置的“复合旋转角”值。
    setCostTerm(std::make_unique<mtc::LambdaCostTerm>(
        mtc::LambdaCostTerm::SubTrajectoryShortSignature(
            [](const mtc::SubTrajectory& s) { return s.cost(); })));

    auto& p = properties();
    p.declare<std::string>("eef", "", "name of end-effector");
    p.declare<std::string>("object");
    p.declare<std::string>("pregrasp", "open", "pregrasp posture");
    p.declare<double>("z_range", M_PI / 3.0,
                      "绕物体 z 轴的半采样范围 (rad)，默认 ±60°");
    p.declare<double>("y_range", M_PI / 3.0,
                      "绕物体 y 轴的半采样范围 (rad)，默认 ±60°");
    p.declare<double>("angle_delta", M_PI / 12.0, "采样步长 (rad)，默认 15°");
  }

  /// 设置待抓取物体在规划场景中的 ID。
  void setObject(const std::string& object) { setProperty("object", object); }
  /// 设置绕物体 z 轴的半采样范围（弧度）。
  void setZRange(double range) { setProperty("z_range", range); }
  /// 设置绕物体 y 轴的半采样范围（弧度）。
  void setYRange(double range) { setProperty("y_range", range); }
  /// 设置采样步长（弧度）。
  void setAngleDelta(double delta) { setProperty("angle_delta", delta); }

  /**
   * @brief 生成候选抓取位姿并 spawn。
   * @details 对每个 (az, ay) 组合构造相对物体坐标系的旋转，写入 target_pose，
   *          附带“复合旋转角”代价与 grasp frame marker，交给下游 ComputeIK。
   */
  void compute() override {
    if (upstream_solutions_.empty()) return;
    const mtc::SolutionBase& s = *upstream_solutions_.pop();
    planning_scene::PlanningScenePtr scene = s.end()->scene()->diff();

    const auto& p = properties();
    const std::string object = p.get<std::string>("object");
    const std::string eef = p.get<std::string>("eef");
    const std::string pregrasp = p.get<std::string>("pregrasp");
    const double z_range = p.get<double>("z_range");
    const double y_range = p.get<double>("y_range");
    const double delta = p.get<double>("angle_delta");

    // 预抓取姿态：把末端组设成开爪，供下游 ComputeIK 以此为基础求关节解。
    // eef 为空（无 end_effector 的机械臂）时跳过，避免 getEndEffector("") 报错。
    if (!eef.empty()) {
      if (const auto* jmg = scene->getRobotModel()->getEndEffector(eef))
        scene->getCurrentStateNonConst().setToDefaultValues(jmg, pregrasp);
    }

    // 绕 z(yaw) × 绕 y(pitch)，各在 ±range 内步进；0° 即物体当前姿态。
    for (double az = -z_range; az <= z_range + 1e-9; az += delta) {
      for (double ay = -y_range; ay <= y_range + 1e-9; ay += delta) {
        Eigen::Isometry3d target_pose(
            Eigen::AngleAxisd(az, Eigen::Vector3d::UnitZ()) *
            Eigen::AngleAxisd(ay, Eigen::Vector3d::UnitY()));

        geometry_msgs::msg::PoseStamped target_pose_msg;
        target_pose_msg.header.frame_id = object;  // 物体坐标系内、相对初始姿态
        const Eigen::Quaterniond q(target_pose.linear());
        target_pose_msg.pose.orientation.x = q.x();
        target_pose_msg.pose.orientation.y = q.y();
        target_pose_msg.pose.orientation.z = q.z();
        target_pose_msg.pose.orientation.w = q.w();
        target_pose_msg.pose.position.x = target_pose.translation().x();
        target_pose_msg.pose.position.y = target_pose.translation().y();
        target_pose_msg.pose.position.z = target_pose.translation().z();

        mtc::InterfaceState state(scene);
        state.properties().set("target_pose", target_pose_msg);

        mtc::SubTrajectory trajectory;
        // 代价 = Rz(az)·Ry(ay) 复合旋转的等价旋转角（axis-angle 的 angle）。
        // 例如 Rz(30°)·Ry(30°) ≈ 42°，比 Rz(60°) 的 60° 更接近初始姿态，
        // 因此其代价更低——用旋转角而非 |az|+|ay| 才能正确度量真实偏离。
        trajectory.setCost(Eigen::AngleAxisd(target_pose.linear()).angle());
        trajectory.setComment("yaw=" + std::to_string(az) +
                              " pitch=" + std::to_string(ay));
        // 为每个候选在 RViz 里画一个坐标轴（grasp frame），便于在
        // Motion Planning Tasks 面板点选查看每个采样姿态。
        rviz_marker_tools::appendFrame(trajectory.markers(), target_pose_msg,
                                       0.1, "grasp frame");
        spawn(std::move(state), std::move(trajectory));
      }
    }
  }
};

}  // namespace mtc_server

#endif  // MTC_SERVER__GENERATE_GRASP_POSE_RANGE_HPP_
