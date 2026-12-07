// Copyright (c) 2026 MTC_demo contributors
// SPDX-License-Identifier: BSD-3-Clause

/**
 * @file pick_task.hpp
 * @brief 封装“移动到物体抓取位姿”的 MTC 任务。
 * @details 把 07_pick_sphere 中“移动到物体”的部分（不含夹爪开合、附着、
 *          返回 home 与删除）抽成可复用的 PickTask，并通过两个回调向上层
 *          （action server）报告规划与执行进度。每次目标位置不同，因此本类
 *          按 goal 一次性使用。
 * @author 陈维桐 <qinkili@126.com>
 */

#ifndef MTC_SERVER__PICK_TASK_HPP_
#define MTC_SERVER__PICK_TASK_HPP_

#include <moveit/task_constructor/task.h>
#include <moveit/utils/moveit_error_code.h>

#include <Eigen/Geometry>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <string>

#include "mtc_server/pick_parameters.hpp"

namespace mtc = moveit::task_constructor;

namespace mtc_server {

/**
 * @brief 封装“抓取圆球 → 返回 home → 松开 → 删除”的 MTC 任务。
 * @details 职责：组装任务、初始化、规划、执行，并通过回调向上层报告规划与
 *          执行进度。每次抓取目标位置不同，因此本类按 goal 一次性使用。
 */
class PickTask {
 public:
  /// 规划阶段进度回调：参数为已找到的完整解数量。
  using SolutionFoundCallback =
      std::function<void(std::size_t solutions_found)>;
  /// 执行阶段进度回调：参数为 (当前子轨迹序号, 子轨迹总数)。
  using ExecuteProgressCallback =
      std::function<void(std::uint32_t sub_id, std::uint32_t sub_no)>;

  /**
   * @brief 构造任务并缓存 ready 姿态下夹爪 link 的全局位置。
   * @param node ROS 节点，用于读取 robot_description 等参数。
   * @param params 抓取参数（机械臂结构 + 抓取策略）。
   */
  PickTask(rclcpp::Node::SharedPtr node, const PickParameters& params);

  /**
   * @brief 向 PlanningScene 添加待抓取圆球。
   * @param x 物体 x 坐标（world，米）。
   * @param y 物体 y 坐标（world，米）。
   * @param z 物体 z 坐标（world，米）。
   * @details 物体 x 轴指向“从夹爪到物体”的方向，使初始姿态对齐夹爪朝向物体。
   */
  void setupPlanningScene(double x, double y, double z);

  /// 组装任务并初始化（loadRobotModel + init）。
  bool init();

  /**
   * @brief 规划抓取任务。
   * @return 是否至少找到一个完整解。
   * @details 注册 SolutionCallback，每当找到一个完整解就通过
   *          SolutionFoundCallback 报告当前解数量。
   */
  bool plan();

  /**
   * @brief 执行最优解。
   * @return MoveIt 错误码；SUCCESS 表示执行成功。
   * @details 自行调用 execute_task_solution action（而非 MTC 的 Task::execute），
   *          以便订阅其 feedback，通过 ExecuteProgressCallback 报告子轨迹进度。
   */
  moveit::core::MoveItErrorCode execute();

  /**
   * @brief 设置规划阶段进度回调。
   * @param cb 回调函数；参数为当前已找到的完整解数量。
   */
  void setSolutionFoundCallback(SolutionFoundCallback cb) {
    solution_found_cb_ = std::move(cb);
  }

  /**
   * @brief 设置执行阶段进度回调。
   * @param cb 回调函数；参数为 (当前子轨迹序号, 子轨迹总数)。
   */
  void setExecuteProgressCallback(ExecuteProgressCallback cb) {
    execute_progress_cb_ = std::move(cb);
  }

  /// 只读访问内部 MTC 任务（便于调试或可视化）。
  const mtc::Task& task() const { return task_; }

 private:
  /**
   * @brief 组装“抓取 → 返回 home → 松开 → 删除”任务。
   * @return 已填充各 Stage 的 MTC 任务对象。
   */
  mtc::Task createTask();

  rclcpp::Node::SharedPtr node_;   ///< 持有节点，用于加载模型与读参数。
  PickParameters params_;          ///< 抓取参数。
  mtc::Task task_;                 ///< 内部 MTC 任务。
  Eigen::Vector3d hand_position_;  ///< ready 姿态下夹爪 link 的全局位置。

  SolutionFoundCallback solution_found_cb_;      ///< 规划进度回调。
  ExecuteProgressCallback execute_progress_cb_;  ///< 执行进度回调。

  static constexpr const char* kObjectName = "object";  ///< 待抓取圆球 ID。
};

}  // namespace mtc_server

#endif  // MTC_SERVER__PICK_TASK_HPP_
