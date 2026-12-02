// Copyright (c) 2026 MTC_demo contributors
// SPDX-License-Identifier: BSD-3-Clause

/**
 * @file 03_pick.cpp
 * @brief 第 04 章抓取任务：接近 → 抓取 IK → 闭合夹爪 → 附着 → 抬起。
 * @details 依据 MoveIt Humble 官方 pick/place 教程的 pick 部分改写，演示
 *          SerialContainer、Connect、GenerateGraspPose + ComputeIK、
 *          ModifyPlanningScene（允许碰撞 / attach）与 MoveRelative（抬起）。
 */

#include <moveit/planning_scene_interface/planning_scene_interface.h>
#include <moveit/task_constructor/solvers.h>
#include <moveit/task_constructor/stages.h>
#include <moveit/task_constructor/task.h>

#include <Eigen/Geometry>
#include <cmath>
#include <cstddef>
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <string>
#include <thread>

namespace mtc = moveit::task_constructor;
static const rclcpp::Logger LOGGER = rclcpp::get_logger("mtc_03_pick");

/**
 * @brief 抓取任务节点。
 * @details 组装并规划“接近 → 抓取 IK → 闭合夹爪 → 附着 → 抬起”的完整抓取
 *          序列，并按需执行最优解。
 */
class PickTaskNode {
 public:
  /**
   * @brief 构造节点并读取演示参数。
   * @param options ROS 节点选项，允许自动声明来自 launch 的参数。
   */
  explicit PickTaskNode(const rclcpp::NodeOptions& options)
      : node_(std::make_shared<rclcpp::Node>("mtc_03_pick", options)) {
    node_->get_parameter_or("execute", execute_, false);
    int max_solutions = 5;
    node_->get_parameter_or("max_solutions", max_solutions, 5);
    max_solutions_ =
        max_solutions > 0 ? static_cast<std::size_t>(max_solutions) : 0;
    node_->get_parameter_or("object_x", object_x_, 0.5);
    node_->get_parameter_or("object_y", object_y_, -0.25);
  }

  /**
   * @brief 返回节点基接口，供外部 Executor 挂载并 spin。
   * @return NodeBaseInterface 的共享指针。
   */
  rclcpp::node_interfaces::NodeBaseInterface::SharedPtr getNodeBaseInterface() {
    return node_->get_node_base_interface();
  }

  /**
   * @brief 向 PlanningScene 添加待抓取圆柱物体。
   * @details 必须在创建/初始化 Task 之前调用，GenerateGraspPose 依赖该物体。
   */
  void setupPlanningScene() {
    moveit_msgs::msg::CollisionObject object;
    object.id = kObjectName;
    object.header.frame_id = "world";
    object.operation = moveit_msgs::msg::CollisionObject::ADD;
    object.primitives.resize(1);
    object.primitives[0].type = shape_msgs::msg::SolidPrimitive::CYLINDER;
    object.primitives[0].dimensions = {0.1, 0.02};  // {高度, 半径}
    object.pose.position.x = object_x_;
    object.pose.position.y = object_y_;
    object.pose.orientation.w = 1.0;

    moveit::planning_interface::PlanningSceneInterface planning_scene_interface;
    if (!planning_scene_interface.applyCollisionObject(object)) {
      RCLCPP_WARN(LOGGER, "无法添加抓取物体，请确认 move_group 已运行");
    }
  }

  /**
   * @brief 组装任务并执行 init → plan → publishSolution → execute 流程。
   */
  void doTask() {
    task_ = createTask();
    try {
      task_.init();
    } catch (const mtc::InitStageException& exception) {
      RCLCPP_ERROR_STREAM(LOGGER, "MTC 初始化失败：\n" << exception);
      return;
    }

    if (!task_.plan(max_solutions_)) {
      RCLCPP_ERROR(LOGGER,
                   "抓取规划失败：重点检查 Connect、ComputeIK 和 lift object");
      return;
    }

    RCLCPP_INFO(LOGGER, "抓取规划成功，共 %zu 个完整解",
                task_.solutions().size());
    task_.introspection().publishSolution(*task_.solutions().front());

    if (!execute_) {
      RCLCPP_INFO(LOGGER, "execute=false：仅规划，不执行");
      return;
    }

    const auto result = task_.execute(*task_.solutions().front());
    if (result.val == moveit_msgs::msg::MoveItErrorCodes::SUCCESS)
      RCLCPP_INFO(LOGGER, "抓取执行完成");
    else
      RCLCPP_ERROR(LOGGER, "抓取执行失败，MoveItErrorCode=%d", result.val);
  }

 private:
  static constexpr const char* kObjectName = "object";     ///< 待抓取物体 ID。
  static constexpr const char* kArmGroup = "panda_arm";    ///< 机械臂规划组。
  static constexpr const char* kHandGroup = "hand";        ///< 夹爪规划组。
  static constexpr const char* kHandFrame = "panda_hand";  ///< IK 目标 Link。

  /**
   * @brief 组装抓取任务。
   * @return 已填充 Stage 的 Task 对象。
   */
  mtc::Task createTask() {
    mtc::Task task;
    task.stages()->setName("03 | pick object");
    task.loadRobotModel(node_);

    // 在 Task 根节点设置公共属性。子 Stage 可通过 configureInitFrom(PARENT)
    // 继承， 避免在每个 Stage 重复写 group/eef/ik_frame，也减少配置不一致。
    task.setProperty("group", kArmGroup);
    task.setProperty("eef", kHandGroup);
    task.setProperty("ik_frame", kHandFrame);

    // 三种规划器分工不同：
    auto pipeline = std::make_shared<mtc::solvers::PipelinePlanner>(
        node_);  // OMPL 自由空间避障。
    auto interpolation = std::make_shared<
        mtc::solvers::JointInterpolationPlanner>();  // 夹爪关节插值。
    auto cartesian = std::make_shared<
        mtc::solvers::CartesianPath>();  // 接近/抬起的直线运动。
    cartesian->setStepSize(0.01);
    cartesian->setJumpThreshold(1.5);
    cartesian->setMaxVelocityScalingFactor(0.2);
    cartesian->setMaxAccelerationScalingFactor(0.2);

    // 保存非拥有指针供 GenerateGraspPose 监控。所有权在 std::move 后转给 Task，
    // 但 Stage 对象仍由 Task 持有，因此 Task 生命周期内该指针有效。
    auto current_state =
        std::make_unique<mtc::stages::CurrentState>("01 current state");
    mtc::Stage* current_state_ptr = current_state.get();
    task.add(std::move(current_state));

    auto open_hand =
        std::make_unique<mtc::stages::MoveTo>("02 open hand", interpolation);
    open_hand->setGroup(kHandGroup);
    open_hand->setGoal("open");
    task.add(std::move(open_hand));

    // CurrentState 和 GenerateGraspPose 都是 Generator，不能直接把两个
    // Generator 串起来。 Connect 接收两侧状态，用 OMPL
    // 规划当前手臂到某个预抓取状态之间的自由运动。
    auto move_to_pick = std::make_unique<mtc::stages::Connect>(
        "03 move to pick",
        mtc::stages::Connect::GroupPlannerVector{{kArmGroup, pipeline}});
    move_to_pick->setTimeout(5.0);
    move_to_pick->properties().configureInitFrom(mtc::Stage::PARENT);
    task.add(std::move(move_to_pick));

    // 把抓取相关 Stage 放入 SerialContainer。RViz 中它们会形成清晰的一层，
    // 容器只把端到端成功的抓取序列作为自己的解向外提供。
    auto pick = std::make_unique<mtc::SerialContainer>("04 pick sequence");
    task.properties().exposeTo(pick->properties(),
                               {"eef", "group", "ik_frame"});
    pick->properties().configureInitFrom(mtc::Stage::PARENT,
                                         {"eef", "group", "ik_frame"});

    {
      auto approach = std::make_unique<mtc::stages::MoveRelative>(
          "04.1 approach object", cartesian);
      approach->properties().configureInitFrom(mtc::Stage::PARENT, {"group"});
      approach->properties().set("link", kHandFrame);
      approach->properties().set("marker_ns", "approach_object");
      // 允许 10~15 cm 的相对直线运动，由求解器在区间内选择可连接的状态。
      approach->setMinMaxDistance(0.10, 0.15);

      geometry_msgs::msg::Vector3Stamped direction;
      direction.header.frame_id = kHandFrame;
      direction.vector.z = 1.0;  // Panda 夹爪的局部 +z 是指尖前进方向。
      approach->setDirection(direction);
      pick->insert(std::move(approach));
    }

    {
      // GenerateGraspPose 围绕物体 z
      // 轴采样候选抓取朝向；它只生成位姿，不直接求关节角。
      auto generate_grasp = std::make_unique<mtc::stages::GenerateGraspPose>(
          "04.2 generate grasp pose");
      generate_grasp->properties().configureInitFrom(mtc::Stage::PARENT);
      generate_grasp->properties().set("marker_ns", "grasp_pose");
      generate_grasp->setPreGraspPose("open");
      generate_grasp->setObject(kObjectName);
      generate_grasp->setAngleDelta(
          M_PI / 12.0);  // 每次旋转 15°，共采样一圈候选朝向。
      // 从 CurrentState 的解中读取 object
      // 的位姿和形状，这就是“监控”而非普通父子连接。
      generate_grasp->setMonitoredStage(current_state_ptr);

      // 定义物体坐标系到夹爪 IK 坐标系的固定变换。
      // Identity() 先初始化平移和旋转，避免 Eigen Transform
      // 默认构造留下未初始化分量。
      Eigen::Isometry3d grasp_frame_transform = Eigen::Isometry3d::Identity();
      const Eigen::Quaterniond orientation =
          Eigen::AngleAxisd(M_PI / 2.0, Eigen::Vector3d::UnitX()) *
          Eigen::AngleAxisd(M_PI / 2.0, Eigen::Vector3d::UnitY()) *
          Eigen::AngleAxisd(M_PI / 2.0, Eigen::Vector3d::UnitZ());
      grasp_frame_transform.linear() = orientation.toRotationMatrix();
      grasp_frame_transform.translation().z() = 0.10;

      // ComputeIK 是 Wrapper：包装 GenerateGraspPose，把每个 target_pose
      // 转成关节空间解。
      auto grasp_ik = std::make_unique<mtc::stages::ComputeIK>(
          "04.3 grasp pose IK", std::move(generate_grasp));
      grasp_ik->setMaxIKSolutions(8);
      grasp_ik->setMinSolutionDistance(
          1.0);  // 丢弃过于相似的 IK 解，保留真正有差异的候选。
      grasp_ik->setIKFrame(grasp_frame_transform, kHandFrame);
      grasp_ik->properties().configureInitFrom(mtc::Stage::PARENT,
                                               {"eef", "group"});
      // target_pose 来自被包装 Stage 的 Interface，而不是父容器，所以这里用
      // INTERFACE。
      grasp_ik->properties().configureInitFrom(mtc::Stage::INTERFACE,
                                               {"target_pose"});
      pick->insert(std::move(grasp_ik));
    }

    {
      // 闭合夹爪时手指与物体接触是预期行为，因此仅在抓取阶段允许二者碰撞。
      // 这不是全局关闭碰撞检测，而是修改当前解对应 PlanningScene 的 ACM。
      auto allow_collision = std::make_unique<mtc::stages::ModifyPlanningScene>(
          "04.4 allow hand-object collision");
      allow_collision->allowCollisions(
          kObjectName,
          task.getRobotModel()
              ->getJointModelGroup(kHandGroup)
              ->getLinkModelNamesWithCollisionGeometry(),
          true);
      pick->insert(std::move(allow_collision));
    }

    {
      auto close_hand = std::make_unique<mtc::stages::MoveTo>("04.5 close hand",
                                                              interpolation);
      close_hand->setGroup(kHandGroup);
      close_hand->setGoal("close");
      pick->insert(std::move(close_hand));
    }

    {
      // attach 后物体随 panda_hand 一起运动；后续碰撞检查使用 attached body
      // 表示。 注意：只在 Stage 中调用 attachObject 不会立刻修改 move_group
      // 的真实场景， 它修改的是该候选解携带的
      // PlanningScene；执行整个解时场景变化才会应用。
      auto attach = std::make_unique<mtc::stages::ModifyPlanningScene>(
          "04.6 attach object");
      attach->attachObject(kObjectName, kHandFrame);
      pick->insert(std::move(attach));
    }

    {
      auto lift = std::make_unique<mtc::stages::MoveRelative>(
          "04.7 lift object", cartesian);
      lift->properties().configureInitFrom(mtc::Stage::PARENT, {"group"});
      lift->properties().set("marker_ns", "lift_object");
      lift->setMinMaxDistance(0.10, 0.20);
      lift->setIKFrame(kHandFrame);

      geometry_msgs::msg::Vector3Stamped direction;
      direction.header.frame_id = "world";
      direction.vector.z =
          1.0;  // 与 approach 不同：抬起始终沿世界上方，而不是夹爪局部上方。
      lift->setDirection(direction);
      pick->insert(std::move(lift));
    }

    task.add(std::move(pick));
    return task;
  }

  rclcpp::Node::SharedPtr node_;
  mtc::Task task_;
  bool execute_{false};
  std::size_t max_solutions_{5};
  double object_x_{0.5};
  double object_y_{-0.25};
};

/**
 * @brief 程序入口：初始化节点、启动 Executor 线程并运行抓取演示。
 * @param argc 参数个数。
 * @param argv 参数列表。
 * @return 进程退出码。
 */
int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::NodeOptions options;
  options.automatically_declare_parameters_from_overrides(true);
  auto demo = std::make_shared<PickTaskNode>(options);

  rclcpp::executors::MultiThreadedExecutor executor;
  std::thread spin_thread([&executor, &demo]() {
    executor.add_node(demo->getNodeBaseInterface());
    executor.spin();
    executor.remove_node(demo->getNodeBaseInterface());
  });

  demo->setupPlanningScene();
  demo->doTask();
  RCLCPP_INFO(LOGGER, "进程保持运行供 RViz 检查，按 Ctrl+C 退出");
  spin_thread.join();
  rclcpp::shutdown();
  return 0;
}
