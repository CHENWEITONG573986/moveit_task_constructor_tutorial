// Copyright (c) 2026 MTC_demo contributors
// SPDX-License-Identifier: BSD-3-Clause

/**
 * @file 01_minimal.cpp
 * @brief 第 02 章最小 MTC 任务：CurrentState → 打开夹爪 → 手臂移动到 ready。
 * @details 教学系列的第一个可运行示例。演示 Task、Stage（CurrentState / MoveTo）
 *          与 Solver（JointInterpolationPlanner / PipelinePlanner）的基本用法，
 *          以及 init / plan / publishSolution / execute 的标准调用顺序。
 */

#include <moveit/planning_scene_interface/planning_scene_interface.h>
#include <moveit/task_constructor/solvers.h>
#include <moveit/task_constructor/stages.h>
#include <moveit/task_constructor/task.h>

#include <cstddef>
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <thread>

namespace mtc = moveit::task_constructor;
static const rclcpp::Logger LOGGER = rclcpp::get_logger("mtc_01_minimal");

/**
 * @brief 最小 MTC 任务节点。
 * @details 负责从 ROS 参数读取配置、向 PlanningScene 添加圆柱物体、组装并规划
 *          任务，并按需执行代价最低的完整解。
 */
class MinimalTaskNode {
 public:
  /**
   * @brief 构造节点并读取演示所需参数。
   * @param options ROS 节点选项，允许自动声明来自 launch 的参数。
   */
  explicit MinimalTaskNode(const rclcpp::NodeOptions& options)
      : node_(std::make_shared<rclcpp::Node>("mtc_01_minimal", options)) {
    // MoveItConfigsBuilder 会传入大量 robot_description、OMPL 等参数。
    // NodeOptions 已允许自动声明这些参数；get_parameter_or 同时兼容：
    // 1. ros2 launch 已传入参数；2. ros2 run 未传入参数而使用默认值。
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
   * @brief 向 move_group 维护的 PlanningScene 添加一个圆柱碰撞物体。
   * @details 必须在创建/初始化 Task 之前调用，CurrentState 才能捕获到该物体。
   */
  void setupPlanningScene() {
    // PlanningSceneInterface 把物体发送给 move_group 维护的规划场景。
    // CurrentState 稍后读取规划场景，因此必须先添加物体，再初始化和规划 Task。
    moveit_msgs::msg::CollisionObject object;
    object.id = "object";
    object.header.frame_id = "world";
    object.operation = moveit_msgs::msg::CollisionObject::ADD;

    object.primitives.resize(1);
    object.primitives[0].type = shape_msgs::msg::SolidPrimitive::CYLINDER;
    // SolidPrimitive 的 CYLINDER 维度顺序固定为：{高度, 半径}，单位均为米。
    object.primitives[0].dimensions = {0.1, 0.02};

    // primitive pose 是圆柱中心的位姿。w=1 表示无旋转的单位四元数。
    object.pose.position.x = object_x_;
    object.pose.position.y = object_y_;
    object.pose.position.z = 0.0;
    object.pose.orientation.w = 1.0;

    moveit::planning_interface::PlanningSceneInterface planning_scene_interface;
    if (!planning_scene_interface.applyCollisionObject(object)) {
      RCLCPP_WARN(LOGGER, "添加圆柱物体失败，请检查 move_group 是否已启动");
    } else {
      RCLCPP_INFO(LOGGER, "已添加物体 object: x=%.3f, y=%.3f", object_x_,
                  object_y_);
    }
  }

  /**
   * @brief 组装任务并执行 init → plan → publishSolution → execute 流程。
   * @details 仅当 execute 参数为 true 时才驱动机械臂；否则只规划并保持节点存活，
   *          供 RViz 检查解。
   */
  void doTask() {
    task_ = createTask();

    try {
      // init() 会检查 Stage 的连接关系、必填属性和机器人模型。
      // 配置错误通常在这里以 InitStageException 暴露，而不是等到执行时才暴露。
      task_.init();
    } catch (const mtc::InitStageException& exception) {
      RCLCPP_ERROR_STREAM(LOGGER, "MTC 初始化失败：\n" << exception);
      return;
    }

    // plan(N) 最多寻找 N 个完整成功解；0 表示不以解数量作为停止条件。
    // 返回值只表示是否至少找到一个完整解，不代表每个 Stage 都成功。
    if (!task_.plan(max_solutions_)) {
      RCLCPP_ERROR(LOGGER, "任务规划失败：请在 RViz 中查看各 Stage 的失败原因");
      return;
    }

    RCLCPP_INFO(LOGGER, "规划成功，共保留 %zu 个完整解",
                task_.solutions().size());
    // 明确告诉使用者这个任务会做什么，避免误以为“机械臂没动”。
    RCLCPP_INFO(LOGGER,
                "本任务包含两个动作：夹爪打开 + 机械臂移动到 ready 姿态");
    // solutions() 按代价排序，front() 是当前最优解；发布它供 RViz 回放。
    task_.introspection().publishSolution(*task_.solutions().front());

    if (!execute_) {
      RCLCPP_INFO(LOGGER,
                  "execute=false：仅规划，不执行。进程保持运行供 RViz 检查");
      return;
    }

    // execute() 通过 move_group 的 ExecuteTaskSolutionCapability 执行整个 MTC
    // 解。
    const auto result = task_.execute(*task_.solutions().front());
    if (result.val != moveit_msgs::msg::MoveItErrorCodes::SUCCESS) {
      RCLCPP_ERROR(LOGGER, "任务执行失败，MoveItErrorCode=%d", result.val);
    } else {
      RCLCPP_INFO(LOGGER, "任务执行完成");
    }
  }

 private:
  /**
   * @brief 组装最小 MTC 任务。
   * @return 已填充 Stage 的 Task 对象（值语义，可安全返回）。
   */
  mtc::Task createTask() {
    mtc::Task task;
    task.stages()->setName("01 | minimal task");
    // 从节点参数加载 URDF、SRDF、运动学配置，构造 RobotModel。
    task.loadRobotModel(node_);

    const std::string hand_group = "hand";
    const std::string arm_group = "panda_arm";

    auto current_state =
        std::make_unique<mtc::stages::CurrentState>("01 current state");
    // CurrentState 是 Generator：获取当前机器人状态和规划场景，并向后续 Stage
    // 输出。
    task.add(std::move(current_state));

    // 两种规划器分工不同：
    // -
    // JointInterpolationPlanner：在关节空间插值，适合夹爪这类简单、短距离运动。
    // - PipelinePlanner（默认
    // OMPL）：机械臂的自由空间避障规划，能生成明显的手臂轨迹。
    auto joint_interpolation =
        std::make_shared<mtc::solvers::JointInterpolationPlanner>();
    auto pipeline = std::make_shared<mtc::solvers::PipelinePlanner>(node_);

    auto open_hand = std::make_unique<mtc::stages::MoveTo>("02 open hand",
                                                           joint_interpolation);
    open_hand->setGroup(hand_group);
    // "open" 是 Panda SRDF 中 hand
    // 规划组的命名状态，不是代码里临时计算的关节值。
    open_hand->setGoal("open");
    task.add(std::move(open_hand));

    // 让机械臂移动到 SRDF 的 "ready" 命名状态。这一步会让手臂 7
    // 个关节明显运动， 是 01_minimal
    // 里“看得见”的部分（夹爪开合动作很小，很容易忽略）。
    auto move_arm =
        std::make_unique<mtc::stages::MoveTo>("03 move arm to ready", pipeline);
    move_arm->setGroup(arm_group);
    move_arm->setGoal("ready");
    task.add(std::move(move_arm));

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
 * @brief 程序入口：初始化节点、启动 Executor 线程并运行演示。
 * @param argc 参数个数。
 * @param argv 参数列表。
 * @return 进程退出码。
 */
int main(int argc, char** argv) {
  rclcpp::init(argc, argv);

  rclcpp::NodeOptions options;
  options.automatically_declare_parameters_from_overrides(true);
  auto demo = std::make_shared<MinimalTaskNode>(options);

  // MoveIt 的 current-state、planning-scene 和执行接口都依赖 ROS 回调。
  // 如果主线程只顾 plan() 而没有 Executor，CurrentState
  // 等接口可能一直等不到响应。
  rclcpp::executors::MultiThreadedExecutor executor;
  std::thread spin_thread([&executor, &demo]() {
    executor.add_node(demo->getNodeBaseInterface());
    executor.spin();
    executor.remove_node(demo->getNodeBaseInterface());
  });

  demo->setupPlanningScene();
  demo->doTask();

  // 不在规划结束后立刻退出：MTC introspection 需要节点存活，RViz
  // 才能反复查看解。
  RCLCPP_INFO(LOGGER, "按 Ctrl+C 结束本 Demo；bringup 终端可以继续保留");
  spin_thread.join();
  rclcpp::shutdown();
  return 0;
}
