// Copyright (c) 2026 MTC_demo contributors
// SPDX-License-Identifier: BSD-3-Clause

/**
 * @file 04_pick_place.cpp
 * @brief 第 05 章完整抓取与放置任务。
 * @details 在 03_pick 基础上增加 move to place、GeneratePlacePose + ComputeIK、
 *          释放、碰撞恢复、detach、后退与回 home。主要 Stage 结构依据
 *          MoveIt Humble 官方 pick/place 教程。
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
#include <thread>

namespace mtc = moveit::task_constructor;
static const rclcpp::Logger LOGGER = rclcpp::get_logger("mtc_04_pick_place");

/**
 * @brief 完整抓取与放置任务节点。
 * @details 组装并规划“抓取 → 搬运 → 放置 → 回 home”的完整任务，并按需执行
 *          最优解。
 */
class PickPlaceTaskNode {
 public:
  /**
   * @brief 构造节点并读取演示参数。
   * @param options ROS 节点选项，允许自动声明来自 launch 的参数。
   */
  explicit PickPlaceTaskNode(const rclcpp::NodeOptions& options)
      : node_(std::make_shared<rclcpp::Node>("mtc_04_pick_place", options)) {
    node_->get_parameter_or("execute", execute_, false);
    int max_solutions = 5;
    node_->get_parameter_or("max_solutions", max_solutions, 5);
    max_solutions_ =
        max_solutions > 0 ? static_cast<std::size_t>(max_solutions) : 0;
    node_->get_parameter_or("object_x", object_x_, 0.5);
    node_->get_parameter_or("object_y", object_y_, -0.25);
    node_->get_parameter_or("place_y", place_y_, 0.5);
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
   * @details 必须在创建/初始化 Task 之前调用，抓取与放置生成器依赖该物体。
   */
  void setupPlanningScene() {
    // 初始场景只有一个圆柱，与官方教程一致。实际项目通常还会有桌面、相机障碍物等。
    moveit_msgs::msg::CollisionObject object;
    object.id = kObjectName;
    object.header.frame_id = "world";
    object.operation = moveit_msgs::msg::CollisionObject::ADD;
    object.primitives.resize(1);
    object.primitives[0].type = shape_msgs::msg::SolidPrimitive::CYLINDER;
    object.primitives[0].dimensions = {0.1, 0.02};  // 高 10 cm、半径 2 cm。
    object.pose.position.x = object_x_;
    object.pose.position.y = object_y_;
    object.pose.orientation.w = 1.0;

    moveit::planning_interface::PlanningSceneInterface planning_scene_interface;
    if (!planning_scene_interface.applyCollisionObject(object))
      RCLCPP_WARN(LOGGER,
                  "添加物体失败，请检查 move_group / planning scene service");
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

    // 一次 plan() 会同时搜索抓取朝向、IK、自由空间路径和放置解，
    // 而不是依次独立执行每个 Stage。任一段不可行都会促使 MTC 尝试其他候选。
    if (!task_.plan(max_solutions_)) {
      RCLCPP_ERROR(LOGGER,
                   "完整任务规划失败：在 RViz 中从最早失败的 Stage 开始排查");
      return;
    }

    RCLCPP_INFO(LOGGER, "完整任务规划成功，共 %zu 个解",
                task_.solutions().size());
    task_.introspection().publishSolution(*task_.solutions().front());

    if (!execute_) {
      RCLCPP_INFO(LOGGER, "execute=false：仅规划，不执行");
      return;
    }

    const auto result = task_.execute(*task_.solutions().front());
    if (result.val == moveit_msgs::msg::MoveItErrorCodes::SUCCESS)
      RCLCPP_INFO(LOGGER, "抓取放置执行完成");
    else
      RCLCPP_ERROR(LOGGER, "执行失败，MoveItErrorCode=%d", result.val);
  }

 private:
  static constexpr const char* kObjectName = "object";     ///< 待抓取物体 ID。
  static constexpr const char* kArmGroup = "panda_arm";    ///< 机械臂规划组。
  static constexpr const char* kHandGroup = "hand";        ///< 夹爪规划组。
  static constexpr const char* kHandFrame = "panda_hand";  ///< IK 目标 Link。

  /**
   * @brief 组装完整抓取与放置任务。
   * @return 已填充 Stage 的 Task 对象。
   */
  mtc::Task createTask() {
    mtc::Task task;
    task.stages()->setName("04 | complete pick and place");
    task.loadRobotModel(node_);

    task.setProperty("group", kArmGroup);  // 机械臂规划组。
    task.setProperty("eef", kHandGroup);   // 末端执行器规划组。
    task.setProperty("ik_frame",
                     kHandFrame);  // 默认 IK 目标对应的机器人 Link。

    auto pipeline = std::make_shared<mtc::solvers::PipelinePlanner>(node_);
    auto interpolation =
        std::make_shared<mtc::solvers::JointInterpolationPlanner>();
    auto cartesian = std::make_shared<mtc::solvers::CartesianPath>();
    cartesian->setStepSize(0.01);
    cartesian->setJumpThreshold(1.5);
    cartesian->setMaxVelocityScalingFactor(0.2);
    cartesian->setMaxAccelerationScalingFactor(0.2);

    // 两个跨 Stage 使用的非拥有指针：
    // current_state_ptr 提供物体初始信息；attach_object_stage
    // 提供物体附着关系。
    auto current_state =
        std::make_unique<mtc::stages::CurrentState>("01 current state");
    mtc::Stage* current_state_ptr = current_state.get();
    task.add(std::move(current_state));
    mtc::Stage* attach_object_stage = nullptr;

    auto open_hand =
        std::make_unique<mtc::stages::MoveTo>("02 open hand", interpolation);
    open_hand->setGroup(kHandGroup);
    open_hand->setGoal("open");
    task.add(std::move(open_hand));

    auto move_to_pick = std::make_unique<mtc::stages::Connect>(
        "03 move to pick",
        mtc::stages::Connect::GroupPlannerVector{{kArmGroup, pipeline}});
    move_to_pick->setTimeout(5.0);
    move_to_pick->properties().configureInitFrom(mtc::Stage::PARENT);
    task.add(std::move(move_to_pick));

    // ------------------------------ PICK ------------------------------
    auto pick = std::make_unique<mtc::SerialContainer>("04 pick object");
    task.properties().exposeTo(pick->properties(),
                               {"eef", "group", "ik_frame"});
    pick->properties().configureInitFrom(mtc::Stage::PARENT,
                                         {"eef", "group", "ik_frame"});

    {
      auto approach = std::make_unique<mtc::stages::MoveRelative>(
          "04.1 approach object", cartesian);
      approach->properties().set("marker_ns", "approach_object");
      approach->properties().set("link", kHandFrame);
      approach->properties().configureInitFrom(mtc::Stage::PARENT, {"group"});
      approach->setMinMaxDistance(0.10, 0.15);
      geometry_msgs::msg::Vector3Stamped direction;
      direction.header.frame_id = kHandFrame;
      direction.vector.z = 1.0;
      approach->setDirection(direction);
      pick->insert(std::move(approach));
    }

    {
      auto generate_grasp = std::make_unique<mtc::stages::GenerateGraspPose>(
          "04.2 generate grasp pose");
      generate_grasp->properties().configureInitFrom(mtc::Stage::PARENT);
      generate_grasp->properties().set("marker_ns", "grasp_pose");
      generate_grasp->setPreGraspPose("open");
      generate_grasp->setObject(kObjectName);
      generate_grasp->setAngleDelta(M_PI / 12.0);
      generate_grasp->setMonitoredStage(current_state_ptr);

      // 该旋转把生成器给出的物体抓取姿态转换到 Panda 夹爪坐标系，
      // z=0.10 m 表示夹爪 IK 原点相对物体中心沿局部 z 轴偏移 10 cm。
      Eigen::Isometry3d grasp_frame_transform = Eigen::Isometry3d::Identity();
      const Eigen::Quaterniond orientation =
          Eigen::AngleAxisd(M_PI / 2.0, Eigen::Vector3d::UnitX()) *
          Eigen::AngleAxisd(M_PI / 2.0, Eigen::Vector3d::UnitY()) *
          Eigen::AngleAxisd(M_PI / 2.0, Eigen::Vector3d::UnitZ());
      grasp_frame_transform.linear() = orientation.toRotationMatrix();
      grasp_frame_transform.translation().z() = 0.10;

      auto grasp_ik = std::make_unique<mtc::stages::ComputeIK>(
          "04.3 grasp pose IK", std::move(generate_grasp));
      grasp_ik->setMaxIKSolutions(8);
      grasp_ik->setMinSolutionDistance(1.0);
      grasp_ik->setIKFrame(grasp_frame_transform, kHandFrame);
      grasp_ik->properties().configureInitFrom(mtc::Stage::PARENT,
                                               {"eef", "group"});
      grasp_ik->properties().configureInitFrom(mtc::Stage::INTERFACE,
                                               {"target_pose"});
      pick->insert(std::move(grasp_ik));
    }

    {
      auto allow = std::make_unique<mtc::stages::ModifyPlanningScene>(
          "04.4 allow hand-object collision");
      allow->allowCollisions(kObjectName,
                             task.getRobotModel()
                                 ->getJointModelGroup(kHandGroup)
                                 ->getLinkModelNamesWithCollisionGeometry(),
                             true);
      pick->insert(std::move(allow));
    }

    {
      auto close_hand = std::make_unique<mtc::stages::MoveTo>("04.5 close hand",
                                                              interpolation);
      close_hand->setGroup(kHandGroup);
      close_hand->setGoal("close");
      pick->insert(std::move(close_hand));
    }

    {
      auto attach = std::make_unique<mtc::stages::ModifyPlanningScene>(
          "04.6 attach object");
      attach->attachObject(kObjectName, kHandFrame);
      attach_object_stage =
          attach
              .get();  // 放置位姿生成器稍后需要知道物体附着在哪只手/哪个 Link。
      pick->insert(std::move(attach));
    }

    {
      auto lift = std::make_unique<mtc::stages::MoveRelative>(
          "04.7 lift object", cartesian);
      lift->properties().configureInitFrom(mtc::Stage::PARENT, {"group"});
      lift->setMinMaxDistance(0.10, 0.20);
      lift->setIKFrame(kHandFrame);
      lift->properties().set("marker_ns", "lift_object");
      geometry_msgs::msg::Vector3Stamped direction;
      direction.header.frame_id = "world";
      direction.vector.z = 1.0;
      lift->setDirection(direction);
      pick->insert(std::move(lift));
    }
    task.add(std::move(pick));

    // 从抓取结束状态移动到放置预状态。官方教程同时列出 arm 和 hand 两组，
    // 使连接器在需要时也能协调两组状态；主要自由空间运动仍由机械臂完成。
    auto move_to_place = std::make_unique<mtc::stages::Connect>(
        "05 move to place", mtc::stages::Connect::GroupPlannerVector{
                                {kArmGroup, pipeline}, {kHandGroup, pipeline}});
    move_to_place->setTimeout(5.0);
    move_to_place->properties().configureInitFrom(mtc::Stage::PARENT);
    task.add(std::move(move_to_place));

    // ------------------------------ PLACE ------------------------------
    auto place = std::make_unique<mtc::SerialContainer>("06 place object");
    task.properties().exposeTo(place->properties(),
                               {"eef", "group", "ik_frame"});
    place->properties().configureInitFrom(mtc::Stage::PARENT,
                                          {"eef", "group", "ik_frame"});

    {
      auto generate_place = std::make_unique<mtc::stages::GeneratePlacePose>(
          "06.1 generate place pose");
      generate_place->properties().configureInitFrom(mtc::Stage::PARENT);
      generate_place->properties().set("marker_ns", "place_pose");
      generate_place->setObject(kObjectName);

      // 目标位姿在被附着的 object 坐标系下描述。官方示意的 y=0.5
      // 让物体相对原抓取位置平移。 由于监控 attach
      // Stage，生成器可以撤销“物体随手运动”的变换，求出世界中的实际放置目标。
      geometry_msgs::msg::PoseStamped target_pose;
      target_pose.header.frame_id = kObjectName;
      target_pose.pose.position.y = place_y_;
      target_pose.pose.orientation.w = 1.0;
      generate_place->setPose(target_pose);
      generate_place->setMonitoredStage(attach_object_stage);

      auto place_ik = std::make_unique<mtc::stages::ComputeIK>(
          "06.2 place pose IK", std::move(generate_place));
      place_ik->setMaxIKSolutions(2);
      place_ik->setMinSolutionDistance(1.0);
      place_ik->setIKFrame(kObjectName);
      place_ik->properties().configureInitFrom(mtc::Stage::PARENT,
                                               {"eef", "group"});
      place_ik->properties().configureInitFrom(mtc::Stage::INTERFACE,
                                               {"target_pose"});
      place->insert(std::move(place_ik));
    }

    {
      auto release = std::make_unique<mtc::stages::MoveTo>("06.3 open hand",
                                                           interpolation);
      release->setGroup(kHandGroup);
      release->setGoal("open");
      place->insert(std::move(release));
    }

    {
      // 松手后恢复手与物体之间的碰撞检查。true/false
      // 表示允许/禁止，而不是启用/禁用整个 ACM。
      auto forbid = std::make_unique<mtc::stages::ModifyPlanningScene>(
          "06.4 forbid hand-object collision");
      forbid->allowCollisions(kObjectName,
                              task.getRobotModel()
                                  ->getJointModelGroup(kHandGroup)
                                  ->getLinkModelNamesWithCollisionGeometry(),
                              false);
      place->insert(std::move(forbid));
    }

    {
      auto detach = std::make_unique<mtc::stages::ModifyPlanningScene>(
          "06.5 detach object");
      detach->detachObject(kObjectName, kHandFrame);
      place->insert(std::move(detach));
    }

    {
      auto retreat = std::make_unique<mtc::stages::MoveRelative>("06.6 retreat",
                                                                 cartesian);
      retreat->properties().configureInitFrom(mtc::Stage::PARENT, {"group"});
      retreat->setMinMaxDistance(0.10, 0.20);
      retreat->setIKFrame(kHandFrame);
      retreat->properties().set("marker_ns", "retreat");
      geometry_msgs::msg::Vector3Stamped direction;
      direction.header.frame_id = "world";
      direction.vector.x = -0.5;
      retreat->setDirection(direction);
      place->insert(std::move(retreat));
    }
    task.add(std::move(place));

    {
      auto home = std::make_unique<mtc::stages::MoveTo>("07 return home",
                                                        interpolation);
      home->properties().configureInitFrom(mtc::Stage::PARENT, {"group"});
      home->setGoal("ready");
      task.add(std::move(home));
    }

    return task;
  }

  rclcpp::Node::SharedPtr node_;
  mtc::Task task_;
  bool execute_{false};
  std::size_t max_solutions_{5};
  double object_x_{0.5};
  double object_y_{-0.25};
  double place_y_{0.5};
};

/**
 * @brief 程序入口：初始化节点、启动 Executor 线程并运行完整抓取放置演示。
 * @param argc 参数个数。
 * @param argv 参数列表。
 * @return 进程退出码。
 */
int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::NodeOptions options;
  options.automatically_declare_parameters_from_overrides(true);
  auto demo = std::make_shared<PickPlaceTaskNode>(options);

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
