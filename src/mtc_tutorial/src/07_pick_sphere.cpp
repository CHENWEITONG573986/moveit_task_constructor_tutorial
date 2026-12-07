// Copyright (c) 2026 MTC_demo contributors
// SPDX-License-Identifier: BSD-3-Clause

/**
 * @file 07_pick_sphere.cpp
 * @brief 基于 03_pick 改造：抓取半径 3.5 cm 的圆球 → 返回 home → 松开 → 删除。
 * @details 与 03_pick 的差异：
 *          1. 物体由圆柱改为半径 0.035 m 的圆球（SolidPrimitive::SPHERE）；
 *          2. 圆球仅作视觉/位姿参考，通过 ACM 允许它与机械臂所有 link 碰撞，
 *             等效“只显示、不挡碰撞”（视觉与碰撞在 MoveIt 中是绑定的）；
 *          3. 抓取后不再直线抬升，而是直接 MoveTo 回到 ready 姿态；
 *          4. 回到 home 后打开夹爪释放圆球；
 *          5. 先 detach 再 removeObject，把圆球从规划场景中删除。
 */

#include <moveit/planning_scene/planning_scene.h>
#include <moveit/planning_scene_interface/planning_scene_interface.h>
#include <moveit/robot_model_loader/robot_model_loader.h>
#include <moveit/task_constructor/cost_terms.h>
#include <moveit/task_constructor/solvers.h>
#include <moveit/task_constructor/stages.h>
#include <moveit/task_constructor/task.h>
#include <rviz_marker_tools/marker_creation.h>

#include <Eigen/Geometry>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <iostream>
#include <memory>
#include <random>
#include <rclcpp/rclcpp.hpp>
#include <thread>

namespace mtc = moveit::task_constructor;
static const rclcpp::Logger LOGGER = rclcpp::get_logger("mtc_07_pick_sphere");

/**
 * @brief 绕物体 z(yaw) × y(pitch) 两轴、各自 ±range 内采样的抓取位姿生成器。
 * @details 原生 GenerateGraspPose 只能绕单根轴整圈（0~360°）采样；本类扩展为
 *          双轴组合、且范围可限（中心为物体当前姿态，即 0°），用于在物体初始
 *          朝向附近的有限邻域内枚举抓取方向。
 */
class GenerateGraspPoseRange : public mtc::stages::GeneratePose {
 public:
  explicit GenerateGraspPoseRange(
      const std::string& name = "generate grasp pose range")
      : GeneratePose(name) {
    // GeneratePose 默认用 cost::Constant(0.0)，会在 spawn 时把每个候选的
    // cost 重新算成 0。这里换成 LambdaCostTerm，让 cost 保留我们在 compute()
    // 里 setCost 设置的“复合旋转角”值，从而正确反映相对初始姿态的偏离。
    setCostTerm(std::make_unique<mtc::LambdaCostTerm>(
        mtc::LambdaCostTerm::SubTrajectoryShortSignature(
            [](const mtc::SubTrajectory& s) { return s.cost(); })));

    auto& p = properties();
    p.declare<std::string>("eef", "name of end-effector");
    p.declare<std::string>("object");
    p.declare<std::string>("pregrasp", "open", "pregrasp posture");
    p.declare<double>("z_range", M_PI / 3.0,
                      "绕物体 z 轴的半采样范围 (rad)，默认 ±60°");
    p.declare<double>("y_range", M_PI / 3.0,
                      "绕物体 y 轴的半采样范围 (rad)，默认 ±60°");
    p.declare<double>("angle_delta", M_PI / 12.0, "采样步长 (rad)，默认 15°");
  }

  void setObject(const std::string& object) { setProperty("object", object); }
  void setZRange(double range) { setProperty("z_range", range); }
  void setYRange(double range) { setProperty("y_range", range); }
  void setAngleDelta(double delta) { setProperty("angle_delta", delta); }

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
    if (const auto* jmg = scene->getRobotModel()->getEndEffector(eef))
      scene->getCurrentStateNonConst().setToDefaultValues(jmg, pregrasp);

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

/**
 * @brief 抓取圆球并返回 home 的任务节点。
 * @details 组装并规划“抓取 → 返回 home → 松开 → 删除圆球”的任务，并按需执行。
 */
class PickSphereTaskNode {
 public:
  /**
   * @brief 构造节点并读取演示参数。
   * @param options ROS 节点选项，允许自动声明来自 launch 的参数。
   */
  explicit PickSphereTaskNode(const rclcpp::NodeOptions& options)
      : node_(std::make_shared<rclcpp::Node>("mtc_07_pick_sphere", options)) {
    node_->get_parameter_or("execute", execute_, false);
    int max_solutions = 5;
    node_->get_parameter_or("max_solutions", max_solutions, 5);
    max_solutions_ =
        max_solutions > 0 ? static_cast<std::size_t>(max_solutions) : 0;
    node_->get_parameter_or("object_x", object_x_, 0.5);
    node_->get_parameter_or("object_y", object_y_, -0.25);
    node_->get_parameter_or("object_z", object_z_, 0.0);
    // 默认在下面的采样空间内随机生成物体位置；传 randomize_object:=false
    // 可改用固定的 object_x / object_y / object_z。
    node_->get_parameter_or("randomize_object", randomize_object_, true);
    // object_seed<0 表示用随机设备播种；>=0 时固定种子，便于复现同一次位置。
    node_->get_parameter_or("object_seed", object_seed_, -1);

    // 抓取朝向采样范围（度），相对物体当前姿态、绕 z/y 各 ±range。
    double z_range_deg = 60.0;
    double y_range_deg = 60.0;
    node_->get_parameter_or("grasp_z_range_deg", z_range_deg, 60.0);
    node_->get_parameter_or("grasp_y_range_deg", y_range_deg, 60.0);
    grasp_z_range_ = z_range_deg * M_PI / 180.0;
    grasp_y_range_ = y_range_deg * M_PI / 180.0;
  }

  /**
   * @brief 返回节点基接口，供外部 Executor 挂载并 spin。
   * @return NodeBaseInterface 的共享指针。
   */
  rclcpp::node_interfaces::NodeBaseInterface::SharedPtr getNodeBaseInterface() {
    return node_->get_node_base_interface();
  }

  /**
   * @brief 向 PlanningScene 添加待抓取圆球。
   * @details 必须在创建/初始化 Task 之前调用，GenerateGraspPose 依赖该物体。
   */
  void setupPlanningScene() {
    if (randomize_object_) {
      // 采样空间：x∈[0.5,1.0]、y∈[-0.25,0.25]、z∈[0.5,1.0]。
      // z 不贴地，圆球是悬空的，抓取位姿会随物体位姿一起平移。
      const std::uint64_t seed =
          object_seed_ >= 0
              ? static_cast<std::uint64_t>(object_seed_)
              : static_cast<std::uint64_t>(std::random_device{}());
      std::mt19937_64 rng(seed);
      std::uniform_real_distribution<double> dist_x(0.5, 1.0);
      std::uniform_real_distribution<double> dist_y(-0.25, 0.25);
      std::uniform_real_distribution<double> dist_z(0.5, 1.0);
      object_x_ = dist_x(rng);
      object_y_ = dist_y(rng);
      object_z_ = dist_z(rng);
      RCLCPP_INFO(LOGGER, "随机物体位置: x=%.3f y=%.3f z=%.3f (seed=%llu)",
                  object_x_, object_y_, object_z_,
                  static_cast<unsigned long long>(seed));
    } else {
      RCLCPP_INFO(LOGGER, "固定物体位置: x=%.3f y=%.3f z=%.3f", object_x_,
                  object_y_, object_z_);
    }

    moveit_msgs::msg::CollisionObject object;
    object.id = kObjectName;
    object.header.frame_id = "world";
    object.operation = moveit_msgs::msg::CollisionObject::ADD;
    object.primitives.resize(1);
    object.primitives[0].type = shape_msgs::msg::SolidPrimitive::SPHERE;
    // SPHERE 只有一个维度：半径（米）。3.5 cm = 0.035 m。
    object.primitives[0].dimensions = {0.035};
    object.pose.position.x = object_x_;
    object.pose.position.y = object_y_;
    object.pose.position.z = object_z_;

    // 物体 x 轴指向“从夹爪 link 到物体”的方向，使初始姿态天然对齐“夹爪朝向
    // 物体”。夹爪位置取 ready 姿态（任务开始时机器人所在姿态）下的 panda_hand
    // 全局位姿，与 01 current state 读取到的实际初始状态一致。
    robot_model_loader::RobotModelLoader rml(node_, "robot_description", false);
    const moveit::core::RobotModelPtr& kmodel = rml.getModel();
    moveit::core::RobotState state(kmodel);
    state.setToDefaultValues(kArmGroup, "ready");
    const Eigen::Isometry3d& hand_pose =
        state.getGlobalLinkTransform(kHandFrame);

    const Eigen::Vector3d object_pos(object_x_, object_y_, object_z_);
    const Eigen::Vector3d x_dir =
        (object_pos - hand_pose.translation()).normalized();
    // FromTwoVectors 返回把世界 x 轴转到 x_dir 的最短弧旋转，因此物体坐标系的
    // x 轴恰好指向“夹爪 → 物体”方向，y/z 轴由该最短弧唯一确定。
    const Eigen::Quaterniond orientation =
        Eigen::Quaterniond::FromTwoVectors(Eigen::Vector3d::UnitX(), x_dir);
    object.pose.orientation.x = orientation.x();
    object.pose.orientation.y = orientation.y();
    object.pose.orientation.z = orientation.z();
    object.pose.orientation.w = orientation.w();
    RCLCPP_INFO(LOGGER,
                "夹爪位置: x=%.3f y=%.3f z=%.3f，物体 x 轴方向: "
                "x=%.3f y=%.3f z=%.3f",
                hand_pose.translation().x(), hand_pose.translation().y(),
                hand_pose.translation().z(), x_dir.x(), x_dir.y(), x_dir.z());

    moveit::planning_interface::PlanningSceneInterface planning_scene_interface;
    if (!planning_scene_interface.applyCollisionObject(object)) {
      RCLCPP_WARN(LOGGER, "无法添加圆球，请确认 move_group 已运行");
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
                   "规划失败：重点检查 grasp pose IK、move to pick 和 return "
                   "home");
      std::cerr << task_ << std::endl;  // 打印各 Stage 的解数量，便于定位。
      return;
    }

    RCLCPP_INFO(LOGGER, "规划成功，共保留 %zu 个完整解，最优解代价 %.4f",
                task_.solutions().size(), task_.solutions().front()->cost());
    task_.introspection().publishSolution(*task_.solutions().front());

    if (!execute_) {
      RCLCPP_INFO(LOGGER, "execute=false：仅规划，不执行");
      return;
    }

    const auto result = task_.execute(*task_.solutions().front());
    if (result.val == moveit_msgs::msg::MoveItErrorCodes::SUCCESS)
      RCLCPP_INFO(LOGGER, "执行完成");
    else
      RCLCPP_ERROR(LOGGER, "执行失败，MoveItErrorCode=%d", result.val);
  }

 private:
  static constexpr const char* kObjectName = "object";     ///< 待抓取圆球 ID。
  static constexpr const char* kArmGroup = "panda_arm";    ///< 机械臂规划组。
  static constexpr const char* kHandGroup = "hand";        ///< 夹爪规划组。
  static constexpr const char* kHandFrame = "panda_hand";  ///< IK 目标 Link。

  /**
   * @brief 组装“抓取圆球 → 返回 home → 松开 → 删除”任务。
   * @return 已填充 Stage 的 Task 对象。
   */
  mtc::Task createTask() {
    mtc::Task task;
    task.stages()->setName("07 | pick sphere, return home, release, delete");
    task.loadRobotModel(node_);

    // 在 Task 根节点设置公共属性，子 Stage 通过 configureInitFrom(PARENT) 继承。
    task.setProperty("group", kArmGroup);
    task.setProperty("eef", kHandGroup);
    task.setProperty("ik_frame", kHandFrame);

    // 三种规划器分工：OMPL 自由避障 / 夹爪关节插值 / 笛卡尔直线接近。
    auto pipeline = std::make_shared<mtc::solvers::PipelinePlanner>(node_);
    auto interpolation =
        std::make_shared<mtc::solvers::JointInterpolationPlanner>();
    auto cartesian = std::make_shared<mtc::solvers::CartesianPath>();
    cartesian->setStepSize(0.01);
    cartesian->setJumpThreshold(1.5);
    cartesian->setMaxVelocityScalingFactor(0.2);
    cartesian->setMaxAccelerationScalingFactor(0.2);

    // 保存非拥有指针供 GenerateGraspPose 监控。
    auto current_state =
        std::make_unique<mtc::stages::CurrentState>("01 current state");
    task.add(std::move(current_state));

    // 圆球只作“视觉模型 + 位姿参考”，不参与与机械臂的碰撞检测。
    // MoveIt 的 CollisionObject 视觉与碰撞绑定，没有独立的“仅视觉”开关；这里
    // 在任务源头（CurrentState 之后）通过 ACM 允许球与所有带碰撞几何的 link
    // 碰撞，达到“只显示、不挡碰撞”。放在这里而非抓取容器内，是为了让
    // GenerateGraspPose 监控本 Stage 的 scene——它的 scene 直接来自 monitored
    // stage，只有源头允许才能同时覆盖 grasp IK、approach 与 close。
    auto allow_sphere = std::make_unique<mtc::stages::ModifyPlanningScene>(
        "allow sphere collisions (visual-only)");
    allow_sphere->allowCollisions(
        kObjectName,
        task.getRobotModel()->getLinkModelNamesWithCollisionGeometry(), true);
    mtc::Stage* allow_sphere_ptr = allow_sphere.get();
    task.add(std::move(allow_sphere));

    auto open_hand =
        std::make_unique<mtc::stages::MoveTo>("02 open hand", interpolation);
    open_hand->setGroup(kHandGroup);
    open_hand->setGoal("open");
    task.add(std::move(open_hand));

    // Connect 连接“当前状态（已开爪）”与“预抓取状态”，用 OMPL 规划自由运动。
    auto move_to_pick = std::make_unique<mtc::stages::Connect>(
        "03 move to pick",
        mtc::stages::Connect::GroupPlannerVector{{kArmGroup, pipeline}});
    move_to_pick->setTimeout(5.0);
    move_to_pick->properties().configureInitFrom(mtc::Stage::PARENT);
    task.add(std::move(move_to_pick));

    // 抓取序列：接近 → 抓取 IK → 合爪 → 附着。
    auto pick = std::make_unique<mtc::SerialContainer>("04 pick sphere");
    task.properties().exposeTo(pick->properties(),
                               {"eef", "group", "ik_frame"});
    pick->properties().configureInitFrom(mtc::Stage::PARENT,
                                         {"eef", "group", "ik_frame"});

    {
      auto approach = std::make_unique<mtc::stages::MoveRelative>(
          "04.1 approach sphere", cartesian);
      approach->properties().configureInitFrom(mtc::Stage::PARENT, {"group"});
      approach->properties().set("link", kHandFrame);
      approach->properties().set("marker_ns", "approach_sphere");
      approach->setMinMaxDistance(0.10, 0.15);

      geometry_msgs::msg::Vector3Stamped direction;
      direction.header.frame_id = kHandFrame;
      direction.vector.z = 1.0;  // 沿夹爪局部 +z（指尖方向）接近。
      approach->setDirection(direction);
      pick->insert(std::move(approach));
    }

    {
      // 绕圆球 z(yaw) × y(pitch) 两轴、各 ±range（默认 ±60°）内采样抓取朝向。
      // 圆球旋转对称，但不同朝向对应不同腕部姿态，ComputeIK 会筛可达且无碰撞者。
      auto generate_grasp =
          std::make_unique<GenerateGraspPoseRange>("04.2 generate grasp pose");
      generate_grasp->properties().configureInitFrom(mtc::Stage::PARENT);
      generate_grasp->properties().set("marker_ns", "grasp_pose");
      generate_grasp->setObject(kObjectName);
      generate_grasp->setAngleDelta(M_PI / 12.0);  // 15° 步长
      generate_grasp->setZRange(grasp_z_range_);   // 绕 z ±range
      generate_grasp->setYRange(grasp_y_range_);   // 绕 y ±range
      generate_grasp->setMonitoredStage(allow_sphere_ptr);

      // 物体坐标系到夹爪 IK 坐标系的固定变换。
      // 与 03_pick 相同的朝向与 z=0.10 偏移：让夹爪指腹对准球心高度。
      // 由于球已在 ACM 中被允许与机械臂碰撞，这里无需再为避碰刻意加大偏移。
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
      // 球的碰撞允许已在 allow sphere collisions 源头设置并作为 monitored
      // stage，grasp IK 的 scene 自带允许；保留碰撞检查（含自碰撞），
      // 避免产生穿模的坏位姿。
      grasp_ik->setIKFrame(grasp_frame_transform, kHandFrame);
      grasp_ik->properties().configureInitFrom(mtc::Stage::PARENT,
                                               {"eef", "group"});
      grasp_ik->properties().configureInitFrom(mtc::Stage::INTERFACE,
                                               {"target_pose"});
      pick->insert(std::move(grasp_ik));
    }

    {
      auto close_hand = std::make_unique<mtc::stages::MoveTo>("04.4 close hand",
                                                              interpolation);
      close_hand->setGroup(kHandGroup);
      close_hand->setGoal("close");
      pick->insert(std::move(close_hand));
    }

    {
      // 把圆球附着到 panda_hand，使其随手一起运动（返回 home 时圆球跟着走）。
      auto attach = std::make_unique<mtc::stages::ModifyPlanningScene>(
          "04.5 attach sphere");
      attach->attachObject(kObjectName, kHandFrame);
      pick->insert(std::move(attach));
    }

    task.add(std::move(pick));

    // 关键改动：抓取后不再做直线抬升（MoveRelative lift），而是直接让机械臂
    // 带着圆球回到 ready 起始姿态。用 PipelinePlanner 做自由空间避障规划。
    auto return_home = std::make_unique<mtc::stages::MoveTo>(
        "05 return home with sphere", pipeline);
    return_home->setGroup(kArmGroup);
    return_home->setGoal("ready");
    task.add(std::move(return_home));

    // 回到 home 后打开夹爪，释放圆球。
    auto release = std::make_unique<mtc::stages::MoveTo>(
        "06 open hand to release", interpolation);
    release->setGroup(kHandGroup);
    release->setGoal("open");
    task.add(std::move(release));

    // 圆球当前仍是附着体，removeObject 只作用于世界物体，因此先 detach。
    auto detach =
        std::make_unique<mtc::stages::ModifyPlanningScene>("07 detach sphere");
    detach->detachObject(kObjectName, kHandFrame);
    task.add(std::move(detach));

    // 把圆球从规划场景中删除（operation=REMOVE）。
    auto remove =
        std::make_unique<mtc::stages::ModifyPlanningScene>("08 remove sphere");
    remove->removeObject(kObjectName);
    task.add(std::move(remove));

    return task;
  }

  rclcpp::Node::SharedPtr node_;
  mtc::Task task_;
  bool execute_{false};
  std::size_t max_solutions_{5};
  double object_x_{0.5};
  double object_y_{-0.25};
  double object_z_{0.0};
  bool randomize_object_{true};
  int object_seed_{-1};
  double grasp_z_range_{M_PI / 3.0};
  double grasp_y_range_{M_PI / 3.0};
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
  auto demo = std::make_shared<PickSphereTaskNode>(options);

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
