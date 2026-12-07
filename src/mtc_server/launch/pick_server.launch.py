# Copyright (c) 2026 MTC_demo contributors
# SPDX-License-Identifier: BSD-3-Clause
"""启动 Panda 仿真、move_group、ros2_control 与 pick action 服务端。

pick_server 节点加载 config/pick_server.yaml（机械臂结构与抓取策略参数）
以及 MoveIt 的 robot_description，从而把 07_pick_sphere 的抓取任务暴露为
名为 /pick 的 action。
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():
    # use_rviz 开关：无界面环境（如 CI / SSH）可传 use_rviz:=false。
    use_rviz = LaunchConfiguration("use_rviz")

    # 与 MoveIt Humble 官方 MTC 教程使用同一套 Panda URDF/SRDF 和控制器配置。
    moveit_config = (
        MoveItConfigsBuilder("moveit_resources_panda")
        .robot_description(file_path="config/panda.urdf.xacro")
        .trajectory_execution(file_path="config/gripper_moveit_controllers.yaml")
        .planning_pipelines(pipelines=["ompl"])
        .to_moveit_configs()
    )

    # MTC 的 task.execute() 依赖这个 move_group capability。
    move_group_capabilities = {
        "capabilities": "move_group/ExecuteTaskSolutionCapability"
    }

    move_group = Node(
        package="moveit_ros_move_group",
        executable="move_group",
        output="screen",
        parameters=[moveit_config.to_dict(), move_group_capabilities],
    )

    rviz_config = os.path.join(
        get_package_share_directory("mtc_server"), "config", "pick.rviz"
    )
    rviz = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="screen",
        arguments=["-d", rviz_config],
        parameters=[
            moveit_config.robot_description,
            moveit_config.robot_description_semantic,
            moveit_config.robot_description_kinematics,
            moveit_config.planning_pipelines,
        ],
        condition=IfCondition(use_rviz),
    )

    # Panda URDF 的根 Link 是 panda_link0；world -> panda_link0 由静态 TF 发布。
    static_tf = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="world_to_panda",
        output="log",
        arguments=[
            "0.0", "0.0", "0.0",
            "0.0", "0.0", "0.0",
            "world", "panda_link0",
        ],
    )

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="both",
        parameters=[moveit_config.robot_description],
    )

    ros2_controllers = os.path.join(
        get_package_share_directory("moveit_resources_panda_moveit_config"),
        "config",
        "ros2_controllers.yaml",
    )
    ros2_control = Node(
        package="controller_manager",
        executable="ros2_control_node",
        output="both",
        parameters=[moveit_config.robot_description, ros2_controllers],
    )

    controller_spawners = [
        ExecuteProcess(
            cmd=["ros2", "run", "controller_manager", "spawner", controller],
            output="screen",
        )
        for controller in (
            "panda_arm_controller",
            "panda_hand_controller",
            "joint_state_broadcaster",
        )
    ]

    # pick action 服务端：加载 robot_description 与 config/pick_server.yaml。
    # 注意：必须把 MoveIt 配置（to_dict()）与自定义参数合并成同一个 dict 传入，
    # 而不能一个 dict 一个 yaml 文件路径混合——混合时 launch 会生成两个
    # --params-file，节点名通配符与显式名叠加后 ompl.request_adapters 等多行
    # 参数会丢失，导致 PipelinePlanner 缺少时间参数化 adapter、轨迹时间戳为 0。
    pick_server_params = os.path.join(
        get_package_share_directory("mtc_server"), "config", "pick_server.yaml"
    )
    pick_server_moveit_config = MoveItConfigsBuilder("moveit_resources_panda").to_dict()
    # 读取 yaml 中的 pick_server 节点参数并并入 MoveIt 配置。
    import yaml as _yaml

    with open(pick_server_params, "r") as _f:
        _pick_server_yaml = _yaml.safe_load(_f)
    _pick_server_node_params = _pick_server_yaml["pick_server"]["ros__parameters"]
    pick_server_moveit_config.update(_pick_server_node_params)

    pick_server = Node(
        package="mtc_server",
        executable="pick_server",
        name="pick_server",
        output="screen",
        parameters=[pick_server_moveit_config],
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "use_rviz",
                default_value="true",
                description="是否启动 RViz；无界面环境可传 false",
            ),
            rviz,
            static_tf,
            robot_state_publisher,
            move_group,
            ros2_control,
            pick_server,
        ]
        + controller_spawners
    )
