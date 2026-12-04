# Copyright (c) 2026 MTC_demo contributors
# SPDX-License-Identifier: BSD-3-Clause
"""启动 Panda 仿真、move_group、ros2_control 和带 MTC 面板的 RViz。"""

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
    # 如果遗漏，规划仍可成功，但执行 Task Solution 会失败。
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
        get_package_share_directory("mtc_tutorial"), "config", "mtc.rviz"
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

    # spawner 会等待 controller_manager 服务，因此可以作为独立进程同时启动。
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
        ]
        + controller_spawners
    )
