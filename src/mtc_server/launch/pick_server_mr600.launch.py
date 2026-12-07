# Copyright (c) 2026 MTC_demo contributors
# SPDX-License-Identifier: BSD-3-Clause
"""启动 MR600（mock）仿真、move_group、ros2_control 与 pick action 服务端。

与 pick_server.launch.py（Panda）的区别：
- 使用 CWT_MR600_WS 里的 mr600_3d_jaka_minicombo_moveit_config；
- 只有 jaka_arm 一个规划组、一个 jaka_arm_controller，没有 hand 组；
- 加载 config/pick_server_mr600.yaml（eef/hand_group 为空，hand_frame 用
  gripper_link，object_frame 用 base_link）。

运行前需要先 source MR600 工作空间（提供 moveit 配置包）与本工作空间。
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder

# MR600 的 MoveIt 配置包（必须已在环境中 source）。
MR600_PKG = "mr600_3d_jaka_minicombo_moveit_config"


def generate_launch_description():
    mr600_dir = get_package_share_directory(MR600_PKG)
    use_rviz = LaunchConfiguration("use_rviz")

    moveit_config = (
        MoveItConfigsBuilder("mr600_3d_jaka_minicombo", package_name=MR600_PKG)
        .planning_pipelines(pipelines=["ompl"], default_planning_pipeline="ompl")
        .to_moveit_configs()
    )

    # MTC 的 task.execute() 依赖 ExecuteTaskSolutionCapability，同时保留
    # MoveGroup 的常用能力。注意要作为独立参数 dict 传入：嵌套在
    # moveit_config.to_dict() 的 "move_group" 键里不会生效。
    capabilities = " ".join(
        [
            "move_group/MoveGroupCartesianPathService",
            "move_group/MoveGroupExecuteTrajectoryAction",
            "move_group/MoveGroupGetPlanningSceneService",
            "move_group/MoveGroupKinematicsService",
            "move_group/MoveGroupMoveAction",
            "move_group/MoveGroupPlanService",
            "move_group/MoveGroupQueryPlannersService",
            "move_group/MoveGroupStateValidationService",
            "move_group/ExecuteTaskSolutionCapability",
        ]
    )

    # MR600 的 URDF 没有 virtual_joint，根 link 是 base_link；这两个 include
    # 由 MR600 配置包提供（rsp 发布 robot_description，static_virtual_joint_tfs
    # 在无虚拟关节时是空操作）。
    robot_state_publisher = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(mr600_dir, "launch", "rsp.launch.py")
        )
    )
    static_virtual_joint_tfs = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(mr600_dir, "launch", "static_virtual_joint_tfs.launch.py")
        )
    )

    move_group = Node(
        package="moveit_ros_move_group",
        executable="move_group",
        output="screen",
        parameters=[moveit_config.to_dict(), {"capabilities": capabilities}],
    )

    ros2_control = Node(
        package="controller_manager",
        executable="ros2_control_node",
        output="both",
        parameters=[
            moveit_config.robot_description,
            os.path.join(mr600_dir, "config", "ros2_controllers.yaml"),
        ],
    )

    controller_spawners = [
        ExecuteProcess(
            cmd=["ros2", "run", "controller_manager", "spawner", controller],
            output="screen",
        )
        for controller in ("jaka_arm_controller", "joint_state_broadcaster")
    ]

    # pick action 服务端：MoveIt 配置与自定义 yaml 合并成同一个 dict 传入，
    # 避免生成多个 --params-file 导致 ompl.request_adapters 等多行参数丢失。
    pick_server_yaml = os.path.join(
        get_package_share_directory("mtc_server"),
        "config",
        "pick_server_mr600.yaml",
    )
    pick_server_params = moveit_config.to_dict()
    import yaml as _yaml

    with open(pick_server_yaml, "r") as f:
        node_params = _yaml.safe_load(f)["pick_server"]["ros__parameters"]
    pick_server_params.update(node_params)

    pick_server = Node(
        package="mtc_server",
        executable="pick_server",
        name="pick_server",
        output="screen",
        parameters=[pick_server_params],
    )

    rviz_config = os.path.join(
        get_package_share_directory("mtc_server"), "config", "mr600_mtc.rviz"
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

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "use_rviz",
                default_value="true",
                description="是否启动 RViz；无界面环境可传 false",
            ),
            static_virtual_joint_tfs,
            robot_state_publisher,
            rviz,
            move_group,
            ros2_control,
            pick_server,
        ]
        + controller_spawners
    )
