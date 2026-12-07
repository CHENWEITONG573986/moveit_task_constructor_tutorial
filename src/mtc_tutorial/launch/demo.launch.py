# Copyright (c) 2026 MTC_demo contributors
# SPDX-License-Identifier: BSD-3-Clause
"""按 demo 名称启动一个 MTC 示例；需要先运行 bringup.launch.py。"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():
    arguments = [
        DeclareLaunchArgument(
            "demo",
            default_value="01_minimal",
            description=(
                "Demo 可执行文件名：01_minimal、02_cartesian、03_pick、"
                "04_pick_place、05_alternatives、06_merger 或 07_pick_sphere"
            ),
        ),
        DeclareLaunchArgument(
            "execute",
            default_value="false",
            description="规划成功后是否执行最优解；教学时默认 false",
        ),
        DeclareLaunchArgument(
            "max_solutions",
            default_value="5",
            description="最多保留的成功解数量，0 表示不按数量停止",
        ),
        DeclareLaunchArgument("object_x", default_value="0.5"),
        DeclareLaunchArgument("object_y", default_value="-0.25"),
        DeclareLaunchArgument("object_z", default_value="0.0"),
        DeclareLaunchArgument(
            "randomize_object",
            default_value="true",
            description="是否在采样空间内随机生成物体位置（仅 07_pick_sphere）",
        ),
        DeclareLaunchArgument(
            "object_seed",
            default_value="-1",
            description="随机种子，<0 用随机设备；>=0 可复现位置（仅 07_pick_sphere）",
        ),
        DeclareLaunchArgument(
            "grasp_z_range_deg",
            default_value="60.0",
            description="绕物体 z 轴的抓取朝向采样半范围（度，仅 07_pick_sphere）",
        ),
        DeclareLaunchArgument(
            "grasp_y_range_deg",
            default_value="60.0",
            description="绕物体 y 轴的抓取朝向采样半范围（度，仅 07_pick_sphere）",
        ),
        DeclareLaunchArgument("place_y", default_value="0.5"),
    ]

    # Demo 节点需要与 move_group 相同的 URDF、SRDF、运动学和规划管线参数。
    moveit_config = MoveItConfigsBuilder("moveit_resources_panda").to_dict()
    demo_node = Node(
        package="mtc_tutorial",
        executable=LaunchConfiguration("demo"),
        output="screen",
        parameters=[
            moveit_config,
            {
                "execute": LaunchConfiguration("execute"),
                "max_solutions": LaunchConfiguration("max_solutions"),
                "object_x": LaunchConfiguration("object_x"),
                "object_y": LaunchConfiguration("object_y"),
                "object_z": LaunchConfiguration("object_z"),
                "randomize_object": LaunchConfiguration("randomize_object"),
                "object_seed": LaunchConfiguration("object_seed"),
                "grasp_z_range_deg": LaunchConfiguration("grasp_z_range_deg"),
                "grasp_y_range_deg": LaunchConfiguration("grasp_y_range_deg"),
                "place_y": LaunchConfiguration("place_y"),
            },
        ],
    )

    return LaunchDescription(arguments + [demo_node])
