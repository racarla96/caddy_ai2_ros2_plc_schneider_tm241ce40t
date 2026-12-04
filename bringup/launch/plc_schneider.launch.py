# Copyright 2026 Rafael Carbonell Lázaro
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution

from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    declared_arguments = [
        DeclareLaunchArgument(
            "ip_address",
            default_value="192.168.1.10",
            description="IP address of the Schneider M241 TM241CE40T Modbus TCP server.",
        ),
        DeclareLaunchArgument(
            "port",
            default_value="502",
            description="TCP port of the PLC's embedded Modbus server.",
        ),
    ]

    ip_address = LaunchConfiguration("ip_address")
    port = LaunchConfiguration("port")

    robot_description_content = Command(
        [
            PathJoinSubstitution([FindExecutable(name="xacro")]),
            " ",
            PathJoinSubstitution(
                [
                    FindPackageShare("caddy_ai2_ros2_plc_schneider_tm241ce40t"),
                    "urdf",
                    "plc_schneider.urdf.xacro",
                ]
            ),
            " ip_address:=",
            ip_address,
            " port:=",
            port,
        ]
    )
    robot_description = {"robot_description": robot_description_content}

    robot_controllers = PathJoinSubstitution(
        [
            FindPackageShare("caddy_ai2_ros2_plc_schneider_tm241ce40t"),
            "config",
            "plc_schneider.yaml",
        ]
    )

    control_node = Node(
        package="controller_manager",
        executable="ros2_control_node",
        parameters=[robot_description, robot_controllers],
        output="both",
    )
    robot_state_pub_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="both",
        parameters=[robot_description],
    )
    gpio_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["plc_schneider_gpio_controller", "--param-file", robot_controllers],
    )

    nodes = [
        control_node,
        robot_state_pub_node,
        gpio_controller_spawner,
    ]

    return LaunchDescription(declared_arguments + nodes)
