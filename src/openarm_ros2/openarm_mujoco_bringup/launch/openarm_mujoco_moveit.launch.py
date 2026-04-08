#!/usr/bin/env python3
# Copyright 2025 OpenArm MuJoCo Bringup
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

"""
Launch file for dual-arm OpenArm MuJoCo simulation with MoveIt2.

Uses MoveItConfigsBuilder to load all MoveIt configs (including ompl_planning.yaml)
from openarm_bimanual_moveit_config, then overrides robot_description with the
MuJoCo-injected URDF (ros2_control from urdf/openarm_mujoco_bimanual.ros2_control.xacro).
"""

import os
import xml.etree.ElementTree as ET

import xacro
from moveit_configs_utils import MoveItConfigsBuilder

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    OpaqueFunction,
    Shutdown,
    TimerAction,
)
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterFile


# ---------------------------------------------------------------------------
# Main launch setup
# ---------------------------------------------------------------------------

def launch_setup(context, *args, **kwargs):
    headless = LaunchConfiguration("headless").perform(context)
    use_rviz = LaunchConfiguration("use_rviz").perform(context)
    mjcf_variant = LaunchConfiguration("mjcf_variant").perform(context)

    description_share = get_package_share_directory("openarm_description")
    bringup_share = get_package_share_directory("openarm_mujoco_bringup")
    moveit_config_share = get_package_share_directory("openarm_bimanual_moveit_config")

    # --- 1. MJCF path ---
    variant_map = {
        "bimanual_scene": "scene.xml",
        "bimanual":       "openarm_bimanual.xml",
    }
    scene_file = os.path.join(
        description_share, "MJCF", variant_map.get(mjcf_variant, "scene.xml")
    )

    # --- 2. Process URDF xacro (ros2_control=false) ---
    urdf_xacro_path = os.path.join(
        description_share, "urdf", "robot", "v10.urdf.xacro"
    )
    robot_urdf_str = xacro.process_file(
        urdf_xacro_path,
        mappings={
            "arm_type": "v10",
            "bimanual": "true",
            "ros2_control": "false",
            "use_fake_hardware": "false",
            "can_interface": "can0",
            "arm_prefix": "",
            "hand": "true",
            "ee_type": "openarm_hand",
        },
    ).toprettyxml(indent="  ")

    # --- 3. Inject ros2_control block (full definition in xacro, see package urdf/) ---
    rc_xacro = os.path.join(
        bringup_share, "urdf", "openarm_mujoco_bimanual.ros2_control.xacro"
    )
    rc_doc = xacro.process_file(
        rc_xacro,
        mappings={
            "mujoco_scene_file": scene_file,
            "headless": headless,
        },
    )
    rc_root = ET.fromstring(rc_doc.toxml())
    rc_el = rc_root.find("ros2_control")
    if rc_el is None:
        raise RuntimeError(f"Missing <ros2_control> after processing {rc_xacro}")
    ros2_control_xml = ET.tostring(rc_el, encoding="unicode")
    if "</robot>" in robot_urdf_str:
        robot_description_str = robot_urdf_str.replace(
            "</robot>", ros2_control_xml + "\n</robot>"
        )
    else:
        robot_description_str = robot_urdf_str + ros2_control_xml

    # --- 4. Controller YAML ---
    controllers_yaml = os.path.join(
        bringup_share, "config", "openarm_mujoco_bimanual_controllers.yaml"
    )

    # --- 5. MoveIt config via MoveItConfigsBuilder ---
    # MoveItConfigsBuilder loads kinematics.yaml, ompl_planning.yaml,
    # moveit_controllers.yaml, joint_limits.yaml, srdf, etc. automatically.
    moveit_config = (
        MoveItConfigsBuilder("openarm", package_name="openarm_bimanual_moveit_config")
        .robot_description(
            file_path=os.path.join(moveit_config_share, "config", "openarm_bimanual.urdf.xacro")
        )
        .to_moveit_configs()
    )
    moveit_params = moveit_config.to_dict()

    # Override robot_description with the MuJoCo version (contains MujocoSystemInterface)
    moveit_params["robot_description"] = robot_description_str
    moveit_params["use_sim_time"] = True

    # Trajectory execution: relax constraints for effort-based controllers.
    # allowed_start_tolerance=0 prevents MoveIt from rejecting the trajectory
    # due to current joint positions slightly outside bounds after falling.
    moveit_params["trajectory_execution.allowed_start_tolerance"] = 0.0
    moveit_params["trajectory_execution.allowed_execution_duration_scaling"] = 2.0
    moveit_params["trajectory_execution.allowed_goal_duration_margin"] = 0.5
    moveit_params["trajectory_execution.execution_duration_monitoring"] = False

    # Override moveit_controllers: use MuJoCo effort trajectory controllers only
    moveit_params["moveit_simple_controller_manager"] = {
        "controller_names": [
            "left_joint_trajectory_controller",
            "right_joint_trajectory_controller",
        ],
        "left_joint_trajectory_controller": {
            "type": "FollowJointTrajectory",
            "joints": [
                "openarm_left_joint1", "openarm_left_joint2", "openarm_left_joint3",
                "openarm_left_joint4", "openarm_left_joint5", "openarm_left_joint6",
                "openarm_left_joint7",
            ],
            "action_ns": "follow_joint_trajectory",
            "default": True,
        },
        "right_joint_trajectory_controller": {
            "type": "FollowJointTrajectory",
            "joints": [
                "openarm_right_joint1", "openarm_right_joint2", "openarm_right_joint3",
                "openarm_right_joint4", "openarm_right_joint5", "openarm_right_joint6",
                "openarm_right_joint7",
            ],
            "action_ns": "follow_joint_trajectory",
            "default": True,
        },
    }
    moveit_params["moveit_controller_manager"] = (
        "moveit_simple_controller_manager/MoveItSimpleControllerManager"
    )

    trajectory_controllers = [
        "left_joint_trajectory_controller",
        "right_joint_trajectory_controller",
    ]
    gripper_controllers = [
        "left_gripper_effort_controller",
        "right_gripper_position_controller",
    ]

    nodes = []

    # --- robot_state_publisher ---
    nodes.append(
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            name="robot_state_publisher",
            output="screen",
            parameters=[
                {"robot_description": robot_description_str},
                {"use_sim_time": True},
            ],
        )
    )

    # --- mujoco_ros2_control node ---
    nodes.append(
        Node(
            package="mujoco_ros2_control",
            executable="ros2_control_node",
            output="both",
            emulate_tty=True,
            parameters=[
                {"robot_description": robot_description_str},
                {"use_sim_time": True},
                ParameterFile(controllers_yaml, allow_substs=True),
            ],
            remappings=(
                [("~/robot_description", "/robot_description")]
                if os.environ.get("ROS_DISTRO") == "humble"
                else []
            ),
            on_exit=Shutdown(),
        )
    )

    # --- Controller spawners ---
    nodes.append(
        TimerAction(
            period=2.0,
            actions=[
                Node(
                    package="controller_manager",
                    executable="spawner",
                    arguments=["joint_state_broadcaster", "-c", "/controller_manager"],
                    output="both",
                )
            ],
        )
    )

    for ctrl in trajectory_controllers:
        nodes.append(
            TimerAction(
                period=3.0,
                actions=[
                    Node(
                        package="controller_manager",
                        executable="spawner",
                        arguments=[ctrl, "-c", "/controller_manager"],
                        output="both",
                    )
                ],
            )
        )

    for ctrl in gripper_controllers:
        nodes.append(
            TimerAction(
                period=3.0,
                actions=[
                    Node(
                        package="controller_manager",
                        executable="spawner",
                        arguments=[ctrl, "-c", "/controller_manager"],
                        output="both",
                    )
                ],
            )
        )

    # --- MoveIt2 move_group ---
    nodes.append(
        TimerAction(
            period=6.0,
            actions=[
                Node(
                    package="moveit_ros_move_group",
                    executable="move_group",
                    output="screen",
                    parameters=[moveit_params],
                )
            ],
        )
    )

    # --- RViz2 with MoveIt2 MotionPlanning panel ---
    if use_rviz == "true":
        rviz_config = os.path.join(moveit_config_share, "config", "moveit.rviz")
        rviz_args = ["-d", rviz_config] if os.path.exists(rviz_config) else []
        nodes.append(
            TimerAction(
                period=6.0,
                actions=[
                    Node(
                        package="rviz2",
                        executable="rviz2",
                        name="rviz2",
                        output="log",
                        arguments=rviz_args,
                        parameters=[moveit_params],
                    )
                ],
            )
        )

    return nodes


def generate_launch_description():
    declared_arguments = [
        DeclareLaunchArgument(
            "headless",
            default_value="false",
            description="Run MuJoCo without the Simulate GUI window.",
        ),
        DeclareLaunchArgument(
            "use_rviz",
            default_value="true",
            description="Launch RViz2 with MoveIt2 MotionPlanning panel.",
        ),
        DeclareLaunchArgument(
            "mjcf_variant",
            default_value="bimanual_scene",
            choices=["bimanual_scene", "bimanual"],
            description=(
                "Which bimanual MJCF file to load. "
                "'bimanual_scene': dual arm + floor/lighting (default). "
                "'bimanual': dual arm only."
            ),
        ),
    ]

    return LaunchDescription(
        declared_arguments + [OpaqueFunction(function=launch_setup)]
    )
