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
Launch file for single-arm OpenArm MuJoCo simulation with MoveIt2.

Starts:
  - robot_state_publisher
  - mujoco_ros2_control ros2_control_node (single arm, effort interfaces)
  - joint_state_broadcaster
  - joint_trajectory_controller  (effort, 7 DOF arm)
  - gripper_effort_controller    (effort, finger_joint1)
  - MoveIt2 move_group node
  - RViz2 with MoveIt2 MotionPlanning panel
"""

import os
import xml.etree.ElementTree as ET
import yaml

import xacro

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
    moveit_config_share = get_package_share_directory("openarm_moveit_config")

    # --- 1. MJCF path ---
    variant_map = {
        "openarm_scene": "openarm_scene.xml",
        "openarm":       "openarm.xml",
    }
    scene_file = os.path.join(
        description_share, "MJCF", variant_map.get(mjcf_variant, "openarm_scene.xml")
    )

    # --- 2. Process URDF xacro (ros2_control=false) ---
    urdf_xacro_path = os.path.join(
        description_share, "urdf", "robot", "v10.urdf.xacro"
    )
    robot_urdf_str = xacro.process_file(
        urdf_xacro_path,
        mappings={
            "arm_type": "v10",
            "bimanual": "false",
            "ros2_control": "false",
            "use_fake_hardware": "false",
            "can_interface": "can0",
            "arm_prefix": "",
            "hand": "true",
            "ee_type": "openarm_hand",
        },
    ).toprettyxml(indent="  ")

    # --- 3. Inject ros2_control block (full definition: urdf/openarm_mujoco_single.ros2_control.xacro) ---
    rc_xacro = os.path.join(
        bringup_share, "urdf", "openarm_mujoco_single.ros2_control.xacro"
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

    robot_description = {"robot_description": robot_description_str}

    # --- 4. Controller YAML ---
    controllers_yaml = os.path.join(
        bringup_share, "config", "openarm_mujoco_controllers.yaml"
    )

    # --- 5. Build MoveIt2 parameters ---
    srdf_path = os.path.join(moveit_config_share, "config", "openarm.srdf")
    kinematics_yaml_path = os.path.join(moveit_config_share, "config", "kinematics.yaml")
    moveit_controllers_yaml_path = os.path.join(
        moveit_config_share, "config", "moveit_controllers.yaml"
    )
    joint_limits_yaml_path = os.path.join(moveit_config_share, "config", "joint_limits.yaml")

    with open(srdf_path, "r") as f:
        robot_description_semantic_str = f.read()

    with open(kinematics_yaml_path, "r") as f:
        kinematics_params = yaml.safe_load(f)

    with open(moveit_controllers_yaml_path, "r") as f:
        moveit_controllers_params = yaml.safe_load(f)

    with open(joint_limits_yaml_path, "r") as f:
        joint_limits_params = yaml.safe_load(f)

    ompl_planning_yaml_path = os.path.join(moveit_config_share, "config", "ompl_planning.yaml")
    with open(ompl_planning_yaml_path, "r") as f:
        ompl_planning_params = yaml.safe_load(f)

    moveit_params = {
        "robot_description": robot_description_str,
        "robot_description_semantic": robot_description_semantic_str,
        "use_sim_time": True,
        # Trajectory execution settings for effort-based controllers.
        "trajectory_execution.allowed_start_tolerance": 0.0,
        "trajectory_execution.allowed_execution_duration_scaling": 2.0,
        "trajectory_execution.allowed_goal_duration_margin": 0.5,
        "trajectory_execution.execution_duration_monitoring": False,
        "plan_execution.record_trajectory_state_frequency": 10.0,
        # Use OMPL instead of CHOMP to avoid degenerate t=0 timestamps.
        "planning_plugin": "ompl_interface/OMPLPlanner",
        "request_adapters": "default_planner_request_adapters/AddTimeOptimalParameterization default_planner_request_adapters/ResolveConstraintFrames default_planner_request_adapters/FixWorkspaceBounds default_planner_request_adapters/FixStartStateBounds default_planner_request_adapters/FixStartStateCollision default_planner_request_adapters/FixStartStatePathConstraints",
        "start_state_max_bounds_error": 0.1,
    }
    moveit_params.update(kinematics_params)
    moveit_params.update(moveit_controllers_params)
    moveit_params.update(joint_limits_params)
    moveit_params.update(ompl_planning_params)

    nodes = []

    # --- robot_state_publisher ---
    nodes.append(
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            name="robot_state_publisher",
            output="screen",
            parameters=[robot_description, {"use_sim_time": True}],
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
                robot_description,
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

    nodes.append(
        TimerAction(
            period=3.0,
            actions=[
                Node(
                    package="controller_manager",
                    executable="spawner",
                    arguments=["joint_trajectory_controller", "-c", "/controller_manager"],
                    output="both",
                )
            ],
        )
    )

    nodes.append(
        TimerAction(
            period=3.0,
            actions=[
                Node(
                    package="controller_manager",
                    executable="spawner",
                    arguments=["gripper_effort_controller", "-c", "/controller_manager"],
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
            default_value="openarm_scene",
            choices=["openarm_scene", "openarm"],
            description=(
                "Which single-arm MJCF file to load. "
                "'openarm_scene': arm + floor/lighting (default). "
                "'openarm': arm only."
            ),
        ),
    ]

    return LaunchDescription(
        declared_arguments + [OpaqueFunction(function=launch_setup)]
    )
