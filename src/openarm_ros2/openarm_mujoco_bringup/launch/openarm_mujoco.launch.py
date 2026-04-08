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
Launch file for OpenArm MuJoCo simulation.

Workflow:
1. Locate the self-contained MJCF file: openarm_description/MJCF/openarm.xml.
   This file uses compiler meshdir="meshes" relative to its own directory,
   so all mesh paths resolve correctly without any wrapping or path patching.
   For a scene with ground plane and lighting, use MJCF/scene.xml instead
   (set mjcf_variant:=scene in launch args).
2. Build the ros2_control XML block (MujocoSystemInterface plugin + joints).
3. Process v10.urdf.xacro (ros2_control=false) to get the base robot URDF.
4. Inject the ros2_control block into the URDF before </robot>.
5. Start robot_state_publisher, mujoco_ros2_control ros2_control_node,
   and controller spawners.

Why we inject ros2_control XML rather than using a wrapper xacro:
  v10.urdf.xacro is a self-contained file with its own <robot> root element.
  Xacro does not support including another file that has a <robot> root as a
  sub-element (it would produce two nested <robot> tags). Injecting the XML
  string in Python avoids this issue cleanly.
"""

import os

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
# Helper: generate MuJoCo scene XML
# ---------------------------------------------------------------------------

def _resolve_mjcf_path(description_share: str, mjcf_variant: str) -> str:
    """
    Return the absolute path to the MuJoCo model file.

    The MJCF/ directory is self-contained: compiler meshdir="meshes" is
    relative to the XML file's own directory, so meshes always resolve
    correctly regardless of the working directory.

    mjcf_variant choices:
      "openarm_scene"   -> MJCF/openarm_scene.xml   (single arm + floor/lighting, DEFAULT)
      "openarm"         -> MJCF/openarm.xml          (single arm, robot only)
      "bimanual_scene"  -> MJCF/scene.xml            (dual arm + floor/lighting)
      "bimanual"        -> MJCF/openarm_bimanual.xml (dual arm, robot only)
    """
    variant_map = {
        "openarm_scene":  "openarm_scene.xml",
        "openarm":        "openarm.xml",
        "bimanual_scene": "scene.xml",
        "bimanual":       "openarm_bimanual.xml",
    }
    filename = variant_map.get(mjcf_variant, "openarm_scene.xml")
    return os.path.join(description_share, "MJCF", filename)


# ---------------------------------------------------------------------------
# Helper: build ros2_control XML string
# ---------------------------------------------------------------------------

def _effort_joint(name: str) -> str:
    """Joint driven by a <motor> actuator: only effort command interface."""
    return f"""
    <joint name="{name}">
      <command_interface name="effort"/>
      <state_interface name="position"><param name="initial_value">0.0</param></state_interface>
      <state_interface name="velocity"><param name="initial_value">0.0</param></state_interface>
      <state_interface name="effort"><param name="initial_value">0.0</param></state_interface>
    </joint>"""


def _position_joint(name: str) -> str:
    """Joint driven by a <position> actuator: only position command interface."""
    return f"""
    <joint name="{name}">
      <command_interface name="position"/>
      <state_interface name="position"><param name="initial_value">0.0</param></state_interface>
      <state_interface name="velocity"><param name="initial_value">0.0</param></state_interface>
    </joint>"""


def _passive_joint(name: str) -> str:
    """Passive joint (tendon-driven or unconstrained): state interfaces only."""
    return f"""
    <joint name="{name}">
      <state_interface name="position"><param name="initial_value">0.0</param></state_interface>
      <state_interface name="velocity"><param name="initial_value">0.0</param></state_interface>
    </joint>"""


def _single_arm_joints_xml() -> str:
    """
    Single arm: openarm_joint1~7 use <motor> (effort).
    openarm_finger_joint1 uses <motor> (effort).
    openarm_finger_joint2 is passive (tendon equality in MJCF).
    """
    joints = "".join(_effort_joint(f"openarm_joint{i}") for i in range(1, 8))
    joints += _effort_joint("openarm_finger_joint1")
    joints += _passive_joint("openarm_finger_joint2")
    return joints


def _bimanual_joints_xml() -> str:
    """
    Bimanual arm joints based on openarm_bimanual.xml:
      Left arm joints 1~7: <motor> → effort
      Left finger_joint1:  <motor> → effort
      Left finger_joint2:  <motor> → effort
      Right arm joints 1~7: <motor> → effort
      Right finger_joint1:  <position> → position
      Right finger_joint2:  <position> → position
    """
    joints = "".join(_effort_joint(f"openarm_left_joint{i}") for i in range(1, 8))
    joints += _effort_joint("openarm_left_finger_joint1")
    joints += _effort_joint("openarm_left_finger_joint2")
    joints += "".join(_effort_joint(f"openarm_right_joint{i}") for i in range(1, 8))
    joints += _position_joint("openarm_right_finger_joint1")
    joints += _position_joint("openarm_right_finger_joint2")
    return joints


def _build_ros2_control_xml(scene_file: str, headless: str, bimanual: bool) -> str:
    """
    Return the ros2_control XML block as a string.

    bimanual=False: single arm, joint names openarm_joint1~7, openarm_finger_joint1/2
    bimanual=True:  dual arm, openarm_left_*/openarm_right_* with correct actuator types
    """
    if bimanual:
        joints_xml = _bimanual_joints_xml()
    else:
        joints_xml = _single_arm_joints_xml()

    return f"""
  <ros2_control name="openarm_mujoco_hardware" type="system">
    <hardware>
      <plugin>mujoco_ros2_control/MujocoSystemInterface</plugin>
      <param name="mujoco_model">{scene_file}</param>
      <param name="headless">{headless}</param>
      <param name="sim_speed_factor">1.0</param>
    </hardware>
    {joints_xml}
  </ros2_control>"""


# ---------------------------------------------------------------------------
# Main launch setup
# ---------------------------------------------------------------------------

def launch_setup(context, *args, **kwargs):
    headless = LaunchConfiguration("headless").perform(context)
    robot_controller = LaunchConfiguration("robot_controller").perform(context)
    arm_prefix = LaunchConfiguration("arm_prefix").perform(context)
    use_rviz = LaunchConfiguration("use_rviz").perform(context)
    mjcf_variant = LaunchConfiguration("mjcf_variant").perform(context)

    description_share = get_package_share_directory("openarm_description")
    bringup_share = get_package_share_directory("openarm_mujoco_bringup")

    # --- 1. Resolve MuJoCo model path (self-contained MJCF, no wrapping needed) ---
    scene_file = _resolve_mjcf_path(description_share, mjcf_variant)

    # Determine whether this is a bimanual run from the chosen variant
    is_bimanual = mjcf_variant in ("bimanual_scene", "bimanual")

    # --- 2. Process v10.urdf.xacro (ros2_control=false → no hardware plugin) ---
    urdf_xacro_path = os.path.join(
        description_share, "urdf", "robot", "v10.urdf.xacro"
    )
    robot_urdf_str = xacro.process_file(
        urdf_xacro_path,
        mappings={
            "arm_type": "v10",
            "bimanual": "true" if is_bimanual else "false",
            "ros2_control": "false",
            "use_fake_hardware": "false",
            "can_interface": "can0",
            "arm_prefix": arm_prefix,
            "hand": "true",
            "ee_type": "openarm_hand",
        },
    ).toprettyxml(indent="  ")

    # --- 3. Inject ros2_control block before </robot> ---
    ros2_control_xml = _build_ros2_control_xml(scene_file, headless, is_bimanual)
    if "</robot>" in robot_urdf_str:
        robot_description_str = robot_urdf_str.replace(
            "</robot>", ros2_control_xml + "\n</robot>"
        )
    else:
        # Fallback: append at end
        robot_description_str = robot_urdf_str + ros2_control_xml

    robot_description = {"robot_description": robot_description_str}

    if is_bimanual:
        controllers_yaml = os.path.join(
            bringup_share, "config", "openarm_mujoco_bimanual_controllers.yaml"
        )
        trajectory_controllers = [
            "left_joint_trajectory_controller",
            "right_joint_trajectory_controller",
        ]
        gripper_controllers = [
            "left_gripper_effort_controller",
            "right_gripper_position_controller",
        ]
    else:
        controllers_yaml = os.path.join(
            bringup_share, "config", "openarm_mujoco_controllers.yaml"
        )
        trajectory_controllers = [robot_controller]
        gripper_controllers = ["gripper_effort_controller"]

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
    # Do NOT set name= here: the executable internally creates a node named
    # "controller_manager", and renaming it breaks the /controller_manager/*
    # services that spawner nodes rely on.
    #
    # The controllers_yaml must be passed here so controller_manager knows the
    # 'type' of each controller (required before spawner can load them).
    # controller_manager loads but does NOT auto-activate controllers from the
    # YAML; activation happens only when spawner calls switch_controller.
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

    # --- Controller spawners (delayed to allow control node to initialise) ---
    # Note: --param-file is NOT passed to spawner. The controllers_yaml is already
    # loaded by ros2_control_node, so controller_manager already knows each
    # controller's 'type'. Spawner only needs the controller name and CM address.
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

    # --- Optional RViz ---
    if use_rviz == "true":
        rviz_config = os.path.join(description_share, "rviz", "arm_only.rviz")
        rviz_args = ["-d", rviz_config] if os.path.exists(rviz_config) else []
        nodes.append(
            Node(
                package="rviz2",
                executable="rviz2",
                name="rviz2",
                output="log",
                arguments=rviz_args,
                parameters=[{"use_sim_time": True}],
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
            "robot_controller",
            default_value="joint_trajectory_controller",
            choices=["joint_trajectory_controller", "forward_effort_controller"],
            description="Arm controller to load (single arm only).",
        ),
        DeclareLaunchArgument(
            "arm_prefix",
            default_value="",
            description=(
                "Joint name prefix. Must match the prefix in the MJCF. "
                "Leave empty for the default single-arm setup."
            ),
        ),
        DeclareLaunchArgument(
            "use_rviz",
            default_value="true",
            description="Launch RViz2 for visualisation.",
        ),
        DeclareLaunchArgument(
            "mjcf_variant",
            default_value="openarm_scene",
            choices=["openarm_scene", "openarm", "bimanual_scene", "bimanual"],
            description=(
                "Which MJCF file to load. "
                "'openarm_scene': single arm + floor/lighting (default). "
                "'openarm': single arm only. "
                "'bimanual_scene': dual arm + floor/lighting. "
                "'bimanual': dual arm only."
            ),
        ),
    ]

    return LaunchDescription(
        declared_arguments + [OpaqueFunction(function=launch_setup)]
    )
