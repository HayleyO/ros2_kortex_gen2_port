# Copyright (c) 2023 PickNik, Inc.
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
#
# Adapted from kinova_gen3_7dof_robotiq_2f_85_moveit_config/launch/robot.launch.py
# Original: Kinovarobotics/ros2_kortex (Apache 2.0)
# Modifications: AABL Lab
#   - j2s7s300 arm (Gen2 USB, no robot_ip)
#   - No fault_controller, no twist_controller
#   - gripper_com_port arg for serial Robotiq
import pprint

import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
from moveit_configs_utils import MoveItConfigsBuilder



def launch_setup(context, *args, **kwargs):
    use_fake_hardware = LaunchConfiguration("use_fake_hardware")
    launch_rviz = LaunchConfiguration("launch_rviz")
    use_sim_time = LaunchConfiguration("use_sim_time")
    gripper_com_port = LaunchConfiguration("gripper_com_port")
    use_gripper = LaunchConfiguration("use_gripper")

    launch_arguments = {
        "use_fake_hardware": use_fake_hardware,
        "gripper": "" if use_gripper.perform(context) == "none" else use_gripper.perform(context),
        "gripper_joint_name": "robotiq_85_left_knuckle_joint",
        "gripper_com_port": gripper_com_port,
    }


    moveit_config = (
        MoveItConfigsBuilder(
            "j2s7s300", package_name="kinova_j2s7s300_moveit_config"
        )
        .robot_description(
            file_path="config/j2s7s300.urdf.xacro",
            mappings=launch_arguments,
        )
        .robot_description_semantic(file_path="config/j2s7s300.srdf")
        .robot_description_kinematics(file_path="config/kinematics.yaml")
        .trajectory_execution(file_path="config/moveit_controllers.yaml")
        .planning_scene_monitor(
            publish_robot_description=True,
            publish_robot_description_semantic=True,
        )
        .planning_pipelines(default_planning_pipeline="ompl", pipelines=["ompl", "pilz_industrial_motion_planner"])
        .joint_limits(file_path="config/joint_limits.yaml")
        .to_moveit_configs()
    )

    #pprint.pprint(moveit_config.to_dict())


    moveit_config.moveit_cpp.update(
        {"use_sim_time": use_sim_time.perform(context) == "true"}
    )
    
    move_group_params = moveit_config.to_dict()
    # Fix Jazzy MoveItConfigsBuilder bug: planning_pipeline.pipeline_names must be string array
    if "planning_pipelines" in move_group_params:
        pp = move_group_params["planning_pipelines"]
        if isinstance(pp, dict) and "pipeline_names" in pp:
            if isinstance(pp["pipeline_names"], str):
                pp["pipeline_names"] = pp["pipeline_names"].split()

    move_group_node = Node(
        package="moveit_ros_move_group",
        executable="move_group",
        output="screen",
        parameters=[move_group_params],
    )

    # Static TF: world → link_base
    static_tf = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="static_transform_publisher",
        output="log",
        arguments=["--frame-id", "world", "--child-frame-id", "link_base"],
    )

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="both",
        parameters=[moveit_config.robot_description],
    )

    ros2_controllers_path = os.path.join(
        get_package_share_directory("kinova_j2s7s300_moveit_config"),
        "config",
        "ros2_controllers.yaml",
    )

    ros2_control_node = Node(
        package="controller_manager",
        executable="ros2_control_node",
        parameters=[ros2_controllers_path],
        remappings=[("/controller_manager/robot_description", "/robot_description")],
        output="both",
    )

    joint_state_broadcaster_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["joint_state_broadcaster", "--controller-manager", "/controller_manager"],
    )

    robot_traj_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["joint_trajectory_controller", "-c", "/controller_manager"],
    )

    robot_hand_controller_spawner = Node(
            package="controller_manager",
            executable="spawner",
            arguments=["robotiq_gripper_controller", "--inactive", "-c", "/controller_manager"],
            condition=IfCondition(
                PythonExpression(["'", use_gripper.perform(context), "' not in ['', 'none']"])
            ),
        )

    rviz_config_file = os.path.join(
        get_package_share_directory("kinova_j2s7s300_moveit_config"),
        "config",
        "moveit.rviz",
    )

    rviz_node = Node(
        package="rviz2",
        condition=IfCondition(launch_rviz),
        executable="rviz2",
        name="rviz2_moveit",
        output="log",
        arguments=["-d", rviz_config_file],
        parameters=[
            moveit_config.robot_description,
            moveit_config.robot_description_semantic,
            moveit_config.robot_description_kinematics,
            moveit_config.planning_pipelines,
            moveit_config.joint_limits,
        ],
    )

    delay_rviz_after_joint_state_broadcaster_spawner = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=joint_state_broadcaster_spawner,
            on_exit=[rviz_node],
        ),
        condition=IfCondition(launch_rviz),
    )

    return [
        ros2_control_node,
        robot_state_publisher,
        static_tf,
        joint_state_broadcaster_spawner,
        delay_rviz_after_joint_state_broadcaster_spawner,
        robot_traj_controller_spawner,
        robot_hand_controller_spawner,
        move_group_node,
    ]


def generate_launch_description():
    declared_arguments = []
    declared_arguments.append(
        DeclareLaunchArgument(
            "use_fake_hardware",
            default_value="false",
            description="Start robot with fake hardware mirroring command to its states.",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "gripper_com_port",
            default_value="/dev/robotiq",
            description="Serial port for the Robotiq gripper.",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "use_sim_time",
            default_value="false",
            description="Use simulated clock.",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "launch_rviz",
            default_value="true",
            description="Launch RViz with MoveIt plugin?",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "use_gripper",
            default_value="robotiq_2f_85",
            description="Gripper to attach. Pass empty string to disable.",
        )
    )
    return LaunchDescription(declared_arguments + [OpaqueFunction(function=launch_setup)])
