#!/usr/bin/env python3
# launch/practice.launch.py
# xArm7の練習プログラムを起動するlaunchファイル

import os
import yaml
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.substitutions import Command, FindExecutable, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
from ament_index_python.packages import get_package_share_directory

def load_yaml(package_name, file_path):
    """YAMLファイルを辞書として読み込む"""
    package_path = get_package_share_directory(package_name)
    absolute_file_path = os.path.join(package_path, file_path)
    
    try:
        with open(absolute_file_path, 'r') as file:
            return yaml.safe_load(file)
    except EnvironmentError:
        return None

def generate_launch_description():
    # パッケージのパス取得
    xarm_description_share = FindPackageShare("xarm_description")
    xarm_moveit_config_share = FindPackageShare("xarm_moveit_config")

    # URDFの生成
    urdf_file_path = PathJoinSubstitution([
        xarm_description_share, "urdf", "xarm_device.urdf.xacro"
    ])

    robot_description_content = Command([
        FindExecutable(name="xacro"), " ", urdf_file_path,
        " robot_type:=xarm",
        " dof:=7",
        " add_gripper:=false",
        " hw_ns:=xarm",
        " ros2_control_plugin:=true",
    ])
    
    robot_description = {"robot_description": robot_description_content}

    # SRDFの生成
    srdf_file_path = PathJoinSubstitution([
        xarm_moveit_config_share, "srdf", "xarm.srdf.xacro"
    ])

    robot_description_semantic_content = Command([
        FindExecutable(name="xacro"), " ", srdf_file_path,
        " robot_type:=xarm",
        " dof:=7",
        " add_gripper:=false",
        " hw_ns:=xarm",
    ])
    
    robot_description_semantic = {"robot_description_semantic": robot_description_semantic_content}

    # Kinematics設定の読み込み
    kinematics_content = load_yaml("xarm_moveit_config", "config/xarm7/kinematics.yaml")
    robot_description_kinematics = {"robot_description_kinematics": kinematics_content}

    # Joint Limits設定の読み込み
    joint_limits_content = load_yaml("xarm_moveit_config", "config/xarm7/joint_limits.yaml")
    robot_description_planning = {"robot_description_planning": joint_limits_content}

    # OMPL Planning設定の読み込み
    ompl_planning_content = load_yaml("xarm_moveit_config", "config/xarm7/ompl_planning.yaml")
    # 修正：ompl名前空間の中に設定を入れる
    ompl_planning = {"ompl": ompl_planning_content}

    # Practice Nodeの起動
    practice_node = Node(
        package="xarm7_practice",
        executable="practice_node",
        output="screen",
        remappings=[
            ('joint_trajectory_controller/joint_trajectory', '/xarm7_traj_controller/joint_trajectory'),
        ],
        parameters=[
            robot_description,
            robot_description_semantic,
            robot_description_kinematics,
            robot_description_planning,
            ompl_planning_content,
            ompl_planning, # 修正後の辞書を渡す
            {"use_sim_time": True},
        ],
    )

    return LaunchDescription([
        practice_node,
    ])