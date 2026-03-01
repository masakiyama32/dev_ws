import os
import yaml
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.substitutions import Command, FindExecutable, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
from ament_index_python.packages import get_package_share_directory

# YAMLファイルを辞書として読み込むヘルパー関数
def load_yaml(package_name, file_path):
    package_path = get_package_share_directory(package_name)
    absolute_file_path = os.path.join(package_path, file_path)
    
    try:
        with open(absolute_file_path, 'r') as file:
            return yaml.safe_load(file)
    except EnvironmentError: # parent of IOError, OSError *and* WindowsError where available
        return None

def generate_launch_description():
    # --- パス定義 ---
    xarm_description_share = FindPackageShare("xarm_description")
    xarm_moveit_config_share = FindPackageShare("xarm_moveit_config")

    # 1. URDFの生成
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

    # 2. SRDFの生成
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

    # 3. Kinematics設定の読み込み (修正ポイント: Pythonで読み込んで辞書にする)
    # あなたの環境に合わせて config/xarm7/kinematics.yaml を指定
    kinematics_content = load_yaml("xarm_moveit_config", "config/xarm7/kinematics.yaml")
    
    # MoveItは "robot_description_kinematics" という名前空間の下に値を期待します
    robot_description_kinematics = {"robot_description_kinematics": kinematics_content}

    # --- ノード起動 ---
    demo_node = Node(
        package="xarm7_demo",
        executable="demo_node",
        output="screen",
        # 【重要】ここを追加：左側の名前を右側の実際に存在するトピック名に置き換える
        remappings=[
            ('joint_trajectory_controller/joint_trajectory', '/xarm7_traj_controller/joint_trajectory'),
        ],
        parameters=[
            robot_description,
            robot_description_semantic,
            robot_description_kinematics, # パスではなく辞書を渡す
            {"use_sim_time": True},
        ],
    )

    return LaunchDescription([
        demo_node,
    ])