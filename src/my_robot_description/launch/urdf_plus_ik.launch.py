import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

def generate_launch_description():
    desc_pkg = get_package_share_directory("my_robot_description")

    # 1) Include YOUR existing URDF launch (change this filename)
    urdf_launch_path = os.path.join(desc_pkg, "launch", "display.launch.py")

    # 2) Read the same URDF file (so we can pass robot_description to IK node too)
    urdf_path = os.path.join(desc_pkg, "urdf", "my_robot.urdf")  # <-- your actual URDF name

    with open(urdf_path, "r") as f:
        robot_description = f.read()

    # 3) Start IK node (KDL)
    ik = Node(
        package="my_robot_ik",
        executable="kdl_ik_node",
        output="screen",
        parameters=[{
            "robot_description": robot_description,
            "base_link": "base_link",
            "tip_link": "claw_link",
            "target_topic": "/ik_target_pose",
            "joint_states_topic": "/joint_states",
            "use_fixed_orientation": True,
            "fixed_roll": 0.0,
            "fixed_pitch": 0.0,
            "fixed_yaw": 0.0,
        }],
    )

    return LaunchDescription([
        IncludeLaunchDescription(PythonLaunchDescriptionSource(urdf_launch_path)),
        ik,
    ])