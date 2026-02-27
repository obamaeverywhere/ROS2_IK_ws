import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    desc_pkg = get_package_share_directory("my_robot_description")
    urdf_path = os.path.join(desc_pkg, "urdf", "my_robot.urdf")

    with open(urdf_path, "r") as f:
        robot_description = f.read()

    rsp = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="screen",
        parameters=[{"robot_description": robot_description}],
    )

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

    rviz = Node(
        package="rviz2",
        executable="rviz2",
        output="screen",
    )

    return LaunchDescription([rsp, ik, rviz])