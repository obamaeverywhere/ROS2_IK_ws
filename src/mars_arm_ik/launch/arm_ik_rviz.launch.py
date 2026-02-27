from launch import LaunchDescription
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch.substitutions import PathJoinSubstitution
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    # CHANGE THIS filename to your actual URDF file name
    urdf_filename = "my_robot.urdf"

    desc_share = get_package_share_directory("my_robot_description")
    urdf_path = os.path.join(desc_share, "urdf", urdf_filename)

    with open(urdf_path, "r") as f:
        robot_description = f.read()

    rsp = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[{"robot_description": robot_description}],
        output="screen"
    )

    ik = Node(
        package="mars_arm_ik",
        executable="mars_arm_ik_node",
        output="screen",
        # optional parameters (you can remove these):
        parameters=[{
            "elbow_up": True,
            "keep_claw_level": True
        }]
    )

    rviz = Node(
        package="rviz2",
        executable="rviz2",
        output="screen"
    )

    return LaunchDescription([rsp, ik, rviz])
