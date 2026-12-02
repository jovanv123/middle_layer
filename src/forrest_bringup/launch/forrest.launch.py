import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory("forrest_bringup")
    with open(os.path.join(share, "urdf", "forrest.urdf")) as f:
        robot_description = f.read()
    controllers_yaml = os.path.join(share, "config", "controllers.yaml")

    return LaunchDescription([
        # Publishes the URDF on /robot_description (+ TF); controller_manager reads it from there.
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[{"robot_description": robot_description}]),

        Node(package="controller_manager", executable="ros2_control_node",
             parameters=[controllers_yaml], output="screen"),

        Node(package="controller_manager", executable="spawner",
             arguments=["joint_state_broadcaster", "imu_sensor_broadcaster", "policy_controller"]),
    ])
