import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory("firefighter_sim")

    return LaunchDescription([
        Node(package="firefighter_sim", executable="fire_markers",
             name="fire_markers", output="screen"),
        Node(package="firefighter_sim", executable="drone_markers",
             name="drone_markers",
             parameters=[{"frame_id": "uav1/fixed_origin", "scale": 1.8}],
             output="screen"),
        Node(package="firefighter_sim", executable="forest_markers",
             name="forest_markers", output="screen"),
        Node(package="tf2_ros", executable="static_transform_publisher",
             arguments=["--frame-id", "uav1/fixed_origin",
                        "--child-frame-id", "uav1/base_link"]),
        Node(package="firefighter_sim", executable="fake_drone", output="screen"),
        Node(package="firefighter_sim", executable="fire_simulator", output="screen"),
        Node(package="firefighter_sim", executable="firefighter_mission", output="screen"),
        Node(package="rviz2", executable="rviz2",
             arguments=["-d", os.path.join(share, "launch", "mission.rviz")]),
        Node(package="firefighter_sim", executable="fire_camera",
             name="fire_camera", output="screen"),
        Node(package="firefighter_sim", executable="fire_sensor", output="screen"),
    ])