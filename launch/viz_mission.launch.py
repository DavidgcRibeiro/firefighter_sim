from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package="firefighter_sim",
            executable="fire_markers",
            name="fire_markers",
            output="screen",
        ),
        Node(
            package="firefighter_sim",
            executable="drone_markers",
            name="drone_markers",
            parameters=[{"frame_id": "uav1/fixed_origin", "scale": 1.8}],
            output="screen",
        ),
    ])