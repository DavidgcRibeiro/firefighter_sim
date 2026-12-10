import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = get_package_share_directory("firefighter_sim")

    # Argumentos de launch (podem ser mudados na linha de comandos)
    growth_rate = LaunchConfiguration("growth_rate")
    max_fightable_size = LaunchConfiguration("max_fightable_size")
    approach_speed = LaunchConfiguration("approach_speed")

    return LaunchDescription([
        DeclareLaunchArgument(
            "growth_rate", default_value="0.1",
            description="Crescimento do raio do fogo (m/s)"),
        DeclareLaunchArgument(
            "max_fightable_size", default_value="3.0",
            description="Raio maximo (m) que o drone ainda tenta combater"),
        DeclareLaunchArgument(
            "approach_speed", default_value="4.0",
            description="Velocidade (m/s) a caminho do fogo depois de o detetar"),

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
        Node(package="firefighter_sim", executable="fire_simulator",
             parameters=[{
                 "growth_rate": ParameterValue(growth_rate, value_type=float),
                 "min_dist_from_base": 3.0,
                 "spawn_delay": 10.0,
             }],
             output="screen"),
        Node(package="firefighter_sim", executable="firefighter_mission",
             parameters=[{
                 "max_fightable_size": ParameterValue(
                     max_fightable_size, value_type=float),
                 "approach_speed": ParameterValue(
                     approach_speed, value_type=float),
             }],
             output="screen"),
        Node(package="rviz2", executable="rviz2",
             arguments=["-d", os.path.join(share, "launch", "mission.rviz")]),
        Node(package="firefighter_sim", executable="fire_camera",
             name="fire_camera", output="screen"),
        Node(package="firefighter_sim", executable="fire_sensor", output="screen"),
    ])