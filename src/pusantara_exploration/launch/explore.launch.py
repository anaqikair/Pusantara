from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('start_on_launch', default_value='false'),
        Node(
            package='pusantara_exploration',
            executable='frontier_explorer',
            name='frontier_explorer',
            output='screen',
            parameters=[{
                'map_topic': '/map',
                'start_on_launch': LaunchConfiguration('start_on_launch'),
                'min_frontier_size': 5,
                'min_goal_distance': 0.45,
                'max_goal_distance': 3.5,
                'robot_radius': 0.22,
                'goal_standoff': 0.25,
                'goal_timeout_sec': 90.0,
                'replan_period_sec': 2.0,
            }],
        ),
    ])
