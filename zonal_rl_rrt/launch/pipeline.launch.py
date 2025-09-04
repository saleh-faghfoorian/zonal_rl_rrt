from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='zonal_rl_rrt',
            executable='zone_partitioning_node',
            name='zone_partitioning',
            output='screen',
            parameters=[{'input_map': '/path/to/input_map.npy'}],
        ),
        Node(
            package='zonal_rl_rrt',
            executable='value_iteration_node',
            name='value_iteration',
            output='screen',
        ),
        Node(
            package='zonal_rl_rrt',
            executable='subgoal_generator_node',
            name='subgoal_generator',
            output='screen',
        ),
        Node(
            package='zonal_rl_rrt',
            executable='motion_planner_node',
            name='motion_planner',
            output='screen',
        ),
    ])
