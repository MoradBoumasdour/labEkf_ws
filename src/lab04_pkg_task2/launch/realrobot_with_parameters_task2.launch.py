from launch_ros.actions import Node
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import PathJoinSubstitution, LaunchConfiguration
from launch_ros.substitutions import FindPackageShare

def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time')
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),

        Node(
        package='lab04_pkg_task2',
        executable='ekfNode',
        name='ekfNode',
        parameters=[PathJoinSubstitution([
            FindPackageShare('lab04_pkg_task2'), 'config', 'params_realrobot.yaml']),
            {'use_sim_time': use_sim_time},
        ],
        ),
        
    ])