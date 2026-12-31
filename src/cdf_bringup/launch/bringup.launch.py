from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    sim = LaunchConfiguration('sim')
    rviz = LaunchConfiguration('rviz')
    stones = LaunchConfiguration('stones')
    box_offset = LaunchConfiguration('box_offset')
    box_yaw = LaunchConfiguration('box_yaw')
    box_seed = LaunchConfiguration('box_seed')

    sim_launch = PathJoinSubstitution([FindPackageShare('cdf_bringup'), 'launch', 'sim.launch.py'])
    hardware_launch = PathJoinSubstitution([FindPackageShare('cdf_bringup'), 'launch', 'hardware.launch.py'])

    return LaunchDescription([
        DeclareLaunchArgument(
            'sim',
            default_value='false',
            description='Run in Gazebo with gz_ros2_control (true) or on the real hardware (false)'),
        DeclareLaunchArgument(
            'rviz', default_value='true',
            description='Start rviz'),
        DeclareLaunchArgument(
            'stones', default_value='full',
            choices=['full', 'light'],
            description='Stone layout: full (10 stacks) or light (4 stacks)'),
        DeclareLaunchArgument(
            'box_offset', default_value='0.05',
            description='Maximum box-stack radial offset (2.5-5 cm with default)'),
        DeclareLaunchArgument(
            'box_yaw', default_value='0.05',
            description='Maximum box-stack yaw jitter in radians (default 2.9 deg)'),
        DeclareLaunchArgument(
            'box_seed', default_value='0',
            description='Box jitter seed; 0 chooses a fresh seed'),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(sim_launch),
            condition=IfCondition(sim),
            launch_arguments={'rviz': rviz, 'stones': stones, 'box_offset': box_offset, 'box_yaw': box_yaw, 'box_seed': box_seed}.items(),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(hardware_launch),
            condition=UnlessCondition(sim),
            launch_arguments={'rviz': rviz}.items(),
        ),
    ])
