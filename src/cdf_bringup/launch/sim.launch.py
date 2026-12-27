from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, IncludeLaunchDescription, RegisterEventHandler)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (
    LaunchConfiguration, PathJoinSubstitution, PythonExpression)
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    rviz = LaunchConfiguration('rviz')
    stones = LaunchConfiguration('stones')

    robot_launch = PathJoinSubstitution([FindPackageShare('cdf_bringup'), 'launch', 'robot.launch.py'])
    gz_launch_path = PathJoinSubstitution([FindPackageShare('ros_gz_sim'), 'launch', 'gz_sim.launch.py'])
    world_file = PythonExpression(
        ["'world_light.sdf' if '", stones, "' == 'light' else 'world.sdf'"])
    world_path = PathJoinSubstitution(
        [FindPackageShare('cdf_bringup'), world_file])
    bridge_cfg_path = PathJoinSubstitution([FindPackageShare('cdf_bringup'), 'config', 'ros_gz_example_bridge.yaml'])
    controllers_cfg = PathJoinSubstitution([FindPackageShare('cdf_bringup'), 'config', 'controllers.yaml'])

    joint_state_broadcaster_spawner = Node(
        package='controller_manager', executable='spawner',
        arguments=['joint_state_broadcaster',
                   '--param-file', controllers_cfg,
                   '--controller-manager-timeout', '180',
                   '--switch-timeout', '120'])

    mecanum_drive_controller_spawner = Node(
        package='controller_manager', executable='spawner',
        arguments=['mecanum_drive_controller',
                   '--param-file', controllers_cfg,
                   '--controller-manager-timeout', '180',
                   '--switch-timeout', '120',
                   '--controller-ros-args',
                   '-r /mecanum_drive_controller/reference:=/cmd_vel '
                   '-r /mecanum_drive_controller/odometry:=/odom '
                   '-r /mecanum_drive_controller/tf_odometry:=/tf'])

    # Start the robot with the built-in ros_gz_sim create process and start
    # the controller spawner when that process exits.  This is an event hook,
    # not a fixed startup delay, and avoids a second custom readiness node.
    spawn_robot = Node(
        package='ros_gz_sim',
        executable='create',
        output='screen',
        parameters=[{
            'topic': 'robot_description',
            'name': 'robot',
        }],
    )
    spawn_broadcaster_after_robot = RegisterEventHandler(
        OnProcessExit(
            target_action=spawn_robot,
            on_exit=[joint_state_broadcaster_spawner],
        )
    )
    spawn_mecanum_after_broadcaster = RegisterEventHandler(
        OnProcessExit(
            target_action=joint_state_broadcaster_spawner,
            on_exit=[mecanum_drive_controller_spawner],
        )
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'rviz', default_value='true',
            description='Start rviz'),
        DeclareLaunchArgument(
            'stones', default_value='full',
            choices=['full', 'light'],
            description='Stone layout: full (10 stacks, 30 stones) or light (4 stacks, 12 stones)'),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(robot_launch),
            launch_arguments={'sim': 'true', 'rviz': rviz}.items(),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(gz_launch_path),
            launch_arguments={
                'gz_args': [world_path, ' -r -s --headless-rendering'],
                'on_exit_shutdown': 'True'
            }.items(),
        ),
        spawn_robot,
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
            [PathJoinSubstitution([FindPackageShare('ros_gz_sim'),
                                   'launch',
                                   'gz_spawn_model.launch.py'])]),
            launch_arguments=[('topic', 'mcc/robot_description'),
                              ('entity_name', 'mcc_camera'),
                              ('x', '0.0'), ('y', '1.0'), ('z', '1.5'),
                              ('R', '0.0'), ('P', '1.1'), ('Y', '-1.57')],
        ),
        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            arguments=[
                '--ros-args',
                '-p',
                ['config_file:=', bridge_cfg_path]],
            parameters=[{'use_sim_time': True}],
        ),

        spawn_broadcaster_after_robot,
        spawn_mecanum_after_broadcaster,
    ])
