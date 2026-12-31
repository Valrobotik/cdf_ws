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
    box_offset = LaunchConfiguration('box_offset')
    box_yaw = LaunchConfiguration('box_yaw')
    box_seed = LaunchConfiguration('box_seed')

    robot_launch = PathJoinSubstitution([FindPackageShare('cdf_bringup'), 'launch', 'robot.launch.py'])
    gz_launch_path = PathJoinSubstitution([FindPackageShare('ros_gz_sim'), 'launch', 'gz_sim.launch.py'])
    world_file = PythonExpression(
        ["'world_light.sdf' if '", stones, "' == 'light' else 'world.sdf'"])
    world_path = PathJoinSubstitution(
        [FindPackageShare('cdf_bringup'), world_file])
    bridge_cfg_path = PathJoinSubstitution([FindPackageShare('cdf_bringup'), 'config', 'ros_gz_example_bridge.yaml'])
    controllers_cfg = PathJoinSubstitution([FindPackageShare('cdf_bringup'), 'config', 'controllers.yaml'])
    jitter_world_path = '/tmp/cdf_world_jitter.sdf'

    joint_state_broadcaster_spawner = Node(
        package='cdf_bringup', executable='spawner_retry',
        arguments=['joint_state_broadcaster',
                   '--param-file', controllers_cfg,
                   '--controller-manager-timeout', '10',
                   '--switch-timeout', '120'])

    mecanum_drive_controller_spawner = Node(
        package='cdf_bringup', executable='spawner_retry',
        arguments=['mecanum_drive_controller',
                   '--param-file', controllers_cfg,
                   '--controller-manager-timeout', '10',
                   '--switch-timeout', '10',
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
    world_generator = Node(
        package='cdf_bringup',
        executable='jitter_world.py',
        output='screen',
        arguments=[world_path, jitter_world_path, box_offset, box_yaw, box_seed],
    )
    spawn_sim_after_world = RegisterEventHandler(
        OnProcessExit(
            target_action=world_generator,
            on_exit=[
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(gz_launch_path),
                    launch_arguments={
                        'gz_args': [jitter_world_path, ' -r -s --headless-rendering'],
                        'on_exit_shutdown': 'True'
                    }.items(),
                ),
                spawn_robot,
            ],
        )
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
        DeclareLaunchArgument(
            'box_offset', default_value='0.05',
            description='Maximum box-stack radial offset (2.5-5 cm with default)'),
        DeclareLaunchArgument(
            'box_yaw', default_value='0.05',
            description='Maximum absolute stack yaw jitter in radians (default 2.9 deg)'),
        DeclareLaunchArgument(
            'box_seed', default_value='0',
            description='Seed for box jitter; 0 chooses a fresh seed'),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(robot_launch),
            launch_arguments={'sim': 'true', 'rviz': rviz}.items(),
        ),
        world_generator,
        spawn_sim_after_world,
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
