from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, TimerAction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    sim = LaunchConfiguration('sim')
    params_file = LaunchConfiguration('params_file')
    map_yaml_file = LaunchConfiguration('map')
    autostart = LaunchConfiguration('autostart')
    keepout_mask_file = LaunchConfiguration('keepout_mask')

    default_params_file = PathJoinSubstitution(
        [FindPackageShare('bnav'), 'config', 'nav2_params.yaml'])
    default_map_file = PathJoinSubstitution(
        [FindPackageShare('bnav'), 'maps', 'map.yaml'])
    default_keepout_mask_file = PathJoinSubstitution(
        [FindPackageShare('bnav'), 'maps', 'keepout_mask.yaml'])
    default_bt_xml = PathJoinSubstitution(
        [FindPackageShare('bnav'), 'bt', 'navigate_to_pose_no_clear.xml'])
    default_through_bt_xml = PathJoinSubstitution(
        [FindPackageShare('bnav'), 'bt', 'navigate_through_poses_no_clear.xml'])

    remappings = [('/tf', 'tf'), ('/tf_static', 'tf_static')]

    def nav_node(package, executable, name, extra_remappings=()):
        return Node(
            package=package,
            executable=executable,
            name=name,
            output='screen',
            parameters=[params_file, {'use_sim_time': sim}],
            remappings=remappings + list(extra_remappings),
        )

    lifecycle_nodes = [
        'map_server',
        'keepout_filter_mask_server',
        'keepout_costmap_filter_info_server',
        'controller_server',
        'smoother_server',
        'planner_server',
        'behavior_server',
        'velocity_smoother',
        'collision_monitor',
        'waypoint_follower',
    ]

    return LaunchDescription([
        DeclareLaunchArgument(
            'sim', default_value='false',
            description='Use the Gazebo clock and simulation if true'),
        DeclareLaunchArgument(
            'params_file', default_value=default_params_file,
            description='Full path to the nav2 params file'),
        DeclareLaunchArgument(
            'map', default_value=default_map_file,
            description='Full path to the static map yaml file'),
        DeclareLaunchArgument(
            'keepout_mask', default_value=default_keepout_mask_file,
            description='Full path to the keepout mask yaml file'),
        DeclareLaunchArgument(
            'autostart', default_value='true',
            description='Automatically bring nodes to the active state'),

        Node(
            package='nav2_map_server',
            executable='map_server',
            name='map_server',
            output='screen',
            parameters=[
                params_file,
                {'yaml_filename': map_yaml_file, 'use_sim_time': sim},
            ],
            remappings=remappings,
        ),
        Node(
            package='nav2_map_server',
            executable='map_server',
            name='keepout_filter_mask_server',
            output='screen',
            parameters=[
                params_file,
                {'yaml_filename': keepout_mask_file, 'use_sim_time': sim},
            ],
            remappings=remappings,
        ),
        nav_node(
            'nav2_map_server', 'costmap_filter_info_server',
            'keepout_costmap_filter_info_server'),
        nav_node(
            'nav2_controller', 'controller_server', 'controller_server',
            [('cmd_vel', 'cmd_vel_nav')]),
        nav_node('nav2_smoother', 'smoother_server', 'smoother_server'),
        nav_node('nav2_planner', 'planner_server', 'planner_server'),
        nav_node(
            'nav2_behaviors', 'behavior_server', 'behavior_server',
            [('cmd_vel', 'cmd_vel_nav')]),
        nav_node(
            'nav2_velocity_smoother', 'velocity_smoother', 'velocity_smoother',
            [('cmd_vel', 'cmd_vel_nav')]),
        nav_node(
            'nav2_collision_monitor', 'collision_monitor', 'collision_monitor'),
        Node(
            package='nav2_bt_navigator',
            executable='bt_navigator',
            name='bt_navigator',
            output='screen',
            parameters=[
                params_file,
                {
                    'use_sim_time': sim,
                    'default_nav_to_pose_bt_xml': default_bt_xml,
                    'default_nav_through_poses_bt_xml': default_through_bt_xml,
                },
            ],
            remappings=remappings,
        ),
        nav_node(
            'nav2_waypoint_follower', 'waypoint_follower', 'waypoint_follower'),

        # One lifecycle manager for every server this stack starts. The
        # optional route/collision/docking/following servers are deliberately
        # not launched: this robot does not use them, and a stuck optional
        # server blocks the entire Nav2 lifecycle.
        Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager_nav2',
            output='screen',
            parameters=[{
                'use_sim_time': sim,
                'autostart': autostart,
                'node_names': lifecycle_nodes,
            }],
        ),
        TimerAction(
            period=10.0,
            actions=[Node(
                package='nav2_lifecycle_manager',
                executable='lifecycle_manager',
                name='lifecycle_manager_bt',
                output='screen',
                parameters=[{
                    'use_sim_time': sim,
                    'autostart': autostart,
                    'node_names': ['bt_navigator'],
                }],
            )],
        ),
    ])
