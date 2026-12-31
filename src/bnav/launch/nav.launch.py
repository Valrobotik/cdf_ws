from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch.conditions import IfCondition


def generate_launch_description():
    sim = LaunchConfiguration('sim')
    params_file = LaunchConfiguration('params_file')
    map_yaml_file = LaunchConfiguration('map')
    autostart = LaunchConfiguration('autostart')
    use_rviz = LaunchConfiguration('rviz')
    mission = LaunchConfiguration('mission')
    drop_locations = LaunchConfiguration('drop_locations')
    box_policy = LaunchConfiguration('box_policy')
    keepout_mask = LaunchConfiguration('keepout_mask')
    start_mission = LaunchConfiguration('start_mission')
    vacuum_stub = LaunchConfiguration('vacuum_stub')

    nav2_bringup_share = FindPackageShare('nav2_bringup')
    default_params_file = PathJoinSubstitution(
        [FindPackageShare('bnav'), 'config', 'nav2_params.yaml'])
    default_map_file = PathJoinSubstitution(
        [FindPackageShare('bnav'), 'maps', 'map.yaml'])
    default_keepout_mask_file = PathJoinSubstitution(
        [FindPackageShare('bnav'), 'maps', 'keepout_mask.yaml'])

    navigation_core_launch_path = PathJoinSubstitution(
        [FindPackageShare('bnav'), 'launch', 'navigation_core.launch.py'])
    rviz_launch_path = PathJoinSubstitution(
        [nav2_bringup_share, 'launch', 'rviz_launch.py'])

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
        DeclareLaunchArgument(
            'rviz', default_value='true',
            description='Launch the standard Nav2 RViz view alongside navigation'),
        DeclareLaunchArgument(
            'mission', default_value='alternate',
            choices=['alternate', 'box', 'none'],
            description='Mission to run after Nav2 starts'),
        DeclareLaunchArgument(
            'vacuum_stub', default_value='false',
            description='Start a test-only /vacuum/front stub (no real suction)'),
        DeclareLaunchArgument(
            'start_mission', default_value='true',
            description='Launch the mission runner (disabled when an external '
                        'supervisor starts it)'),
        DeclareLaunchArgument(
            'drop_locations',
            default_value='table;0.25,0.4,0;0.25,1.6,0;0.7,0.55,0.785398;0.85,1.0,1.570796;0.7,1.45,-0.785398',
            description='Semicolon-separated table-frame depots: x,y,yaw;...'),
        DeclareLaunchArgument(
            'box_policy',
            default_value=PathJoinSubstitution(
                [FindPackageShare('bnav'), 'config', 'box_priorities.yaml']),
            description='YAML pickup/deposit priority policy'),

        # One Nav2 lifecycle manager for the servers this robot uses. The
        # optional route/collision/docking/following servers are not started;
        # they are unused here and a stuck optional server blocks Nav2.
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(navigation_core_launch_path),
            launch_arguments={
                'sim': sim,
                'params_file': params_file,
                'map': map_yaml_file,
                'keepout_mask': keepout_mask,
                'autostart': autostart,
            }.items(),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(rviz_launch_path),
            condition=IfCondition(use_rviz),
            launch_arguments={
                # rviz_launch.py defaults to the 'navigation' namespace, while
                # this launch keeps the Nav2 nodes in the root namespace.
                'namespace': '',
                'use_sim_time': sim,
            }.items(),
        ),
        Node(
            package='bnav',
            executable='dynamic_footprint_node.py',
            name='dynamic_footprint',
            output='screen',
            parameters=[{'use_sim_time': sim}],
        ),
        Node(
            package='bnav',
            executable='box_obstacles_node.py',
            name='box_obstacles',
            output='screen',
            parameters=[
                PathJoinSubstitution(
                    [FindPackageShare('bnav'), 'config', 'box_obstacles.yaml']),
                {'use_sim_time': sim},
            ],
        ),
        # Started after the readiness chain (sim_bringup starts it from the
        # supervisor); no fixed delay is used.
        Node(
            package='bnav',
            executable='vacuum_stub.py',
            name='vacuum_stub',
            output='screen',
            condition=IfCondition(vacuum_stub),
            parameters=[{'use_sim_time': sim}],
        ),
        Node(
            package='bnav',
            executable='alternate_goals_mission',
            name='alternate_goals_mission',
            output='screen',
            condition=IfCondition(
                PythonExpression([
                    "'", start_mission, "' == 'true' and '",
                    mission, "' == 'alternate'"])),
            parameters=[{'use_sim_time': sim}],
        ),
        Node(
            package='bnav',
            executable='alternate_goals_mission',
            name='box_mission',
            output='screen',
            condition=IfCondition(
                PythonExpression([
                    "'", start_mission, "' == 'true' and '",
                    mission, "' == 'box'"])),
            parameters=[{
                'use_sim_time': sim,
                'bt_xml': PathJoinSubstitution(
                    [FindPackageShare('bnav'), 'bt', 'box_mission.xml']),
                'repeat': False,
                'drop_locations': drop_locations,
                'box_policy': box_policy,
                'plugin_libs': [
                    'nav2_navigate_to_pose_action_bt_node',
                    'nav2_drive_on_heading_bt_node',
                    'nav2_back_up_action_bt_node',
                    'box_mission_bt_nodes',
                ],
            }],
        ),
    ])
