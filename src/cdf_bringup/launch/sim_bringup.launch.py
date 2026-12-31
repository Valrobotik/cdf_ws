"""Start the whole simulation / logic stack with lifecycle-based readiness.

Everything is launched at once.  ``stack_supervisor`` waits for the
controllers and the camera, then activates the ArUco and Nav2 lifecycle
managers.  ArUco activation includes calibration.  When the
supervisor exits successfully the mission runner is started.
"""

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, IncludeLaunchDescription, LogInfo,
    RegisterEventHandler)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (
    LaunchConfiguration, PathJoinSubstitution, PythonExpression)
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    sim = LaunchConfiguration('sim')
    stones = LaunchConfiguration('stones')
    mission = LaunchConfiguration('mission')
    drop_locations = LaunchConfiguration('drop_locations')
    box_policy = LaunchConfiguration('box_policy')
    rviz = LaunchConfiguration('rviz')
    image_view = LaunchConfiguration('image_view')
    box_offset = LaunchConfiguration('box_offset')
    box_yaw = LaunchConfiguration('box_yaw')
    box_seed = LaunchConfiguration('box_seed')

    cdf_bringup = FindPackageShare('cdf_bringup')
    bnav = FindPackageShare('bnav')
    aruco = FindPackageShare('aruco_pose_estimation')

    supervisor = Node(
        package='cdf_bringup',
        executable='stack_supervisor.py',
        name='stack_supervisor',
        output='screen',
        parameters=[{
            # Startup orchestration uses wall time; it must not depend on the
            # simulator clock being available before the controllers.
            'use_sim_time': False,
            'aruco_manager': '/lifecycle_manager_aruco',
            'nav2_manager': '/lifecycle_manager_nav2',
        }],
    )

    alternate_mission = Node(
        package='bnav',
        executable='alternate_goals_mission',
        name='alternate_goals_mission',
        output='screen',
        condition=IfCondition(
            PythonExpression(["'", mission, "' == 'alternate'"])),
        parameters=[{'use_sim_time': sim}],
    )

    box_mission = Node(
        package='bnav',
        executable='alternate_goals_mission',
        name='box_mission',
        output='screen',
        condition=IfCondition(
            PythonExpression(["'", mission, "' == 'box'"])),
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
    )

    def start_mission(event, context):
        """Start the runner only if the supervisor reported success."""
        if event.returncode != 0:
            return []
        return [
            LogInfo(msg='Stack ready: starting the mission runner'),
            alternate_mission,
            box_mission,
            Node(
                package='rqt_image_view',
                executable='rqt_image_view',
                name='camera_view',
                arguments=['/mcc/camera/image_raw'],
                output='screen',
                condition=IfCondition(image_view),
            ),
        ]

    return LaunchDescription([
        DeclareLaunchArgument(
            'sim', default_value='true',
            description='Use the Gazebo simulation'),
        DeclareLaunchArgument(
            'stones', default_value='full',
            choices=['full', 'light'],
            description='Stone layout: full (10 stacks) or light (4 stacks)'),
        DeclareLaunchArgument(
            'mission', default_value='box',
            choices=['alternate', 'box', 'none'],
            description='Mission started when the stack is ready'),
        DeclareLaunchArgument(
            'drop_locations',
            default_value=(
                'table;0.25,0.4,0;0.25,1.6,0;0.7,0.55,0.785398;'
                '0.85,1.0,1.570796;0.7,1.45,-0.785398'),
            description='Semicolon-separated table-frame depots: x,y,yaw;...'),
        DeclareLaunchArgument(
            'box_policy',
            default_value=PathJoinSubstitution(
                [FindPackageShare('bnav'), 'config', 'box_priorities.yaml']),
            description='YAML pickup/deposit priority policy'),
        DeclareLaunchArgument(
            'rviz', default_value='true',
            description='Launch the Nav2 RViz view'),
        DeclareLaunchArgument(
            'image_view', default_value='true',
            description='Launch rqt_image_view on the camera topic'),
        DeclareLaunchArgument(
            'box_offset', default_value='0.05',
            description='Maximum box-stack radial offset (2.5-5 cm with default)'),
        DeclareLaunchArgument(
            'box_yaw', default_value='0.05',
            description='Maximum box-stack yaw jitter in radians (default 2.9 deg)'),
        DeclareLaunchArgument(
            'box_seed', default_value='0',
            description='Box jitter seed; 0 chooses a fresh seed'),

        # Nav2 is launched with autostart disabled and without a mission.
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution(
                [bnav, 'launch', 'nav.launch.py'])),
            launch_arguments={
                'sim': sim,
                'mission': mission,
                'start_mission': 'false',
                'drop_locations': drop_locations,
                'box_policy': box_policy,
                'rviz': rviz,
                'autostart': 'false',
            }.items(),
        ),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution(
                [cdf_bringup, 'launch', 'bringup.launch.py'])),
            launch_arguments={
                'sim': sim,
                'stones': stones,
                'rviz': 'false',
                'box_offset': box_offset,
                'box_yaw': box_yaw,
                'box_seed': box_seed,
            }.items(),
        ),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution(
                [aruco, 'launch', 'aruco_pose_estimation.launch.py'])),
            launch_arguments={
                'sim': sim,
                'rviz': 'false',
                'autostart': 'false',
            }.items(),
        ),

        supervisor,

        # The supervisor only exits once the whole chain is ready, so this is
        # the "start the mission runner" event.
        RegisterEventHandler(
            OnProcessExit(
                target_action=supervisor,
                on_exit=start_mission,
            ),
        ),
    ])
