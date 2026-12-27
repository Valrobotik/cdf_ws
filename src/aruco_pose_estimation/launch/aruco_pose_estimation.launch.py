# Lifecycle-ordered ArUco pipeline:
#   detector -> calibrator -> box localizer -> robot localizer -> visualizer
# The calibrator's activation blocks until the reference tags are calibrated, so
# downstream nodes are not activated before map -> camera_link exists.  No
# fixed delays are used.
import os

import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import LifecycleNode, Node
from launch_ros.substitutions import FindPackageShare


def _params_for(config, keys, overrides=None):
    params = {key: config[key] for key in keys if key in config}
    if overrides:
        params.update(overrides)
    return params


def generate_launch_description():
    aruco_params_file = os.path.join(
        get_package_share_directory('aruco_pose_estimation'),
        'config',
        'aruco_parameters.yaml',
    )
    with open(aruco_params_file, 'r') as file:
        config = yaml.safe_load(file)['/aruco_node']['ros__parameters']

    sim = LaunchConfiguration('sim')
    rviz = LaunchConfiguration('rviz')
    autostart = LaunchConfiguration('autostart')
    marker_size = LaunchConfiguration('marker_size')
    aruco_dictionary_id = LaunchConfiguration('aruco_dictionary_id')
    image_topic = LaunchConfiguration('image_topic')
    use_depth_input = LaunchConfiguration('use_depth_input')
    depth_image_topic = LaunchConfiguration('depth_image_topic')
    camera_info_topic = LaunchConfiguration('camera_info_topic')
    camera_frame = LaunchConfiguration('camera_frame')
    detected_markers_topic = LaunchConfiguration('detected_markers_topic')
    markers_visualization_topic = LaunchConfiguration('markers_visualization_topic')
    output_image_topic = LaunchConfiguration('output_image_topic')
    detection_max_width = LaunchConfiguration('detection_max_width')
    detection_adaptive_thresh_max = LaunchConfiguration('detection_adaptive_thresh_max')

    detector_keys = [
        'marker_size', 'aruco_dictionary_id', 'use_depth_input', 'image_topic',
        'depth_image_topic', 'camera_info_topic', 'camera_frame',
        'detected_markers_topic', 'detection_max_width',
        'detection_adaptive_thresh_max',
    ]
    calibrator_keys = [
        'detected_markers_topic', 'camera_info_topic', 'camera_frame', 'map_frame',
        'camera_link_frame', 'calibrate_on_start', 'calibration_frames',
        'max_reprojection_error_px', 'reference_tag_ids', 'reference_tag_x',
        'reference_tag_y', 'table_frame', 'table_width', 'table_height',
    ]
    boxes_keys = [
        'detected_markers_topic', 'boxes_topic', 'map_frame', 'box_marker_ids',
        'box_tag_to_center', 'box_tag_min_normal_z', 'box_cluster_distance',
        'box_tag_long_axis', 'min_track_frames',
        'track_match_distance', 'track_timeout',
    ]
    robot_keys = [
        'detected_markers_topic', 'map_frame', 'robot_tag_id', 'robot_tag_frame',
        'robot_base_frame', 'robot_ground_frame', 'robot_tag_yaw_offset',
        'robot_pose_xy_variance', 'robot_pose_yaw_variance',
        'set_ekf_pose_on_first',
    ]
    visualizer_keys = [
        'image_topic', 'camera_info_topic', 'detected_markers_topic',
        'markers_visualization_topic', 'output_image_topic',
    ]

    detector_parameters = _params_for(config, detector_keys, {
        'marker_size': marker_size,
        'aruco_dictionary_id': aruco_dictionary_id,
        'use_depth_input': use_depth_input,
        'image_topic': image_topic,
        'depth_image_topic': depth_image_topic,
        'camera_info_topic': camera_info_topic,
        'camera_frame': camera_frame,
        'detected_markers_topic': detected_markers_topic,
        'detection_max_width': detection_max_width,
        'detection_adaptive_thresh_max': detection_adaptive_thresh_max,
        'use_sim_time': sim,
    })
    detector = LifecycleNode(
        package='aruco_pose_estimation',
        executable='aruco_detector_cpp',
        name='aruco_detector',
        namespace='',
        parameters=[detector_parameters],
        output='screen',
        emulate_tty=True,
    )
    calibrator = LifecycleNode(
        package='aruco_pose_estimation',
        executable='aruco_calibrator.py',
        name='aruco_calibrator',
        namespace='',
        parameters=[
            _params_for(config, calibrator_keys, {
                'detected_markers_topic': detected_markers_topic,
                'camera_info_topic': camera_info_topic,
                'camera_frame': camera_frame,
                'use_sim_time': sim,
            }),
        ],
        output='screen',
        emulate_tty=True,
    )
    boxes = LifecycleNode(
        package='aruco_pose_estimation',
        executable='aruco_boxes.py',
        name='aruco_boxes',
        namespace='',
        parameters=[
            _params_for(config, boxes_keys, {
                'detected_markers_topic': detected_markers_topic,
                'use_sim_time': sim,
            }),
        ],
        output='screen',
        emulate_tty=True,
    )
    robot = LifecycleNode(
        package='aruco_pose_estimation',
        executable='aruco_robot.py',
        name='aruco_robot',
        namespace='',
        parameters=[
            _params_for(config, robot_keys, {
                'detected_markers_topic': detected_markers_topic,
                'use_sim_time': sim,
            }),
        ],
        output='screen',
        emulate_tty=True,
    )
    visualizer = LifecycleNode(
        package='aruco_pose_estimation',
        executable='aruco_visualizer.py',
        name='aruco_visualizer',
        namespace='',
        parameters=[
            _params_for(config, visualizer_keys, {
                'image_topic': image_topic,
                'camera_info_topic': camera_info_topic,
                'detected_markers_topic': detected_markers_topic,
                'markers_visualization_topic': markers_visualization_topic,
                'output_image_topic': output_image_topic,
                'use_sim_time': sim,
            }),
        ],
        output='screen',
        emulate_tty=True,
    )

    rviz_file = PathJoinSubstitution([
        FindPackageShare('aruco_pose_estimation'), 'rviz', 'cam_detect.rviz'])

    rviz2_node = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', rviz_file],
        parameters=[{'use_sim_time': sim}],
        condition=IfCondition(rviz),
    )

    aruco_lifecycle_manager = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_aruco',
        output='screen',
        parameters=[{
            'use_sim_time': sim,
            'autostart': autostart,
            'bond_timeout': 0.0,
            'service_timeout': 120.0,
            'node_names': [
                'aruco_detector',
                'aruco_calibrator',
                'aruco_boxes',
                'aruco_robot',
                'aruco_visualizer',
            ],
        }],
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'marker_size', default_value=str(config['marker_size']),
            description='Size of the aruco marker in meters'),
        DeclareLaunchArgument(
            'aruco_dictionary_id', default_value=config['aruco_dictionary_id'],
            description='ID of the aruco dictionary to use'),
        DeclareLaunchArgument(
            'image_topic', default_value=config['image_topic'],
            description='Name of the image RGB topic to subscribe to'),
        DeclareLaunchArgument(
            'use_depth_input', default_value=str(config['use_depth_input']),
            choices=['true', 'false', 'True', 'False'],
            description='Use depth input for pose estimation'),
        DeclareLaunchArgument(
            'depth_image_topic', default_value=config['depth_image_topic'],
            description='Name of the depth image topic to subscribe to'),
        DeclareLaunchArgument(
            'camera_info_topic', default_value=config['camera_info_topic'],
            description='Name of the camera info topic to subscribe to'),
        DeclareLaunchArgument(
            'camera_frame', default_value=config['camera_frame'],
            description='Name of the camera frame where the estimated pose will be'),
        DeclareLaunchArgument(
            'detected_markers_topic', default_value=config['detected_markers_topic'],
            description='Name of the topic to publish the detected markers messages'),
        DeclareLaunchArgument(
            'markers_visualization_topic',
            default_value=config['markers_visualization_topic'],
            description='Name of the topic to publish the markers PoseArray'),
        DeclareLaunchArgument(
            'output_image_topic', default_value=config['output_image_topic'],
            description='Name of the topic to publish the annotated image'),
        DeclareLaunchArgument(
            'detection_max_width',
            default_value=str(config['detection_max_width']),
            description='Maximum width of the image passed to ArUco detection'),
        DeclareLaunchArgument(
            'detection_adaptive_thresh_max',
            default_value=str(config['detection_adaptive_thresh_max']),
            description='Maximum adaptive threshold window used by ArUco detection'),
        DeclareLaunchArgument(
            'sim', default_value='false',
            choices=['true', 'false', 'True', 'False'],
            description='Use the Gazebo clock and simulation if true'),
        DeclareLaunchArgument(
            'rviz', default_value='true',
            choices=['true', 'false', 'True', 'False'],
            description='Launch RViz alongside the ArUco nodes'),
        DeclareLaunchArgument(
            'autostart', default_value='true',
            choices=['true', 'false', 'True', 'False'],
            description='Automatically configure and activate the ArUco lifecycle nodes'),

        detector,
        calibrator,
        boxes,
        robot,
        visualizer,
        aruco_lifecycle_manager,
        rviz2_node,
    ])
