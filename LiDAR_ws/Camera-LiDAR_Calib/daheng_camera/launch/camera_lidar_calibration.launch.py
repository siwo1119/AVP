"""Daheng camera + VLP-16 extrinsic calibration.

Brings up the camera driver and multisensor_calibration's camera-LiDAR node.
The Velodyne driver is NOT started here -- run it separately:

    ros2 launch velodyne velodyne-all-nodes-VLP16-launch.py
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node

os.environ['RCUTILS_CONSOLE_OUTPUT_FORMAT'] = \
    '{time}: [{name}] [{severity}]\t{message}'

daheng_share = get_package_share_directory('daheng_camera')
calib_share = get_package_share_directory('multisensor_calibration')


def generate_launch_description():
    args = [
        # Which intrinsic set belongs to the camera that is plugged in.
        DeclareLaunchArgument(
            'calibration_file',
            default_value=os.path.join(daheng_share, 'config', 'cam2.yaml')),
        DeclareLaunchArgument('serial', default_value=''),
        DeclareLaunchArgument('camera_sensor_name', default_value='daheng_cam'),
        DeclareLaunchArgument('camera_frame_id', default_value='daheng_cam'),
        DeclareLaunchArgument('lidar_sensor_name', default_value='velodyne'),
        DeclareLaunchArgument('lidar_cloud_topic', default_value='/velodyne_points'),
        DeclareLaunchArgument(
            'target_config_file',
            default_value=PathJoinSubstitution(
                [calib_share, 'cfg', 'TargetWithCirclesAndAruco.yaml'])),
        DeclareLaunchArgument(
            'robot_ws_path',
            default_value=os.path.join(
                os.environ['HOME'], 'multisensor_calibration', 'daheng_vlp16')),
        # The image is published straight from the sensor, so it is still distorted.
        DeclareLaunchArgument('image_state', default_value='DISTORTED'),
        DeclareLaunchArgument('use_initial_guess', default_value='False'),
        DeclareLaunchArgument('save_observations', default_value='True'),
    ]

    camera = Node(
        package='daheng_camera',
        executable='camera_node',
        name='daheng_camera',
        namespace='daheng_cam',
        output='screen',
        parameters=[{
            'serial': LaunchConfiguration('serial'),
            'calibration_file': LaunchConfiguration('calibration_file'),
            'frame_id': LaunchConfiguration('camera_frame_id'),
        }],
    )

    calibration = Node(
        package='multisensor_calibration',
        executable='extrinsic_camera_lidar_calibration',
        namespace='calibration',
        output='screen',
        parameters=[{
            'target_config_file': LaunchConfiguration('target_config_file'),
            'robot_ws_path': LaunchConfiguration('robot_ws_path'),
            'lidar_sensor_name': LaunchConfiguration('lidar_sensor_name'),
            'lidar_cloud_topic': LaunchConfiguration('lidar_cloud_topic'),
            'camera_sensor_name': LaunchConfiguration('camera_sensor_name'),
            'camera_image_topic': '/daheng_cam/image_raw',
            'camera_info_topic': '/daheng_cam/camera_info',
            'is_stereo_camera': False,
            'image_state': LaunchConfiguration('image_state'),
            'base_frame_id': '',
            'use_initial_guess': LaunchConfiguration('use_initial_guess'),
            'save_observations': LaunchConfiguration('save_observations'),
            'use_sim_time': False,
        }],
    )

    return LaunchDescription(args + [camera, calibration])
