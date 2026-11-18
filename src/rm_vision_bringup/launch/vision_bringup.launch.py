import os
import sys
from ament_index_python.packages import get_package_share_directory
sys.path.append(os.path.join(get_package_share_directory('rm_vision_bringup'), 'launch'))


def generate_launch_description():

    from common import node_params, launch_params, robot_state_publisher, tracker_node
    from launch_ros.descriptions import ComposableNode
    from launch_ros.actions import ComposableNodeContainer, Node
    from launch.actions import TimerAction, Shutdown
    from launch import LaunchDescription

    camera_params_file = os.path.join(
        get_package_share_directory('hik_camera'), 
        'config', 
        'camera_params.yaml'
    )
    camera_info_url = 'package://hik_camera/config/camera_info.yaml'

    hik_camera_node = Node(
            package='hik_camera',
            executable='hik_camera_node',
            output='both',
            emulate_tty=True,
            parameters=[
                camera_params_file,
                {
                    'camera_info_url':camera_info_url,
                    'use_sensor_data_qos':False,
                }
            ],
        )

    detector_node = Node(
        package='armor_detector',
        executable='armor_detector_node',
        emulate_tty=True,
        output='both',
        parameters=[node_params],
        arguments=['--ros-args', '--log-level',
                   'armor_detector:='+launch_params['detector_log_level']],
    )

    config = os.path.join(
        get_package_share_directory('rm_serial_driver'), 'config', 'serial_driver.yaml')

    serial_driver_node = Node(
        package='rm_serial_driver',
        executable='rm_serial_driver_node',
        namespace='',
        output='screen',
        emulate_tty=True,
        parameters=[config],
    )

    delay_serial_node = TimerAction(
        period=1.5,
        actions=[serial_driver_node],
    )

    delay_tracker_node = TimerAction(
        period=2.0,
        actions=[tracker_node],
    )

    return LaunchDescription([
        robot_state_publisher,
        hik_camera_node,
        detector_node,
        delay_serial_node,
        delay_tracker_node,
    ])
