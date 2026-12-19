import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    params_file = os.path.join(
        get_package_share_directory('armor_detector'),
        'config',
        'detector_params.yaml',
    )

    return LaunchDescription([
        Node(
            package='armor_detector',               # 包名
            executable='detector_node',             # 可执行文件名
            name='armor_detector',                  # ROS2 节点名
            output='screen',                        # 输出到终端
            emulate_tty=True,                       # 保持彩色日志
            parameters=[
                params_file
            ],
            arguments=[
                # 可选启动参数
                # '--ros-args', '--log-level', 'info'
            ]
        )
    ])
