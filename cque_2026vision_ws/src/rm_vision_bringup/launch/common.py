# common.py

import os
import yaml
from ament_index_python.packages import get_package_share_directory
from launch.substitutions import Command, PythonExpression
from launch_ros.actions import Node

# Load launch parameters safely
launch_params_path = os.path.join(
    get_package_share_directory('rm_vision_bringup'),
    'config',
    'launch_params.yaml'
)
with open(launch_params_path, 'r') as f:
    launch_params = yaml.safe_load(f)

urdf_file = os.path.join(
    get_package_share_directory('rm_gimbal_description'),
    'urdf',
    'rm_gimbal.urdf.xacro'
)

xyz = launch_params['odom2camera']['xyz']   # e.g. "0.10 0.0 0.05"
rpy = launch_params['odom2camera']['rpy']   # e.g. "0.0 0.0 0.0"

# ✅ 方法：将整个命令拼成一个字符串表达式（兼容所有 ROS 2）
robot_description = Command([
    'xacro ',
    urdf_file,
    ' xyz:=\'', xyz, '\'',
    ' rpy:=\'', rpy, '\''
])

# Alternative (also safe): use PythonExpression to build full string
# robot_description = Command(PythonExpression([
#     '"xacro "', repr(urdf_file), '" xyz:=\'"', xyz, "\' rpy:=\'", rpy, "\'"
# ]))

robot_state_publisher = Node(
    package='robot_state_publisher',
    executable='robot_state_publisher',
    parameters=[{
        'robot_description': robot_description,
        'publish_frequency': 1000.0
    }],
    output='screen'
)

node_params = os.path.join(
    get_package_share_directory('rm_vision_bringup'),
    'config',
    'node_params.yaml'
)

tracker_node = Node(
    package='armor_tracker',
    executable='armor_tracker_node',
    output='both',
    emulate_tty=True,
    parameters=[node_params],
    ros_arguments=['--log-level', f'armor_tracker:={launch_params["tracker_log_level"]}']
)