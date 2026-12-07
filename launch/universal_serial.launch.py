"""一次启动串口节点 + 打包节点。

参数优先级：命令行 launch 参数 > config 文件 > 代码默认值

用法:
    ros2 launch ros2_universal_serial universal_serial.launch.py
    ros2 launch ros2_universal_serial universal_serial.launch.py port:=/dev/ttyACM0
    ros2 launch ros2_universal_serial universal_serial.launch.py start_pack_node:=false
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _make_nodes(context):
    pkg_share = get_package_share_directory('ros2_universal_serial')

    serial_params = (LaunchConfiguration('params_file').perform(context)
                     or os.path.join(pkg_share, 'config', 'serial_params.yaml'))
    pack_params = (LaunchConfiguration('pack_params_file').perform(context)
                   or os.path.join(pkg_share, 'config', 'pack_topics.yaml'))

    port = LaunchConfiguration('port').perform(context)
    baudrate = LaunchConfiguration('baudrate').perform(context)
    start_pack = LaunchConfiguration('start_pack_node').perform(context)

    overrides = {}
    if port:
        overrides['port'] = port
    if baudrate:
        try:
            overrides['baudrate'] = int(baudrate)
        except ValueError:
            overrides['baudrate'] = baudrate

    serial_parameters = [serial_params]
    if overrides:
        serial_parameters.append(overrides)

    nodes = [
        Node(
            package='ros2_universal_serial',
            executable='serial_node',
            name='serial_node',
            output='screen',
            parameters=serial_parameters,
        ),
        Node(
            package='ros2_universal_serial',
            executable='pack_node',
            name='pack_node',
            output='screen',
            parameters=[pack_params],
            condition=IfCondition(start_pack),
        ),
    ]
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'params_file', default_value='',
            description='串口节点参数 YAML，留空用 config/serial_params.yaml'),
        DeclareLaunchArgument(
            'pack_params_file', default_value='',
            description='打包节点参数 YAML，留空用 config/pack_topics.yaml'),
        DeclareLaunchArgument(
            'port', default_value='',
            description='串口设备，留空则用 config 里的值'),
        DeclareLaunchArgument(
            'baudrate', default_value='',
            description='波特率，留空则用 config 里的值'),
        DeclareLaunchArgument(
            'start_pack_node', default_value='true',
            description='是否同时启动 pack_node'),
        OpaqueFunction(function=_make_nodes),
    ])
