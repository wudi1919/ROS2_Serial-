"""启动 serial_node（串口层）+ pack_node（业务层）。

用法:
    ros2 launch ros2_universal_serial serial.launch.py
    ros2 launch ros2_universal_serial serial.launch.py port:=/dev/ttyACM0
    ros2 launch ros2_universal_serial serial.launch.py start_pack:=false
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _nodes(context):
    share = get_package_share_directory('ros2_universal_serial')

    serial_cfg = (LaunchConfiguration('serial_params').perform(context)
                  or os.path.join(share, 'config', 'serial_params.yaml'))
    pack_cfg = (LaunchConfiguration('pack_params').perform(context)
                or os.path.join(share, 'config', 'pack_topics.yaml'))
    port = LaunchConfiguration('port').perform(context)
    baudrate = LaunchConfiguration('baudrate').perform(context)
    start_pack = LaunchConfiguration('start_pack').perform(context)

    overrides = {}
    if port:
        overrides['port'] = port
    if baudrate:
        try:
            overrides['baudrate'] = int(baudrate)
        except ValueError:
            overrides['baudrate'] = baudrate

    serial_params = [serial_cfg]
    if overrides:
        serial_params.append(overrides)

    return [
        Node(package='ros2_universal_serial', executable='serial_node',
             name='serial_node', output='screen', parameters=serial_params),
        Node(package='ros2_universal_serial', executable='pack_node',
             name='pack_node', output='screen', parameters=[pack_cfg],
             condition=IfCondition(start_pack)),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('serial_params', default_value='',
                              description='serial_node 配置，留空用包内默认'),
        DeclareLaunchArgument('pack_params', default_value='',
                              description='pack_node 配置，留空用包内默认'),
        DeclareLaunchArgument('port', default_value='',
                              description='串口设备，留空用配置里的值'),
        DeclareLaunchArgument('baudrate', default_value='',
                              description='波特率，留空用配置里的值'),
        DeclareLaunchArgument('start_pack', default_value='true',
                              description='是否同时启动 pack_node'),
        OpaqueFunction(function=_nodes),
    ])
