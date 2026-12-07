"""启动 usart_node。

用法:
    ros2 launch ros2_universal_serial universal_serial.launch.py
    ros2 launch ros2_universal_serial universal_serial.launch.py port:=/dev/ttyACM0
    ros2 launch ros2_universal_serial universal_serial.launch.py params_file:=/path/my.yaml
    ros2 launch ros2_universal_serial universal_serial.launch.py baudrate:=921600
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _make_nodes(context):
    pkg_share = get_package_share_directory('ros2_universal_serial')

    params_file = (LaunchConfiguration('params_file').perform(context)
                   or os.path.join(pkg_share, 'config', 'usart_packets.yaml'))
    port = LaunchConfiguration('port').perform(context)
    baudrate = LaunchConfiguration('baudrate').perform(context)

    # 只有命令行显式传了才覆盖 YAML
    overrides = {}
    if port:
        overrides['port'] = port
    if baudrate:
        try:
            overrides['baudrate'] = int(baudrate)
        except ValueError:
            overrides['baudrate'] = baudrate

    parameters = [params_file]
    if overrides:
        parameters.append(overrides)

    return [
        Node(
            package='ros2_universal_serial',
            executable='usart_node',
            name='usart_node',
            output='screen',
            parameters=parameters,
        ),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'params_file', default_value='',
            description='参数 YAML 路径，留空用包内 config/usart_packets.yaml'),
        DeclareLaunchArgument(
            'port', default_value='',
            description='串口设备，留空则用 YAML 里的值'),
        DeclareLaunchArgument(
            'baudrate', default_value='',
            description='波特率，留空则用 YAML 里的值'),
        OpaqueFunction(function=_make_nodes),
    ])
