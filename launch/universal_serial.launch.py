"""一次启动串口层与业务层。

用法:
    ros2 launch ros2_universal_serial universal_serial.launch.py
    ros2 launch ros2_universal_serial universal_serial.launch.py device:=/dev/ttyACM0
    ros2 launch ros2_universal_serial universal_serial.launch.py baudrate:=921600
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _nodes(context):
    share = get_package_share_directory('ros2_universal_serial')

    uart_cfg = (LaunchConfiguration('uart_config').perform(context)
                or os.path.join(share, 'config', 'uart.yaml'))
    codec_cfg = (LaunchConfiguration('codec_config').perform(context)
                 or os.path.join(share, 'config', 'codec.yaml'))

    uart_params = {'config_file': uart_cfg}
    device = LaunchConfiguration('device').perform(context)
    baudrate = LaunchConfiguration('baudrate').perform(context)
    if device:
        uart_params['device'] = device
    if baudrate:
        uart_params['baudrate'] = int(baudrate)

    return [
        Node(package='ros2_universal_serial', executable='uart_node',
             name='uart_node', output='screen', parameters=[uart_params]),
        Node(package='ros2_universal_serial', executable='codec_node',
             name='codec_node', output='screen',
             parameters=[{'config_file': codec_cfg}]),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('uart_config', default_value='',
                              description='串口层配置，留空用包内默认'),
        DeclareLaunchArgument('codec_config', default_value='',
                              description='业务层配置，留空用包内默认'),
        DeclareLaunchArgument('device', default_value='',
                              description='串口设备，留空用 YAML 里的值'),
        DeclareLaunchArgument('baudrate', default_value='',
                              description='波特率，留空用 YAML 里的值'),
        OpaqueFunction(function=_nodes),
    ])
