"""启动串口层与业务层。

用法:
    ros2 launch usart_driver universal_serial.launch.py
    ros2 launch usart_driver universal_serial.launch.py device:=/dev/ttyACM0
    ros2 launch usart_driver universal_serial.launch.py baudrate:=921600
    ros2 launch usart_driver universal_serial.launch.py uart_config:=/path/uart.yaml
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch.conditions import IfCondition
from launch_ros.actions import Node


def _nodes(context):
    share = get_package_share_directory('usart_driver')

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

    guard_cfg = (LaunchConfiguration('guard_config').perform(context)
                 or os.path.join(share, 'config', 'cmd_vel_guard.yaml'))
    safety = LaunchConfiguration('safety').perform(context)

    return [
        Node(package='usart_driver', executable='cmd_vel_guard',
             name='cmd_vel_guard', output='screen',
             parameters=[guard_cfg],
             condition=IfCondition(safety)),
        Node(package='usart_driver', executable='uart_node',
             name='uart_node', output='screen', parameters=[uart_params]),
        Node(package='usart_driver', executable='codec_node',
             name='codec_node', output='screen',
             parameters=[{'config_file': codec_cfg}]),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('uart_config', default_value='',
                              description='串口层配置，留空用包内默认'),
        DeclareLaunchArgument('codec_config', default_value='',
                              description='业务层配置，留空用包内默认'),
        DeclareLaunchArgument('guard_config', default_value='',
                              description='速度保护配置，留空用包内默认'),
        DeclareLaunchArgument('safety', default_value='false',
                              description='是否启动 cmd_vel_guard（速度保护）'),
        DeclareLaunchArgument('device', default_value='',
                              description='串口设备，留空用 YAML 里的值'),
        DeclareLaunchArgument('baudrate', default_value='',
                              description='波特率，留空用 YAML 里的值'),
        OpaqueFunction(function=_nodes),
    ])
