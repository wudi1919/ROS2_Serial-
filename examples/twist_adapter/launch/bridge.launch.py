"""一次启动 usart_node + 适配节点（替换 408lib/ROS_Bridge 的 serial_driver_node）。

用法:
    ros2 launch twist_adapter bridge.launch.py port:=/dev/ttyACM0

依赖：本 launch 所在的 usart_bridge_adapt 包需要先编译，
      它依赖 serial_driver_interfaces（TaskStatus.msg）。
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _nodes(context):
    usart_share = get_package_share_directory('ros2_universal_serial')

    params = (LaunchConfiguration('params_file').perform(context)
              or os.path.join(usart_share, 'config', 'ros_bridge_compat.yaml'))
    port = LaunchConfiguration('port').perform(context)

    overrides = {}
    if port:
        overrides['port'] = port

    usart_params = [params]
    if overrides:
        usart_params.append(overrides)

    return [
        Node(package='ros2_universal_serial', executable='usart_node',
             name='usart_node', output='screen', parameters=usart_params),
        Node(package='usart_bridge_adapt', executable='bridge_adapt',
             name='bridge_adapt', output='screen',
             parameters=[{
                 'max_linear_x': 1.0,
                 'max_linear_y': 1.0,
                 'max_angular_z': 3.0,
                 'cmd_timeout': 0.5,
                 'zero_resend_period': 0.5,
             }]),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('params_file', default_value='',
                              description='usart_node 参数文件，留空用 ros_bridge_compat.yaml'),
        DeclareLaunchArgument('port', default_value='',
                              description='串口设备，留空用 YAML 里的值'),
        OpaqueFunction(function=_nodes),
    ])
