"""启动 serial_driver_node。

用法:
    ros2 launch ros2_universal_serial serial_driver.launch.py
    ros2 launch ros2_universal_serial serial_driver.launch.py device:=/dev/ttyACM0
    ros2 launch ros2_universal_serial serial_driver.launch.py baudrate:=921600
    ros2 launch ros2_universal_serial serial_driver.launch.py config_file:=/path/my.yaml
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _node(context):
    share = get_package_share_directory('ros2_universal_serial')
    cfg = (LaunchConfiguration('config_file').perform(context)
           or os.path.join(share, 'config', 'serial_driver.yaml'))

    params = {'config_file': cfg}
    device = LaunchConfiguration('device').perform(context)
    baudrate = LaunchConfiguration('baudrate').perform(context)
    if device:
        params['device'] = device
    if baudrate:
        params['baudrate'] = int(baudrate)

    return [
        Node(package='ros2_universal_serial', executable='serial_driver_node',
             name='serial_driver_node', output='screen', parameters=[params]),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('config_file', default_value='',
                              description='YAML 路径，留空用包内默认'),
        DeclareLaunchArgument('device', default_value='',
                              description='串口设备，留空用 YAML 里的值'),
        DeclareLaunchArgument('baudrate', default_value='',
                              description='波特率，留空用 YAML 里的值'),
        OpaqueFunction(function=_node),
    ])
