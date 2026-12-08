cmake_minimum_required(VERSION 3.8)
project(usart_driver)
set(CMAKE_CXX_STANDARD 17)
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(usart_interfaces REQUIRED)
find_package(usart_crc REQUIRED)
find_package(usart_protocol REQUIRED)
find_package(usart_transport REQUIRED)
find_package(usart_codec REQUIRED)

# 下游：串口层
add_executable(uart_node src/uart_node.cpp)
ament_target_dependencies(uart_node rclcpp usart_interfaces)
target_link_libraries(uart_node
  usart_crc::usart_crc
  usart_protocol::usart_protocol
  usart_transport::usart_transport
  yaml-cpp)

# 上游：业务层
add_executable(codec_node src/codec_node.cpp)
ament_target_dependencies(codec_node rclcpp usart_interfaces)
target_link_libraries(codec_node usart_codec::usart_codec yaml-cpp)

# 可选：速度保护
add_executable(cmd_vel_guard src/cmd_vel_guard.cpp)
ament_target_dependencies(cmd_vel_guard rclcpp geometry_msgs)

install(TARGETS uart_node codec_node cmd_vel_guard DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})
ament_package()
