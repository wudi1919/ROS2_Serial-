cmake_minimum_required(VERSION 3.8)
project(ros2_universal_serial)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(yaml-cpp REQUIRED)

# ============================================================================
# 消息：两个节点之间的中转
# ============================================================================
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/PacketTx.msg"
  "msg/PacketRx.msg"
)

rosidl_get_typesupport_target(cpp_typesupport_target
  ${PROJECT_NAME} "rosidl_typesupport_cpp")

# ============================================================================
# 1) 下游串口节点：只管帧与串口
# ============================================================================
add_executable(uart_node src/uart_node.cpp)
ament_target_dependencies(uart_node rclcpp std_msgs)
target_link_libraries(uart_node yaml-cpp "${cpp_typesupport_target}")

# ============================================================================
# 2) 上游业务节点：只管话题与 Codec
# ============================================================================
add_executable(codec_node src/codec_node.cpp)
ament_target_dependencies(codec_node rclcpp std_msgs geometry_msgs)
target_link_libraries(codec_node yaml-cpp "${cpp_typesupport_target}")

# ============================================================================
# 安装
# ============================================================================
install(TARGETS uart_node codec_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
