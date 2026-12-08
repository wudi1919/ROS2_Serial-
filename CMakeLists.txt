cmake_minimum_required(VERSION 3.8)
project(ros2_universal_serial)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(io_context REQUIRED)
find_package(serial_driver REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(yaml-cpp REQUIRED)

# ============================================================================
# 消息
# ============================================================================
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/MessageTx.msg"
  "msg/MessageRx.msg"
  "msg/PacketTx.msg"
  "msg/PacketRx.msg"
  "msg/SerialStatus.msg"
)

rosidl_get_typesupport_target(cpp_typesupport_target
  ${PROJECT_NAME} "rosidl_typesupport_cpp")

# ============================================================================
# 1) 串口层：帧 <-> 字节，只管串口
# ============================================================================
add_executable(serial_node src/serial_node.cpp)
target_include_directories(serial_node PRIVATE
  ${serial_driver_INCLUDE_DIRS}
  ${CMAKE_CURRENT_SOURCE_DIR}/include
)
target_link_directories(serial_node PRIVATE ${serial_driver_LIBRARY_DIRS})
target_link_libraries(serial_node ${serial_driver_LIBRARIES})
ament_target_dependencies(serial_node rclcpp std_msgs io_context)
target_link_libraries(serial_node "${cpp_typesupport_target}")

# ============================================================================
# 2) 业务层：话题 <-> payload，只管话题
# ============================================================================
add_executable(pack_node src/pack_node.cpp)
target_include_directories(pack_node PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/include
)
ament_target_dependencies(pack_node rclcpp std_msgs)
target_link_libraries(pack_node "${cpp_typesupport_target}")

# ============================================================================
# 3) 通用框架（单文件）：SOF|VER|ID|SEQ|LEN|PAYLOAD|CRC + Codec 注册表
# ============================================================================
add_executable(uart_node src/uart_node.cpp)
target_include_directories(uart_node PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/include
)
ament_target_dependencies(uart_node rclcpp std_msgs geometry_msgs)
target_link_libraries(uart_node yaml-cpp "${cpp_typesupport_target}")

# ============================================================================
# 4) 业务层（单文件）：话题 <-> payload，Codec 注册表
# ============================================================================
add_executable(codec_node src/codec_node.cpp)
ament_target_dependencies(codec_node rclcpp std_msgs geometry_msgs)
target_link_libraries(codec_node yaml-cpp "${cpp_typesupport_target}")

# ============================================================================
# 安装
# ============================================================================
install(TARGETS serial_node pack_node uart_node codec_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include/${PROJECT_NAME}
)

ament_package()
