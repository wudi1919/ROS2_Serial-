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

# ============================================================================
# 0) 包内自定义消息：MessageTx / MessageRx
# ============================================================================
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/MessageTx.msg"
  "msg/MessageRx.msg"
  "msg/SerialStatus.msg"
)

# ============================================================================
# 1) 串口通讯节点：收发各一个独立线程
# ============================================================================
add_executable(serial_node src/serial_node.cpp)
target_include_directories(serial_node PRIVATE
  ${serial_driver_INCLUDE_DIRS}
)
target_link_directories(serial_node PRIVATE ${serial_driver_LIBRARY_DIRS})
target_link_libraries(serial_node ${serial_driver_LIBRARIES})
ament_target_dependencies(serial_node rclcpp std_msgs io_context)

# 链接本包生成的消息类型支持
rosidl_get_typesupport_target(cpp_typesupport_target
  ${PROJECT_NAME} "rosidl_typesupport_cpp")
target_link_libraries(serial_node "${cpp_typesupport_target}")

# ============================================================================
# 2) 话题打包节点：把业务话题打包成 MessageTx（骨架，逻辑待实现）
# ============================================================================
add_executable(pack_node src/pack_node.cpp)
target_include_directories(pack_node PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/include
)
ament_target_dependencies(pack_node rclcpp std_msgs)
target_link_libraries(pack_node "${cpp_typesupport_target}")

# ============================================================================
# 3) 统一框架节点：所有包共用一套帧，靠 id 区分（推荐用于新项目）
# ============================================================================
add_executable(usart_node src/usart_node.cpp)
target_include_directories(usart_node PRIVATE
  ${serial_driver_INCLUDE_DIRS}
  ${CMAKE_CURRENT_SOURCE_DIR}/include
)
target_link_directories(usart_node PRIVATE ${serial_driver_LIBRARY_DIRS})
target_link_libraries(usart_node ${serial_driver_LIBRARIES})
ament_target_dependencies(usart_node rclcpp std_msgs io_context)
target_link_libraries(usart_node "${cpp_typesupport_target}")

# ============================================================================
# 安装
# ============================================================================
install(TARGETS serial_node pack_node usart_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include/${PROJECT_NAME}
)

install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
