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
# 消息：运行状态
# ============================================================================
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/SerialStatus.msg"
)

# ============================================================================
# 串口通讯节点
# ============================================================================
add_executable(usart_node src/usart_node.cpp)
target_include_directories(usart_node PRIVATE
  ${serial_driver_INCLUDE_DIRS}
  ${CMAKE_CURRENT_SOURCE_DIR}/include
)
target_link_directories(usart_node PRIVATE ${serial_driver_LIBRARY_DIRS})
target_link_libraries(usart_node ${serial_driver_LIBRARIES})
ament_target_dependencies(usart_node rclcpp std_msgs io_context)

rosidl_get_typesupport_target(cpp_typesupport_target
  ${PROJECT_NAME} "rosidl_typesupport_cpp")
target_link_libraries(usart_node "${cpp_typesupport_target}")

# ============================================================================
# 安装
# ============================================================================
install(TARGETS usart_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include/${PROJECT_NAME}
)

ament_package()
