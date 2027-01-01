cmake_minimum_required(VERSION 3.16)
project(rebot_hardware LANGUAGES CXX)
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
add_compile_options(-Wall -Wextra -Wpedantic)
find_package(ament_cmake REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)

add_library(rebot_hardware SHARED src/rebot_udp_system.cpp)
target_include_directories(rebot_hardware PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include> $<INSTALL_INTERFACE:include>)
ament_target_dependencies(rebot_hardware hardware_interface pluginlib rclcpp rclcpp_lifecycle)
if(APPLE)
  # The message packages' exported libraries include *__rosidl_generator_py, which leave Python symbols
  # to be resolved at load time; ros2_control_node has no Python, so dlopen of the plugin fails
  # ("symbol not found in flat namespace '_PyExc_RuntimeError'"). Drop the dylibs we don't use.
  target_link_options(rebot_hardware PRIVATE -Wl,-dead_strip_dylibs)
endif()
pluginlib_export_plugin_description_file(hardware_interface rebot_hardware.xml)

install(TARGETS rebot_hardware EXPORT export_rebot_hardware
  LIBRARY DESTINATION lib ARCHIVE DESTINATION lib RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include)
ament_export_targets(export_rebot_hardware HAS_LIBRARY_TARGET)
ament_export_dependencies(hardware_interface pluginlib rclcpp rclcpp_lifecycle)
ament_package()
