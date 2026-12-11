
# build the PX4 adapters and their shared frame conversion helpers
cmake_minimum_required(VERSION 3.16)
project(uam_px4 LANGUAGES CXX)

# find dependencies in the sourced ROS and support workspaces
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(px4_msgs REQUIRED)
find_package(uam_interfaces REQUIRED)
find_package(uam_core REQUIRED)
find_package(std_srvs REQUIRED)
find_package(std_msgs REQUIRED)

# compile the shared coordinate mathematics once for both executables
add_library(frame_conversions src/frame_conversions.cpp)
target_compile_features(frame_conversions PUBLIC cxx_std_17)

# make the frame conversion header available to callers
target_include_directories(frame_conversions PUBLIC include)

# both nodes use the same dependency list, so build them with one small loop
foreach(node state_adapter_node command_adapter_node)
  add_executable(${node} src/${node}.cpp)
  target_compile_features(${node} PRIVATE cxx_std_17)
  ament_target_dependencies(${node} rclcpp rcl_interfaces px4_msgs uam_interfaces std_srvs std_msgs)
  target_link_libraries(${node} frame_conversions uam_core::uam_core)

  # install each executable where ROS expects package programs
  install(TARGETS ${node} DESTINATION lib/${PROJECT_NAME})
endforeach()

# use the same forwarding and watchdog code with an explicit hardware build boundary
add_executable(hardware_command_adapter_node src/command_adapter_node.cpp)
target_compile_features(hardware_command_adapter_node PRIVATE cxx_std_17)
target_compile_definitions(hardware_command_adapter_node PRIVATE UAM_HARDWARE_ADAPTER=1)
ament_target_dependencies(hardware_command_adapter_node rclcpp rcl_interfaces px4_msgs uam_interfaces std_srvs std_msgs)
target_link_libraries(hardware_command_adapter_node frame_conversions uam_core::uam_core)
install(TARGETS hardware_command_adapter_node DESTINATION lib/${PROJECT_NAME})

# register the package so ROS tools can discover it
ament_package()
