
# build instructions for the ROS wrapper around the numerical library
cmake_minimum_required(VERSION 3.16)
project(uam_control LANGUAGES CXX)

# locate installed dependencies, this does not download them
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(uam_core REQUIRED)
find_package(uam_interfaces REQUIRED)
find_package(std_srvs REQUIRED)
find_package(std_msgs REQUIRED)

# compile this source file into the controller_node executable
add_executable(controller_node src/controller_node.cpp)
target_compile_features(controller_node PRIVATE cxx_std_17)

# supply include paths and libraries from the ROS dependencies
ament_target_dependencies(controller_node rclcpp rcl_interfaces uam_interfaces std_srvs std_msgs)

# link the backend-independent numerical library into the node
target_link_libraries(controller_node uam_core::uam_core)

# put the executable where ros2 run and ros2 launch can find it
install(TARGETS controller_node DESTINATION lib/${PROJECT_NAME})

# install launch and configuration files alongside the package
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})
install(DIRECTORY ../../experiments/sitl ../../experiments/hardware
  DESTINATION share/${PROJECT_NAME}/config)

# register package metadata with the ROS package index
ament_package()
