cmake_minimum_required(VERSION 3.16)
project(a2r_mocap_ros)

find_package(ament_cmake REQUIRED)
find_package(a2r_mocap REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)

add_executable(a2r_mocap_node src/a2r_mocap_node.cpp)
target_compile_features(a2r_mocap_node PRIVATE cxx_std_17)
target_link_libraries(a2r_mocap_node a2r_mocap::a2r_mocap)
ament_target_dependencies(a2r_mocap_node geometry_msgs rclcpp tf2 tf2_ros)

install(TARGETS a2r_mocap_node DESTINATION lib/${PROJECT_NAME})
ament_package()
