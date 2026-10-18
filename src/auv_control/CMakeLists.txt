cmake_minimum_required(VERSION 3.8)
project(auv_control)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(ignition-msgs8 REQUIRED)
find_package(ignition-transport11 REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)

add_executable(thruster_allocator src/thruster_allocator.cpp)
ament_target_dependencies(thruster_allocator geometry_msgs rclcpp std_msgs)
target_link_libraries(thruster_allocator Eigen3::Eigen)

add_executable(thrust_to_wrench src/thrust_to_wrench.cpp)
ament_target_dependencies(thrust_to_wrench rclcpp std_msgs)
target_link_libraries(thrust_to_wrench
  ignition-msgs8::ignition-msgs8
  ignition-transport11::ignition-transport11
)

install(TARGETS thruster_allocator thrust_to_wrench DESTINATION lib/${PROJECT_NAME})

ament_package()
