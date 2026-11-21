cmake_minimum_required(VERSION 3.8)
project(auv_control)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)

add_executable(thruster_allocator src/thruster_allocator.cpp)
ament_target_dependencies(thruster_allocator geometry_msgs rclcpp std_msgs)
target_link_libraries(thruster_allocator Eigen3::Eigen)

add_executable(depth_attitude_controller src/depth_attitude_controller.cpp)
ament_target_dependencies(depth_attitude_controller geometry_msgs nav_msgs rclcpp std_msgs)
target_include_directories(depth_attitude_controller PRIVATE include)

install(TARGETS thruster_allocator depth_attitude_controller DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS scripts/baseline_sweep.sh DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS scripts/step_logger.py DESTINATION lib/${PROJECT_NAME} RENAME step_logger)
install(PROGRAMS scripts/imu_odom_compare.py DESTINATION lib/${PROJECT_NAME} RENAME imu_odom_compare)
install(PROGRAMS scripts/measure_l1_timing.py DESTINATION lib/${PROJECT_NAME} RENAME measure_l1_timing)
install(PROGRAMS scripts/test_allocator_groups.py DESTINATION lib/${PROJECT_NAME} RENAME test_allocator_groups)
install(PROGRAMS scripts/validate_controller_state.py DESTINATION lib/${PROJECT_NAME} RENAME validate_controller_state)
install(PROGRAMS scripts/measure_d_filter.py DESTINATION lib/${PROJECT_NAME} RENAME measure_d_filter)
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

ament_package()
