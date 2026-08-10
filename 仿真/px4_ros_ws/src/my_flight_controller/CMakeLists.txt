cmake_minimum_required(VERSION 3.8)
project(my_flight_controller)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(px4_msgs REQUIRED)

add_executable(px4_sensor_adapter
    src/px4_sensor_adapter.cpp
    core/flight_controller.c
)

target_include_directories(px4_sensor_adapter PRIVATE core)

ament_target_dependencies(
    px4_sensor_adapter
    rclcpp
    px4_msgs
)

install(
    TARGETS px4_sensor_adapter
    DESTINATION lib/${PROJECT_NAME}
)

ament_package()
