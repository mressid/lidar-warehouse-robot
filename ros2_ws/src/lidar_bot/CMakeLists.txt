cmake_minimum_required(VERSION 3.20)
project(lidar_bot LANGUAGES C)

if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra)
endif()

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclc REQUIRED)
find_package(sensor_msgs REQUIRED)

add_executable(obstacle_avoider src/obstacle_avoider.c)
target_compile_definitions(obstacle_avoider PRIVATE _GNU_SOURCE)
target_link_libraries(obstacle_avoider
  rclc::rclc ${geometry_msgs_TARGETS} ${sensor_msgs_TARGETS} m)

add_executable(traffic src/traffic.c)
target_compile_definitions(traffic PRIVATE _GNU_SOURCE)
target_link_libraries(traffic
  rclc::rclc ${geometry_msgs_TARGETS} ${nav_msgs_TARGETS} m)

add_executable(object_seeker src/object_seeker.c)
target_compile_definitions(object_seeker PRIVATE _GNU_SOURCE)
target_link_libraries(object_seeker
  rclc::rclc ${geometry_msgs_TARGETS} ${nav_msgs_TARGETS} ${sensor_msgs_TARGETS} m)

install(TARGETS object_seeker obstacle_avoider traffic DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch models worlds DESTINATION share/${PROJECT_NAME})

ament_package()
