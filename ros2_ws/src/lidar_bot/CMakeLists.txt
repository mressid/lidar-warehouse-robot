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
find_package(std_msgs REQUIRED)
find_package(tf2_msgs REQUIRED)
find_package(ros_gz_interfaces REQUIRED)

add_executable(obstacle_avoider src/obstacle_avoider.c)
target_compile_definitions(obstacle_avoider PRIVATE _GNU_SOURCE)
target_link_libraries(obstacle_avoider
  rclc::rclc ${geometry_msgs_TARGETS} ${sensor_msgs_TARGETS} ${std_msgs_TARGETS} m)

add_executable(traffic src/traffic.c)
target_compile_definitions(traffic PRIVATE _GNU_SOURCE)
target_link_libraries(traffic
  rclc::rclc ${geometry_msgs_TARGETS} ${nav_msgs_TARGETS} m)

add_executable(object_seeker src/object_seeker.c)
target_compile_definitions(object_seeker PRIVATE _GNU_SOURCE)
target_link_libraries(object_seeker
  rclc::rclc ${geometry_msgs_TARGETS} ${nav_msgs_TARGETS} ${sensor_msgs_TARGETS}
  ${std_msgs_TARGETS} ${tf2_msgs_TARGETS} m)
# its planning must keep up with ten scans per second
target_compile_options(object_seeker PRIVATE -O2)

add_executable(explorer src/explorer.c)
target_compile_definitions(explorer PRIVATE _GNU_SOURCE)
target_link_libraries(explorer
  rclc::rclc ${geometry_msgs_TARGETS} ${nav_msgs_TARGETS} ${sensor_msgs_TARGETS}
  ${std_msgs_TARGETS} ${tf2_msgs_TARGETS} m)

add_executable(game src/game.c)
target_compile_definitions(game PRIVATE _GNU_SOURCE)
target_link_libraries(game
  rclc::rclc ${geometry_msgs_TARGETS} ${nav_msgs_TARGETS} ${ros_gz_interfaces_TARGETS} m)

install(TARGETS game explorer object_seeker obstacle_avoider traffic DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch models rviz worlds DESTINATION share/${PROJECT_NAME})

ament_package()
