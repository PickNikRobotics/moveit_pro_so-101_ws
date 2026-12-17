# Modified by PickNik Inc., 2026: SO-101 10.x backend migration; see NOTICE.md.
cmake_minimum_required(VERSION 3.22)
project(so101_follower_mock)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY
    config
    description
    launch
    objectives
    waypoints
  DESTINATION
    share/${PROJECT_NAME}
)



install(FILES LICENSE NOTICE.md DESTINATION share/${PROJECT_NAME})
ament_package()
