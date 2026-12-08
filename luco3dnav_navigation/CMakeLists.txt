cmake_minimum_required(VERSION 3.8)
project(luco3dnav_navigation)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch params rviz DESTINATION share/${PROJECT_NAME})
# 로봇 몸체 상자 안 점 제거 (costmap / collision_monitor 입력)
install(PROGRAMS scripts/body_filter.py scripts/mission.py DESTINATION lib/${PROJECT_NAME})

ament_package()
