cmake_minimum_required(VERSION 3.8)
project(luco3dnav_navigation)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch params rviz behavior_trees DESTINATION share/${PROJECT_NAME})
# body_filter: 로봇 몸체 상자 안 점 제거 (costmap / collision_monitor 입력)
# front_drive: 수동 조작/GUI 를 정면(카메라 쪽) 기준으로
install(PROGRAMS scripts/body_filter.py scripts/front_drive.py scripts/mission.py DESTINATION lib/${PROJECT_NAME})

ament_package()
