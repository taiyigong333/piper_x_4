cmake_minimum_required(VERSION 3.8)
project(piper)

find_package(ament_cmake REQUIRED)

install(PROGRAMS scripts/piper_start_leader_follower_node.py DESTINATION lib/${PROJECT_NAME})
install(FILES scripts/piper_x.py DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME} FILES_MATCHING PATTERN "*.py" PATTERN "*.yaml")

ament_package()
