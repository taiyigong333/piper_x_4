cmake_minimum_required(VERSION 3.8)
project(piper)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

get_filename_component(PROJECT_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../../.." ABSOLUTE)
ament_python_install_module("${PROJECT_ROOT}/piper_config.py")
install(DIRECTORY "${PROJECT_ROOT}/config/" DESTINATION share/${PROJECT_NAME}/config
  FILES_MATCHING PATTERN "*.yaml" PATTERN "local" EXCLUDE)

install(PROGRAMS scripts/piper_start_leader_follower_node.py DESTINATION lib/${PROJECT_NAME})
install(FILES scripts/piper_x.py DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME} FILES_MATCHING PATTERN "*.py" PATTERN "*.yaml")

ament_package()
