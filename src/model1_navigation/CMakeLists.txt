cmake_minimum_required(VERSION 3.8)
project(model1_navigation)

find_package(ament_cmake REQUIRED)
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/waypoint_node.py DESTINATION lib/${PROJECT_NAME})
ament_package()
