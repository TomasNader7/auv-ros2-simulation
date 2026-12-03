cmake_minimum_required(VERSION 3.8)
project(model1_control)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
ament_python_install_package(${PROJECT_NAME})
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/controller.py scripts/teleop.py scripts/step_trial.py DESTINATION lib/${PROJECT_NAME})
ament_package()
