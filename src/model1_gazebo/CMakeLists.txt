cmake_minimum_required(VERSION 3.8)
project(model1_gazebo)

find_package(ament_cmake REQUIRED)
find_package(ignition-gazebo6 REQUIRED)
find_package(ignition-plugin1 REQUIRED COMPONENTS register)
add_library(model1_water SHARED src/water_forces.cpp)
target_compile_features(model1_water PRIVATE cxx_std_17)
target_link_libraries(model1_water PRIVATE ignition-gazebo6::ignition-gazebo6 ignition-plugin1::register)

install(TARGETS model1_water LIBRARY DESTINATION lib)
install(DIRECTORY config launch worlds DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/sim_feedback.py DESTINATION lib/${PROJECT_NAME})
ament_package()
