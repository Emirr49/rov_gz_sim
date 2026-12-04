cmake_minimum_required(VERSION 3.8)
project(rov_sim)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config launch models worlds DESTINATION share/${PROJECT_NAME})
install(PROGRAMS nodes/fake_esp32.py DESTINATION lib/${PROJECT_NAME})

# Adds share/rov_sim/{models,worlds} to GZ_SIM_RESOURCE_PATH when the workspace is sourced
ament_environment_hooks(hooks/rov_sim.dsv)

ament_package()