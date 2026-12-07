cmake_minimum_required(VERSION 3.16)
project(ferro_bringup)
find_package(ament_cmake REQUIRED)
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})

install(PROGRAMS scripts/ferro_goto.py scripts/ferro_scene.py scripts/ferro_collision_off.py scripts/ferro_program.py scripts/ferro_sdk_bridge.py DESTINATION lib/${PROJECT_NAME})
ament_package()
