cmake_minimum_required(VERSION 3.16)
project(robot_attachment_system)

find_package(ament_cmake REQUIRED)
find_package(gz-sim8 REQUIRED)
find_package(gz-transport13 REQUIRED)
find_package(gz-plugin2 REQUIRED)
find_package(sdformat14 REQUIRED)

add_library(robot_attachment_system SHARED src/attachment_system.cc src/physics_contact_audit.cc)
target_compile_features(robot_attachment_system PRIVATE cxx_std_17)
ament_target_dependencies(robot_attachment_system gz-sim8 gz-transport13 gz-plugin2 sdformat14)

install(TARGETS robot_attachment_system LIBRARY DESTINATION lib)
ament_package()
