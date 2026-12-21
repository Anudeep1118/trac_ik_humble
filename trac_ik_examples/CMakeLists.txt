cmake_minimum_required(VERSION 3.8)
project(trac_ik_examples)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(trac_ik_lib REQUIRED)
find_package(orocos_kdl REQUIRED)

add_executable(ik_tests src/ik_tests.cpp)
ament_target_dependencies(ik_tests rclcpp trac_ik_lib orocos_kdl)

install(TARGETS ik_tests DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})

ament_package()
