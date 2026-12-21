cmake_minimum_required(VERSION 3.8)
project(trac_ik_python)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rclcpp REQUIRED)
find_package(trac_ik_lib REQUIRED)
find_package(kdl_parser REQUIRED)
find_package(urdf REQUIRED)
find_package(orocos_kdl REQUIRED)
find_package(Python3 REQUIRED COMPONENTS Interpreter Development)
find_package(SWIG REQUIRED)
# Standard target names for swig_add_library (CMake >= 3.13) and pass the
# module name to swig (CMake >= 3.14); Humble's CMake 3.22 has both.
cmake_policy(SET CMP0078 NEW)
cmake_policy(SET CMP0086 NEW)
include(${SWIG_USE_FILE})

# Pure-python part (trac_ik_python/__init__.py, trac_ik_python/trac_ik.py)
ament_python_install_package(${PROJECT_NAME} PACKAGE_DIR src/${PROJECT_NAME})

# SWIG generated extension module trac_ik_python._trac_ik_wrap
set_property(SOURCE swig/trac_ik_wrap.i PROPERTY CPLUSPLUS ON)
set(CMAKE_SWIG_FLAGS "")
swig_add_library(trac_ik_wrap
  TYPE MODULE
  LANGUAGE python
  OUTPUT_DIR ${CMAKE_CURRENT_BINARY_DIR}/swig_py
  SOURCES swig/trac_ik_wrap.i
)
target_include_directories(trac_ik_wrap PRIVATE ${Python3_INCLUDE_DIRS})
target_link_libraries(trac_ik_wrap ${Python3_LIBRARIES})
ament_target_dependencies(trac_ik_wrap rclcpp trac_ik_lib kdl_parser urdf orocos_kdl)

# Pass -I flags of the dependencies to swig so it can parse trac_ik.hpp
get_target_property(_tik_incs trac_ik_wrap INCLUDE_DIRECTORIES)
set_property(TARGET trac_ik_wrap PROPERTY SWIG_INCLUDE_DIRECTORIES ${_tik_incs})

install(TARGETS trac_ik_wrap
  LIBRARY DESTINATION ${PYTHON_INSTALL_DIR}/${PROJECT_NAME})
install(FILES ${CMAKE_CURRENT_BINARY_DIR}/swig_py/trac_ik_wrap.py
  DESTINATION ${PYTHON_INSTALL_DIR}/${PROJECT_NAME})

install(PROGRAMS scripts/test_pkg.py scripts/test_wrapper.py
  DESTINATION lib/${PROJECT_NAME})

ament_package()
