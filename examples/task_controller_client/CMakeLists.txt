cmake_minimum_required(VERSION 3.16)
project(task_controller_client_example)

if(NOT BUILD_EXAMPLES)
  include(../common/InstallExample.cmake)
  find_package(isobus REQUIRED)
endif()
find_package(Threads REQUIRED)

add_executable(
  TaskControllerClientExample
  main.cpp ../common/console_logger.cpp section_control_implement_sim.cpp
  section_control_implement_sim.hpp ../common/create_can_driver.cpp)

agisostack_install_example(TaskControllerClientExample)

target_compile_features(TaskControllerClientExample PUBLIC cxx_std_11)
set_target_properties(TaskControllerClientExample PROPERTIES CXX_EXTENSIONS OFF)

target_link_libraries(
  TaskControllerClientExample
  PRIVATE isobus::Isobus isobus::HardwareIntegration Threads::Threads
          isobus::Utility)
