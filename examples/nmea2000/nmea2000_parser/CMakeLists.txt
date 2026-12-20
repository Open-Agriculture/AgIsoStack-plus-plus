cmake_minimum_required(VERSION 3.16)
project(nmea2000_parser_example)

if(NOT BUILD_EXAMPLES)
  include(../../common/InstallExample.cmake)
  find_package(isobus REQUIRED)
endif()
find_package(Threads REQUIRED)

add_executable(NMEA2KParserTarget main.cpp ../../common/create_can_driver.cpp)

agisostack_install_example(NMEA2KParserTarget)

target_compile_features(NMEA2KParserTarget PUBLIC cxx_std_11)
set_target_properties(NMEA2KParserTarget PROPERTIES CXX_EXTENSIONS OFF)

target_link_libraries(
  NMEA2KParserTarget PRIVATE isobus::Isobus isobus::HardwareIntegration
                             Threads::Threads isobus::Utility)
