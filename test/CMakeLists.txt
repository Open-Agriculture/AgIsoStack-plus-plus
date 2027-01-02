cmake_minimum_required(VERSION 3.16)

find_package(GTest QUIET)
if(NOT GTest_FOUND)
  # Find GoogleTest
  include(FetchContent)
  FetchContent_Declare(
    googletest
    GIT_REPOSITORY https://github.com/google/googletest.git
    GIT_TAG v1.17.0)

  # For Windows: Prevent overriding the parent project's compiler/linker
  # settings
  set(gtest_force_shared_crt
      ON
      CACHE BOOL "" FORCE)
  FetchContent_MakeAvailable(googletest)

  # For before CMAKE 3.20, GTest::gtest_main didn't exist, so add it in All
  # linking to gtest should be done using the new GTest::gtest_main library for
  # forward compatability
  if(NOT TARGET GTest::gtest_main)
    add_library(GTest::gtest_main ALIAS GTest::Main)
  endif()
endif()

# For cmake<3.20 and older GTest
if(NOT TARGET GTest::gtest_main)
  set_target_properties(GTest::Main PROPERTIES IMPORTED_GLOBAL TRUE)
  add_library(GTest::gtest_main ALIAS GTest::Main)
endif()

# Set test include files
set(TEST_INCLUDE helpers/control_function_helpers.hpp
                 helpers/messaging_helpers.hpp helpers/object_pool_helpers.hpp)

# Set test source files
set(TEST_SRC
    core_network_management_tests.cpp
    identifier_tests.cpp
    transport_protocol_tests.cpp
    extended_transport_protocol_tests.cpp
    diagnostic_protocol_tests.cpp
    virtual_can_plugin_tests.cpp
    address_claim_tests.cpp
    can_name_tests.cpp
    hardware_interface_tests.cpp
    candlelight_bittiming_tests.cpp
    candlelight_io_tests.cpp
    candlelight_device_list_tests.cpp
    candlelight_discovery_tests.cpp
    candlelight_protocol_tests.cpp
    candlelight_usb_descriptors_tests.cpp
    socket_can_device_list_tests.cpp
    vt_client_tests.cpp
    vt_client_state_tracker_tests.cpp
    vt_server_tests.cpp
    vt_server_graphics_context_tests.cpp
    language_command_interface_tests.cpp
    tc_client_tests.cpp
    ddop_tests.cpp
    event_dispatcher_tests.cpp
    isb_tests.cpp
    cf_functionalities_tests.cpp
    time_date_tests.cpp
    guidance_tests.cpp
    speed_distance_message_tests.cpp
    maintain_power_tests.cpp
    vt_object_tests.cpp
    nmea2000_message_tests.cpp
    isobus_data_dictionary_tests.cpp
    can_message_tests.cpp
    to_string_tests.cpp
    logger_tests.cpp
    heartbeat_tests.cpp
    tc_server_tests.cpp
    system_timing_tests.cpp
    helpers/test_time_source.cpp
    vt_server_managed_working_set_tests.cpp
    helpers/control_function_helpers.cpp
    helpers/messaging_helpers.cpp)

if(CAN_STACK_DISABLE_THREADS)
  # Most tests run on the VirtualCAN driver, which needs threads. Without
  # threads, build the tests for the single-threaded code paths only.
  set(TEST_SRC hardware_interface_single_thread_tests.cpp to_string_tests.cpp
               logger_tests.cpp)
  set(TEST_INCLUDE "")
endif()

add_executable(unit_tests ${TEST_SRC} ${TEST_INCLUDE})
target_include_directories(
  unit_tests PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/../hardware_integration/src)
set_target_properties(
  unit_tests
  PROPERTIES CXX_STANDARD 17
             CXX_EXTENSIONS OFF
             CXX_STANDARD_REQUIRED ON)
target_link_libraries(
  unit_tests
  PRIVATE GTest::gtest_main ${PROJECT_NAME}::Isobus
          ${PROJECT_NAME}::HardwareIntegration ${PROJECT_NAME}::Utility)

# The CANlink driver is only built when it is selected, and its tests need a
# local TCP server
if("ProemionCANlink" IN_LIST CAN_DRIVER AND NOT CAN_STACK_DISABLE_THREADS)
  target_sources(unit_tests PRIVATE proemion_canlink_tests.cpp)
  if(WIN32)
    target_link_libraries(unit_tests PRIVATE ws2_32)
  endif()
endif()

# The AX141150 driver is only built when it is selected, and its tests run a
# fake converter on a thread
if("AX141150" IN_LIST CAN_DRIVER AND NOT CAN_STACK_DISABLE_THREADS)
  target_sources(unit_tests PRIVATE axiomatic_ax141150_plugin_tests.cpp)
endif()

# Read the test object pool from the source tree, so the tests work from any
# working directory and without building the examples
target_compile_definitions(
  unit_tests
  PRIVATE
    VT3_TEST_POOL_PATH="${CMAKE_CURRENT_SOURCE_DIR}/../examples/virtual_terminal/version3_object_pool/VT3TestPool.iop"
)

include(GoogleTest)
# Listing the tests takes longer than the default 5 seconds on a slow runner
gtest_discover_tests(unit_tests name_tests identifier_tests DISCOVERY_TIMEOUT
                     60)
