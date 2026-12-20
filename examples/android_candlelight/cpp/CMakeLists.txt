cmake_minimum_required(VERSION 3.16)

project(candlelight_test LANGUAGES CXX)

# The stack from this checkout, with only the Android candleLight driver
set(CAN_DRIVER "AndroidCandleLight")
set(BUILD_TESTING OFF)
add_subdirectory(${CMAKE_CURRENT_SOURCE_DIR}/../../.. agisostack)

add_library(candlelight_test SHARED native_bridge.cpp)
target_compile_features(candlelight_test PRIVATE cxx_std_11)
target_link_libraries(candlelight_test PRIVATE isobus::HardwareIntegration
                                               isobus::Isobus log)
