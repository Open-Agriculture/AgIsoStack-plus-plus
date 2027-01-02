//================================================================================================
/// @file tc_server_tests.cpp
///
/// @brief Unit tests for the TaskControllerServer class.
/// @author Adrian Del Grosso
///
/// @copyright 2024 The Open-Agriculture Developers
//================================================================================================
#include <gtest/gtest.h>

#include "isobus/hardware_integration/can_hardware_interface.hpp"
#include "isobus/hardware_integration/virtual_can_plugin.hpp"
#include "isobus/isobus/can_network_manager.hpp"
#include "isobus/isobus/can_stack_logger.hpp"
#include "isobus/isobus/isobus_device_descriptor_object_pool_helpers.hpp"
#include "isobus/isobus/isobus_task_controller_client.hpp"
#include "isobus/isobus/isobus_task_controller_server.hpp"
#include "isobus/utility/system_timing.hpp"

#include "helpers/control_function_helpers.hpp"
#include "helpers/messaging_helpers.hpp"
#include "helpers/test_fixture.hpp"

#include <chrono>
#include <functional>
#include <future>
#include <memory>
#include <thread>

using namespace isobus;

// clang-format off
// array size is 2356
// This is the binary version of the example program's DDOP when it gets serialized
constexpr std::uint8_t testDDOP[]  = {
  0x44, 0x56, 0x43, 0x00, 0x00, 0x11, 0x49, 0x73, 0x6f, 0x62, 0x75, 0x73, 0x2b, 0x2b, 0x20, 0x55, 
  0x6e, 0x69, 0x74, 0x54, 0x65, 0x73, 0x74, 0x05, 0x31, 0x2e, 0x30, 0x2e, 0x30, 0x02, 0x00, 0x00, 
  0x08, 0x00, 0x80, 0x0c, 0xa0, 0x03, 0x31, 0x32, 0x33, 0x49, 0x2b, 0x2b, 0x31, 0x2e, 0x30, 0x20, 
  0x65, 0x6e, 0x50, 0x00, 0x55, 0x55, 0xff, 0x44, 0x45, 0x54, 0x01, 0x00, 0x01, 0x07, 0x53, 0x70, 
  0x72, 0x61, 0x79, 0x65, 0x72, 0x00, 0x00, 0x00, 0x00, 0x02, 0x00, 0x02, 0x00, 0x04, 0x00, 0x44, 
  0x50, 0x44, 0x02, 0x00, 0x8d, 0x00, 0x01, 0x08, 0x11, 0x41, 0x63, 0x74, 0x75, 0x61, 0x6c, 0x20, 
  0x57, 0x6f, 0x72, 0x6b, 0x20, 0x53, 0x74, 0x61, 0x74, 0x65, 0xff, 0xff, 0x44, 0x50, 0x44, 0x03, 
  0x00, 0x03, 0x00, 0x00, 0x10, 0x12, 0x52, 0x65, 0x71, 0x75, 0x65, 0x73, 0x74, 0x20, 0x44, 0x65, 
  0x66, 0x61, 0x75, 0x6c, 0x74, 0x20, 0x50, 0x44, 0xff, 0xff, 0x44, 0x50, 0x44, 0x04, 0x00, 0x77, 
  0x00, 0x03, 0x10, 0x0a, 0x54, 0x6f, 0x74, 0x61, 0x6c, 0x20, 0x54, 0x69, 0x6d, 0x65, 0x3b, 0x04, 
  0x44, 0x45, 0x54, 0x05, 0x00, 0x06, 0x09, 0x43, 0x6f, 0x6e, 0x6e, 0x65, 0x63, 0x74, 0x6f, 0x72, 
  0x01, 0x00, 0x01, 0x00, 0x03, 0x00, 0x06, 0x00, 0x07, 0x00, 0x08, 0x00, 0x44, 0x50, 0x44, 0x06, 
  0x00, 0x86, 0x00, 0x02, 0x00, 0x0b, 0x43, 0x6f, 0x6e, 0x6e, 0x65, 0x63, 0x74, 0x6f, 0x72, 0x20, 
  0x58, 0x3c, 0x04, 0x44, 0x50, 0x44, 0x07, 0x00, 0x87, 0x00, 0x02, 0x00, 0x0b, 0x43, 0x6f, 0x6e, 
  0x6e, 0x65, 0x63, 0x74, 0x6f, 0x72, 0x20, 0x59, 0x3c, 0x04, 0x44, 0x50, 0x54, 0x08, 0x00, 0x9d, 
  0x00, 0x09, 0x00, 0x00, 0x00, 0x04, 0x54, 0x79, 0x70, 0x65, 0xff, 0xff, 0x44, 0x45, 0x54, 0x09, 
  0x00, 0x02, 0x04, 0x42, 0x6f, 0x6f, 0x6d, 0x02, 0x00, 0x01, 0x00, 0x17, 0x00, 0x0f, 0x00, 0x10, 
  0x00, 0x11, 0x00, 0x0b, 0x00, 0x0e, 0x00, 0x12, 0x04, 0x22, 0x04, 0x12, 0x00, 0x13, 0x00, 0x14, 
  0x00, 0x15, 0x00, 0x16, 0x00, 0x17, 0x00, 0x18, 0x00, 0x19, 0x00, 0x1a, 0x00, 0x1b, 0x00, 0x1c, 
  0x00, 0x1d, 0x00, 0x1e, 0x00, 0x1f, 0x00, 0x20, 0x00, 0x21, 0x00, 0x44, 0x50, 0x54, 0x0f, 0x00, 
  0x86, 0x00, 0x00, 0x00, 0x00, 0x00, 0x08, 0x4f, 0x66, 0x66, 0x73, 0x65, 0x74, 0x20, 0x58, 0x3c, 
  0x04, 0x44, 0x50, 0x54, 0x10, 0x00, 0x87, 0x00, 0x00, 0x00, 0x00, 0x00, 0x08, 0x4f, 0x66, 0x66, 
  0x73, 0x65, 0x74, 0x20, 0x59, 0x3c, 0x04, 0x44, 0x50, 0x54, 0x11, 0x00, 0x88, 0x00, 0x00, 0x00, 
  0x00, 0x00, 0x08, 0x4f, 0x66, 0x66, 0x73, 0x65, 0x74, 0x20, 0x5a, 0x3c, 0x04, 0x44, 0x50, 0x44, 
  0x0b, 0x00, 0x43, 0x00, 0x01, 0x08, 0x14, 0x41, 0x63, 0x74, 0x75, 0x61, 0x6c, 0x20, 0x57, 0x6f, 
  0x72, 0x6b, 0x69, 0x6e, 0x67, 0x20, 0x57, 0x69, 0x64, 0x74, 0x68, 0x3d, 0x04, 0x44, 0x50, 0x44, 
  0x0d, 0x00, 0x21, 0x01, 0x03, 0x08, 0x13, 0x53, 0x65, 0x74, 0x70, 0x6f, 0x69, 0x6e, 0x74, 0x20, 
  0x57, 0x6f, 0x72, 0x6b, 0x20, 0x53, 0x74, 0x61, 0x74, 0x65, 0xff, 0xff, 0x44, 0x50, 0x44, 0x0c, 
  0x00, 0x74, 0x00, 0x01, 0x10, 0x0a, 0x41, 0x72, 0x65, 0x61, 0x20, 0x54, 0x6f, 0x74, 0x61, 0x6c, 
  0x3a, 0x04, 0x44, 0x50, 0x44, 0x0e, 0x00, 0xa0, 0x00, 0x03, 0x09, 0x15, 0x53, 0x65, 0x63, 0x74, 
  0x69, 0x6f, 0x6e, 0x20, 0x43, 0x6f, 0x6e, 0x74, 0x72, 0x6f, 0x6c, 0x20, 0x53, 0x74, 0x61, 0x74, 
  0x65, 0xff, 0xff, 0x44, 0x45, 0x54, 0x32, 0x04, 0x03, 0x07, 0x50, 0x72, 0x6f, 0x64, 0x75, 0x63, 
  0x74, 0x03, 0x00, 0x09, 0x00, 0x07, 0x00, 0x33, 0x04, 0x34, 0x04, 0x35, 0x04, 0x36, 0x04, 0x37, 
  0x04, 0x38, 0x04, 0x39, 0x04, 0x44, 0x50, 0x44, 0x33, 0x04, 0x49, 0x00, 0x01, 0x09, 0x0d, 0x54, 
  0x61, 0x6e, 0x6b, 0x20, 0x43, 0x61, 0x70, 0x61, 0x63, 0x69, 0x74, 0x79, 0x3e, 0x04, 0x44, 0x50, 
  0x44, 0x34, 0x04, 0x48, 0x00, 0x03, 0x09, 0x0b, 0x54, 0x61, 0x6e, 0x6b, 0x20, 0x56, 0x6f, 0x6c, 
  0x75, 0x6d, 0x65, 0x3e, 0x04, 0x44, 0x50, 0x44, 0x35, 0x04, 0x45, 0x01, 0x01, 0x10, 0x15, 0x4c, 
  0x69, 0x66, 0x65, 0x74, 0x69, 0x6d, 0x65, 0x20, 0x54, 0x6f, 0x74, 0x61, 0x6c, 0x20, 0x56, 0x6f, 
  0x6c, 0x75, 0x6d, 0x65, 0x3e, 0x04, 0x44, 0x50, 0x44, 0x36, 0x04, 0x9e, 0x00, 0x03, 0x09, 0x10, 
  0x52, 0x78, 0x20, 0x43, 0x6f, 0x6e, 0x74, 0x72, 0x6f, 0x6c, 0x20, 0x53, 0x74, 0x61, 0x74, 0x65, 
  0xff, 0xff, 0x44, 0x50, 0x44, 0x38, 0x04, 0x01, 0x00, 0x03, 0x08, 0x0b, 0x54, 0x61, 0x72, 0x67, 
  0x65, 0x74, 0x20, 0x52, 0x61, 0x74, 0x65, 0x3f, 0x04, 0x44, 0x50, 0x44, 0x39, 0x04, 0x02, 0x00, 
  0x01, 0x09, 0x0b, 0x41, 0x63, 0x74, 0x75, 0x61, 0x6c, 0x20, 0x52, 0x61, 0x74, 0x65, 0x3f, 0x04, 
  0x44, 0x50, 0x54, 0x37, 0x04, 0xb3, 0x00, 0x03, 0x00, 0x00, 0x00, 0x0e, 0x4f, 0x70, 0x65, 0x72, 
  0x61, 0x74, 0x69, 0x6f, 0x6e, 0x20, 0x54, 0x79, 0x70, 0x65, 0xff, 0xff, 0x44, 0x45, 0x54, 0x12, 
  0x00, 0x04, 0x09, 0x53, 0x65, 0x63, 0x74, 0x69, 0x6f, 0x6e, 0x20, 0x30, 0x04, 0x00, 0x09, 0x00, 
  0x03, 0x00, 0x12, 0x02, 0x12, 0x01, 0x12, 0x03, 0x44, 0x50, 0x54, 0x12, 0x01, 0x86, 0x00, 0xec, 
  0xff, 0xff, 0xff, 0x08, 0x4f, 0x66, 0x66, 0x73, 0x65, 0x74, 0x20, 0x58, 0x3d, 0x04, 0x44, 0x50, 
  0x54, 0x12, 0x02, 0x87, 0x00, 0x07, 0xbd, 0xff, 0xff, 0x08, 0x4f, 0x66, 0x66, 0x73, 0x65, 0x74, 
  0x20, 0x59, 0x3d, 0x04, 0x44, 0x50, 0x54, 0x12, 0x03, 0x43, 0x00, 0xee, 0x08, 0x00, 0x00, 0x05, 
  0x57, 0x69, 0x64, 0x74, 0x68, 0x3d, 0x04, 0x44, 0x45, 0x54, 0x13, 0x00, 0x04, 0x09, 0x53, 0x65, 
  0x63, 0x74, 0x69, 0x6f, 0x6e, 0x20, 0x31, 0x05, 0x00, 0x09, 0x00, 0x03, 0x00, 0x13, 0x02, 0x13, 
  0x01, 0x13, 0x03, 0x44, 0x50, 0x54, 0x13, 0x01, 0x86, 0x00, 0xec, 0xff, 0xff, 0xff, 0x08, 0x4f, 
  0x66, 0x66, 0x73, 0x65, 0x74, 0x20, 0x58, 0x3d, 0x04, 0x44, 0x50, 0x54, 0x13, 0x02, 0x87, 0x00, 
  0xf5, 0xc5, 0xff, 0xff, 0x08, 0x4f, 0x66, 0x66, 0x73, 0x65, 0x74, 0x20, 0x59, 0x3d, 0x04, 0x44, 
  0x50, 0x54, 0x13, 0x03, 0x43, 0x00, 0xee, 0x08, 0x00, 0x00, 0x05, 0x57, 0x69, 0x64, 0x74, 0x68, 
  0x3d, 0x04, 0x44, 0x45, 0x54, 0x14, 0x00, 0x04, 0x09, 0x53, 0x65, 0x63, 0x74, 0x69, 0x6f, 0x6e, 
  0x20, 0x32, 0x06, 0x00, 0x09, 0x00, 0x03, 0x00, 0x14, 0x02, 0x14, 0x01, 0x14, 0x03, 0x44, 0x50, 
  0x54, 0x14, 0x01, 0x86, 0x00, 0xec, 0xff, 0xff, 0xff, 0x08, 0x4f, 0x66, 0x66, 0x73, 0x65, 0x74, 
  0x20, 0x58, 0x3d, 0x04, 0x44, 0x50, 0x54, 0x14, 0x02, 0x87, 0x00, 0xe3, 0xce, 0xff, 0xff, 0x08, 
  0x4f, 0x66, 0x66, 0x73, 0x65, 0x74, 0x20, 0x59, 0x3d, 0x04, 0x44, 0x50, 0x54, 0x14, 0x03, 0x43, 
  0x00, 0xee, 0x08, 0x00, 0x00, 0x05, 0x57, 0x69, 0x64, 0x74, 0x68, 0x3d, 0x04, 0x44, 0x45, 0x54, 
  0x15, 0x00, 0x04, 0x09, 0x53, 0x65, 0x63, 0x74, 0x69, 0x6f, 0x6e, 0x20, 0x33, 0x07, 0x00, 0x09, 
  0x00, 0x03, 0x00, 0x15, 0x02, 0x15, 0x01, 0x15, 0x03, 0x44, 0x50, 0x54, 0x15, 0x01, 0x86, 0x00, 
  0xec, 0xff, 0xff, 0xff, 0x08, 0x4f, 0x66, 0x66, 0x73, 0x65, 0x74, 0x20, 0x58, 0x3d, 0x04, 0x44, 
  0x50, 0x54, 0x15, 0x02, 0x87, 0x00, 0xd1, 0xd7, 0xff, 0xff, 0x08, 0x4f, 0x66, 0x66, 0x73, 0x65, 
  0x74, 0x20, 0x59, 0x3d, 0x04, 0x44, 0x50, 0x54, 0x15, 0x03, 0x43, 0x00, 0xee, 0x08, 0x00, 0x00, 
  0x05, 0x57, 0x69, 0x64, 0x74, 0x68, 0x3d, 0x04, 0x44, 0x45, 0x54, 0x16, 0x00, 0x04, 0x09, 0x53, 
  0x65, 0x63, 0x74, 0x69, 0x6f, 0x6e, 0x20, 0x34, 0x08, 0x00, 0x09, 0x00, 0x03, 0x00, 0x16, 0x02, 
  0x16, 0x01, 0x16, 0x03, 0x44, 0x50, 0x54, 0x16, 0x01, 0x86, 0x00, 0xec, 0xff, 0xff, 0xff, 0x08, 
  0x4f, 0x66, 0x66, 0x73, 0x65, 0x74, 0x20, 0x58, 0x3d, 0x04, 0x44, 0x50, 0x54, 0x16, 0x02, 0x87, 
  0x00, 0xbf, 0xe0, 0xff, 0xff, 0x08, 0x4f, 0x66, 0x66, 0x73, 0x65, 0x74, 0x20, 0x59, 0x3d, 0x04, 
  0x44, 0x50, 0x54, 0x16, 0x03, 0x43, 0x00, 0xee, 0x08, 0x00, 0x00, 0x05, 0x57, 0x69, 0x64, 0x74, 
  0x68, 0x3d, 0x04, 0x44, 0x45, 0x54, 0x17, 0x00, 0x04, 0x09, 0x53, 0x65, 0x63, 0x74, 0x69, 0x6f, 
  0x6e, 0x20, 0x35, 0x09, 0x00, 0x09, 0x00, 0x03, 0x00, 0x17, 0x02, 0x17, 0x01, 0x17, 0x03, 0x44, 
  0x50, 0x54, 0x17, 0x01, 0x86, 0x00, 0xec, 0xff, 0xff, 0xff, 0x08, 0x4f, 0x66, 0x66, 0x73, 0x65, 
  0x74, 0x20, 0x58, 0x3d, 0x04, 0x44, 0x50, 0x54, 0x17, 0x02, 0x87, 0x00, 0xad, 0xe9, 0xff, 0xff, 
  0x08, 0x4f, 0x66, 0x66, 0x73, 0x65, 0x74, 0x20, 0x59, 0x3d, 0x04, 0x44, 0x50, 0x54, 0x17, 0x03, 
  0x43, 0x00, 0xee, 0x08, 0x00, 0x00, 0x05, 0x57, 0x69, 0x64, 0x74, 0x68, 0x3d, 0x04, 0x44, 0x45, 
  0x54, 0x18, 0x00, 0x04, 0x09, 0x53, 0x65, 0x63, 0x74, 0x69, 0x6f, 0x6e, 0x20, 0x36, 0x0a, 0x00, 
  0x09, 0x00, 0x03, 0x00, 0x18, 0x02, 0x18, 0x01, 0x18, 0x03, 0x44, 0x50, 0x54, 0x18, 0x01, 0x86, 
  0x00, 0xec, 0xff, 0xff, 0xff, 0x08, 0x4f, 0x66, 0x66, 0x73, 0x65, 0x74, 0x20, 0x58, 0x3d, 0x04, 
  0x44, 0x50, 0x54, 0x18, 0x02, 0x87, 0x00, 0x9b, 0xf2, 0xff, 0xff, 0x08, 0x4f, 0x66, 0x66, 0x73, 
  0x65, 0x74, 0x20, 0x59, 0x3d, 0x04, 0x44, 0x50, 0x54, 0x18, 0x03, 0x43, 0x00, 0xee, 0x08, 0x00, 
  0x00, 0x05, 0x57, 0x69, 0x64, 0x74, 0x68, 0x3d, 0x04, 0x44, 0x45, 0x54, 0x19, 0x00, 0x04, 0x09, 
  0x53, 0x65, 0x63, 0x74, 0x69, 0x6f, 0x6e, 0x20, 0x37, 0x0b, 0x00, 0x09, 0x00, 0x03, 0x00, 0x19, 
  0x02, 0x19, 0x01, 0x19, 0x03, 0x44, 0x50, 0x54, 0x19, 0x01, 0x86, 0x00, 0xec, 0xff, 0xff, 0xff, 
  0x08, 0x4f, 0x66, 0x66, 0x73, 0x65, 0x74, 0x20, 0x58, 0x3d, 0x04, 0x44, 0x50, 0x54, 0x19, 0x02, 
  0x87, 0x00, 0x89, 0xfb, 0xff, 0xff, 0x08, 0x4f, 0x66, 0x66, 0x73, 0x65, 0x74, 0x20, 0x59, 0x3d, 
  0x04, 0x44, 0x50, 0x54, 0x19, 0x03, 0x43, 0x00, 0xee, 0x08, 0x00, 0x00, 0x05, 0x57, 0x69, 0x64, 
  0x74, 0x68, 0x3d, 0x04, 0x44, 0x45, 0x54, 0x1a, 0x00, 0x04, 0x09, 0x53, 0x65, 0x63, 0x74, 0x69, 
  0x6f, 0x6e, 0x20, 0x38, 0x0c, 0x00, 0x09, 0x00, 0x03, 0x00, 0x1a, 0x02, 0x1a, 0x01, 0x1a, 0x03, 
  0x44, 0x50, 0x54, 0x1a, 0x01, 0x86, 0x00, 0xec, 0xff, 0xff, 0xff, 0x08, 0x4f, 0x66, 0x66, 0x73, 
  0x65, 0x74, 0x20, 0x58, 0x3d, 0x04, 0x44, 0x50, 0x54, 0x1a, 0x02, 0x87, 0x00, 0x77, 0x04, 0x00, 
  0x00, 0x08, 0x4f, 0x66, 0x66, 0x73, 0x65, 0x74, 0x20, 0x59, 0x3d, 0x04, 0x44, 0x50, 0x54, 0x1a, 
  0x03, 0x43, 0x00, 0xee, 0x08, 0x00, 0x00, 0x05, 0x57, 0x69, 0x64, 0x74, 0x68, 0x3d, 0x04, 0x44, 
  0x45, 0x54, 0x1b, 0x00, 0x04, 0x09, 0x53, 0x65, 0x63, 0x74, 0x69, 0x6f, 0x6e, 0x20, 0x39, 0x0d, 
  0x00, 0x09, 0x00, 0x03, 0x00, 0x1b, 0x02, 0x1b, 0x01, 0x1b, 0x03, 0x44, 0x50, 0x54, 0x1b, 0x01, 
  0x86, 0x00, 0xec, 0xff, 0xff, 0xff, 0x08, 0x4f, 0x66, 0x66, 0x73, 0x65, 0x74, 0x20, 0x58, 0x3d, 
  0x04, 0x44, 0x50, 0x54, 0x1b, 0x02, 0x87, 0x00, 0x65, 0x0d, 0x00, 0x00, 0x08, 0x4f, 0x66, 0x66, 
  0x73, 0x65, 0x74, 0x20, 0x59, 0x3d, 0x04, 0x44, 0x50, 0x54, 0x1b, 0x03, 0x43, 0x00, 0xee, 0x08, 
  0x00, 0x00, 0x05, 0x57, 0x69, 0x64, 0x74, 0x68, 0x3d, 0x04, 0x44, 0x45, 0x54, 0x1c, 0x00, 0x04, 
  0x0a, 0x53, 0x65, 0x63, 0x74, 0x69, 0x6f, 0x6e, 0x20, 0x31, 0x30, 0x0e, 0x00, 0x09, 0x00, 0x03, 
  0x00, 0x1c, 0x02, 0x1c, 0x01, 0x1c, 0x03, 0x44, 0x50, 0x54, 0x1c, 0x01, 0x86, 0x00, 0xec, 0xff, 
  0xff, 0xff, 0x08, 0x4f, 0x66, 0x66, 0x73, 0x65, 0x74, 0x20, 0x58, 0x3d, 0x04, 0x44, 0x50, 0x54, 
  0x1c, 0x02, 0x87, 0x00, 0x53, 0x16, 0x00, 0x00, 0x08, 0x4f, 0x66, 0x66, 0x73, 0x65, 0x74, 0x20, 
  0x59, 0x3d, 0x04, 0x44, 0x50, 0x54, 0x1c, 0x03, 0x43, 0x00, 0xee, 0x08, 0x00, 0x00, 0x05, 0x57, 
  0x69, 0x64, 0x74, 0x68, 0x3d, 0x04, 0x44, 0x45, 0x54, 0x1d, 0x00, 0x04, 0x0a, 0x53, 0x65, 0x63, 
  0x74, 0x69, 0x6f, 0x6e, 0x20, 0x31, 0x31, 0x0f, 0x00, 0x09, 0x00, 0x03, 0x00, 0x1d, 0x02, 0x1d, 
  0x01, 0x1d, 0x03, 0x44, 0x50, 0x54, 0x1d, 0x01, 0x86, 0x00, 0xec, 0xff, 0xff, 0xff, 0x08, 0x4f, 
  0x66, 0x66, 0x73, 0x65, 0x74, 0x20, 0x58, 0x3d, 0x04, 0x44, 0x50, 0x54, 0x1d, 0x02, 0x87, 0x00, 
  0x41, 0x1f, 0x00, 0x00, 0x08, 0x4f, 0x66, 0x66, 0x73, 0x65, 0x74, 0x20, 0x59, 0x3d, 0x04, 0x44, 
  0x50, 0x54, 0x1d, 0x03, 0x43, 0x00, 0xee, 0x08, 0x00, 0x00, 0x05, 0x57, 0x69, 0x64, 0x74, 0x68, 
  0x3d, 0x04, 0x44, 0x45, 0x54, 0x1e, 0x00, 0x04, 0x0a, 0x53, 0x65, 0x63, 0x74, 0x69, 0x6f, 0x6e, 
  0x20, 0x31, 0x32, 0x10, 0x00, 0x09, 0x00, 0x03, 0x00, 0x1e, 0x02, 0x1e, 0x01, 0x1e, 0x03, 0x44, 
  0x50, 0x54, 0x1e, 0x01, 0x86, 0x00, 0xec, 0xff, 0xff, 0xff, 0x08, 0x4f, 0x66, 0x66, 0x73, 0x65, 
  0x74, 0x20, 0x58, 0x3d, 0x04, 0x44, 0x50, 0x54, 0x1e, 0x02, 0x87, 0x00, 0x2f, 0x28, 0x00, 0x00, 
  0x08, 0x4f, 0x66, 0x66, 0x73, 0x65, 0x74, 0x20, 0x59, 0x3d, 0x04, 0x44, 0x50, 0x54, 0x1e, 0x03, 
  0x43, 0x00, 0xee, 0x08, 0x00, 0x00, 0x05, 0x57, 0x69, 0x64, 0x74, 0x68, 0x3d, 0x04, 0x44, 0x45, 
  0x54, 0x1f, 0x00, 0x04, 0x0a, 0x53, 0x65, 0x63, 0x74, 0x69, 0x6f, 0x6e, 0x20, 0x31, 0x33, 0x11, 
  0x00, 0x09, 0x00, 0x03, 0x00, 0x1f, 0x02, 0x1f, 0x01, 0x1f, 0x03, 0x44, 0x50, 0x54, 0x1f, 0x01, 
  0x86, 0x00, 0xec, 0xff, 0xff, 0xff, 0x08, 0x4f, 0x66, 0x66, 0x73, 0x65, 0x74, 0x20, 0x58, 0x3d, 
  0x04, 0x44, 0x50, 0x54, 0x1f, 0x02, 0x87, 0x00, 0x1d, 0x31, 0x00, 0x00, 0x08, 0x4f, 0x66, 0x66, 
  0x73, 0x65, 0x74, 0x20, 0x59, 0x3d, 0x04, 0x44, 0x50, 0x54, 0x1f, 0x03, 0x43, 0x00, 0xee, 0x08, 
  0x00, 0x00, 0x05, 0x57, 0x69, 0x64, 0x74, 0x68, 0x3d, 0x04, 0x44, 0x45, 0x54, 0x20, 0x00, 0x04, 
  0x0a, 0x53, 0x65, 0x63, 0x74, 0x69, 0x6f, 0x6e, 0x20, 0x31, 0x34, 0x12, 0x00, 0x09, 0x00, 0x03, 
  0x00, 0x20, 0x02, 0x20, 0x01, 0x20, 0x03, 0x44, 0x50, 0x54, 0x20, 0x01, 0x86, 0x00, 0xec, 0xff, 
  0xff, 0xff, 0x08, 0x4f, 0x66, 0x66, 0x73, 0x65, 0x74, 0x20, 0x58, 0x3d, 0x04, 0x44, 0x50, 0x54, 
  0x20, 0x02, 0x87, 0x00, 0x0b, 0x3a, 0x00, 0x00, 0x08, 0x4f, 0x66, 0x66, 0x73, 0x65, 0x74, 0x20, 
  0x59, 0x3d, 0x04, 0x44, 0x50, 0x54, 0x20, 0x03, 0x43, 0x00, 0xee, 0x08, 0x00, 0x00, 0x05, 0x57, 
  0x69, 0x64, 0x74, 0x68, 0x3d, 0x04, 0x44, 0x45, 0x54, 0x21, 0x00, 0x04, 0x0a, 0x53, 0x65, 0x63, 
  0x74, 0x69, 0x6f, 0x6e, 0x20, 0x31, 0x35, 0x13, 0x00, 0x09, 0x00, 0x03, 0x00, 0x21, 0x02, 0x21, 
  0x01, 0x21, 0x03, 0x44, 0x50, 0x54, 0x21, 0x01, 0x86, 0x00, 0xec, 0xff, 0xff, 0xff, 0x08, 0x4f, 
  0x66, 0x66, 0x73, 0x65, 0x74, 0x20, 0x58, 0x3d, 0x04, 0x44, 0x50, 0x54, 0x21, 0x02, 0x87, 0x00, 
  0xf9, 0x42, 0x00, 0x00, 0x08, 0x4f, 0x66, 0x66, 0x73, 0x65, 0x74, 0x20, 0x59, 0x3d, 0x04, 0x44, 
  0x50, 0x54, 0x21, 0x03, 0x43, 0x00, 0xee, 0x08, 0x00, 0x00, 0x05, 0x57, 0x69, 0x64, 0x74, 0x68, 
  0x3d, 0x04, 0x44, 0x50, 0x44, 0x12, 0x04, 0xa1, 0x00, 0x01, 0x08, 0x16, 0x41, 0x63, 0x74, 0x75, 
  0x61, 0x6c, 0x20, 0x57, 0x6f, 0x72, 0x6b, 0x20, 0x53, 0x74, 0x61, 0x74, 0x65, 0x20, 0x31, 0x2d, 
  0x31, 0x36, 0xff, 0xff, 0x44, 0x50, 0x44, 0x22, 0x04, 0x22, 0x01, 0x03, 0x08, 0x18, 0x53, 0x65, 
  0x74, 0x70, 0x6f, 0x69, 0x6e, 0x74, 0x20, 0x57, 0x6f, 0x72, 0x6b, 0x20, 0x53, 0x74, 0x61, 0x74, 
  0x65, 0x20, 0x31, 0x2d, 0x31, 0x36, 0xff, 0xff, 0x44, 0x56, 0x50, 0x3c, 0x04, 0x00, 0x00, 0x00, 
  0x00, 0x00, 0x00, 0x80, 0x3f, 0x00, 0x02, 0x6d, 0x6d, 0x44, 0x56, 0x50, 0x3d, 0x04, 0x00, 0x00, 
  0x00, 0x00, 0x6f, 0x12, 0x83, 0x3a, 0x00, 0x01, 0x6d, 0x44, 0x56, 0x50, 0x3a, 0x04, 0x00, 0x00, 
  0x00, 0x00, 0x00, 0x00, 0x80, 0x3f, 0x00, 0x03, 0x6d, 0x5e, 0x32, 0x44, 0x56, 0x50, 0x3e, 0x04, 
  0x00, 0x00, 0x00, 0x00, 0x6f, 0x12, 0x83, 0x3a, 0x00, 0x01, 0x4c, 0x44, 0x56, 0x50, 0x3b, 0x04, 
  0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x80, 0x3f, 0x01, 0x07, 0x6d, 0x69, 0x6e, 0x75, 0x74, 0x65, 
  0x73, 0x44, 0x56, 0x50, 0x3f, 0x04, 0x00, 0x00, 0x00, 0x00, 0x6f, 0x12, 0x83, 0x3a, 0x01, 0x04, 
  0x4c, 0x2f, 0x68, 0x61
};

// clang-format on

class DerivedTcServer : public TaskControllerServer
{
public:
	DerivedTcServer(std::shared_ptr<InternalControlFunction> internalControlFunction,
	                std::uint8_t numberBoomsSupported,
	                std::uint8_t numberSectionsSupported,
	                std::uint8_t numberChannelsSupportedForPositionBasedControl,
	                const TaskControllerOptions &options,
	                TaskControllerVersion versionToReport = TaskControllerVersion::SecondPublishedEdition) :
	  TaskControllerServer(internalControlFunction,
	                       numberBoomsSupported,
	                       numberSectionsSupported,
	                       numberChannelsSupportedForPositionBasedControl,
	                       options,
	                       versionToReport)
	{
	}

	bool activate_object_pool(std::shared_ptr<ControlFunction>, ObjectPoolActivationError &activationError, ObjectPoolErrorCodes &poolError, std::uint16_t &parentObject, std::uint16_t &faultyObject) override
	{
		if (failActivations)
		{
			activationError = ObjectPoolActivationError::ThereAreErrorsInTheDDOP;
			poolError = ObjectPoolErrorCodes::UnknownObjectReference;
			if (reportFaultyObject)
			{
				parentObject = 1234;
				faultyObject = 789;
			}
		}
		return !failActivations;
	}

	bool change_designator(std::shared_ptr<ControlFunction>, std::uint16_t, const std::vector<std::uint8_t> &designator) override
	{
		designators.push_back(designator);
		return true;
	}

	bool deactivate_object_pool(std::shared_ptr<ControlFunction>) override
	{
		deactivated = true;
		return true;
	}

	bool delete_device_descriptor_object_pool(std::shared_ptr<ControlFunction>, ObjectPoolDeletionErrors &errorCode) override
	{
		if (failDeletions)
		{
			errorCode = ObjectPoolDeletionErrors::ObjectPoolIsReferencedByTaskData;
		}
		return !failDeletions;
	}

	bool get_is_stored_device_descriptor_object_pool_by_structure_label(std::shared_ptr<ControlFunction>, const std::vector<std::uint8_t> &, const std::vector<std::uint8_t> &) override
	{
		return !testStructureLabel.empty();
	}

	bool get_is_stored_device_descriptor_object_pool_by_localization_label(std::shared_ptr<ControlFunction>, const std::array<std::uint8_t, 7> &) override
	{
		return 0 != testLocalizationLabel.at(0);
	}

	bool get_is_enough_memory_available(std::uint32_t) override
	{
		return enoughMemory;
	}

	void identify_task_controller(std::uint8_t tcNumber) override
	{
		identifyTC = tcNumber;
	}

	void on_client_timeout(std::shared_ptr<ControlFunction>) override
	{
	}

	void on_process_data_acknowledge(std::shared_ptr<ControlFunction>, std::uint16_t, std::uint16_t, std::uint8_t, ProcessDataCommands command) override
	{
		acknowledgedCommand = command;
	}

	void on_client_version_received(std::shared_ptr<ControlFunction>, std::uint8_t version) override
	{
		lastClientVersion = version;
		lastClientVersionReceived = true;
	}

	bool on_value_command(std::shared_ptr<ControlFunction>, std::uint16_t, std::uint16_t, std::int32_t, std::uint8_t &) override
	{
		return true;
	}

	bool store_device_descriptor_object_pool(std::shared_ptr<ControlFunction>, const std::vector<std::uint8_t> &, bool) override
	{
		return true;
	}

	void test_receive_message(const CANMessage &message, void *parent)
	{
		TaskControllerServer::store_rx_message(message, parent);
	}

	std::uint32_t get_client_status() const
	{
		std::uint32_t retVal = 0;

		EXPECT_FALSE(activeClients.empty());
		if (!activeClients.empty())
		{
			retVal = activeClients.back()->statusBitfield;
		}
		return retVal;
	}

	bool send_status() const
	{
		return send_status_message();
	}

	std::size_t get_number_of_active_clients() const
	{
		return activeClients.size();
	}

	std::vector<std::uint8_t> testStructureLabel;
	std::array<std::uint8_t, 7> testLocalizationLabel = { 0 };
	std::uint8_t identifyTC = 0xFF;
	bool failActivations = false;
	bool reportFaultyObject = true;
	std::vector<std::vector<std::uint8_t>> designators;
	ProcessDataCommands acknowledgedCommand = ProcessDataCommands::Reserved;
	bool failDeletions = false;
	bool deactivated = false;
	bool enoughMemory = true;
	std::uint8_t lastClientVersion = 0xFF;
	bool lastClientVersionReceived = false;
};

void isNack(const CANMessageFrame &frame)
{
	EXPECT_EQ(frame.identifier, 0x18E88887); // Priority 5, source 0x88, destination 0x87
	EXPECT_EQ(8, frame.dataLength);
	EXPECT_EQ(0x01, frame.data[0]);
	EXPECT_EQ(0xFF, frame.data[1]);
	EXPECT_EQ(0xFF, frame.data[2]);
	EXPECT_EQ(0xFF, frame.data[3]);
	EXPECT_EQ(0x88, frame.data[4]);
	EXPECT_EQ(0x00, frame.data[5]);
	EXPECT_EQ(0xCB, frame.data[6]);
	EXPECT_EQ(0x00, frame.data[7]);
}

void isPDNack(const CANMessageFrame &frame)
{
	EXPECT_EQ(frame.identifier, 0x10CB8887); // Priority 4
	EXPECT_EQ(static_cast<std::uint8_t>(TaskControllerServer::ProcessDataCommands::Acknowledge), (frame.data[0] & 0x0F));
}

bool readFrameFilterStatus(VirtualCANPlugin &plugin, CANMessageFrame &frame, test_helpers::TestTimeSource &time_source)
{
	time_source.update_for_ms(5);
	bool retVal = plugin.read_frame(frame);

	if (frame.data[0] == 0xFE) // Filter out status messages
	{
		EXPECT_TRUE(retVal);
		retVal = plugin.read_frame(frame);
	}
	return retVal;
}

void testNackWrapper(VirtualCANPlugin &plugin,
                     DerivedTcServer &server,
                     CANMessageFrame &frame,
                     std::uint8_t mux,
                     std::shared_ptr<InternalControlFunction> icf,
                     std::shared_ptr<PartneredControlFunction> partner,
                     test_helpers::TestTimeSource &time_source)
{
	CANNetworkManager::CANNetwork.process_receive_can_message_frame(test_helpers::create_message_frame(5,
	                                                                                                   0xCB00,
	                                                                                                   icf,
	                                                                                                   partner,
	                                                                                                   {
	                                                                                                     mux,
	                                                                                                     0xFF,
	                                                                                                     0xFF,
	                                                                                                     0xFF,
	                                                                                                     0xFF,
	                                                                                                     0xFF,
	                                                                                                     0xFF,
	                                                                                                     0xFF,

	                                                                                                   }));
	CANNetworkManager::CANNetwork.update();
	server.update();
	EXPECT_TRUE(readFrameFilterStatus(plugin, frame, time_source));
	isNack(frame);
}

void testPDNackWrapper(VirtualCANPlugin &plugin,
                       DerivedTcServer &server,
                       CANMessageFrame &frame,
                       std::uint8_t mux,
                       std::shared_ptr<InternalControlFunction> icf,
                       std::shared_ptr<PartneredControlFunction> partner,
                       test_helpers::TestTimeSource &time_source)
{
	CANNetworkManager::CANNetwork.process_receive_can_message_frame(test_helpers::create_message_frame(5,
	                                                                                                   0xCB00,
	                                                                                                   icf,
	                                                                                                   partner,
	                                                                                                   {
	                                                                                                     mux,
	                                                                                                     0xFF,
	                                                                                                     0xFF,
	                                                                                                     0xFF,
	                                                                                                     0xFF,
	                                                                                                     0xFF,
	                                                                                                     0xFF,
	                                                                                                     0xFF,

	                                                                                                   }));
	CANNetworkManager::CANNetwork.update();
	server.update();
	EXPECT_TRUE(readFrameFilterStatus(plugin, frame, time_source));
	isPDNack(frame);
}

class TaskControllerServerTest : public AgIsoStackTestFixture
{
	// Wrapper to give tests a more meaningful name - no content.
};

TEST_F(TaskControllerServerTest, MessageEncoding)
{
	VirtualCANPlugin testPlugin;
	testPlugin.open();

	CANHardwareInterface::set_number_of_can_channels(1);
	CANHardwareInterface::assign_can_channel_frame_handler(0, std::make_shared<VirtualCANPlugin>());
	CANHardwareInterface::start(false);

	NAME clientNAME(0);
	clientNAME.set_industry_group(2);
	clientNAME.set_function_code(static_cast<std::uint8_t>(NAME::Function::TaskController));
	auto internalECU = test_helpers::claim_internal_control_function(0x87, 0, time_source);
	auto partnerClient = test_helpers::force_claim_partnered_control_function(0x88, 0);

	DerivedTcServer server(internalECU,
	                       4,
	                       255,
	                       16,
	                       TaskControllerOptions()
	                         .with_documentation()
	                         .with_implement_section_control()
	                         .with_tc_geo_with_position_based_control());
	EXPECT_FALSE(server.get_initialized());
	server.initialize();
	EXPECT_TRUE(server.get_initialized());

	// Test language command interface was initialized
	auto &languageCommand = server.get_language_command_interface();
	EXPECT_TRUE(languageCommand.get_initialized());

	testPlugin.clear_queue();

	// Test that the server responds to requests for version information
	CANNetworkManager::CANNetwork.process_receive_can_message_frame(test_helpers::create_message_frame(5,
	                                                                                                   0xCB00,
	                                                                                                   internalECU,
	                                                                                                   partnerClient,
	                                                                                                   {
	                                                                                                     0x00,
	                                                                                                     0xFF,
	                                                                                                     0xFF,
	                                                                                                     0xFF,
	                                                                                                     0xFF,
	                                                                                                     0xFF,
	                                                                                                     0xFF,
	                                                                                                     0xFF,
	                                                                                                   }));
	CANNetworkManager::CANNetwork.update();
	server.update();
	time_source.update_for_ms(1000);
	CANMessageFrame testFrame = {};
	EXPECT_TRUE(readFrameFilterStatus(testPlugin, testFrame, time_source));
	EXPECT_EQ(testFrame.identifier, 0x14CB8887); // Priority 5, source 0x88, destination 0x87
	EXPECT_EQ(8, testFrame.dataLength);
	EXPECT_EQ(0x10, testFrame.data[0]);
	EXPECT_EQ(0x04, testFrame.data[1]); // version
	EXPECT_EQ(0xFF, testFrame.data[2]); // boot time
	EXPECT_EQ(0x15, testFrame.data[3]); // options
	EXPECT_EQ(0x00, testFrame.data[4]); // options 2 (reserved)
	EXPECT_EQ(0x04, testFrame.data[5]); // booms
	EXPECT_EQ(0xFF, testFrame.data[6]); // sections
	EXPECT_EQ(0x10, testFrame.data[7]); // channels

	// Test that the server also sent a version request to the client
	EXPECT_TRUE(readFrameFilterStatus(testPlugin, testFrame, time_source));
	EXPECT_EQ(testFrame.identifier, 0x14CB8887);
	EXPECT_EQ(0x00, testFrame.data[0]);
	EXPECT_EQ(0xFF, testFrame.data[1]);
	EXPECT_EQ(0xFF, testFrame.data[2]);
	EXPECT_EQ(0xFF, testFrame.data[3]);
	EXPECT_EQ(0xFF, testFrame.data[4]);
	EXPECT_EQ(0xFF, testFrame.data[5]);
	EXPECT_EQ(0xFF, testFrame.data[6]);
	EXPECT_EQ(0xFF, testFrame.data[7]);

	// Try to test all messages that the server should respond to with a NACK at this stage of connection
	testNackWrapper(testPlugin, server, testFrame, static_cast<std::uint8_t>(TaskControllerServer::ProcessDataCommands::DeviceDescriptor), internalECU, partnerClient, time_source); // request structure label
	testNackWrapper(testPlugin, server, testFrame, 0x20 | static_cast<std::uint8_t>(TaskControllerServer::ProcessDataCommands::DeviceDescriptor), internalECU, partnerClient, time_source); // request localization label
	testNackWrapper(testPlugin, server, testFrame, 0x80 | static_cast<std::uint8_t>(TaskControllerServer::ProcessDataCommands::DeviceDescriptor), internalECU, partnerClient, time_source); // activate pool
	testNackWrapper(testPlugin, server, testFrame, static_cast<std::uint8_t>(TaskControllerServer::ProcessDataCommands::Acknowledge), internalECU, partnerClient, time_source);
	testNackWrapper(testPlugin, server, testFrame, 0x0A, internalECU, partnerClient, time_source); // set and ack
	testNackWrapper(testPlugin, server, testFrame, 0x10 | static_cast<std::uint8_t>(TaskControllerServer::ProcessDataCommands::DeviceDescriptor), internalECU, partnerClient, time_source); // Server message
	testNackWrapper(testPlugin, server, testFrame, 0x30 | static_cast<std::uint8_t>(TaskControllerServer::ProcessDataCommands::DeviceDescriptor), internalECU, partnerClient, time_source); // Server message
	testNackWrapper(testPlugin, server, testFrame, 0x50 | static_cast<std::uint8_t>(TaskControllerServer::ProcessDataCommands::DeviceDescriptor), internalECU, partnerClient, time_source); // Server message
	testNackWrapper(testPlugin, server, testFrame, 0x70 | static_cast<std::uint8_t>(TaskControllerServer::ProcessDataCommands::DeviceDescriptor), internalECU, partnerClient, time_source); // Server message
	testNackWrapper(testPlugin, server, testFrame, 0x90 | static_cast<std::uint8_t>(TaskControllerServer::ProcessDataCommands::DeviceDescriptor), internalECU, partnerClient, time_source); // Server message
	testNackWrapper(testPlugin, server, testFrame, 0xB0 | static_cast<std::uint8_t>(TaskControllerServer::ProcessDataCommands::DeviceDescriptor), internalECU, partnerClient, time_source); // Server message
	testNackWrapper(testPlugin, server, testFrame, 0xD0 | static_cast<std::uint8_t>(TaskControllerServer::ProcessDataCommands::DeviceDescriptor), internalECU, partnerClient, time_source); // Server message

	// Test PDNACKs
	testPDNackWrapper(testPlugin, server, testFrame, static_cast<std::uint8_t>(TaskControllerServer::ProcessDataCommands::MeasurementTimeInterval), internalECU, partnerClient, time_source);
	testPDNackWrapper(testPlugin, server, testFrame, static_cast<std::uint8_t>(TaskControllerServer::ProcessDataCommands::MeasurementDistanceInterval), internalECU, partnerClient, time_source);
	testPDNackWrapper(testPlugin, server, testFrame, static_cast<std::uint8_t>(TaskControllerServer::ProcessDataCommands::MeasurementMinimumWithinThreshold), internalECU, partnerClient, time_source);
	testPDNackWrapper(testPlugin, server, testFrame, static_cast<std::uint8_t>(TaskControllerServer::ProcessDataCommands::MeasurementMaximumWithinThreshold), internalECU, partnerClient, time_source);
	testPDNackWrapper(testPlugin, server, testFrame, static_cast<std::uint8_t>(TaskControllerServer::ProcessDataCommands::MeasurementChangeThreshold), internalECU, partnerClient, time_source);

	// Send working set master
	CANNetworkManager::CANNetwork.process_receive_can_message_frame(test_helpers::create_message_frame_broadcast(6,
	                                                                                                             0xFE0D,
	                                                                                                             partnerClient,
	                                                                                                             {
	                                                                                                               0x01,
	                                                                                                               0xFF,
	                                                                                                               0xFF,
	                                                                                                               0xFF,
	                                                                                                               0xFF,
	                                                                                                               0xFF,
	                                                                                                               0xFF,
	                                                                                                               0xFF,
	                                                                                                             }));
	CANNetworkManager::CANNetwork.update();
	server.update();

	// No Request Version until the client asks for ours
	EXPECT_FALSE(readFrameFilterStatus(testPlugin, testFrame, time_source));

	// Request structure label
	CANNetworkManager::CANNetwork.process_receive_can_message_frame(test_helpers::create_message_frame(5,
	                                                                                                   0xCB00,
	                                                                                                   internalECU,
	                                                                                                   partnerClient,
	                                                                                                   {
	                                                                                                     0x01,
	                                                                                                     0xFF,
	                                                                                                     0xFF,
	                                                                                                     0xFF,
	                                                                                                     0xFF,
	                                                                                                     0xFF,
	                                                                                                     0xFF,
	                                                                                                     0xFF,
	                                                                                                   }));
	CANNetworkManager::CANNetwork.update();
	server.update();

	// The client never asked, so the server asks once
	EXPECT_TRUE(readFrameFilterStatus(testPlugin, testFrame, time_source));
	EXPECT_EQ(testFrame.identifier, 0x14CB8887);
	EXPECT_EQ(0x00, testFrame.data[0]);

	EXPECT_TRUE(readFrameFilterStatus(testPlugin, testFrame, time_source));
	EXPECT_EQ(testFrame.identifier, 0x14CB8887); // Priority 5, source 0x88, destination 0x87
	EXPECT_EQ(8, testFrame.dataLength);
	EXPECT_EQ(0x11, testFrame.data[0]);
	EXPECT_EQ(0xFF, testFrame.data[1]);
	EXPECT_EQ(0xFF, testFrame.data[2]);
	EXPECT_EQ(0xFF, testFrame.data[3]);
	EXPECT_EQ(0xFF, testFrame.data[4]);
	EXPECT_EQ(0xFF, testFrame.data[5]);
	EXPECT_EQ(0xFF, testFrame.data[6]);
	EXPECT_EQ(0xFF, testFrame.data[7]);

	// Make sure a valid label is echoed back
	server.testStructureLabel = { 0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07 };
	CANNetworkManager::CANNetwork.process_receive_can_message_frame(test_helpers::create_message_frame(5,
	                                                                                                   0xCB00,
	                                                                                                   internalECU,
	                                                                                                   partnerClient,
	                                                                                                   {
	                                                                                                     0x01,
	                                                                                                     0x01,
	                                                                                                     0x02,
	                                                                                                     0x03,
	                                                                                                     0x04,
	                                                                                                     0x05,
	                                                                                                     0x06,
	                                                                                                     0x07,
	                                                                                                   }));
	CANNetworkManager::CANNetwork.update();
	server.update();
	EXPECT_TRUE(readFrameFilterStatus(testPlugin, testFrame, time_source));
	EXPECT_EQ(testFrame.identifier, 0x14CB8887); // Priority 5, source 0x88, destination 0x87
	EXPECT_EQ(8, testFrame.dataLength);
	EXPECT_EQ(0x11, testFrame.data[0]);
	EXPECT_EQ(0x01, testFrame.data[1]);
	EXPECT_EQ(0x02, testFrame.data[2]);
	EXPECT_EQ(0x03, testFrame.data[3]);
	EXPECT_EQ(0x04, testFrame.data[4]);
	EXPECT_EQ(0x05, testFrame.data[5]);
	EXPECT_EQ(0x06, testFrame.data[6]);
	EXPECT_EQ(0x07, testFrame.data[7]);

	// Request localization label
	CANNetworkManager::CANNetwork.process_receive_can_message_frame(test_helpers::create_message_frame(5,
	                                                                                                   0xCB00,
	                                                                                                   internalECU,
	                                                                                                   partnerClient,
	                                                                                                   { 0x21,
	                                                                                                     0xFF,
	                                                                                                     0xFF,
	                                                                                                     0xFF,
	                                                                                                     0xFF,
	                                                                                                     0xFF,
	                                                                                                     0xFF,
	                                                                                                     0xFF }));
	CANNetworkManager::CANNetwork.update();
	server.update();
	EXPECT_TRUE(readFrameFilterStatus(testPlugin, testFrame, time_source));
	EXPECT_EQ(testFrame.identifier, 0x14CB8887); // Priority 5, source 0x88, destination 0x87
	EXPECT_EQ(8, testFrame.dataLength);
	EXPECT_EQ(0x31, testFrame.data[0]);
	EXPECT_EQ(0xFF, testFrame.data[1]);
	EXPECT_EQ(0xFF, testFrame.data[2]);
	EXPECT_EQ(0xFF, testFrame.data[3]);
	EXPECT_EQ(0xFF, testFrame.data[4]);
	EXPECT_EQ(0xFF, testFrame.data[5]);
	EXPECT_EQ(0xFF, testFrame.data[6]);
	EXPECT_EQ(0xFF, testFrame.data[7]);

	// Make sure a valid label is echoed back
	server.testLocalizationLabel = { 0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07 };
	CANNetworkManager::CANNetwork.process_receive_can_message_frame(test_helpers::create_message_frame(5,
	                                                                                                   0xCB00,
	                                                                                                   internalECU,
	                                                                                                   partnerClient,
	                                                                                                   { 0x21,
	                                                                                                     0x01,
	                                                                                                     0x02,
	                                                                                                     0x03,
	                                                                                                     0x04,
	                                                                                                     0x05,
	                                                                                                     0x06,
	                                                                                                     0x07 }));
	CANNetworkManager::CANNetwork.update();
	server.update();
	EXPECT_TRUE(readFrameFilterStatus(testPlugin, testFrame, time_source));
	EXPECT_EQ(testFrame.identifier, 0x14CB8887); // Priority 5, source 0x88, destination 0x87
	EXPECT_EQ(8, testFrame.dataLength);
	EXPECT_EQ(0x31, testFrame.data[0]);
	EXPECT_EQ(0x01, testFrame.data[1]);
	EXPECT_EQ(0x02, testFrame.data[2]);
	EXPECT_EQ(0x03, testFrame.data[3]);
	EXPECT_EQ(0x04, testFrame.data[4]);
	EXPECT_EQ(0x05, testFrame.data[5]);
	EXPECT_EQ(0x06, testFrame.data[6]);
	EXPECT_EQ(0x07, testFrame.data[7]);

	// Send pool without a request, which is bad but we should tolerate it
	{
		std::vector<std::uint8_t> data;
		data.push_back(0x61);
		for (std::size_t i = 0; i < sizeof(testDDOP); i++)
		{
			data.push_back(testDDOP[i]);
		}

		CANMessage message(CANMessage::Type::Receive, CANIdentifier(test_helpers::create_ext_can_id(5, 0xCB00, internalECU, partnerClient)), data, partnerClient, internalECU, 0);
		server.test_receive_message(message, &server);
		CANNetworkManager::CANNetwork.update();
		server.update();
		EXPECT_TRUE(readFrameFilterStatus(testPlugin, testFrame, time_source));
		EXPECT_EQ(testFrame.identifier, 0x14CB8887); // Priority 5, source 0x88, destination 0x87
		EXPECT_EQ(8, testFrame.dataLength);
		EXPECT_EQ(0x71, testFrame.data[0]);
		EXPECT_EQ(0x00, testFrame.data[1]); // Object pool should have been transferred ok
		EXPECT_EQ(static_cast<std::uint32_t>(sizeof(testDDOP) & 0xFF), testFrame.data[2]);
		EXPECT_EQ(static_cast<std::uint32_t>((sizeof(testDDOP) >> 8) & 0xFF), testFrame.data[3]);
		EXPECT_EQ(static_cast<std::uint32_t>((sizeof(testDDOP) >> 16) & 0xFF), testFrame.data[4]);
		EXPECT_EQ(static_cast<std::uint32_t>((sizeof(testDDOP) >> 24) & 0xFF), testFrame.data[5]);
		EXPECT_EQ(0xFF, testFrame.data[6]);
		EXPECT_EQ(0xFF, testFrame.data[7]);

		// Test receiving messages without parent pointer is not allowed
		server.test_receive_message(message, nullptr);
		CANNetworkManager::CANNetwork.update();
		server.update();
		EXPECT_FALSE(readFrameFilterStatus(testPlugin, testFrame, time_source));
	}

	// Request to transfer object pool
	{
		CANNetworkManager::CANNetwork.process_receive_can_message_frame(test_helpers::create_message_frame(5,
		                                                                                                   0xCB00,
		                                                                                                   internalECU,
		                                                                                                   partnerClient,
		                                                                                                   { 0x41,
		                                                                                                     static_cast<std::uint32_t>(sizeof(testDDOP) & 0xFF),
		                                                                                                     static_cast<std::uint32_t>((sizeof(testDDOP) >> 8) & 0xFF),
		                                                                                                     static_cast<std::uint32_t>((sizeof(testDDOP) >> 16) & 0xFF),
		                                                                                                     static_cast<std::uint32_t>((sizeof(testDDOP) >> 24) & 0xFF),
		                                                                                                     0xFF,
		                                                                                                     0xFF,
		                                                                                                     0xFF }));
		CANNetworkManager::CANNetwork.update();
		server.update();
		EXPECT_TRUE(readFrameFilterStatus(testPlugin, testFrame, time_source));
		EXPECT_EQ(testFrame.identifier, 0x14CB8887); // Priority 5, source 0x88, destination 0x87
		EXPECT_EQ(8, testFrame.dataLength);
		EXPECT_EQ(0x51, testFrame.data[0]); // Request to transfer object pool response
		EXPECT_EQ(0x00, testFrame.data[1]); // 0 Means there's probably enough memory
		EXPECT_EQ(0xFF, testFrame.data[2]);
		EXPECT_EQ(0xFF, testFrame.data[3]);
		EXPECT_EQ(0xFF, testFrame.data[4]);
		EXPECT_EQ(0xFF, testFrame.data[5]);
		EXPECT_EQ(0xFF, testFrame.data[6]);
		EXPECT_EQ(0xFF, testFrame.data[7]);

		// Try a failing request
		server.enoughMemory = false;
		CANNetworkManager::CANNetwork.process_receive_can_message_frame(test_helpers::create_message_frame(5,
		                                                                                                   0xCB00,
		                                                                                                   internalECU,
		                                                                                                   partnerClient,
		                                                                                                   { 0x41,
		                                                                                                     static_cast<std::uint32_t>(sizeof(testDDOP) & 0xFF),
		                                                                                                     static_cast<std::uint32_t>((sizeof(testDDOP) >> 8) & 0xFF),
		                                                                                                     static_cast<std::uint32_t>((sizeof(testDDOP) >> 16) & 0xFF),
		                                                                                                     static_cast<std::uint32_t>((sizeof(testDDOP) >> 24) & 0xFF),
		                                                                                                     0xFF,
		                                                                                                     0xFF,
		                                                                                                     0xFF }));
		CANNetworkManager::CANNetwork.update();
		server.update();
		EXPECT_TRUE(readFrameFilterStatus(testPlugin, testFrame, time_source));
		EXPECT_EQ(testFrame.identifier, 0x14CB8887); // Priority 5, source 0x88, destination 0x87
		EXPECT_EQ(8, testFrame.dataLength);
		EXPECT_EQ(0x51, testFrame.data[0]); // Request to transfer object pool response
		EXPECT_EQ(0x01, testFrame.data[1]); // 1 Means there's not enough memory
		EXPECT_EQ(0xFF, testFrame.data[2]);
		EXPECT_EQ(0xFF, testFrame.data[3]);
		EXPECT_EQ(0xFF, testFrame.data[4]);
		EXPECT_EQ(0xFF, testFrame.data[5]);
		EXPECT_EQ(0xFF, testFrame.data[6]);
		EXPECT_EQ(0xFF, testFrame.data[7]);
		server.enoughMemory = true;
	}

	// Construct a message to transfer the object pool
	{
		std::vector<std::uint8_t> data;
		data.push_back(0x61);
		for (std::size_t i = 0; i < sizeof(testDDOP); i++)
		{
			data.push_back(testDDOP[i]);
		}

		CANMessage message(CANMessage::Type::Receive, CANIdentifier(test_helpers::create_ext_can_id(5, 0xCB00, internalECU, partnerClient)), data, partnerClient, internalECU, 0);
		server.test_receive_message(message, &server);
		CANNetworkManager::CANNetwork.update();
		server.update();
		EXPECT_TRUE(readFrameFilterStatus(testPlugin, testFrame, time_source));
		EXPECT_EQ(testFrame.identifier, 0x14CB8887); // Priority 5, source 0x88, destination 0x87
		EXPECT_EQ(8, testFrame.dataLength);
		EXPECT_EQ(0x71, testFrame.data[0]);
		EXPECT_EQ(0x00, testFrame.data[1]); // Object pool should have been transferred ok
		EXPECT_EQ(static_cast<std::uint32_t>(sizeof(testDDOP) & 0xFF), testFrame.data[2]);
		EXPECT_EQ(static_cast<std::uint32_t>((sizeof(testDDOP) >> 8) & 0xFF), testFrame.data[3]);
		EXPECT_EQ(static_cast<std::uint32_t>((sizeof(testDDOP) >> 16) & 0xFF), testFrame.data[4]);
		EXPECT_EQ(static_cast<std::uint32_t>((sizeof(testDDOP) >> 24) & 0xFF), testFrame.data[5]);
		EXPECT_EQ(0xFF, testFrame.data[6]);
		EXPECT_EQ(0xFF, testFrame.data[7]);
	}

	// Send a value request
	{
		EXPECT_TRUE(server.send_request_value(partnerClient, 1234, 456));
		CANNetworkManager::CANNetwork.update();
		EXPECT_TRUE(readFrameFilterStatus(testPlugin, testFrame, time_source));

		EXPECT_EQ(2, testFrame.data[0] & 0x0F); // Command
		EXPECT_EQ(456 & 0x0F, testFrame.data[0] >> 4); // Element
		EXPECT_EQ(456 >> 4, testFrame.data[1]); // Element
		EXPECT_EQ(1234 & 0xFF, testFrame.data[2]); // DDI
		EXPECT_EQ((1234 >> 8), testFrame.data[3]); // DDI
		EXPECT_EQ(0xFF, testFrame.data[4]);
		EXPECT_EQ(0xFF, testFrame.data[5]);
		EXPECT_EQ(0xFF, testFrame.data[6]);
		EXPECT_EQ(0xFF, testFrame.data[7]);
		EXPECT_EQ(8, testFrame.dataLength);
		EXPECT_EQ(0x14CB8887, testFrame.identifier);
	}

	// Send time interval measurement command
	{
		EXPECT_TRUE(server.send_time_interval_measurement_command(partnerClient, 6, 99, 1000));
		CANNetworkManager::CANNetwork.update();
		EXPECT_TRUE(readFrameFilterStatus(testPlugin, testFrame, time_source));

		EXPECT_EQ(4, testFrame.data[0] & 0x0F); // Command
		EXPECT_EQ(99 & 0x0F, testFrame.data[0] >> 4); // Element
		EXPECT_EQ(99 >> 4, testFrame.data[1]); // Element
		EXPECT_EQ(6 & 0xFF, testFrame.data[2]); // DDI
		EXPECT_EQ((6 >> 8), testFrame.data[3]); // DDI
		EXPECT_EQ(1000 & 0xFF, testFrame.data[4]);
		EXPECT_EQ((1000 >> 8) & 0xFF, testFrame.data[5]);
		EXPECT_EQ((1000 >> 16) & 0xFF, testFrame.data[6]);
		EXPECT_EQ((1000 >> 24) & 0xFF, testFrame.data[7]);
		EXPECT_EQ(8, testFrame.dataLength);
		EXPECT_EQ(0x14CB8887, testFrame.identifier);
	}

	// Send distance interval measurement command
	{
		EXPECT_TRUE(server.send_distance_interval_measurement_command(partnerClient, 654, 999, 65534));
		CANNetworkManager::CANNetwork.update();
		EXPECT_TRUE(readFrameFilterStatus(testPlugin, testFrame, time_source));

		EXPECT_EQ(5, testFrame.data[0] & 0x0F); // Command
		EXPECT_EQ(999 & 0x0F, testFrame.data[0] >> 4); // Element
		EXPECT_EQ(999 >> 4, testFrame.data[1]); // Element
		EXPECT_EQ(654 & 0xFF, testFrame.data[2]); // DDI
		EXPECT_EQ((654 >> 8), testFrame.data[3]); // DDI
		EXPECT_EQ(65534 & 0xFF, testFrame.data[4]);
		EXPECT_EQ((65534 >> 8) & 0xFF, testFrame.data[5]);
		EXPECT_EQ((65534 >> 16) & 0xFF, testFrame.data[6]);
		EXPECT_EQ((65534 >> 24) & 0xFF, testFrame.data[7]);
		EXPECT_EQ(8, testFrame.dataLength);
		EXPECT_EQ(0x14CB8887, testFrame.identifier);
	}

	// Send minimum threshold measurement command
	{
		EXPECT_TRUE(server.send_minimum_threshold_measurement_command(partnerClient, 445, 0, 0x00FFFFFF));
		CANNetworkManager::CANNetwork.update();
		EXPECT_TRUE(readFrameFilterStatus(testPlugin, testFrame, time_source));

		EXPECT_EQ(6, testFrame.data[0] & 0x0F); // Command
		EXPECT_EQ(0 & 0x0F, testFrame.data[0] >> 4); // Element
		EXPECT_EQ(0 >> 4, testFrame.data[1]); // Element
		EXPECT_EQ(445 & 0xFF, testFrame.data[2]); // DDI
		EXPECT_EQ((445 >> 8), testFrame.data[3]); // DDI
		EXPECT_EQ(0x00FFFFFF & 0xFF, testFrame.data[4]);
		EXPECT_EQ((0x00FFFFFF >> 8) & 0xFF, testFrame.data[5]);
		EXPECT_EQ((0x00FFFFFF >> 16) & 0xFF, testFrame.data[6]);
		EXPECT_EQ((0x00FFFFFF >> 24) & 0xFF, testFrame.data[7]);
		EXPECT_EQ(8, testFrame.dataLength);
		EXPECT_EQ(0x14CB8887, testFrame.identifier);
	}

	// Send maximum threshold measurement command
	{
		EXPECT_TRUE(server.send_maximum_threshold_measurement_command(partnerClient, 445, 0, 0xFFFFFFFF));
		CANNetworkManager::CANNetwork.update();
		EXPECT_TRUE(readFrameFilterStatus(testPlugin, testFrame, time_source));

		EXPECT_EQ(7, testFrame.data[0] & 0x0F); // Command
		EXPECT_EQ(0 & 0x0F, testFrame.data[0] >> 4); // Element
		EXPECT_EQ(0 >> 4, testFrame.data[1]); // Element
		EXPECT_EQ(445 & 0xFF, testFrame.data[2]); // DDI
		EXPECT_EQ((445 >> 8), testFrame.data[3]); // DDI
		EXPECT_EQ(0xFFFFFFFF & 0xFF, testFrame.data[4]);
		EXPECT_EQ((0xFFFFFFFF >> 8) & 0xFF, testFrame.data[5]);
		EXPECT_EQ((0xFFFFFFFF >> 16) & 0xFF, testFrame.data[6]);
		EXPECT_EQ((0xFFFFFFFF >> 24) & 0xFF, testFrame.data[7]);
		EXPECT_EQ(8, testFrame.dataLength);
		EXPECT_EQ(0x14CB8887, testFrame.identifier);
	}

	// Send change threshold measurement command
	{
		EXPECT_TRUE(server.send_change_threshold_measurement_command(partnerClient, 14, 0, 1));
		CANNetworkManager::CANNetwork.update();
		EXPECT_TRUE(readFrameFilterStatus(testPlugin, testFrame, time_source));

		EXPECT_EQ(8, testFrame.data[0] & 0x0F); // Command
		EXPECT_EQ(0 & 0x0F, testFrame.data[0] >> 4); // Element
		EXPECT_EQ(0 >> 4, testFrame.data[1]); // Element
		EXPECT_EQ(14 & 0xFF, testFrame.data[2]); // DDI
		EXPECT_EQ((14 >> 8), testFrame.data[3]); // DDI
		EXPECT_EQ(1, testFrame.data[4]);
		EXPECT_EQ(0, testFrame.data[5]);
		EXPECT_EQ(0, testFrame.data[6]);
		EXPECT_EQ(0, testFrame.data[7]);
		EXPECT_EQ(8, testFrame.dataLength);
		EXPECT_EQ(0x14CB8887, testFrame.identifier);
	}

	// Set value and ack
	{
		EXPECT_TRUE(server.send_set_value_and_acknowledge(partnerClient, 14, 0, 600));
		CANNetworkManager::CANNetwork.update();
		EXPECT_TRUE(readFrameFilterStatus(testPlugin, testFrame, time_source));

		EXPECT_EQ(10, testFrame.data[0] & 0x0F); // Command
		EXPECT_EQ(0 & 0x0F, testFrame.data[0] >> 4); // Element
		EXPECT_EQ(0 >> 4, testFrame.data[1]); // Element
		EXPECT_EQ(14 & 0xFF, testFrame.data[2]); // DDI
		EXPECT_EQ((14 >> 8), testFrame.data[3]); // DDI
		EXPECT_EQ(600 & 0xFF, testFrame.data[4]);
		EXPECT_EQ(600 >> 8, testFrame.data[5]);
		EXPECT_EQ(0, testFrame.data[6]);
		EXPECT_EQ(0, testFrame.data[7]);
		EXPECT_EQ(8, testFrame.dataLength);
		EXPECT_EQ(0x0ccb8887, testFrame.identifier); // Higher priority than the other messages
	}

	// Set value
	{
		EXPECT_TRUE(server.send_set_value(partnerClient, 2455, 0, 800));
		CANNetworkManager::CANNetwork.update();
		EXPECT_TRUE(readFrameFilterStatus(testPlugin, testFrame, time_source));

		EXPECT_EQ(3, testFrame.data[0] & 0x0F); // Command
		EXPECT_EQ(0 & 0x0F, testFrame.data[0] >> 4); // Element
		EXPECT_EQ(0 >> 4, testFrame.data[1]); // Element
		EXPECT_EQ(2455 & 0xFF, testFrame.data[2]); // DDI
		EXPECT_EQ((2455 >> 8), testFrame.data[3]); // DDI
		EXPECT_EQ(800 & 0xFF, testFrame.data[4]);
		EXPECT_EQ(800 >> 8, testFrame.data[5]);
		EXPECT_EQ(0, testFrame.data[6]);
		EXPECT_EQ(0, testFrame.data[7]);
		EXPECT_EQ(8, testFrame.dataLength);
		EXPECT_EQ(0x0CCB8887, testFrame.identifier);
	}

	// Test task status
	{
		EXPECT_FALSE(server.get_task_totals_active());
		server.set_task_totals_active(true);
		EXPECT_TRUE(server.get_task_totals_active());
	}

	// Test identify TC
	{
		CANNetworkManager::CANNetwork.process_receive_can_message_frame(test_helpers::create_message_frame(5,
		                                                                                                   0xCB00,
		                                                                                                   internalECU,
		                                                                                                   partnerClient,
		                                                                                                   { 0x20,
		                                                                                                     0xFF,
		                                                                                                     0xFF,
		                                                                                                     0xFF,
		                                                                                                     0xFF,
		                                                                                                     0xFF,
		                                                                                                     0xFF,
		                                                                                                     0xFF }));
		CANNetworkManager::CANNetwork.update();
		server.update();
		EXPECT_TRUE(readFrameFilterStatus(testPlugin, testFrame, time_source));

		EXPECT_EQ(8, testFrame.dataLength);
		EXPECT_EQ(0x20, testFrame.data[0]); // Response to identify TC
		// All other bytes reserved, FFs
		EXPECT_EQ(0xFF, testFrame.data[1]);
		EXPECT_EQ(0xFF, testFrame.data[2]);
		EXPECT_EQ(0xFF, testFrame.data[3]);
		EXPECT_EQ(0xFF, testFrame.data[4]);
		EXPECT_EQ(0xFF, testFrame.data[5]);
		EXPECT_EQ(0xFF, testFrame.data[6]);
		EXPECT_EQ(0xFF, testFrame.data[7]);
		EXPECT_EQ(1, server.identifyTC);
		server.identifyTC = 45;

		// Try a global request as well
		CANNetworkManager::CANNetwork.process_receive_can_message_frame(test_helpers::create_message_frame_broadcast(5,
		                                                                                                             0xCB00,
		                                                                                                             internalECU,
		                                                                                                             { 0x20,
		                                                                                                               0xFF,
		                                                                                                               0xFF,
		                                                                                                               0xFF,
		                                                                                                               0xFF,
		                                                                                                               0xFF,
		                                                                                                               0xFF,
		                                                                                                               0xFF }));
		CANNetworkManager::CANNetwork.update();
		server.update();
		EXPECT_EQ(1, server.identifyTC);
	}

	// Test activate object pool
	{
		CANNetworkManager::CANNetwork.process_receive_can_message_frame(test_helpers::create_message_frame(5,
		                                                                                                   0xCB00,
		                                                                                                   internalECU,
		                                                                                                   partnerClient,
		                                                                                                   { 0x81,
		                                                                                                     0xFF,
		                                                                                                     0xFF,
		                                                                                                     0xFF,
		                                                                                                     0xFF,
		                                                                                                     0xFF,
		                                                                                                     0xFF,
		                                                                                                     0xFF }));
		CANNetworkManager::CANNetwork.update();
		server.update();
		EXPECT_TRUE(readFrameFilterStatus(testPlugin, testFrame, time_source));

		if (0xEE == ((testFrame.identifier >> 16) & 0xFF))
		{
			// Filter out address violations
			EXPECT_TRUE(readFrameFilterStatus(testPlugin, testFrame, time_source));
		}

		EXPECT_EQ(0x91, testFrame.data[0]); // Response to activate object pool
		EXPECT_EQ(0x00, testFrame.data[1]); // No errors
		EXPECT_EQ(0xFF, testFrame.data[2]); // Parent object
		EXPECT_EQ(0xFF, testFrame.data[3]); // Parent object
		EXPECT_EQ(0xFF, testFrame.data[4]); // Faulting object ID
		EXPECT_EQ(0xFF, testFrame.data[5]); // Faulting object ID
		EXPECT_EQ(0x00, testFrame.data[6]); // Pool error codes (0 = none)
		EXPECT_EQ(0xFF, testFrame.data[7]); // reserved

		// test failing to activate returns reported faulty objects
		server.failActivations = true;
		CANNetworkManager::CANNetwork.process_receive_can_message_frame(test_helpers::create_message_frame(5,
		                                                                                                   0xCB00,
		                                                                                                   internalECU,
		                                                                                                   partnerClient,
		                                                                                                   { 0x81,
		                                                                                                     0xFF,
		                                                                                                     0xFF,
		                                                                                                     0xFF,
		                                                                                                     0xFF,
		                                                                                                     0xFF,
		                                                                                                     0xFF,
		                                                                                                     0xFF }));
		CANNetworkManager::CANNetwork.update();
		server.update();
		EXPECT_TRUE(readFrameFilterStatus(testPlugin, testFrame, time_source));
		EXPECT_EQ(0x91, testFrame.data[0]); // Response to activate object pool
		EXPECT_EQ(0x01, testFrame.data[1]); // Errors in DDOP
		EXPECT_EQ(1234 & 0xFF, testFrame.data[2]); // Parent Object
		EXPECT_EQ(1234 >> 8, testFrame.data[3]); // Parent Object
		EXPECT_EQ(789 & 0xFF, testFrame.data[4]); // Parent Object
		EXPECT_EQ(789 >> 8, testFrame.data[5]); // Parent Object
		EXPECT_EQ(0x02, testFrame.data[6]); // Error code
		EXPECT_EQ(0xFF, testFrame.data[7]); // reserved

		// Deactivate object pool
		server.failActivations = false;
		CANNetworkManager::CANNetwork.process_receive_can_message_frame(test_helpers::create_message_frame(5,
		                                                                                                   0xCB00,
		                                                                                                   internalECU,
		                                                                                                   partnerClient,
		                                                                                                   { 0x81,
		                                                                                                     0x00, // Deactivate. Oxff was activate
		                                                                                                     0xFF,
		                                                                                                     0xFF,
		                                                                                                     0xFF,
		                                                                                                     0xFF,
		                                                                                                     0xFF,
		                                                                                                     0xFF }));
		CANNetworkManager::CANNetwork.update();
		server.update();
		EXPECT_TRUE(readFrameFilterStatus(testPlugin, testFrame, time_source));
		EXPECT_EQ(0x91, testFrame.data[0]); // Response to deactivate object pool
		EXPECT_EQ(0x00, testFrame.data[1]); // No errors
		EXPECT_EQ(0xFF, testFrame.data[2]); // Parent object
		EXPECT_EQ(0xFF, testFrame.data[3]); // Parent object
		EXPECT_EQ(0xFF, testFrame.data[4]); // Faulting object ID
		EXPECT_EQ(0xFF, testFrame.data[5]); // Faulting object ID
		EXPECT_EQ(0x00, testFrame.data[6]); // Pool error codes (0 = none)
		EXPECT_EQ(0xFF, testFrame.data[7]); // reserved
	}

	// Delete object pool
	{
		CANNetworkManager::CANNetwork.process_receive_can_message_frame(test_helpers::create_message_frame(5,
		                                                                                                   0xCB00,
		                                                                                                   internalECU,
		                                                                                                   partnerClient,
		                                                                                                   { 0xA1,
		                                                                                                     0xFF,
		                                                                                                     0xFF,
		                                                                                                     0xFF,
		                                                                                                     0xFF,
		                                                                                                     0xFF,
		                                                                                                     0xFF,
		                                                                                                     0xFF }));
		CANNetworkManager::CANNetwork.update();
		server.update();
		EXPECT_TRUE(readFrameFilterStatus(testPlugin, testFrame, time_source));
		EXPECT_EQ(0xB1, testFrame.data[0]); // Response to deactivate object pool
		EXPECT_EQ(0x00, testFrame.data[1]); // No errors
		EXPECT_EQ(0xFF, testFrame.data[2]); // Error details not available
		EXPECT_EQ(0xFF, testFrame.data[3]); // reserved
		EXPECT_EQ(0xFF, testFrame.data[4]); // reserved
		EXPECT_EQ(0xFF, testFrame.data[5]); // reserved
		EXPECT_EQ(0xFF, testFrame.data[6]); // reserved
		EXPECT_EQ(0xFF, testFrame.data[7]); // reserved
	}

	// test change designator
	{
		CANNetworkManager::CANNetwork.process_receive_can_message_frame(test_helpers::create_message_frame(5,
		                                                                                                   0xCB00,
		                                                                                                   internalECU,
		                                                                                                   partnerClient,
		                                                                                                   { 0xC1,
		                                                                                                     0x01, // ID
		                                                                                                     0x00, // ID
		                                                                                                     0x02, // Length
		                                                                                                     'A',
		                                                                                                     'B',
		                                                                                                     0xFF,
		                                                                                                     0xFF }));
		CANNetworkManager::CANNetwork.update();
		server.update();
		EXPECT_TRUE(readFrameFilterStatus(testPlugin, testFrame, time_source));
		EXPECT_EQ(0xD1, testFrame.data[0]);
		EXPECT_EQ(0x01, testFrame.data[1]);
		EXPECT_EQ(0x00, testFrame.data[2]);
		EXPECT_EQ(0x01, testFrame.data[3]); // The pool is not active

		// Now try with the pool activated
		CANNetworkManager::CANNetwork.process_receive_can_message_frame(test_helpers::create_message_frame(5,
		                                                                                                   0xCB00,
		                                                                                                   internalECU,
		                                                                                                   partnerClient,
		                                                                                                   { 0x81,
		                                                                                                     0xFF,
		                                                                                                     0xFF,
		                                                                                                     0xFF,
		                                                                                                     0xFF,
		                                                                                                     0xFF,
		                                                                                                     0xFF,
		                                                                                                     0xFF }));
		CANNetworkManager::CANNetwork.process_receive_can_message_frame(test_helpers::create_message_frame(5,
		                                                                                                   0xCB00,
		                                                                                                   internalECU,
		                                                                                                   partnerClient,
		                                                                                                   { 0xC1,
		                                                                                                     0x01, // ID
		                                                                                                     0x00, // ID
		                                                                                                     0x02, // Length
		                                                                                                     'A',
		                                                                                                     'B',
		                                                                                                     0xFF,
		                                                                                                     0xFF }));
		CANNetworkManager::CANNetwork.update();
		server.update();
		EXPECT_TRUE(readFrameFilterStatus(testPlugin, testFrame, time_source));
		EXPECT_TRUE(readFrameFilterStatus(testPlugin, testFrame, time_source));
		EXPECT_EQ(8, testFrame.dataLength);
		EXPECT_EQ(0xD1, testFrame.data[0]); // Response to change designator
		EXPECT_EQ(0x01, testFrame.data[1]); // ID
		EXPECT_EQ(0x00, testFrame.data[2]); // ID
		EXPECT_EQ(0x00, testFrame.data[3]); // Error code
		EXPECT_EQ(0xFF, testFrame.data[4]); // reserved
		EXPECT_EQ(0xFF, testFrame.data[5]); // reserved
		EXPECT_EQ(0xFF, testFrame.data[6]); // reserved
		EXPECT_EQ(0xFF, testFrame.data[7]); // reserved
	}

	// Test value command and acknowledge works
	{
		CANNetworkManager::CANNetwork.process_receive_can_message_frame(test_helpers::create_message_frame(5,
		                                                                                                   0xCB00,
		                                                                                                   internalECU,
		                                                                                                   partnerClient,
		                                                                                                   { 0x4A, // Element 4 set and ack
		                                                                                                     0x00,
		                                                                                                     0x07, //DDI LSB
		                                                                                                     0x00,
		                                                                                                     0x01, // Value LSB
		                                                                                                     0x02,
		                                                                                                     0x03,
		                                                                                                     0x04 }));
		CANNetworkManager::CANNetwork.update();
		server.update();
		EXPECT_TRUE(readFrameFilterStatus(testPlugin, testFrame, time_source));

		// Expect PDACK
		EXPECT_EQ(8, testFrame.dataLength);
		EXPECT_EQ(0x4D, testFrame.data[0]); // PDACK, element 4
		EXPECT_EQ(0x00, testFrame.data[1]); // Element
		EXPECT_EQ(0x07, testFrame.data[2]); // DDI
		EXPECT_EQ(0x00, testFrame.data[3]); // DDI
		EXPECT_EQ(0x00, testFrame.data[4]); // Error codes
		EXPECT_EQ(0xFA, testFrame.data[5]); // Command
		EXPECT_EQ(0xFF, testFrame.data[6]); // reserved
		EXPECT_EQ(0xFF, testFrame.data[7]); // reserved
	}

	// Test client task message populated the client's state
	{
		CANNetworkManager::CANNetwork.process_receive_can_message_frame(test_helpers::create_message_frame(5,
		                                                                                                   0xCB00,
		                                                                                                   internalECU,
		                                                                                                   partnerClient,
		                                                                                                   { 0xFF, // Client task
		                                                                                                     0xFF, // N/A
		                                                                                                     0xFF, // DDI N/A
		                                                                                                     0xFF, // DDI N/A
		                                                                                                     0x01, // Status (Task active)
		                                                                                                     0x00,
		                                                                                                     0x00,
		                                                                                                     0x00 }));
		CANNetworkManager::CANNetwork.update();
		server.update();
		EXPECT_EQ(server.get_client_status(), 1);
	}

	// Test status message
	{
		EXPECT_TRUE(server.send_status());
		time_source.update_for_ms(5);
		EXPECT_TRUE(testPlugin.read_frame(testFrame));

		EXPECT_EQ(8, testFrame.dataLength);
		EXPECT_EQ(0xFE, testFrame.data[0]);
		EXPECT_EQ(0xFF, testFrame.data[1]);
		EXPECT_EQ(0xFF, testFrame.data[2]);
		EXPECT_EQ(0xFF, testFrame.data[3]);
		EXPECT_EQ(0x01, testFrame.data[4]); // Task active bit
		EXPECT_EQ(0x00, testFrame.data[5]); // Address of client with executing command (none)
		EXPECT_EQ(0x00, testFrame.data[6]); // Executing command (none)
		EXPECT_EQ(0xFF, testFrame.data[7]); // Reserved

		// Disable task active
		server.set_task_totals_active(false);
		EXPECT_TRUE(server.send_status());
		time_source.update_for_ms(5);
		EXPECT_TRUE(testPlugin.read_frame(testFrame));

		EXPECT_EQ(8, testFrame.dataLength);
		EXPECT_EQ(0xFE, testFrame.data[0]);
		EXPECT_EQ(0xFF, testFrame.data[1]);
		EXPECT_EQ(0xFF, testFrame.data[2]);
		EXPECT_EQ(0xFF, testFrame.data[3]);
		EXPECT_EQ(0x00, testFrame.data[4]); // Task active bit
		EXPECT_EQ(0x00, testFrame.data[5]); // Address of client with executing command (none)
		EXPECT_EQ(0x00, testFrame.data[6]); // Executing command (none)
		EXPECT_EQ(0xFF, testFrame.data[7]); // Reserved
	}
	CANHardwareInterface::stop();
}

TEST_F(TaskControllerServerTest, WorkingSetMasterFromUnknownSource)
{
	VirtualCANPlugin testPlugin;
	testPlugin.open();

	CANHardwareInterface::set_number_of_can_channels(1);
	CANHardwareInterface::assign_can_channel_frame_handler(0, std::make_shared<VirtualCANPlugin>());
	CANHardwareInterface::start(false);

	auto internalECU = test_helpers::claim_internal_control_function(0xA5, 0, time_source);

	DerivedTcServer server(internalECU,
	                       4,
	                       255,
	                       16,
	                       TaskControllerOptions()
	                         .with_documentation()
	                         .with_implement_section_control());
	server.initialize();

	CANNetworkManager::CANNetwork.process_receive_can_message_frame(test_helpers::create_message_frame_raw(0x18FE0DA6, { 0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF }));
	CANNetworkManager::CANNetwork.process_receive_can_message_frame(test_helpers::create_message_frame_raw(0x18FE0DA6, { 0x01, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF }));
	CANNetworkManager::CANNetwork.update();
	server.update();

	EXPECT_EQ(0xFF, server.get_client_version(nullptr));

	CANHardwareInterface::stop();
}

TEST_F(TaskControllerServerTest, ShortProcessDataIsIgnored)
{
	VirtualCANPlugin testPlugin;
	testPlugin.open();

	CANHardwareInterface::set_number_of_can_channels(1);
	CANHardwareInterface::assign_can_channel_frame_handler(0, std::make_shared<VirtualCANPlugin>());
	CANHardwareInterface::start(false);

	auto internalECU = test_helpers::claim_internal_control_function(0xA6, 0, time_source);
	auto partnerClient = test_helpers::force_claim_partnered_control_function(0xA7, 0);

	DerivedTcServer server(internalECU,
	                       4,
	                       255,
	                       16,
	                       TaskControllerOptions()
	                         .with_documentation()
	                         .with_implement_section_control());
	server.initialize();

	CANNetworkManager::CANNetwork.process_receive_can_message_frame(test_helpers::create_message_frame_broadcast(6, 0xFE0D, partnerClient, { 0x01, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF }));
	CANNetworkManager::CANNetwork.update();
	server.update();
	testPlugin.clear_queue();

	const std::vector<std::vector<std::uint8_t>> shortPayloads = {
		{},
		{ static_cast<std::uint8_t>(TaskControllerServer::ProcessDataCommands::Value) },
		{ static_cast<std::uint8_t>(TaskControllerServer::ProcessDataCommands::SetValueAndAcknowledge), 0x00, 0x01, 0x00 },
		{ static_cast<std::uint8_t>(TaskControllerServer::ProcessDataCommands::Acknowledge), 0x00, 0x01, 0x00, 0x00, 0x00, 0x00 },
	};

	CANMessageFrame testFrame = {};
	for (const auto &payload : shortPayloads)
	{
		CANMessage message(CANMessage::Type::Receive, CANIdentifier(test_helpers::create_ext_can_id(5, 0xCB00, internalECU, partnerClient)), payload, partnerClient, internalECU, 0);
		server.test_receive_message(message, &server);
		EXPECT_NO_THROW(server.update());
		CANNetworkManager::CANNetwork.update();
		EXPECT_FALSE(readFrameFilterStatus(testPlugin, testFrame, time_source));
	}

	CANNetworkManager::CANNetwork.process_receive_can_message_frame(test_helpers::create_message_frame(5, 0xCB00, internalECU, partnerClient, { 0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF }));
	CANNetworkManager::CANNetwork.update();
	server.update();
	time_source.update_for_ms(1000);
	EXPECT_TRUE(readFrameFilterStatus(testPlugin, testFrame, time_source));
	EXPECT_EQ(0x10, testFrame.data[0]);

	CANHardwareInterface::stop();
}

TEST_F(TaskControllerServerTest, ClientVersionTracking)
{
	VirtualCANPlugin testPlugin;
	testPlugin.open();

	CANHardwareInterface::set_number_of_can_channels(1);
	CANHardwareInterface::assign_can_channel_frame_handler(0, std::make_shared<VirtualCANPlugin>());
	CANHardwareInterface::start(false);

	// Use different addresses to avoid conflicts with previous tests
	auto internalECU = test_helpers::claim_internal_control_function(0x90, 0, time_source);
	auto partnerClient = test_helpers::force_claim_partnered_control_function(0x91, 0);

	DerivedTcServer server(internalECU,
	                       4,
	                       255,
	                       16,
	                       TaskControllerOptions()
	                         .with_documentation()
	                         .with_implement_section_control()
	                         .with_tc_geo_with_position_based_control());
	server.initialize();

	testPlugin.clear_queue();

	// First, send a WorkingSetMaster to register the client
	CANNetworkManager::CANNetwork.process_receive_can_message_frame(test_helpers::create_message_frame_broadcast(6,
	                                                                                                             0xFE0D,
	                                                                                                             partnerClient,
	                                                                                                             {
	                                                                                                               0x01,
	                                                                                                               0xFF,
	                                                                                                               0xFF,
	                                                                                                               0xFF,
	                                                                                                               0xFF,
	                                                                                                               0xFF,
	                                                                                                               0xFF,
	                                                                                                               0xFF,
	                                                                                                             }));
	CANNetworkManager::CANNetwork.update();
	server.update();

	// Initially, client version should be 0 (default before receiving version info)
	EXPECT_EQ(0x00, server.get_client_version(partnerClient));
	EXPECT_FALSE(server.lastClientVersionReceived);

	// Simulate client sending version response (ParameterVersion command)
	// This happens after server requests version from client
	CANNetworkManager::CANNetwork.process_receive_can_message_frame(test_helpers::create_message_frame(5,
	                                                                                                   0xCB00,
	                                                                                                   internalECU,
	                                                                                                   partnerClient,
	                                                                                                   {
	                                                                                                     0x10, // ParameterVersion command
	                                                                                                     0x04, // Version 4 (SecondPublishedEdition)
	                                                                                                     0xFF, // Boot time (not available)
	                                                                                                     0x1F, // Options byte 1
	                                                                                                     0x00, // Options byte 2
	                                                                                                     0x01, // Booms
	                                                                                                     0x20, // Sections
	                                                                                                     0x10, // Channels
	                                                                                                   }));
	CANNetworkManager::CANNetwork.update();
	server.update();

	// Verify the callback was triggered and version was stored
	EXPECT_TRUE(server.lastClientVersionReceived);
	EXPECT_EQ(0x04, server.lastClientVersion);
	EXPECT_EQ(0x04, server.get_client_version(partnerClient));

	// Test that we can also request version from client proactively
	server.lastClientVersionReceived = false;
	server.lastClientVersion = 0xFF;

	bool requestSent = server.request_client_version(partnerClient);
	EXPECT_TRUE(requestSent);

	// Simulate client responding with version 3 (SecondEditionDraft)
	CANNetworkManager::CANNetwork.process_receive_can_message_frame(test_helpers::create_message_frame(5,
	                                                                                                   0xCB00,
	                                                                                                   internalECU,
	                                                                                                   partnerClient,
	                                                                                                   {
	                                                                                                     0x10, // ParameterVersion command
	                                                                                                     0x03, // Version 3 (SecondEditionDraft)
	                                                                                                     0xFF,
	                                                                                                     0x1F,
	                                                                                                     0x00,
	                                                                                                     0x01,
	                                                                                                     0x20,
	                                                                                                     0x10,
	                                                                                                   }));
	CANNetworkManager::CANNetwork.update();
	server.update();

	// Verify updated version
	EXPECT_TRUE(server.lastClientVersionReceived);
	EXPECT_EQ(0x03, server.lastClientVersion);
	EXPECT_EQ(0x03, server.get_client_version(partnerClient));

	CANHardwareInterface::stop();
}

TEST_F(TaskControllerServerTest, ClientVersionRequestedOnlyAfterClientAsks)
{
	VirtualCANPlugin testPlugin;
	testPlugin.open();

	CANHardwareInterface::set_number_of_can_channels(1);
	CANHardwareInterface::assign_can_channel_frame_handler(0, std::make_shared<VirtualCANPlugin>());
	CANHardwareInterface::start(false);

	auto internalECU = test_helpers::claim_internal_control_function(0x96, 0, time_source);
	auto partnerClient = test_helpers::force_claim_partnered_control_function(0x97, 0);

	DerivedTcServer server(internalECU,
	                       4,
	                       255,
	                       16,
	                       TaskControllerOptions()
	                         .with_documentation()
	                         .with_implement_section_control());
	server.initialize();

	testPlugin.clear_queue();
	CANMessageFrame testFrame = {};

	CANNetworkManager::CANNetwork.process_receive_can_message_frame(test_helpers::create_message_frame_broadcast(6, 0xFE0D, partnerClient, { 0x01, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF }));
	CANNetworkManager::CANNetwork.update();
	server.update();
	EXPECT_FALSE(readFrameFilterStatus(testPlugin, testFrame, time_source));

	// The server answers (0x10), then asks back (0x00)
	CANNetworkManager::CANNetwork.process_receive_can_message_frame(test_helpers::create_message_frame(5, 0xCB00, internalECU, partnerClient, { 0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF }));
	CANNetworkManager::CANNetwork.update();
	server.update();
	EXPECT_TRUE(readFrameFilterStatus(testPlugin, testFrame, time_source));
	EXPECT_EQ(0x14CB9796, testFrame.identifier);
	EXPECT_EQ(0x10, testFrame.data[0]);
	EXPECT_TRUE(readFrameFilterStatus(testPlugin, testFrame, time_source));
	EXPECT_EQ(0x14CB9796, testFrame.identifier);
	EXPECT_EQ(0x00, testFrame.data[0]);

	// No second Request Version
	CANNetworkManager::CANNetwork.process_receive_can_message_frame(test_helpers::create_message_frame(5, 0xCB00, internalECU, partnerClient, { 0x01, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF }));
	CANNetworkManager::CANNetwork.update();
	server.update();
	EXPECT_TRUE(readFrameFilterStatus(testPlugin, testFrame, time_source));
	EXPECT_EQ(0x14CB9796, testFrame.identifier);
	EXPECT_EQ(0x11, testFrame.data[0]);
	EXPECT_FALSE(readFrameFilterStatus(testPlugin, testFrame, time_source));

	CANHardwareInterface::stop();
}

TEST_F(TaskControllerServerTest, ClientVersionNotRequestedForAnotherServer)
{
	VirtualCANPlugin testPlugin;
	testPlugin.open();

	CANHardwareInterface::set_number_of_can_channels(1);
	CANHardwareInterface::assign_can_channel_frame_handler(0, std::make_shared<VirtualCANPlugin>());
	CANHardwareInterface::start(false);

	auto internalECU = test_helpers::claim_internal_control_function(0xA2, 0, time_source);
	auto otherServerECU = test_helpers::claim_internal_control_function(0xA3, 0, time_source);
	auto partnerClient = test_helpers::force_claim_partnered_control_function(0xA4, 0);

	DerivedTcServer server(internalECU,
	                       4,
	                       255,
	                       16,
	                       TaskControllerOptions()
	                         .with_documentation()
	                         .with_implement_section_control());
	server.initialize();

	testPlugin.clear_queue();
	CANMessageFrame testFrame = {};

	CANNetworkManager::CANNetwork.process_receive_can_message_frame(test_helpers::create_message_frame_broadcast(6, 0xFE0D, partnerClient, { 0x01, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF }));
	CANNetworkManager::CANNetwork.process_receive_can_message_frame(test_helpers::create_message_frame(5, 0xCB00, otherServerECU, partnerClient, { 0x01, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF }));
	CANNetworkManager::CANNetwork.update();
	server.update();

	while (readFrameFilterStatus(testPlugin, testFrame, time_source))
	{
		EXPECT_FALSE((0x14CBA4A2 == testFrame.identifier) && (0x00 == testFrame.data[0]));
	}

	CANHardwareInterface::stop();
}

TEST_F(TaskControllerServerTest, FollowsTheLanguageCommandOfTheVT)
{
	CANHardwareInterface::set_number_of_can_channels(1);
	CANHardwareInterface::assign_can_channel_frame_handler(0, std::make_shared<VirtualCANPlugin>());
	CANHardwareInterface::start(false);

	auto internalECU = test_helpers::claim_internal_control_function(0xA5, 0, time_source);

	NAME vtNAME(0);
	vtNAME.set_industry_group(2);
	vtNAME.set_function_code(static_cast<std::uint8_t>(NAME::Function::VirtualTerminal));
	vtNAME.set_identity_number(1);
	CANMessageFrame addressClaim = {};
	addressClaim.identifier = 0x18EEFF26;
	addressClaim.isExtendedFrame = true;
	addressClaim.channel = 0;
	addressClaim.dataLength = 8;
	for (std::uint8_t byteIndex = 0; byteIndex < addressClaim.dataLength; byteIndex++)
	{
		addressClaim.data[byteIndex] = static_cast<std::uint8_t>(vtNAME.get_full_name() >> (8 * byteIndex));
	}
	CANNetworkManager::CANNetwork.process_receive_can_message_frame(addressClaim);
	CANNetworkManager::CANNetwork.update();
	const auto virtualTerminal = CANNetworkManager::CANNetwork.get_control_function(0, 0x26);
	ASSERT_NE(nullptr, virtualTerminal);

	DerivedTcServer server(internalECU, 4, 255, 16, TaskControllerOptions());
	server.initialize();

	CANNetworkManager::CANNetwork.process_receive_can_message_frame(test_helpers::create_message_frame_broadcast(6, static_cast<std::uint32_t>(CANLibParameterGroupNumber::LanguageCommand), virtualTerminal, { 'd', 'e', 0x00, 0x00, 0x12, 0x00, 'D', 'E' }));
	CANNetworkManager::CANNetwork.update();

	const auto &languageCommandInterface = server.get_language_command_interface();
	EXPECT_EQ("de", languageCommandInterface.get_language_code());
	EXPECT_EQ(LanguageCommandInterface::AreaUnits::ImperialUS, languageCommandInterface.get_commanded_area_units());
	EXPECT_EQ(LanguageCommandInterface::MassUnits::US, languageCommandInterface.get_commanded_mass_units());
}

TEST_F(TaskControllerServerTest, DDOPHelper_SeederExample)
{
	DeviceDescriptorObjectPool ddop(3);
	ddop.deserialize_binary_object_pool(testDDOP, sizeof(testDDOP));

	auto implement = DeviceDescriptorObjectPoolHelper::get_implement_geometry(ddop);

	ASSERT_EQ(1, implement.booms.size());
	ASSERT_EQ(16, implement.booms.at(0).sections.size());
	ASSERT_EQ(1, implement.booms.at(0).rates.size());
	EXPECT_TRUE(implement.booms.at(0).subBooms.empty());

	EXPECT_TRUE(implement.booms.at(0).xOffset_mm);
	EXPECT_TRUE(implement.booms.at(0).yOffset_mm);
	EXPECT_TRUE(implement.booms.at(0).zOffset_mm);

	EXPECT_EQ(1, implement.booms.at(0).rates.at(0).rateSetpoint.dataDictionaryIdentifier); // Setpoint Application Rate specified as volume per area
	EXPECT_EQ(2, implement.booms.at(0).rates.at(0).rateActual.dataDictionaryIdentifier); // Actual Application Rate specified as volume per area
	EXPECT_TRUE(implement.booms.at(0).rates.at(0).rateSetpoint.editable());

	for (std::size_t i = 0; i < 16; i++)
	{
		EXPECT_TRUE(implement.booms.at(0).sections.at(i).width_mm);
		EXPECT_TRUE(implement.booms.at(0).sections.at(i).xOffset_mm);
		EXPECT_TRUE(implement.booms.at(0).sections.at(i).yOffset_mm);
		EXPECT_FALSE(implement.booms.at(0).sections.at(i).zOffset_mm);

		EXPECT_EQ(2286, implement.booms.at(0).sections.at(i).width_mm.get());
		EXPECT_EQ((2286 * i) - ((8 * 2286) - 1143), implement.booms.at(0).sections.at(i).yOffset_mm.get());
		EXPECT_EQ(-20, implement.booms.at(0).sections.at(i).xOffset_mm.get());
	}
}

TEST_F(TaskControllerServerTest, DDOPHelper_SubBooms)
{
	DeviceDescriptorObjectPool ddop(3);
	ddop.add_device("TEST", "123", "123", "1234567", { 1, 2, 3, 4, 5, 6, 7 }, {}, 0);
	ddop.add_device_element("Device", 0, 0, isobus::task_controller_object::DeviceElementObject::Type::Device, 1);
	ddop.add_device_element("MainBoom", 0, 1, isobus::task_controller_object::DeviceElementObject::Type::Function, 11);
	ddop.add_device_element("SubBoom1", 0, 11, isobus::task_controller_object::DeviceElementObject::Type::Function, 2);
	ddop.add_device_element("SubBoom2", 0, 11, isobus::task_controller_object::DeviceElementObject::Type::Function, 3);
	ddop.add_device_element("Section1", 0, 2, isobus::task_controller_object::DeviceElementObject::Type::Section, 4);
	ddop.add_device_element("Section2", 0, 3, isobus::task_controller_object::DeviceElementObject::Type::Section, 5);
	ddop.add_device_element("SubBoomProduct", 0, 2, isobus::task_controller_object::DeviceElementObject::Type::Bin, 40);
	ddop.add_device_property("Xoffset", 2000, static_cast<std::uint16_t>(DataDescriptionIndex::DeviceElementOffsetX), 0xFFFF, 6);
	ddop.add_device_property("yoffset", 3000, static_cast<std::uint16_t>(DataDescriptionIndex::DeviceElementOffsetY), 0xFFFF, 7);
	ddop.add_device_property("zoffset", 4000, static_cast<std::uint16_t>(DataDescriptionIndex::DeviceElementOffsetZ), 0xFFFF, 8);
	ddop.add_device_property("width1", 5000, static_cast<std::uint16_t>(DataDescriptionIndex::ActualWorkingWidth), 0xFFFF, 9);
	ddop.add_device_property("width2", 6000, static_cast<std::uint16_t>(DataDescriptionIndex::ActualWorkingWidth), 0xFFFF, 10);
	ddop.add_device_property("SBzoffset", 7000, static_cast<std::uint16_t>(DataDescriptionIndex::DeviceElementOffsetZ), 0xFFFF, 12);
	ddop.add_device_process_data("SBxoffset", static_cast<std::uint16_t>(DataDescriptionIndex::DeviceElementOffsetX), 0xFFFF, 0, 0, 13);
	ddop.add_device_process_data("secTestDPD", static_cast<std::uint16_t>(DataDescriptionIndex::DeviceElementOffsetX), 0xFFFF, 0, 0, 14);
	ddop.add_device_process_data("SBRate", static_cast<std::uint16_t>(DataDescriptionIndex::ActualApplicationRateOfPhosphor), 0xFFFF, 0, 0, 41);

	auto section1 = std::static_pointer_cast<isobus::task_controller_object::DeviceElementObject>(ddop.get_object_by_id(4));
	auto section2 = std::static_pointer_cast<isobus::task_controller_object::DeviceElementObject>(ddop.get_object_by_id(5));
	auto subBoom1 = std::static_pointer_cast<isobus::task_controller_object::DeviceElementObject>(ddop.get_object_by_id(2));
	auto bin1 = std::static_pointer_cast<isobus::task_controller_object::DeviceElementObject>(ddop.get_object_by_id(40));
	ASSERT_NE(nullptr, section1);
	ASSERT_NE(nullptr, section2);

	section1->add_reference_to_child_object(6);
	section1->add_reference_to_child_object(7);
	section1->add_reference_to_child_object(8);
	section1->add_reference_to_child_object(9);
	section2->add_reference_to_child_object(14);
	section2->add_reference_to_child_object(7);
	section2->add_reference_to_child_object(8);
	section2->add_reference_to_child_object(10);
	subBoom1->add_reference_to_child_object(12);
	subBoom1->add_reference_to_child_object(13);
	subBoom1->add_reference_to_child_object(40);
	bin1->add_reference_to_child_object(41);

	auto implement = DeviceDescriptorObjectPoolHelper::get_implement_geometry(ddop);

	ASSERT_EQ(1, implement.booms.size());
	ASSERT_EQ(0, implement.booms.at(0).sections.size());
	ASSERT_EQ(2, implement.booms.at(0).subBooms.size());
	ASSERT_EQ(1, implement.booms.at(0).subBooms.at(0).sections.size());
	ASSERT_EQ(1, implement.booms.at(0).subBooms.at(1).sections.size());
	ASSERT_EQ(1, implement.booms.at(0).subBooms.at(0).rates.size());

	EXPECT_FALSE(implement.booms.at(0).xOffset_mm);
	EXPECT_FALSE(implement.booms.at(0).yOffset_mm);
	EXPECT_FALSE(implement.booms.at(0).zOffset_mm);
	EXPECT_FALSE(implement.booms.at(0).subBooms.at(0).xOffset_mm);
	EXPECT_FALSE(implement.booms.at(0).subBooms.at(0).xOffset_mm.editable()); // Settable bit is unset
	EXPECT_FALSE(implement.booms.at(0).subBooms.at(0).yOffset_mm);
	EXPECT_FALSE(implement.booms.at(0).subBooms.at(0).yOffset_mm.editable());
	EXPECT_TRUE(implement.booms.at(0).subBooms.at(0).zOffset_mm);
	EXPECT_EQ(7000, implement.booms.at(0).subBooms.at(0).zOffset_mm.get());

	EXPECT_TRUE(implement.booms.at(0).subBooms.at(0).sections.at(0).width_mm);
	EXPECT_TRUE(implement.booms.at(0).subBooms.at(0).sections.at(0).xOffset_mm);
	EXPECT_TRUE(implement.booms.at(0).subBooms.at(0).sections.at(0).yOffset_mm);
	EXPECT_TRUE(implement.booms.at(0).subBooms.at(0).sections.at(0).zOffset_mm);
	EXPECT_TRUE(implement.booms.at(0).subBooms.at(1).sections.at(0).width_mm);
	EXPECT_FALSE(implement.booms.at(0).subBooms.at(1).sections.at(0).xOffset_mm);
	EXPECT_FALSE(implement.booms.at(0).subBooms.at(1).sections.at(0).xOffset_mm.editable()); // Settable bit is unset
	EXPECT_TRUE(implement.booms.at(0).subBooms.at(1).sections.at(0).yOffset_mm);
	EXPECT_TRUE(implement.booms.at(0).subBooms.at(1).sections.at(0).zOffset_mm);

	EXPECT_EQ(5000, implement.booms.at(0).subBooms.at(0).sections.at(0).width_mm.get());
	EXPECT_EQ(2000, implement.booms.at(0).subBooms.at(0).sections.at(0).xOffset_mm.get());
	EXPECT_EQ(3000, implement.booms.at(0).subBooms.at(0).sections.at(0).yOffset_mm.get());
	EXPECT_EQ(4000, implement.booms.at(0).subBooms.at(0).sections.at(0).zOffset_mm.get());
	EXPECT_EQ(6000, implement.booms.at(0).subBooms.at(1).sections.at(0).width_mm.get());
	EXPECT_EQ(3000, implement.booms.at(0).subBooms.at(1).sections.at(0).yOffset_mm.get());
	EXPECT_EQ(4000, implement.booms.at(0).subBooms.at(1).sections.at(0).zOffset_mm.get());
}

TEST_F(TaskControllerServerTest, DDOPHelper_NoFunctions)
{
	DeviceDescriptorObjectPool ddop(3);

	// validate that an empty DDOP returns an empty implement
	auto emptyImplement = DeviceDescriptorObjectPoolHelper::get_implement_geometry(ddop);
	EXPECT_EQ(0, emptyImplement.booms.size());

	// Test that a DDOP with no device elements returns an empty implement
	ddop.add_device_element("Device", 0, 0, isobus::task_controller_object::DeviceElementObject::Type::Device, 1);
	auto emptyImplement2 = DeviceDescriptorObjectPoolHelper::get_implement_geometry(ddop);
	EXPECT_EQ(0, emptyImplement2.booms.size());

	ddop.add_device("TEST", "123", "123", "1234567", { 1, 2, 3, 4, 5, 6, 7 }, {}, 0);
	ddop.add_device_element("Section1", 0, 1, isobus::task_controller_object::DeviceElementObject::Type::Section, 4);
	ddop.add_device_element("Section2", 1, 1, isobus::task_controller_object::DeviceElementObject::Type::Section, 5);
	ddop.add_device_element("Product", 2, 1, isobus::task_controller_object::DeviceElementObject::Type::Bin, 45);
	ddop.add_device_property("Xoffset", 2000, static_cast<std::uint16_t>(DataDescriptionIndex::DeviceElementOffsetX), 0xFFFF, 6);
	ddop.add_device_property("yoffset", 3000, static_cast<std::uint16_t>(DataDescriptionIndex::DeviceElementOffsetY), 0xFFFF, 7);
	ddop.add_device_property("zoffset", 4000, static_cast<std::uint16_t>(DataDescriptionIndex::DeviceElementOffsetZ), 0xFFFF, 8);
	ddop.add_device_property("width1", 5000, static_cast<std::uint16_t>(DataDescriptionIndex::ActualWorkingWidth), 0xFFFF, 9);
	ddop.add_device_property("width2", 6000, static_cast<std::uint16_t>(DataDescriptionIndex::ActualWorkingWidth), 0xFFFF, 10);
	ddop.add_device_property("Rate Setpoint", 7000, static_cast<std::uint16_t>(DataDescriptionIndex::SetpointMassPerAreaApplicationRate), 0xFFFF, 46);
	ddop.add_device_property("Rate Default", 8000, static_cast<std::uint16_t>(DataDescriptionIndex::DefaultMassPerAreaApplicationRate), 0xFFFF, 47);
	ddop.add_device_property("Rate Max", 9000, static_cast<std::uint16_t>(DataDescriptionIndex::MaximumVolumePerMassApplicationRate), 0xFFFF, 48);
	ddop.add_device_property("Rate Min", 0, static_cast<std::uint16_t>(DataDescriptionIndex::MinimumVolumePerMassApplicationRate), 0xFFFF, 49);

	auto section1 = std::static_pointer_cast<isobus::task_controller_object::DeviceElementObject>(ddop.get_object_by_id(4));
	auto section2 = std::static_pointer_cast<isobus::task_controller_object::DeviceElementObject>(ddop.get_object_by_id(5));
	auto product = std::static_pointer_cast<isobus::task_controller_object::DeviceElementObject>(ddop.get_object_by_id(45));
	ASSERT_NE(nullptr, section1);
	ASSERT_NE(nullptr, section2);
	ASSERT_NE(nullptr, product);

	section1->add_reference_to_child_object(6);
	section1->add_reference_to_child_object(7);
	section1->add_reference_to_child_object(8);
	section1->add_reference_to_child_object(9);
	section2->add_reference_to_child_object(6);
	section2->add_reference_to_child_object(7);
	section2->add_reference_to_child_object(8);
	section2->add_reference_to_child_object(10);
	product->add_reference_to_child_object(46);
	product->add_reference_to_child_object(47);
	product->add_reference_to_child_object(48);
	product->add_reference_to_child_object(49);

	auto implement = DeviceDescriptorObjectPoolHelper::get_implement_geometry(ddop);

	ASSERT_EQ(1, implement.booms.size());
	ASSERT_EQ(2, implement.booms.at(0).sections.size());
	ASSERT_EQ(0, implement.booms.at(0).subBooms.size());
	ASSERT_EQ(1, implement.booms.at(0).rates.size());
	ASSERT_EQ(2, implement.booms.at(0).rates.at(0).elementNumber);

	EXPECT_EQ(7000, implement.booms.at(0).rates.at(0).rateSetpoint.get());
	EXPECT_EQ(8000, implement.booms.at(0).rates.at(0).rateDefault.get());
	EXPECT_EQ(6, implement.booms.at(0).rates.at(0).rateSetpoint.dataDictionaryIdentifier);
	EXPECT_EQ(8, implement.booms.at(0).rates.at(0).rateDefault.dataDictionaryIdentifier);
	EXPECT_FALSE(implement.booms.at(0).rates.at(0).rateSetpoint.editable());
	EXPECT_FALSE(implement.booms.at(0).rates.at(0).rateDefault.editable());

	EXPECT_FALSE(implement.booms.at(0).xOffset_mm);
	EXPECT_FALSE(implement.booms.at(0).yOffset_mm);
	EXPECT_FALSE(implement.booms.at(0).zOffset_mm);

	EXPECT_TRUE(implement.booms.at(0).sections.at(0).width_mm);
	EXPECT_TRUE(implement.booms.at(0).sections.at(0).xOffset_mm);
	EXPECT_TRUE(implement.booms.at(0).sections.at(0).yOffset_mm);
	EXPECT_TRUE(implement.booms.at(0).sections.at(0).zOffset_mm);
	EXPECT_TRUE(implement.booms.at(0).sections.at(0).width_mm);
	EXPECT_TRUE(implement.booms.at(0).sections.at(0).xOffset_mm);
	EXPECT_TRUE(implement.booms.at(0).sections.at(0).yOffset_mm);
	EXPECT_TRUE(implement.booms.at(0).sections.at(0).zOffset_mm);

	EXPECT_EQ(5000, implement.booms.at(0).sections.at(0).width_mm.get());
	EXPECT_EQ(2000, implement.booms.at(0).sections.at(0).xOffset_mm.get());
	EXPECT_EQ(3000, implement.booms.at(0).sections.at(0).yOffset_mm.get());
	EXPECT_EQ(4000, implement.booms.at(0).sections.at(0).zOffset_mm.get());
	EXPECT_EQ(6000, implement.booms.at(0).sections.at(1).width_mm.get());
	EXPECT_EQ(2000, implement.booms.at(0).sections.at(0).xOffset_mm.get());
	EXPECT_EQ(3000, implement.booms.at(0).sections.at(0).yOffset_mm.get());
	EXPECT_EQ(4000, implement.booms.at(0).sections.at(0).zOffset_mm.get());
}

TEST_F(TaskControllerServerTest, DDOPHelper_SectionWidthPriority)
{
	// Test that Section uses the working width priority: Actual > Maximum > Default
	// regardless of the order in which the properties are referenced

	DeviceDescriptorObjectPool ddop(3);
	ddop.add_device("TEST", "123", "123", "1234567", { 1, 2, 3, 4, 5, 6, 7 }, {}, 0);
	ddop.add_device_element("Device", 0, 0, isobus::task_controller_object::DeviceElementObject::Type::Device, 1);
	ddop.add_device_element("MainBoom", 0, 1, isobus::task_controller_object::DeviceElementObject::Type::Function, 11);
	ddop.add_device_element("Section1", 0, 11, isobus::task_controller_object::DeviceElementObject::Type::Section, 2);
	ddop.add_device_element("Section2", 0, 11, isobus::task_controller_object::DeviceElementObject::Type::Section, 3);
	ddop.add_device_element("Section3", 0, 11, isobus::task_controller_object::DeviceElementObject::Type::Section, 4);
	ddop.add_device_element("Section4", 0, 11, isobus::task_controller_object::DeviceElementObject::Type::Section, 5);

	ddop.add_device_property("S1_DefaultWidth", 3000, static_cast<std::uint16_t>(DataDescriptionIndex::DefaultWorkingWidth), 0xFFFF, 20);
	ddop.add_device_property("S1_MaxWidth", 2000, static_cast<std::uint16_t>(DataDescriptionIndex::MaximumWorkingWidth), 0xFFFF, 21);
	ddop.add_device_property("S1_ActualWidth", 1000, static_cast<std::uint16_t>(DataDescriptionIndex::ActualWorkingWidth), 0xFFFF, 22);
	ddop.add_device_property("S2_DefaultWidth", 5000, static_cast<std::uint16_t>(DataDescriptionIndex::DefaultWorkingWidth), 0xFFFF, 30);
	ddop.add_device_property("S2_MaxWidth", 4000, static_cast<std::uint16_t>(DataDescriptionIndex::MaximumWorkingWidth), 0xFFFF, 31);
	ddop.add_device_property("S3_DefaultWidth", 6000, static_cast<std::uint16_t>(DataDescriptionIndex::DefaultWorkingWidth), 0xFFFF, 40);
	ddop.add_device_property("S4_ActualWidth", 0, static_cast<std::uint16_t>(DataDescriptionIndex::ActualWorkingWidth), 0xFFFF, 50);
	ddop.add_device_property("S4_DefaultWidth", 7000, static_cast<std::uint16_t>(DataDescriptionIndex::DefaultWorkingWidth), 0xFFFF, 51);

	auto section1 = std::static_pointer_cast<isobus::task_controller_object::DeviceElementObject>(ddop.get_object_by_id(2));
	auto section2 = std::static_pointer_cast<isobus::task_controller_object::DeviceElementObject>(ddop.get_object_by_id(3));
	auto section3 = std::static_pointer_cast<isobus::task_controller_object::DeviceElementObject>(ddop.get_object_by_id(4));
	auto section4 = std::static_pointer_cast<isobus::task_controller_object::DeviceElementObject>(ddop.get_object_by_id(5));

	ASSERT_NE(nullptr, section1);
	ASSERT_NE(nullptr, section2);
	ASSERT_NE(nullptr, section3);
	ASSERT_NE(nullptr, section4);

	section1->add_reference_to_child_object(20);
	section1->add_reference_to_child_object(21);
	section1->add_reference_to_child_object(22);
	section2->add_reference_to_child_object(30);
	section2->add_reference_to_child_object(31);
	section3->add_reference_to_child_object(40);
	section4->add_reference_to_child_object(50);
	section4->add_reference_to_child_object(51);

	auto implement = DeviceDescriptorObjectPoolHelper::get_implement_geometry(ddop);

	ASSERT_EQ(1, implement.booms.size());
	ASSERT_EQ(4, implement.booms.at(0).sections.size());

	// Actual wins even though Default and Maximum are referenced first
	EXPECT_EQ(1000, implement.booms.at(0).sections.at(0).width_mm.get());
	// Maximum wins over Default
	EXPECT_EQ(4000, implement.booms.at(0).sections.at(1).width_mm.get());
	// Only Default is available
	EXPECT_EQ(6000, implement.booms.at(0).sections.at(2).width_mm.get());
	// A zero Actual width is skipped
	EXPECT_TRUE(implement.booms.at(0).sections.at(3).actualWorkingWidth_mm);
	EXPECT_EQ(7000, implement.booms.at(0).sections.at(3).width_mm.get());
}

TEST_F(TaskControllerServerTest, DDOPHelper_SubBoomWidthPriority)
{
	// Test that SubBoom applies the same width priority logic as Section:
	// Actual > Maximum > Default

	DeviceDescriptorObjectPool ddop(3);
	ddop.add_device("TEST", "123", "123", "1234567", { 1, 2, 3, 4, 5, 6, 7 }, {}, 0);
	ddop.add_device_element("Device", 0, 0, isobus::task_controller_object::DeviceElementObject::Type::Device, 1);
	ddop.add_device_element("MainBoom", 0, 1, isobus::task_controller_object::DeviceElementObject::Type::Function, 11);
	ddop.add_device_element("SubBoom1", 0, 11, isobus::task_controller_object::DeviceElementObject::Type::Function, 2);
	ddop.add_device_element("SubBoom2", 0, 11, isobus::task_controller_object::DeviceElementObject::Type::Function, 3);
	ddop.add_device_element("SubBoom3", 0, 11, isobus::task_controller_object::DeviceElementObject::Type::Function, 4);
	ddop.add_device_element("Section1", 0, 2, isobus::task_controller_object::DeviceElementObject::Type::Section, 10);

	// SubBoom1: Has all three width types - should use Actual (highest priority)
	ddop.add_device_property("SB1_ActualWidth", 1000, static_cast<std::uint16_t>(DataDescriptionIndex::ActualWorkingWidth), 0xFFFF, 20);
	ddop.add_device_property("SB1_MaxWidth", 2000, static_cast<std::uint16_t>(DataDescriptionIndex::MaximumWorkingWidth), 0xFFFF, 21);
	ddop.add_device_property("SB1_DefaultWidth", 3000, static_cast<std::uint16_t>(DataDescriptionIndex::DefaultWorkingWidth), 0xFFFF, 22);

	// SubBoom2: Has only Maximum and Default - should use Maximum
	ddop.add_device_property("SB2_MaxWidth", 4000, static_cast<std::uint16_t>(DataDescriptionIndex::MaximumWorkingWidth), 0xFFFF, 30);
	ddop.add_device_property("SB2_DefaultWidth", 5000, static_cast<std::uint16_t>(DataDescriptionIndex::DefaultWorkingWidth), 0xFFFF, 31);

	// SubBoom3: Has only Default - should use Default
	ddop.add_device_property("SB3_DefaultWidth", 6000, static_cast<std::uint16_t>(DataDescriptionIndex::DefaultWorkingWidth), 0xFFFF, 40);

	// Add references
	auto subBoom1 = std::static_pointer_cast<isobus::task_controller_object::DeviceElementObject>(ddop.get_object_by_id(2));
	auto subBoom2 = std::static_pointer_cast<isobus::task_controller_object::DeviceElementObject>(ddop.get_object_by_id(3));
	auto subBoom3 = std::static_pointer_cast<isobus::task_controller_object::DeviceElementObject>(ddop.get_object_by_id(4));
	auto section1 = std::static_pointer_cast<isobus::task_controller_object::DeviceElementObject>(ddop.get_object_by_id(10));

	ASSERT_NE(nullptr, subBoom1);
	ASSERT_NE(nullptr, subBoom2);
	ASSERT_NE(nullptr, subBoom3);
	ASSERT_NE(nullptr, section1);

	subBoom1->add_reference_to_child_object(20);
	subBoom1->add_reference_to_child_object(21);
	subBoom1->add_reference_to_child_object(22);

	subBoom2->add_reference_to_child_object(30);
	subBoom2->add_reference_to_child_object(31);

	subBoom3->add_reference_to_child_object(40);

	// Add a section to SubBoom1
	ddop.add_device_property("Sec1_Width", 7000, static_cast<std::uint16_t>(DataDescriptionIndex::ActualWorkingWidth), 0xFFFF, 50);
	section1->add_reference_to_child_object(50);

	// Parse the DDOP
	auto implement = DeviceDescriptorObjectPoolHelper::get_implement_geometry(ddop);

	// Validate structure
	ASSERT_EQ(1, implement.booms.size());
	ASSERT_EQ(3, implement.booms.at(0).subBooms.size());
	ASSERT_EQ(1, implement.booms.at(0).subBooms.at(0).sections.size());

	// Test SubBoom1: Should use ActualWorkingWidth (1000) - highest priority
	EXPECT_TRUE(implement.booms.at(0).subBooms.at(0).actualWorkingWidth_mm);
	EXPECT_TRUE(implement.booms.at(0).subBooms.at(0).maximumWorkingWidth_mm);
	EXPECT_TRUE(implement.booms.at(0).subBooms.at(0).defaultWorkingWidth_mm);
	EXPECT_TRUE(implement.booms.at(0).subBooms.at(0).width_mm);
	EXPECT_EQ(1000, implement.booms.at(0).subBooms.at(0).actualWorkingWidth_mm.get());
	EXPECT_EQ(2000, implement.booms.at(0).subBooms.at(0).maximumWorkingWidth_mm.get());
	EXPECT_EQ(3000, implement.booms.at(0).subBooms.at(0).defaultWorkingWidth_mm.get());
	EXPECT_EQ(1000, implement.booms.at(0).subBooms.at(0).width_mm.get()); // Should be Actual

	// Test SubBoom2: Should use MaximumWorkingWidth (4000) - second priority
	EXPECT_FALSE(implement.booms.at(0).subBooms.at(1).actualWorkingWidth_mm);
	EXPECT_TRUE(implement.booms.at(0).subBooms.at(1).maximumWorkingWidth_mm);
	EXPECT_TRUE(implement.booms.at(0).subBooms.at(1).defaultWorkingWidth_mm);
	EXPECT_TRUE(implement.booms.at(0).subBooms.at(1).width_mm);
	EXPECT_EQ(4000, implement.booms.at(0).subBooms.at(1).maximumWorkingWidth_mm.get());
	EXPECT_EQ(5000, implement.booms.at(0).subBooms.at(1).defaultWorkingWidth_mm.get());
	EXPECT_EQ(4000, implement.booms.at(0).subBooms.at(1).width_mm.get()); // Should be Maximum

	// Test SubBoom3: Should use DefaultWorkingWidth (6000) - third priority
	EXPECT_FALSE(implement.booms.at(0).subBooms.at(2).actualWorkingWidth_mm);
	EXPECT_FALSE(implement.booms.at(0).subBooms.at(2).maximumWorkingWidth_mm);
	EXPECT_TRUE(implement.booms.at(0).subBooms.at(2).defaultWorkingWidth_mm);
	EXPECT_TRUE(implement.booms.at(0).subBooms.at(2).width_mm);
	EXPECT_EQ(6000, implement.booms.at(0).subBooms.at(2).defaultWorkingWidth_mm.get());
	EXPECT_EQ(6000, implement.booms.at(0).subBooms.at(2).width_mm.get()); // Should be Default

	// Test Section width priority still works
	EXPECT_TRUE(implement.booms.at(0).subBooms.at(0).sections.at(0).width_mm);
	EXPECT_EQ(7000, implement.booms.at(0).subBooms.at(0).sections.at(0).width_mm.get());
}

TEST_F(TaskControllerServerTest, DDOPHelper_SubBoomWidthPriorityWithProcessData)
{
	// Test that SubBoom width priority works with DeviceProcessData (settable values)
	// When both DeviceProperty and DeviceProcessData are present, the value comes from
	// DeviceProperty and the settable flag comes from DeviceProcessData

	DeviceDescriptorObjectPool ddop(3);
	ddop.add_device("TEST", "123", "123", "1234567", { 1, 2, 3, 4, 5, 6, 7 }, {}, 0);
	ddop.add_device_element("Device", 0, 0, isobus::task_controller_object::DeviceElementObject::Type::Device, 1);
	ddop.add_device_element("MainBoom", 0, 1, isobus::task_controller_object::DeviceElementObject::Type::Function, 11);
	ddop.add_device_element("SubBoom", 0, 11, isobus::task_controller_object::DeviceElementObject::Type::Function, 2);
	ddop.add_device_element("Section1", 0, 2, isobus::task_controller_object::DeviceElementObject::Type::Section, 10);

	// Add width as DeviceProperty (provides the value)
	ddop.add_device_property("SB_ActualWidth", 1000, static_cast<std::uint16_t>(DataDescriptionIndex::ActualWorkingWidth), 0xFFFF, 20);
	ddop.add_device_property("SB_MaxWidth", 2000, static_cast<std::uint16_t>(DataDescriptionIndex::MaximumWorkingWidth), 0xFFFF, 21);
	ddop.add_device_property("SB_DefaultWidth", 3000, static_cast<std::uint16_t>(DataDescriptionIndex::DefaultWorkingWidth), 0xFFFF, 22);

	// Add width as DeviceProcessData (marks as settable)
	ddop.add_device_process_data("SB_ActualWidthPD", static_cast<std::uint16_t>(DataDescriptionIndex::ActualWorkingWidth), 0xFFFF, 0, 0, 30);
	ddop.add_device_process_data("SB_MaxWidthPD", static_cast<std::uint16_t>(DataDescriptionIndex::MaximumWorkingWidth), 0xFFFF, static_cast<std::uint8_t>(task_controller_object::DeviceProcessDataObject::PropertiesBit::Settable), 0, 31);
	ddop.add_device_process_data("SB_DefaultWidthPD", static_cast<std::uint16_t>(DataDescriptionIndex::DefaultWorkingWidth), 0xFFFF, static_cast<std::uint8_t>(task_controller_object::DeviceProcessDataObject::PropertiesBit::Settable), 0, 32);

	auto subBoom = std::static_pointer_cast<isobus::task_controller_object::DeviceElementObject>(ddop.get_object_by_id(2));
	ASSERT_NE(nullptr, subBoom);

	// Add references to both properties and process data
	subBoom->add_reference_to_child_object(20);
	subBoom->add_reference_to_child_object(21);
	subBoom->add_reference_to_child_object(22);
	subBoom->add_reference_to_child_object(30);
	subBoom->add_reference_to_child_object(31);
	subBoom->add_reference_to_child_object(32);

	auto implement = DeviceDescriptorObjectPoolHelper::get_implement_geometry(ddop);

	ASSERT_EQ(1, implement.booms.size());
	ASSERT_EQ(1, implement.booms.at(0).subBooms.size());

	// All three width types should be present with values from DeviceProperty
	EXPECT_TRUE(implement.booms.at(0).subBooms.at(0).actualWorkingWidth_mm.exists());
	EXPECT_TRUE(implement.booms.at(0).subBooms.at(0).maximumWorkingWidth_mm.exists());
	EXPECT_TRUE(implement.booms.at(0).subBooms.at(0).defaultWorkingWidth_mm.exists());
	EXPECT_TRUE(implement.booms.at(0).subBooms.at(0).width_mm.exists());

	// Values should come from DeviceProperty
	EXPECT_EQ(1000, implement.booms.at(0).subBooms.at(0).actualWorkingWidth_mm.get());
	EXPECT_EQ(2000, implement.booms.at(0).subBooms.at(0).maximumWorkingWidth_mm.get());
	EXPECT_EQ(3000, implement.booms.at(0).subBooms.at(0).defaultWorkingWidth_mm.get());

	// Width should use Actual (highest priority)
	EXPECT_EQ(1000, implement.booms.at(0).subBooms.at(0).width_mm.get());

	// Check editable flags from DeviceProcessData
	EXPECT_FALSE(implement.booms.at(0).subBooms.at(0).actualWorkingWidth_mm.editable()); // Not settable in DPD
	EXPECT_TRUE(implement.booms.at(0).subBooms.at(0).maximumWorkingWidth_mm.editable()); // Settable in DPD
	EXPECT_TRUE(implement.booms.at(0).subBooms.at(0).defaultWorkingWidth_mm.editable()); // Settable in DPD
}

TEST_F(TaskControllerServerTest, DDOPHelper_WidthEditableFollowsActualWorkingWidth)
{
	DeviceDescriptorObjectPool ddop(3);
	ddop.add_device("TEST", "123", "123", "1234567", { 1, 2, 3, 4, 5, 6, 7 }, {}, 0);
	ddop.add_device_element("Device", 0, 0, isobus::task_controller_object::DeviceElementObject::Type::Device, 1);
	ddop.add_device_element("MainBoom", 0, 1, isobus::task_controller_object::DeviceElementObject::Type::Function, 11);
	ddop.add_device_element("Section1", 0, 11, isobus::task_controller_object::DeviceElementObject::Type::Section, 2);
	ddop.add_device_element("Section2", 0, 11, isobus::task_controller_object::DeviceElementObject::Type::Section, 3);
	ddop.add_device_element("Section3", 0, 11, isobus::task_controller_object::DeviceElementObject::Type::Section, 4);

	ddop.add_device_process_data("S1_ActualWidthPD", static_cast<std::uint16_t>(DataDescriptionIndex::ActualWorkingWidth), 0xFFFF, static_cast<std::uint8_t>(task_controller_object::DeviceProcessDataObject::PropertiesBit::Settable), 0, 20);
	ddop.add_device_process_data("S2_ActualWidthPD", static_cast<std::uint16_t>(DataDescriptionIndex::ActualWorkingWidth), 0xFFFF, static_cast<std::uint8_t>(task_controller_object::DeviceProcessDataObject::PropertiesBit::Settable), 0, 21);
	ddop.add_device_property("S2_MaxWidth", 3000, static_cast<std::uint16_t>(DataDescriptionIndex::MaximumWorkingWidth), 0xFFFF, 22);
	ddop.add_device_process_data("S3_ActualWidthPD", static_cast<std::uint16_t>(DataDescriptionIndex::ActualWorkingWidth), 0xFFFF, 0, 0, 23);
	ddop.add_device_process_data("S3_MaxWidthPD", static_cast<std::uint16_t>(DataDescriptionIndex::MaximumWorkingWidth), 0xFFFF, static_cast<std::uint8_t>(task_controller_object::DeviceProcessDataObject::PropertiesBit::Settable), 0, 24);

	auto section1 = std::static_pointer_cast<isobus::task_controller_object::DeviceElementObject>(ddop.get_object_by_id(2));
	auto section2 = std::static_pointer_cast<isobus::task_controller_object::DeviceElementObject>(ddop.get_object_by_id(3));
	auto section3 = std::static_pointer_cast<isobus::task_controller_object::DeviceElementObject>(ddop.get_object_by_id(4));
	ASSERT_NE(nullptr, section1);
	ASSERT_NE(nullptr, section2);
	ASSERT_NE(nullptr, section3);
	section1->add_reference_to_child_object(20);
	section2->add_reference_to_child_object(21);
	section2->add_reference_to_child_object(22);
	section3->add_reference_to_child_object(23);
	section3->add_reference_to_child_object(24);

	auto implement = DeviceDescriptorObjectPoolHelper::get_implement_geometry(ddop);

	ASSERT_EQ(1, implement.booms.size());
	ASSERT_EQ(3, implement.booms.at(0).sections.size());

	EXPECT_FALSE(implement.booms.at(0).sections.at(0).width_mm.exists());
	EXPECT_TRUE(implement.booms.at(0).sections.at(0).width_mm.editable());

	EXPECT_EQ(3000, implement.booms.at(0).sections.at(1).width_mm.get());
	EXPECT_TRUE(implement.booms.at(0).sections.at(1).width_mm.editable());

	EXPECT_FALSE(implement.booms.at(0).sections.at(2).width_mm.editable());
}

TEST_F(TaskControllerServerTest, B6CommandBusyStateTracking)
{
	VirtualCANPlugin testPlugin;
	testPlugin.open();

	CANHardwareInterface::stop();
	CANHardwareInterface::set_number_of_can_channels(1);
	CANHardwareInterface::assign_can_channel_frame_handler(0, std::make_shared<VirtualCANPlugin>());
	CANHardwareInterface::start(false);

	auto internalECU = test_helpers::claim_internal_control_function(0x92, 0, time_source);

	DerivedTcServer server(internalECU,
	                       4,
	                       255,
	                       16,
	                       TaskControllerOptions()
	                         .with_documentation()
	                         .with_implement_section_control());
	server.initialize();

	CANMessageFrame testFrame;

	// Initially not busy - verify status message shows cleared state
	server.set_command_busy(false);
	EXPECT_TRUE(server.send_status());
	time_source.update_for_ms(5);

	while (testPlugin.read_frame(testFrame))
	{
		if (testFrame.data[0] == 0xFE)
			break;
	}

	EXPECT_EQ(8, testFrame.dataLength);
	EXPECT_EQ(0x00, testFrame.data[4] & 0x08); // BusyExecutingACommand bit should be clear
	EXPECT_EQ(0x00, testFrame.data[5]); // currentCommandSourceAddress (not busy)
	EXPECT_EQ(0x00, testFrame.data[6]); // currentCommandByte (not busy)

	// Set busy state with specific client and command
	server.set_command_busy(true, 0x88, 0x60);
	EXPECT_TRUE(server.send_status());
	time_source.update_for_ms(5);

	while (testPlugin.read_frame(testFrame))
	{
		if (testFrame.data[0] == 0xFE)
			break;
	}

	EXPECT_EQ(8, testFrame.dataLength);
	EXPECT_NE(0x00, testFrame.data[4] & 0x08); // BusyExecutingACommand bit must be set
	EXPECT_EQ(0x88, testFrame.data[5]); // currentCommandSourceAddress = client 0x88
	EXPECT_EQ(0x60, testFrame.data[6]); // currentCommandByte = ObjectPoolTransfer

	// Clear the busy state
	server.set_command_busy(false);
	EXPECT_TRUE(server.send_status());
	time_source.update_for_ms(5);

	while (testPlugin.read_frame(testFrame))
	{
		if (testFrame.data[0] == 0xFE)
			break;
	}

	EXPECT_EQ(8, testFrame.dataLength);
	EXPECT_EQ(0x00, testFrame.data[4] & 0x08); // BusyExecutingACommand bit should be clear
	EXPECT_EQ(0x00, testFrame.data[5]); // currentCommandSourceAddress (cleared)
	EXPECT_EQ(0x00, testFrame.data[6]); // currentCommandByte (cleared)

	// Test with ObjectPoolActivateDeactivate command
	server.set_command_busy(true, 0x77, 0x80);
	EXPECT_TRUE(server.send_status());
	time_source.update_for_ms(5);

	while (testPlugin.read_frame(testFrame))
	{
		if (testFrame.data[0] == 0xFE)
			break;
	}

	EXPECT_EQ(8, testFrame.dataLength);
	EXPECT_NE(0x00, testFrame.data[4] & 0x08); // BusyExecutingACommand bit must be set
	EXPECT_EQ(0x77, testFrame.data[5]); // currentCommandSourceAddress = client 0x77
	EXPECT_EQ(0x80, testFrame.data[6]); // currentCommandByte = ObjectPoolActivateDeactivate

	CANHardwareInterface::stop();
}

TEST_F(TaskControllerServerTest, B6CommandBusyState_ObjectPoolTransfer)
{
	VirtualCANPlugin testPlugin;
	testPlugin.open();

	CANHardwareInterface::stop();
	CANHardwareInterface::set_number_of_can_channels(1);
	CANHardwareInterface::assign_can_channel_frame_handler(0, std::make_shared<VirtualCANPlugin>());
	CANHardwareInterface::start(false);

	auto internalECU = test_helpers::claim_internal_control_function(0x94, 0, time_source);

	DerivedTcServer server(internalECU,
	                       4,
	                       255,
	                       16,
	                       TaskControllerOptions()
	                         .with_documentation()
	                         .with_implement_section_control());
	server.initialize();

	CANMessageFrame testFrame;

	// Simulate ObjectPoolTransfer processing (command byte 0x60)
	server.set_command_busy(true, 0x88, 0x60);
	EXPECT_TRUE(server.send_status());
	time_source.update_for_ms(5);

	while (testPlugin.read_frame(testFrame))
	{
		if (testFrame.data[0] == 0xFE)
			break;
	}

	EXPECT_EQ(8, testFrame.dataLength);
	EXPECT_NE(0x00, testFrame.data[4] & 0x08); // BusyExecutingACommand bit must be set during busy
	EXPECT_EQ(0x88, testFrame.data[5]); // Client address 0x88
	EXPECT_EQ(0x60, testFrame.data[6]); // ObjectPoolTransfer command

	// Clear the busy state after processing
	server.set_command_busy(false);
	EXPECT_TRUE(server.send_status());
	time_source.update_for_ms(5);

	while (testPlugin.read_frame(testFrame))
	{
		if (testFrame.data[0] == 0xFE)
			break;
	}

	EXPECT_EQ(8, testFrame.dataLength);
	EXPECT_EQ(0x00, testFrame.data[4] & 0x08); // BusyExecutingACommand bit should be clear after completion
	EXPECT_EQ(0x00, testFrame.data[5]); // Cleared
	EXPECT_EQ(0x00, testFrame.data[6]); // Cleared

	CANHardwareInterface::stop();
}

TEST_F(TaskControllerServerTest, B6CommandBusyState_ObjectPoolActivateDeactivate)
{
	VirtualCANPlugin testPlugin;
	testPlugin.open();

	CANHardwareInterface::stop();
	CANHardwareInterface::set_number_of_can_channels(1);
	CANHardwareInterface::assign_can_channel_frame_handler(0, std::make_shared<VirtualCANPlugin>());
	CANHardwareInterface::start(false);

	auto internalECU = test_helpers::claim_internal_control_function(0x95, 0, time_source);

	DerivedTcServer server(internalECU,
	                       4,
	                       255,
	                       16,
	                       TaskControllerOptions()
	                         .with_documentation()
	                         .with_implement_section_control());
	server.initialize();

	CANMessageFrame testFrame;

	// Simulate ObjectPoolActivateDeactivate processing (command byte 0x80)
	server.set_command_busy(true, 0x88, 0x80);
	EXPECT_TRUE(server.send_status());
	time_source.update_for_ms(5);

	while (testPlugin.read_frame(testFrame))
	{
		if (testFrame.data[0] == 0xFE)
			break;
	}

	EXPECT_EQ(8, testFrame.dataLength);
	EXPECT_NE(0x00, testFrame.data[4] & 0x08); // BusyExecutingACommand bit must be set during busy
	EXPECT_EQ(0x88, testFrame.data[5]); // Client address 0x88
	EXPECT_EQ(0x80, testFrame.data[6]); // ObjectPoolActivateDeactivate command

	// Clear the busy state after processing
	server.set_command_busy(false);
	EXPECT_TRUE(server.send_status());
	time_source.update_for_ms(5);

	while (testPlugin.read_frame(testFrame))
	{
		if (testFrame.data[0] == 0xFE)
			break;
	}

	EXPECT_EQ(8, testFrame.dataLength);
	EXPECT_EQ(0x00, testFrame.data[4] & 0x08); // BusyExecutingACommand bit should be clear after completion
	EXPECT_EQ(0x00, testFrame.data[5]); // Cleared
	EXPECT_EQ(0x00, testFrame.data[6]); // Cleared

	CANHardwareInterface::stop();
}

class QueueingTcServer : public DerivedTcServer
{
public:
	using DerivedTcServer::DerivedTcServer;

	void on_client_version_received(std::shared_ptr<ControlFunction> clientControlFunction, std::uint8_t version) override
	{
		DerivedTcServer::on_client_version_received(clientControlFunction, version);
		// Queues a message from another thread while this virtual runs, as the network manager's thread would
		queuedFromOtherThread = std::async(std::launch::async, [this, clientControlFunction]() {
			test_receive_message(test_helpers::create_message_broadcast(6, 0xFE0D, clientControlFunction, { 0x01, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF }), this);
		});
		queuedWhileVirtualRan = (std::future_status::ready == queuedFromOtherThread.wait_for(std::chrono::seconds(1)));
	}

	std::future<void> queuedFromOtherThread;
	bool queuedWhileVirtualRan = false;
};

TEST_F(TaskControllerServerTest, StatusMessageIsSentOnAFixedTwoSecondGrid)
{
	VirtualCANPlugin testPlugin;
	testPlugin.open();

	CANHardwareInterface::stop();
	CANHardwareInterface::set_number_of_can_channels(1);
	CANHardwareInterface::assign_can_channel_frame_handler(0, std::make_shared<VirtualCANPlugin>());
	CANHardwareInterface::start(false);

	auto internalECU = test_helpers::claim_internal_control_function(0x92, 0, time_source);

	DerivedTcServer server(internalECU,
	                       4,
	                       255,
	                       16,
	                       TaskControllerOptions()
	                         .with_documentation()
	                         .with_implement_section_control());
	server.initialize();

	// Runs update() after the given delay and tells whether it sent a TC status message
	const auto status_sent_after_ms = [this, &server, &testPlugin](std::uint32_t delay_ms) {
		CANMessageFrame frame = {};
		bool foundStatus = false;
		time_source.simulate_delay_ms(delay_ms);
		server.update();
		CANHardwareInterface::update();
		while (testPlugin.read_frame(frame, 10))
		{
			foundStatus |= (0xFE == frame.data[0]);
		}
		return foundStatus;
	};

	// After a long pause, the grid starts at this status message (time S)
	EXPECT_TRUE(status_sent_after_ms(5000));
	// update() runs 10 ms late, which must not move the grid: S + 2000 ms
	EXPECT_TRUE(status_sent_after_ms(2010));
	// Not yet due at S + 3990 ms
	EXPECT_FALSE(status_sent_after_ms(1980));
	// Due at S + 4000 ms, sent 10 ms late
	EXPECT_TRUE(status_sent_after_ms(20));
	// The next one is still due at S + 6000 ms, not 2000 ms after the late send
	EXPECT_TRUE(status_sent_after_ms(1990));
}

TEST_F(TaskControllerServerTest, StatusMessagesAreAtLeast200msApartWhenThePeriodicOneWasLate)
{
	VirtualCANPlugin testPlugin;
	testPlugin.open();

	CANHardwareInterface::stop();
	CANHardwareInterface::set_number_of_can_channels(1);
	CANHardwareInterface::assign_can_channel_frame_handler(0, std::make_shared<VirtualCANPlugin>());
	CANHardwareInterface::start(false);

	auto internalECU = test_helpers::claim_internal_control_function(0x93, 0, time_source);

	DerivedTcServer server(internalECU,
	                       4,
	                       255,
	                       16,
	                       TaskControllerOptions()
	                         .with_documentation()
	                         .with_implement_section_control());
	server.initialize();

	// Runs update() after the given delay and tells whether it sent a TC status message
	const auto status_sent_after_ms = [this, &server, &testPlugin](std::uint32_t delay_ms) {
		CANMessageFrame frame = {};
		bool foundStatus = false;
		time_source.simulate_delay_ms(delay_ms);
		server.update();
		CANHardwareInterface::update();
		while (testPlugin.read_frame(frame, 10))
		{
			foundStatus |= (0xFE == frame.data[0]);
		}
		return foundStatus;
	};

	// The grid starts at this status message (time S)
	ASSERT_TRUE(status_sent_after_ms(5000));

	// The periodic status due at S + 2000 ms goes out 15 ms late, then the task state changes.
	// The status for the change has to wait 200 ms from S + 2015 ms, not from S + 2000 ms (ISO 11783-10:2015 B.8.1).
	ASSERT_TRUE(status_sent_after_ms(2015));
	server.set_task_totals_active(true);
	EXPECT_FALSE(status_sent_after_ms(185));
	EXPECT_TRUE(status_sent_after_ms(15));

	// The status for a change starts the period again, at S + 2215 ms.
	// The next periodic status goes out 250 ms late at S + 4465 ms, then the task state changes again.
	ASSERT_TRUE(status_sent_after_ms(2250));
	server.set_task_totals_active(false);
	EXPECT_FALSE(status_sent_after_ms(1));
	EXPECT_FALSE(status_sent_after_ms(198));
	EXPECT_TRUE(status_sent_after_ms(1));

	// From S + 4665 ms, a periodic status that goes out 1999 ms late is followed by the next one on the grid,
	// which is due 1 ms later, but it also waits 200 ms
	ASSERT_TRUE(status_sent_after_ms(3999));
	EXPECT_FALSE(status_sent_after_ms(1));
	EXPECT_FALSE(status_sent_after_ms(198));
	EXPECT_TRUE(status_sent_after_ms(1));
}

TEST_F(TaskControllerServerTest, MessageCanBeQueuedWhileAVirtualRuns)
{
	CANHardwareInterface::set_number_of_can_channels(1);
	CANHardwareInterface::assign_can_channel_frame_handler(0, std::make_shared<VirtualCANPlugin>());
	CANHardwareInterface::start(false);

	auto internalECU = test_helpers::claim_internal_control_function(0x98, 0, time_source);
	auto partnerClient = test_helpers::force_claim_partnered_control_function(0x99, 0);

	QueueingTcServer server(internalECU, 4, 255, 16, TaskControllerOptions());
	server.initialize();

	CANNetworkManager::CANNetwork.process_receive_can_message_frame(test_helpers::create_message_frame_broadcast(6, 0xFE0D, partnerClient, { 0x01, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF }));
	CANNetworkManager::CANNetwork.process_receive_can_message_frame(test_helpers::create_message_frame(5, 0xCB00, internalECU, partnerClient, { 0x10, 0x04, 0xFF, 0x1F, 0x00, 0x01, 0x20, 0x10 }));
	CANNetworkManager::CANNetwork.update();
	server.update();

	ASSERT_TRUE(server.lastClientVersionReceived);
	server.queuedFromOtherThread.wait();
	EXPECT_TRUE(server.queuedWhileVirtualRan);

	server.terminate();
	CANHardwareInterface::stop();
	CANNetworkManager::CANNetwork.deactivate_control_function(partnerClient);
	CANNetworkManager::CANNetwork.deactivate_control_function(internalECU);
}

class DiscardingLogger : public CANStackLogger
{
public:
	void sink_CAN_stack_log(CANStackLogger::LoggingLevel, const std::string &) override
	{
	}
};

TEST_F(TaskControllerServerTest, IgnoresMessagesWithoutSourceControlFunction)
{
	CANHardwareInterface::set_number_of_can_channels(1);
	CANHardwareInterface::assign_can_channel_frame_handler(0, std::make_shared<VirtualCANPlugin>());
	CANHardwareInterface::start(false);

	auto internalECU = test_helpers::claim_internal_control_function(0x9D, 0, time_source);

	DerivedTcServer server(internalECU,
	                       4,
	                       255,
	                       16,
	                       TaskControllerOptions()
	                         .with_documentation()
	                         .with_implement_section_control()
	                         .with_tc_geo_with_position_based_control());
	server.initialize();

	// Source control functions are null, as for a client that was pruned while still sending
	const std::vector<std::uint8_t> workingSetMaster = { 0x01, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF };
	CANMessage workingSetMasterMessage(CANMessage::Type::Receive, CANIdentifier(0x18FE0D9E), workingSetMaster, nullptr, nullptr, 0);
	server.test_receive_message(workingSetMasterMessage, &server);

	// Not checked against the active clients
	const std::vector<std::uint8_t> measurementCommand = { 0x44, 0x00, 0x8D, 0x00, 0xE8, 0x03, 0x00, 0x00 };
	CANMessage measurementMessage(CANMessage::Type::Receive, CANIdentifier(0x14CB9D9E), measurementCommand, nullptr, internalECU, 0);
	server.test_receive_message(measurementMessage, &server);

	// With a sink set, the handlers' log arguments are evaluated, as in an application that logs
	DiscardingLogger logger;
	CANStackLogger::set_can_stack_logger_sink(&logger);
	server.update();
	CANStackLogger::set_can_stack_logger_sink(nullptr);
	EXPECT_EQ(0u, server.get_number_of_active_clients());

	CANHardwareInterface::stop();
}

class TaskControllerServerConnectedTest : public AgIsoStackTestFixture
{
protected:
	using Version = TaskControllerServer::TaskControllerVersion;
	using Messages = std::vector<std::vector<std::uint8_t>>;

	static constexpr std::uint8_t SERVER_ADDRESS = 0xB8;
	static constexpr std::uint8_t CLIENT_ADDRESS = 0xB9;

	void SetUp() override
	{
		AgIsoStackTestFixture::SetUp();
		testPlugin.open();

		CANHardwareInterface::set_number_of_can_channels(1);
		CANHardwareInterface::assign_can_channel_frame_handler(0, std::make_shared<VirtualCANPlugin>());
		CANHardwareInterface::start(false);

		serverECU = test_helpers::claim_internal_control_function(SERVER_ADDRESS, 0, time_source);
		client = test_helpers::force_claim_partnered_control_function(CLIENT_ADDRESS, 0);
	}

	void TearDown() override
	{
		server.reset();
		AgIsoStackTestFixture::TearDown();
	}

	void connect(Version versionToReport)
	{
		server = std::make_unique<DerivedTcServer>(serverECU, 4, 255, 16, TaskControllerOptions().with_documentation(), versionToReport);
		server->initialize();
		announce_working_set(client);
		read_sent_frames();
	}

	void connect()
	{
		connect(Version::SecondPublishedEdition);
		// Gets the server's own version request out of the way, so that it doesn't show up in the answers
		answers_to({ 0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
	}

	void announce_working_set(std::shared_ptr<ControlFunction> master)
	{
		receive(test_helpers::create_message_frame_broadcast(6, 0xFE0D, master, { 0x01, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF }), master);
	}

	void receive(CANMessageFrame frame, std::shared_ptr<ControlFunction> source)
	{
		frame.channel = source->get_can_port();
		CANNetworkManager::CANNetwork.process_receive_can_message_frame(frame);
		CANNetworkManager::CANNetwork.update();
		server->update();
	}

	std::vector<CANMessageFrame> read_sent_frames()
	{
		std::vector<CANMessageFrame> frames;
		CANMessageFrame frame = {};

		time_source.update_for_ms(5);
		while (!testPlugin.get_queue_empty())
		{
			testPlugin.read_frame(frame);
			frames.push_back(frame);
		}
		return frames;
	}

	void receive(std::initializer_list<std::uint8_t> data)
	{
		receive(test_helpers::create_message_frame(5, 0xCB00, serverECU, client, data), client);
	}

	Messages sent_messages()
	{
		Messages messages;
		for (const auto &frame : read_sent_frames())
		{
			if (0xFE != frame.data[0])
			{
				messages.emplace_back(frame.data, frame.data + frame.dataLength);
			}
		}
		return messages;
	}

	Messages answers_to(std::initializer_list<std::uint8_t> data)
	{
		return answers_to(data, client, serverECU);
	}

	// A null destination sends the message globally
	Messages answers_to(std::initializer_list<std::uint8_t> data, std::shared_ptr<ControlFunction> source, std::shared_ptr<ControlFunction> destination)
	{
		if (nullptr == destination)
		{
			receive(test_helpers::create_message_frame_broadcast(5, 0xCB00, source, data), source);
		}
		else
		{
			receive(test_helpers::create_message_frame(5, 0xCB00, destination, source, data), source);
		}
		return sent_messages();
	}

	Messages answers_to_designator(std::uint8_t length, std::size_t textSize)
	{
		std::vector<std::uint8_t> data = { 0xC1, 0x01, 0x00, length };
		data.insert(data.end(), textSize, 'A');
		while (data.size() < CAN_DATA_LENGTH)
		{
			data.push_back(0xFF);
		}
		server->test_receive_message(test_helpers::create_message(5, 0xCB00, serverECU, client, data.data(), static_cast<std::uint32_t>(data.size())), server.get());
		server->update();
		return sent_messages();
	}

	void activate_pool()
	{
		EXPECT_EQ(Messages({ { 0x91, 0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0x00, 0xFF } }), answers_to({ 0x81, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF }));
	}

	std::vector<CANMessageFrame> send_every_kind_of_message()
	{
		EXPECT_TRUE(server->send_request_value(client, 7, 4));
		EXPECT_TRUE(server->send_time_interval_measurement_command(client, 7, 4, 1000));
		EXPECT_TRUE(server->send_distance_interval_measurement_command(client, 7, 4, 1000));
		EXPECT_TRUE(server->send_minimum_threshold_measurement_command(client, 7, 4, 1000));
		EXPECT_TRUE(server->send_maximum_threshold_measurement_command(client, 7, 4, 1000));
		EXPECT_TRUE(server->send_change_threshold_measurement_command(client, 7, 4, 1000));
		EXPECT_TRUE(server->send_set_value(client, 7, 4, 1));
		EXPECT_TRUE(server->send_set_value_and_acknowledge(client, 7, 4, 1));
		EXPECT_TRUE(server->send_status());

		receive({ 0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF }); // Version request
		receive({ 0x01, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF }); // Structure label request
		receive({ 0x44, 0x00, 0x07, 0x00, 0x01, 0x00, 0x00, 0x00 }); // Measurement command, answered with a PDACK
		return read_sent_frames();
	}

	VirtualCANPlugin testPlugin;
	std::shared_ptr<InternalControlFunction> serverECU;
	std::shared_ptr<PartneredControlFunction> client;
	std::unique_ptr<DerivedTcServer> server;
};

TEST_F(TaskControllerServerConnectedTest, DesignatorIsPassedWithoutItsLengthAndPadding)
{
	connect();
	activate_pool();

	const Messages accepted = { { 0xD1, 0x01, 0x00, 0x00, 0xFF, 0xFF, 0xFF, 0xFF } };
	EXPECT_EQ(accepted, answers_to({ 0xC1, 0x01, 0x00, 0x02, 'A', 'B', 0xFF, 0xFF }));
	EXPECT_EQ(Messages({ { 'A', 'B' } }), server->designators);

	EXPECT_EQ(accepted, answers_to_designator(0, 0));
	ASSERT_EQ(2u, server->designators.size());
	EXPECT_TRUE(server->designators.back().empty());

	EXPECT_EQ(accepted, answers_to_designator(128, 128));
	ASSERT_EQ(3u, server->designators.size());
	EXPECT_EQ(std::vector<std::uint8_t>(128, 'A'), server->designators.back());
}

TEST_F(TaskControllerServerConnectedTest, DesignatorLongerThanAllowedOrThanTheMessageIsRefused)
{
	connect();
	activate_pool();

	EXPECT_EQ(Messages({ { 0xD1, 0x01, 0x00, 0x00, 0xFF, 0xFF, 0xFF, 0xFF } }), answers_to_designator(4, 4));

	const std::pair<std::uint8_t, std::size_t> refused[] = { { 5, 4 }, { 129, 129 }, { 200, 4 } };
	for (const auto &lengthAndTextSize : refused)
	{
		EXPECT_EQ(Messages({ { 0xD1, 0x01, 0x00, 0x01, 0xFF, 0xFF, 0xFF, 0xFF } }), answers_to_designator(lengthAndTextSize.first, lengthAndTextSize.second))
		  << "length " << static_cast<int>(lengthAndTextSize.first);
	}
	EXPECT_EQ(1u, server->designators.size());
}

TEST_F(TaskControllerServerConnectedTest, CommandsWithoutAnActivePoolAreAnsweredWithAnError)
{
	connect();

	EXPECT_EQ(Messages({ { 0x4D, 0x00, 0x07, 0x00, 0x10, 0xFA, 0xFF, 0xFF } }), answers_to({ 0x4A, 0x00, 0x07, 0x00, 0x01, 0x00, 0x00, 0x00 }));
	EXPECT_EQ(Messages({ { 0xD1, 0x01, 0x00, 0x01, 0xFF, 0xFF, 0xFF, 0xFF } }), answers_to({ 0xC1, 0x01, 0x00, 0x02, 'A', 'B', 0xFF, 0xFF }));
	EXPECT_TRUE(server->designators.empty());
	EXPECT_EQ(Messages(), answers_to({ 0x43, 0x00, 0x07, 0x00, 0x01, 0x00, 0x00, 0x00 }));
}

TEST_F(TaskControllerServerConnectedTest, ActivationWithAnUnknownByteIsAnsweredWithAnError)
{
	connect();

	EXPECT_EQ(Messages({ { 0x91, 0x04, 0xFF, 0xFF, 0xFF, 0xFF, 0x00, 0xFF } }), answers_to({ 0x81, 0x55, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF }));
}

TEST_F(TaskControllerServerConnectedTest, FailedActivationWithoutObjectIDsReportsTheNullID)
{
	connect();
	server->failActivations = true;
	server->reportFaultyObject = false;

	EXPECT_EQ(Messages({ { 0x91, 0x01, 0xFF, 0xFF, 0xFF, 0xFF, 0x02, 0xFF } }), answers_to({ 0x81, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF }));
}

TEST_F(TaskControllerServerConnectedTest, AcknowledgedCommandIsPassedToTheApplication)
{
	connect();
	activate_pool();

	EXPECT_EQ(Messages(), answers_to({ 0x4D, 0x00, 0x07, 0x00, 0x00, 0xFA, 0xFF, 0xFF }));
	EXPECT_EQ(TaskControllerServer::ProcessDataCommands::SetValueAndAcknowledge, server->acknowledgedCommand);

	EXPECT_EQ(Messages(), answers_to({ 0x4D, 0x00, 0x07, 0x00, 0x00, 0xFF, 0xFF, 0xFF }));
	EXPECT_EQ(TaskControllerServer::ProcessDataCommands::ClientTask, server->acknowledgedCommand);
}

TEST_F(TaskControllerServerConnectedTest, MessagesForAnotherControlFunctionAreIgnored)
{
	const auto other = test_helpers::claim_internal_control_function(0xBA, 0, time_source);
	const auto stranger = test_helpers::force_claim_partnered_control_function(0xBB, 0);
	connect();
	activate_pool();

	EXPECT_EQ(Messages(), answers_to({ 0x4A, 0x00, 0x07, 0x00, 0x01, 0x00, 0x00, 0x00 }, client, other)) << "set value and acknowledge";
	EXPECT_EQ(Messages(), answers_to({ 0x61, 1, 2, 3, 4, 5, 6, 7 }, client, other)) << "object pool transfer";
	EXPECT_EQ(Messages(), answers_to({ 0x10, 0x03, 0xFF, 0x00, 0x00, 0x00, 0x00, 0x00 }, client, other)) << "version";
	EXPECT_EQ(Messages(), answers_to({ 0x20, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF }, client, other)) << "identify";
	EXPECT_EQ(Messages(), answers_to({ 0x11, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF }, stranger, other)) << "server side message";
	EXPECT_EQ(Messages(), answers_to({ 0x44, 0x00, 0x07, 0x00, 0x01, 0x00, 0x00, 0x00 }, stranger, other)) << "measurement command";

	EXPECT_FALSE(server->lastClientVersionReceived);
	EXPECT_EQ(0xFF, server->identifyTC);
}

TEST_F(TaskControllerServerConnectedTest, MessagesFromAnotherChannelAreIgnored)
{
	const auto foreign = test_helpers::force_claim_partnered_control_function(0xBC, 1);
	connect();

	announce_working_set(foreign);
	EXPECT_EQ(Messages(), answers_to({ 0x4A, 0x00, 0x07, 0x00, 0x01, 0x00, 0x00, 0x00 }, foreign, nullptr));

	EXPECT_EQ(Messages({ { 0x4D, 0x00, 0x07, 0x00, 0x10, 0xFA, 0xFF, 0xFF } }), answers_to({ 0x4A, 0x00, 0x07, 0x00, 0x01, 0x00, 0x00, 0x00 }, client, nullptr));
}

TEST_F(TaskControllerServerConnectedTest, GlobalMessagesAreNotRefused)
{
	const auto stranger = test_helpers::force_claim_partnered_control_function(0xBB, 0);
	connect();

	EXPECT_EQ(Messages(), answers_to({ 0x43, 0x00, 0x07, 0x00, 0x01, 0x00, 0x00, 0x00 }, stranger, nullptr)) << "value";
	EXPECT_EQ(Messages(), answers_to({ 0x4A, 0x00, 0x07, 0x00, 0x01, 0x00, 0x00, 0x00 }, stranger, nullptr)) << "set value and acknowledge";
	EXPECT_EQ(Messages(), answers_to({ 0x4D, 0x00, 0x07, 0x00, 0x00, 0xFA, 0xFF, 0xFF }, stranger, nullptr)) << "acknowledge";
	EXPECT_EQ(Messages(), answers_to({ 0x44, 0x00, 0x07, 0x00, 0x01, 0x00, 0x00, 0x00 }, stranger, nullptr)) << "measurement command";
	EXPECT_EQ(Messages(), answers_to({ 0x44, 0x00, 0x07, 0x00, 0x01, 0x00, 0x00, 0x00 }, client, nullptr)) << "measurement command from the client";

	const Messages nack = answers_to({ 0x43, 0x00, 0x07, 0x00, 0x01, 0x00, 0x00, 0x00 }, stranger, serverECU);
	ASSERT_EQ(1u, nack.size());
	EXPECT_EQ(0x01, nack.front().at(0));
}

TEST_F(TaskControllerServerConnectedTest, AClientThatTimedOutIsToldWhenItsClientTaskMessageReturns)
{
	const std::initializer_list<std::uint8_t> clientTask = { 0xFF, 0xFF, 0xFF, 0xFF, 0x00, 0x00, 0x00, 0x00 };
	const Messages nack = { { 0x01, 0xFF, 0xFF, 0xFF, CLIENT_ADDRESS, 0x00, 0xCB, 0x00 } };
	connect();

	EXPECT_EQ(Messages(), answers_to(clientTask)) << "connected";

	// Each message keeps the client connected for another 6 s
	time_source.update_for_ms(5000);
	EXPECT_EQ(Messages(), answers_to(clientTask)) << "after 5 s";
	time_source.update_for_ms(5000);
	EXPECT_EQ(Messages(), answers_to(clientTask)) << "after 10 s";

	time_source.update_for_ms(6001);
	server->update(); // Removes the client
	EXPECT_EQ(Messages(), sent_messages());
	EXPECT_EQ(Messages(), answers_to(clientTask, client, nullptr)) << "global";
	EXPECT_EQ(Messages(), answers_to(clientTask)) << "first after the timeout";
	time_source.update_for_ms(2000);
	EXPECT_EQ(nack, answers_to(clientTask)) << "second after the timeout";

	announce_working_set(client);
	sent_messages(); // Drops the version request of the server
	EXPECT_EQ(Messages(), answers_to(clientTask)) << "connected again";
	EXPECT_EQ(Messages(), answers_to(clientTask)) << "still connected";
}

TEST_F(TaskControllerServerConnectedTest, AClientTaskMessageJustBeforeTheWorkingSetMasterIsNotRefused)
{
	const auto newcomer = test_helpers::force_claim_partnered_control_function(0xBB, 0);
	const std::initializer_list<std::uint8_t> clientTask = { 0xFF, 0xFF, 0xFF, 0xFF, 0x00, 0x00, 0x00, 0x00 };
	const Messages nack = { { 0x01, 0xFF, 0xFF, 0xFF, 0xBB, 0x00, 0xCB, 0x00 } };
	connect();

	// Two messages that are too far apart are not a client that thinks it is connected
	EXPECT_EQ(Messages(), answers_to(clientTask, newcomer, serverECU)) << "first";
	time_source.update_for_ms(6000);
	EXPECT_EQ(Messages(), answers_to(clientTask, newcomer, serverECU)) << "6 s later";

	announce_working_set(newcomer);
	sent_messages(); // Drops the version request of the server
	time_source.update_for_ms(2000);
	EXPECT_EQ(Messages(), answers_to(clientTask, newcomer, serverECU)) << "connected";

	// The message from before the connection no longer counts
	time_source.update_for_ms(6001);
	server->update(); // Removes the client
	EXPECT_EQ(Messages(), sent_messages());
	EXPECT_EQ(Messages(), answers_to(clientTask, newcomer, serverECU)) << "first after the timeout";
	EXPECT_EQ(nack, answers_to(clientTask, newcomer, serverECU)) << "second after the timeout";
}

TEST_F(TaskControllerServerConnectedTest, ANewControlFunctionWithTheSameNameDoesNotKeepTheOldOneConnected)
{
	const std::initializer_list<std::uint8_t> clientTask = { 0xFF, 0xFF, 0xFF, 0xFF, 0x00, 0x00, 0x00, 0x00 };
	const Messages nack = { { 0x01, 0xFF, 0xFF, 0xFF, CLIENT_ADDRESS, 0x00, 0xCB, 0x00 } };
	connect();

	// The same device claims its address again after its control function was removed
	const std::uint64_t name = client->get_NAME().get_full_name();
	CANNetworkManager::CANNetwork.deactivate_control_function(client);
	CANMessageFrame claim = {};
	claim.identifier = 0x18EEFF00 | CLIENT_ADDRESS;
	claim.isExtendedFrame = true;
	claim.dataLength = 8;
	for (std::uint8_t i = 0; i < 8; i++)
	{
		claim.data[i] = static_cast<std::uint8_t>(name >> (8 * i));
	}
	CANNetworkManager::CANNetwork.process_receive_can_message_frame(claim);
	CANNetworkManager::CANNetwork.update();

	std::shared_ptr<ControlFunction> replacement;
	for (const auto &controlFunction : CANNetworkManager::CANNetwork.get_control_functions(false))
	{
		if (controlFunction->get_NAME().get_full_name() == name)
		{
			replacement = controlFunction;
		}
	}
	ASSERT_NE(nullptr, replacement);
	ASSERT_NE(client, replacement);

	time_source.update_for_ms(4000);
	EXPECT_EQ(Messages(), answers_to(clientTask, replacement, serverECU)) << "after 4 s";

	time_source.update_for_ms(2000);
	server->update(); // Removes the old control function
	EXPECT_EQ(Messages(), sent_messages());
	EXPECT_EQ(Messages(), answers_to(clientTask, replacement, serverECU)) << "first after the timeout";
	EXPECT_EQ(nack, answers_to(clientTask, replacement, serverECU)) << "second after the timeout";

	announce_working_set(replacement);
	sent_messages(); // Drops the version request of the server
	EXPECT_EQ(Messages(), answers_to(clientTask, replacement, serverECU)) << "connected again";
	EXPECT_EQ(Messages(), answers_to(clientTask, replacement, serverECU)) << "still connected";
}

TEST_F(TaskControllerServerConnectedTest, NothingIsSentToANullClient)
{
	connect();

	EXPECT_FALSE(server->send_request_value(nullptr, 1, 0));
	EXPECT_FALSE(server->send_time_interval_measurement_command(nullptr, 1, 0, 1000));
	EXPECT_FALSE(server->send_distance_interval_measurement_command(nullptr, 1, 0, 1000));
	EXPECT_FALSE(server->send_minimum_threshold_measurement_command(nullptr, 1, 0, 1));
	EXPECT_FALSE(server->send_maximum_threshold_measurement_command(nullptr, 1, 0, 1));
	EXPECT_FALSE(server->send_change_threshold_measurement_command(nullptr, 1, 0, 1));
	EXPECT_FALSE(server->send_set_value_and_acknowledge(nullptr, 1, 0, 1));
	EXPECT_FALSE(server->send_set_value(nullptr, 1, 0, 1));
	EXPECT_EQ(Messages(), sent_messages());
}

TEST_F(TaskControllerServerConnectedTest, PriorityFollowsTheCommandFromVersion4)
{
	// Indexed by the process data command
	constexpr std::uint8_t EXPECTED_PRIORITIES[16] = { 5, 5, 5, 3, 5, 5, 5, 5, 5, 5, 3, 5, 5, 4, 3, 3 };

	connect(Version::SecondPublishedEdition);
	const auto frames = send_every_kind_of_message();

	EXPECT_EQ(13u, frames.size());
	for (const auto &frame : frames)
	{
		const std::uint8_t command = frame.data[0] & 0x0F;
		const auto priority = static_cast<std::uint8_t>(CANIdentifier(frame.identifier).get_priority());
		EXPECT_EQ(EXPECTED_PRIORITIES[command], priority) << "command " << static_cast<int>(command);
	}
}

TEST_F(TaskControllerServerConnectedTest, EveryMessageHasPriority3BeforeVersion4)
{
	for (const auto version : { Version::DraftInternationalStandard, Version::FirstPublishedEdition, Version::SecondEditionDraft })
	{
		connect(version);
		const auto frames = send_every_kind_of_message();

		EXPECT_EQ(13u, frames.size()) << "version " << static_cast<int>(version);
		for (const auto &frame : frames)
		{
			EXPECT_EQ(CANIdentifier::CANPriority::Priority3, CANIdentifier(frame.identifier).get_priority())
			  << "version " << static_cast<int>(version) << " command " << (frame.data[0] & 0x0F);
		}
	}
}

TEST_F(TaskControllerServerConnectedTest, VersionMessageHasNoCapabilitiesBeforeVersion3)
{
	connect(Version::FirstPublishedEdition);
	auto answers = answers_to({ 0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
	ASSERT_FALSE(answers.empty());
	EXPECT_EQ(std::vector<std::uint8_t>({ 0x10, 0x02, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF }), answers.front());

	connect(Version::SecondEditionDraft);
	answers = answers_to({ 0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
	ASSERT_FALSE(answers.empty());
	EXPECT_EQ(std::vector<std::uint8_t>({ 0x10, 0x03, 0xFF, 0x01, 0x00, 0x04, 0xFF, 0x10 }), answers.front());
}

TEST_F(TaskControllerServerConnectedTest, AcknowledgeNamesTheCommandFromVersion4)
{
	connect(Version::SecondEditionDraft);
	EXPECT_EQ(Messages({ { 0x4D, 0x00, 0x07, 0x00, 0x01, 0xFF, 0xFF, 0xFF } }), answers_to({ 0x44, 0x00, 0x07, 0x00, 0x01, 0x00, 0x00, 0x00 }));

	connect(Version::SecondPublishedEdition);
	EXPECT_EQ(Messages({ { 0x4D, 0x00, 0x07, 0x00, 0x01, 0xF4, 0xFF, 0xFF } }), answers_to({ 0x44, 0x00, 0x07, 0x00, 0x01, 0x00, 0x00, 0x00 }));
}

TEST_F(TaskControllerServerConnectedTest, DeleteResponseHasErrorDetailsFromVersion4)
{
	connect(Version::SecondEditionDraft);
	server->failDeletions = true;
	// The first device descriptor message is also answered with a version request, ahead of the response
	auto answers = answers_to({ 0xA1, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
	ASSERT_FALSE(answers.empty());
	EXPECT_EQ(std::vector<std::uint8_t>({ 0xB1, 0x01, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF }), answers.back());

	connect(Version::SecondPublishedEdition);
	server->failDeletions = true;
	answers = answers_to({ 0xA1, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
	ASSERT_FALSE(answers.empty());
	EXPECT_EQ(std::vector<std::uint8_t>({ 0xB1, 0x01, 0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF }), answers.back());
}

TEST_F(TaskControllerServerConnectedTest, AcknowledgeWithoutAnActivePoolIsNotAnswered)
{
	connect(Version::SecondPublishedEdition);
	EXPECT_EQ(Messages(), answers_to({ 0x4D, 0x00, 0x07, 0x00, 0x00, 0xFA, 0xFF, 0xFF }));
}

TEST_F(TaskControllerServerConnectedTest, StatusNamesNoClientBeforeTheFirstCommand)
{
	connect(Version::SecondPublishedEdition);
	EXPECT_TRUE(server->send_status());

	const auto frames = read_sent_frames();
	ASSERT_EQ(1u, frames.size());
	EXPECT_EQ(0x00, frames.front().data[5]);
}

class TaskControllerClientServerTest : public AgIsoStackTestFixture
{
protected:
	void SetUp() override
	{
		AgIsoStackTestFixture::SetUp();
		// Earlier tests leave their plugins assigned, and an assigned channel refuses a new one
		CANHardwareInterface::set_number_of_can_channels(0);
		CANHardwareInterface::set_number_of_can_channels(2);
		CANHardwareInterface::assign_can_channel_frame_handler(0, std::make_shared<VirtualCANPlugin>("tc_client_server"));
		CANHardwareInterface::assign_can_channel_frame_handler(1, std::make_shared<VirtualCANPlugin>("tc_client_server"));
		CANHardwareInterface::start(false);
	}

	void TearDown() override
	{
		AgIsoStackTestFixture::TearDown();
		CANHardwareInterface::set_number_of_can_channels(0);
	}

	void wait_for_upload_results(std::size_t count, TaskControllerClient &client, DerivedTcServer &server)
	{
		wait_until([this, count]() { return results.size() >= count; }, client, server);
	}

	void wait_until(const std::function<bool()> &isDone, TaskControllerClient &client, DerivedTcServer &server)
	{
		constexpr std::uint32_t STEP_MS = 5;
		constexpr std::uint32_t LIMIT_MS = 60000;

		for (std::uint32_t elapsed = 0; (!isDone()) && (elapsed < LIMIT_MS); elapsed += STEP_MS)
		{
			time_source.update_for_ms(STEP_MS);
			client.update();
			server.update();
			// Each virtual channel receives on its own thread, which runs in real time
			std::this_thread::sleep_for(std::chrono::milliseconds(1));
		}
	}

	std::vector<TaskControllerClient::ObjectPoolUploadResult> results;
};

TEST_F(TaskControllerClientServerTest, AClientLearnsHowTheServerAnswered)
{
	const auto clientECU = test_helpers::claim_internal_control_function(0x2A, 0, time_source);
	const auto serverECU = test_helpers::claim_internal_control_function(0x2B, 1, time_source);
	const std::vector<NAMEFilter> serverFilters = {
		NAMEFilter(NAME::NAMEParameters::IdentityNumber, serverECU->get_NAME().get_identity_number()),
		NAMEFilter(NAME::NAMEParameters::EcuInstance, serverECU->get_NAME().get_ecu_instance())
	};
	const auto serverPartner = CANNetworkManager::CANNetwork.create_partnered_control_function(0, serverFilters);

	const auto pool = std::make_shared<DeviceDescriptorObjectPool>();
	ASSERT_TRUE(pool->add_device("Sprayer", "1.0", "1", "label01", { 'e', 'n', 0x50, 0x00, 0x55, 0x55, 0xFF }, {}, clientECU->get_NAME().get_full_name()));
	ASSERT_TRUE(pool->add_device_element("Sprayer", 0, 0, task_controller_object::DeviceElementObject::Type::Device, 1));
	ASSERT_TRUE(pool->add_device_process_data("Work state", 0x008D, NULL_OBJECT_ID, 0x01, 0x08, 2));

	DerivedTcServer server(serverECU, 1, 1, 1, TaskControllerOptions());
	// Without a language code the client waits six seconds for a language command that never comes
	server.get_language_command_interface().set_language_code("en");
	server.initialize();

	TaskControllerClient client(serverPartner, clientECU, nullptr);
	client.configure(pool, 1, 1, 1, false, false, false, false, false);
	client.get_object_pool_upload_result_event_dispatcher().add_listener([this](const TaskControllerClient::ObjectPoolUploadResult &result) { results.push_back(result); });
	client.initialize(false);

	wait_for_upload_results(1, client, server);
	ASSERT_EQ(1u, results.size());
	EXPECT_EQ(TaskControllerClient::ObjectPoolUploadResult::Outcome::Activated, results.at(0).outcome);
	EXPECT_TRUE(client.get_is_connected());

	EXPECT_TRUE(client.deactivate());
	wait_until([&client]() { return TaskControllerClient::StateMachineState::Disconnected == client.get_state(); }, client, server);
	EXPECT_TRUE(server.deactivated);
	EXPECT_EQ(TaskControllerClient::StateMachineState::Disconnected, client.get_state());

	server.failActivations = true;
	client.restart();

	wait_for_upload_results(2, client, server);
	ASSERT_EQ(2u, results.size());
	EXPECT_EQ(TaskControllerClient::ObjectPoolUploadResult::Outcome::ActivationRefused, results.at(1).outcome);
	EXPECT_EQ(0x01, results.at(1).errorCodes);
	EXPECT_EQ(0x02, results.at(1).objectPoolErrorCodes);
	EXPECT_EQ(1234, results.at(1).parentObjectID);
	EXPECT_EQ(789, results.at(1).faultyObjectID);
	EXPECT_FALSE(client.get_is_connected());
}
