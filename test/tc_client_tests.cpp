#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <functional>
#include <limits>
#include <thread>

#include "isobus/hardware_integration/can_hardware_interface.hpp"
#include "isobus/hardware_integration/virtual_can_plugin.hpp"
#include "isobus/isobus/can_network_manager.hpp"
#include "isobus/isobus/isobus_standard_data_description_indices.hpp"
#include "isobus/isobus/isobus_task_controller_client.hpp"
#include "isobus/isobus/isobus_virtual_terminal_client.hpp"
#include "isobus/utility/system_timing.hpp"

#include "helpers/control_function_helpers.hpp"
#include "helpers/messaging_helpers.hpp"
#include "helpers/test_fixture.hpp"

using namespace isobus;

class DerivedTestTCClient : public TaskControllerClient
{
public:
	using ProcessDataCommands = TaskControllerClient::ProcessDataCommands;

	DerivedTestTCClient(std::shared_ptr<PartneredControlFunction> partner, std::shared_ptr<InternalControlFunction> clientSource, std::shared_ptr<PartneredControlFunction> primaryVT = nullptr) :
	  TaskControllerClient(partner, clientSource, primaryVT) {
		  // Does nothing
	  };

	bool test_wrapper_send_working_set_master() const
	{
		return TaskControllerClient::send_working_set_master();
	}

	void test_wrapper_set_state(TaskControllerClient::StateMachineState newState)
	{
		TaskControllerClient::set_state(newState);
	}

	void test_wrapper_set_state(TaskControllerClient::StateMachineState newState, std::uint32_t timestamp_ms)
	{
		TaskControllerClient::set_state(newState, timestamp_ms);
	}

	TaskControllerClient::StateMachineState test_wrapper_get_state() const
	{
		return TaskControllerClient::get_state();
	}

	bool test_wrapper_send_version_request() const
	{
		return TaskControllerClient::send_version_request();
	}

	bool test_wrapper_send_request_version_response() const
	{
		return TaskControllerClient::send_request_version_response();
	}

	bool test_wrapper_send_request_structure_label() const
	{
		return TaskControllerClient::send_request_structure_label();
	}

	bool test_wrapper_send_request_localization_label() const
	{
		return TaskControllerClient::send_request_localization_label();
	}

	bool test_wrapper_send_delete_object_pool() const
	{
		return TaskControllerClient::send_delete_object_pool();
	}

	bool test_wrapper_send_pdack(std::uint16_t elementNumber, std::uint16_t ddi, ProcessDataCommands command, std::uint8_t errorCodes) const
	{
		return TaskControllerClient::send_pdack(elementNumber, ddi, command, errorCodes);
	}

	bool test_wrapper_send_value_command(std::uint16_t elementNumber, std::uint16_t ddi, std::uint32_t value) const
	{
		return TaskControllerClient::send_value_command(elementNumber, ddi, value);
	}

	bool test_wrapper_process_internal_object_pool_upload_callback(std::uint32_t callbackIndex,
	                                                               std::uint32_t bytesOffset,
	                                                               std::uint32_t numberOfBytesNeeded,
	                                                               std::uint8_t *chunkBuffer,
	                                                               void *parentPointer)
	{
		return TaskControllerClient::process_internal_object_pool_upload_callback(callbackIndex, bytesOffset, numberOfBytesNeeded, chunkBuffer, parentPointer);
	}

	void test_wrapper_process_tx_callback(std::uint32_t parameterGroupNumber,
	                                      std::uint32_t dataLength,
	                                      std::shared_ptr<InternalControlFunction> sourceControlFunction,
	                                      std::shared_ptr<ControlFunction> destinationControlFunction,
	                                      bool successful,
	                                      void *parentPointer)
	{
		TaskControllerClient::process_tx_callback(parameterGroupNumber, dataLength, sourceControlFunction, destinationControlFunction, successful, parentPointer);
	}

	bool test_wrapper_request_task_controller_identification() const
	{
		return TaskControllerClient::request_task_controller_identification();
	}

	void test_wrapper_process_labels_from_ddop()
	{
		TaskControllerClient::process_labels_from_ddop();
	}

	void test_wrapper_request_termination(std::uint32_t run)
	{
		TaskControllerClient::request_termination(run);
	}

	std::uint32_t test_wrapper_get_run_number() const
	{
		return TaskControllerClient::get_run_number();
	}

	bool test_wrapper_get_termination_requested() const
	{
		return TaskControllerClient::get_termination_requested();
	}

	void test_wrapper_process_rx_messages()
	{
		TaskControllerClient::process_rx_messages();
	}

	static const std::uint8_t testBinaryDDOP[];
};

class TaskControllerClientTest : public AgIsoStackTestFixture
{
	// Wrapper to give tests a more meaningful name - no content.
};

// clang-format off
// array size is 2356
// This is the binary version of the example program's DDOP when it gets serialized
const std::uint8_t DerivedTestTCClient::testBinaryDDOP[]  = {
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

TEST_F(TaskControllerClientTest, MessageEncoding)
{
	VirtualCANPlugin serverTC;
	serverTC.open();
	auto blankDDOP = std::make_shared<DeviceDescriptorObjectPool>();

	CANHardwareInterface::set_number_of_can_channels(1);
	CANHardwareInterface::assign_can_channel_frame_handler(0, std::make_shared<VirtualCANPlugin>());
	CANHardwareInterface::start(false);

	NAME clientNAME(0);
	clientNAME.set_industry_group(2);
	clientNAME.set_function_code(static_cast<std::uint8_t>(NAME::Function::RateControl));
	auto internalECU = test_helpers::claim_internal_control_function(0x84, 0, time_source);

	CANMessageFrame testFrame;

	std::uint32_t waitingTimestamp_ms = SystemTiming::get_timestamp_ms();

	while ((!internalECU->get_address_valid()) &&
	       (!SystemTiming::time_expired_ms(waitingTimestamp_ms, 2000)))
	{
		time_source.update_for_ms(50);
	}

	ASSERT_TRUE(internalECU->get_address_valid());

	std::vector<isobus::NAMEFilter> vtNameFilters;
	const isobus::NAMEFilter testFilter(isobus::NAME::NAMEParameters::FunctionCode, static_cast<std::uint8_t>(isobus::NAME::Function::TaskController));
	vtNameFilters.push_back(testFilter);

	CANNetworkManager::CANNetwork.update();

	auto tcPartner = test_helpers::force_claim_partnered_control_function(0xF7, 0);

	DerivedTestTCClient interfaceUnderTest(tcPartner, internalECU);

	EXPECT_EQ(tcPartner, interfaceUnderTest.get_partner_control_function());
	EXPECT_EQ(internalECU, interfaceUnderTest.get_internal_control_function());

	time_source.update_for_ms(50);

	// Get the virtual CAN plugin back to a known state
	while (!serverTC.get_queue_empty())
	{
		serverTC.read_frame(testFrame);
	}
	ASSERT_TRUE(serverTC.get_queue_empty());
	ASSERT_TRUE(tcPartner->get_address_valid());

	// Test Working Set Master Message
	ASSERT_TRUE(interfaceUnderTest.test_wrapper_send_working_set_master());

	time_source.update_for_ms(5);
	ASSERT_TRUE(serverTC.read_frame(testFrame));

	ASSERT_TRUE(testFrame.isExtendedFrame);
	ASSERT_EQ(testFrame.dataLength, 8);
	EXPECT_EQ(CANIdentifier(testFrame.identifier).get_parameter_group_number(), 0xFE0D);
	EXPECT_EQ(testFrame.data[0], 1); // 1 Working set member by default

	for (std::uint_fast8_t i = 1; i < 8; i++)
	{
		// Check Reserved Bytes
		ASSERT_EQ(testFrame.data[i], 0xFF);
	}

	// Test Version Request Message
	ASSERT_TRUE(interfaceUnderTest.test_wrapper_send_version_request());

	time_source.update_for_ms(5);
	ASSERT_TRUE(serverTC.read_frame(testFrame));

	ASSERT_TRUE(testFrame.isExtendedFrame);
	ASSERT_EQ(testFrame.dataLength, 8);
	EXPECT_EQ(CANIdentifier(testFrame.identifier).get_parameter_group_number(), 0xCB00);
	EXPECT_EQ(0x00, testFrame.data[0]);

	for (std::uint_fast8_t i = 1; i < 8; i++)
	{
		// Check Reserved Bytes
		ASSERT_EQ(testFrame.data[i], 0xFF);
	}

	// Test status message
	interfaceUnderTest.test_wrapper_set_state(TaskControllerClient::StateMachineState::SendStatusMessage);
	ASSERT_EQ(interfaceUnderTest.test_wrapper_get_state(), TaskControllerClient::StateMachineState::SendStatusMessage);
	interfaceUnderTest.update();
	time_source.update_for_ms(5);

	serverTC.read_frame(testFrame);

	ASSERT_TRUE(testFrame.isExtendedFrame);
	ASSERT_EQ(testFrame.dataLength, 8);
	EXPECT_EQ(CANIdentifier(testFrame.identifier).get_parameter_group_number(), 0xCB00);
	EXPECT_EQ(0xFF, testFrame.data[0]); // Mux
	EXPECT_EQ(0xFF, testFrame.data[1]); // Element number
	EXPECT_EQ(0xFF, testFrame.data[2]); // DDI
	EXPECT_EQ(0xFF, testFrame.data[3]); // DDI
	EXPECT_EQ(0x00, testFrame.data[4]); // Status
	EXPECT_EQ(0x00, testFrame.data[5]); // 0 Reserved
	EXPECT_EQ(0x00, testFrame.data[6]); // 0 Reserved
	EXPECT_EQ(0x00, testFrame.data[7]); // 0 Reserved

	// Test version response
	ASSERT_TRUE(interfaceUnderTest.test_wrapper_send_request_version_response());
	time_source.update_for_ms(5);
	serverTC.read_frame(testFrame);
	ASSERT_TRUE(testFrame.isExtendedFrame);
	ASSERT_EQ(testFrame.dataLength, 8);
	EXPECT_EQ(CANIdentifier(testFrame.identifier).get_parameter_group_number(), 0xCB00);
	EXPECT_EQ(0x10, testFrame.data[0]); // Mux
	EXPECT_EQ(0x04, testFrame.data[1]); // Version (4 - Second Edition)
	EXPECT_EQ(0xFF, testFrame.data[2]); // Must be 0xFF
	EXPECT_EQ(0x00, testFrame.data[3]); // Options
	EXPECT_EQ(0x00, testFrame.data[4]); // Must be zero
	EXPECT_EQ(0x00, testFrame.data[5]); // Booms
	EXPECT_EQ(0x00, testFrame.data[6]); // Sections
	EXPECT_EQ(0x00, testFrame.data[7]); // Channels

	interfaceUnderTest.test_wrapper_set_state(TaskControllerClient::StateMachineState::Disconnected);
	interfaceUnderTest.configure(blankDDOP, 1, 2, 3, true, true, true, true, true);
	ASSERT_TRUE(interfaceUnderTest.test_wrapper_send_request_version_response());
	time_source.update_for_ms(5);
	serverTC.read_frame(testFrame);

	ASSERT_TRUE(testFrame.isExtendedFrame);
	ASSERT_EQ(testFrame.dataLength, 8);
	EXPECT_EQ(CANIdentifier(testFrame.identifier).get_parameter_group_number(), 0xCB00);
	EXPECT_EQ(0x10, testFrame.data[0]); // Mux
	EXPECT_EQ(0x04, testFrame.data[1]); // Version (4 - Second Edition)
	EXPECT_EQ(0xFF, testFrame.data[2]); // Must be 0xFF
	EXPECT_EQ(0x1F, testFrame.data[3]); // Options
	EXPECT_EQ(0x00, testFrame.data[4]); // Must be zero
	EXPECT_EQ(0x01, testFrame.data[5]); // Booms
	EXPECT_EQ(0x02, testFrame.data[6]); // Sections
	EXPECT_EQ(0x03, testFrame.data[7]); // Channels

	// Test Request structure label
	ASSERT_TRUE(interfaceUnderTest.test_wrapper_send_request_structure_label());
	time_source.update_for_ms(5);
	serverTC.read_frame(testFrame);
	ASSERT_TRUE(testFrame.isExtendedFrame);
	ASSERT_EQ(testFrame.dataLength, 8);
	EXPECT_EQ(CANIdentifier(testFrame.identifier).get_parameter_group_number(), 0xCB00);
	EXPECT_EQ(0x01, testFrame.data[0]);
	for (std::uint_fast8_t i = 1; i < 7; i++)
	{
		EXPECT_EQ(0xFF, testFrame.data[i]);
	}

	// Test Request localization label
	ASSERT_TRUE(interfaceUnderTest.test_wrapper_send_request_localization_label());
	time_source.update_for_ms(5);
	serverTC.read_frame(testFrame);
	ASSERT_TRUE(testFrame.isExtendedFrame);
	ASSERT_EQ(testFrame.dataLength, 8);
	EXPECT_EQ(CANIdentifier(testFrame.identifier).get_parameter_group_number(), 0xCB00);
	EXPECT_EQ(0x21, testFrame.data[0]);
	for (std::uint_fast8_t i = 1; i < 7; i++)
	{
		EXPECT_EQ(0xFF, testFrame.data[i]);
	}

	// Test Delete Object Pool
	ASSERT_TRUE(interfaceUnderTest.test_wrapper_send_delete_object_pool());
	time_source.update_for_ms(5);
	serverTC.read_frame(testFrame);
	ASSERT_TRUE(testFrame.isExtendedFrame);
	ASSERT_EQ(testFrame.dataLength, 8);
	EXPECT_EQ(CANIdentifier(testFrame.identifier).get_parameter_group_number(), 0xCB00);
	EXPECT_EQ(0xA1, testFrame.data[0]);
	for (std::uint_fast8_t i = 1; i < 7; i++)
	{
		EXPECT_EQ(0xFF, testFrame.data[i]);
	}

	// Test PDACK
	ASSERT_TRUE(interfaceUnderTest.test_wrapper_send_pdack(47, 29, DerivedTestTCClient::ProcessDataCommands::SetValueAndAcknowledge, 0x04));
	time_source.update_for_ms(5);
	serverTC.read_frame(testFrame);
	ASSERT_TRUE(testFrame.isExtendedFrame);
	ASSERT_EQ(testFrame.dataLength, 8);
	EXPECT_EQ(CANIdentifier(testFrame.identifier).get_parameter_group_number(), 0xCB00);
	EXPECT_EQ(0xFD, testFrame.data[0]);
	EXPECT_EQ(0x02, testFrame.data[1]);
	EXPECT_EQ(0x1D, testFrame.data[2]);
	EXPECT_EQ(0x00, testFrame.data[3]);
	EXPECT_EQ(0x04, testFrame.data[4]);
	EXPECT_EQ(0xFF, testFrame.data[5]); // The TC version is not known yet
	EXPECT_EQ(0xFF, testFrame.data[6]);
	EXPECT_EQ(0xFF, testFrame.data[7]);

	// Test Value Command
	ASSERT_TRUE(interfaceUnderTest.test_wrapper_send_value_command(1234, 567, 8910));
	time_source.update_for_ms(5);
	serverTC.read_frame(testFrame);
	ASSERT_TRUE(testFrame.isExtendedFrame);
	ASSERT_EQ(testFrame.dataLength, 8);
	EXPECT_EQ(CANIdentifier(testFrame.identifier).get_parameter_group_number(), 0xCB00);
	EXPECT_EQ(0x23, testFrame.data[0]);
	EXPECT_EQ(0x4D, testFrame.data[1]);
	EXPECT_EQ(0x37, testFrame.data[2]);
	EXPECT_EQ(0x02, testFrame.data[3]);
	EXPECT_EQ(0xCE, testFrame.data[4]);
	EXPECT_EQ(0x22, testFrame.data[5]);
	EXPECT_EQ(0x00, testFrame.data[6]);
	EXPECT_EQ(0x00, testFrame.data[7]);

	// Test identify TC
	ASSERT_TRUE(interfaceUnderTest.test_wrapper_request_task_controller_identification());
	time_source.update_for_ms(5);
	serverTC.read_frame(testFrame);
	ASSERT_TRUE(testFrame.isExtendedFrame);
	ASSERT_EQ(testFrame.dataLength, 8);
	EXPECT_EQ(CANIdentifier(testFrame.identifier).get_parameter_group_number(), 0xCB00);
	EXPECT_EQ(0x20, testFrame.data[0]);
	EXPECT_EQ(0xFF, testFrame.data[1]);
	EXPECT_EQ(0xFF, testFrame.data[2]);
	EXPECT_EQ(0xFF, testFrame.data[3]);
	EXPECT_EQ(0xFF, testFrame.data[4]);
	EXPECT_EQ(0xFF, testFrame.data[5]);
	EXPECT_EQ(0xFF, testFrame.data[6]);
	EXPECT_EQ(0xFF, testFrame.data[7]);

	CANHardwareInterface::stop();
	CANHardwareInterface::set_number_of_can_channels(0);

	CANNetworkManager::CANNetwork.deactivate_control_function(tcPartner);
	CANNetworkManager::CANNetwork.deactivate_control_function(internalECU);
}

TEST_F(TaskControllerClientTest, BadPartnerDeathTest)
{
	NAME clientNAME(0);
	clientNAME.set_industry_group(2);
	clientNAME.set_function_code(static_cast<std::uint8_t>(NAME::Function::RateControl));
	auto internalECU = CANNetworkManager::CANNetwork.create_internal_control_function(clientNAME, 0, 0x81);
	DerivedTestTCClient interfaceUnderTest(nullptr, internalECU);
	ASSERT_FALSE(interfaceUnderTest.get_is_initialized());
	EXPECT_DEATH(interfaceUnderTest.initialize(false), "");

	CANNetworkManager::CANNetwork.deactivate_control_function(internalECU);
}

TEST_F(TaskControllerClientTest, BadICFDeathTest)
{
	std::vector<isobus::NAMEFilter> vtNameFilters;
	const isobus::NAMEFilter testFilter(isobus::NAME::NAMEParameters::FunctionCode, static_cast<std::uint8_t>(isobus::NAME::Function::TaskController));
	vtNameFilters.push_back(testFilter);

	auto tcPartner = CANNetworkManager::CANNetwork.create_partnered_control_function(0, vtNameFilters);
	DerivedTestTCClient interfaceUnderTest(tcPartner, nullptr);
	ASSERT_FALSE(interfaceUnderTest.get_is_initialized());
	EXPECT_DEATH(interfaceUnderTest.initialize(false), "");
	CANNetworkManager::CANNetwork.deactivate_control_function(tcPartner);
}

TEST_F(TaskControllerClientTest, BadBinaryPointerDDOPDeathTest)
{
	DerivedTestTCClient interfaceUnderTest(nullptr, nullptr);
	EXPECT_DEATH(interfaceUnderTest.configure(nullptr, 0, 6, 64, 32, false, false, false, false, false), "");
}

TEST_F(TaskControllerClientTest, BadBinaryPointerDDOPSizeDeathTest)
{
	DerivedTestTCClient interfaceUnderTest(nullptr, nullptr);
	EXPECT_DEATH(interfaceUnderTest.configure(DerivedTestTCClient::testBinaryDDOP, 0, 6, 64, 32, false, false, false, false, false), "");
}

TEST_F(TaskControllerClientTest, BadBinaryVectorDDOPSDeathTest)
{
	DerivedTestTCClient interfaceUnderTest(nullptr, nullptr);
	EXPECT_DEATH(interfaceUnderTest.configure(std::shared_ptr<std::vector<std::uint8_t>>(), 6, 64, 32, false, false, false, false, false), "");
}

TEST_F(TaskControllerClientTest, StateMachineTests)
{
	// Boilerplate...
	VirtualCANPlugin serverTC;
	serverTC.open();

	CANHardwareInterface::set_number_of_can_channels(1);
	CANHardwareInterface::assign_can_channel_frame_handler(0, std::make_shared<VirtualCANPlugin>());
	CANHardwareInterface::start(false);

	auto internalECU = test_helpers::claim_internal_control_function(0x83, 0, time_source);
	auto tcPartner = test_helpers::force_claim_partnered_control_function(0xF7, 0);

	DerivedTestTCClient interfaceUnderTest(tcPartner, internalECU);
	interfaceUnderTest.initialize(false);

	time_source.update_for_ms(50);

	// Get the virtual CAN plugin back to a known state
	CANMessageFrame testFrame = {};
	while (!serverTC.get_queue_empty())
	{
		serverTC.read_frame(testFrame);
	}
	ASSERT_TRUE(serverTC.get_queue_empty());
	ASSERT_TRUE(tcPartner->get_address_valid());

	// End boilerplate

	// Check initial state
	EXPECT_EQ(interfaceUnderTest.test_wrapper_get_state(), TaskControllerClient::StateMachineState::Disconnected);
	interfaceUnderTest.update();
	EXPECT_EQ(interfaceUnderTest.test_wrapper_get_state(), TaskControllerClient::StateMachineState::Disconnected);

	// Check Transition out of status message wait state
	interfaceUnderTest.test_wrapper_set_state(TaskControllerClient::StateMachineState::WaitForServerStatusMessage);
	EXPECT_EQ(interfaceUnderTest.test_wrapper_get_state(), TaskControllerClient::StateMachineState::WaitForServerStatusMessage);

	// Send a status message and confirm we move on to the next state.
	testFrame.identifier = 0x18CBFFF7;
	testFrame.data[0] = 0xFE; // Status mux
	testFrame.data[1] = 0xFF; // Element number, set to not available
	testFrame.data[2] = 0xFF; // DDI (N/A)
	testFrame.data[3] = 0xFF; // DDI (N/A)
	testFrame.data[4] = 0x01; // Status (task active)
	testFrame.data[5] = 0x00; // Command address
	testFrame.data[6] = 0x00; // Command
	testFrame.data[7] = 0xFF; // Reserved
	CANNetworkManager::CANNetwork.process_receive_can_message_frame(testFrame);
	CANNetworkManager::CANNetwork.update();
	interfaceUnderTest.test_wrapper_process_rx_messages();

	EXPECT_EQ(interfaceUnderTest.test_wrapper_get_state(), TaskControllerClient::StateMachineState::SendWorkingSetMaster);

	// Test Send Working Set Master State
	interfaceUnderTest.update();
	EXPECT_EQ(interfaceUnderTest.test_wrapper_get_state(), TaskControllerClient::StateMachineState::SendStatusMessage);

	// Test Request Language state
	interfaceUnderTest.test_wrapper_set_state(TaskControllerClient::StateMachineState::RequestLanguage);
	interfaceUnderTest.update();

	EXPECT_EQ(interfaceUnderTest.test_wrapper_get_state(), TaskControllerClient::StateMachineState::WaitForLanguageResponse);
	interfaceUnderTest.test_wrapper_set_state(TaskControllerClient::StateMachineState::WaitForLanguageResponse, 0);

	// Test wait for language response state
	testFrame.identifier = 0x18FE0FF7;
	testFrame.data[0] = 'e';
	testFrame.data[1] = 'n',
	testFrame.data[2] = 0x0F;
	testFrame.data[3] = 0x04;
	testFrame.data[4] = 0x5A;
	testFrame.data[5] = 0x04;
	testFrame.data[6] = 0xFF;
	testFrame.data[7] = 0xFF;
	CANNetworkManager::CANNetwork.process_receive_can_message_frame(testFrame);
	CANNetworkManager::CANNetwork.update();
	interfaceUnderTest.update();
	EXPECT_EQ(interfaceUnderTest.test_wrapper_get_state(), TaskControllerClient::StateMachineState::ProcessDDOP);

	// Test Version Response State
	interfaceUnderTest.test_wrapper_set_state(TaskControllerClient::StateMachineState::WaitForRequestVersionResponse);
	interfaceUnderTest.update();

	EXPECT_EQ(interfaceUnderTest.test_wrapper_get_state(), TaskControllerClient::StateMachineState::WaitForRequestVersionResponse);

	// Send the version response to the client as the TC server
	// Send a status message and confirm we move on to the next state.
	testFrame.identifier = 0x18CB83F7;
	testFrame.data[0] = 0x10; // Mux
	testFrame.data[1] = 0x04; // Version number (Version 4)
	testFrame.data[2] = 0xFF; // Max boot time (Not available)
	testFrame.data[3] = 0x1F; // Supports all options
	testFrame.data[4] = 0x00; // Reserved options = 0
	testFrame.data[5] = 0x01; // Number of booms for section control (1)
	testFrame.data[6] = 0x20; // Number of sections for section control (32)
	testFrame.data[7] = 0x10; // Number channels for position based control (16)
	CANNetworkManager::CANNetwork.process_receive_can_message_frame(testFrame);

	CANNetworkManager::CANNetwork.update();
	interfaceUnderTest.test_wrapper_process_rx_messages();

	// Test the values parsed in this state machine state
	EXPECT_EQ(TaskControllerClient::StateMachineState::WaitForRequestVersionFromServer, interfaceUnderTest.test_wrapper_get_state());
	EXPECT_EQ(TaskControllerClient::Version::SecondPublishedEdition, interfaceUnderTest.get_connected_tc_version());
	EXPECT_EQ(0xFF, interfaceUnderTest.get_connected_tc_max_boot_time());
	EXPECT_EQ(true, interfaceUnderTest.get_connected_tc_option_supported(TaskControllerClient::ServerOptions::SupportsDocumentation));
	EXPECT_EQ(true, interfaceUnderTest.get_connected_tc_option_supported(TaskControllerClient::ServerOptions::SupportsImplementSectionControlFunctionality));
	EXPECT_EQ(true, interfaceUnderTest.get_connected_tc_option_supported(TaskControllerClient::ServerOptions::SupportsPeerControlAssignment));
	EXPECT_EQ(true, interfaceUnderTest.get_connected_tc_option_supported(TaskControllerClient::ServerOptions::SupportsTCGEOWithPositionBasedControl));
	EXPECT_EQ(true, interfaceUnderTest.get_connected_tc_option_supported(TaskControllerClient::ServerOptions::SupportsTCGEOWithoutPositionBasedControl));
	EXPECT_EQ(false, interfaceUnderTest.get_connected_tc_option_supported(TaskControllerClient::ServerOptions::ReservedOption1));
	EXPECT_EQ(false, interfaceUnderTest.get_connected_tc_option_supported(TaskControllerClient::ServerOptions::ReservedOption2));
	EXPECT_EQ(false, interfaceUnderTest.get_connected_tc_option_supported(TaskControllerClient::ServerOptions::ReservedOption3));
	EXPECT_EQ(1, interfaceUnderTest.get_connected_tc_number_booms_supported());
	EXPECT_EQ(32, interfaceUnderTest.get_connected_tc_number_sections_supported());
	EXPECT_EQ(16, interfaceUnderTest.get_connected_tc_number_channels_supported());

	// Test Status Message State
	interfaceUnderTest.test_wrapper_set_state(TaskControllerClient::StateMachineState::SendStatusMessage);
	EXPECT_EQ(interfaceUnderTest.test_wrapper_get_state(), TaskControllerClient::StateMachineState::SendStatusMessage);
	interfaceUnderTest.update();
	EXPECT_EQ(interfaceUnderTest.test_wrapper_get_state(), TaskControllerClient::StateMachineState::RequestVersion);

	// Test transition to disconnect from NACK
	// Send a NACK
	testFrame.identifier = 0x18E883F7;
	testFrame.data[0] = 0x01; // N-ACK
	testFrame.data[1] = 0xFF;
	testFrame.data[2] = 0xFF;
	testFrame.data[3] = 0xFF;
	testFrame.data[4] = 0x83; // Address
	testFrame.data[5] = 0x00; // PGN
	testFrame.data[6] = 0xCB; // PGN
	testFrame.data[7] = 0x00; // PGN
	CANNetworkManager::CANNetwork.process_receive_can_message_frame(testFrame);
	CANNetworkManager::CANNetwork.update();
	interfaceUnderTest.test_wrapper_process_rx_messages();
	EXPECT_EQ(interfaceUnderTest.test_wrapper_get_state(), TaskControllerClient::StateMachineState::Disconnected);

	// Test send structure request state
	interfaceUnderTest.test_wrapper_set_state(TaskControllerClient::StateMachineState::RequestStructureLabel);
	EXPECT_EQ(interfaceUnderTest.test_wrapper_get_state(), TaskControllerClient::StateMachineState::RequestStructureLabel);
	interfaceUnderTest.update();
	EXPECT_EQ(interfaceUnderTest.test_wrapper_get_state(), TaskControllerClient::StateMachineState::WaitForStructureLabelResponse);

	// Test send localization request state
	interfaceUnderTest.test_wrapper_set_state(TaskControllerClient::StateMachineState::RequestLocalizationLabel);
	EXPECT_EQ(interfaceUnderTest.test_wrapper_get_state(), TaskControllerClient::StateMachineState::RequestLocalizationLabel);
	interfaceUnderTest.update();
	EXPECT_EQ(interfaceUnderTest.test_wrapper_get_state(), TaskControllerClient::StateMachineState::WaitForLocalizationLabelResponse);

	// Test send delete object pool states
	interfaceUnderTest.test_wrapper_set_state(TaskControllerClient::StateMachineState::SendDeleteObjectPool);
	EXPECT_EQ(interfaceUnderTest.test_wrapper_get_state(), TaskControllerClient::StateMachineState::SendDeleteObjectPool);
	interfaceUnderTest.update();
	EXPECT_EQ(interfaceUnderTest.test_wrapper_get_state(), TaskControllerClient::StateMachineState::WaitForDeleteObjectPoolResponse);
	// Send a response
	testFrame.identifier = 0x18CB83F7;
	testFrame.data[0] = 0xB1; // Mux
	testFrame.data[1] = 0xFF; // Ambigious
	testFrame.data[2] = 0xFF; // Ambigious
	testFrame.data[3] = 0xFF; // error details are not available
	testFrame.data[4] = 0xFF; // Reserved
	testFrame.data[5] = 0xFF; // Reserved
	testFrame.data[6] = 0xFF; // Reserved
	testFrame.data[7] = 0xFF; // Reserved
	CANNetworkManager::CANNetwork.process_receive_can_message_frame(testFrame);
	CANNetworkManager::CANNetwork.update();
	interfaceUnderTest.test_wrapper_process_rx_messages();
	EXPECT_EQ(interfaceUnderTest.test_wrapper_get_state(), TaskControllerClient::StateMachineState::SendRequestTransferObjectPool);

	// Test send activate object pool state
	interfaceUnderTest.test_wrapper_set_state(TaskControllerClient::StateMachineState::SendObjectPoolActivate);
	EXPECT_EQ(interfaceUnderTest.test_wrapper_get_state(), TaskControllerClient::StateMachineState::SendObjectPoolActivate);
	interfaceUnderTest.update();
	EXPECT_EQ(interfaceUnderTest.test_wrapper_get_state(), TaskControllerClient::StateMachineState::WaitForObjectPoolActivateResponse);

	// Test send deactivate object pool state
	interfaceUnderTest.test_wrapper_set_state(TaskControllerClient::StateMachineState::DeactivateObjectPool);
	EXPECT_EQ(interfaceUnderTest.test_wrapper_get_state(), TaskControllerClient::StateMachineState::DeactivateObjectPool);
	interfaceUnderTest.update();
	EXPECT_EQ(interfaceUnderTest.test_wrapper_get_state(), TaskControllerClient::StateMachineState::WaitForObjectPoolDeactivateResponse);

	// Test task state when not connected
	EXPECT_EQ(false, interfaceUnderTest.get_is_task_active());

	// Test Connected State
	interfaceUnderTest.test_wrapper_set_state(TaskControllerClient::StateMachineState::Connected);
	EXPECT_EQ(interfaceUnderTest.test_wrapper_get_state(), TaskControllerClient::StateMachineState::Connected);
	EXPECT_EQ(true, interfaceUnderTest.get_is_connected());
	EXPECT_EQ(true, interfaceUnderTest.get_is_task_active());

	// Test WaitForRequestVersionFromServer State
	interfaceUnderTest.test_wrapper_set_state(TaskControllerClient::StateMachineState::WaitForRequestVersionFromServer);
	EXPECT_EQ(interfaceUnderTest.test_wrapper_get_state(), TaskControllerClient::StateMachineState::WaitForRequestVersionFromServer);
	// Send a request for version
	testFrame.identifier = 0x18CB83F7;
	testFrame.data[0] = 0x00; // Mux
	testFrame.data[1] = 0xFF; // Reserved
	testFrame.data[2] = 0xFF; // Reserved
	testFrame.data[3] = 0xFF; // Reserved
	testFrame.data[4] = 0xFF; // Reserved
	testFrame.data[5] = 0xFF; // Reserved
	testFrame.data[6] = 0xFF; // Reserved
	testFrame.data[7] = 0xFF; // Reserved
	CANNetworkManager::CANNetwork.process_receive_can_message_frame(testFrame);
	CANNetworkManager::CANNetwork.update();
	interfaceUnderTest.test_wrapper_process_rx_messages();
	EXPECT_EQ(interfaceUnderTest.test_wrapper_get_state(), TaskControllerClient::StateMachineState::SendRequestVersionResponse);
	// Test strange technical command doesn't change the state
	interfaceUnderTest.test_wrapper_set_state(TaskControllerClient::StateMachineState::WaitForRequestVersionFromServer);
	EXPECT_EQ(interfaceUnderTest.test_wrapper_get_state(), TaskControllerClient::StateMachineState::WaitForRequestVersionFromServer);
	// Send a request for version
	testFrame.identifier = 0x18CB83F7;
	testFrame.data[0] = 0x40; // Mux
	testFrame.data[1] = 0xFF; // Reserved
	testFrame.data[2] = 0xFF; // Reserved
	testFrame.data[3] = 0xFF; // Reserved
	testFrame.data[4] = 0xFF; // Reserved
	testFrame.data[5] = 0xFF; // Reserved
	testFrame.data[6] = 0xFF; // Reserved
	testFrame.data[7] = 0xFF; // Reserved
	CANNetworkManager::CANNetwork.process_receive_can_message_frame(testFrame);
	CANNetworkManager::CANNetwork.update();
	interfaceUnderTest.test_wrapper_process_rx_messages();
	EXPECT_EQ(interfaceUnderTest.test_wrapper_get_state(), TaskControllerClient::StateMachineState::WaitForRequestVersionFromServer);

	// Test WaitForStructureLabelResponse State
	interfaceUnderTest.test_wrapper_set_state(TaskControllerClient::StateMachineState::WaitForStructureLabelResponse);
	EXPECT_EQ(interfaceUnderTest.test_wrapper_get_state(), TaskControllerClient::StateMachineState::WaitForStructureLabelResponse);
	// Send a request for version
	testFrame.identifier = 0x18CB83F7;
	testFrame.data[0] = 0x11; // Mux
	testFrame.data[1] = 0xFF; // No Label
	testFrame.data[2] = 0xFF; // No Label
	testFrame.data[3] = 0xFF; // No Label
	testFrame.data[4] = 0xFF; // No Label
	testFrame.data[5] = 0xFF; // No Label
	testFrame.data[6] = 0xFF; // No Label
	testFrame.data[7] = 0xFF; // No Label
	CANNetworkManager::CANNetwork.process_receive_can_message_frame(testFrame);
	CANNetworkManager::CANNetwork.update();
	interfaceUnderTest.test_wrapper_process_rx_messages();
	EXPECT_EQ(interfaceUnderTest.test_wrapper_get_state(), TaskControllerClient::StateMachineState::SendRequestTransferObjectPool);

	// Need a DDOP to test some states...
	auto testDDOP = std::make_shared<DeviceDescriptorObjectPool>();
	ASSERT_NE(nullptr, testDDOP);

	// Make a test pool, don't care about our ISO NAME, Localization label, or extended structure label for this test
	// Set up device
	interfaceUnderTest.test_wrapper_set_state(TaskControllerClient::StateMachineState::Disconnected);
	ASSERT_EQ(true, testDDOP->add_device("AgIsoStack++ UnitTest", "1.0.0", "123", "I++1.0", { 0x01 }, std::vector<std::uint8_t>(), 0));
	ASSERT_EQ(true, testDDOP->add_device_element("Device", 0, 0, task_controller_object::DeviceElementObject::Type::Device, 1));
	interfaceUnderTest.configure(testDDOP, 6, 64, 32, false, false, false, false, false);
	interfaceUnderTest.update();

	// Now try it with a valid structure label
	interfaceUnderTest.test_wrapper_set_state(TaskControllerClient::StateMachineState::WaitForStructureLabelResponse);
	EXPECT_EQ(interfaceUnderTest.test_wrapper_get_state(), TaskControllerClient::StateMachineState::WaitForStructureLabelResponse);
	// Send a structure label
	testFrame.identifier = 0x18CB83F7;
	testFrame.data[0] = 0x11; // Mux
	testFrame.data[1] = 0x04; // A valid label technically
	testFrame.data[2] = 0xFF;
	testFrame.data[3] = 0xFF;
	testFrame.data[4] = 0xFF;
	testFrame.data[5] = 0xFF;
	testFrame.data[6] = 0xFF;
	testFrame.data[7] = 0xFF;
	CANNetworkManager::CANNetwork.process_receive_can_message_frame(testFrame);
	CANNetworkManager::CANNetwork.update();
	interfaceUnderTest.test_wrapper_process_rx_messages();
	EXPECT_EQ(interfaceUnderTest.test_wrapper_get_state(), TaskControllerClient::StateMachineState::SendDeleteObjectPool);

	// Now try it with a matching structure label
	interfaceUnderTest.test_wrapper_set_state(TaskControllerClient::StateMachineState::WaitForStructureLabelResponse);
	EXPECT_EQ(interfaceUnderTest.test_wrapper_get_state(), TaskControllerClient::StateMachineState::WaitForStructureLabelResponse);
	interfaceUnderTest.test_wrapper_process_labels_from_ddop();
	// Send a structure label
	testFrame.identifier = 0x18CB83F7;
	testFrame.data[0] = 0x11; // Mux
	testFrame.data[1] = 'I';
	testFrame.data[2] = '+';
	testFrame.data[3] = '+';
	testFrame.data[4] = '1';
	testFrame.data[5] = '.';
	testFrame.data[6] = '0';
	testFrame.data[7] = ' ';
	CANNetworkManager::CANNetwork.process_receive_can_message_frame(testFrame);
	CANNetworkManager::CANNetwork.update();
	interfaceUnderTest.test_wrapper_process_rx_messages();
	EXPECT_EQ(interfaceUnderTest.test_wrapper_get_state(), TaskControllerClient::StateMachineState::RequestLocalizationLabel);

	// Test structure label with binary DDOP
	interfaceUnderTest.test_wrapper_set_state(TaskControllerClient::StateMachineState::Disconnected);
	EXPECT_EQ(interfaceUnderTest.test_wrapper_get_state(), TaskControllerClient::StateMachineState::Disconnected);
	interfaceUnderTest.configure(DerivedTestTCClient::testBinaryDDOP, sizeof(DerivedTestTCClient::testBinaryDDOP), 32, 32, 32, true, true, true, true, true);
	interfaceUnderTest.update();
	EXPECT_EQ(interfaceUnderTest.test_wrapper_get_state(), TaskControllerClient::StateMachineState::WaitForStartUpDelay);
	interfaceUnderTest.test_wrapper_set_state(TaskControllerClient::StateMachineState::WaitForStructureLabelResponse);
	EXPECT_EQ(interfaceUnderTest.test_wrapper_get_state(), TaskControllerClient::StateMachineState::WaitForStructureLabelResponse);
	interfaceUnderTest.test_wrapper_process_labels_from_ddop();
	testFrame.identifier = 0x18CB83F7;
	testFrame.data[0] = 0x11; // Mux
	testFrame.data[1] = 'I';
	testFrame.data[2] = '+';
	testFrame.data[3] = '+';
	testFrame.data[4] = '1';
	testFrame.data[5] = '.';
	testFrame.data[6] = '0';
	testFrame.data[7] = ' ';
	CANNetworkManager::CANNetwork.process_receive_can_message_frame(testFrame);
	CANNetworkManager::CANNetwork.update();
	interfaceUnderTest.test_wrapper_process_rx_messages();
	EXPECT_EQ(interfaceUnderTest.test_wrapper_get_state(), TaskControllerClient::StateMachineState::RequestLocalizationLabel);

	// Test Begin transfer DDOP state with the binary DDOP
	interfaceUnderTest.test_wrapper_set_state(TaskControllerClient::StateMachineState::BeginTransferDDOP);
	EXPECT_EQ(interfaceUnderTest.test_wrapper_get_state(), TaskControllerClient::StateMachineState::BeginTransferDDOP);
	EXPECT_NO_THROW(interfaceUnderTest.update());
	EXPECT_EQ(interfaceUnderTest.test_wrapper_get_state(), TaskControllerClient::StateMachineState::WaitForDDOPTransfer);

	// The TC aborts the upload. Left open, it would outlive this client.
	CANNetworkManager::CANNetwork.process_receive_can_message_frame(test_helpers::create_message_frame_raw(0x1CC883F7, { 0xFF, 0x01, 0xFF, 0xFF, 0xFF, 0x00, 0xCB, 0x00 }));
	CANNetworkManager::CANNetwork.update();
	EXPECT_EQ(interfaceUnderTest.test_wrapper_get_state(), TaskControllerClient::StateMachineState::Disconnected);

	// Pretend we got connected, and simulate replacing the DDOP. Should leave the connected state to
	// process the DDOP again.
	interfaceUnderTest.test_wrapper_set_state(TaskControllerClient::StateMachineState::Connected);
	EXPECT_EQ(interfaceUnderTest.test_wrapper_get_state(), TaskControllerClient::StateMachineState::Connected);
	interfaceUnderTest.reupload_device_descriptor_object_pool(DerivedTestTCClient::testBinaryDDOP, sizeof(DerivedTestTCClient::testBinaryDDOP));
	EXPECT_NE(interfaceUnderTest.test_wrapper_get_state(), TaskControllerClient::StateMachineState::Connected);
	interfaceUnderTest.update();

	// And one more time for a vector
	auto testVectorDDOP = std::make_shared<std::vector<std::uint8_t>>(DerivedTestTCClient::testBinaryDDOP, DerivedTestTCClient::testBinaryDDOP + sizeof(DerivedTestTCClient::testBinaryDDOP));
	interfaceUnderTest.test_wrapper_set_state(TaskControllerClient::StateMachineState::Connected);
	EXPECT_EQ(interfaceUnderTest.test_wrapper_get_state(), TaskControllerClient::StateMachineState::Connected);
	interfaceUnderTest.reupload_device_descriptor_object_pool(testVectorDDOP);
	EXPECT_NE(interfaceUnderTest.test_wrapper_get_state(), TaskControllerClient::StateMachineState::Connected);
	interfaceUnderTest.update();

	// Test the same conditions with a binary DDOP
	interfaceUnderTest.test_wrapper_set_state(TaskControllerClient::StateMachineState::Connected);
	EXPECT_EQ(interfaceUnderTest.test_wrapper_get_state(), TaskControllerClient::StateMachineState::Connected);
	interfaceUnderTest.reupload_device_descriptor_object_pool(testDDOP);
	EXPECT_NE(interfaceUnderTest.test_wrapper_get_state(), TaskControllerClient::StateMachineState::Connected);
	interfaceUnderTest.update();

	// Cleanup
	interfaceUnderTest.test_wrapper_set_state(TaskControllerClient::StateMachineState::Disconnected);
	EXPECT_EQ(interfaceUnderTest.test_wrapper_get_state(), TaskControllerClient::StateMachineState::Disconnected);

	// Test with a vector binary ddop, this time using the process DDOP state to run process_labels_from_ddop
	auto ddopVector = std::make_shared<std::vector<std::uint8_t>>();
	ddopVector->resize(sizeof(DerivedTestTCClient::testBinaryDDOP));
	memcpy(ddopVector->data(), DerivedTestTCClient::testBinaryDDOP, sizeof(DerivedTestTCClient::testBinaryDDOP));
	interfaceUnderTest.test_wrapper_set_state(TaskControllerClient::StateMachineState::Disconnected);
	EXPECT_EQ(interfaceUnderTest.test_wrapper_get_state(), TaskControllerClient::StateMachineState::Disconnected);
	interfaceUnderTest.configure(ddopVector, 32, 32, 32, true, true, true, true, true);
	interfaceUnderTest.update();
	EXPECT_EQ(interfaceUnderTest.test_wrapper_get_state(), TaskControllerClient::StateMachineState::WaitForStartUpDelay);
	interfaceUnderTest.test_wrapper_set_state(TaskControllerClient::StateMachineState::ProcessDDOP);
	EXPECT_EQ(interfaceUnderTest.test_wrapper_get_state(), TaskControllerClient::StateMachineState::ProcessDDOP);
	interfaceUnderTest.update();
	interfaceUnderTest.test_wrapper_set_state(TaskControllerClient::StateMachineState::WaitForStructureLabelResponse);
	EXPECT_EQ(interfaceUnderTest.test_wrapper_get_state(), TaskControllerClient::StateMachineState::WaitForStructureLabelResponse);
	testFrame.identifier = 0x18CB83F7;
	testFrame.data[0] = 0x11; // Mux
	testFrame.data[1] = 'I';
	testFrame.data[2] = '+';
	testFrame.data[3] = '+';
	testFrame.data[4] = '1';
	testFrame.data[5] = '.';
	testFrame.data[6] = '0';
	testFrame.data[7] = ' ';
	CANNetworkManager::CANNetwork.process_receive_can_message_frame(testFrame);
	CANNetworkManager::CANNetwork.update();
	interfaceUnderTest.test_wrapper_process_rx_messages();
	EXPECT_EQ(interfaceUnderTest.test_wrapper_get_state(), TaskControllerClient::StateMachineState::RequestLocalizationLabel);
	// Cleanup
	interfaceUnderTest.test_wrapper_set_state(TaskControllerClient::StateMachineState::Disconnected);
	EXPECT_EQ(interfaceUnderTest.test_wrapper_get_state(), TaskControllerClient::StateMachineState::Disconnected);
	interfaceUnderTest.configure(testDDOP, 6, 64, 32, false, false, false, false, false);

	// Test wait for localization label response
	interfaceUnderTest.test_wrapper_set_state(TaskControllerClient::StateMachineState::WaitForLocalizationLabelResponse);
	EXPECT_EQ(interfaceUnderTest.test_wrapper_get_state(), TaskControllerClient::StateMachineState::WaitForLocalizationLabelResponse);
	interfaceUnderTest.update();
	EXPECT_EQ(interfaceUnderTest.test_wrapper_get_state(), TaskControllerClient::StateMachineState::WaitForLocalizationLabelResponse);
	// Send a localization label
	testFrame.identifier = 0x18CB83F7;
	testFrame.data[0] = 0x31; // Mux
	testFrame.data[1] = 0xFF; // A bad label, since all 0xFFs
	testFrame.data[2] = 0xFF;
	testFrame.data[3] = 0xFF;
	testFrame.data[4] = 0xFF;
	testFrame.data[5] = 0xFF;
	testFrame.data[6] = 0xFF;
	testFrame.data[7] = 0xFF;
	CANNetworkManager::CANNetwork.process_receive_can_message_frame(testFrame);
	CANNetworkManager::CANNetwork.update();
	interfaceUnderTest.test_wrapper_process_rx_messages();
	EXPECT_EQ(interfaceUnderTest.test_wrapper_get_state(), TaskControllerClient::StateMachineState::SendRequestTransferObjectPool);
	interfaceUnderTest.test_wrapper_set_state(TaskControllerClient::StateMachineState::WaitForLocalizationLabelResponse);
	EXPECT_EQ(interfaceUnderTest.test_wrapper_get_state(), TaskControllerClient::StateMachineState::WaitForLocalizationLabelResponse);
	interfaceUnderTest.update();
	EXPECT_EQ(interfaceUnderTest.test_wrapper_get_state(), TaskControllerClient::StateMachineState::WaitForLocalizationLabelResponse);
	// Send a localization label that doesn't match the stored one
	testFrame.identifier = 0x18CB83F7;
	testFrame.data[0] = 0x31; // Mux
	testFrame.data[1] = 0x01; // A valid label
	testFrame.data[2] = 0xFF;
	testFrame.data[3] = 0xFF;
	testFrame.data[4] = 0xFF;
	testFrame.data[5] = 0xFF;
	testFrame.data[6] = 0xFF;
	testFrame.data[7] = 0xFF;
	CANNetworkManager::CANNetwork.process_receive_can_message_frame(testFrame);
	CANNetworkManager::CANNetwork.update();
	interfaceUnderTest.test_wrapper_process_rx_messages();
	EXPECT_EQ(interfaceUnderTest.test_wrapper_get_state(), TaskControllerClient::StateMachineState::SendDeleteObjectPool);
	interfaceUnderTest.test_wrapper_set_state(TaskControllerClient::StateMachineState::WaitForLocalizationLabelResponse);
	EXPECT_EQ(interfaceUnderTest.test_wrapper_get_state(), TaskControllerClient::StateMachineState::WaitForLocalizationLabelResponse);
	interfaceUnderTest.update();
	EXPECT_EQ(interfaceUnderTest.test_wrapper_get_state(), TaskControllerClient::StateMachineState::WaitForLocalizationLabelResponse);
	interfaceUnderTest.test_wrapper_process_labels_from_ddop();
	// Send a localization label that does match the stored one
	testFrame.identifier = 0x18CB83F7;
	testFrame.data[0] = 0x31; // Mux
	testFrame.data[1] = 0x01; // A matching label
	testFrame.data[2] = 0x00;
	testFrame.data[3] = 0x00;
	testFrame.data[4] = 0x00;
	testFrame.data[5] = 0x00;
	testFrame.data[6] = 0x00;
	testFrame.data[7] = 0xFF;
	CANNetworkManager::CANNetwork.process_receive_can_message_frame(testFrame);
	CANNetworkManager::CANNetwork.update();
	interfaceUnderTest.test_wrapper_process_rx_messages();
	EXPECT_EQ(interfaceUnderTest.test_wrapper_get_state(), TaskControllerClient::StateMachineState::SendObjectPoolActivate);

	interfaceUnderTest.test_wrapper_set_state(TaskControllerClient::StateMachineState::WaitForDDOPTransfer);
	EXPECT_EQ(interfaceUnderTest.test_wrapper_get_state(), TaskControllerClient::StateMachineState::WaitForDDOPTransfer);
	CANNetworkManager::CANNetwork.update();
	EXPECT_EQ(interfaceUnderTest.test_wrapper_get_state(), TaskControllerClient::StateMachineState::WaitForDDOPTransfer);
	// Check ddop transfer callback
	interfaceUnderTest.test_wrapper_process_tx_callback(0xCB00, 8, nullptr, std::dynamic_pointer_cast<ControlFunction>(tcPartner), false, &interfaceUnderTest);
	// In this case it should be disconnected because we passed in false.
	EXPECT_EQ(interfaceUnderTest.test_wrapper_get_state(), TaskControllerClient::StateMachineState::Disconnected);

	interfaceUnderTest.test_wrapper_set_state(TaskControllerClient::StateMachineState::WaitForDDOPTransfer);
	EXPECT_EQ(interfaceUnderTest.test_wrapper_get_state(), TaskControllerClient::StateMachineState::WaitForDDOPTransfer);
	CANNetworkManager::CANNetwork.update();
	EXPECT_EQ(interfaceUnderTest.test_wrapper_get_state(), TaskControllerClient::StateMachineState::WaitForDDOPTransfer);
	// Check ddop transfer callback
	interfaceUnderTest.test_wrapper_process_tx_callback(0xCB00, 8, nullptr, std::dynamic_pointer_cast<ControlFunction>(tcPartner), true, &interfaceUnderTest);
	// In this case it should be disconnected because we passed in false.
	EXPECT_EQ(interfaceUnderTest.test_wrapper_get_state(), TaskControllerClient::StateMachineState::WaitForObjectPoolTransferResponse);

	// Test wait for object pool transfer response
	interfaceUnderTest.test_wrapper_set_state(TaskControllerClient::StateMachineState::WaitForObjectPoolTransferResponse);
	EXPECT_EQ(interfaceUnderTest.test_wrapper_get_state(), TaskControllerClient::StateMachineState::WaitForObjectPoolTransferResponse);
	// Send a response with good data
	testFrame.identifier = 0x18CB83F7;
	testFrame.data[0] = 0x71; // Mux
	testFrame.data[1] = 0x00;
	testFrame.data[2] = 0xFF;
	testFrame.data[3] = 0xFF;
	testFrame.data[4] = 0xFF;
	testFrame.data[5] = 0xFF;
	testFrame.data[6] = 0xFF;
	testFrame.data[7] = 0xFF;
	CANNetworkManager::CANNetwork.process_receive_can_message_frame(testFrame);
	CANNetworkManager::CANNetwork.update();
	interfaceUnderTest.test_wrapper_process_rx_messages();
	EXPECT_EQ(interfaceUnderTest.test_wrapper_get_state(), TaskControllerClient::StateMachineState::SendObjectPoolActivate);

	interfaceUnderTest.test_wrapper_set_state(TaskControllerClient::StateMachineState::WaitForObjectPoolTransferResponse);
	EXPECT_EQ(interfaceUnderTest.test_wrapper_get_state(), TaskControllerClient::StateMachineState::WaitForObjectPoolTransferResponse);
	// Send a response with bad data
	testFrame.identifier = 0x18CB83F7;
	testFrame.data[0] = 0x71; // Mux
	testFrame.data[1] = 0x01; // Ran out of memory!
	CANNetworkManager::CANNetwork.process_receive_can_message_frame(testFrame);
	CANNetworkManager::CANNetwork.update();
	interfaceUnderTest.test_wrapper_process_rx_messages();
	EXPECT_NE(interfaceUnderTest.test_wrapper_get_state(), TaskControllerClient::StateMachineState::SendObjectPoolActivate);
	interfaceUnderTest.initialize(false); // Fix the interface after terminate was called

	// Test wait for request object pool transfer response
	interfaceUnderTest.test_wrapper_set_state(TaskControllerClient::StateMachineState::WaitForRequestTransferObjectPoolResponse);
	EXPECT_EQ(interfaceUnderTest.test_wrapper_get_state(), TaskControllerClient::StateMachineState::WaitForRequestTransferObjectPoolResponse);
	// Send a response with good data
	testFrame.identifier = 0x18CB83F7;
	testFrame.data[0] = 0x51; // Mux
	testFrame.data[1] = 0x00;
	CANNetworkManager::CANNetwork.process_receive_can_message_frame(testFrame);
	CANNetworkManager::CANNetwork.update();
	interfaceUnderTest.test_wrapper_process_rx_messages();
	EXPECT_EQ(interfaceUnderTest.test_wrapper_get_state(), TaskControllerClient::StateMachineState::BeginTransferDDOP);

	interfaceUnderTest.test_wrapper_set_state(TaskControllerClient::StateMachineState::WaitForRequestTransferObjectPoolResponse);
	EXPECT_EQ(interfaceUnderTest.test_wrapper_get_state(), TaskControllerClient::StateMachineState::WaitForRequestTransferObjectPoolResponse);
	// Send a response with bad data
	testFrame.identifier = 0x18CB83F7;
	testFrame.data[0] = 0x51; // Mux
	testFrame.data[1] = 0x01; // Not enough memory!
	CANNetworkManager::CANNetwork.process_receive_can_message_frame(testFrame);
	CANNetworkManager::CANNetwork.update();
	interfaceUnderTest.test_wrapper_process_rx_messages();
	EXPECT_NE(interfaceUnderTest.test_wrapper_get_state(), TaskControllerClient::StateMachineState::BeginTransferDDOP);
	interfaceUnderTest.initialize(false); // Fix the interface after terminate was called

	interfaceUnderTest.test_wrapper_set_state(TaskControllerClient::StateMachineState::SendRequestVersionResponse);
	EXPECT_EQ(interfaceUnderTest.test_wrapper_get_state(), TaskControllerClient::StateMachineState::SendRequestVersionResponse);
	interfaceUnderTest.update(); // Update the state, should go to the request language state
	EXPECT_EQ(interfaceUnderTest.test_wrapper_get_state(), TaskControllerClient::StateMachineState::RequestLanguage);

	// Test generating a valid DDOP
	interfaceUnderTest.test_wrapper_set_state(TaskControllerClient::StateMachineState::ProcessDDOP);
	EXPECT_EQ(interfaceUnderTest.test_wrapper_get_state(), TaskControllerClient::StateMachineState::ProcessDDOP);
	interfaceUnderTest.update();
	EXPECT_EQ(interfaceUnderTest.test_wrapper_get_state(), TaskControllerClient::StateMachineState::RequestStructureLabel);

	// Do the DDOP generation again
	interfaceUnderTest.test_wrapper_set_state(TaskControllerClient::StateMachineState::ProcessDDOP);
	EXPECT_EQ(interfaceUnderTest.test_wrapper_get_state(), TaskControllerClient::StateMachineState::ProcessDDOP);
	interfaceUnderTest.update();
	EXPECT_EQ(interfaceUnderTest.test_wrapper_get_state(), TaskControllerClient::StateMachineState::RequestStructureLabel);

	// Try sending the DDOP
	interfaceUnderTest.test_wrapper_set_state(TaskControllerClient::StateMachineState::BeginTransferDDOP);
	EXPECT_EQ(interfaceUnderTest.test_wrapper_get_state(), TaskControllerClient::StateMachineState::BeginTransferDDOP);
	interfaceUnderTest.update();
	EXPECT_EQ(interfaceUnderTest.test_wrapper_get_state(), TaskControllerClient::StateMachineState::WaitForDDOPTransfer);

	// The TC aborts this upload too
	CANNetworkManager::CANNetwork.process_receive_can_message_frame(test_helpers::create_message_frame_raw(0x1CEC83F7, { 0xFF, 0x01, 0xFF, 0xFF, 0xFF, 0x00, 0xCB, 0x00 }));
	CANNetworkManager::CANNetwork.update();
	EXPECT_EQ(interfaceUnderTest.test_wrapper_get_state(), TaskControllerClient::StateMachineState::Disconnected);

	// Switch to a trash DDOP
	auto testJunkDDOP = std::make_shared<DeviceDescriptorObjectPool>();
	ASSERT_NE(nullptr, testJunkDDOP);
	testJunkDDOP->add_device_property("aksldfjhalkf", 1, 6, 123, 456);
	interfaceUnderTest.test_wrapper_set_state(TaskControllerClient::StateMachineState::Disconnected);
	interfaceUnderTest.configure(testJunkDDOP, 32, 32, 32, true, true, true, true, true);

	interfaceUnderTest.test_wrapper_set_state(TaskControllerClient::StateMachineState::ProcessDDOP);
	EXPECT_EQ(interfaceUnderTest.test_wrapper_get_state(), TaskControllerClient::StateMachineState::ProcessDDOP);
	interfaceUnderTest.update();
	interfaceUnderTest.initialize(false); // Fix after terminate gets called.

	// Test sending request for object pool
	interfaceUnderTest.test_wrapper_set_state(TaskControllerClient::StateMachineState::SendRequestTransferObjectPool);
	EXPECT_EQ(interfaceUnderTest.test_wrapper_get_state(), TaskControllerClient::StateMachineState::SendRequestTransferObjectPool);
	interfaceUnderTest.update();
	EXPECT_EQ(interfaceUnderTest.test_wrapper_get_state(), TaskControllerClient::StateMachineState::WaitForRequestTransferObjectPoolResponse);

	interfaceUnderTest.test_wrapper_set_state(TaskControllerClient::StateMachineState::WaitForObjectPoolActivateResponse);
	EXPECT_EQ(interfaceUnderTest.test_wrapper_get_state(), TaskControllerClient::StateMachineState::WaitForObjectPoolActivateResponse);
	interfaceUnderTest.update();
	EXPECT_EQ(interfaceUnderTest.test_wrapper_get_state(), TaskControllerClient::StateMachineState::WaitForObjectPoolActivateResponse);
	testFrame.identifier = 0x18CB83F7;
	testFrame.data[0] = 0x91; // Mux
	testFrame.data[1] = 0x00; // It worked!
	testFrame.data[2] = 0xFF;
	testFrame.data[3] = 0xFF;
	testFrame.data[4] = 0xFF;
	testFrame.data[5] = 0xFF;
	testFrame.data[6] = 0xFF;
	testFrame.data[7] = 0xFF;
	CANNetworkManager::CANNetwork.process_receive_can_message_frame(testFrame);
	CANNetworkManager::CANNetwork.update();
	interfaceUnderTest.test_wrapper_process_rx_messages();
	EXPECT_EQ(interfaceUnderTest.test_wrapper_get_state(), TaskControllerClient::StateMachineState::Connected);
	interfaceUnderTest.test_wrapper_set_state(TaskControllerClient::StateMachineState::WaitForObjectPoolActivateResponse);
	EXPECT_EQ(interfaceUnderTest.test_wrapper_get_state(), TaskControllerClient::StateMachineState::WaitForObjectPoolActivateResponse);
	interfaceUnderTest.update();
	EXPECT_EQ(interfaceUnderTest.test_wrapper_get_state(), TaskControllerClient::StateMachineState::WaitForObjectPoolActivateResponse);
	testFrame.identifier = 0x18CB83F7;
	testFrame.data[0] = 0x91; // Mux
	testFrame.data[1] = 0x01; // It didn't work!
	testFrame.data[2] = 0xFF;
	testFrame.data[3] = 0xFF;
	testFrame.data[4] = 0xFF;
	testFrame.data[5] = 0xFF;
	testFrame.data[6] = 0xFF;
	testFrame.data[7] = 0xFF;
	CANNetworkManager::CANNetwork.process_receive_can_message_frame(testFrame);
	CANNetworkManager::CANNetwork.update();
	interfaceUnderTest.test_wrapper_process_rx_messages();
	EXPECT_NE(interfaceUnderTest.test_wrapper_get_state(), TaskControllerClient::StateMachineState::Connected);

	// Test version request state
	interfaceUnderTest.test_wrapper_set_state(TaskControllerClient::StateMachineState::RequestVersion);
	EXPECT_EQ(interfaceUnderTest.test_wrapper_get_state(), TaskControllerClient::StateMachineState::RequestVersion);
	interfaceUnderTest.update();
	EXPECT_EQ(interfaceUnderTest.test_wrapper_get_state(), TaskControllerClient::StateMachineState::WaitForRequestVersionResponse);

	// Test resetting the state machine
	interfaceUnderTest.restart();
	EXPECT_EQ(interfaceUnderTest.test_wrapper_get_state(), TaskControllerClient::StateMachineState::Disconnected);
	interfaceUnderTest.update();

	//! @Todo Add other states

	// Test invalid state gets caught by assert
	interfaceUnderTest.test_wrapper_set_state(static_cast<TaskControllerClient::StateMachineState>(241));
	EXPECT_DEATH(interfaceUnderTest.update(), "");

	interfaceUnderTest.terminate();
	CANHardwareInterface::stop();

	CANNetworkManager::CANNetwork.deactivate_control_function(tcPartner);
	CANNetworkManager::CANNetwork.deactivate_control_function(internalECU);
}

TEST_F(TaskControllerClientTest, ClientSettings)
{
	DerivedTestTCClient interfaceUnderTest(nullptr, nullptr);
	auto blankDDOP = std::make_shared<DeviceDescriptorObjectPool>();

	// Set and test the basic settings for the client
	interfaceUnderTest.configure(blankDDOP, 6, 64, 32, false, false, false, false, false);
	EXPECT_EQ(6, interfaceUnderTest.get_number_booms_supported());
	EXPECT_EQ(64, interfaceUnderTest.get_number_sections_supported());
	EXPECT_EQ(32, interfaceUnderTest.get_number_channels_supported_for_position_based_control());
	EXPECT_EQ(false, interfaceUnderTest.get_supports_documentation());
	EXPECT_EQ(false, interfaceUnderTest.get_supports_implement_section_control());
	EXPECT_EQ(false, interfaceUnderTest.get_supports_peer_control_assignment());
	EXPECT_EQ(false, interfaceUnderTest.get_supports_tcgeo_without_position_based_control());
	EXPECT_EQ(false, interfaceUnderTest.get_supports_tcgeo_with_position_based_control());
	interfaceUnderTest.configure(blankDDOP, 255, 255, 255, true, true, true, true, true);
	EXPECT_EQ(255, interfaceUnderTest.get_number_booms_supported());
	EXPECT_EQ(255, interfaceUnderTest.get_number_sections_supported());
	EXPECT_EQ(255, interfaceUnderTest.get_number_channels_supported_for_position_based_control());
	EXPECT_EQ(true, interfaceUnderTest.get_supports_documentation());
	EXPECT_EQ(true, interfaceUnderTest.get_supports_implement_section_control());
	EXPECT_EQ(true, interfaceUnderTest.get_supports_peer_control_assignment());
	EXPECT_EQ(true, interfaceUnderTest.get_supports_tcgeo_without_position_based_control());
	EXPECT_EQ(true, interfaceUnderTest.get_supports_tcgeo_with_position_based_control());
}

TEST_F(TaskControllerClientTest, TimeoutTests)
{
	NAME clientNAME(0);
	clientNAME.set_industry_group(2);
	clientNAME.set_ecu_instance(1);
	clientNAME.set_function_code(static_cast<std::uint8_t>(NAME::Function::RateControl));
	auto internalECU = CANNetworkManager::CANNetwork.create_internal_control_function(clientNAME, 0, 0x84);

	ASSERT_FALSE(internalECU->get_address_valid());

	std::vector<isobus::NAMEFilter> vtNameFilters;
	const isobus::NAMEFilter testFilter(isobus::NAME::NAMEParameters::FunctionCode, static_cast<std::uint8_t>(isobus::NAME::Function::TaskController));
	vtNameFilters.push_back(testFilter);

	auto tcPartner = CANNetworkManager::CANNetwork.create_partnered_control_function(0, vtNameFilters);

	CANNetworkManager::CANNetwork.update();

	DerivedTestTCClient interfaceUnderTest(tcPartner, internalECU);
	interfaceUnderTest.initialize(false);

	// Wait a while to build up some run time for testing timeouts later
	time_source.simulate_delay_ms(6000);

	// Test disconnecting from trying to send working set master
	interfaceUnderTest.test_wrapper_set_state(TaskControllerClient::StateMachineState::SendWorkingSetMaster, 0);
	EXPECT_EQ(interfaceUnderTest.test_wrapper_get_state(), TaskControllerClient::StateMachineState::SendWorkingSetMaster);
	interfaceUnderTest.update();
	EXPECT_EQ(interfaceUnderTest.test_wrapper_get_state(), TaskControllerClient::StateMachineState::Disconnected);

	// Test disconnecting from trying to send status message
	interfaceUnderTest.test_wrapper_set_state(TaskControllerClient::StateMachineState::SendStatusMessage, 0);
	EXPECT_EQ(interfaceUnderTest.test_wrapper_get_state(), TaskControllerClient::StateMachineState::SendStatusMessage);
	interfaceUnderTest.update();
	EXPECT_EQ(interfaceUnderTest.test_wrapper_get_state(), TaskControllerClient::StateMachineState::Disconnected);

	// Test disconnecting from trying to send request version message
	interfaceUnderTest.test_wrapper_set_state(TaskControllerClient::StateMachineState::RequestVersion, 0);
	EXPECT_EQ(interfaceUnderTest.test_wrapper_get_state(), TaskControllerClient::StateMachineState::RequestVersion);
	interfaceUnderTest.update();
	EXPECT_EQ(interfaceUnderTest.test_wrapper_get_state(), TaskControllerClient::StateMachineState::Disconnected);

	// Test disconnecting from trying to send request structure label message
	interfaceUnderTest.test_wrapper_set_state(TaskControllerClient::StateMachineState::RequestStructureLabel, 0);
	EXPECT_EQ(interfaceUnderTest.test_wrapper_get_state(), TaskControllerClient::StateMachineState::RequestStructureLabel);
	interfaceUnderTest.update();
	EXPECT_EQ(interfaceUnderTest.test_wrapper_get_state(), TaskControllerClient::StateMachineState::Disconnected);

	// Test disconnecting from trying to send request localization label message
	interfaceUnderTest.test_wrapper_set_state(TaskControllerClient::StateMachineState::RequestLocalizationLabel, 0);
	EXPECT_EQ(interfaceUnderTest.test_wrapper_get_state(), TaskControllerClient::StateMachineState::RequestLocalizationLabel);
	interfaceUnderTest.update();
	EXPECT_EQ(interfaceUnderTest.test_wrapper_get_state(), TaskControllerClient::StateMachineState::Disconnected);

	// Test disconnecting from waiting for request version response
	interfaceUnderTest.test_wrapper_set_state(TaskControllerClient::StateMachineState::WaitForRequestVersionResponse, 0);
	EXPECT_EQ(interfaceUnderTest.test_wrapper_get_state(), TaskControllerClient::StateMachineState::WaitForRequestVersionResponse);
	interfaceUnderTest.update();
	EXPECT_EQ(interfaceUnderTest.test_wrapper_get_state(), TaskControllerClient::StateMachineState::Disconnected);

	// Test disconnecting from waiting for structure label response
	interfaceUnderTest.test_wrapper_set_state(TaskControllerClient::StateMachineState::WaitForStructureLabelResponse, 0);
	EXPECT_EQ(interfaceUnderTest.test_wrapper_get_state(), TaskControllerClient::StateMachineState::WaitForStructureLabelResponse);
	interfaceUnderTest.update();
	EXPECT_EQ(interfaceUnderTest.test_wrapper_get_state(), TaskControllerClient::StateMachineState::Disconnected);

	// Test disconnecting from sending delete object pool
	interfaceUnderTest.test_wrapper_set_state(TaskControllerClient::StateMachineState::SendDeleteObjectPool, 0);
	EXPECT_EQ(interfaceUnderTest.test_wrapper_get_state(), TaskControllerClient::StateMachineState::SendDeleteObjectPool);
	interfaceUnderTest.update();
	EXPECT_EQ(interfaceUnderTest.test_wrapper_get_state(), TaskControllerClient::StateMachineState::Disconnected);

	// Test disconnecting while waiting for object pool delete response
	interfaceUnderTest.test_wrapper_set_state(TaskControllerClient::StateMachineState::WaitForDeleteObjectPoolResponse, 0);
	EXPECT_EQ(interfaceUnderTest.test_wrapper_get_state(), TaskControllerClient::StateMachineState::WaitForDeleteObjectPoolResponse);
	interfaceUnderTest.update();
	EXPECT_EQ(interfaceUnderTest.test_wrapper_get_state(), TaskControllerClient::StateMachineState::Disconnected);

	// Test disconnecting while waiting for sending request to transfer the DDOP
	interfaceUnderTest.test_wrapper_set_state(TaskControllerClient::StateMachineState::SendRequestTransferObjectPool, 0);
	EXPECT_EQ(interfaceUnderTest.test_wrapper_get_state(), TaskControllerClient::StateMachineState::SendRequestTransferObjectPool);
	interfaceUnderTest.update();
	EXPECT_EQ(interfaceUnderTest.test_wrapper_get_state(), TaskControllerClient::StateMachineState::Disconnected);

	// Test disconnecting while trying to send the DDOP
	interfaceUnderTest.test_wrapper_set_state(TaskControllerClient::StateMachineState::BeginTransferDDOP, 0);
	EXPECT_EQ(interfaceUnderTest.test_wrapper_get_state(), TaskControllerClient::StateMachineState::BeginTransferDDOP);
	interfaceUnderTest.update();
	EXPECT_EQ(interfaceUnderTest.test_wrapper_get_state(), TaskControllerClient::StateMachineState::Disconnected);

	// Test startup delay
	interfaceUnderTest.test_wrapper_set_state(TaskControllerClient::StateMachineState::WaitForStartUpDelay, 0);
	EXPECT_EQ(interfaceUnderTest.test_wrapper_get_state(), TaskControllerClient::StateMachineState::WaitForStartUpDelay);
	interfaceUnderTest.update();
	EXPECT_EQ(interfaceUnderTest.test_wrapper_get_state(), TaskControllerClient::StateMachineState::WaitForServerStatusMessage);

	// Test no timeout when waiting for the status message initially
	interfaceUnderTest.test_wrapper_set_state(TaskControllerClient::StateMachineState::WaitForServerStatusMessage, 0);
	EXPECT_EQ(interfaceUnderTest.test_wrapper_get_state(), TaskControllerClient::StateMachineState::WaitForServerStatusMessage);
	interfaceUnderTest.update();
	EXPECT_EQ(interfaceUnderTest.test_wrapper_get_state(), TaskControllerClient::StateMachineState::WaitForServerStatusMessage);

	// Test no timeout when waiting for Tx to complete. We will get a callback from transport layer for this
	interfaceUnderTest.test_wrapper_set_state(TaskControllerClient::StateMachineState::WaitForDDOPTransfer, 0);
	EXPECT_EQ(interfaceUnderTest.test_wrapper_get_state(), TaskControllerClient::StateMachineState::WaitForDDOPTransfer);
	interfaceUnderTest.update();
	EXPECT_EQ(interfaceUnderTest.test_wrapper_get_state(), TaskControllerClient::StateMachineState::WaitForDDOPTransfer);

	// Test timeout waiting for object pool transfer response
	interfaceUnderTest.test_wrapper_set_state(TaskControllerClient::StateMachineState::WaitForRequestTransferObjectPoolResponse, 0);
	EXPECT_EQ(interfaceUnderTest.test_wrapper_get_state(), TaskControllerClient::StateMachineState::WaitForRequestTransferObjectPoolResponse);
	interfaceUnderTest.update();
	EXPECT_EQ(interfaceUnderTest.test_wrapper_get_state(), TaskControllerClient::StateMachineState::Disconnected);

	// Test timeout trying to send object pool activation
	interfaceUnderTest.test_wrapper_set_state(TaskControllerClient::StateMachineState::SendObjectPoolActivate, 0);
	EXPECT_EQ(interfaceUnderTest.test_wrapper_get_state(), TaskControllerClient::StateMachineState::SendObjectPoolActivate);
	interfaceUnderTest.update();
	EXPECT_EQ(interfaceUnderTest.test_wrapper_get_state(), TaskControllerClient::StateMachineState::Disconnected);
	interfaceUnderTest.test_wrapper_set_state(TaskControllerClient::StateMachineState::SendObjectPoolActivate);
	EXPECT_EQ(interfaceUnderTest.test_wrapper_get_state(), TaskControllerClient::StateMachineState::SendObjectPoolActivate);
	interfaceUnderTest.update();
	EXPECT_EQ(interfaceUnderTest.test_wrapper_get_state(), TaskControllerClient::StateMachineState::SendObjectPoolActivate);

	// Test timeout waiting to activate object pool
	interfaceUnderTest.test_wrapper_set_state(TaskControllerClient::StateMachineState::WaitForObjectPoolActivateResponse, 0);
	EXPECT_EQ(interfaceUnderTest.test_wrapper_get_state(), TaskControllerClient::StateMachineState::WaitForObjectPoolActivateResponse);
	interfaceUnderTest.update();
	EXPECT_EQ(interfaceUnderTest.test_wrapper_get_state(), TaskControllerClient::StateMachineState::Disconnected);

	// Test timeout while connected
	interfaceUnderTest.test_wrapper_set_state(TaskControllerClient::StateMachineState::Connected, 0);
	EXPECT_EQ(interfaceUnderTest.test_wrapper_get_state(), TaskControllerClient::StateMachineState::Connected);
	interfaceUnderTest.update();
	EXPECT_EQ(interfaceUnderTest.test_wrapper_get_state(), TaskControllerClient::StateMachineState::Disconnected);

	// Test trying to deactivate object pool
	interfaceUnderTest.test_wrapper_set_state(TaskControllerClient::StateMachineState::DeactivateObjectPool, 0);
	EXPECT_EQ(interfaceUnderTest.test_wrapper_get_state(), TaskControllerClient::StateMachineState::DeactivateObjectPool);
	interfaceUnderTest.update();
	EXPECT_EQ(interfaceUnderTest.test_wrapper_get_state(), TaskControllerClient::StateMachineState::Disconnected);
	interfaceUnderTest.test_wrapper_set_state(TaskControllerClient::StateMachineState::DeactivateObjectPool);
	EXPECT_EQ(interfaceUnderTest.test_wrapper_get_state(), TaskControllerClient::StateMachineState::DeactivateObjectPool);
	interfaceUnderTest.update();
	EXPECT_EQ(interfaceUnderTest.test_wrapper_get_state(), TaskControllerClient::StateMachineState::DeactivateObjectPool);

	// Test trying to deactivate object pool
	interfaceUnderTest.test_wrapper_set_state(TaskControllerClient::StateMachineState::WaitForObjectPoolDeactivateResponse, 0);
	EXPECT_EQ(interfaceUnderTest.test_wrapper_get_state(), TaskControllerClient::StateMachineState::WaitForObjectPoolDeactivateResponse);
	interfaceUnderTest.update();
	EXPECT_EQ(interfaceUnderTest.test_wrapper_get_state(), TaskControllerClient::StateMachineState::Disconnected);

	// Test timeout waiting for localization label response
	interfaceUnderTest.test_wrapper_set_state(TaskControllerClient::StateMachineState::WaitForLocalizationLabelResponse, 0);
	EXPECT_EQ(interfaceUnderTest.test_wrapper_get_state(), TaskControllerClient::StateMachineState::WaitForLocalizationLabelResponse);
	interfaceUnderTest.update();
	EXPECT_EQ(interfaceUnderTest.test_wrapper_get_state(), TaskControllerClient::StateMachineState::Disconnected);

	// Test timeout waiting for version request from server
	interfaceUnderTest.test_wrapper_set_state(TaskControllerClient::StateMachineState::WaitForRequestVersionFromServer, 0);
	EXPECT_EQ(interfaceUnderTest.test_wrapper_get_state(), TaskControllerClient::StateMachineState::WaitForRequestVersionFromServer);
	interfaceUnderTest.update();
	EXPECT_EQ(interfaceUnderTest.test_wrapper_get_state(), TaskControllerClient::StateMachineState::RequestLanguage);

	// Test that we can't get stuck in the request language state
	interfaceUnderTest.test_wrapper_set_state(TaskControllerClient::StateMachineState::WaitForLanguageResponse);
	EXPECT_EQ(interfaceUnderTest.test_wrapper_get_state(), TaskControllerClient::StateMachineState::WaitForLanguageResponse);
	interfaceUnderTest.update();
	EXPECT_EQ(interfaceUnderTest.test_wrapper_get_state(), TaskControllerClient::StateMachineState::ProcessDDOP);

	// Test timeout waiting for object pool transfer response
	interfaceUnderTest.test_wrapper_set_state(TaskControllerClient::StateMachineState::WaitForObjectPoolTransferResponse, 0);
	EXPECT_EQ(interfaceUnderTest.test_wrapper_get_state(), TaskControllerClient::StateMachineState::WaitForObjectPoolTransferResponse);
	interfaceUnderTest.update();
	EXPECT_EQ(interfaceUnderTest.test_wrapper_get_state(), TaskControllerClient::StateMachineState::Disconnected);

	// Waiting for object pool transfer response hold state
	interfaceUnderTest.test_wrapper_set_state(TaskControllerClient::StateMachineState::WaitForObjectPoolTransferResponse);
	EXPECT_EQ(interfaceUnderTest.test_wrapper_get_state(), TaskControllerClient::StateMachineState::WaitForObjectPoolTransferResponse);
	interfaceUnderTest.update();
	EXPECT_EQ(interfaceUnderTest.test_wrapper_get_state(), TaskControllerClient::StateMachineState::WaitForObjectPoolTransferResponse);

	// Test timeout waiting to send request version response
	interfaceUnderTest.test_wrapper_set_state(TaskControllerClient::StateMachineState::SendRequestVersionResponse);
	EXPECT_EQ(interfaceUnderTest.test_wrapper_get_state(), TaskControllerClient::StateMachineState::SendRequestVersionResponse);
	interfaceUnderTest.update();
	EXPECT_EQ(interfaceUnderTest.test_wrapper_get_state(), TaskControllerClient::StateMachineState::SendRequestVersionResponse);
	interfaceUnderTest.test_wrapper_set_state(TaskControllerClient::StateMachineState::SendRequestVersionResponse, 0);
	EXPECT_EQ(interfaceUnderTest.test_wrapper_get_state(), TaskControllerClient::StateMachineState::SendRequestVersionResponse);
	interfaceUnderTest.update();
	EXPECT_EQ(interfaceUnderTest.test_wrapper_get_state(), TaskControllerClient::StateMachineState::Disconnected);

	CANNetworkManager::CANNetwork.deactivate_control_function(tcPartner);
	CANNetworkManager::CANNetwork.deactivate_control_function(internalECU);
}

TEST_F(TaskControllerClientTest, WorkerThread)
{
	NAME clientNAME(0);
	clientNAME.set_industry_group(2);
	clientNAME.set_ecu_instance(1);
	clientNAME.set_function_code(static_cast<std::uint8_t>(NAME::Function::RateControl));
	auto internalECU = CANNetworkManager::CANNetwork.create_internal_control_function(clientNAME, 0, 0x85);

	std::vector<isobus::NAMEFilter> vtNameFilters;
	const isobus::NAMEFilter testFilter(isobus::NAME::NAMEParameters::FunctionCode, static_cast<std::uint8_t>(isobus::NAME::Function::TaskController));
	vtNameFilters.push_back(testFilter);

	auto tcPartner = CANNetworkManager::CANNetwork.create_partnered_control_function(0, vtNameFilters);

	CANNetworkManager::CANNetwork.update();

	DerivedTestTCClient interfaceUnderTest(tcPartner, internalECU);
	EXPECT_NO_THROW(interfaceUnderTest.initialize(true));

	EXPECT_NO_THROW(interfaceUnderTest.terminate());
	CANNetworkManager::CANNetwork.deactivate_control_function(tcPartner); // Account for the pointer in the TC client and the language interface
}

TEST_F(TaskControllerClientTest, ConcurrentTerminate)
{
	NAME clientNAME(0);
	clientNAME.set_industry_group(2);
	clientNAME.set_ecu_instance(2);
	clientNAME.set_function_code(static_cast<std::uint8_t>(NAME::Function::RateControl));
	auto internalECU = CANNetworkManager::CANNetwork.create_internal_control_function(clientNAME, 0, 0x87);

	std::vector<isobus::NAMEFilter> tcNameFilters;
	const isobus::NAMEFilter testFilter(isobus::NAME::NAMEParameters::FunctionCode, static_cast<std::uint8_t>(isobus::NAME::Function::TaskController));
	tcNameFilters.push_back(testFilter);

	auto tcPartner = CANNetworkManager::CANNetwork.create_partnered_control_function(0, tcNameFilters);

	CANNetworkManager::CANNetwork.update();

	// The owner terminates the client while another thread does too (as the client's own error paths
	// did, from a PGN callback). Joining the worker twice hangs, or aborts, within a few rounds.
	for (int round = 0; round < 20; round++)
	{
		DerivedTestTCClient interfaceUnderTest(tcPartner, internalECU);
		interfaceUnderTest.initialize(true);

		std::thread other([&interfaceUnderTest]() { interfaceUnderTest.terminate(); });
		interfaceUnderTest.terminate();
		other.join();
		EXPECT_TRUE(interfaceUnderTest.test_wrapper_get_termination_requested());
	}

	CANNetworkManager::CANNetwork.deactivate_control_function(tcPartner);
	CANNetworkManager::CANNetwork.deactivate_control_function(internalECU);
}

TEST_F(TaskControllerClientTest, LateErrorDoesNotStopTheNextRun)
{
	NAME clientNAME(0);
	clientNAME.set_industry_group(2);
	clientNAME.set_ecu_instance(3);
	clientNAME.set_function_code(static_cast<std::uint8_t>(NAME::Function::RateControl));
	auto internalECU = CANNetworkManager::CANNetwork.create_internal_control_function(clientNAME, 0, 0x88);

	std::vector<isobus::NAMEFilter> tcNameFilters;
	const isobus::NAMEFilter testFilter(isobus::NAME::NAMEParameters::FunctionCode, static_cast<std::uint8_t>(isobus::NAME::Function::TaskController));
	tcNameFilters.push_back(testFilter);

	auto tcPartner = CANNetworkManager::CANNetwork.create_partnered_control_function(0, tcNameFilters);

	CANNetworkManager::CANNetwork.update();

	DerivedTestTCClient interfaceUnderTest(tcPartner, internalECU);
	interfaceUnderTest.initialize(true);
	const std::uint32_t firstRun = interfaceUnderTest.test_wrapper_get_run_number();

	// The owner restarts the client while an error found during the first run is still on its way
	// (a PGN callback that saw the client disconnect, held up before it stops the client).
	interfaceUnderTest.terminate();
	interfaceUnderTest.initialize(true);
	interfaceUnderTest.test_wrapper_request_termination(firstRun);
	EXPECT_FALSE(interfaceUnderTest.test_wrapper_get_termination_requested());

	// An error found during the current run stops it, and initialize() starts it again, joining the
	// worker that was told to exit before it starts a new one.
	interfaceUnderTest.test_wrapper_request_termination(interfaceUnderTest.test_wrapper_get_run_number());
	EXPECT_TRUE(interfaceUnderTest.test_wrapper_get_termination_requested());
	interfaceUnderTest.initialize(true);
	EXPECT_FALSE(interfaceUnderTest.test_wrapper_get_termination_requested());
	EXPECT_TRUE(interfaceUnderTest.get_is_initialized());

	interfaceUnderTest.terminate();
	CANNetworkManager::CANNetwork.deactivate_control_function(tcPartner);
	CANNetworkManager::CANNetwork.deactivate_control_function(internalECU);
}

static bool valueRequested = false;
static bool valueCommanded = false;
static std::uint16_t requestedDDI = 0;
static std::uint16_t commandedDDI = 0;
static std::uint16_t requestedElement = 0;
static std::uint16_t commandedElement = 0;
static std::int32_t commandedValue = 0;

bool request_value_command_callback(std::uint16_t element,
                                    std::uint16_t ddi,
                                    std::int32_t &,
                                    void *)
{
	requestedElement = element;
	requestedDDI = ddi;
	valueRequested = true;
	return true;
}

bool value_command_callback(std::uint16_t element,
                            std::uint16_t ddi,
                            std::int32_t value,
                            void *)
{
	commandedElement = element;
	commandedDDI = ddi;
	valueCommanded = true;
	commandedValue = value;
	return true;
}

TEST_F(TaskControllerClientTest, CallbackTests)
{
	VirtualCANPlugin serverTC;
	serverTC.open();

	CANHardwareInterface::set_number_of_can_channels(1);
	CANHardwareInterface::assign_can_channel_frame_handler(0, std::make_shared<VirtualCANPlugin>());
	CANHardwareInterface::start(false);

	auto internalECU = test_helpers::claim_internal_control_function(0x86, 0, time_source);
	auto TestPartnerTC = test_helpers::force_claim_partnered_control_function(0xF7, 0);

	DerivedTestTCClient interfaceUnderTest(TestPartnerTC, internalECU);
	interfaceUnderTest.initialize(false);

	time_source.update_for_ms(50);

	// Get the virtual CAN plugin back to a known state
	CANMessageFrame testFrame = {};
	while (!serverTC.get_queue_empty())
	{
		serverTC.read_frame(testFrame);
	}
	ASSERT_TRUE(serverTC.get_queue_empty());
	// End boilerplate **********************************

	// Supplied bytes are not checked, a pool object refuses measurements of elements it does not have
	auto suppliedBytes = std::make_shared<std::vector<std::uint8_t>>(DerivedTestTCClient::testBinaryDDOP, DerivedTestTCClient::testBinaryDDOP + sizeof(DerivedTestTCClient::testBinaryDDOP));
	interfaceUnderTest.configure(suppliedBytes, 1, 32, 32, true, false, true, false, true);
	interfaceUnderTest.add_request_value_callback(request_value_command_callback, nullptr);
	interfaceUnderTest.add_value_command_callback(value_command_callback, nullptr);
	interfaceUnderTest.test_wrapper_set_state(TaskControllerClient::StateMachineState::Connected);

	// Status message
	testFrame.identifier = 0x18CBFFF7;
	testFrame.data[0] = 0xFE; // Status mux
	testFrame.data[1] = 0xFF; // Element number, set to not available
	testFrame.data[2] = 0xFF; // DDI (N/A)
	testFrame.data[3] = 0xFF; // DDI (N/A)
	testFrame.data[4] = 0x01; // Status (task active)
	testFrame.data[5] = 0x00; // Command address
	testFrame.data[6] = 0x00; // Command
	testFrame.data[7] = 0xFF; // Reserved
	CANNetworkManager::CANNetwork.process_receive_can_message_frame(testFrame);

	// Create a request for a value.
	testFrame.identifier = 0x18CB86F7;
	testFrame.data[0] = 0x82;
	testFrame.data[1] = 0x04;
	testFrame.data[2] = 0x12;
	testFrame.data[3] = 0x34;
	testFrame.data[4] = 0x00;
	testFrame.data[5] = 0x00;
	testFrame.data[6] = 0x00;
	testFrame.data[7] = 0x00;
	CANNetworkManager::CANNetwork.process_receive_can_message_frame(testFrame);
	CANNetworkManager::CANNetwork.update();
	interfaceUnderTest.update();

	// Ensure the values were passed through to the callback properly
	EXPECT_EQ(true, valueRequested);
	EXPECT_EQ(requestedDDI, 0x3412);
	EXPECT_EQ(requestedElement, 0x48);
	EXPECT_EQ(false, valueCommanded);
	EXPECT_EQ(commandedDDI, 0);
	EXPECT_EQ(commandedElement, 0);

	// Create a command for a value.
	testFrame.identifier = 0x18CB86F7;
	testFrame.data[0] = 0x83;
	testFrame.data[1] = 0x05;
	testFrame.data[2] = 0x19;
	testFrame.data[3] = 0x38;
	testFrame.data[4] = 0x01;
	testFrame.data[5] = 0x02;
	testFrame.data[6] = 0x03;
	testFrame.data[7] = 0x04;
	CANNetworkManager::CANNetwork.process_receive_can_message_frame(testFrame);
	CANNetworkManager::CANNetwork.update();
	interfaceUnderTest.update();

	// Ensure the values were passed through to the callback properly
	EXPECT_EQ(true, valueCommanded);
	EXPECT_EQ(commandedDDI, 0x3819);
	EXPECT_EQ(commandedElement, 0x58);
	EXPECT_EQ(commandedValue, 0x4030201);
	EXPECT_EQ(true, valueRequested);
	EXPECT_EQ(requestedDDI, 0x3412);
	EXPECT_EQ(requestedElement, 0x48);

	// Set value and acknowledge
	testFrame.identifier = 0x18CB86F7;
	testFrame.data[0] = 0x2A;
	testFrame.data[1] = 0x05;
	testFrame.data[2] = 0x29;
	testFrame.data[3] = 0x48;
	testFrame.data[4] = 0x08;
	testFrame.data[5] = 0x07;
	testFrame.data[6] = 0x06;
	testFrame.data[7] = 0x05;
	CANNetworkManager::CANNetwork.process_receive_can_message_frame(testFrame);
	CANNetworkManager::CANNetwork.update();
	interfaceUnderTest.update();

	EXPECT_EQ(true, valueCommanded);
	EXPECT_EQ(commandedDDI, 0x4829);
	EXPECT_EQ(commandedElement, 0x52);
	EXPECT_EQ(commandedValue, 0x5060708);
	EXPECT_EQ(true, valueRequested);
	EXPECT_EQ(requestedDDI, 0x3412);
	EXPECT_EQ(requestedElement, 0x48);

	valueRequested = false;
	requestedDDI = 0;
	requestedElement = 0;

	// Test negative number
	testFrame.identifier = 0x18CB86F7;
	testFrame.data[0] = 0x2A;
	testFrame.data[1] = 0x05;
	testFrame.data[2] = 0x29;
	testFrame.data[3] = 0x48;
	testFrame.data[4] = 0x11;
	testFrame.data[5] = 0x01;
	testFrame.data[6] = 0x00;
	testFrame.data[7] = 0xF0;
	CANNetworkManager::CANNetwork.process_receive_can_message_frame(testFrame);
	CANNetworkManager::CANNetwork.update();
	interfaceUnderTest.update();

	EXPECT_EQ(true, valueCommanded);
	EXPECT_EQ(commandedDDI, 0x4829);
	EXPECT_EQ(commandedElement, 0x52);
	EXPECT_EQ(commandedValue, -268435183);

	valueCommanded = false;
	commandedDDI = 0;
	commandedValue = 0;
	interfaceUnderTest.remove_request_value_callback(request_value_command_callback, nullptr);

	// Create a request for a value.
	testFrame.identifier = 0x18CB86F7;
	testFrame.data[0] = 0x82;
	testFrame.data[1] = 0x04;
	testFrame.data[2] = 0x12;
	testFrame.data[3] = 0x34;
	testFrame.data[4] = 0x00;
	testFrame.data[5] = 0x00;
	testFrame.data[6] = 0x00;
	testFrame.data[7] = 0x00;
	CANNetworkManager::CANNetwork.process_receive_can_message_frame(testFrame);
	CANNetworkManager::CANNetwork.update();
	interfaceUnderTest.update();
	// This time the callback should be gone.
	EXPECT_EQ(false, valueRequested);
	EXPECT_EQ(requestedDDI, 0);
	EXPECT_EQ(requestedElement, 0);

	valueCommanded = false;
	commandedDDI = 0;
	commandedElement = 0;
	commandedValue = 0x0;
	interfaceUnderTest.remove_value_command_callback(value_command_callback, nullptr);

	// Create a command for a value.
	testFrame.identifier = 0x18CB86F7;
	testFrame.data[0] = 0x83;
	testFrame.data[1] = 0x05;
	testFrame.data[2] = 0x19;
	testFrame.data[3] = 0x38;
	testFrame.data[4] = 0x01;
	testFrame.data[5] = 0x02;
	testFrame.data[6] = 0x03;
	testFrame.data[7] = 0x04;
	CANNetworkManager::CANNetwork.process_receive_can_message_frame(testFrame);
	CANNetworkManager::CANNetwork.update();
	interfaceUnderTest.update();

	// Now since the callback has been removed, no command should have happened
	EXPECT_EQ(false, valueCommanded);
	EXPECT_EQ(commandedDDI, 0);
	EXPECT_EQ(commandedElement, 0);
	EXPECT_EQ(commandedValue, 0);

	// Test time interval measurement commands
	interfaceUnderTest.add_request_value_callback(request_value_command_callback, nullptr);
	interfaceUnderTest.add_value_command_callback(value_command_callback, nullptr);
	// Create a command
	testFrame.identifier = 0x18CB86F7;
	testFrame.data[0] = 0xA4;
	testFrame.data[1] = 0x05;
	testFrame.data[2] = 0x19;
	testFrame.data[3] = 0x38;
	testFrame.data[4] = 0x01; // 1ms
	testFrame.data[5] = 0x00;
	testFrame.data[6] = 0x00;
	testFrame.data[7] = 0x00;
	CANNetworkManager::CANNetwork.process_receive_can_message_frame(testFrame);
	CANNetworkManager::CANNetwork.update();
	interfaceUnderTest.update();

	time_source.update_for_ms(2);

	interfaceUnderTest.update();
	EXPECT_EQ(true, valueRequested);
	EXPECT_EQ(requestedDDI, 0x3819);

	// Toggle states to clear the commands list
	interfaceUnderTest.test_wrapper_set_state(TaskControllerClient::StateMachineState::SendStatusMessage); // Arbitrary
	interfaceUnderTest.test_wrapper_set_state(TaskControllerClient::StateMachineState::Disconnected); // Clear commands
	interfaceUnderTest.update();
	interfaceUnderTest.test_wrapper_set_state(TaskControllerClient::StateMachineState::Connected); // Arbitrary
	valueRequested = false;
	requestedDDI = 0;
	requestedElement = 0;

	// Create on change thresholds
	testFrame.identifier = 0x18CB86F7;
	testFrame.data[0] = 0xA8;
	testFrame.data[1] = 0x05;
	testFrame.data[2] = 0x19;
	testFrame.data[3] = 0x39;
	testFrame.data[4] = 0x01; // Change value of 1
	testFrame.data[5] = 0x00;
	testFrame.data[6] = 0x00;
	testFrame.data[7] = 0x00;
	CANNetworkManager::CANNetwork.process_receive_can_message_frame(testFrame);
	CANNetworkManager::CANNetwork.update();
	interfaceUnderTest.update();

	EXPECT_EQ(true, valueRequested);
	EXPECT_EQ(requestedDDI, 0x3919);

	// Toggle states to clear the commands list
	interfaceUnderTest.test_wrapper_set_state(TaskControllerClient::StateMachineState::Disconnected); // Clear commands
	interfaceUnderTest.update();
	interfaceUnderTest.test_wrapper_set_state(TaskControllerClient::StateMachineState::Connected); // Arbitrary
	valueRequested = false;
	requestedDDI = 0;
	requestedElement = 0;

	// Create max thresholds
	testFrame.identifier = 0x18CB86F7;
	testFrame.data[0] = 0xA7;
	testFrame.data[1] = 0x05;
	testFrame.data[2] = 0x19;
	testFrame.data[3] = 0x3A;
	testFrame.data[4] = 0x10; // Max of 16
	testFrame.data[5] = 0x00;
	testFrame.data[6] = 0x00;
	testFrame.data[7] = 0x00;
	CANNetworkManager::CANNetwork.process_receive_can_message_frame(testFrame);
	CANNetworkManager::CANNetwork.update();
	interfaceUnderTest.update();

	EXPECT_EQ(true, valueRequested);
	EXPECT_EQ(requestedDDI, 0x3A19);

	// Toggle states to clear the commands list
	interfaceUnderTest.test_wrapper_set_state(TaskControllerClient::StateMachineState::Disconnected); // Clear commands
	interfaceUnderTest.update();
	interfaceUnderTest.test_wrapper_set_state(TaskControllerClient::StateMachineState::Connected); // Arbitrary
	valueRequested = false;
	requestedDDI = 0;
	requestedElement = 0;

	// Create min thresholds
	testFrame.identifier = 0x18CB86F7;
	testFrame.data[0] = 0xA6;
	testFrame.data[1] = 0x05;
	testFrame.data[2] = 0x19;
	testFrame.data[3] = 0x3B;
	testFrame.data[4] = 0x10; // Min of 16
	testFrame.data[5] = 0x00;
	testFrame.data[6] = 0x00;
	testFrame.data[7] = 0x00;
	CANNetworkManager::CANNetwork.process_receive_can_message_frame(testFrame);
	CANNetworkManager::CANNetwork.update();
	interfaceUnderTest.update();

	EXPECT_EQ(true, valueRequested);
	EXPECT_EQ(requestedDDI, 0x3B19);

	interfaceUnderTest.test_wrapper_set_state(TaskControllerClient::StateMachineState::Disconnected); // Clear commands
	interfaceUnderTest.update();
	interfaceUnderTest.test_wrapper_set_state(TaskControllerClient::StateMachineState::Connected); // Arbitrary
	valueRequested = false;
	requestedDDI = 0;
	requestedElement = 0;

	// Test distance thresholds
	testFrame.identifier = 0x18CB86F7;
	testFrame.data[0] = 0xA5;
	testFrame.data[1] = 0x05;
	testFrame.data[2] = 0x19;
	testFrame.data[3] = 0x3B;
	testFrame.data[4] = 0x10; // Distance of 10
	testFrame.data[5] = 0x00;
	testFrame.data[6] = 0x00;
	testFrame.data[7] = 0x00;
	CANNetworkManager::CANNetwork.process_receive_can_message_frame(testFrame);
	CANNetworkManager::CANNetwork.update();
	interfaceUnderTest.update();

	EXPECT_FALSE(valueRequested);

	interfaceUnderTest.set_distance(15);
	interfaceUnderTest.update();

	EXPECT_FALSE(valueRequested);

	interfaceUnderTest.set_distance(16);
	interfaceUnderTest.update();

	EXPECT_TRUE(valueRequested);
	EXPECT_EQ(requestedDDI, 0x3B19);
	valueRequested = false;
	requestedDDI = 0;
	requestedElement = 0;

	// Test same value doesn't re-send the value
	interfaceUnderTest.set_distance(16);
	interfaceUnderTest.update();

	EXPECT_FALSE(valueRequested);

	// Reset
	interfaceUnderTest.test_wrapper_set_state(TaskControllerClient::StateMachineState::Disconnected); // Clear commands
	interfaceUnderTest.update();
	interfaceUnderTest.test_wrapper_set_state(TaskControllerClient::StateMachineState::Connected); // Arbitrary
	valueRequested = false;
	requestedDDI = 0;
	requestedElement = 0;

	// Request a value change using the public interface
	interfaceUnderTest.on_value_changed_trigger(0x4, 0x3);
	interfaceUnderTest.update();

	EXPECT_EQ(true, valueRequested);
	EXPECT_EQ(requestedDDI, 0x03);
	EXPECT_EQ(requestedElement, 0x4);

	CANHardwareInterface::stop();

	CANNetworkManager::CANNetwork.deactivate_control_function(TestPartnerTC);
	CANNetworkManager::CANNetwork.deactivate_control_function(internalECU);
}

TEST_F(TaskControllerClientTest, LanguageCommandFallback)
{
	VirtualCANPlugin serverTC;
	serverTC.open();

	CANHardwareInterface::set_number_of_can_channels(1);
	CANHardwareInterface::assign_can_channel_frame_handler(0, std::make_shared<VirtualCANPlugin>());
	CANHardwareInterface::start(false);

	auto internalECU = test_helpers::claim_internal_control_function(0xFC, 0, time_source);
	auto TestPartnerTC = test_helpers::force_claim_partnered_control_function(0xFB, 0);
	auto TestPartnerVT = test_helpers::force_claim_partnered_control_function(0xFA, 0);

	DerivedTestTCClient interfaceUnderTest(TestPartnerTC, internalECU, TestPartnerVT);
	interfaceUnderTest.initialize(false);

	time_source.update_for_ms(50);

	// Get the virtual CAN plugin back to a known state
	CANMessageFrame testFrame = {};
	while (!serverTC.get_queue_empty())
	{
		serverTC.read_frame(testFrame);
	}
	ASSERT_TRUE(serverTC.get_queue_empty());

	auto blankDDOP = std::make_shared<DeviceDescriptorObjectPool>();
	interfaceUnderTest.configure(blankDDOP, 1, 32, 32, true, false, true, false, true);

	// Force a status message out of the TC which states it's version 4
	testFrame.identifier = 0x18CBFFFB;
	testFrame.data[0] = 0x10; // Mux
	testFrame.data[1] = 0x04; // Version number (Version 4)
	testFrame.data[2] = 0xFF; // Max boot time (Not available)
	testFrame.data[3] = 0x1F; // Supports all options
	testFrame.data[4] = 0x00; // Reserved options = 0
	testFrame.data[5] = 0x01; // Number of booms for section control (1)
	testFrame.data[6] = 0x20; // Number of sections for section control (32)
	testFrame.data[7] = 0x10; // Number channels for position based control (16)
	CANNetworkManager::CANNetwork.process_receive_can_message_frame(testFrame);
	CANNetworkManager::CANNetwork.update();

	interfaceUnderTest.test_wrapper_set_state(TaskControllerClient::StateMachineState::RequestLanguage);
	ASSERT_EQ(interfaceUnderTest.test_wrapper_get_state(), TaskControllerClient::StateMachineState::RequestLanguage);
	interfaceUnderTest.update();
	time_source.update_for_ms(5);

	serverTC.read_frame(testFrame);

	EXPECT_EQ(testFrame.identifier, 0x18EAFBFC); // Make sure we got the request for language, target the TC

	// Now just sit here and wait for the timeout to occur, 2s
	time_source.simulate_delay_ms(2001);
	interfaceUnderTest.update();
	interfaceUnderTest.update();
	time_source.update_for_ms(5);

	// Now we should see another request, this time to the VT
	serverTC.read_frame(testFrame);
	EXPECT_EQ(testFrame.identifier, 0x18EAFAFC); // Make sure we got the request for language, target the VT

	// Now get really crazy and don't respond to that
	time_source.simulate_delay_ms(6001);
	interfaceUnderTest.update();

	// Test that we didn't get stuck in the request language state
	EXPECT_EQ(interfaceUnderTest.test_wrapper_get_state(), TaskControllerClient::StateMachineState::ProcessDDOP);
	CANNetworkManager::CANNetwork.deactivate_control_function(TestPartnerTC);
	CANNetworkManager::CANNetwork.deactivate_control_function(TestPartnerVT);
	CANNetworkManager::CANNetwork.deactivate_control_function(internalECU);

	CANHardwareInterface::stop();
	CANNetworkManager::CANNetwork.update();
}

static bool default_process_data_callback(std::uint16_t elementNumber,
                                          std::uint16_t DDI,
                                          TaskControllerClient::DefaultProcessDataSettings &returnedSettings,
                                          void *)
{
	// Handle two specific default process data variables as an example.
	// These are two variables in the bin object, which is element 3 in the object pool.
	if (3 == elementNumber)
	{
		switch (DDI)
		{
			case static_cast<std::uint16_t>(isobus::DataDescriptionIndex::MaximumVolumeContent):
			case static_cast<std::uint16_t>(isobus::DataDescriptionIndex::ActualVolumeContent):
			{
				returnedSettings.timeTriggerInterval_ms = 1000;
				returnedSettings.enableTimeTrigger = true;
				return true;
			}
			break;

			default:
			{
			}
			break;
		}
	}
	return false;
}

TEST_F(TaskControllerClientTest, DefaultProcessDataTest)
{
	auto ddop = std::make_shared<DeviceDescriptorObjectPool>();
	ddop->set_task_controller_compatibility_level(3);
	ASSERT_TRUE(ddop->deserialize_binary_object_pool(DerivedTestTCClient::testBinaryDDOP, sizeof(DerivedTestTCClient::testBinaryDDOP)));

	VirtualCANPlugin serverTC;
	serverTC.open();

	CANHardwareInterface::set_number_of_can_channels(1);
	CANHardwareInterface::assign_can_channel_frame_handler(0, std::make_shared<VirtualCANPlugin>());
	CANHardwareInterface::start(false);

	auto internalECU = test_helpers::claim_internal_control_function(0x80, 0, time_source);
	auto TestPartnerTC = test_helpers::force_claim_partnered_control_function(0xDF, 0);

	DerivedTestTCClient interfaceUnderTest(TestPartnerTC, internalECU);

	time_source.update_for_ms(50);
	interfaceUnderTest.update();

	CANMessageFrame testFrame = {};

	ASSERT_TRUE(internalECU->get_address_valid());
	ASSERT_TRUE(TestPartnerTC->get_address_valid());
	interfaceUnderTest.configure(ddop, 1, 32, 32, true, false, true, false, true);
	interfaceUnderTest.initialize(false);
	interfaceUnderTest.add_default_process_data_requested_callback(default_process_data_callback, &interfaceUnderTest);
	interfaceUnderTest.test_wrapper_set_state(TaskControllerClient::StateMachineState::Connected);

	// Force a status message out of the TC
	testFrame.identifier = (0x18CBFF00 | static_cast<std::uint32_t>(TestPartnerTC->get_address()));
	testFrame.dataLength = CAN_DATA_LENGTH;
	testFrame.data[0] = 0xFE; // Status mux
	testFrame.data[1] = 0xFF; // Element number, set to not available
	testFrame.data[2] = 0xFF; // DDI (N/A)
	testFrame.data[3] = 0xFF; // DDI (N/A)
	testFrame.data[4] = 0x01; // Status (task active)
	testFrame.data[5] = 0x00; // Command address
	testFrame.data[6] = 0x00; // Command
	testFrame.data[7] = 0xFF; // Reserved
	CANNetworkManager::CANNetwork.process_receive_can_message_frame(testFrame);
	CANNetworkManager::CANNetwork.update();

	// Send a request for the default process data DDI
	testFrame.identifier = (0x18CB0000 | (static_cast<std::uint32_t>(internalECU->get_address()) << 8) | static_cast<std::uint32_t>(TestPartnerTC->get_address()));
	testFrame.data[0] = 0x02; // Mux + Element LSNibble
	testFrame.data[1] = 0x00; // Element MSB
	testFrame.data[2] = 0xFF; // DDI
	testFrame.data[3] = 0xDF; // DDI
	testFrame.data[4] = 0x00;
	testFrame.data[5] = 0x00;
	testFrame.data[6] = 0x00;
	testFrame.data[7] = 0x00;
	CANNetworkManager::CANNetwork.process_receive_can_message_frame(testFrame);
	CANNetworkManager::CANNetwork.update();
	interfaceUnderTest.update();

	CANNetworkManager::CANNetwork.deactivate_control_function(TestPartnerTC);
	CANNetworkManager::CANNetwork.deactivate_control_function(internalECU);

	CANHardwareInterface::stop();
	CANNetworkManager::CANNetwork.update();
}

static std::uint32_t reenteringRequestValueCalls = 0;

static bool request_value_and_trigger_another(std::uint16_t elementNumber, std::uint16_t DDI, std::int32_t &value, void *parentPointer)
{
	reenteringRequestValueCalls++;
	if (1 == reenteringRequestValueCalls)
	{
		static_cast<TaskControllerClient *>(parentPointer)->on_value_changed_trigger(elementNumber, DDI + 1);
	}
	value = 1;
	return true;
}

TEST_F(TaskControllerClientTest, RequestValueCallbackCanTriggerAnotherValue)
{
	CANHardwareInterface::set_number_of_can_channels(1);
	CANHardwareInterface::assign_can_channel_frame_handler(0, std::make_shared<VirtualCANPlugin>());
	CANHardwareInterface::start(false);

	auto internalECU = test_helpers::claim_internal_control_function(0x87, 0, time_source);
	auto TestPartnerTC = test_helpers::force_claim_partnered_control_function(0xF7, 0);

	DerivedTestTCClient interfaceUnderTest(TestPartnerTC, internalECU);
	interfaceUnderTest.initialize(false);
	interfaceUnderTest.configure(std::make_shared<DeviceDescriptorObjectPool>(), 1, 32, 32, true, false, true, false, true);
	interfaceUnderTest.add_request_value_callback(request_value_and_trigger_another, &interfaceUnderTest);
	interfaceUnderTest.test_wrapper_set_state(TaskControllerClient::StateMachineState::Connected);

	reenteringRequestValueCalls = 0;
	interfaceUnderTest.on_value_changed_trigger(0x4, 0x3);
	interfaceUnderTest.update();
	interfaceUnderTest.update();
	EXPECT_EQ(2u, reenteringRequestValueCalls);

	interfaceUnderTest.terminate();
	CANHardwareInterface::stop();
	CANNetworkManager::CANNetwork.deactivate_control_function(TestPartnerTC);
	CANNetworkManager::CANNetwork.deactivate_control_function(internalECU);
}

static std::uint32_t lateRequestValueCalls = 0;

static bool late_request_value_callback(std::uint16_t, std::uint16_t, std::int32_t &value, void *)
{
	lateRequestValueCalls++;
	value = 1;
	return true;
}

static bool request_value_and_register_another(std::uint16_t elementNumber, std::uint16_t DDI, std::int32_t &value, void *parentPointer)
{
	bool retVal = false;
	if (0x3 == DDI)
	{
		auto client = static_cast<TaskControllerClient *>(parentPointer);
		client->add_request_value_callback(late_request_value_callback, nullptr);
		client->on_value_changed_trigger(elementNumber, 0x10);
		value = 1;
		retVal = true;
	}
	return retVal;
}

TEST_F(TaskControllerClientTest, RequestValueCallbackRegisteredDuringDispatchIsCalled)
{
	CANHardwareInterface::set_number_of_can_channels(1);
	CANHardwareInterface::assign_can_channel_frame_handler(0, std::make_shared<VirtualCANPlugin>());
	CANHardwareInterface::start(false);

	auto internalECU = test_helpers::claim_internal_control_function(0x87, 0, time_source);
	auto TestPartnerTC = test_helpers::force_claim_partnered_control_function(0xF7, 0);

	DerivedTestTCClient interfaceUnderTest(TestPartnerTC, internalECU);
	interfaceUnderTest.initialize(false);
	interfaceUnderTest.configure(std::make_shared<DeviceDescriptorObjectPool>(), 1, 32, 32, true, false, true, false, true);
	interfaceUnderTest.add_request_value_callback(request_value_and_register_another, &interfaceUnderTest);
	interfaceUnderTest.test_wrapper_set_state(TaskControllerClient::StateMachineState::Connected);

	lateRequestValueCalls = 0;
	interfaceUnderTest.on_value_changed_trigger(0x4, 0x3);
	interfaceUnderTest.update();
	interfaceUnderTest.update();
	EXPECT_EQ(1u, lateRequestValueCalls);

	interfaceUnderTest.terminate();
	CANHardwareInterface::stop();
	CANNetworkManager::CANNetwork.deactivate_control_function(TestPartnerTC);
	CANNetworkManager::CANNetwork.deactivate_control_function(internalECU);
}

static std::int32_t valueSeenBySecondCallback = 0;

static bool write_value_and_decline(std::uint16_t, std::uint16_t, std::int32_t &value, void *)
{
	value = 99;
	return false;
}

static bool record_value_and_accept(std::uint16_t, std::uint16_t, std::int32_t &value, void *)
{
	valueSeenBySecondCallback = value;
	value = 1;
	return true;
}

TEST_F(TaskControllerClientTest, DeclinedRequestValueIsIgnored)
{
	VirtualCANPlugin serverTC;
	serverTC.open();

	CANHardwareInterface::set_number_of_can_channels(1);
	CANHardwareInterface::assign_can_channel_frame_handler(0, std::make_shared<VirtualCANPlugin>());
	CANHardwareInterface::start(false);

	auto internalECU = test_helpers::claim_internal_control_function(0x87, 0, time_source);
	auto TestPartnerTC = test_helpers::force_claim_partnered_control_function(0xF7, 0);

	DerivedTestTCClient interfaceUnderTest(TestPartnerTC, internalECU);
	interfaceUnderTest.initialize(false);
	auto suppliedBytes = std::make_shared<std::vector<std::uint8_t>>(1, 0x00); // Not checked, unlike a pool object, which would refuse the measurement
	interfaceUnderTest.configure(suppliedBytes, 1, 32, 32, true, false, true, false, true);
	interfaceUnderTest.add_request_value_callback(write_value_and_decline, nullptr);
	interfaceUnderTest.add_request_value_callback(record_value_and_accept, nullptr);
	interfaceUnderTest.test_wrapper_set_state(TaskControllerClient::StateMachineState::Connected);

	valueSeenBySecondCallback = -1;
	interfaceUnderTest.on_value_changed_trigger(0x4, 0x3);
	interfaceUnderTest.update();
	EXPECT_EQ(0, valueSeenBySecondCallback);

	// Minimum threshold of 16 for element 0x5A, DDI 0x3A19
	valueSeenBySecondCallback = -1;
	CANNetworkManager::CANNetwork.process_receive_can_message_frame(test_helpers::create_message_frame_raw(0x18CB87F7, { 0xA6, 0x05, 0x19, 0x3A, 0x10, 0x00, 0x00, 0x00 }));
	CANNetworkManager::CANNetwork.update();
	interfaceUnderTest.update();
	EXPECT_EQ(0, valueSeenBySecondCallback);

	// With nobody answering, the declined 99 must not cross the threshold
	interfaceUnderTest.remove_request_value_callback(record_value_and_accept, nullptr);
	CANMessageFrame testFrame = {};
	time_source.update_for_ms(5);
	while (!serverTC.get_queue_empty())
	{
		serverTC.read_frame(testFrame);
	}
	interfaceUnderTest.update();
	time_source.update_for_ms(5);
	while (!serverTC.get_queue_empty())
	{
		serverTC.read_frame(testFrame);
		EXPECT_NE(0x03, testFrame.data[0] & 0x0F); // Value
	}

	interfaceUnderTest.terminate();
	CANHardwareInterface::stop();
	CANNetworkManager::CANNetwork.deactivate_control_function(TestPartnerTC);
	CANNetworkManager::CANNetwork.deactivate_control_function(internalECU);
}

static bool request_value_and_restart(std::uint16_t, std::uint16_t, std::int32_t &value, void *parentPointer)
{
	static_cast<TaskControllerClient *>(parentPointer)->restart();
	value = 1;
	return true;
}

static bool value_command_and_restart(std::uint16_t, std::uint16_t, std::int32_t, void *parentPointer)
{
	static_cast<TaskControllerClient *>(parentPointer)->restart();
	return true;
}

TEST_F(TaskControllerClientTest, NoAnswerIsSentAfterACallbackRestartsTheClient)
{
	VirtualCANPlugin serverTC;
	serverTC.open();

	CANHardwareInterface::set_number_of_can_channels(1);
	CANHardwareInterface::assign_can_channel_frame_handler(0, std::make_shared<VirtualCANPlugin>());
	CANHardwareInterface::start(false);

	auto internalECU = test_helpers::claim_internal_control_function(0x88, 0, time_source);
	auto TestPartnerTC = test_helpers::force_claim_partnered_control_function(0xF8, 0);

	DerivedTestTCClient interfaceUnderTest(TestPartnerTC, internalECU);
	interfaceUnderTest.initialize(false);
	auto suppliedBytes = std::make_shared<std::vector<std::uint8_t>>(1, 0x00); // Not checked, unlike a pool object, which would refuse the measurement
	interfaceUnderTest.configure(suppliedBytes, 1, 32, 32, true, false, true, false, true);
	interfaceUnderTest.add_request_value_callback(request_value_and_restart, &interfaceUnderTest);
	interfaceUnderTest.add_value_command_callback(value_command_and_restart, &interfaceUnderTest);

	CANMessageFrame testFrame = {};
	const auto expect_no_answer_sent = [&]() {
		time_source.update_for_ms(5);
		while (!serverTC.get_queue_empty())
		{
			serverTC.read_frame(testFrame);
			EXPECT_NE(0x03, testFrame.data[0] & 0x0F); // Value
			EXPECT_NE(0x0D, testFrame.data[0] & 0x0F); // PDACK
		}
	};

	time_source.update_for_ms(5);
	while (!serverTC.get_queue_empty())
	{
		serverTC.read_frame(testFrame);
	}

	interfaceUnderTest.test_wrapper_set_state(TaskControllerClient::StateMachineState::Connected);
	interfaceUnderTest.on_value_changed_trigger(0x4, 0x3);
	interfaceUnderTest.update();
	EXPECT_EQ(TaskControllerClient::StateMachineState::Disconnected, interfaceUnderTest.test_wrapper_get_state());
	expect_no_answer_sent();
	interfaceUnderTest.update();

	// Set value and acknowledge for element 4, DDI 3
	interfaceUnderTest.test_wrapper_set_state(TaskControllerClient::StateMachineState::Connected);
	CANNetworkManager::CANNetwork.process_receive_can_message_frame(test_helpers::create_message_frame_raw(0x18CB88F8, { 0x4A, 0x00, 0x03, 0x00, 0x01, 0x00, 0x00, 0x00 }));
	CANNetworkManager::CANNetwork.update();
	interfaceUnderTest.update();
	EXPECT_EQ(TaskControllerClient::StateMachineState::Disconnected, interfaceUnderTest.test_wrapper_get_state());
	expect_no_answer_sent();
	interfaceUnderTest.update();

	// Minimum threshold of 0 for element 4, DDI 3
	interfaceUnderTest.test_wrapper_set_state(TaskControllerClient::StateMachineState::Connected);
	CANNetworkManager::CANNetwork.process_receive_can_message_frame(test_helpers::create_message_frame_raw(0x18CB88F8, { 0x46, 0x00, 0x03, 0x00, 0x00, 0x00, 0x00, 0x00 }));
	CANNetworkManager::CANNetwork.update();
	interfaceUnderTest.update();
	EXPECT_EQ(TaskControllerClient::StateMachineState::Disconnected, interfaceUnderTest.test_wrapper_get_state());
	expect_no_answer_sent();
	interfaceUnderTest.update();

	interfaceUnderTest.terminate();
	CANHardwareInterface::stop();
	CANNetworkManager::CANNetwork.deactivate_control_function(TestPartnerTC);
	CANNetworkManager::CANNetwork.deactivate_control_function(internalECU);
}

static std::array<std::uint32_t, 3> defaultCallbackCalls;

static bool default_callback_to_remove(std::uint16_t, std::uint16_t, TaskControllerClient::DefaultProcessDataSettings &, void *)
{
	defaultCallbackCalls[1]++;
	return false;
}

static bool default_callback_removing_the_next(std::uint16_t, std::uint16_t, TaskControllerClient::DefaultProcessDataSettings &, void *parentPointer)
{
	defaultCallbackCalls[0]++;
	static_cast<TaskControllerClient *>(parentPointer)->remove_default_process_data_requested_callback(default_callback_to_remove, nullptr);
	return false;
}

static bool default_callback_after_removal(std::uint16_t, std::uint16_t, TaskControllerClient::DefaultProcessDataSettings &, void *)
{
	defaultCallbackCalls[2]++;
	return false;
}

TEST_F(TaskControllerClientTest, DefaultProcessDataCallbackCanRemoveAnother)
{
	auto ddop = std::make_shared<DeviceDescriptorObjectPool>();
	ddop->set_task_controller_compatibility_level(3);
	ASSERT_TRUE(ddop->deserialize_binary_object_pool(DerivedTestTCClient::testBinaryDDOP, sizeof(DerivedTestTCClient::testBinaryDDOP)));

	CANHardwareInterface::set_number_of_can_channels(1);
	CANHardwareInterface::assign_can_channel_frame_handler(0, std::make_shared<VirtualCANPlugin>());
	CANHardwareInterface::start(false);

	auto internalECU = test_helpers::claim_internal_control_function(0x89, 0, time_source);
	auto TestPartnerTC = test_helpers::force_claim_partnered_control_function(0xF9, 0);

	DerivedTestTCClient interfaceUnderTest(TestPartnerTC, internalECU);
	interfaceUnderTest.configure(ddop, 1, 32, 32, true, false, true, false, true);
	interfaceUnderTest.initialize(false);
	interfaceUnderTest.add_default_process_data_requested_callback(default_callback_removing_the_next, &interfaceUnderTest);
	interfaceUnderTest.add_default_process_data_requested_callback(default_callback_to_remove, nullptr);
	interfaceUnderTest.add_default_process_data_requested_callback(default_callback_after_removal, nullptr);
	interfaceUnderTest.test_wrapper_set_state(TaskControllerClient::StateMachineState::Connected);

	// Request default process data from element 0
	defaultCallbackCalls.fill(0);
	CANNetworkManager::CANNetwork.process_receive_can_message_frame(test_helpers::create_message_frame_raw(0x18CB89F9, { 0x02, 0x00, 0xFF, 0xDF, 0x00, 0x00, 0x00, 0x00 }));
	CANNetworkManager::CANNetwork.update();
	interfaceUnderTest.update();

	EXPECT_GT(defaultCallbackCalls[0], 0u);
	EXPECT_EQ(0u, defaultCallbackCalls[1]);
	EXPECT_EQ(defaultCallbackCalls[0], defaultCallbackCalls[2]);

	interfaceUnderTest.terminate();
	CANHardwareInterface::stop();
	CANNetworkManager::CANNetwork.deactivate_control_function(TestPartnerTC);
	CANNetworkManager::CANNetwork.deactivate_control_function(internalECU);
}

TEST_F(TaskControllerClientTest, StatusMessagesAreAtLeast200msApartWhenOneWasLate)
{
	VirtualCANPlugin serverTC;
	serverTC.open();

	CANHardwareInterface::set_number_of_can_channels(1);
	CANHardwareInterface::assign_can_channel_frame_handler(0, std::make_shared<VirtualCANPlugin>());
	CANHardwareInterface::start(false);

	auto internalECU = test_helpers::claim_internal_control_function(0x8A, 0, time_source);
	auto tcPartner = test_helpers::force_claim_partnered_control_function(0xFD, 0);

	DerivedTestTCClient interfaceUnderTest(tcPartner, internalECU);
	interfaceUnderTest.initialize(false);

	CANMessageFrame testFrame = {};
	while (serverTC.read_frame(testFrame, 10))
	{
		// Get the virtual CAN plugin back to a known state
	}

	// Runs update() after the given delay and tells whether it sent a Client Task message.
	// The TC status comes first, so the client stays connected.
	const auto status_sent_after_ms = [this, &interfaceUnderTest, &serverTC, &tcPartner](std::uint32_t delay_ms) {
		CANMessageFrame frame = {};
		bool foundStatus = false;
		time_source.simulate_delay_ms(delay_ms);
		CANNetworkManager::CANNetwork.process_receive_can_message_frame(test_helpers::create_message_frame_broadcast(5, 0xCB00, tcPartner, { 0xFE, 0xFF, 0xFF, 0xFF, 0x00, 0x00, 0x00, 0xFF }));
		CANNetworkManager::CANNetwork.update();
		interfaceUnderTest.update();
		CANHardwareInterface::update();
		while (serverTC.read_frame(frame, 10))
		{
			foundStatus |= (0xCB00 == CANIdentifier(frame.identifier).get_parameter_group_number()) && (0xFF == frame.data[0]);
		}
		return foundStatus;
	};

	// The first status message starts the grid (time S)
	interfaceUnderTest.test_wrapper_set_state(TaskControllerClient::StateMachineState::SendStatusMessage);
	ASSERT_TRUE(status_sent_after_ms(0));
	interfaceUnderTest.test_wrapper_set_state(TaskControllerClient::StateMachineState::Connected);
	EXPECT_FALSE(status_sent_after_ms(1999));

	// The status due at S + 2000 ms goes out 1900 ms late. The next one is due on the grid at S + 4000 ms,
	// but it waits until 200 ms after the late one (ISO 11783-10:2015 B.8.2)
	ASSERT_TRUE(status_sent_after_ms(1901));
	EXPECT_FALSE(status_sent_after_ms(100));
	EXPECT_FALSE(status_sent_after_ms(99));
	EXPECT_TRUE(status_sent_after_ms(1));

	// The grid did not move: the next status is due at S + 6000 ms
	EXPECT_FALSE(status_sent_after_ms(1899));
	EXPECT_TRUE(status_sent_after_ms(1));

	interfaceUnderTest.terminate();
}

struct ProcessDataSeen
{
	std::uint32_t valueCommands = 0;
	std::uint32_t requestValues = 0;
};

static bool count_value_command(std::uint16_t, std::uint16_t, std::int32_t, void *parentPointer)
{
	static_cast<ProcessDataSeen *>(parentPointer)->valueCommands++;
	return true;
}

static bool count_request_value(std::uint16_t, std::uint16_t, std::int32_t &value, void *parentPointer)
{
	static_cast<ProcessDataSeen *>(parentPointer)->requestValues++;
	value = 1;
	return true;
}

TEST_F(TaskControllerClientTest, ProcessDataForAnotherInternalControlFunctionIsIgnored)
{
	VirtualCANPlugin serverTC;
	serverTC.open();

	CANHardwareInterface::set_number_of_can_channels(1);
	CANHardwareInterface::assign_can_channel_frame_handler(0, std::make_shared<VirtualCANPlugin>());
	CANHardwareInterface::start(false);

	// Two clients in one process, sharing the TC partner
	auto firstECU = test_helpers::claim_internal_control_function(0x87, 0, time_source);
	auto secondECU = test_helpers::claim_internal_control_function(0x88, 0, time_source);
	auto tcPartner = test_helpers::force_claim_partnered_control_function(0xF7, 0);

	ProcessDataSeen firstSeen;
	ProcessDataSeen secondSeen;

	DerivedTestTCClient firstClient(tcPartner, firstECU);
	firstClient.initialize(false);
	firstClient.configure(std::make_shared<DeviceDescriptorObjectPool>(), 1, 32, 32, true, false, true, false, true);
	firstClient.add_value_command_callback(count_value_command, &firstSeen);
	firstClient.add_request_value_callback(count_request_value, &firstSeen);
	firstClient.test_wrapper_set_state(TaskControllerClient::StateMachineState::Connected);

	DerivedTestTCClient secondClient(tcPartner, secondECU);
	secondClient.initialize(false);
	secondClient.configure(std::make_shared<DeviceDescriptorObjectPool>(), 1, 32, 32, true, false, true, false, true);
	secondClient.add_value_command_callback(count_value_command, &secondSeen);
	secondClient.add_request_value_callback(count_request_value, &secondSeen);
	secondClient.test_wrapper_set_state(TaskControllerClient::StateMachineState::Connected);

	CANMessageFrame testFrame = {};
	while (serverTC.read_frame(testFrame, 10))
	{
		// Get the virtual CAN plugin back to a known state
	}

	// Value command for element 4, DDI 290 (0x0122), sent to the first client only
	CANNetworkManager::CANNetwork.process_receive_can_message_frame(test_helpers::create_message_frame_raw(0x18CB87F7, { 0x43, 0x00, 0x22, 0x01, 0x01, 0x00, 0x00, 0x00 }));
	// Request Value for the same element and DDI, sent to the first client only
	CANNetworkManager::CANNetwork.process_receive_can_message_frame(test_helpers::create_message_frame_raw(0x18CB87F7, { 0x42, 0x00, 0x22, 0x01, 0x00, 0x00, 0x00, 0x00 }));
	CANNetworkManager::CANNetwork.update();
	firstClient.update();
	secondClient.update();

	EXPECT_EQ(1u, firstSeen.valueCommands);
	EXPECT_EQ(1u, firstSeen.requestValues);
	EXPECT_EQ(0u, secondSeen.valueCommands);
	EXPECT_EQ(0u, secondSeen.requestValues);

	// Only the addressee answers the Request Value
	std::uint32_t answersFromFirst = 0;
	std::uint32_t answersFromSecond = 0;
	time_source.update_for_ms(5);
	while (serverTC.read_frame(testFrame, 10))
	{
		if (0x03 == (testFrame.data[0] & 0x0F)) // Value
		{
			if (0x87 == (testFrame.identifier & 0xFF))
			{
				answersFromFirst++;
			}
			else if (0x88 == (testFrame.identifier & 0xFF))
			{
				answersFromSecond++;
			}
		}
	}
	EXPECT_EQ(1u, answersFromFirst);
	EXPECT_EQ(0u, answersFromSecond);

	// A command for the second client reaches the second client only
	CANNetworkManager::CANNetwork.process_receive_can_message_frame(test_helpers::create_message_frame_raw(0x18CB88F7, { 0x43, 0x00, 0x22, 0x01, 0x01, 0x00, 0x00, 0x00 }));
	CANNetworkManager::CANNetwork.update();
	firstClient.update();
	secondClient.update();

	EXPECT_EQ(1u, firstSeen.valueCommands);
	EXPECT_EQ(1u, secondSeen.valueCommands);

	firstClient.terminate();
	secondClient.terminate();
	CANHardwareInterface::stop();
	CANNetworkManager::CANNetwork.deactivate_control_function(tcPartner);
	CANNetworkManager::CANNetwork.deactivate_control_function(firstECU);
	CANNetworkManager::CANNetwork.deactivate_control_function(secondECU);
}

class TaskControllerClientConnectedTest : public AgIsoStackTestFixture
{
protected:
	static constexpr std::uint8_t CLIENT_ADDRESS = 0xB1;
	static constexpr std::uint8_t TC_ADDRESS = 0xE2;
	static constexpr std::size_t DEVICE_OBJECT_SIZE = 55; // The device object at the start of testBinaryDDOP, up to the end of its localization label

	void SetUp() override
	{
		AgIsoStackTestFixture::SetUp();
		serverTC.open();

		CANHardwareInterface::set_number_of_can_channels(1);
		CANHardwareInterface::assign_can_channel_frame_handler(0, std::make_shared<VirtualCANPlugin>());
		CANHardwareInterface::start(false);

		internalECU = test_helpers::claim_internal_control_function(CLIENT_ADDRESS, 0, time_source);
		partnerTC = test_helpers::force_claim_partnered_control_function(TC_ADDRESS, 0);

		client = std::make_unique<DerivedTestTCClient>(partnerTC, internalECU);
		client->initialize(false);
	}

	void TearDown() override
	{
		client->terminate();
		client.reset();
		AgIsoStackTestFixture::TearDown();
	}

	struct MeasurementKind
	{
		std::uint8_t command;
		std::int32_t start;
		std::int32_t stop;
	};

	// Time interval, distance interval, minimum, maximum and change
	static constexpr std::array<MeasurementKind, 5> MEASUREMENTS = { { { 0x04, 100, 0 },
		                                                                 { 0x05, 10, 0 },
		                                                                 { 0x06, -1000, std::numeric_limits<std::int32_t>::max() },
		                                                                 { 0x07, 1000, -std::numeric_limits<std::int32_t>::max() },
		                                                                 { 0x08, 1, 0 } } };
	static constexpr std::array<std::uint8_t, 4> TC_VERSIONS = { 0, 2, 3, 4 }; // 0 is also what the client has until the TC reports its version
	static constexpr std::array<std::uint8_t, 4> WALKED_MEASUREMENTS = { 0x04, 0x06, 0x07, 0x08 }; // Time interval, minimum, maximum and change

	class CallbackLogger : public CANStackLogger
	{
	public:
		void sink_CAN_stack_log(LoggingLevel, const std::string &text) override
		{
			onLog(text);
		}

		std::function<void(const std::string &)> onLog; ///< Called for every logged line
	};

	// Holds up the first thread that reads the time
	class PausingTimeSource : public TimeSource
	{
	public:
		std::uint32_t get_current_time_ms() const override
		{
			if (!paused.exchange(true))
			{
				std::this_thread::sleep_for(std::chrono::milliseconds(50));
			}
			return 100000;
		}

		std::uint64_t get_current_time_us() const override
		{
			return 100000000;
		}

		mutable std::atomic<bool> paused{ false };
	};

	void queue_message(std::initializer_list<std::uint8_t> data)
	{
		const std::uint32_t identifier = 0x18CB0000 | (static_cast<std::uint32_t>(CLIENT_ADDRESS) << 8) | TC_ADDRESS;
		CANNetworkManager::CANNetwork.process_receive_can_message_frame(test_helpers::create_message_frame_raw(identifier, data));
		CANNetworkManager::CANNetwork.update();
	}

	void receive(std::initializer_list<std::uint8_t> data)
	{
		queue_message(data);
		client->test_wrapper_process_rx_messages();
	}

	void receive_command(std::uint8_t command, std::int32_t value, std::uint8_t element = 4, std::uint16_t ddi = 3)
	{
		const auto raw = static_cast<std::uint32_t>(value);
		receive({ static_cast<std::uint8_t>(((element & 0x0F) << 4) | command),
		          static_cast<std::uint8_t>(element >> 4),
		          static_cast<std::uint8_t>(ddi),
		          static_cast<std::uint8_t>(ddi >> 8),
		          static_cast<std::uint8_t>(raw),
		          static_cast<std::uint8_t>(raw >> 8),
		          static_cast<std::uint8_t>(raw >> 16),
		          static_cast<std::uint8_t>(raw >> 24) });
	}

	void receive_version(std::uint8_t version)
	{
		receive({ 0x10, version, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
	}

	void queue_status(std::uint8_t status = 0x01) // Task totals active
	{
		CANNetworkManager::CANNetwork.process_receive_can_message_frame(test_helpers::create_message_frame_broadcast(5, 0xCB00, partnerTC, { 0xFE, 0xFF, 0xFF, 0xFF, status, 0x00, 0x00, 0xFF }));
		CANNetworkManager::CANNetwork.update();
	}

	void queue_nack()
	{
		const std::uint32_t identifier = 0x18E80000 | (static_cast<std::uint32_t>(CLIENT_ADDRESS) << 8) | TC_ADDRESS;
		CANNetworkManager::CANNetwork.process_receive_can_message_frame(test_helpers::create_message_frame_raw(identifier, { 0x01, 0xFF, 0xFF, 0xFF, 0xFF, 0x00, 0xCB, 0x00 }));
		CANNetworkManager::CANNetwork.update();
	}

	void connect()
	{
		client->test_wrapper_set_state(TaskControllerClient::StateMachineState::Connected);
		queue_status();
		client->test_wrapper_process_rx_messages();
		read_sent_frames();
	}

	// Two measurements, so that a walk over them goes on after the first
	void connect_with_two_measurements(std::uint8_t command)
	{
		connect();
		receive({ static_cast<std::uint8_t>(0x40 | command), 0x00, 0x03, 0x00, 0x01, 0x00, 0x00, 0x00 });
		receive({ static_cast<std::uint8_t>(0x50 | command), 0x00, 0x03, 0x00, 0x01, 0x00, 0x00, 0x00 });
		time_source.simulate_delay_ms(2); // Makes a time interval of 1 ms due
		valueRequests = 0;
	}

	void expect_callback_ends_the_walk(TaskControllerClient::RequestValueCommandCallback callback, const std::string &label)
	{
		client->add_request_value_callback(callback, this);
		for (const std::uint8_t command : WALKED_MEASUREMENTS)
		{
			connect_with_two_measurements(command);
			client->update();
			EXPECT_EQ(1u, valueRequests) << label << ", command " << static_cast<int>(command);
			EXPECT_FALSE(client->get_is_connected()) << label << ", command " << static_cast<int>(command);
			EXPECT_TRUE(sent_frames(0x03).empty()) << label << ", command " << static_cast<int>(command);
			client->update(); // Drops the measurements
		}
		client->remove_request_value_callback(callback, this);
	}

	// Repeats the work while a thread reads upload chunks as the transport protocol does, and counts the chunks that mix two pools
	std::uint32_t count_mixed_chunks_during(std::uint32_t minimumRepetitions, const std::function<void(std::uint32_t)> &work)
	{
		constexpr std::uint32_t MINIMUM_CHUNKS = 100;
		std::atomic<bool> done{ false };
		std::atomic<std::uint32_t> chunks{ 0 };
		std::atomic<std::uint32_t> mixedChunks{ 0 };
		std::thread networkThread([this, &done, &chunks, &mixedChunks]() {
			std::array<std::uint8_t, 7> chunk = {};

			while (!done)
			{
				if (client->test_wrapper_process_internal_object_pool_upload_callback(0, 7, 7, chunk.data(), client.get()))
				{
					chunks++;
					if (static_cast<std::ptrdiff_t>(chunk.size()) != std::count(chunk.begin(), chunk.end(), chunk.front()))
					{
						mixedChunks++;
					}
				}
			}
		});

		for (std::uint32_t i = 0; (i < minimumRepetitions) || (chunks < MINIMUM_CHUNKS); i++)
		{
			work(i);
		}
		done = true;
		networkThread.join();
		return mixedChunks;
	}

	void fill_transmit_queue()
	{
		CANMessageFrame frame = {};
		frame.identifier = 0x18FF00B1;
		frame.isExtendedFrame = true;
		frame.dataLength = 8;
		while (CANHardwareInterface::transmit_can_frame(frame))
		{
		}
	}

	std::vector<CANMessageFrame> read_sent_frames()
	{
		std::vector<CANMessageFrame> frames;
		CANMessageFrame frame = {};

		time_source.update_for_ms(5);
		while (!serverTC.get_queue_empty())
		{
			serverTC.read_frame(frame);
			frames.push_back(frame);
		}
		return frames;
	}

	std::vector<CANMessageFrame> sent_frames(std::uint8_t command)
	{
		std::vector<CANMessageFrame> processDataFrames;

		for (const auto &frame : read_sent_frames())
		{
			if ((0xCB00 == CANIdentifier(frame.identifier).get_parameter_group_number()) && (command == (frame.data[0] & 0x0F)))
			{
				processDataFrames.push_back(frame);
			}
		}
		return processDataFrames;
	}

	static constexpr auto THRESHOLD_AND_CHANGE_TRIGGERS = static_cast<std::uint8_t>(static_cast<std::uint8_t>(task_controller_object::DeviceProcessDataObject::AvailableTriggerMethods::ThresholdLimits) |
	                                                                                static_cast<std::uint8_t>(task_controller_object::DeviceProcessDataObject::AvailableTriggerMethods::OnChange));

	std::shared_ptr<DeviceDescriptorObjectPool> make_pool(std::uint16_t ddi, std::uint8_t version = 4, std::uint8_t triggers = THRESHOLD_AND_CHANGE_TRIGGERS)
	{
		constexpr std::uint16_t ELEMENT_ID = 1;
		constexpr std::uint16_t PROCESS_DATA_ID = 2;
		const auto properties = static_cast<std::uint8_t>(task_controller_object::DeviceProcessDataObject::PropertiesBit::MemberOfDefaultSet);
		auto pool = std::make_shared<DeviceDescriptorObjectPool>(version);

		EXPECT_TRUE(pool->add_device("Test", "1.0", "123", "I++1.0", { 0x01 }, std::vector<std::uint8_t>(), internalECU->get_NAME().get_full_name()));
		EXPECT_TRUE(pool->add_device_element("Device", 0, 0, task_controller_object::DeviceElementObject::Type::Device, ELEMENT_ID));
		EXPECT_TRUE(pool->add_device_process_data("Value", ddi, NULL_OBJECT_ID, properties, triggers, PROCESS_DATA_ID));
		std::static_pointer_cast<task_controller_object::DeviceElementObject>(pool->get_object_by_id(ELEMENT_ID))->add_reference_to_child_object(PROCESS_DATA_ID);
		return pool;
	}

	std::shared_ptr<std::vector<std::uint8_t>> make_binary_pool(std::uint16_t ddi, std::uint8_t version = 4)
	{
		auto binaryPool = std::make_shared<std::vector<std::uint8_t>>();

		EXPECT_TRUE(make_pool(ddi, version)->generate_binary_object_pool(*binaryPool));
		return binaryPool;
	}

	// The element's designator is 20 characters of 2 bytes, within version 4's limit of 32 characters but over version 3's 32 bytes
	std::shared_ptr<DeviceDescriptorObjectPool> make_pool_with_long_designator()
	{
		std::string designator;
		for (std::uint8_t i = 0; i < 20; i++)
		{
			designator += "\xC3\xA9";
		}
		auto pool = make_pool(0x8D);
		pool->get_object_by_id(1)->set_designator(designator);
		return pool;
	}

	// Counts in matchingLines, until the test sets another log sink
	void count_logged_lines_containing(const std::string &text)
	{
		matchingLines = 0;
		lineCounter.onLog = [this, text](const std::string &line) { matchingLines += (std::string::npos != line.find(text)) ? 1 : 0; };
		CANStackLogger::set_can_stack_logger_sink(&lineCounter);
	}

	// The version our Version message reports, 0 if none was sent
	std::uint8_t reported_version()
	{
		std::uint8_t version = 0;

		EXPECT_TRUE(client->test_wrapper_send_request_version_response());
		for (const auto &frame : sent_frames(0x00))
		{
			if (0x10 == frame.data[0])
			{
				version = frame.data[1];
			}
		}
		return version;
	}

	std::vector<std::uint16_t> request_default_data()
	{
		offeredDDIs.clear();
		connect();
		receive({ 0x02, 0x00, 0xFF, 0xDF, 0x00, 0x00, 0x00, 0x00 });
		client->update();
		return offeredDDIs;
	}

	std::uint32_t announced_size()
	{
		client->test_wrapper_set_state(TaskControllerClient::StateMachineState::SendRequestTransferObjectPool);
		client->update();

		std::uint32_t size = 0;
		for (const auto &frame : sent_frames(0x01))
		{
			if (0x41 == frame.data[0])
			{
				size = static_cast<std::uint32_t>(frame.data[1]) |
				  (static_cast<std::uint32_t>(frame.data[2]) << 8) |
				  (static_cast<std::uint32_t>(frame.data[3]) << 16) |
				  (static_cast<std::uint32_t>(frame.data[4]) << 24);
			}
		}
		return size;
	}

	std::vector<std::uint8_t> read_upload()
	{
		constexpr std::uint32_t CHUNK_SIZE = 7;
		const std::uint32_t uploadSize = announced_size() + 1;
		std::vector<std::uint8_t> upload;
		std::array<std::uint8_t, CHUNK_SIZE> chunk = {};

		for (std::uint32_t offset = 0; offset < uploadSize; offset += CHUNK_SIZE)
		{
			const std::uint32_t chunkSize = std::min(CHUNK_SIZE, uploadSize - offset);

			EXPECT_TRUE(client->test_wrapper_process_internal_object_pool_upload_callback(0, offset, chunkSize, chunk.data(), client.get())) << "offset " << offset;
			upload.insert(upload.end(), chunk.begin(), chunk.begin() + chunkSize);
		}
		return upload;
	}

	void expect_whole_upload_of(const std::vector<std::uint8_t> &expected, const std::string &label)
	{
		std::array<std::uint8_t, 2> pastTheEnd = {};

		EXPECT_EQ(expected.size(), announced_size()) << label;

		const auto upload = read_upload();
		ASSERT_FALSE(upload.empty()) << label;
		EXPECT_EQ(0x61, upload.front()) << label;
		EXPECT_EQ(expected, std::vector<std::uint8_t>(upload.begin() + 1, upload.end())) << label;
		EXPECT_FALSE(client->test_wrapper_process_internal_object_pool_upload_callback(0, static_cast<std::uint32_t>(expected.size()), 2, pastTheEnd.data(), client.get())) << label;
	}

	void process_pool(const std::vector<std::uint8_t> &bytes)
	{
		client->test_wrapper_set_state(TaskControllerClient::StateMachineState::Disconnected);
		client->configure(std::make_shared<std::vector<std::uint8_t>>(bytes), 1, 32, 32, true, false, true, false, true);
		client->test_wrapper_set_state(TaskControllerClient::StateMachineState::ProcessDDOP);
		client->update();
	}

	void connect_with_another_pool()
	{
		client->test_wrapper_set_state(TaskControllerClient::StateMachineState::Disconnected);
		client->configure(make_pool(0x01), 1, 32, 32, true, false, true, false, true);
		connect();
	}

	void let_the_tc_delete_the_pool()
	{
		client->update();
		receive({ 0x91, 0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF }); // Deactivated
		client->update();
		receive({ 0xB1, 0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF }); // Deleted
	}

	void expect_replaced_pool_uploaded_whole(const std::vector<std::uint8_t> &expected, const std::string &label)
	{
		let_the_tc_delete_the_pool();
		EXPECT_EQ(TaskControllerClient::StateMachineState::ProcessDDOP, client->test_wrapper_get_state()) << label;
		client->update();
		EXPECT_EQ(TaskControllerClient::StateMachineState::SendRequestTransferObjectPool, client->test_wrapper_get_state()) << label;
		expect_whole_upload_of(expected, label);
	}

	// Element 0 has DDI 0x8D that can't be set, DDI 0x90 that can, and the property 0x46
	std::shared_ptr<DeviceDescriptorObjectPool> make_pool_with_a_settable_value_and_a_property()
	{
		const auto settable = static_cast<std::uint8_t>(task_controller_object::DeviceProcessDataObject::PropertiesBit::Settable);
		auto pool = make_pool(0x8D);
		auto element = std::static_pointer_cast<task_controller_object::DeviceElementObject>(pool->get_object_by_id(1));

		EXPECT_TRUE(pool->add_device_process_data("Settable", 0x90, NULL_OBJECT_ID, settable, THRESHOLD_AND_CHANGE_TRIGGERS, 3));
		EXPECT_TRUE(pool->add_device_property("Property", 1, 0x46, NULL_OBJECT_ID, 4));
		element->add_reference_to_child_object(3);
		element->add_reference_to_child_object(4);
		return pool;
	}

	void expect_acknowledgement(std::uint8_t version, std::uint8_t command, std::uint8_t element, std::uint16_t ddi, std::uint8_t errorCodes)
	{
		const std::string label = "TC version " + std::to_string(version) + ", command " + std::to_string(command) + ", element " + std::to_string(element) + ", DDI " + std::to_string(ddi);
		const std::array<std::uint8_t, 8> expected = { static_cast<std::uint8_t>(((element & 0x0F) << 4) | 0x0D),
			                                             static_cast<std::uint8_t>(element >> 4),
			                                             static_cast<std::uint8_t>(ddi),
			                                             static_cast<std::uint8_t>(ddi >> 8),
			                                             errorCodes,
			                                             static_cast<std::uint8_t>((4 == version) ? (0xF0 | command) : 0xFF),
			                                             0xFF,
			                                             0xFF };

		receive_command(command, 1, element, ddi);
		client->update();
		const auto acknowledgements = sent_frames(0x0D);
		ASSERT_EQ(1u, acknowledgements.size()) << label;
		EXPECT_TRUE(std::equal(expected.begin(), expected.end(), acknowledgements.front().data)) << label << ", error " << static_cast<int>(acknowledgements.front().data[4]);
	}

	std::size_t values_sent_for(std::int32_t value)
	{
		currentValue = value;
		client->update();
		return sent_frames(0x03).size();
	}

	void record_upload_results()
	{
		client->get_object_pool_upload_result_event_dispatcher().add_listener([this](const TaskControllerClient::ObjectPoolUploadResult &result) { uploadResults.push_back(result); });
	}

	// Expects one result since the last call, and forgets it
	void expect_upload_result(TaskControllerClient::ObjectPoolUploadResult::Outcome outcome,
	                          const std::string &label,
	                          std::uint8_t errorCodes = 0,
	                          std::uint8_t objectPoolErrorCodes = 0,
	                          std::uint16_t parentObjectID = NULL_OBJECT_ID,
	                          std::uint16_t faultyObjectID = NULL_OBJECT_ID)
	{
		ASSERT_EQ(1u, uploadResults.size()) << label;
		EXPECT_EQ(outcome, uploadResults.front().outcome) << label;
		EXPECT_EQ(errorCodes, uploadResults.front().errorCodes) << label;
		EXPECT_EQ(objectPoolErrorCodes, uploadResults.front().objectPoolErrorCodes) << label;
		EXPECT_EQ(parentObjectID, uploadResults.front().parentObjectID) << label;
		EXPECT_EQ(faultyObjectID, uploadResults.front().faultyObjectID) << label;
		uploadResults.clear();
	}

	static bool report_current_value(std::uint16_t, std::uint16_t, std::int32_t &value, void *parentPointer)
	{
		const auto fixture = static_cast<TaskControllerClientConnectedTest *>(parentPointer);
		fixture->valueRequests++;
		value = fixture->currentValue;
		return fixture->hasCurrentValue;
	}

	static bool take_value(std::uint16_t, std::uint16_t, std::int32_t, void *parentPointer)
	{
		auto fixture = static_cast<TaskControllerClientConnectedTest *>(parentPointer);

		fixture->valueCommands++;
		return fixture->acceptsValues;
	}

	static bool offer_minimum_threshold_of_100(std::uint16_t, std::uint16_t, TaskControllerClient::DefaultProcessDataSettings &settings, void *)
	{
		settings.enableMinimumWithinThresholdTrigger = true;
		settings.minimumWithinThreshold = 100;
		return true;
	}

	static bool offer_change_trigger_without_threshold(std::uint16_t, std::uint16_t, TaskControllerClient::DefaultProcessDataSettings &settings, void *)
	{
		settings.enableChangeThresholdTrigger = true;
		return true;
	}

	static bool record_offered_ddi(std::uint16_t, std::uint16_t ddi, TaskControllerClient::DefaultProcessDataSettings &, void *parentPointer)
	{
		static_cast<TaskControllerClientConnectedTest *>(parentPointer)->offeredDDIs.push_back(ddi);
		return false;
	}

	static bool restart_when_offered(std::uint16_t, std::uint16_t, TaskControllerClient::DefaultProcessDataSettings &, void *parentPointer)
	{
		static_cast<TaskControllerClient *>(parentPointer)->restart();
		return false;
	}

	static bool nack_and_answer(std::uint16_t, std::uint16_t, std::int32_t &value, void *parentPointer)
	{
		auto fixture = static_cast<TaskControllerClientConnectedTest *>(parentPointer);

		fixture->valueRequests++;
		fixture->queue_nack();
		value = 0;
		return true;
	}

	static bool restart_and_decline(std::uint16_t, std::uint16_t, std::int32_t &, void *parentPointer)
	{
		auto fixture = static_cast<TaskControllerClientConnectedTest *>(parentPointer);

		fixture->valueRequests++;
		fixture->client->restart();
		return false;
	}

	static bool reupload_and_decline(std::uint16_t, std::uint16_t, std::int32_t &, void *parentPointer)
	{
		auto fixture = static_cast<TaskControllerClientConnectedTest *>(parentPointer);

		fixture->valueRequests++;
		fixture->client->reupload_device_descriptor_object_pool(fixture->replacementPool);
		return false;
	}

	static bool count_requests(std::uint16_t, std::uint16_t, std::int32_t &, void *parentPointer)
	{
		static_cast<TaskControllerClientConnectedTest *>(parentPointer)->valueRequests++;
		return true;
	}

	static bool count_requests_slowly(std::uint16_t, std::uint16_t, std::int32_t &, void *parentPointer)
	{
		static_cast<TaskControllerClientConnectedTest *>(parentPointer)->valueRequests++;
		std::this_thread::sleep_for(std::chrono::microseconds(100));
		return true;
	}

	static bool queue_a_request_and_restart(std::uint16_t, std::uint16_t, std::int32_t &, void *parentPointer)
	{
		auto fixture = static_cast<TaskControllerClientConnectedTest *>(parentPointer);

		fixture->valueRequests++;
		fixture->queue_message({ 0x42, 0x00, 0x03, 0x00, 0x00, 0x00, 0x00, 0x00 });
		fixture->client->restart();
		return false;
	}

	static bool queue_a_request_and_restart_when_offered(std::uint16_t, std::uint16_t, TaskControllerClient::DefaultProcessDataSettings &, void *parentPointer)
	{
		auto fixture = static_cast<TaskControllerClientConnectedTest *>(parentPointer);

		fixture->queue_message({ 0x42, 0x00, 0x03, 0x00, 0x00, 0x00, 0x00, 0x00 });
		fixture->client->restart();
		return false;
	}

	VirtualCANPlugin serverTC;
	std::shared_ptr<InternalControlFunction> internalECU;
	std::shared_ptr<PartneredControlFunction> partnerTC;
	std::unique_ptr<DerivedTestTCClient> client;
	std::vector<std::uint16_t> offeredDDIs;
	std::int32_t currentValue = 0;
	bool hasCurrentValue = true;
	bool acceptsValues = true;
	std::uint32_t valueCommands = 0;
	std::atomic<std::uint32_t> valueRequests{ 0 };
	std::shared_ptr<std::vector<std::uint8_t>> replacementPool;
	CallbackLogger lineCounter;
	std::uint32_t matchingLines = 0;
	std::vector<TaskControllerClient::ObjectPoolUploadResult> uploadResults;
};

TEST_F(TaskControllerClientConnectedTest, DefaultDataIsReadFromTheSuppliedBytes)
{
	const std::vector<std::uint16_t> expected = { 0x8D };
	const auto bytes = make_binary_pool(0x8D);

	client->add_default_process_data_requested_callback(record_offered_ddi, this);
	client->configure(bytes, 1, 32, 32, true, false, true, false, true);
	EXPECT_EQ(expected, request_default_data()) << "vector";

	client->test_wrapper_set_state(TaskControllerClient::StateMachineState::Disconnected);
	client->configure(bytes->data(), static_cast<std::uint32_t>(bytes->size()), 1, 32, 32, true, false, true, false, true);
	EXPECT_EQ(expected, request_default_data()) << "pointer";
}

TEST_F(TaskControllerClientConnectedTest, TheDefaultDataRequestIsNotAskedAsAValue)
{
	client->add_request_value_callback(count_requests, this);
	connect();
	receive({ 0x02, 0x00, 0xFF, 0xDF, 0x00, 0x00, 0x00, 0x00 });
	receive({ 0x12, 0x00, 0xFF, 0xDF, 0x00, 0x00, 0x00, 0x00 }); // From element 1
	client->update();
	EXPECT_EQ(0u, valueRequests);
}

TEST_F(TaskControllerClientConnectedTest, OnlyMarkedDataIsOffered)
{
	const auto pool = make_pool(0x8D);
	EXPECT_TRUE(pool->add_device_process_data("Unmarked", 0x8E, NULL_OBJECT_ID, 0, THRESHOLD_AND_CHANGE_TRIGGERS, 3));
	std::static_pointer_cast<task_controller_object::DeviceElementObject>(pool->get_object_by_id(1))->add_reference_to_child_object(3);

	client->add_default_process_data_requested_callback(record_offered_ddi, this);
	client->configure(pool, 1, 32, 32, true, false, true, false, true);
	EXPECT_EQ(std::vector<std::uint16_t>{ 0x8D }, request_default_data());
}

TEST_F(TaskControllerClientConnectedTest, DefaultDataFollowsASwitchFromAPoolObjectToBytes)
{
	client->add_default_process_data_requested_callback(record_offered_ddi, this);
	client->configure(make_pool(0x8D), 1, 32, 32, true, false, true, false, true);
	EXPECT_EQ(std::vector<std::uint16_t>{ 0x8D }, request_default_data()) << "pool object";

	client->test_wrapper_set_state(TaskControllerClient::StateMachineState::Disconnected);
	client->configure(make_binary_pool(0x01), 1, 32, 32, true, false, true, false, true);
	EXPECT_EQ(std::vector<std::uint16_t>{ 0x01 }, request_default_data()) << "bytes";
}

TEST_F(TaskControllerClientConnectedTest, UnreadableBytesOfferNoDefaultData)
{
	client->add_default_process_data_requested_callback(record_offered_ddi, this);
	client->configure(DerivedTestTCClient::testBinaryDDOP, sizeof(DerivedTestTCClient::testBinaryDDOP), 1, 32, 32, true, false, true, false, true);
	EXPECT_TRUE(request_default_data().empty()) << "another client's bytes";

	client->test_wrapper_set_state(TaskControllerClient::StateMachineState::Disconnected);
	client->configure(std::make_shared<std::vector<std::uint8_t>>(std::vector<std::uint8_t>{ 'D', 'V', 'C' }), 1, 32, 32, true, false, true, false, true);
	EXPECT_TRUE(request_default_data().empty()) << "cut off bytes";
}

TEST_F(TaskControllerClientConnectedTest, OffersTheDefaultDataOfBothPoolVersions)
{
	client->add_default_process_data_requested_callback(record_offered_ddi, this);
	for (const std::uint8_t version : { 3, 4 })
	{
		client->test_wrapper_set_state(TaskControllerClient::StateMachineState::Disconnected);
		client->configure(make_binary_pool(0x8D, version), 1, 32, 32, true, false, true, false, true);
		EXPECT_EQ(std::vector<std::uint16_t>{ 0x8D }, request_default_data()) << "version " << static_cast<int>(version);
	}
}

TEST_F(TaskControllerClientConnectedTest, ReportsTheVersionOfItsObjectPool)
{
	for (const std::uint8_t version : { 4, 3 })
	{
		client->configure(make_pool(0x8D, version), 1, 32, 32, true, false, true, false, true);
		EXPECT_EQ(version, reported_version()) << "object, version " << static_cast<int>(version);

		client->configure(make_binary_pool(0x8D, version), 1, 32, 32, true, false, true, false, true);
		EXPECT_EQ(version, reported_version()) << "bytes, version " << static_cast<int>(version);
	}

	const auto bytes = make_binary_pool(0x8D, 3);
	const std::array<std::uint8_t, 3> elementTableID = { 'D', 'E', 'T' };
	const auto deviceObjectEnd = std::search(bytes->begin(), bytes->end(), elementTableID.begin(), elementTableID.end());
	client->configure(std::make_shared<std::vector<std::uint8_t>>(bytes->begin(), deviceObjectEnd), 1, 32, 32, true, false, true, false, true);
	EXPECT_EQ(3, reported_version()) << "nothing after the device object";
}

TEST_F(TaskControllerClientConnectedTest, ReportsTheVersionOfAReplacedObjectPool)
{
	client->configure(make_pool(0x8D), 1, 32, 32, true, false, true, false, true);
	connect();
	ASSERT_TRUE(client->reupload_device_descriptor_object_pool(make_pool(0x8D, 3)));
	EXPECT_EQ(3, reported_version());
}

TEST_F(TaskControllerClientConnectedTest, AReuploadInAnotherVersionReconnects)
{
	receive({ 0x10, 0x04, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF }); // TC version 4

	for (const std::uint8_t version : { 4, 3 })
	{
		client->restart();
		client->configure(make_pool(0x8D), 1, 32, 32, true, false, true, false, true);
		client->update();
		client->test_wrapper_set_state(TaskControllerClient::StateMachineState::SendRequestVersionResponse);
		client->update();
		connect();

		ASSERT_TRUE(client->reupload_device_descriptor_object_pool(make_pool(0x01, version)));
		let_the_tc_delete_the_pool();
		client->update();

		if (4 == version)
		{
			EXPECT_EQ(TaskControllerClient::StateMachineState::SendRequestTransferObjectPool, client->test_wrapper_get_state());
		}
		else
		{
			EXPECT_EQ(TaskControllerClient::StateMachineState::Disconnected, client->test_wrapper_get_state());
			client->update();
			EXPECT_EQ(TaskControllerClient::StateMachineState::WaitForStartUpDelay, client->test_wrapper_get_state());
			EXPECT_FALSE(client->test_wrapper_get_termination_requested());
		}
	}
}

TEST_F(TaskControllerClientConnectedTest, DefaultDataCallbackCanRestartTheClient)
{
	client->add_default_process_data_requested_callback(restart_when_offered, client.get());
	client->configure(make_binary_pool(0x8D), 1, 32, 32, true, false, true, false, true);
	request_default_data();
	EXPECT_EQ(TaskControllerClient::StateMachineState::WaitForStartUpDelay, client->test_wrapper_get_state());
	EXPECT_TRUE(sent_frames(0x0D).empty());
}

TEST_F(TaskControllerClientConnectedTest, EveryKindOfPoolIsUploadedWhole)
{
	const auto bytes = make_binary_pool(0x8D);

	receive({ 0x10, 0x04, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF }); // TC version 4, so the pool is generated as it was made
	client->configure(make_pool(0x8D), 1, 32, 32, true, false, true, false, true);
	client->test_wrapper_set_state(TaskControllerClient::StateMachineState::ProcessDDOP);
	client->update();
	expect_whole_upload_of(*bytes, "pool object");

	client->test_wrapper_set_state(TaskControllerClient::StateMachineState::Disconnected);
	client->configure(bytes->data(), static_cast<std::uint32_t>(bytes->size()), 1, 32, 32, true, false, true, false, true);
	expect_whole_upload_of(*bytes, "pointer");

	client->test_wrapper_set_state(TaskControllerClient::StateMachineState::Disconnected);
	client->configure(bytes, 1, 32, 32, true, false, true, false, true);
	expect_whole_upload_of(*bytes, "vector");
}

TEST_F(TaskControllerClientConnectedTest, KeepsTheObjectPoolUnchangedForAnOlderTaskController)
{
	std::vector<std::uint8_t> version4Bytes;
	std::vector<std::uint8_t> version3Bytes;
	const auto expectedPool = make_pool_with_long_designator();
	ASSERT_TRUE(expectedPool->generate_binary_object_pool(version4Bytes));
	expectedPool->set_task_controller_compatibility_level(3);
	ASSERT_TRUE(expectedPool->generate_binary_object_pool(version3Bytes));
	const auto pool = make_pool_with_long_designator();

	count_logged_lines_containing("didn't properly update");
	receive({ 0x10, 0x03, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF }); // TC version 3
	client->configure(pool, 1, 32, 32, true, false, true, false, true);
	client->test_wrapper_set_state(TaskControllerClient::StateMachineState::ProcessDDOP);
	client->update();
	expect_whole_upload_of(version3Bytes, "TC version 3");
	EXPECT_EQ(4, pool->get_task_controller_compatibility_level());
	EXPECT_EQ(40u, pool->get_object_by_id(1)->get_designator().size());

	receive({ 0x10, 0x04, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF }); // TC version 4
	client->test_wrapper_set_state(TaskControllerClient::StateMachineState::ProcessDDOP);
	client->update();
	expect_whole_upload_of(version4Bytes, "TC version 4");
	CANStackLogger::set_can_stack_logger_sink(&discardingLogger);
	EXPECT_EQ(0u, matchingLines);
}

TEST_F(TaskControllerClientConnectedTest, UploadsAPoolWithItsExtendedStructureLabelTurnedOff)
{
	for (const std::uint8_t version : { 3, 4 })
	{
		std::vector<std::uint8_t> expected;
		const auto expectedPool = make_pool_with_long_designator();
		expectedPool->set_task_controller_compatibility_level(version);
		ASSERT_TRUE(expectedPool->generate_binary_object_pool(expected));
		const auto pool = make_pool_with_long_designator();
		std::static_pointer_cast<task_controller_object::DeviceObject>(pool->get_object_by_id(0))->set_use_extended_structure_label(false);

		client->test_wrapper_set_state(TaskControllerClient::StateMachineState::Disconnected);
		receive({ 0x10, version, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF }); // TC version
		client->configure(pool, 1, 32, 32, true, false, true, false, true);
		client->test_wrapper_set_state(TaskControllerClient::StateMachineState::ProcessDDOP);
		client->update();
		expect_whole_upload_of(expected, "TC version " + std::to_string(version));
	}
}

TEST_F(TaskControllerClientConnectedTest, UploadsAPoolWithAnElementCalledDVCBeforeTheDevice)
{
	const auto pool = std::make_shared<DeviceDescriptorObjectPool>(4);
	const auto bytes = std::make_shared<std::vector<std::uint8_t>>();

	ASSERT_TRUE(pool->add_device_element("DVC", 0, 0, task_controller_object::DeviceElementObject::Type::Device, 1));
	ASSERT_TRUE(pool->add_device("", "", "", "I++1.0", { 0x01 }, {}, internalECU->get_NAME().get_full_name()));
	ASSERT_TRUE(pool->generate_binary_object_pool(*bytes));

	receive({ 0x10, 0x04, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF }); // TC version 4
	client->configure(pool, 1, 32, 32, true, false, true, false, true);
	client->test_wrapper_set_state(TaskControllerClient::StateMachineState::ProcessDDOP);
	client->update();
	expect_whole_upload_of(*bytes, "pool object");

	client->test_wrapper_set_state(TaskControllerClient::StateMachineState::Disconnected);
	client->configure(bytes, 1, 32, 32, true, false, true, false, true);
	EXPECT_EQ(4, reported_version());
}

TEST_F(TaskControllerClientConnectedTest, GeneratesThePoolOncePerTaskControllerVersion)
{
	receive({ 0x10, 0x03, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF }); // TC version 3
	client->configure(make_pool_with_long_designator(), 1, 32, 32, true, false, true, false, true);

	count_logged_lines_containing("truncated");
	for (std::uint8_t i = 0; i < 2; i++)
	{
		client->test_wrapper_set_state(TaskControllerClient::StateMachineState::ProcessDDOP);
		client->update();
	}
	CANStackLogger::set_can_stack_logger_sink(&discardingLogger);
	EXPECT_EQ(1u, matchingLines);
}

TEST_F(TaskControllerClientConnectedTest, WarnsWhenSuppliedBytesAreNewerThanTheTaskController)
{
	receive({ 0x10, 0x03, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF }); // TC version 3

	for (const std::uint8_t version : { 4, 3 })
	{
		const auto bytes = make_binary_pool(0x8D, version);

		count_logged_lines_containing("uploaded unchanged");
		process_pool(*bytes);
		expect_whole_upload_of(*bytes, "version " + std::to_string(version));
		CANStackLogger::set_can_stack_logger_sink(&discardingLogger);
		EXPECT_EQ((4 == version) ? 1u : 0u, matchingLines) << "version " << static_cast<int>(version);
	}
}

TEST_F(TaskControllerClientConnectedTest, DeviceObjectCanBeAnywhereInThePool)
{
	const std::uint8_t *const pool = DerivedTestTCClient::testBinaryDDOP;
	std::vector<std::uint8_t> deviceLast(pool + DEVICE_OBJECT_SIZE, pool + sizeof(DerivedTestTCClient::testBinaryDDOP));
	deviceLast.insert(deviceLast.end(), pool, pool + DEVICE_OBJECT_SIZE);

	// An element called "DVC" is not the device object, although its number 0 makes it look like one
	std::vector<std::uint8_t> elementCalledDVCFirst = { 'D', 'E', 'T', 0x64, 0x00, 0x02, 0x03, 'D', 'V', 'C', 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 };
	elementCalledDVCFirst.insert(elementCalledDVCFirst.end(), deviceLast.begin(), deviceLast.end());

	const std::vector<std::pair<std::string, std::vector<std::uint8_t>>> pools = { { "device object last", deviceLast }, { "element called DVC first", elementCalledDVCFirst } };
	for (const auto &labelAndBytes : pools)
	{
		process_pool(labelAndBytes.second);
		EXPECT_EQ(TaskControllerClient::StateMachineState::RequestStructureLabel, client->test_wrapper_get_state()) << labelAndBytes.first;

		client->test_wrapper_set_state(TaskControllerClient::StateMachineState::WaitForStructureLabelResponse);
		receive({ 0x11, 'I', '+', '+', '1', '.', '0', ' ' });
		EXPECT_EQ(TaskControllerClient::StateMachineState::RequestLocalizationLabel, client->test_wrapper_get_state()) << labelAndBytes.first;
	}
}

TEST_F(TaskControllerClientConnectedTest, PoolCutShortIsRefused)
{
	const std::uint8_t *const pool = DerivedTestTCClient::testBinaryDDOP;
	const std::vector<std::uint8_t> deviceOnly(pool, pool + DEVICE_OBJECT_SIZE);
	std::vector<std::uint8_t> elementFirst = { 'D', 'E', 'T', 0x64, 0x00, 0x01, 0x03, 'D', 'V', 'C', 0x00, 0x00, 0x00, 0x00, 0x01, 0x00, 0x65, 0x00 };
	elementFirst.insert(elementFirst.end(), deviceOnly.begin(), deviceOnly.end());

	for (const auto &bytes : { deviceOnly, elementFirst })
	{
		for (std::size_t length = 0; length < bytes.size(); length++)
		{
			process_pool(std::vector<std::uint8_t>(bytes.begin(), bytes.begin() + length));
			EXPECT_TRUE(client->test_wrapper_get_termination_requested()) << length;
			EXPECT_NE(TaskControllerClient::StateMachineState::RequestStructureLabel, client->test_wrapper_get_state()) << length;
			client->initialize(false);
		}

		process_pool(bytes);
		EXPECT_FALSE(client->test_wrapper_get_termination_requested()) << bytes.size();
		EXPECT_EQ(TaskControllerClient::StateMachineState::RequestStructureLabel, client->test_wrapper_get_state()) << bytes.size();
		client->initialize(false);
	}
}

TEST_F(TaskControllerClientConnectedTest, MissingPoolIsRefused)
{
	client->test_wrapper_set_state(TaskControllerClient::StateMachineState::ProcessDDOP);
	client->update();
	EXPECT_TRUE(client->test_wrapper_get_termination_requested());
	EXPECT_EQ(TaskControllerClient::StateMachineState::Disconnected, client->test_wrapper_get_state());
}

TEST_F(TaskControllerClientConnectedTest, ReplacedPoolIsUploadedWhole)
{
	const auto bytes = make_binary_pool(0x8D);

	receive({ 0x10, 0x04, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF }); // TC version 4, so the pool is generated as it was made

	connect_with_another_pool();
	ASSERT_TRUE(client->reupload_device_descriptor_object_pool(make_pool(0x8D)));
	expect_replaced_pool_uploaded_whole(*bytes, "pool object");

	connect_with_another_pool();
	ASSERT_TRUE(client->reupload_device_descriptor_object_pool(bytes->data(), static_cast<std::uint32_t>(bytes->size())));
	expect_replaced_pool_uploaded_whole(*bytes, "pointer");

	connect_with_another_pool();
	ASSERT_TRUE(client->reupload_device_descriptor_object_pool(bytes));
	expect_replaced_pool_uploaded_whole(*bytes, "vector");
}

TEST_F(TaskControllerClientConnectedTest, DeleteAtConnectGoesStraightToTheUpload)
{
	client->configure(make_pool(0x8D), 1, 32, 32, true, false, true, false, true);
	client->test_wrapper_set_state(TaskControllerClient::StateMachineState::ProcessDDOP);
	client->update();
	client->test_wrapper_set_state(TaskControllerClient::StateMachineState::WaitForDeleteObjectPoolResponse);
	receive({ 0xB1, 0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
	EXPECT_EQ(TaskControllerClient::StateMachineState::SendRequestTransferObjectPool, client->test_wrapper_get_state());
}

TEST_F(TaskControllerClientConnectedTest, SetValueIsAcknowledgedWithoutErrors)
{
	const std::vector<std::pair<std::uint8_t, std::uint8_t>> versionsAndAcknowledgedCommands = { { 0, 0xFF }, { 3, 0xFF }, { 4, 0xFA } };

	for (const auto &versionAndCommand : versionsAndAcknowledgedCommands)
	{
		const std::string label = "TC version " + std::to_string(versionAndCommand.first);

		receive({ 0x10, versionAndCommand.first, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
		client->add_value_command_callback(take_value, this);
		connect();
		receive({ 0x4A, 0x00, 0x03, 0x00, 0x01, 0x00, 0x00, 0x00 }); // Set value and acknowledge, element 4, DDI 3
		client->update();

		const auto acknowledgements = sent_frames(0x0D);
		ASSERT_EQ(1u, acknowledgements.size()) << label;

		const std::array<std::uint8_t, 8> expected = { 0x4D, 0x00, 0x03, 0x00, 0x00, versionAndCommand.second, 0xFF, 0xFF };
		EXPECT_TRUE(std::equal(expected.begin(), expected.end(), acknowledgements.front().data)) << label;
	}
}

TEST_F(TaskControllerClientConnectedTest, UnansweredRequestsAreRefused)
{
	// Element, DDI, error codes
	const std::vector<std::array<std::uint16_t, 3>> refusals = { { 4, 0x8D, 0x02 }, { 0, 0x03, 0x04 }, { 0, 0x8D, 0x04 }, { 0, 0x46, 0x04 } };

	client->add_request_value_callback(report_current_value, this);
	hasCurrentValue = false;
	for (const std::uint8_t version : { 3, 4 })
	{
		client->test_wrapper_set_state(TaskControllerClient::StateMachineState::Disconnected);
		client->configure(make_pool_with_a_settable_value_and_a_property(), 1, 32, 32, true, false, true, false, true);
		receive_version(version);
		connect();
		for (const auto &refusal : refusals)
		{
			expect_acknowledgement(version, 0x02, static_cast<std::uint8_t>(refusal[0]), refusal[1], static_cast<std::uint8_t>(refusal[2]));
		}

		client->test_wrapper_set_state(TaskControllerClient::StateMachineState::Disconnected);
		client->configure(make_binary_pool(0x8D), 1, 32, 32, true, false, true, false, true);
		connect();
		expect_acknowledgement(version, 0x02, 4, 0x8D, 0x04);
	}
}

TEST_F(TaskControllerClientConnectedTest, DefaultDataRequestsThatStartNothingAreRefused)
{
	constexpr std::uint16_t REQUEST_DEFAULT_DATA = 0xDFFF;
	const auto pool = make_pool(0x8D);
	EXPECT_TRUE(pool->add_device_element("Function", 1, 1, task_controller_object::DeviceElementObject::Type::Function, 3));

	client->add_default_process_data_requested_callback(record_offered_ddi, this); // Declines all of it
	for (const std::uint8_t version : { 3, 4 })
	{
		client->test_wrapper_set_state(TaskControllerClient::StateMachineState::Disconnected);
		client->configure(pool, 1, 32, 32, true, false, true, false, true);
		receive_version(version);
		connect();
		expect_acknowledgement(version, 0x02, 0, REQUEST_DEFAULT_DATA, 0x04);
		expect_acknowledgement(version, 0x02, 1, REQUEST_DEFAULT_DATA, 0x04);
		expect_acknowledgement(version, 0x02, 2, REQUEST_DEFAULT_DATA, 0x02); // The pool has no element 2

		client->test_wrapper_set_state(TaskControllerClient::StateMachineState::Disconnected);
		client->configure(std::make_shared<std::vector<std::uint8_t>>(std::vector<std::uint8_t>{ 'D', 'V', 'C' }), 1, 32, 32, true, false, true, false, true);
		connect();
		expect_acknowledgement(version, 0x02, 0, REQUEST_DEFAULT_DATA, 0x04);
	}
}

TEST_F(TaskControllerClientConnectedTest, ADefaultDataRequestThatStartsSomethingIsNotRefused)
{
	client->add_default_process_data_requested_callback(offer_minimum_threshold_of_100, nullptr);
	client->configure(make_pool(0x8D), 1, 32, 32, true, false, true, false, true); // Without an object for the request itself
	receive_version(4);
	request_default_data();
	EXPECT_TRUE(sent_frames(0x0D).empty());
}

TEST_F(TaskControllerClientConnectedTest, UnacceptedValuesAreRefused)
{
	// Element, DDI, error codes
	const std::vector<std::array<std::uint16_t, 3>> refusals = { { 4, 0x8D, 0x02 }, { 0, 0x03, 0x04 }, { 0, 0x8D, 0x10 }, { 0, 0x90, 0x10 } };

	client->add_value_command_callback(take_value, this);
	for (const std::uint8_t version : { 3, 4 })
	{
		acceptsValues = false;
		client->test_wrapper_set_state(TaskControllerClient::StateMachineState::Disconnected);
		client->configure(make_pool_with_a_settable_value_and_a_property(), 1, 32, 32, true, false, true, false, true);
		receive_version(version);
		connect();
		for (const std::uint8_t command : { 0x03, 0x0A })
		{
			for (const auto &refusal : refusals)
			{
				expect_acknowledgement(version, command, static_cast<std::uint8_t>(refusal[0]), refusal[1], static_cast<std::uint8_t>(refusal[2]));
			}
		}

		client->test_wrapper_set_state(TaskControllerClient::StateMachineState::Disconnected);
		client->configure(make_binary_pool(0x8D), 1, 32, 32, true, false, true, false, true);
		connect();
		expect_acknowledgement(version, 0x03, 4, 0x8D, 0x10);
		expect_acknowledgement(version, 0x0A, 4, 0x8D, 0x10);

		acceptsValues = true;
		expect_acknowledgement(version, 0x0A, 0, 0x90, 0x00);
		receive_command(0x03, 1, 0, 0x90);
		client->update();
		EXPECT_TRUE(sent_frames(0x0D).empty()) << "TC version " << static_cast<int>(version);

		// Peer control assignment and the reserved commands
		for (const std::uint8_t command : { 0x09, 0x0B, 0x0C })
		{
			expect_acknowledgement(version, command, 0, 0x90, 0x01);
		}
	}
}

TEST_F(TaskControllerClientConnectedTest, RefusedCommandsOutsideAConnectionAreIgnored)
{
	receive_version(4);
	client->test_wrapper_set_state(TaskControllerClient::StateMachineState::WaitForStartUpDelay);
	for (const std::uint8_t command : { 0x09, 0x0B, 0x0C })
	{
		receive_command(command, 1);
		EXPECT_TRUE(sent_frames(0x0D).empty()) << "command " << static_cast<int>(command);
	}
	for (const std::uint8_t element : { 0, 1 })
	{
		receive_command(0x02, 0, element, 0xDFFF);
		client->update();
		EXPECT_TRUE(sent_frames(0x0D).empty()) << "default data of element " << static_cast<int>(element);
	}
}

TEST_F(TaskControllerClientConnectedTest, PeerControlIsLeftToAnApplicationThatSupportsIt)
{
	client->configure(make_pool(0x8D), 1, 32, 32, true, false, true, true, true);
	receive_version(4);
	connect();
	receive_command(0x09, 1);
	EXPECT_TRUE(sent_frames(0x0D).empty());
	expect_acknowledgement(4, 0x0B, 0, 0x8D, 0x01);
}

TEST_F(TaskControllerClientConnectedTest, OwnRequestsAreNotRefused)
{
	client->add_request_value_callback(report_current_value, this);
	hasCurrentValue = false;
	receive_version(4);
	connect();
	receive_command(0x05, 10); // Asks for the first value
	EXPECT_EQ(1u, sent_frames(0x0D).size());
	client->update();
	EXPECT_TRUE(sent_frames(0x0D).empty()) << "first value";

	client->on_value_changed_trigger(4, 3);
	client->set_distance(10);
	client->update();
	EXPECT_TRUE(sent_frames(0x0D).empty()) << "value changed and distance";
}

TEST_F(TaskControllerClientConnectedTest, AnAnswerWaitsForTheTransmitQueue)
{
	// Command, command of the answer: request value, set value and acknowledge, time interval
	const std::vector<std::pair<std::uint8_t, std::uint8_t>> commandsAndAnswers = { { 0x02, 0x03 }, { 0x0A, 0x0D }, { 0x04, 0x0D } };

	client->add_request_value_callback(count_requests, this);
	client->add_value_command_callback(take_value, this);
	receive_version(4);
	for (const auto &commandAndAnswer : commandsAndAnswers)
	{
		const std::string label = "command " + std::to_string(commandAndAnswer.first);

		connect();
		queue_message({ static_cast<std::uint8_t>(0x40 | commandAndAnswer.first), 0x00, 0x03, 0x00, 0x64, 0x00, 0x00, 0x00 });
		fill_transmit_queue();
		client->update();
		EXPECT_TRUE(sent_frames(commandAndAnswer.second).empty()) << label;
		client->update();
		EXPECT_EQ(1u, sent_frames(commandAndAnswer.second).size()) << label;
		client->update();
		EXPECT_TRUE(sent_frames(commandAndAnswer.second).empty()) << label;
	}
	EXPECT_EQ(1u, valueCommands);
}

TEST_F(TaskControllerClientConnectedTest, WaitingAcknowledgementsKeepTheirOrder)
{
	client->add_value_command_callback(take_value, this);
	connect();
	queue_message({ 0x4A, 0x00, 0x03, 0x00, 0x01, 0x00, 0x00, 0x00 });
	queue_message({ 0x4A, 0x00, 0x04, 0x00, 0x01, 0x00, 0x00, 0x00 });
	fill_transmit_queue();
	client->update();
	EXPECT_TRUE(sent_frames(0x0D).empty());
	EXPECT_EQ(2u, valueCommands);

	client->update();
	const auto acknowledgements = sent_frames(0x0D);
	ASSERT_EQ(2u, acknowledgements.size());
	EXPECT_EQ(0x03, acknowledgements[0].data[2]);
	EXPECT_EQ(0x04, acknowledgements[1].data[2]);
}

TEST_F(TaskControllerClientConnectedTest, NoRequestIsAnsweredBeforeAWaitingRefusal)
{
	client->add_request_value_callback(report_current_value, this);
	hasCurrentValue = false;
	connect();
	queue_message({ 0x42, 0x00, 0x03, 0x00, 0x00, 0x00, 0x00, 0x00 });
	queue_message({ 0x42, 0x00, 0x04, 0x00, 0x00, 0x00, 0x00, 0x00 });
	fill_transmit_queue();
	client->update();
	EXPECT_TRUE(sent_frames(0x0D).empty());
	EXPECT_EQ(1u, valueRequests);

	client->update();
	const auto refusals = sent_frames(0x0D);
	ASSERT_EQ(2u, refusals.size());
	EXPECT_EQ(0x03, refusals[0].data[2]);
	EXPECT_EQ(0x04, refusals[1].data[2]);
}

TEST_F(TaskControllerClientConnectedTest, ARestartDropsTheWaitingAnswers)
{
	client->add_value_command_callback(take_value, this);
	connect();
	queue_message({ 0x4A, 0x00, 0x03, 0x00, 0x01, 0x00, 0x00, 0x00 });
	fill_transmit_queue();
	client->update();
	read_sent_frames();

	client->restart();
	client->update();
	connect();
	client->update();
	EXPECT_TRUE(sent_frames(0x0D).empty());
}

TEST_F(TaskControllerClientConnectedTest, MinimumThresholdSendsWhenTheValueRisesAboveIt)
{
	client->add_request_value_callback(report_current_value, this);
	connect();
	receive({ 0x46, 0x00, 0x03, 0x00, 0x10, 0x00, 0x00, 0x00 }); // Minimum threshold of 16 for element 4, DDI 3

	EXPECT_EQ(0u, values_sent_for(16));
	EXPECT_EQ(1u, values_sent_for(17));
	EXPECT_EQ(0u, values_sent_for(18));
	EXPECT_EQ(0u, values_sent_for(16));
	EXPECT_EQ(0u, values_sent_for(17)) << "16 is on the threshold, not below it";
	EXPECT_EQ(0u, values_sent_for(15));
	EXPECT_EQ(1u, values_sent_for(17));
}

TEST_F(TaskControllerClientConnectedTest, MaximumThresholdSendsWhenTheValueDropsBelowIt)
{
	client->add_request_value_callback(report_current_value, this);
	connect();
	receive({ 0x47, 0x00, 0x03, 0x00, 0x10, 0x00, 0x00, 0x00 }); // Maximum threshold of 16 for element 4, DDI 3

	EXPECT_EQ(0u, values_sent_for(16));
	EXPECT_EQ(1u, values_sent_for(15));
	EXPECT_EQ(0u, values_sent_for(14));
	EXPECT_EQ(0u, values_sent_for(16));
	EXPECT_EQ(0u, values_sent_for(15)) << "16 is on the threshold, not above it";
	EXPECT_EQ(0u, values_sent_for(17));
	EXPECT_EQ(1u, values_sent_for(15));
}

TEST_F(TaskControllerClientConnectedTest, DefaultMinimumThresholdUsesTheConfiguredValue)
{
	client->add_default_process_data_requested_callback(offer_minimum_threshold_of_100, nullptr);
	client->configure(make_pool(0x8D), 1, 32, 32, true, false, true, false, true);
	request_default_data();
	client->add_request_value_callback(report_current_value, this);

	EXPECT_EQ(0u, values_sent_for(50));
	EXPECT_EQ(1u, values_sent_for(150));
}

TEST_F(TaskControllerClientConnectedTest, DefaultChangeTriggerWithoutAThresholdSendsEveryChange)
{
	client->add_default_process_data_requested_callback(offer_change_trigger_without_threshold, nullptr);
	client->configure(make_pool(0x8D), 1, 32, 32, true, false, true, false, true);
	request_default_data();
	client->add_request_value_callback(report_current_value, this);

	EXPECT_EQ(1u, values_sent_for(5));
	EXPECT_EQ(1u, values_sent_for(6));
	EXPECT_EQ(0u, values_sent_for(6));
}

TEST_F(TaskControllerClientConnectedTest, OnChangeSendsWhenTheChangeReachesTheThreshold)
{
	constexpr std::int32_t MAX = std::numeric_limits<std::int32_t>::max();
	constexpr std::int32_t MIN = std::numeric_limits<std::int32_t>::min();

	client->add_request_value_callback(report_current_value, this);
	connect();
	receive({ 0x48, 0x00, 0x03, 0x00, 0x0A, 0x00, 0x00, 0x00 }); // Change of 10 for element 4, DDI 3

	EXPECT_EQ(1u, values_sent_for(12));
	EXPECT_EQ(0u, values_sent_for(3));
	EXPECT_EQ(1u, values_sent_for(2));
	EXPECT_EQ(0u, values_sent_for(0));
	EXPECT_EQ(1u, values_sent_for(-8));
	EXPECT_EQ(0u, values_sent_for(-9));
	EXPECT_EQ(1u, values_sent_for(MAX));
	EXPECT_EQ(0u, values_sent_for(MAX - 9));
	EXPECT_EQ(1u, values_sent_for(MIN));
}

TEST_F(TaskControllerClientConnectedTest, AStopValueEndsTheMeasurement)
{
	std::uint32_t distance = 0;

	client->add_request_value_callback(report_current_value, this);
	for (const auto &measurement : MEASUREMENTS)
	{
		const std::string label = "command " + std::to_string(measurement.command);
		const auto drive = [&](std::int32_t value) {
			distance += 10;
			client->set_distance(distance);
			time_source.simulate_delay_ms(100);
			return values_sent_for(value);
		};

		connect();
		receive_command(measurement.command, measurement.start);
		EXPECT_LE(1u, drive(5)) << label;

		receive_command(measurement.command, measurement.stop);
		for (std::uint32_t i = 0; i < 20; i++)
		{
			EXPECT_EQ(0u, drive((0 == (i % 2)) ? std::numeric_limits<std::int32_t>::min() : std::numeric_limits<std::int32_t>::max())) << label << ", update " << i;
		}
	}
}

TEST_F(TaskControllerClientConnectedTest, AStopValueLeavesTheOtherMeasurementsRunning)
{
	client->add_request_value_callback(report_current_value, this);
	connect();
	receive_command(0x08, 1, 4);
	receive_command(0x08, 1, 5);
	receive_command(0x08, 0, 4);

	currentValue = 5;
	client->update();
	const auto values = sent_frames(0x03);
	ASSERT_EQ(1u, values.size());
	EXPECT_EQ(0x53, values.front().data[0]) << "element 5";
}

TEST_F(TaskControllerClientConnectedTest, MeasurementCommandsAreAcknowledged)
{
	for (const std::uint8_t version : TC_VERSIONS)
	{
		receive_version(version);
		connect();
		for (const auto &measurement : MEASUREMENTS)
		{
			const std::string label = "TC version " + std::to_string(version) + ", command " + std::to_string(measurement.command);

			receive_command(measurement.command, measurement.start);
			const auto acknowledgements = sent_frames(0x0D);
			ASSERT_EQ((4 == version) ? 1u : 0u, acknowledgements.size()) << label;

			if (4 == version)
			{
				const std::array<std::uint8_t, 8> expected = { 0x4D, 0x00, 0x03, 0x00, 0x00, static_cast<std::uint8_t>(0xF0 | measurement.command), 0xFF, 0xFF };
				EXPECT_TRUE(std::equal(expected.begin(), expected.end(), acknowledgements.front().data)) << label;
			}
		}
	}
}

TEST_F(TaskControllerClientConnectedTest, AVersion3PoolGetsTheVersion3Answers)
{
	client->add_request_value_callback(report_current_value, this);
	client->configure(make_binary_pool(0x8D, 3), 1, 32, 32, true, false, true, false, true);
	receive_version(4);
	connect();

	receive_command(0x04, 100);
	EXPECT_TRUE(sent_frames(0x0D).empty());
	EXPECT_EQ(0u, values_sent_for(0));

	receive({ 0x4A, 0x00, 0x03, 0x00, 0x01, 0x00, 0x00, 0x00 }); // Set value and acknowledge
	client->update();
	const auto acknowledgements = sent_frames(0x0D);
	ASSERT_EQ(1u, acknowledgements.size());
	EXPECT_EQ(0xFF, acknowledgements.front().data[5]);
}

TEST_F(TaskControllerClientConnectedTest, MeasurementCommandsOutsideAConnectionAreIgnored)
{
	client->add_request_value_callback(report_current_value, this);
	receive_version(4);
	client->test_wrapper_set_state(TaskControllerClient::StateMachineState::WaitForStartUpDelay);
	for (const auto &measurement : MEASUREMENTS)
	{
		receive_command(measurement.command, measurement.start);
		EXPECT_TRUE(sent_frames(0x0D).empty()) << "command " << static_cast<int>(measurement.command);
	}

	connect();
	client->set_distance(10);
	time_source.simulate_delay_ms(100);
	EXPECT_EQ(0u, values_sent_for(5));
}

TEST_F(TaskControllerClientConnectedTest, ADistanceIntervalStartsAtTheCurrentDistance)
{
	std::uint32_t distance = 1000;

	client->add_request_value_callback(report_current_value, this);
	for (const std::uint8_t version : TC_VERSIONS)
	{
		const std::string label = "TC version " + std::to_string(version);

		client->set_distance(distance);
		receive_version(version);
		connect();
		receive_command(0x05, 100);
		EXPECT_EQ((4 == version) ? 1u : 0u, values_sent_for(0)) << label;
		client->set_distance(distance + 99);
		EXPECT_EQ(0u, values_sent_for(0)) << label;
		client->set_distance(distance + 100);
		EXPECT_EQ(1u, values_sent_for(0)) << label;

		receive_command(0x05, 0);
		distance += 1000;
	}
}

TEST_F(TaskControllerClientConnectedTest, ADistanceIntervalContinuesWhenTheDistanceWraps)
{
	const std::uint32_t distance = std::numeric_limits<std::uint32_t>::max() - 5;

	client->add_request_value_callback(report_current_value, this);
	client->set_distance(distance);
	connect();
	receive_command(0x05, 100);
	values_sent_for(0); // The first value

	for (const std::uint32_t driven : { 1, 2, 99, 100, 101, 199, 200 })
	{
		client->set_distance(distance + driven);
		EXPECT_EQ((0 == (driven % 100)) ? 1u : 0u, values_sent_for(0)) << "after " << driven << " mm";
	}
}

TEST_F(TaskControllerClientConnectedTest, ADistanceThatGoesBackSendsNoValue)
{
	client->add_request_value_callback(report_current_value, this);
	client->set_distance(5000);
	connect();
	receive_command(0x05, 100);
	values_sent_for(0); // The first value

	for (const std::uint32_t distance : { 4999, 0, 5099, 5100 })
	{
		client->set_distance(distance);
		EXPECT_EQ((5100 == distance) ? 1u : 0u, values_sent_for(0)) << "at " << distance << " mm";
	}
}

TEST_F(TaskControllerClientConnectedTest, AStoppedDistanceIntervalDropsItsWaitingValue)
{
	client->add_request_value_callback(report_current_value, this);
	connect();
	receive_command(0x05, 10);
	client->set_distance(10);
	receive_command(0x05, 0);
	EXPECT_EQ(0u, values_sent_for(5)) << "stop command";

	receive_command(0x05, 10);
	client->set_distance(20);
	queue_status(0x00);
	client->test_wrapper_process_rx_messages();
	EXPECT_EQ(0u, values_sent_for(5)) << "task stopped";
}

TEST_F(TaskControllerClientConnectedTest, AStoppedDistanceIntervalDropsAValueThatCouldNotBeSent)
{
	client->add_request_value_callback(report_current_value, this);
	connect();
	receive_command(0x05, 10);
	client->set_distance(10);
	fill_transmit_queue();
	client->update();
	read_sent_frames();
	receive_command(0x05, 0);
	EXPECT_EQ(0u, values_sent_for(5)) << "stop command";

	receive_command(0x05, 10);
	client->set_distance(20);
	fill_transmit_queue();
	client->update();
	read_sent_frames();
	queue_status(0x00);
	client->test_wrapper_process_rx_messages();
	EXPECT_EQ(0u, values_sent_for(5)) << "task stopped";
}

TEST_F(TaskControllerClientConnectedTest, UnsupportedMeasurementsAreRefused)
{
	struct Refusal
	{
		std::uint8_t command;
		std::int32_t value;
		std::uint8_t element;
		std::uint16_t ddi;
		std::uint8_t errorCodes;
	};
	// The pool has element 0 with DDI 0x8D, and no trigger method
	const std::vector<Refusal> refusals = { { 0x08, 1, 4, 0x8D, 0x02 },
		                                      { 0x08, 1, 0, 0x03, 0x04 },
		                                      { 0x04, 100, 0, 0x8D, 0x08 },
		                                      { 0x05, 10, 0, 0x8D, 0x08 },
		                                      { 0x06, 1, 0, 0x8D, 0x08 },
		                                      { 0x07, 1, 0, 0x8D, 0x08 },
		                                      { 0x08, 1, 0, 0x8D, 0x08 },
		                                      { 0x08, 0, 0, 0x8D, 0x08 },
		                                      { 0x04, -1, 0, 0x8D, 0x20 },
		                                      { 0x05, -1, 0, 0x8D, 0x20 } };
	std::uint32_t distance = 0;

	client->configure(make_pool(0x8D, 4, 0), 1, 32, 32, true, false, true, false, true);
	client->add_request_value_callback(report_current_value, this);
	for (const std::uint8_t version : TC_VERSIONS)
	{
		receive_version(version);
		connect();
		for (const auto &refusal : refusals)
		{
			const std::string label = "TC version " + std::to_string(version) + ", command " + std::to_string(refusal.command) + ", error " + std::to_string(refusal.errorCodes);

			receive_command(refusal.command, refusal.value, refusal.element, refusal.ddi);
			const auto acknowledgements = sent_frames(0x0D);
			ASSERT_EQ(1u, acknowledgements.size()) << label;
			EXPECT_EQ(refusal.errorCodes, acknowledgements.front().data[4]) << label;
			EXPECT_EQ((4 == version) ? (0xF0 | refusal.command) : 0xFF, acknowledgements.front().data[5]) << label;

			distance += 100;
			client->set_distance(distance);
			time_source.simulate_delay_ms(100);
			EXPECT_EQ(0u, values_sent_for(5)) << label;
		}
	}
}

TEST_F(TaskControllerClientConnectedTest, ARefusedCommandLeavesTheMeasurementRunning)
{
	client->add_request_value_callback(report_current_value, this);
	connect();
	receive_command(0x04, 100);
	receive_command(0x04, -1);

	time_source.simulate_delay_ms(100);
	EXPECT_EQ(1u, values_sent_for(5));
}

TEST_F(TaskControllerClientConnectedTest, SupportedMeasurementsOfAPoolObjectAreAccepted)
{
	client->configure(make_pool(0x8D, 4, 0x1F), 1, 32, 32, true, false, true, false, true);
	receive_version(4);
	connect();
	for (const auto &measurement : MEASUREMENTS)
	{
		receive_command(measurement.command, measurement.start, 0, 0x8D);
		const auto acknowledgements = sent_frames(0x0D);
		ASSERT_EQ(1u, acknowledgements.size()) << "command " << static_cast<int>(measurement.command);
		EXPECT_EQ(0, acknowledgements.front().data[4]) << "command " << static_cast<int>(measurement.command);
	}
}

TEST_F(TaskControllerClientConnectedTest, SuppliedBytesAreNotCheckedForMeasurements)
{
	client->configure(make_binary_pool(0x8D), 1, 32, 32, true, false, true, false, true);
	receive_version(4);
	connect();
	receive_command(0x08, 1);

	const auto acknowledgements = sent_frames(0x0D);
	ASSERT_EQ(1u, acknowledgements.size());
	EXPECT_EQ(0, acknowledgements.front().data[4]);
}

TEST_F(TaskControllerClientConnectedTest, AMeasurementStartsWithTheCurrentValue)
{
	// Command, interval or threshold (0 is on the far side of it), and a value that fires it
	const std::vector<std::array<std::int32_t, 3>> measurements = { { 0x04, 100, 0 }, { 0x05, 10, 0 }, { 0x06, 1000, 2000 }, { 0x07, -1000, -2000 }, { 0x08, 1, 1 } };
	std::uint32_t distance = 1000;

	client->add_request_value_callback(report_current_value, this);
	client->set_distance(distance);
	receive_version(4);
	for (const auto &measurement : measurements)
	{
		const std::string label = "command " + std::to_string(measurement[0]);

		connect();
		receive_command(static_cast<std::uint8_t>(measurement[0]), measurement[1]);
		EXPECT_EQ(1u, sent_frames(0x0D).size()) << label;
		EXPECT_EQ(1u, values_sent_for(0)) << label;
		EXPECT_EQ(0u, values_sent_for(0)) << label;
		client->set_distance(distance + 9);
		EXPECT_EQ(0u, values_sent_for(0)) << label;

		distance += 10;
		client->set_distance(distance);
		time_source.simulate_delay_ms(100);
		EXPECT_EQ(1u, values_sent_for(measurement[2])) << label;
		receive_command(static_cast<std::uint8_t>(measurement[0]), MEASUREMENTS[measurement[0] - 0x04].stop);
	}

	// A value that starts inside the threshold is not sent twice
	connect();
	receive_command(0x06, -1000);
	EXPECT_EQ(1u, values_sent_for(0)) << "minimum";
	EXPECT_EQ(0u, values_sent_for(0)) << "minimum";
	receive_command(0x07, 1000, 5);
	EXPECT_EQ(1u, values_sent_for(0)) << "maximum";
	EXPECT_EQ(0u, values_sent_for(0)) << "maximum";
}

TEST_F(TaskControllerClientConnectedTest, TheFirstValueWaitsForTheApplication)
{
	// Not the distance interval, whose first value is a single request
	const std::vector<std::pair<std::uint8_t, std::int32_t>> measurements = { { 0x04, 100 }, { 0x06, 1000 }, { 0x07, -1000 }, { 0x08, 1 } };

	client->add_request_value_callback(report_current_value, this);
	receive_version(4);
	for (std::size_t i = 0; i < measurements.size(); i++)
	{
		const std::string label = "command " + std::to_string(measurements[i].first);

		connect();
		hasCurrentValue = false;
		receive_command(measurements[i].first, measurements[i].second, static_cast<std::uint8_t>(i));
		EXPECT_EQ(0u, values_sent_for(0)) << label;
		hasCurrentValue = true;
		EXPECT_EQ(1u, values_sent_for(0)) << label;
		EXPECT_EQ(0u, values_sent_for(0)) << label;
		receive_command(measurements[i].first, MEASUREMENTS[measurements[i].first - 0x04].stop, static_cast<std::uint8_t>(i));
	}
}

TEST_F(TaskControllerClientConnectedTest, AnOlderTaskControllerGetsNoFirstValue)
{
	const std::vector<std::pair<std::uint8_t, std::int32_t>> measurements = { { 0x04, 100 }, { 0x05, 10 }, { 0x06, 1000 }, { 0x07, -1000 }, { 0x08, 1 } };

	client->add_request_value_callback(report_current_value, this);
	receive_version(3);
	connect();
	for (const auto &measurement : measurements)
	{
		receive_command(measurement.first, measurement.second);
		EXPECT_EQ(0u, values_sent_for(0)) << "command " << static_cast<int>(measurement.first);
	}
}

TEST_F(TaskControllerClientConnectedTest, MeasurementsStopWhenTheTaskStartsOrStops)
{
	std::uint32_t distance = 0;

	client->add_request_value_callback(report_current_value, this);
	connect(); // In a task
	for (const std::uint8_t status : { 0x00, 0x01 })
	{
		for (const auto &measurement : MEASUREMENTS)
		{
			receive_command(measurement.command, measurement.start);
		}
		queue_status(status);
		client->test_wrapper_process_rx_messages();

		distance += 10;
		client->set_distance(distance);
		time_source.simulate_delay_ms(100);
		EXPECT_EQ(0u, values_sent_for(5)) << "status " << static_cast<int>(status);
	}
}

TEST_F(TaskControllerClientConnectedTest, MeasurementsSurviveOtherStatusChanges)
{
	client->add_request_value_callback(report_current_value, this);
	connect();
	for (const auto &measurement : MEASUREMENTS)
	{
		receive_command(measurement.command, measurement.start);
	}
	queue_status(0x09);
	client->test_wrapper_process_rx_messages();

	client->set_distance(10);
	time_source.simulate_delay_ms(100);
	EXPECT_EQ(MEASUREMENTS.size(), values_sent_for(5));
}

TEST_F(TaskControllerClientConnectedTest, ADefaultDataRequestIsDroppedWhenTheTaskStops)
{
	client->add_default_process_data_requested_callback(record_offered_ddi, this);
	client->configure(make_pool(0x8D), 1, 32, 32, true, false, true, false, true);
	connect();
	receive({ 0x02, 0x00, 0xFF, 0xDF, 0x00, 0x00, 0x00, 0x00 });
	queue_status(0x00);
	client->update();
	EXPECT_TRUE(offeredDDIs.empty());
}

TEST_F(TaskControllerClientConnectedTest, ReceivedMessagesAreHandledInUpdate)
{
	queue_message({ 0x10, 0x04, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
	EXPECT_EQ(TaskControllerClient::Version::DraftInternationalStandard, client->get_connected_tc_version());

	client->update();
	EXPECT_EQ(TaskControllerClient::Version::SecondPublishedEdition, client->get_connected_tc_version());
}

TEST_F(TaskControllerClientConnectedTest, NackDuringAValueCallbackIsSafe)
{
	client->add_request_value_callback(nack_and_answer, this);
	for (const std::uint8_t command : WALKED_MEASUREMENTS)
	{
		connect_with_two_measurements(command);
		client->update();
		EXPECT_EQ(2u, valueRequests) << "command " << static_cast<int>(command);
		EXPECT_TRUE(client->get_is_connected()) << "command " << static_cast<int>(command); // The refusal waits for the next update

		client->update();
		EXPECT_FALSE(client->get_is_connected()) << "command " << static_cast<int>(command);
	}
}

TEST_F(TaskControllerClientConnectedTest, ACallbackCanRestartTheClientAndDecline)
{
	replacementPool = make_binary_pool(0x8D);

	expect_callback_ends_the_walk(restart_and_decline, "restart");
	expect_callback_ends_the_walk(reupload_and_decline, "re-upload");
}

TEST_F(TaskControllerClientConnectedTest, ARestartDuringAStateChangeIsKept)
{
	client->configure(make_pool(0x8D), 1, 32, 32, true, false, true, false, true);
	client->update();

	CallbackLogger logger;
	logger.onLog = [this](const std::string &text) {
		if (std::string::npos != text.find("Startup delay complete"))
		{
			client->restart();
		}
	};
	CANStackLogger::set_can_stack_logger_sink(&logger);

	time_source.simulate_delay_ms(6001);
	client->update();
	EXPECT_EQ(TaskControllerClient::StateMachineState::Disconnected, client->test_wrapper_get_state());
	client->update();
	EXPECT_EQ(TaskControllerClient::StateMachineState::WaitForStartUpDelay, client->test_wrapper_get_state());

	CANStackLogger::set_can_stack_logger_sink(&discardingLogger);
}

TEST_F(TaskControllerClientConnectedTest, ARestartFromAnotherThreadDuringUpdateIsKept)
{
	client->test_wrapper_set_state(TaskControllerClient::StateMachineState::WaitForStartUpDelay, 0);
	queue_message({ 0x10, 0x04, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF }); // Version, logged by update() before it looks at the state

	PausingTimeSource pausingTimeSource;
	std::thread appThread;
	CallbackLogger logger;
	logger.onLog = [this, &pausingTimeSource, &appThread](const std::string &) {
		if (!appThread.joinable())
		{
			appThread = std::thread([this]() { client->restart(); });
			while (!pausingTimeSource.paused)
			{
				std::this_thread::yield();
			}
		}
	};
	SystemTiming::override_time_source(&pausingTimeSource);
	CANStackLogger::set_can_stack_logger_sink(&logger);

	client->update();
	CANStackLogger::set_can_stack_logger_sink(&discardingLogger);
	const bool appThreadStarted = appThread.joinable();
	if (appThreadStarted)
	{
		appThread.join();
	}
	SystemTiming::override_time_source(&time_source);
	ASSERT_TRUE(appThreadStarted);
	EXPECT_EQ(TaskControllerClient::StateMachineState::Disconnected, client->test_wrapper_get_state());
}

TEST_F(TaskControllerClientConnectedTest, ALogSinkCanCallBackIntoTheClient)
{
	std::uint32_t lines = 0;
	CallbackLogger logger;
	logger.onLog = [this, &lines](const std::string &) {
		lines++;
		client->on_value_changed_trigger(4, 3); // Takes the client's lock
	};
	CANStackLogger::set_can_stack_logger_sink(&logger);

	connect();
	receive({ 0x45, 0x00, 0x03, 0x00, 0x0A, 0x00, 0x00, 0x00 }); // New distance interval
	receive({ 0x45, 0x00, 0x03, 0x00, 0x14, 0x00, 0x00, 0x00 }); // Altered distance interval
	receive({ 0x02, 0x00, 0xFF, 0xDF, 0x00, 0x00, 0x00, 0x00 }); // Default data request
	receive({ 0x12, 0x00, 0xFF, 0xDF, 0x00, 0x00, 0x00, 0x00 }); // Default data request for element 1
	EXPECT_TRUE(client->reupload_device_descriptor_object_pool(make_binary_pool(0x8D)));
	EXPECT_LE(5u, lines);

	CANStackLogger::set_can_stack_logger_sink(&discardingLogger);
}

TEST_F(TaskControllerClientConnectedTest, ALogSinkCanRestartTheClientWhenSendingFails)
{
	// Request value, set value and acknowledge, time interval, minimum, maximum and change
	const std::vector<std::pair<std::uint8_t, std::uint8_t>> commandsAndValues = { { 0x42, 0 }, { 0x4A, 1 }, { 0x44, 1 }, { 0x46, 1 }, { 0x47, 10 }, { 0x48, 1 } };

	currentValue = 5;
	client->add_request_value_callback(report_current_value, this);
	for (const auto &commandAndValue : commandsAndValues)
	{
		connect();
		receive({ commandAndValue.first, 0x00, 0x03, 0x00, commandAndValue.second, 0x00, 0x00, 0x00 });
		time_source.simulate_delay_ms(2); // Makes a time interval of 1 ms due

		CallbackLogger logger;
		logger.onLog = [this](const std::string &) { client->restart(); };
		CANHardwareInterface::stop(); // Logs one error at the next transmit
		CANStackLogger::set_can_stack_logger_sink(&logger);
		client->update();
		CANStackLogger::set_can_stack_logger_sink(&discardingLogger);
		CANHardwareInterface::start(false);

		EXPECT_FALSE(client->get_is_connected()) << "command " << static_cast<int>(commandAndValue.first);
		client->update();
	}
}

TEST_F(TaskControllerClientConnectedTest, MessagesFromAnEarlierRunAreDropped)
{
	const std::initializer_list<std::uint8_t> refusal = { 0x51, 0x01, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF };

	client->test_wrapper_set_state(TaskControllerClient::StateMachineState::WaitForRequestTransferObjectPoolResponse);
	queue_message(refusal);
	client->terminate();
	client->initialize(false);
	client->update();
	EXPECT_FALSE(client->test_wrapper_get_termination_requested());

	queue_message(refusal);
	client->update();
	EXPECT_TRUE(client->test_wrapper_get_termination_requested());
}

TEST_F(TaskControllerClientConnectedTest, MessagesFromBeforeARestartAreDropped)
{
	client->add_request_value_callback(count_requests, this);
	connect();
	queue_message({ 0x42, 0x00, 0x03, 0x00, 0x00, 0x00, 0x00, 0x00 }); // Request value
	client->restart();
	client->update();
	connect();
	client->update();
	EXPECT_EQ(0u, valueRequests);
}

TEST_F(TaskControllerClientConnectedTest, WhatArrivesAfterAConnectionEndedIsNotHandledInTheNext)
{
	client->add_request_value_callback(count_requests, this);
	client->configure(make_binary_pool(0x8D), 1, 32, 32, true, false, true, false, true);

	for (const bool restarted : { false, true })
	{
		connect();
		if (restarted)
		{
			client->restart();
		}
		else
		{
			queue_nack();
			queue_message({ 0x42, 0x00, 0x03, 0x00, 0x00, 0x00, 0x00, 0x00 }); // Request value, right behind the NACK
		}
		client->update(); // Starts the delay before the next connection
		queue_message({ 0x42, 0x00, 0x03, 0x00, 0x00, 0x00, 0x00, 0x00 }); // Request value
		queue_message({ 0x44, 0x00, 0x03, 0x00, 0x01, 0x00, 0x00, 0x00 }); // Time interval measurement
		client->update();
		time_source.simulate_delay_ms(6001);
		client->update(); // The delay is over

		connect();
		time_source.simulate_delay_ms(2);
		client->update();
		EXPECT_EQ(0u, valueRequests) << "restarted " << restarted;
		valueRequests = 0;
		client->restart();
		client->update();
	}
}

TEST_F(TaskControllerClientConnectedTest, MessagesFromBeforeARestartInAValueCallbackAreDropped)
{
	client->add_request_value_callback(queue_a_request_and_restart, this);
	connect();
	queue_message({ 0x42, 0x00, 0x03, 0x00, 0x00, 0x00, 0x00, 0x00 }); // Request value
	client->update();
	EXPECT_EQ(1u, valueRequests);

	client->update();
	connect();
	client->update();
	EXPECT_EQ(1u, valueRequests);
}

TEST_F(TaskControllerClientConnectedTest, MessagesFromBeforeARestartInADefaultDataCallbackAreDropped)
{
	client->add_default_process_data_requested_callback(queue_a_request_and_restart_when_offered, this);
	client->add_request_value_callback(count_requests, this);
	client->configure(make_binary_pool(0x8D), 1, 32, 32, true, false, true, false, true);
	request_default_data();
	EXPECT_FALSE(client->get_is_connected());

	client->update();
	connect();
	client->update();
	EXPECT_EQ(0u, valueRequests);
}

TEST_F(TaskControllerClientConnectedTest, TheServerTimeoutCountsFromTheArrivalOfAStatusMessage)
{
	connect();
	queue_status();
	time_source.simulate_delay_ms(5999);
	client->update();
	EXPECT_TRUE(client->get_is_connected());

	time_source.simulate_delay_ms(1);
	client->update();
	EXPECT_FALSE(client->get_is_connected());
}

TEST_F(TaskControllerClientConnectedTest, MessagesOverTheQueueLimitAreDropped)
{
	client->set_max_rx_queue_size(0);
	queue_message({ 0x10, 0x04, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
	client->update();
	EXPECT_EQ(TaskControllerClient::Version::DraftInternationalStandard, client->get_connected_tc_version());

	client->set_max_rx_queue_size(TaskControllerClient::DEFAULT_MAX_RX_QUEUE_SIZE_BYTES);
	queue_message({ 0x10, 0x04, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
	client->update();
	EXPECT_EQ(TaskControllerClient::Version::SecondPublishedEdition, client->get_connected_tc_version());
}

TEST_F(TaskControllerClientConnectedTest, MeasurementsAndNacksFromAnotherThread)
{
	static constexpr std::uint16_t ROUNDS = 40; // MSVC wants a local constant captured unless it is static
	client->add_request_value_callback(count_requests_slowly, this);

	std::atomic<bool> done{ false };
	std::atomic<std::uint32_t> updates{ 0 };
	std::thread networkThread([this, &done, &updates]() {
		for (std::uint16_t round = 0; round < ROUNDS; round++)
		{
			const std::uint32_t earlierRequests = valueRequests;
			const auto ddi = static_cast<std::uint16_t>(0x100 + round);

			for (std::uint16_t element = 0; element < 60; element++)
			{
				queue_message({ static_cast<std::uint8_t>(0x08 | ((element & 0x0F) << 4)), static_cast<std::uint8_t>(element >> 4), static_cast<std::uint8_t>(ddi & 0xFF), static_cast<std::uint8_t>(ddi >> 8), 0x01, 0x00, 0x00, 0x00 }); // Change threshold
			}
			while (earlierRequests == valueRequests)
			{
				std::this_thread::yield();
			}
			queue_nack();
			// The NACK also drops the commands that are handled together with it, so the next round waits for the second update() from here
			const std::uint32_t earlierUpdates = updates;
			while ((updates - earlierUpdates) < 2)
			{
				std::this_thread::yield();
			}
		}
		done = true;
	});

	while (!done)
	{
		client->test_wrapper_set_state(TaskControllerClient::StateMachineState::Connected);
		client->update();
		updates++;
	}
	networkThread.join();
	EXPECT_LE(ROUNDS, valueRequests);
}

TEST_F(TaskControllerClientConnectedTest, ConfigureDuringAnUploadFromAnotherThread)
{
	const std::uint32_t mixedChunks = count_mixed_chunks_during(2000, [this](std::uint32_t i) {
		const auto fill = static_cast<std::uint8_t>((0 == (i % 2)) ? 0xAA : 0xBB);

		client->test_wrapper_set_state(TaskControllerClient::StateMachineState::Disconnected);
		client->configure(std::make_shared<std::vector<std::uint8_t>>(60, fill), 1, 32, 32, true, false, true, false, true);
		client->update();
	});
	EXPECT_EQ(0u, mixedChunks);
}

TEST_F(TaskControllerClientConnectedTest, AGeneratedPoolIsNotReadWhileItIsReplaced)
{
	const auto pool = make_pool(0x8D);

	count_mixed_chunks_during(200, [this, &pool](std::uint32_t i) {
		client->test_wrapper_set_state(TaskControllerClient::StateMachineState::Disconnected);
		client->configure(pool, 1, 32, 32, true, false, true, false, true);
		client->test_wrapper_set_state(TaskControllerClient::StateMachineState::ProcessDDOP);
		client->update();
		EXPECT_EQ(TaskControllerClient::StateMachineState::RequestStructureLabel, client->test_wrapper_get_state()) << i;
	});
}

TEST_F(TaskControllerClientConnectedTest, AppCallsAndMessagesFromOtherThreads)
{
	const auto pool = make_binary_pool(0x8D);
	client->add_request_value_callback(count_requests, this);

	std::atomic<bool> done{ false };
	std::thread networkThread([this, &done]() {
		for (std::uint32_t i = 0; i < 200; i++)
		{
			queue_message({ 0x10, 0x04, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF }); // Version
			queue_status();
			queue_message({ 0x42, 0x00, 0x03, 0x00, 0x00, 0x00, 0x00, 0x00 }); // Request value
			queue_message({ 0x45, 0x00, 0x03, 0x00, 0x0A, 0x00, 0x00, 0x00 }); // Distance interval
			queue_message({ 0x48, 0x00, 0x03, 0x00, 0x0A, 0x00, 0x00, 0x00 }); // Change threshold
		}
		done = true;
	});
	std::thread appThread([this, &done, &pool]() {
		std::uint32_t distance = 0;

		while (!done)
		{
			client->on_value_changed_trigger(4, 3);
			client->set_distance(++distance);
			client->restart();
			client->configure(pool, 1, 32, 32, true, false, true, false, true);
			client->reupload_device_descriptor_object_pool(pool);
			client->deactivate();
			static_cast<void>(client->test_wrapper_get_state());
			static_cast<void>(client->get_is_task_active());
			static_cast<void>(client->get_connected_tc_version());
			static_cast<void>(client->get_connected_tc_option_supported(TaskControllerClient::ServerOptions::SupportsDocumentation));
			static_cast<void>(client->get_number_booms_supported());
			static_cast<void>(client->get_supports_documentation());
		}
	});

	while (!done)
	{
		client->test_wrapper_set_state(TaskControllerClient::StateMachineState::Connected);
		client->update();
	}
	networkThread.join();
	appThread.join();

	client->restart();
	client->update();
	EXPECT_FALSE(client->get_is_connected());
}

TEST_F(TaskControllerClientConnectedTest, ReportsAnActivatedPool)
{
	record_upload_results();
	client->test_wrapper_set_state(TaskControllerClient::StateMachineState::WaitForObjectPoolActivateResponse);
	receive({ 0x91, 0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0x00, 0xFF });
	expect_upload_result(TaskControllerClient::ObjectPoolUploadResult::Outcome::Activated, "activated");
	EXPECT_EQ(TaskControllerClient::StateMachineState::Connected, client->test_wrapper_get_state());
}

TEST_F(TaskControllerClientConnectedTest, ReportsTheFaultyObject)
{
	record_upload_results();
	client->test_wrapper_set_state(TaskControllerClient::StateMachineState::WaitForObjectPoolActivateResponse);
	receive({ 0x91, 0x01, 0xD2, 0x04, 0x15, 0x03, 0x02, 0xFF });
	expect_upload_result(TaskControllerClient::ObjectPoolUploadResult::Outcome::ActivationRefused, "faulty object", 0x01, 0x02, 1234, 789);
}

TEST_F(TaskControllerClientConnectedTest, ReportsEveryActivationError)
{
	const std::array<std::pair<std::uint8_t, std::uint8_t>, 4> errorBytes = { { { 0x02, 0x01 }, { 0x04, 0x04 }, { 0x08, 0x08 }, { 0x0F, 0x0F } } };

	record_upload_results();
	for (const auto &errors : errorBytes)
	{
		client->test_wrapper_set_state(TaskControllerClient::StateMachineState::WaitForObjectPoolActivateResponse);
		receive({ 0x91, errors.first, 0xFF, 0xFF, 0xFF, 0xFF, errors.second, 0xFF });
		expect_upload_result(TaskControllerClient::ObjectPoolUploadResult::Outcome::ActivationRefused, "byte 2 " + std::to_string(errors.first), errors.first, errors.second);
		client->initialize(false);
	}
}

TEST_F(TaskControllerClientConnectedTest, ReportsARefusedTransfer)
{
	record_upload_results();
	for (const std::uint8_t errorCode : { 0x01, 0x02 })
	{
		client->test_wrapper_set_state(TaskControllerClient::StateMachineState::WaitForObjectPoolTransferResponse);
		receive({ 0x71, errorCode, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
		expect_upload_result(TaskControllerClient::ObjectPoolUploadResult::Outcome::TransferRefused, "error " + std::to_string(errorCode), errorCode);
		EXPECT_EQ(TaskControllerClient::StateMachineState::Disconnected, client->test_wrapper_get_state()) << static_cast<int>(errorCode);
		client->initialize(false);
	}
}

TEST_F(TaskControllerClientConnectedTest, ReportsTooLittleMemory)
{
	record_upload_results();
	client->test_wrapper_set_state(TaskControllerClient::StateMachineState::WaitForRequestTransferObjectPoolResponse);
	receive({ 0x51, 0x01, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
	expect_upload_result(TaskControllerClient::ObjectPoolUploadResult::Outcome::NotEnoughMemory, "not enough memory", 0x01);
	EXPECT_EQ(TaskControllerClient::StateMachineState::Disconnected, client->test_wrapper_get_state());
}

TEST_F(TaskControllerClientConnectedTest, ReportsAPoolThatCannotBeSerialized)
{
	const auto pool = make_pool(0x8D);
	std::static_pointer_cast<task_controller_object::DeviceElementObject>(pool->get_object_by_id(1))->set_parent_object(NULL_OBJECT_ID);

	record_upload_results();
	client->configure(pool, 1, 32, 32, true, false, true, false, true);
	client->test_wrapper_set_state(TaskControllerClient::StateMachineState::ProcessDDOP);
	client->update();
	expect_upload_result(TaskControllerClient::ObjectPoolUploadResult::Outcome::InvalidPool, "pool object");

	client->initialize(false);
	process_pool({ 'D', 'V', 'C' });
	expect_upload_result(TaskControllerClient::ObjectPoolUploadResult::Outcome::InvalidPool, "supplied bytes");

	client->initialize(false);
	client->configure(make_pool(0x8D), 1, 32, 32, true, false, true, false, true);
	client->test_wrapper_set_state(TaskControllerClient::StateMachineState::ProcessDDOP);
	client->update();
	EXPECT_TRUE(uploadResults.empty()) << "a corrected pool";
	EXPECT_EQ(TaskControllerClient::StateMachineState::RequestStructureLabel, client->test_wrapper_get_state());
}

TEST_F(TaskControllerClientConnectedTest, AStoppedClientTakesACorrectedPool)
{
	const auto correctedPool = make_binary_pool(0x01);

	record_upload_results();
	client->configure(make_binary_pool(0x8D), 1, 32, 32, true, false, true, false, true);
	client->test_wrapper_set_state(TaskControllerClient::StateMachineState::WaitForObjectPoolActivateResponse);
	queue_message({ 0x91, 0x01, 0xD2, 0x04, 0x15, 0x03, 0x02, 0xFF });
	client->update();
	time_source.simulate_delay_ms(6001); // Over the start up delay
	client->update();
	EXPECT_EQ(TaskControllerClient::StateMachineState::Disconnected, client->test_wrapper_get_state());
	expect_upload_result(TaskControllerClient::ObjectPoolUploadResult::Outcome::ActivationRefused, "refused pool", 0x01, 0x02, 1234, 789);

	client->configure(correctedPool, 1, 32, 32, true, false, true, false, true);
	client->initialize(false);
	client->update();
	EXPECT_EQ(TaskControllerClient::StateMachineState::WaitForStartUpDelay, client->test_wrapper_get_state());
	expect_whole_upload_of(*correctedPool, "corrected pool");
}

TEST_F(TaskControllerClientConnectedTest, IgnoresAnswersInTheWrongState)
{
	record_upload_results();
	connect();
	receive({ 0x91, 0x01, 0xD2, 0x04, 0x15, 0x03, 0x02, 0xFF });
	receive({ 0x71, 0x01, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
	receive({ 0x51, 0x01, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
	EXPECT_TRUE(uploadResults.empty());
	EXPECT_EQ(TaskControllerClient::StateMachineState::Connected, client->test_wrapper_get_state());
}

TEST_F(TaskControllerClientConnectedTest, IgnoresBroadcastsFromAnotherECU)
{
	const auto otherECU = test_helpers::force_claim_partnered_control_function(0xE3, 0);

	record_upload_results();
	client->test_wrapper_set_state(TaskControllerClient::StateMachineState::WaitForObjectPoolActivateResponse);
	CANNetworkManager::CANNetwork.process_receive_can_message_frame(test_helpers::create_message_frame_broadcast(5, 0xCB00, otherECU, { 0x91, 0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0x00, 0xFF }));
	CANNetworkManager::CANNetwork.update();
	client->test_wrapper_process_rx_messages();
	EXPECT_TRUE(uploadResults.empty());
	EXPECT_EQ(TaskControllerClient::StateMachineState::WaitForObjectPoolActivateResponse, client->test_wrapper_get_state());

	client->test_wrapper_set_state(TaskControllerClient::StateMachineState::WaitForServerStatusMessage);
	CANNetworkManager::CANNetwork.process_receive_can_message_frame(test_helpers::create_message_frame_broadcast(5, 0xCB00, otherECU, { 0xFE, 0xFF, 0xFF, 0xFF, 0x01, 0x00, 0x00, 0xFF }));
	CANNetworkManager::CANNetwork.update();
	client->test_wrapper_process_rx_messages();
	EXPECT_EQ(TaskControllerClient::StateMachineState::WaitForServerStatusMessage, client->test_wrapper_get_state());

	queue_status();
	client->test_wrapper_process_rx_messages();
	EXPECT_EQ(TaskControllerClient::StateMachineState::SendWorkingSetMaster, client->test_wrapper_get_state()) << "our TC";
}

TEST_F(TaskControllerClientConnectedTest, UploadResultListenerCanCallTheClient)
{
	auto stateSeen = TaskControllerClient::StateMachineState::Connected;
	bool connectedSeen = true;
	bool returned = false;

	client->get_object_pool_upload_result_event_dispatcher().add_listener([this, &stateSeen, &connectedSeen, &returned](const TaskControllerClient::ObjectPoolUploadResult &) {
		stateSeen = client->get_state();
		connectedSeen = client->get_is_connected();
		client->restart();
		returned = true;
	});
	client->test_wrapper_set_state(TaskControllerClient::StateMachineState::WaitForObjectPoolActivateResponse);
	receive({ 0x91, 0x01, 0xD2, 0x04, 0x15, 0x03, 0x02, 0xFF });
	EXPECT_TRUE(returned);
	EXPECT_EQ(TaskControllerClient::StateMachineState::Disconnected, stateSeen);
	EXPECT_FALSE(connectedSeen);
	EXPECT_TRUE(client->get_is_initialized());
}

TEST_F(TaskControllerClientConnectedTest, ReportsTheUploadResultAgainAfterAReupload)
{
	record_upload_results();
	client->configure(make_pool(0x8D), 1, 32, 32, true, false, true, false, true);
	connect();
	client->test_wrapper_set_state(TaskControllerClient::StateMachineState::WaitForObjectPoolActivateResponse);
	receive({ 0x91, 0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0x00, 0xFF });
	expect_upload_result(TaskControllerClient::ObjectPoolUploadResult::Outcome::Activated, "first upload");

	ASSERT_TRUE(client->reupload_device_descriptor_object_pool(make_pool(0x01)));
	let_the_tc_delete_the_pool();
	client->update();
	EXPECT_TRUE(uploadResults.empty()) << "deactivation and deletion";

	client->test_wrapper_set_state(TaskControllerClient::StateMachineState::WaitForObjectPoolActivateResponse);
	receive({ 0x91, 0x01, 0xD2, 0x04, 0x15, 0x03, 0x02, 0xFF });
	expect_upload_result(TaskControllerClient::ObjectPoolUploadResult::Outcome::ActivationRefused, "re-upload", 0x01, 0x02, 1234, 789);
}

TEST_F(TaskControllerClientConnectedTest, DeactivateStaysDisconnectedWhateverTheAnswer)
{
	const std::array<std::uint8_t, 8> deactivate = { 0x81, 0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF };
	client->configure(make_pool(0x8D), 1, 32, 32, true, false, true, false, true);

	// Unanswered first (-1), so the later answers show that the client still receives after a timeout
	for (const int errorByte : { -1, 0, 1 })
	{
		client->restart();
		client->update();
		EXPECT_EQ(TaskControllerClient::StateMachineState::WaitForStartUpDelay, client->test_wrapper_get_state()) << errorByte;
		connect();

		EXPECT_TRUE(client->deactivate()) << errorByte;
		EXPECT_FALSE(client->deactivate()) << errorByte;
		client->update();
		const auto frames = sent_frames(0x01);
		ASSERT_EQ(1u, frames.size()) << errorByte;
		EXPECT_TRUE(std::equal(deactivate.begin(), deactivate.end(), frames.front().data)) << errorByte;

		if (errorByte < 0)
		{
			time_source.simulate_delay_ms(1994); // sent_frames() took 5 ms already
			client->update();
			EXPECT_EQ(TaskControllerClient::StateMachineState::WaitForObjectPoolDeactivateResponse, client->test_wrapper_get_state());
			time_source.simulate_delay_ms(1);
		}
		else
		{
			receive({ 0x91, static_cast<std::uint8_t>(errorByte), 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
		}

		for (std::uint32_t i = 0; i < 3; i++)
		{
			client->update();
			EXPECT_EQ(TaskControllerClient::StateMachineState::Disconnected, client->test_wrapper_get_state()) << errorByte;
		}
	}
}

TEST_F(TaskControllerClientConnectedTest, DeactivateWhileConnectingStaysDisconnected)
{
	client->configure(make_pool(0x8D), 1, 32, 32, true, false, true, false, true);
	client->update();

	EXPECT_FALSE(client->deactivate());
	client->update();
	client->update();
	EXPECT_EQ(TaskControllerClient::StateMachineState::Disconnected, client->test_wrapper_get_state());

	client->restart();
	client->update();
	EXPECT_EQ(TaskControllerClient::StateMachineState::WaitForStartUpDelay, client->test_wrapper_get_state());
}

TEST_F(TaskControllerClientConnectedTest, DeactivateThatCannotBeSentKeepsTheClientRunning)
{
	connect();
	EXPECT_TRUE(client->deactivate());

	CANHardwareInterface::stop();
	time_source.simulate_delay_ms(1999);
	client->update();
	EXPECT_EQ(TaskControllerClient::StateMachineState::DeactivateObjectPool, client->test_wrapper_get_state());
	time_source.simulate_delay_ms(1);
	client->update();
	CANHardwareInterface::start(false);

	EXPECT_EQ(TaskControllerClient::StateMachineState::Disconnected, client->test_wrapper_get_state());
	EXPECT_FALSE(client->test_wrapper_get_termination_requested());
}

TEST_F(TaskControllerClientConnectedTest, ARestartWhileTheDeactivateTimesOutIsKept)
{
	client->configure(make_pool(0x8D), 1, 32, 32, true, false, true, false, true);
	connect();
	EXPECT_TRUE(client->deactivate());

	CallbackLogger logger;
	logger.onLog = [this](const std::string &text) {
		if (std::string::npos != text.find("Timeout sending object pool deactivate"))
		{
			client->restart();
		}
	};
	CANHardwareInterface::stop();
	time_source.simulate_delay_ms(2001);
	CANStackLogger::set_can_stack_logger_sink(&logger);
	client->update();
	CANStackLogger::set_can_stack_logger_sink(&discardingLogger);
	CANHardwareInterface::start(false);

	EXPECT_FALSE(client->test_wrapper_get_termination_requested());
	client->update();
	EXPECT_EQ(TaskControllerClient::StateMachineState::WaitForStartUpDelay, client->test_wrapper_get_state());
}

TEST_F(TaskControllerClientConnectedTest, AReuploadThatCannotBeStartedReconnects)
{
	client->configure(make_pool(0x8D), 1, 32, 32, true, false, true, false, true);
	connect();
	ASSERT_TRUE(client->reupload_device_descriptor_object_pool(make_pool(0x01)));

	CANHardwareInterface::stop();
	time_source.simulate_delay_ms(2001);
	client->update();
	CANHardwareInterface::start(false);

	EXPECT_EQ(TaskControllerClient::StateMachineState::Disconnected, client->test_wrapper_get_state());
	EXPECT_FALSE(client->test_wrapper_get_termination_requested());
	client->update();
	EXPECT_EQ(TaskControllerClient::StateMachineState::WaitForStartUpDelay, client->test_wrapper_get_state());
}

TEST_F(TaskControllerClientConnectedTest, DeactivateAfterTerminateDoesNothing)
{
	connect();
	client->terminate();
	EXPECT_FALSE(client->deactivate());
}

TEST_F(TaskControllerClientConnectedTest, InitializeEndsADeactivation)
{
	DerivedTestTCClient otherClient(partnerTC, internalECU);
	otherClient.configure(make_pool(0x8D), 1, 32, 32, true, false, true, false, true);

	EXPECT_FALSE(otherClient.deactivate()); // Not initialized yet
	otherClient.initialize(false);
	otherClient.update();
	EXPECT_EQ(TaskControllerClient::StateMachineState::WaitForStartUpDelay, otherClient.test_wrapper_get_state());

	EXPECT_FALSE(otherClient.deactivate());
	otherClient.terminate();
	otherClient.initialize(false);
	otherClient.update();
	otherClient.update();
	EXPECT_EQ(TaskControllerClient::StateMachineState::WaitForStartUpDelay, otherClient.test_wrapper_get_state());
}
