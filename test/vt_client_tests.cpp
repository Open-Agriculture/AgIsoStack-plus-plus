#include <gtest/gtest.h>

#include <algorithm>
#include <map>
#include <thread>

#include "isobus/hardware_integration/can_hardware_interface.hpp"
#include "isobus/hardware_integration/virtual_can_plugin.hpp"
#include "isobus/isobus/can_general_parameter_group_numbers.hpp"
#include "isobus/isobus/can_network_manager.hpp"
#include "isobus/isobus/can_stack_logger.hpp"
#include "isobus/isobus/isobus_virtual_terminal_base.hpp"
#include "isobus/isobus/isobus_virtual_terminal_client.hpp"
#include "isobus/utility/system_timing.hpp"

#include "helpers/control_function_helpers.hpp"
#include "helpers/messaging_helpers.hpp"
#include "helpers/object_pool_helpers.hpp"
#include "helpers/test_fixture.hpp"

using namespace isobus;

class DerivedTestVTClient : public VirtualTerminalClient
{
public:
	DerivedTestVTClient(std::shared_ptr<PartneredControlFunction> partner, std::shared_ptr<InternalControlFunction> clientSource) :
	  VirtualTerminalClient(partner, clientSource) {
		  // Does nothing
	  };

	void test_wrapper_process_rx_message(const CANMessage &message, void *parentPointer)
	{
		VirtualTerminalClient::process_rx_message(message, parentPointer);
	}

	bool test_wrapper_get_any_pool_needs_scaling() const
	{
		return VirtualTerminalClient::get_any_pool_needs_scaling();
	}

	bool test_wrapper_scale_object_pools()
	{
		return VirtualTerminalClient::scale_object_pools();
	}

	bool test_wrapper_get_is_object_scalable(VirtualTerminalObjectType type) const
	{
		return VirtualTerminalClient::get_is_object_scalable(type);
	}

	FontSize test_wrapper_get_font_or_next_smallest_font(FontSize originalFont) const
	{
		return VirtualTerminalClient::get_font_or_next_smallest_font(originalFont);
	}

	FontSize test_wrapper_remap_font_to_scale(FontSize originalFont, float scaleFactor) const
	{
		return VirtualTerminalClient::remap_font_to_scale(originalFont, scaleFactor);
	}

	std::uint32_t test_wrapper_get_minimum_object_length(VirtualTerminalObjectType type) const
	{
		return VirtualTerminalClient::get_minimum_object_length(type);
	}

	static std::vector<std::uint16_t> test_wrapper_get_soft_key_scaled_object_ids(const std::vector<std::vector<std::uint8_t> *> &pools)
	{
		return VirtualTerminalClient::get_soft_key_scaled_object_ids(pools);
	}

	std::uint32_t test_wrapper_get_number_bytes_in_object(const std::uint8_t *buffer, std::uint32_t bufferLength)
	{
		return VirtualTerminalClient::get_number_bytes_in_object(buffer, bufferLength);
	}

	bool test_wrapper_resize_object(std::uint8_t *buffer, float scaleFactor, VirtualTerminalObjectType type)
	{
		return resize_object(buffer, scaleFactor, type);
	}

	void test_wrapper_set_supported_fonts(std::uint8_t smallFontsBitfield, std::uint8_t largeFontsBitfield)
	{
		smallFontSizesBitfield = smallFontsBitfield;
		largeFontSizesBitfield = largeFontsBitfield;
	}

	void test_wrapper_set_supported_font_styles(std::uint8_t fontStylesBitfieldValue)
	{
		fontStylesBitfield = fontStylesBitfieldValue;
	}

	void test_wrapper_set_state(VirtualTerminalClient::StateMachineState value)
	{
		VirtualTerminalClient::set_state(value);
	}

	void test_wrapper_set_vt_version(std::uint8_t version)
	{
		connectedVTVersion = version;
	}
	void test_wrapper_refresh_vt_status()
	{
		lastVTStatusTimestamp_ms = SystemTiming::get_timestamp_ms();
	}
	bool test_wrapper_send_auxiliary_maintenance() const
	{
		return send_auxiliary_input_maintenance();
	}
	bool test_wrapper_update_auxiliary_input_status(std::uint16_t objectID)
	{
		return update_auxiliary_input_status(objectID);
	}

	void test_wrapper_set_screen(std::uint16_t dataMaskPixels, std::uint8_t softKeyPixels)
	{
		test_wrapper_set_screen(dataMaskPixels, softKeyPixels, softKeyPixels);
	}

	void test_wrapper_set_screen(std::uint16_t dataMaskPixels, std::uint8_t softKeyWidth, std::uint8_t softKeyHeight)
	{
		xPixels = dataMaskPixels;
		yPixels = dataMaskPixels;
		softKeyXAxisPixels = softKeyWidth;
		softKeyYAxisPixels = softKeyHeight;
	}

	const std::vector<std::uint8_t> &test_wrapper_get_scaled_pool(std::uint8_t poolIndex) const
	{
		return objectPools.at(poolIndex).scaledObjectPool;
	}

	// The command queued last, while not connected to a VT, as it would be sent now; the queue is emptied
	std::vector<std::uint8_t> test_wrapper_take_queued_command()
	{
		std::vector<std::uint8_t> retVal;
		if (!commandQueue.empty())
		{
			const QueuedCommand &command = commandQueue.back();
			retVal = command.autoScale ? scale_command(command.data) : command.data;
			commandQueue.clear();
		}
		return retVal;
	}

	static std::vector<std::uint8_t> staticTestPool;

	static bool testWrapperDataChunkCallback(std::uint32_t,
	                                         std::uint32_t bytesOffset,
	                                         std::uint32_t numberOfBytesNeeded,
	                                         std::uint8_t *chunkBuffer,
	                                         void *)
	{
		memcpy(chunkBuffer, &staticTestPool.data()[bytesOffset], numberOfBytesNeeded);
		return true;
	}

	void test_wrapper_process_command_queue()
	{
		VirtualTerminalClient::process_command_queue();
	}

	using VirtualTerminalClient::commandQueue;
	using VirtualTerminalClient::connectedVTVersion;
	using VirtualTerminalClient::pendingExtendedVersionDeletes;
	using VirtualTerminalClient::state;
};

std::vector<std::uint8_t> DerivedTestVTClient::staticTestPool;

class VirtualTerminalTest : public AgIsoStackTestFixture
{
protected:
	static CANMessage create_vt_to_ecu_message(const std::vector<std::uint8_t> &data)
	{
		CANIdentifier identifier(CANIdentifier::Type::Extended, static_cast<std::uint32_t>(CANLibParameterGroupNumber::VirtualTerminalToECU), CANIdentifier::CANPriority::PriorityDefault6, 0, 0);
		return CANMessage(CANMessage::Type::Receive, identifier, data, nullptr, nullptr, 0);
	}
};

TEST_F(VirtualTerminalTest, InitializeAndInitialState)
{
	NAME clientNAME(0);
	auto internalECU = CANNetworkManager::CANNetwork.create_internal_control_function(clientNAME, 0, 0x26);

	std::vector<isobus::NAMEFilter> vtNameFilters;
	const isobus::NAMEFilter testFilter(isobus::NAME::NAMEParameters::FunctionCode, static_cast<std::uint8_t>(isobus::NAME::Function::VirtualTerminal));
	vtNameFilters.push_back(testFilter);

	auto vtPartner = CANNetworkManager::CANNetwork.create_partnered_control_function(0, vtNameFilters);

	DerivedTestVTClient clientUnderTest(vtPartner, internalECU);

	EXPECT_EQ(false, clientUnderTest.get_is_initialized());
	EXPECT_EQ(false, clientUnderTest.get_is_connected());

	clientUnderTest.initialize(false);

	EXPECT_EQ(true, clientUnderTest.get_is_initialized());

	clientUnderTest.initialize(false);

	EXPECT_EQ(true, clientUnderTest.get_is_initialized()); // Double init should be at least tolerated

	EXPECT_EQ(false, clientUnderTest.get_has_adjustable_volume_output());
	EXPECT_EQ(false, clientUnderTest.get_multiple_frequency_audio_output());
	EXPECT_EQ(false, clientUnderTest.get_support_pointing_device_with_pointing_message());
	EXPECT_EQ(false, clientUnderTest.get_support_touchscreen_with_pointing_message());
	EXPECT_EQ(false, clientUnderTest.get_support_intermediate_coordinates_during_drag_operations());
	EXPECT_EQ(0, clientUnderTest.get_number_y_pixels());
	EXPECT_EQ(0, clientUnderTest.get_number_x_pixels());
	EXPECT_EQ(VirtualTerminalClient::VTVersion::ReservedOrUnknown, clientUnderTest.get_connected_vt_version());

	EXPECT_NE(nullptr, clientUnderTest.get_internal_control_function());
	EXPECT_NE(nullptr, clientUnderTest.get_partner_control_function());

	clientUnderTest.terminate();
	CANNetworkManager::CANNetwork.deactivate_control_function(vtPartner);
	CANNetworkManager::CANNetwork.deactivate_control_function(internalECU);
}

// AUX-N protocol tests use the normal message boundary and never construct an object pool.
struct AuxiliaryTestCAN
{
	VirtualCANPlugin vt;
	std::shared_ptr<InternalControlFunction> ecu;
	std::shared_ptr<PartneredControlFunction> partner;

	explicit AuxiliaryTestCAN(test_helpers::TestTimeSource &clock)
	{
		vt.open();
		CANHardwareInterface::set_number_of_can_channels(1);
		CANHardwareInterface::assign_can_channel_frame_handler(0, std::make_shared<VirtualCANPlugin>());
		CANHardwareInterface::start(false);
		ecu = test_helpers::claim_internal_control_function(0x37, 0, clock);
		partner = test_helpers::force_claim_partnered_control_function(0x26, 0);
	}
	~AuxiliaryTestCAN()
	{
		vt.close();
		CANHardwareInterface::stop();
		CANNetworkManager::CANNetwork.deactivate_control_function(partner);
		CANNetworkManager::CANNetwork.deactivate_control_function(ecu);
	}
};

static std::shared_ptr<ControlFunction> auxiliary_device(std::uint64_t name, std::uint8_t address)
{
	return std::make_shared<ControlFunction>(NAME(name), address, 0);
}

struct AuxiliaryPreferences
{
	std::map<std::uint64_t, std::vector<VirtualTerminalClient::AssignedAuxiliaryFunction>> byName;
	unsigned int loadCalls = 0;
};

static std::vector<VirtualTerminalClient::AssignedAuxiliaryFunction> load_auxiliary_preferences(std::uint64_t name, std::uint16_t, void *context)
{
	auto &preferences = *static_cast<AuxiliaryPreferences *>(context);
	++preferences.loadCalls;
	return preferences.byName[name];
}

static void store_auxiliary_preferences(std::uint64_t name, std::uint16_t, const std::vector<VirtualTerminalClient::AssignedAuxiliaryFunction> &assignments, void *context)
{
	static_cast<AuxiliaryPreferences *>(context)->byName[name] = assignments;
}

static void receive_auxiliary(DerivedTestVTClient &client, const std::shared_ptr<ControlFunction> &source, const std::vector<std::uint8_t> &data)
{
	const bool broadcast = (data[0] == 0x23) || (data[0] == 0x26) || (data[0] == 0xFE);
	const auto pgn = (data[0] == 0x23) ? 0xE700 : 0xE600;
	if (broadcast)
	{
		const auto message = test_helpers::create_message_broadcast(6, pgn, source, data.data(), static_cast<std::uint32_t>(data.size()));
		client.test_wrapper_process_rx_message(message, &client);
	}
	else
	{
		auto message = test_helpers::create_message(6, pgn, client.get_internal_control_function(), source, data.data(), static_cast<std::uint32_t>(data.size()));
		client.test_wrapper_process_rx_message(message, &client);
	}
}

static void auxiliary_maintenance(DerivedTestVTClient &client, const std::shared_ptr<ControlFunction> &source, std::uint16_t model, std::uint8_t ready = 1)
{
	receive_auxiliary(client, source, { 0x23, static_cast<std::uint8_t>(model), static_cast<std::uint8_t>(model >> 8), ready, 0xFF, 0xFF, 0xFF, 0xFF });
}

static void auxiliary_assignment(DerivedTestVTClient &client, const std::shared_ptr<ControlFunction> &vt, std::uint64_t name, std::uint16_t function, std::uint16_t input, std::uint8_t flags = 0x84, std::size_t length = 16)
{
	std::vector<std::uint8_t> bytes(length, 0xFF);
	bytes[0] = 0x24;
	for (std::size_t i = 0; i < 8; ++i)
	{
		bytes[i + 1] = static_cast<std::uint8_t>(name >> (8 * i));
	}
	bytes[9] = flags;
	bytes[10] = static_cast<std::uint8_t>(input);
	bytes[11] = static_cast<std::uint8_t>(input >> 8);
	bytes[12] = static_cast<std::uint8_t>(function);
	bytes[13] = static_cast<std::uint8_t>(function >> 8);
	receive_auxiliary(client, vt, bytes);
}

static void auxiliary_status(DerivedTestVTClient &client, const std::shared_ptr<ControlFunction> &source, std::uint16_t input)
{
	receive_auxiliary(client, source, { 0x26, static_cast<std::uint8_t>(input), static_cast<std::uint8_t>(input >> 8), 0x56, 0, 0x78, 0, 0 });
}

static void auxiliary_response(DerivedTestVTClient &client, const std::shared_ptr<ControlFunction> &vt, std::uint8_t error = 0)
{
	receive_auxiliary(client, vt, { 0x22, error, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
}

static void update_auxiliary_client(DerivedTestVTClient &client)
{
	client.test_wrapper_refresh_vt_status();
	client.update();
}

static std::vector<CANMessageFrame> auxiliary_frames(VirtualCANPlugin &vt)
{
	CANHardwareInterface::update();
	std::vector<CANMessageFrame> frames;
	CANMessageFrame frame{};
	while (vt.read_frame(frame, 0))
	{
		const auto pgn = CANIdentifier(frame.identifier).get_parameter_group_number();
		if ((pgn == 0xE600) || (pgn == 0xE700) || (pgn == 0xEC00) || (pgn == 0xEB00))
		{
			frames.push_back(frame);
		}
	}
	return frames;
}

static void auxiliary_status_enable(DerivedTestVTClient &client, const std::shared_ptr<ControlFunction> &vt, std::uint16_t input, bool enable)
{
	receive_auxiliary(client, vt, { 0x25, static_cast<std::uint8_t>(input), static_cast<std::uint8_t>(input >> 8), static_cast<std::uint8_t>(enable), 0xFF, 0xFF, 0xFF, 0xFF });
}

static void auxiliary_vt_status(DerivedTestVTClient &client, const std::shared_ptr<ControlFunction> &vt, std::uint8_t busyCodes)
{
	receive_auxiliary(client, vt, { 0xFE, 0x26, 0xFF, 0xFF, 0xFF, 0xFF, busyCodes, 0x01 });
}

static std::vector<std::uint8_t> receive_ecu_to_vt_payload(AuxiliaryTestCAN &can, test_helpers::TestTimeSource &clock)
{
	CANNetworkManager::CANNetwork.update();
	clock.update_for_ms(10);
	for (const auto &frame : auxiliary_frames(can.vt))
	{
		if ((CANIdentifier(frame.identifier).get_parameter_group_number() == 0xE700) && (frame.data[0] == 0x22))
		{
			return { frame.data, frame.data + frame.dataLength };
		}
		if ((CANIdentifier(frame.identifier).get_parameter_group_number() == 0xEC00) &&
		    (frame.data[0] == 0x10) && (frame.data[5] == 0) && (frame.data[6] == 0xE7) && (frame.data[7] == 0))
		{
			const std::size_t length = frame.data[1] | (frame.data[2] << 8);
			const auto packets = frame.data[3];
			CANNetworkManager::CANNetwork.process_receive_can_message_frame(test_helpers::create_message_frame(
			  6, 0xEC00, can.ecu, can.partner, { 0x11, packets, 1, 0xFF, 0xFF, 0, 0xE7, 0 }));
			clock.update_for_ms(10);
			CANNetworkManager::CANNetwork.update();
			std::vector<std::uint8_t> payload;
			for (const auto &packet : auxiliary_frames(can.vt))
			{
				if (CANIdentifier(packet.identifier).get_parameter_group_number() == 0xEB00)
				{
					EXPECT_EQ(payload.size() / 7 + 1, packet.data[0]);
					payload.insert(payload.end(), packet.data + 1, packet.data + 8);
				}
			}
			EXPECT_EQ(static_cast<std::size_t>(packets) * 7, payload.size());
			if (payload.size() < length)
			{
				ADD_FAILURE() << "Incomplete ECU to VT transport";
				return {};
			}
			payload.resize(length);
			CANNetworkManager::CANNetwork.process_receive_can_message_frame(test_helpers::create_message_frame(
			  6, 0xEC00, can.ecu, can.partner, { 0x13, frame.data[1], frame.data[2], packets, 0xFF, 0, 0xE7, 0 }));
			clock.update_for_ms(10);
			CANNetworkManager::CANNetwork.update();
			return payload;
		}
	}
	ADD_FAILURE() << "No ECU to VT message transmitted";
	return {};
}

static void expect_empty_preferred_assignment(const std::vector<std::uint8_t> &payload)
{
	ASSERT_EQ(CAN_DATA_LENGTH, payload.size());
	EXPECT_EQ(0x22, payload[0]);
	EXPECT_EQ(0, payload[1]);
	for (std::size_t i = 2; i < payload.size(); ++i)
	{
		EXPECT_EQ(0xFF, payload[i]);
	}
}

static void expect_assignment_response(AuxiliaryTestCAN &can, std::uint16_t function, std::uint8_t error)
{
	const auto frames = auxiliary_frames(can.vt);
	const auto response = std::find_if(frames.begin(), frames.end(), [](const CANMessageFrame &frame) {
		return CANIdentifier(frame.identifier).get_parameter_group_number() == 0xE700 && frame.data[0] == 0x24;
	});
	ASSERT_NE(frames.end(), response);
	EXPECT_EQ((std::vector<std::uint8_t>{ 0x24, static_cast<std::uint8_t>(function), static_cast<std::uint8_t>(function >> 8), error, 0xFF, 0xFF, 0xFF, 0xFF }),
	          (std::vector<std::uint8_t>(response->data, response->data + response->dataLength)));
}

TEST_F(VirtualTerminalTest, ConcurrentTerminate)
{
	NAME clientNAME(0);
	clientNAME.set_ecu_instance(2);
	auto internalECU = CANNetworkManager::CANNetwork.create_internal_control_function(clientNAME, 0, 0x27);

	std::vector<isobus::NAMEFilter> vtNameFilters;
	const isobus::NAMEFilter testFilter(isobus::NAME::NAMEParameters::FunctionCode, static_cast<std::uint8_t>(isobus::NAME::Function::VirtualTerminal));
	vtNameFilters.push_back(testFilter);

	auto vtPartner = CANNetworkManager::CANNetwork.create_partnered_control_function(0, vtNameFilters);

	// The owner terminates the client while another thread does too. Joining the worker twice hangs,
	// or aborts, within a few rounds.
	for (int round = 0; round < 20; round++)
	{
		DerivedTestVTClient clientUnderTest(vtPartner, internalECU);
		clientUnderTest.initialize(true);

		std::thread other([&clientUnderTest]() { clientUnderTest.terminate(); });
		clientUnderTest.terminate();
		other.join();
		EXPECT_FALSE(clientUnderTest.get_is_initialized());
	}

	CANNetworkManager::CANNetwork.deactivate_control_function(vtPartner);
	CANNetworkManager::CANNetwork.deactivate_control_function(internalECU);
}

TEST_F(VirtualTerminalTest, PopulatedPreferredAssignmentsIncludePacketPadding)
{
	for (const bool twoFunctions : { false, true })
	{
		SCOPED_TRACE(twoFunctions ? "two functions" : "one function");
		AuxiliaryTestCAN can(time_source);
		AuxiliaryPreferences preferences;
		const std::uint64_t name = 0x0807060504030201;
		preferences.byName[name] = { { 0x0101, 0x1234, VirtualTerminalClient::AuxiliaryTypeTwoFunctionType::BooleanMomentary } };
		if (twoFunctions)
		{
			preferences.byName[name].push_back({ 0x0102, 0x5678, VirtualTerminalClient::AuxiliaryTypeTwoFunctionType::BooleanMomentary });
		}
		DerivedTestVTClient client(can.partner, can.ecu);
		client.set_auxiliary_functions_enabled(true);
		client.set_auxiliary_assignment_callbacks(load_auxiliary_preferences, store_auxiliary_preferences, &preferences);
		client.test_wrapper_set_vt_version(6);
		client.initialize(false);
		client.test_wrapper_set_state(VirtualTerminalClient::StateMachineState::Connected);
		auxiliary_maintenance(client, auxiliary_device(name, 0x21), 0x3344);
		update_auxiliary_client(client);
		std::vector<std::uint8_t> expected = { 0x22, 1, 1, 2, 3, 4, 5, 6, 7, 8, 0x44, 0x33, static_cast<std::uint8_t>(twoFunctions ? 2 : 1), 1, 1, 0x34, 0x12 };
		if (twoFunctions)
		{
			expected.insert(expected.end(), { 2, 1, 0x78, 0x56 });
		}
		expected.resize(24, 0xFF);
		EXPECT_EQ(expected, receive_ecu_to_vt_payload(can, time_source));
	}
}

TEST_F(VirtualTerminalTest, AuxiliaryStatusRetriesAfterTransmitQueueFull)
{
	for (const bool learnMode : { false, true })
	{
		SCOPED_TRACE(learnMode);
		AuxiliaryTestCAN can(time_source);
		DerivedTestVTClient client(can.partner, can.ecu);
		client.add_auxiliary_input_object_id(0x1234);
		client.initialize(false);
		client.test_wrapper_set_state(VirtualTerminalClient::StateMachineState::Connected);
		auxiliary_status_enable(client, can.partner, 0x1234, true);
		auxiliary_vt_status(client, can.partner, learnMode ? 0x40 : 0);
		auxiliary_frames(can.vt);

		time_source.simulate_delay_ms(50);
		client.update_auxiliary_input(0x1234, 1, 2, true);
		auxiliary_frames(can.vt);
		time_source.simulate_delay_ms(50);

		// Fill the queue without servicing the hardware, then attempt an interaction status.
		CANMessageFrame filler{};
		std::size_t queued = 0;
		while ((queued < 100) && CANHardwareInterface::transmit_can_frame(filler))
		{
			++queued;
		}
		ASSERT_GT(queued, 0);
		ASSERT_LT(queued, 100);
		client.update_auxiliary_input(0x1234, 3, 4, true);
		EXPECT_FALSE(client.test_wrapper_update_auxiliary_input_status(0x1234));
		auxiliary_frames(can.vt); // Free the queue without advancing time.

		ASSERT_TRUE(client.test_wrapper_update_auxiliary_input_status(0x1234));
		const auto frames = auxiliary_frames(can.vt);
		ASSERT_EQ(1, frames.size());
		EXPECT_EQ(learnMode ? 0xE700 : 0xE600, CANIdentifier(frames.front().identifier).get_parameter_group_number());
		EXPECT_EQ(0x26, frames.front().data[0]);
		EXPECT_EQ(3, frames.front().data[3]);
		EXPECT_EQ(4, frames.front().data[5]);
		EXPECT_EQ(learnMode ? 0x0F : 0x0C, frames.front().data[7]);

		// A successful retry starts the existing 50 ms minimum interval.
		client.update_auxiliary_input(0x1234, 5, 6, true);
		time_source.simulate_delay_ms(49);
		EXPECT_FALSE(client.test_wrapper_update_auxiliary_input_status(0x1234));
		EXPECT_TRUE(auxiliary_frames(can.vt).empty());
		time_source.simulate_delay_ms(1);
		EXPECT_TRUE(client.test_wrapper_update_auxiliary_input_status(0x1234));
		auxiliary_frames(can.vt);

		// Periodic status no longer reports the successfully submitted interaction.
		time_source.simulate_delay_ms(1000);
		EXPECT_TRUE(client.test_wrapper_update_auxiliary_input_status(0x1234));
		const auto periodicFrames = auxiliary_frames(can.vt);
		ASSERT_EQ(1, periodicFrames.size());
		EXPECT_EQ(learnMode ? 0x05 : 0x04, periodicFrames.front().data[7]);
	}
}

TEST_F(VirtualTerminalTest, InputStatusEnableDisableAllAndLearnModeTiming)
{
	AuxiliaryTestCAN can(time_source);
	DerivedTestVTClient client(can.partner, can.ecu);
	client.add_auxiliary_input_object_id(0x1234);
	client.add_auxiliary_input_object_id(0x1235);
	client.initialize(false);
	client.test_wrapper_set_state(VirtualTerminalClient::StateMachineState::Connected);
	time_source.update_for_ms(100);
	update_auxiliary_client(client);
	auto frames = auxiliary_frames(can.vt);
	EXPECT_FALSE(std::any_of(frames.begin(), frames.end(), [](const CANMessageFrame &frame) {
		return CANIdentifier(frame.identifier).get_parameter_group_number() == 0xE600 && frame.data[0] == 0x26;
	}));

	auxiliary_status_enable(client, can.partner, 0x1234, true);
	auxiliary_status_enable(client, can.partner, 0x1235, true);
	frames = auxiliary_frames(can.vt);
	auto response = std::find_if(frames.begin(), frames.end(), [](const CANMessageFrame &frame) {
		return CANIdentifier(frame.identifier).get_parameter_group_number() == 0xE700 && frame.data[0] == 0x25;
	});
	ASSERT_NE(frames.end(), response);
	EXPECT_EQ(1, response->data[3]);
	EXPECT_EQ(0, response->data[4]);
	client.update_auxiliary_input(0x1234, 1, 2);
	frames = auxiliary_frames(can.vt);
	EXPECT_TRUE(std::any_of(frames.begin(), frames.end(), [](const CANMessageFrame &frame) {
		return CANIdentifier(frame.identifier).get_parameter_group_number() == 0xE600 && frame.data[0] == 0x26;
	}));
	auxiliary_status_enable(client, can.partner, 0x1234, false);
	client.update_auxiliary_input(0x1234, 2, 3);
	frames = auxiliary_frames(can.vt);
	EXPECT_FALSE(std::any_of(frames.begin(), frames.end(), [](const CANMessageFrame &frame) {
		return CANIdentifier(frame.identifier).get_parameter_group_number() == 0xE600 && frame.data[0] == 0x26;
	}));
	client.update_auxiliary_input(0x1235, 2, 3);
	frames = auxiliary_frames(can.vt);
	EXPECT_TRUE(std::any_of(frames.begin(), frames.end(), [](const CANMessageFrame &frame) {
		return CANIdentifier(frame.identifier).get_parameter_group_number() == 0xE600 && frame.data[0] == 0x26;
	}));

	auxiliary_status_enable(client, can.partner, 0xFFFF, false);
	frames = auxiliary_frames(can.vt);
	response = std::find_if(frames.begin(), frames.end(), [](const CANMessageFrame &frame) {
		return CANIdentifier(frame.identifier).get_parameter_group_number() == 0xE700 && frame.data[0] == 0x25;
	});
	ASSERT_NE(frames.end(), response);
	EXPECT_EQ(0xFF, response->data[1]);
	EXPECT_EQ(0xFF, response->data[2]);
	EXPECT_EQ(0, response->data[3]);
	EXPECT_EQ(0, response->data[4]);
	client.update_auxiliary_input(0x1235, 3, 4);
	frames = auxiliary_frames(can.vt);
	EXPECT_FALSE(std::any_of(frames.begin(), frames.end(), [](const CANMessageFrame &frame) {
		return CANIdentifier(frame.identifier).get_parameter_group_number() == 0xE600 && frame.data[0] == 0x26;
	}));
	auxiliary_status_enable(client, can.partner, 0xFFFF, true);
	frames = auxiliary_frames(can.vt);
	response = std::find_if(frames.begin(), frames.end(), [](const CANMessageFrame &frame) {
		return CANIdentifier(frame.identifier).get_parameter_group_number() == 0xE700 && frame.data[0] == 0x25;
	});
	ASSERT_NE(frames.end(), response);
	EXPECT_EQ(1, response->data[4]);
	client.update_auxiliary_input(0x1234, 2, 3);
	frames = auxiliary_frames(can.vt);
	EXPECT_FALSE(std::any_of(frames.begin(), frames.end(), [](const CANMessageFrame &frame) {
		return CANIdentifier(frame.identifier).get_parameter_group_number() == 0xE600 && frame.data[0] == 0x26;
	}));

	// Learn mode sends changed values even while the input remains disabled.
	auxiliary_vt_status(client, can.partner, 0x40);
	client.update_auxiliary_input(0x1234, 3, 4);
	time_source.update_for_ms(49);
	client.update_auxiliary_input(0x1234, 4, 5);
	frames = auxiliary_frames(can.vt);
	EXPECT_FALSE(std::any_of(frames.begin(), frames.end(), [](const CANMessageFrame &frame) {
		return CANIdentifier(frame.identifier).get_parameter_group_number() == 0xE700 && frame.data[0] == 0x26;
	}));
	time_source.update_for_ms(1);
	client.update_auxiliary_input(0x1234, 5, 6);
	frames = auxiliary_frames(can.vt);
	EXPECT_TRUE(std::any_of(frames.begin(), frames.end(), [](const CANMessageFrame &frame) {
		return CANIdentifier(frame.identifier).get_parameter_group_number() == 0xE700 && frame.data[0] == 0x26 && (frame.data[7] & 0x03) == 0x03;
	}));
}

TEST_F(VirtualTerminalTest, PreferredAssignmentRetriesThreeTimesThenReportsFailure)
{
	AuxiliaryTestCAN can(time_source);
	DerivedTestVTClient client(can.partner, can.ecu);
	client.set_auxiliary_functions_enabled(true);
	client.test_wrapper_set_vt_version(6);
	client.initialize(false);
	client.test_wrapper_set_state(VirtualTerminalClient::StateMachineState::Connected);
	update_auxiliary_client(client);
	std::vector<VirtualTerminalClient::AuxiliaryAssignmentFailureEvent> failures;
	client.get_auxiliary_assignment_failure_event_dispatcher().add_listener([&](const auto &event) { failures.push_back(event); });

	for (int attempt = 0; attempt < 3; ++attempt)
	{
		if (attempt > 0)
		{
			time_source.update_for_ms(1990); // Payload capture advances time by 10 ms.
			update_auxiliary_client(client);
		}
		expect_empty_preferred_assignment(receive_ecu_to_vt_payload(can, time_source));
		EXPECT_TRUE(failures.empty());
	}
	time_source.update_for_ms(2000);
	update_auxiliary_client(client);
	ASSERT_EQ(1U, failures.size());
	EXPECT_EQ(&client, failures.front().parentPointer);
	EXPECT_EQ(VirtualTerminalClient::AuxiliaryAssignmentFailureReason::ResponseTimeout, failures.front().reason);
}

TEST_F(VirtualTerminalTest, PreferredAssignmentRejectionReportsAllDefinedReasons)
{
	using Reason = VirtualTerminalClient::AuxiliaryAssignmentFailureReason;
	const std::vector<std::pair<std::uint8_t, Reason>> cases = {
		{ 0x01, Reason::InvalidAuxiliaryInputUnit },
		{ 0x02, Reason::InvalidFunctionObjectID },
		{ 0x04, Reason::InvalidInputObjectID },
		{ 0x08, Reason::DuplicateFunctionObjectID },
		{ 0x10, Reason::OtherVTError },
		{ 0x1F, Reason::InvalidAuxiliaryInputUnit | Reason::InvalidFunctionObjectID | Reason::InvalidInputObjectID | Reason::DuplicateFunctionObjectID | Reason::OtherVTError },
		{ 0xE0, static_cast<Reason>(0) },
		{ 0xE2, Reason::InvalidFunctionObjectID }
	};
	for (const auto &entry : cases)
	{
		SCOPED_TRACE(static_cast<unsigned int>(entry.first));
		AuxiliaryTestCAN can(time_source);
		DerivedTestVTClient client(can.partner, can.ecu);
		client.set_auxiliary_functions_enabled(true);
		client.test_wrapper_set_vt_version(6);
		client.initialize(false);
		client.test_wrapper_set_state(VirtualTerminalClient::StateMachineState::Connected);
		std::vector<VirtualTerminalClient::AuxiliaryAssignmentFailureEvent> failures;
		client.get_auxiliary_assignment_failure_event_dispatcher().add_listener([&](const auto &event) { failures.push_back(event); });
		update_auxiliary_client(client);
		expect_empty_preferred_assignment(receive_ecu_to_vt_payload(can, time_source));
		auxiliary_response(client, can.partner, entry.first);
		ASSERT_EQ(1U, failures.size());
		EXPECT_EQ(&client, failures.front().parentPointer);
		EXPECT_EQ(Reason::VTRejected | entry.second, failures.front().reason);
		EXPECT_EQ(Reason::VTRejected, failures.front().reason & Reason::VTRejected);
		EXPECT_EQ(entry.second, failures.front().reason & entry.second);
		update_auxiliary_client(client);
		EXPECT_TRUE(auxiliary_frames(can.vt).empty());
		EXPECT_EQ(1U, failures.size());
	}
}

TEST_F(VirtualTerminalTest, PreferredAssignmentIgnoresInvalidAndUnsolicitedResponses)
{
	AuxiliaryTestCAN can(time_source);
	DerivedTestVTClient client(can.partner, can.ecu);
	client.set_auxiliary_functions_enabled(true);
	client.test_wrapper_set_vt_version(6);
	client.initialize(false);
	client.test_wrapper_set_state(VirtualTerminalClient::StateMachineState::Connected);
	std::vector<VirtualTerminalClient::AuxiliaryAssignmentFailureEvent> failures;
	client.get_auxiliary_assignment_failure_event_dispatcher().add_listener([&](const auto &event) { failures.push_back(event); });
	auxiliary_response(client, can.partner, 0x01); // No active transaction.
	update_auxiliary_client(client);
	expect_empty_preferred_assignment(receive_ecu_to_vt_payload(can, time_source));
	auxiliary_response(client, auxiliary_device(99, 0x22), 0x01);
	receive_auxiliary(client, can.partner, { 0x22, 0x01 });
	EXPECT_TRUE(failures.empty());
	// Neither invalid response completed the transaction: a valid rejection must still report failure.
	auxiliary_response(client, can.partner, 0x02);
	ASSERT_EQ(1U, failures.size());
	EXPECT_EQ(VirtualTerminalClient::AuxiliaryAssignmentFailureReason::VTRejected |
	            VirtualTerminalClient::AuxiliaryAssignmentFailureReason::InvalidFunctionObjectID,
	          failures.front().reason);
	auxiliary_response(client, can.partner, 0x01); // Transaction already completed.
	EXPECT_EQ(1U, failures.size());
}

TEST_F(VirtualTerminalTest, InvalidPreferredAssignmentsReportInvalidPreferences)
{
	for (bool invalidLoadedEntry : { true, false })
	{
		SCOPED_TRACE(invalidLoadedEntry ? "invalid loaded entry" : "duplicate function across devices");
		AuxiliaryTestCAN can(time_source);
		AuxiliaryPreferences preferences;
		preferences.byName[651] = { { 0x0201, static_cast<std::uint16_t>(invalidLoadedEntry ? NULL_OBJECT_ID : 0x1234), VirtualTerminalClient::AuxiliaryTypeTwoFunctionType::BooleanMomentary } };
		preferences.byName[652] = { { 0x0201, 0x2345, VirtualTerminalClient::AuxiliaryTypeTwoFunctionType::BooleanMomentary } };
		DerivedTestVTClient client(can.partner, can.ecu);
		client.set_auxiliary_functions_enabled(true);
		client.set_auxiliary_assignment_callbacks(load_auxiliary_preferences, store_auxiliary_preferences, &preferences);
		client.test_wrapper_set_vt_version(6);
		client.initialize(false);
		client.test_wrapper_set_state(VirtualTerminalClient::StateMachineState::Connected);
		update_auxiliary_client(client);
		expect_empty_preferred_assignment(receive_ecu_to_vt_payload(can, time_source));
		auxiliary_response(client, can.partner);
		std::vector<VirtualTerminalClient::AuxiliaryAssignmentFailureEvent> failures;
		client.get_auxiliary_assignment_failure_event_dispatcher().add_listener([&](const auto &event) { failures.push_back(event); });
		auxiliary_maintenance(client, auxiliary_device(651, 0x24), 0x3344);
		if (!invalidLoadedEntry)
		{
			auxiliary_maintenance(client, auxiliary_device(652, 0x25), 0x3344);
		}
		update_auxiliary_client(client);
		ASSERT_EQ(1U, failures.size());
		EXPECT_EQ(&client, failures.front().parentPointer);
		EXPECT_EQ(VirtualTerminalClient::AuxiliaryAssignmentFailureReason::InvalidPreferences, failures.front().reason);
		EXPECT_TRUE(auxiliary_frames(can.vt).empty());
		update_auxiliary_client(client);
		EXPECT_EQ(1U, failures.size());
	}
}

TEST_F(VirtualTerminalTest, AuxiliaryMaintenanceReadinessFollowsPoolStates)
{
	AuxiliaryTestCAN can(time_source);
	DerivedTestVTClient client(can.partner, can.ecu);
	client.set_auxiliary_input_model_identification_code(0x3344);
	client.add_auxiliary_input_object_id(0x1234);
	client.initialize(false);
	const auto checkScheduled = [&](std::uint32_t elapsed_ms, std::uint8_t expectedReady, std::size_t expectedCount = 1) {
		time_source.update_for_ms(elapsed_ms);
		client.update();
		const auto frames = auxiliary_frames(can.vt);
		std::size_t count = 0;
		for (const auto &frame : frames)
		{
			const CANIdentifier identifier(frame.identifier);
			if ((identifier.get_parameter_group_number() == 0xE700) && (frame.data[0] == 0x23))
			{
				++count;
				EXPECT_EQ(0xFF, identifier.get_destination_address());
				EXPECT_EQ(CANIdentifier::CANPriority::Priority3, identifier.get_priority());
				EXPECT_EQ(0x44, frame.data[1]);
				EXPECT_EQ(0x33, frame.data[2]);
				EXPECT_EQ(expectedReady, frame.data[3]);
			}
		}
		EXPECT_EQ(expectedCount, count);
	};
	// Initializing maintenance starts before pool loading and repeats every 100 ms.
	checkScheduled(100, 0);
	checkScheduled(99, 0, 0);
	checkScheduled(1, 0);
	client.test_wrapper_set_state(VirtualTerminalClient::StateMachineState::Connected);
	checkScheduled(100, 1);
	// Ordinary reconnection keeps maintenance running without a >500 ms reconfiguration pause.
	client.test_wrapper_set_state(VirtualTerminalClient::StateMachineState::Disconnected);
	checkScheduled(100, 0);
	client.test_wrapper_set_state(VirtualTerminalClient::StateMachineState::WaitForLoadVersionResponse);
	receive_auxiliary(client, can.partner, { 0xD1, 0xFF, 0xFF, 0xFF, 0xFF, 0, 0xFF, 0xFF });
	ASSERT_TRUE(client.get_is_connected());
	checkScheduled(100, 1);

	const auto check = [&](VirtualTerminalClient::StateMachineState state, std::uint8_t expectedReady) {
		client.test_wrapper_set_state(state);
		ASSERT_TRUE(client.test_wrapper_send_auxiliary_maintenance());
		const auto frames = auxiliary_frames(can.vt);
		const auto maintenance = std::find_if(frames.begin(), frames.end(), [](const CANMessageFrame &frame) {
			return CANIdentifier(frame.identifier).get_parameter_group_number() == 0xE700 && frame.data[0] == 0x23;
		});
		ASSERT_NE(frames.end(), maintenance);
		EXPECT_EQ(expectedReady, maintenance->data[3]);
	};
	check(VirtualTerminalClient::StateMachineState::SendStoreVersion, 1);
	check(VirtualTerminalClient::StateMachineState::WaitForStoreVersionResponse, 1);
	check(VirtualTerminalClient::StateMachineState::Connected, 1);
	check(VirtualTerminalClient::StateMachineState::Failed, 0);
	check(VirtualTerminalClient::StateMachineState::Disconnected, 0);

	client.test_wrapper_set_state(VirtualTerminalClient::StateMachineState::WaitForLoadVersionResponse);
	receive_auxiliary(client, can.partner, { 0xD1, 0xFF, 0xFF, 0xFF, 0xFF, 0, 0xFF, 0xFF });
	EXPECT_TRUE(client.get_is_connected());
	ASSERT_TRUE(client.test_wrapper_send_auxiliary_maintenance());
	const auto frames = auxiliary_frames(can.vt);
	const auto maintenance = std::find_if(frames.rbegin(), frames.rend(), [](const CANMessageFrame &frame) {
		return CANIdentifier(frame.identifier).get_parameter_group_number() == 0xE700 && frame.data[0] == 0x23;
	});
	ASSERT_NE(frames.rend(), maintenance);
	EXPECT_EQ(1, maintenance->data[3]);

	client.test_wrapper_set_state(VirtualTerminalClient::StateMachineState::WaitForLoadVersionResponse);
	receive_auxiliary(client, can.partner, { 0xD1, 0xFF, 0xFF, 0xFF, 0xFF, 1, 0xFF, 0xFF });
	ASSERT_TRUE(client.test_wrapper_send_auxiliary_maintenance());
	const auto failedLoadFrames = auxiliary_frames(can.vt);
	const auto failedLoadMaintenance = std::find_if(failedLoadFrames.begin(), failedLoadFrames.end(), [](const CANMessageFrame &frame) {
		return CANIdentifier(frame.identifier).get_parameter_group_number() == 0xE700 && frame.data[0] == 0x23;
	});
	ASSERT_NE(failedLoadFrames.end(), failedLoadMaintenance);
	EXPECT_EQ(0, failedLoadMaintenance->data[3]);
}

TEST_F(VirtualTerminalTest, AuxiliaryMaintenanceIsSentOnAFixedGrid)
{
	AuxiliaryTestCAN can(time_source);
	DerivedTestVTClient client(can.partner, can.ecu);
	client.set_auxiliary_input_model_identification_code(0x3344);
	client.add_auxiliary_input_object_id(0x1234);
	client.initialize(false);
	// Runs update() after the given delay and tells whether it sent an Auxiliary Input Type 2 Maintenance message
	const auto maintenance_sent_after_ms = [&](std::uint32_t delay_ms) {
		time_source.update_for_ms(delay_ms);
		client.update();
		const auto frames = auxiliary_frames(can.vt);
		return std::any_of(frames.begin(), frames.end(), [](const CANMessageFrame &frame) {
			return (CANIdentifier(frame.identifier).get_parameter_group_number() == 0xE700) && (frame.data[0] == 0x23);
		});
	};

	// After a long pause, the grid starts at this message (time S)
	EXPECT_TRUE(maintenance_sent_after_ms(1000));
	// update() runs 10 ms late, which must not move the grid: S + 100 ms
	EXPECT_TRUE(maintenance_sent_after_ms(110));
	// Not yet due at S + 190 ms
	EXPECT_FALSE(maintenance_sent_after_ms(80));
	// Still due at S + 200 ms, not 100 ms after the late message
	EXPECT_TRUE(maintenance_sent_after_ms(10));
}

TEST_F(VirtualTerminalTest, EmptyPreferredAssignmentWaitsForCorrectVTResponse)
{
	AuxiliaryTestCAN can(time_source);
	AuxiliaryPreferences preferences;
	DerivedTestVTClient client(can.partner, can.ecu);
	client.set_auxiliary_functions_enabled(true);
	client.set_auxiliary_assignment_callbacks(load_auxiliary_preferences, store_auxiliary_preferences, &preferences);
	client.test_wrapper_set_vt_version(6);
	client.initialize(false);
	client.test_wrapper_set_state(VirtualTerminalClient::StateMachineState::Connected);
	std::vector<VirtualTerminalClient::AuxiliaryAssignmentFailureEvent> failures;
	client.get_auxiliary_assignment_failure_event_dispatcher().add_listener([&](const auto &event) { failures.push_back(event); });
	auxiliary_maintenance(client, auxiliary_device(600, 0x20), 0x3344, 0);
	update_auxiliary_client(client);
	EXPECT_EQ(1U, preferences.loadCalls);
	expect_empty_preferred_assignment(receive_ecu_to_vt_payload(can, time_source));
	auxiliary_response(client, auxiliary_device(99, 0x22));
	update_auxiliary_client(client);
	EXPECT_TRUE(auxiliary_frames(can.vt).empty());
	auxiliary_response(client, can.partner);
	update_auxiliary_client(client);
	EXPECT_TRUE(auxiliary_frames(can.vt).empty());
	EXPECT_TRUE(failures.empty());
}

TEST_F(VirtualTerminalTest, InitializingPreferredDevicesWaitAndStaleDevicesDoNotTriggerSync)
{
	AuxiliaryTestCAN can(time_source);
	AuxiliaryPreferences preferences;
	preferences.byName[601] = { { 0x0101, 0x1234, VirtualTerminalClient::AuxiliaryTypeTwoFunctionType::BooleanMomentary } };
	DerivedTestVTClient client(can.partner, can.ecu);
	client.set_auxiliary_functions_enabled(true);
	client.set_auxiliary_assignment_callbacks(load_auxiliary_preferences, store_auxiliary_preferences, &preferences);
	client.test_wrapper_set_vt_version(6);
	client.initialize(false);
	client.test_wrapper_set_state(VirtualTerminalClient::StateMachineState::Connected);
	const auto initializing = auxiliary_device(601, 0x21);
	auxiliary_maintenance(client, initializing, 0x3344, 0);
	update_auxiliary_client(client);
	EXPECT_EQ(1U, preferences.loadCalls);
	EXPECT_TRUE(auxiliary_frames(can.vt).empty());
	auxiliary_maintenance(client, initializing, 0x3344, 1);
	update_auxiliary_client(client);
	const auto readyFrames = auxiliary_frames(can.vt);
	EXPECT_TRUE(std::any_of(readyFrames.begin(), readyFrames.end(), [](const CANMessageFrame &frame) {
		return CANIdentifier(frame.identifier).get_parameter_group_number() == 0xEC00;
	}));
	auxiliary_response(client, can.partner);
	update_auxiliary_client(client);
	auxiliary_frames(can.vt);

	// A stale initializing device with no pending J.7.7 trigger does not cause an empty command.
	const auto stale = auxiliary_device(602, 0x22);
	preferences.byName[602] = { { 0x0102, 0x2345, VirtualTerminalClient::AuxiliaryTypeTwoFunctionType::BooleanMomentary } };
	auxiliary_maintenance(client, stale, 0x4455, 0);
	update_auxiliary_client(client);
	EXPECT_EQ(2U, preferences.loadCalls);
	time_source.update_for_ms(301);
	auxiliary_maintenance(client, initializing, 0x3344, 1);
	update_auxiliary_client(client);
	EXPECT_TRUE(auxiliary_frames(can.vt).empty());
}

TEST_F(VirtualTerminalTest, StaleInitializingDeviceReleasesPendingInitialSync)
{
	AuxiliaryTestCAN can(time_source);
	AuxiliaryPreferences preferences;
	preferences.byName[603] = { { 0x0103, 0x3456, VirtualTerminalClient::AuxiliaryTypeTwoFunctionType::BooleanMomentary } };
	DerivedTestVTClient client(can.partner, can.ecu);
	client.set_auxiliary_functions_enabled(true);
	client.set_auxiliary_assignment_callbacks(load_auxiliary_preferences, store_auxiliary_preferences, &preferences);
	client.test_wrapper_set_vt_version(6);
	client.initialize(false);
	client.test_wrapper_set_state(VirtualTerminalClient::StateMachineState::Connected);
	auxiliary_maintenance(client, auxiliary_device(603, 0x23), 0x5566, 0);
	update_auxiliary_client(client);
	EXPECT_EQ(1U, preferences.loadCalls);
	EXPECT_TRUE(auxiliary_frames(can.vt).empty());
	time_source.update_for_ms(301);
	update_auxiliary_client(client);
	expect_empty_preferred_assignment(receive_ecu_to_vt_payload(can, time_source));
}

TEST_F(VirtualTerminalTest, ObsoletePreferredSnapshotCompletesOnACKOrTimeout)
{
	const auto run = [&](bool acknowledge) {
		SCOPED_TRACE(acknowledge ? "ACK" : "timeout");
		AuxiliaryTestCAN can(time_source);
		AuxiliaryPreferences preferences;
		preferences.byName[651] = { { 0x0201, 0x1234, VirtualTerminalClient::AuxiliaryTypeTwoFunctionType::BooleanMomentary } };
		DerivedTestVTClient client(can.partner, can.ecu);
		client.set_auxiliary_functions_enabled(true);
		client.set_auxiliary_assignment_callbacks(load_auxiliary_preferences, store_auxiliary_preferences, &preferences);
		client.test_wrapper_set_vt_version(6);
		client.initialize(false);
		client.test_wrapper_set_state(VirtualTerminalClient::StateMachineState::Connected);
		std::vector<VirtualTerminalClient::AuxiliaryAssignmentFailureEvent> failures;
		client.get_auxiliary_assignment_failure_event_dispatcher().add_listener([&](const auto &event) { failures.push_back(event); });
		update_auxiliary_client(client);
		expect_empty_preferred_assignment(receive_ecu_to_vt_payload(can, time_source));
		auxiliary_response(client, can.partner);
		update_auxiliary_client(client);
		auxiliary_frames(can.vt);

		const auto device = auxiliary_device(651, 0x24);
		auxiliary_maintenance(client, device, 0x3344);
		update_auxiliary_client(client);
		const auto transactionFrames = auxiliary_frames(can.vt);
		ASSERT_TRUE(std::any_of(transactionFrames.begin(), transactionFrames.end(), [](const CANMessageFrame &frame) {
			return CANIdentifier(frame.identifier).get_parameter_group_number() == 0xEC00;
		}));
		time_source.update_for_ms(301);
		update_auxiliary_client(client);
		EXPECT_TRUE(auxiliary_frames(can.vt).empty());

		if (acknowledge)
		{
			auxiliary_response(client, can.partner);
			update_auxiliary_client(client);
		}
		else
		{
			time_source.update_for_ms(1699);
			update_auxiliary_client(client);
		}
		const auto replacementFrames = auxiliary_frames(can.vt);
		EXPECT_FALSE(std::any_of(replacementFrames.begin(), replacementFrames.end(), [](const CANMessageFrame &frame) {
			return CANIdentifier(frame.identifier).get_parameter_group_number() == 0xEC00;
		}));
		if (acknowledge)
		{
			EXPECT_TRUE(failures.empty());
			const auto replacement = std::find_if(replacementFrames.begin(), replacementFrames.end(), [](const CANMessageFrame &frame) {
				return CANIdentifier(frame.identifier).get_parameter_group_number() == 0xE700 && frame.data[0] == 0x22;
			});
			ASSERT_NE(replacementFrames.end(), replacement);
			expect_empty_preferred_assignment({ replacement->data, replacement->data + replacement->dataLength });
		}
		else
		{
			ASSERT_EQ(1U, failures.size());
			EXPECT_EQ(&client, failures.front().parentPointer);
			EXPECT_EQ(VirtualTerminalClient::AuxiliaryAssignmentFailureReason::ObsoleteAssignment, failures.front().reason);
			EXPECT_TRUE(std::any_of(replacementFrames.begin(), replacementFrames.end(), [](const CANMessageFrame &frame) {
				return CANIdentifier(frame.identifier).get_parameter_group_number() == 0xE700 && frame.data[0] == 0x22;
			}));
		}
	};
	run(true);
	run(false);
}

TEST_F(VirtualTerminalTest, PersistentAssignmentWaitsForOutstandingPreferenceLoad)
{
	AuxiliaryTestCAN can(time_source);
	AuxiliaryPreferences preferences;
	preferences.byName[701] = { { 0x0101, 0x1111, VirtualTerminalClient::AuxiliaryTypeTwoFunctionType::BooleanMomentary } };
	DerivedTestVTClient client(can.partner, can.ecu);
	client.set_auxiliary_functions_enabled(true);
	client.set_auxiliary_assignment_callbacks(load_auxiliary_preferences, store_auxiliary_preferences, &preferences);
	client.test_wrapper_set_vt_version(6);
	client.initialize(false);
	client.test_wrapper_set_state(VirtualTerminalClient::StateMachineState::Connected);
	update_auxiliary_client(client);
	expect_empty_preferred_assignment(receive_ecu_to_vt_payload(can, time_source));

	const auto device = auxiliary_device(701, 0x25);
	auxiliary_maintenance(client, device, 0x3344, 1);
	auxiliary_assignment(client, can.partner, 701, 0x0102, 0x2222, 0x04);
	update_auxiliary_client(client);
	EXPECT_EQ(0U, preferences.loadCalls);
	ASSERT_EQ(1U, preferences.byName[701].size());
	EXPECT_EQ(0x0101, preferences.byName[701][0].functionObjectID);
	expect_assignment_response(can, 0x0102, 1);
	time_source.update_for_ms(1990);
	auxiliary_maintenance(client, device, 0x3344, 1);
	update_auxiliary_client(client);
	EXPECT_EQ(0U, preferences.loadCalls);
	const auto retryFrames = auxiliary_frames(can.vt);
	EXPECT_TRUE(std::any_of(retryFrames.begin(), retryFrames.end(), [](const CANMessageFrame &frame) {
		return CANIdentifier(frame.identifier).get_parameter_group_number() == 0xE700 && frame.data[0] == 0x22;
	}));

	auxiliary_response(client, can.partner);
	update_auxiliary_client(client);
	EXPECT_EQ(1U, preferences.loadCalls);
	auxiliary_frames(can.vt);
	auxiliary_assignment(client, can.partner, 701, 0x0102, 0x2222, 0x04);
	update_auxiliary_client(client);
	ASSERT_EQ(2U, preferences.byName[701].size());
	EXPECT_EQ(0x0101, preferences.byName[701][0].functionObjectID);
	EXPECT_EQ(0x0102, preferences.byName[701][1].functionObjectID);
	expect_assignment_response(can, 0x0102, 0);
}

TEST_F(VirtualTerminalTest, PaddedAndUnpaddedAssignmentsAreAcknowledgedStoredAndRemoved)
{
	for (const std::size_t length : { 14, 16 })
	{
		SCOPED_TRACE(length);
		AuxiliaryTestCAN can(time_source);
		AuxiliaryPreferences preferences;
		DerivedTestVTClient client(can.partner, can.ecu);
		client.set_auxiliary_functions_enabled(true);
		client.set_auxiliary_assignment_callbacks(load_auxiliary_preferences, store_auxiliary_preferences, &preferences);
		client.test_wrapper_set_vt_version(6);
		const auto device = auxiliary_device(501, 0x21);
		auxiliary_maintenance(client, device, 0x3344);
		auxiliary_assignment(client, can.partner, 501, 0x0101, 0x1234, 0x04, length);
		update_auxiliary_client(client);
		expect_assignment_response(can, 0x0101, 0);
		ASSERT_EQ(1U, preferences.byName[501].size());
		EXPECT_EQ(0x0101, preferences.byName[501][0].functionObjectID);
		EXPECT_EQ(0x1234, preferences.byName[501][0].inputObjectID);

		std::vector<std::uint16_t> events;
		client.get_auxiliary_function_event_dispatcher().add_listener([&](const auto &event) { events.push_back(event.function.functionObjectID); });
		auxiliary_status(client, device, 0x1234);
		EXPECT_EQ((std::vector<std::uint16_t>{ 0x0101 }), events);

		auxiliary_assignment(client, can.partner, 0xFFFFFFFFFFFFFFFFULL, 0x0101, NULL_OBJECT_ID, 0x1F, length);
		update_auxiliary_client(client);
		expect_assignment_response(can, 0x0101, 0);
		EXPECT_TRUE(preferences.byName[501].empty());
		events.clear();
		auxiliary_status(client, device, 0x1234);
		EXPECT_TRUE(events.empty());
	}
}

TEST_F(VirtualTerminalTest, AuxiliaryStatusUsesSourceNameAndDispatchesEveryMatchingFunction)
{
	AuxiliaryTestCAN can(time_source);
	DerivedTestVTClient client(can.partner, can.ecu);
	client.set_auxiliary_functions_enabled(true);
	client.test_wrapper_set_vt_version(6);
	const auto a = auxiliary_device(301, 0x21), b = auxiliary_device(302, 0x22);
	auxiliary_maintenance(client, a, 0x3344);
	auxiliary_maintenance(client, b, 0x3344);
	auxiliary_assignment(client, can.partner, 301, 0x0101, 0x1234);
	auxiliary_assignment(client, can.partner, 301, 0x0102, 0x1234);
	auxiliary_assignment(client, can.partner, 302, 0x0201, 0x1234);

	std::vector<std::uint16_t> events;
	client.get_auxiliary_function_event_dispatcher().add_listener([&](const auto &event) {
		events.push_back(event.function.functionObjectID);
		EXPECT_EQ(0x56, event.value1);
		EXPECT_EQ(0x78, event.value2);
	});
	auxiliary_status(client, a, 0x1234);
	std::sort(events.begin(), events.end());
	EXPECT_EQ((std::vector<std::uint16_t>{ 0x0101, 0x0102 }), events);
	events.clear();
	auxiliary_status(client, b, 0x1234);
	EXPECT_EQ((std::vector<std::uint16_t>{ 0x0201 }), events);
}

TEST_F(VirtualTerminalTest, LostInputExpiresActiveAssignmentButPreservesItsPreference)
{
	AuxiliaryTestCAN can(time_source);
	AuxiliaryPreferences preferences;
	DerivedTestVTClient client(can.partner, can.ecu);
	client.set_auxiliary_functions_enabled(true);
	client.set_auxiliary_assignment_callbacks(load_auxiliary_preferences, store_auxiliary_preferences, &preferences);
	client.test_wrapper_set_vt_version(6);
	const auto device = auxiliary_device(501, 0x21);
	auxiliary_maintenance(client, device, 0x3344);
	auxiliary_assignment(client, can.partner, 501, 0x0101, 0x1234, 0x04);
	update_auxiliary_client(client);
	ASSERT_EQ(1U, preferences.byName[501].size());
	EXPECT_EQ(0x1234, preferences.byName[501][0].inputObjectID);

	std::vector<std::uint16_t> events;
	client.get_auxiliary_function_event_dispatcher().add_listener([&](const auto &event) { events.push_back(event.function.functionObjectID); });
	auxiliary_status(client, device, 0x1234);
	EXPECT_EQ((std::vector<std::uint16_t>{ 0x0101 }), events);
	time_source.update_for_ms(300);
	update_auxiliary_client(client);
	events.clear();
	auxiliary_status(client, device, 0x1234);
	EXPECT_TRUE(events.empty());
	ASSERT_EQ(1U, preferences.byName[501].size());
	EXPECT_EQ(0x1234, preferences.byName[501][0].inputObjectID);
}

TEST_F(VirtualTerminalTest, VTStatusMessage)
{
	NAME clientNAME(0);
	auto internalECU = CANNetworkManager::CANNetwork.create_internal_control_function(clientNAME, 0, 0x26);

	std::vector<isobus::NAMEFilter> vtNameFilters;
	const isobus::NAMEFilter testFilter(isobus::NAME::NAMEParameters::FunctionCode, static_cast<std::uint8_t>(isobus::NAME::Function::VirtualTerminal));
	vtNameFilters.push_back(testFilter);

	auto vtPartner = CANNetworkManager::CANNetwork.create_partnered_control_function(0, vtNameFilters);

	DerivedTestVTClient clientUnderTest(vtPartner, internalECU);

	EXPECT_EQ(NULL_OBJECT_ID, clientUnderTest.get_visible_data_mask());
	EXPECT_EQ(NULL_OBJECT_ID, clientUnderTest.get_visible_soft_key_mask());

	CANIdentifier identifier(CANIdentifier::Type::Extended, static_cast<std::uint32_t>(CANLibParameterGroupNumber::VirtualTerminalToECU), CANIdentifier::CANPriority::PriorityDefault6, 0, 0);
	CANMessage testMessage(CANMessage::Type::Receive,
	                       identifier,
	                       {
	                         0xFE, // VT Status message function code
	                         0x26, // Working set master address
	                         1234 & 0xFF, // Data mask active
	                         1234 >> 8, // Data mask active
	                         4567 & 0xFF, // Soft key mask active
	                         4567 >> 8, // Soft key mask active
	                         0xFF, // Busy codes
	                         1, // VT Function code that is being executed
	                       },
	                       vtPartner,
	                       internalECU,
	                       0);

	clientUnderTest.test_wrapper_process_rx_message(testMessage, &clientUnderTest);

	EXPECT_EQ(1234, clientUnderTest.get_visible_data_mask());
	EXPECT_EQ(4567, clientUnderTest.get_visible_soft_key_mask());
	EXPECT_EQ(0xFE, clientUnderTest.get_active_working_set_master_address()); // Expect null address since not in the connected state

	// Test the master address is correct when in the connected state
	clientUnderTest.test_wrapper_set_state(VirtualTerminalClient::StateMachineState::Connected);
	EXPECT_EQ(0x26, clientUnderTest.get_active_working_set_master_address());

	CANNetworkManager::CANNetwork.deactivate_control_function(vtPartner);
	CANNetworkManager::CANNetwork.deactivate_control_function(internalECU);
}

TEST_F(VirtualTerminalTest, VTChangeStringValueMessageLengthIsBoundsChecked)
{
	NAME clientNAME(0);
	auto internalECU = CANNetworkManager::CANNetwork.create_internal_control_function(clientNAME, 0, 0x26);

	std::vector<isobus::NAMEFilter> vtNameFilters;
	const isobus::NAMEFilter testFilter(isobus::NAME::NAMEParameters::FunctionCode, static_cast<std::uint8_t>(isobus::NAME::Function::VirtualTerminal));
	vtNameFilters.push_back(testFilter);

	auto vtPartner = CANNetworkManager::CANNetwork.create_partnered_control_function(0, vtNameFilters);

	DerivedTestVTClient clientUnderTest(vtPartner, internalECU);

	std::vector<std::string> receivedStrings;
	clientUnderTest.get_vt_change_string_value_event_dispatcher().add_listener([&receivedStrings](const VirtualTerminalClient::VTChangeStringValueEvent &event) {
		receivedStrings.push_back(event.value);
	});

	CANIdentifier identifier(CANIdentifier::Type::Extended, static_cast<std::uint32_t>(CANLibParameterGroupNumber::VirtualTerminalToECU), CANIdentifier::CANPriority::PriorityDefault6, 0, 0);

	CANMessage validMessage(CANMessage::Type::Receive,
	                        identifier,
	                        { 0x08, 0xD2, 0x04, 4, 'T', 'e', 's', 't' },
	                        vtPartner,
	                        nullptr,
	                        0);
	clientUnderTest.test_wrapper_process_rx_message(validMessage, &clientUnderTest);
	ASSERT_EQ(1, receivedStrings.size());
	EXPECT_EQ("Test", receivedStrings.back());

	CANMessage overlongMessage(CANMessage::Type::Receive,
	                           identifier,
	                           { 0x08, 0xD2, 0x04, 200, 'T', 'e', 's', 't' },
	                           vtPartner,
	                           nullptr,
	                           0);
	clientUnderTest.test_wrapper_process_rx_message(overlongMessage, &clientUnderTest);
	EXPECT_EQ(1, receivedStrings.size());

	CANNetworkManager::CANNetwork.deactivate_control_function(vtPartner);
	CANNetworkManager::CANNetwork.deactivate_control_function(internalECU);
}

static std::vector<std::uint8_t> answer_to_hide_show(AuxiliaryTestCAN &can, DerivedTestVTClient &client, const std::vector<std::uint8_t> &message)
{
	auxiliary_frames(can.vt); // Drop earlier frames
	receive_auxiliary(client, can.partner, message);
	for (const auto &frame : auxiliary_frames(can.vt))
	{
		if ((CANIdentifier(frame.identifier).get_parameter_group_number() == 0xE700) && (frame.data[0] == 0x09))
		{
			return { frame.data, frame.data + frame.dataLength };
		}
	}
	return {};
}

TEST_F(VirtualTerminalTest, UserLayoutHideShowIsAcceptedByDefault)
{
	AuxiliaryTestCAN can(time_source);
	DerivedTestVTClient client(can.partner, can.ecu);
	client.test_wrapper_set_vt_version(5);

	const std::vector<std::uint8_t> shown{ 0x09, 0xE8, 0x03, 0x01, 0xD0, 0x07, 0x01, 0xFF };
	EXPECT_EQ(shown, answer_to_hide_show(can, client, shown));
}

TEST_F(VirtualTerminalTest, UserLayoutHideShowAnswersHiddenForMasksNotUpdatedWhileInactive)
{
	AuxiliaryTestCAN can(time_source);
	DerivedTestVTClient client(can.partner, can.ecu);
	client.test_wrapper_set_vt_version(6);

	std::vector<bool> reportedHidden;
	client.get_vt_user_layout_hide_show_event_dispatcher().add_listener([&reportedHidden](const VirtualTerminalClient::VTUserLayoutHideShowEvent &event) {
		reportedHidden.push_back(event.isHidden);
	});

	// Data Mask 1000 and Soft Key Mask 2000, both shown, TAN 3
	const std::vector<std::uint8_t> shown{ 0x09, 0xE8, 0x03, 0x01, 0xD0, 0x07, 0x01, 0x3F };

	client.set_mask_updated_while_inactive(1000, false);
	EXPECT_EQ(std::vector<std::uint8_t>({ 0x09, 0xE8, 0x03, 0x00, 0xD0, 0x07, 0x01, 0x3F }), answer_to_hide_show(can, client, shown));

	client.set_mask_updated_while_inactive(2000, false);
	EXPECT_EQ(std::vector<std::uint8_t>({ 0x09, 0xE8, 0x03, 0x00, 0xD0, 0x07, 0x00, 0x3F }), answer_to_hide_show(can, client, shown));

	// The application still gets the state the VT reported
	EXPECT_EQ(std::vector<bool>({ false, false, false, false }), reportedHidden);

	// A hidden mask stays hidden
	const std::vector<std::uint8_t> hidden{ 0x09, 0xE8, 0x03, 0x00, 0xFF, 0xFF, 0x00, 0x4F };
	EXPECT_EQ(hidden, answer_to_hide_show(can, client, hidden));

	client.set_mask_updated_while_inactive(1000, true);
	client.set_mask_updated_while_inactive(2000, true);
	EXPECT_EQ(shown, answer_to_hide_show(can, client, shown));
}

TEST_F(VirtualTerminalTest, VTESCMessageIsReportedForEveryErrorBit)
{
	NAME clientNAME(0);
	auto internalECU = CANNetworkManager::CANNetwork.create_internal_control_function(clientNAME, 0, 0x26);

	std::vector<isobus::NAMEFilter> vtNameFilters;
	const isobus::NAMEFilter testFilter(isobus::NAME::NAMEParameters::FunctionCode, static_cast<std::uint8_t>(isobus::NAME::Function::VirtualTerminal));
	vtNameFilters.push_back(testFilter);

	auto vtPartner = CANNetworkManager::CANNetwork.create_partnered_control_function(0, vtNameFilters);

	DerivedTestVTClient clientUnderTest(vtPartner, internalECU);

	std::vector<VirtualTerminalClient::ESCMessageErrorCode> errorCodes;
	clientUnderTest.get_vt_esc_message_event_dispatcher().add_listener([&errorCodes](const VirtualTerminalClient::VTESCMessageEvent &event) {
		errorCodes.push_back(event.errorCode);
	});

	CANIdentifier identifier(CANIdentifier::Type::Extended, static_cast<std::uint32_t>(CANLibParameterGroupNumber::VirtualTerminalToECU), CANIdentifier::CANPriority::PriorityDefault6, 0, 0);

	for (std::uint8_t errorBits : std::vector<std::uint8_t>{ 0x00, 0x01, 0x10, 0x11 })
	{
		CANMessage escMessage(CANMessage::Type::Receive,
		                      identifier,
		                      { 0x04, 0xFF, 0xFF, errorBits, 0xFF, 0xFF, 0xFF, 0xFF },
		                      vtPartner,
		                      nullptr,
		                      0);
		clientUnderTest.test_wrapper_process_rx_message(escMessage, &clientUnderTest);
	}

	ASSERT_EQ(4, errorCodes.size());
	EXPECT_EQ(VirtualTerminalClient::ESCMessageErrorCode::NoError, errorCodes[0]);
	EXPECT_EQ(VirtualTerminalClient::ESCMessageErrorCode::NoInputFieldOpen, errorCodes[1]);
	EXPECT_EQ(VirtualTerminalClient::ESCMessageErrorCode::OtherError, errorCodes[2]);
	EXPECT_EQ(VirtualTerminalClient::ESCMessageErrorCode::OtherError, errorCodes[3]);

	CANNetworkManager::CANNetwork.deactivate_control_function(vtPartner);
	CANNetworkManager::CANNetwork.deactivate_control_function(internalECU);
}

TEST_F(VirtualTerminalTest, SendChangeStringValueRejectsStringOver65535Characters)
{
	DerivedTestVTClient clientUnderTest(nullptr, nullptr);

	EXPECT_FALSE(clientUnderTest.send_change_string_value(1234, std::string(65536, 'a')));
	EXPECT_FALSE(clientUnderTest.send_change_string_value(1234, 4, nullptr));
}

TEST_F(VirtualTerminalTest, SendDrawPolygonWritesEveryPoint)
{
	DerivedTestVTClient clientUnderTest(nullptr, nullptr);
	const std::int16_t xOffsets[] = { 10, -20, 300 };
	const std::int16_t yOffsets[] = { -1, 2, 0 };

	ASSERT_TRUE(clientUnderTest.send_draw_polygon(1234, 3, xOffsets, yOffsets));
	const std::vector<std::uint8_t> expected = {
		static_cast<std::uint8_t>(VirtualTerminalClient::Function::GraphicsContextCommand),
		0xD2,
		0x04,
		static_cast<std::uint8_t>(VirtualTerminalBase::GraphicsContextSubCommandID::DrawPolygon),
		3,
		// 10, -1
		0x0A,
		0x00,
		0xFF,
		0xFF,
		// -20, 2
		0xEC,
		0xFF,
		0x02,
		0x00,
		// 300, 0
		0x2C,
		0x01,
		0x00,
		0x00
	};
	EXPECT_EQ(expected, clientUnderTest.test_wrapper_take_queued_command());
}

TEST_F(VirtualTerminalTest, QueuedGraphicsContextCommandsAreAllKeptInOrder)
{
	DerivedTestVTClient clientUnderTest(nullptr, nullptr);

	ASSERT_TRUE(clientUnderTest.send_set_graphics_cursor(1234, 0, 0));
	ASSERT_TRUE(clientUnderTest.send_draw_line(1234, 10, 0));
	ASSERT_TRUE(clientUnderTest.send_set_graphics_cursor(1234, 0, 5));
	ASSERT_TRUE(clientUnderTest.send_draw_line(1234, 10, 0));

	ASSERT_EQ(4u, clientUnderTest.commandQueue.size());
	EXPECT_EQ(0, clientUnderTest.commandQueue[0].data[6]);
	EXPECT_EQ(static_cast<std::uint8_t>(VirtualTerminalBase::GraphicsContextSubCommandID::DrawLine), clientUnderTest.commandQueue[1].data[3]);
	EXPECT_EQ(5, clientUnderTest.commandQueue[2].data[6]);
	EXPECT_EQ(static_cast<std::uint8_t>(VirtualTerminalBase::GraphicsContextSubCommandID::DrawLine), clientUnderTest.commandQueue[3].data[3]);
}

TEST_F(VirtualTerminalTest, SendExecuteMacroSendsAOneByteId)
{
	DerivedTestVTClient clientUnderTest(nullptr, nullptr);

	ASSERT_TRUE(clientUnderTest.send_execute_macro(5));
	const std::vector<std::uint8_t> expected = { static_cast<std::uint8_t>(VirtualTerminalClient::Function::ExecuteMacroCommand), 5, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF };
	EXPECT_EQ(expected, clientUnderTest.test_wrapper_take_queued_command());

	EXPECT_FALSE(clientUnderTest.send_execute_macro(300));
	EXPECT_TRUE(clientUnderTest.test_wrapper_take_queued_command().empty());
}

class CapturingLogger : public CANStackLogger
{
public:
	void sink_CAN_stack_log(CANStackLogger::LoggingLevel, const std::string &text) override
	{
		logs.push_back(text);
	}

	std::vector<std::string> logs;
};

TEST_F(VirtualTerminalTest, ChangeStringValueErrorResponseIsLogged)
{
	NAME clientNAME(0);
	auto internalECU = CANNetworkManager::CANNetwork.create_internal_control_function(clientNAME, 0, 0x26);

	std::vector<isobus::NAMEFilter> vtNameFilters;
	const isobus::NAMEFilter testFilter(isobus::NAME::NAMEParameters::FunctionCode, static_cast<std::uint8_t>(isobus::NAME::Function::VirtualTerminal));
	vtNameFilters.push_back(testFilter);

	auto vtPartner = CANNetworkManager::CANNetwork.create_partnered_control_function(0, vtNameFilters);

	DerivedTestVTClient clientUnderTest(vtPartner, internalECU);
	CapturingLogger logger;
	CANStackLogger::set_can_stack_logger_sink(&logger);

	CANIdentifier identifier(CANIdentifier::Type::Extended, static_cast<std::uint32_t>(CANLibParameterGroupNumber::VirtualTerminalToECU), CANIdentifier::CANPriority::PriorityDefault6, 0, 0);
	const std::string expectedLog = "[VT]: The VT rejected Change String Value for object 1234, error code 4 (string too long)";

	CANMessage acceptedResponse(CANMessage::Type::Receive, identifier, { 0xB3, 0xFF, 0xFF, 0xD2, 0x04, 0x00, 0xFF, 0xFF }, vtPartner, internalECU, 0);
	clientUnderTest.test_wrapper_process_rx_message(acceptedResponse, &clientUnderTest);
	EXPECT_EQ(logger.logs.end(), std::find(logger.logs.begin(), logger.logs.end(), expectedLog));

	CANMessage rejectedResponse(CANMessage::Type::Receive, identifier, { 0xB3, 0xFF, 0xFF, 0xD2, 0x04, 0x04, 0xFF, 0xFF }, vtPartner, internalECU, 0);
	clientUnderTest.test_wrapper_process_rx_message(rejectedResponse, &clientUnderTest);
	EXPECT_NE(logger.logs.end(), std::find(logger.logs.begin(), logger.logs.end(), expectedLog));

	CANStackLogger::set_can_stack_logger_sink(nullptr);
	CANNetworkManager::CANNetwork.deactivate_control_function(vtPartner);
	CANNetworkManager::CANNetwork.deactivate_control_function(internalECU);
}

TEST_F(VirtualTerminalTest, FullPoolAutoscalingWithVector)
{
	NAME clientNAME(0);
	clientNAME.set_arbitrary_address_capable(true);
	clientNAME.set_industry_group(1);
	clientNAME.set_device_class(0);
	clientNAME.set_function_code(static_cast<std::uint8_t>(isobus::NAME::Function::OilSystemMonitor));
	clientNAME.set_identity_number(1);
	clientNAME.set_ecu_instance(1);
	clientNAME.set_function_instance(0);
	clientNAME.set_device_class_instance(0);
	clientNAME.set_manufacturer_code(69);

	auto internalECU = CANNetworkManager::CANNetwork.create_internal_control_function(clientNAME, 0, 0x26);

	std::vector<isobus::NAMEFilter> vtNameFilters;
	const isobus::NAMEFilter testFilter(isobus::NAME::NAMEParameters::FunctionCode, static_cast<std::uint8_t>(isobus::NAME::Function::VirtualTerminal));
	vtNameFilters.push_back(testFilter);

	auto vtPartner = CANNetworkManager::CANNetwork.create_partnered_control_function(0, vtNameFilters);

	DerivedTestVTClient clientUnderTest(vtPartner, internalECU);

	// Actual tests start here
	std::vector<std::uint8_t> testPool = test_helpers::read_vt3_test_pool();

	EXPECT_NE(0, testPool.size());

	clientUnderTest.set_object_pool(0, &testPool);

	EXPECT_EQ(false, clientUnderTest.test_wrapper_get_any_pool_needs_scaling());

	// Test invalid soft key width
	clientUnderTest.set_object_pool_scaling(0, 64, 0);

	EXPECT_EQ(false, clientUnderTest.test_wrapper_get_any_pool_needs_scaling());

	clientUnderTest.set_object_pool_scaling(0, 240, 240);

	// Check functionality of get_any_pool_needs_scaling
	EXPECT_EQ(true, clientUnderTest.test_wrapper_get_any_pool_needs_scaling());

	// Full scaling test using the example pool
	EXPECT_EQ(true, clientUnderTest.test_wrapper_scale_object_pools());

	CANNetworkManager::CANNetwork.deactivate_control_function(vtPartner);
	CANNetworkManager::CANNetwork.deactivate_control_function(internalECU);
}

TEST_F(VirtualTerminalTest, FullPoolAutoscalingWithDataChunkCallbacks)
{
	NAME clientNAME(0);
	clientNAME.set_arbitrary_address_capable(true);
	clientNAME.set_industry_group(1);
	clientNAME.set_device_class(0);
	clientNAME.set_function_code(static_cast<std::uint8_t>(isobus::NAME::Function::OilSystemMonitor));
	clientNAME.set_identity_number(1);
	clientNAME.set_ecu_instance(1);
	clientNAME.set_function_instance(0);
	clientNAME.set_device_class_instance(0);
	clientNAME.set_manufacturer_code(69);

	auto internalECU = CANNetworkManager::CANNetwork.create_internal_control_function(clientNAME, 0, 0x26);

	std::vector<isobus::NAMEFilter> vtNameFilters;
	const isobus::NAMEFilter testFilter(isobus::NAME::NAMEParameters::FunctionCode, static_cast<std::uint8_t>(isobus::NAME::Function::VirtualTerminal));
	vtNameFilters.push_back(testFilter);

	auto vtPartner = CANNetworkManager::CANNetwork.create_partnered_control_function(0, vtNameFilters);

	DerivedTestVTClient clientUnderTest(vtPartner, internalECU);

	// Actual tests start here
	DerivedTestVTClient::staticTestPool = test_helpers::read_vt3_test_pool();

	EXPECT_NE(0, DerivedTestVTClient::staticTestPool.size());

	clientUnderTest.register_object_pool_data_chunk_callback(0, DerivedTestVTClient::staticTestPool.size(), DerivedTestVTClient::testWrapperDataChunkCallback);

	clientUnderTest.set_object_pool_scaling(0, 240, 240);

	// Check functionality of get_any_pool_needs_scaling
	EXPECT_EQ(true, clientUnderTest.test_wrapper_get_any_pool_needs_scaling());

	// Full scaling test using the example pool
	EXPECT_EQ(true, clientUnderTest.test_wrapper_scale_object_pools());

	CANNetworkManager::CANNetwork.deactivate_control_function(vtPartner);
	CANNetworkManager::CANNetwork.deactivate_control_function(internalECU);
}

namespace
{
	void append_u16(std::vector<std::uint8_t> &pool, std::uint16_t value)
	{
		pool.push_back(static_cast<std::uint8_t>(value & 0xFF));
		pool.push_back(static_cast<std::uint8_t>(value >> 8));
	}

	void append_font_attributes(std::vector<std::uint8_t> &pool, std::uint16_t id, VirtualTerminalClient::FontSize size)
	{
		append_u16(pool, id);
		pool.push_back(static_cast<std::uint8_t>(VirtualTerminalObjectType::FontAttributes));
		pool.push_back(1); // Colour
		pool.push_back(static_cast<std::uint8_t>(size));
		pool.push_back(0); // Font type
		pool.push_back(0); // Font style
		pool.push_back(0); // Number of macros
	}

	void append_output_string(std::vector<std::uint8_t> &pool, std::uint16_t id, std::uint16_t width, std::uint16_t fontAttributes)
	{
		append_u16(pool, id);
		pool.push_back(static_cast<std::uint8_t>(VirtualTerminalObjectType::OutputString));
		append_u16(pool, width);
		append_u16(pool, 40); // Height
		pool.push_back(0); // Background colour
		append_u16(pool, fontAttributes);
		pool.push_back(0); // Options
		append_u16(pool, 0xFFFF); // No variable reference
		pool.push_back(1); // Justification
		append_u16(pool, 4); // Length
		for (char c : { 'T', 'E', 'X', 'T' })
		{
			pool.push_back(static_cast<std::uint8_t>(c));
		}
		pool.push_back(0); // Number of macros
	}

	void append_key(std::vector<std::uint8_t> &pool, std::uint16_t id, std::uint16_t child)
	{
		append_u16(pool, id);
		pool.push_back(static_cast<std::uint8_t>(VirtualTerminalObjectType::Key));
		pool.push_back(0); // Background colour
		pool.push_back(1); // Key code
		pool.push_back(1); // Number of objects
		pool.push_back(0); // Number of macros
		append_u16(pool, child);
		append_u16(pool, 0); // X
		append_u16(pool, 0); // Y
	}

	void append_input_string(std::vector<std::uint8_t> &pool, std::uint16_t id, std::uint16_t width, std::uint16_t fontAttributes)
	{
		append_u16(pool, id);
		pool.push_back(static_cast<std::uint8_t>(VirtualTerminalObjectType::InputString));
		append_u16(pool, width);
		append_u16(pool, 40); // Height
		pool.push_back(0); // Background colour
		append_u16(pool, fontAttributes);
		append_u16(pool, 0xFFFF); // No input attributes
		pool.push_back(0); // Options
		append_u16(pool, 0xFFFF); // No variable reference
		pool.push_back(1); // Justification
		pool.push_back(4); // Length
		for (char c : { 'T', 'E', 'X', 'T' })
		{
			pool.push_back(static_cast<std::uint8_t>(c));
		}
		pool.push_back(1); // Enabled
		pool.push_back(0); // Number of macros
	}

	void append_input_number(std::vector<std::uint8_t> &pool, std::uint16_t id, std::uint16_t width, std::uint16_t fontAttributes)
	{
		append_u16(pool, id);
		pool.push_back(static_cast<std::uint8_t>(VirtualTerminalObjectType::InputNumber));
		append_u16(pool, width);
		append_u16(pool, 40); // Height
		pool.push_back(0); // Background colour
		append_u16(pool, fontAttributes);
		pool.push_back(0); // Options
		append_u16(pool, 0xFFFF); // No variable reference
		for (std::uint32_t value : { 0u, 0u, 100u, 0u, 0x3F800000u }) // Value, minimum, maximum, offset, scale 1.0
		{
			append_u16(pool, static_cast<std::uint16_t>(value & 0xFFFF));
			append_u16(pool, static_cast<std::uint16_t>(value >> 16));
		}
		pool.push_back(0); // Number of decimals
		pool.push_back(0); // Format
		pool.push_back(1); // Justification
		pool.push_back(1); // Options 2: enabled
		pool.push_back(0); // Number of macros
	}

	void append_object_pointer(std::vector<std::uint8_t> &pool, std::uint16_t id, std::uint16_t value)
	{
		append_u16(pool, id);
		pool.push_back(static_cast<std::uint8_t>(VirtualTerminalObjectType::ObjectPointer));
		append_u16(pool, value);
	}

	void append_container(std::vector<std::uint8_t> &pool, std::uint16_t id, std::uint16_t child)
	{
		append_u16(pool, id);
		pool.push_back(static_cast<std::uint8_t>(VirtualTerminalObjectType::Container));
		append_u16(pool, 60); // Width
		append_u16(pool, 40); // Height
		pool.push_back(0); // Hidden
		pool.push_back(1); // Number of objects
		pool.push_back(0); // Number of macros
		append_u16(pool, child);
		append_u16(pool, static_cast<std::uint16_t>(-12)); // X
		append_u16(pool, 8); // Y
	}

	void append_output_rectangle(std::vector<std::uint8_t> &pool, std::uint16_t id)
	{
		append_u16(pool, id);
		pool.push_back(static_cast<std::uint8_t>(VirtualTerminalObjectType::OutputRectangle));
		append_u16(pool, 0xFFFF); // No line attributes
		append_u16(pool, 50); // Width
		append_u16(pool, 20); // Height
		pool.push_back(0); // Line suppression
		append_u16(pool, 0xFFFF); // No fill attributes
		pool.push_back(0); // Number of macros
	}

	void append_output_line(std::vector<std::uint8_t> &pool, std::uint16_t id, std::uint16_t width = 50, std::uint16_t height = 20)
	{
		append_u16(pool, id);
		pool.push_back(static_cast<std::uint8_t>(VirtualTerminalObjectType::OutputLine));
		append_u16(pool, 0xFFFF); // No line attributes
		append_u16(pool, width);
		append_u16(pool, height);
		pool.push_back(0); // Line direction
		pool.push_back(0); // Number of macros
	}

	void append_output_polygon(std::vector<std::uint8_t> &pool, std::uint16_t id)
	{
		append_u16(pool, id);
		pool.push_back(static_cast<std::uint8_t>(VirtualTerminalObjectType::OutputPolygon));
		append_u16(pool, 50); // Width
		append_u16(pool, 20); // Height
		append_u16(pool, 0xFFFF); // No line attributes
		append_u16(pool, 0xFFFF); // No fill attributes
		pool.push_back(3); // Polygon type: open
		pool.push_back(3); // Number of points
		pool.push_back(0); // Number of macros
		for (std::uint16_t value : { 0, 0, 50, 0, 50, 20 })
		{
			append_u16(pool, value);
		}
	}

	void append_data_mask(std::vector<std::uint8_t> &pool, std::uint16_t id, const std::vector<std::uint16_t> &children)
	{
		append_u16(pool, id);
		pool.push_back(static_cast<std::uint8_t>(VirtualTerminalObjectType::DataMask));
		pool.push_back(0); // Background colour
		append_u16(pool, 0xFFFF); // No soft key mask
		pool.push_back(static_cast<std::uint8_t>(children.size()));
		pool.push_back(0); // Number of macros
		for (std::uint16_t child : children)
		{
			append_u16(pool, child);
			append_u16(pool, 0); // X
			append_u16(pool, 0); // Y
		}
	}

	void append_working_set(std::vector<std::uint8_t> &pool, std::uint16_t id, std::uint16_t activeMask, std::uint16_t child)
	{
		append_u16(pool, id);
		pool.push_back(static_cast<std::uint8_t>(VirtualTerminalObjectType::WorkingSet));
		pool.push_back(0); // Background colour
		pool.push_back(1); // Selectable
		append_u16(pool, activeMask);
		pool.push_back(1); // Number of children
		pool.push_back(0); // Number of macros
		pool.push_back(0); // Number of language codes
		append_u16(pool, child);
		append_u16(pool, 8); // X
		append_u16(pool, static_cast<std::uint16_t>(-12)); // Y
	}

	void append_animation(std::vector<std::uint8_t> &pool, std::uint16_t id, std::uint16_t child)
	{
		append_u16(pool, id);
		pool.push_back(static_cast<std::uint8_t>(VirtualTerminalObjectType::Animation));
		append_u16(pool, 50); // Width
		append_u16(pool, 20); // Height
		append_u16(pool, 100); // Refresh interval
		pool.push_back(0); // Value
		pool.push_back(1); // Enabled
		pool.push_back(0); // First child index
		pool.push_back(0); // Last child index
		pool.push_back(0); // Default child index
		pool.push_back(0); // Options
		pool.push_back(1); // Number of object references
		pool.push_back(0); // Number of macros
		append_u16(pool, child);
		append_u16(pool, 0); // X
		append_u16(pool, 0); // Y
	}

	using ValuePair = std::pair<std::uint16_t, std::uint16_t>;

	// The two pixel values a command carries at this offset
	std::pair<std::uint16_t, std::uint16_t> command_values(const std::vector<std::uint8_t> &command, std::size_t offset)
	{
		EXPECT_GE(command.size(), offset + 4);
		if (command.size() < (offset + 4))
		{
			return { 0, 0 };
		}
		return { static_cast<std::uint16_t>(command[offset] | (command[offset + 1] << 8)),
			       static_cast<std::uint16_t>(command[offset + 2] | (command[offset + 3] << 8)) };
	}

	// The object with this ID in an uploaded pool: its offset, or -1.
	int find_object(const std::vector<std::uint8_t> &pool, std::uint16_t id, DerivedTestVTClient &client)
	{
		std::vector<std::uint8_t> copy(pool);
		std::size_t offset = 0;
		while (offset + 3 <= copy.size())
		{
			if ((copy[offset] | (copy[offset + 1] << 8)) == id)
			{
				return static_cast<int>(offset);
			}
			std::uint32_t size = client.test_wrapper_get_number_bytes_in_object(&copy[offset], static_cast<std::uint32_t>(copy.size() - offset));
			if (0 == size)
			{
				break;
			}
			offset += size;
		}
		return -1;
	}

	// The width of the object with this ID in an uploaded pool, which follows its ID and type
	int width_of(const std::vector<std::uint8_t> &pool, std::uint16_t id, DerivedTestVTClient &client)
	{
		int offset = find_object(pool, id, client);
		EXPECT_GE(offset, 0);
		return (offset < 0) ? 0 : (pool[offset + 3] | (pool[offset + 4] << 8));
	}

	// The font size of the font attributes with this ID in an uploaded pool, which follows their ID, type and colour
	VirtualTerminalClient::FontSize font_size_of(const std::vector<std::uint8_t> &pool, std::uint16_t id, DerivedTestVTClient &client)
	{
		int offset = find_object(pool, id, client);
		EXPECT_GE(offset, 0);
		return (offset < 0) ? VirtualTerminalClient::FontSize::Size6x8 : static_cast<VirtualTerminalClient::FontSize>(pool[offset + 4]);
	}
} // namespace

TEST_F(VirtualTerminalTest, AutoscalingKeepsNonzeroDimensionsVisible)
{
	DerivedTestVTClient clientUnderTest(nullptr, nullptr);
	std::vector<std::uint8_t> pool;
	append_output_line(pool, 400, 448, 1);
	append_output_line(pool, 401, 0, 1);
	append_output_string(pool, 402, 1, 0xFFFF);
	clientUnderTest.set_object_pool(0, &pool);
	clientUnderTest.set_object_pool_scaling(0, 480, 80);
	clientUnderTest.test_wrapper_set_screen(400, 60);
	ASSERT_TRUE(clientUnderTest.test_wrapper_scale_object_pools());

	const auto &scaled = clientUnderTest.test_wrapper_get_scaled_pool(0);
	EXPECT_EQ(ValuePair(373, 1), command_values(scaled, 5));
	EXPECT_EQ(ValuePair(0, 1), command_values(scaled, find_object(scaled, 401, clientUnderTest) + 5));
	EXPECT_EQ(1, width_of(scaled, 402, clientUnderTest));

	std::uint8_t checkbox[13] = {};
	checkbox[4] = 1;
	ASSERT_TRUE(clientUnderTest.test_wrapper_resize_object(checkbox, 0.5f, VirtualTerminalObjectType::InputBoolean));
	EXPECT_EQ(1, checkbox[4]);
}

TEST_F(VirtualTerminalTest, AutoscalingFitsTheWorkingSetAndKeysToTheShorterSide)
{
	DerivedTestVTClient clientUnderTest(nullptr, nullptr);
	constexpr std::uint16_t TILE_FONT = 100;
	constexpr std::uint16_t TILE_LABEL = 200;
	constexpr std::uint16_t KEY_LABEL = 201;
	std::vector<std::uint8_t> pool;
	append_working_set(pool, 1, 500, TILE_LABEL);
	append_font_attributes(pool, TILE_FONT, VirtualTerminalClient::FontSize::Size32x32);
	append_output_string(pool, TILE_LABEL, 72, TILE_FONT);
	append_output_string(pool, KEY_LABEL, 80, 0xFFFF);
	append_key(pool, 300, KEY_LABEL);
	append_data_mask(pool, 500, {});
	clientUnderTest.set_object_pool(0, &pool);
	clientUnderTest.set_object_pool_scaling(0, 200, 80);
	clientUnderTest.test_wrapper_set_supported_fonts(0xFF, 0xFF);
	clientUnderTest.test_wrapper_set_screen(480, 80, 60);
	ASSERT_TRUE(clientUnderTest.test_wrapper_scale_object_pools());

	const auto &scaled = clientUnderTest.test_wrapper_get_scaled_pool(0);
	EXPECT_EQ(ValuePair(6, static_cast<std::uint16_t>(-9)), command_values(scaled, 12));
	EXPECT_EQ(54, width_of(scaled, TILE_LABEL, clientUnderTest));
	EXPECT_EQ(VirtualTerminalClient::FontSize::Size16x24, font_size_of(scaled, TILE_FONT, clientUnderTest));
	EXPECT_FLOAT_EQ(2.4f, clientUnderTest.get_object_scale_factor(500));
	EXPECT_EQ(60, width_of(scaled, KEY_LABEL, clientUnderTest));
	EXPECT_TRUE(clientUnderTest.send_change_size_command(KEY_LABEL, 80, 40, true));
	EXPECT_EQ(ValuePair(60, 30), command_values(clientUnderTest.test_wrapper_take_queued_command(), 3));
}

TEST_F(VirtualTerminalTest, AutoscalingFitsAuxiliaryDesignatorsAndTheirChildren)
{
	constexpr VirtualTerminalObjectType types[] = {
		VirtualTerminalObjectType::AuxiliaryFunctionType1,
		VirtualTerminalObjectType::AuxiliaryInputType1,
		VirtualTerminalObjectType::AuxiliaryFunctionType2,
		VirtualTerminalObjectType::AuxiliaryInputType2
	};
	for (const auto type : types)
	{
		const auto typeID = static_cast<int>(type);
		DerivedTestVTClient client(nullptr, nullptr);
		std::vector<std::uint8_t> pool{ 1, 0, static_cast<std::uint8_t>(type), 0, 0 };
		if (VirtualTerminalObjectType::AuxiliaryInputType1 == type)
		{
			pool.push_back(0); // Input ID
		}
		pool.push_back(1); // One child
		append_u16(pool, 200);
		const auto position = pool.size();
		append_u16(pool, 8);
		append_u16(pool, static_cast<std::uint16_t>(-12));
		append_output_string(pool, 200, 80, 0xFFFF);
		client.set_object_pool(0, &pool);
		client.set_object_pool_scaling(0, 200, 80);
		client.test_wrapper_set_screen(480, 80, 60);
		ASSERT_TRUE(client.test_wrapper_scale_object_pools()) << typeID;

		const auto &scaled = client.test_wrapper_get_scaled_pool(0);
		const ValuePair expected(6, static_cast<std::uint16_t>(-9));
		EXPECT_EQ(expected, command_values(scaled, position)) << typeID;
		EXPECT_EQ(60, width_of(scaled, 200, client)) << typeID;
		EXPECT_TRUE(client.send_change_child_position(200, 1, 8, static_cast<std::uint16_t>(-12), true)) << typeID;
		EXPECT_EQ(expected, command_values(client.test_wrapper_take_queued_command(), 5)) << typeID;
		EXPECT_TRUE(client.send_change_size_command(200, 80, 40, true)) << typeID;
		EXPECT_EQ(ValuePair(60, 30), command_values(client.test_wrapper_take_queued_command(), 3)) << typeID;
	}
}

TEST_F(VirtualTerminalTest, AutoscalingFitsObjectLabelGraphicsToTheDesignator)
{
	DerivedTestVTClient client(nullptr, nullptr);
	constexpr std::uint16_t GRAPHIC = 200;
	constexpr std::uint16_t LABELED_OBJECT = 300;
	std::vector<std::uint8_t> pool;
	append_u16(pool, 1);
	pool.push_back(static_cast<std::uint8_t>(VirtualTerminalObjectType::ObjectLabelRefrenceList));
	append_u16(pool, 2); // Number of labeled objects
	for (const std::uint16_t graphic : { NULL_OBJECT_ID, GRAPHIC })
	{
		append_u16(pool, LABELED_OBJECT);
		append_u16(pool, NULL_OBJECT_ID); // No label text
		pool.push_back(0); // Font type
		append_u16(pool, graphic);
	}
	append_container(pool, GRAPHIC, 201);
	append_output_string(pool, 201, 80, 0xFFFF);
	append_output_string(pool, LABELED_OBJECT, 80, 0xFFFF);
	client.set_object_pool(0, &pool);
	client.set_object_pool_scaling(0, 200, 80);
	client.test_wrapper_set_screen(480, 80, 60);
	ASSERT_TRUE(client.test_wrapper_scale_object_pools());

	const auto &scaled = client.test_wrapper_get_scaled_pool(0);
	EXPECT_FLOAT_EQ(0.75f, client.get_object_scale_factor(GRAPHIC));
	EXPECT_EQ(60, width_of(scaled, 201, client));
	EXPECT_EQ(192, width_of(scaled, LABELED_OBJECT, client));
}

TEST_F(VirtualTerminalTest, AutoscalingPreservesSignedPositionsInsideWorkingSetContainers)
{
	DerivedTestVTClient client(nullptr, nullptr);
	std::vector<std::uint8_t> pool;
	append_working_set(pool, 1, 500, 100);
	append_container(pool, 100, 200);
	const auto position = pool.size() - 4;
	append_output_string(pool, 200, 80, 0xFFFF);
	append_data_mask(pool, 500, {});
	client.set_object_pool(0, &pool);
	client.set_object_pool_scaling(0, 200, 80);
	client.test_wrapper_set_screen(480, 80, 60);
	ASSERT_TRUE(client.test_wrapper_scale_object_pools());

	const auto &scaled = client.test_wrapper_get_scaled_pool(0);
	EXPECT_EQ(ValuePair(static_cast<std::uint16_t>(-9), 6), command_values(scaled, position));
	EXPECT_EQ(60, width_of(scaled, 200, client));
}

TEST_F(VirtualTerminalTest, AutoscalingClampsSignedChildPositionsOnMasksAndButtons)
{
	DerivedTestVTClient client(nullptr, nullptr);
	for (const auto type : { VirtualTerminalObjectType::DataMask, VirtualTerminalObjectType::AlarmMask, VirtualTerminalObjectType::Button })
	{
		const auto header = client.test_wrapper_get_minimum_object_length(type);
		std::vector<std::uint8_t> object(header, 0);
		object[header - 2] = 1; // Child count before the macro count
		append_u16(object, 200);
		append_u16(object, static_cast<std::uint16_t>(-20000));
		append_u16(object, 20000);
		ASSERT_TRUE(client.test_wrapper_resize_object(object.data(), 2.0f, type)) << static_cast<int>(type);
		EXPECT_EQ(ValuePair(0x8000, 0x7FFF), command_values(object, header + 2)) << static_cast<int>(type);
	}
}

TEST_F(VirtualTerminalTest, AutoscalingResizesScaledGraphics)
{
	DerivedTestVTClient client(nullptr, nullptr);
	std::vector<std::uint8_t> pool = { 0x01, 0x00, static_cast<std::uint8_t>(VirtualTerminalObjectType::GraphicData), 0x00, 0x03, 0x00, 0x00, 0x00, 0x89, 0x50, 0x4E };
	const auto position = pool.size() + 3;
	const std::vector<std::uint8_t> scaledGraphic = { 0x02, 0x00, static_cast<std::uint8_t>(VirtualTerminalObjectType::ScaledGraphic), 100, 0, 50, 0, 0x03, 0x00, 0x01, 0x00, 0x00 };
	pool.insert(pool.end(), scaledGraphic.begin(), scaledGraphic.end());
	append_output_string(pool, 200, 80, 0xFFFF);
	client.set_object_pool(0, &pool);
	client.set_object_pool_scaling(0, 200, 80);
	client.test_wrapper_set_screen(400, 80);
	ASSERT_TRUE(client.test_wrapper_scale_object_pools());

	const auto &scaled = client.test_wrapper_get_scaled_pool(0);
	EXPECT_EQ(ValuePair(200, 100), command_values(scaled, position));
	EXPECT_EQ(160, width_of(scaled, 200, client));
	EXPECT_TRUE(std::equal(pool.begin(), pool.begin() + 11, scaled.begin())); // The raw data is kept
}

TEST_F(VirtualTerminalTest, AutoscalingIgnoresMissingDesignatorDimensions)
{
	DerivedTestVTClient client(nullptr, nullptr);
	std::vector<std::uint8_t> pool;
	append_key(pool, 1, 200);
	append_output_string(pool, 200, 80, 0xFFFF);
	client.set_object_pool(0, &pool);
	client.set_object_pool_scaling(0, 200, 80);

	client.test_wrapper_set_screen(480, 60, 0);
	ASSERT_TRUE(client.test_wrapper_scale_object_pools());
	EXPECT_EQ(60, width_of(client.test_wrapper_get_scaled_pool(0), 200, client));
	client.test_wrapper_set_screen(480, 0, 60);
	ASSERT_TRUE(client.test_wrapper_scale_object_pools());
	EXPECT_EQ(60, width_of(client.test_wrapper_get_scaled_pool(0), 200, client));
	client.test_wrapper_set_screen(480, 0, 0);
	ASSERT_TRUE(client.test_wrapper_scale_object_pools());
	EXPECT_EQ(80, width_of(client.test_wrapper_get_scaled_pool(0), 200, client));
}

// A Key is sized by the soft key designator, but the label it shows is a separate object in
// the pool, and so is that label's font. Scaled with the data mask factor, a label on a
// 60 px key designed for a 200 px mask grows to 144 px and a much larger font on a 480 px
// mask with 62 px keys, and spills off the key. Objects a Key shows, and fonts only they use,
// must follow the soft key factor.
TEST_F(VirtualTerminalTest, AutoscalingSoftKeyLabelsFollowTheKey)
{
	DerivedTestVTClient clientUnderTest(nullptr, nullptr);

	constexpr std::uint16_t KEY_FONT = 100;
	constexpr std::uint16_t MASK_FONT = 101;
	constexpr std::uint16_t KEY_LABEL = 200;
	constexpr std::uint16_t MASK_LABEL = 201;
	constexpr std::uint16_t KEY_LABEL_SHARED_FONT = 202;
	std::vector<std::uint8_t> pool;
	append_font_attributes(pool, KEY_FONT, VirtualTerminalClient::FontSize::Size8x8);
	append_font_attributes(pool, MASK_FONT, VirtualTerminalClient::FontSize::Size8x8);
	append_output_string(pool, KEY_LABEL, 60, KEY_FONT);
	append_output_string(pool, MASK_LABEL, 60, MASK_FONT);
	append_output_string(pool, KEY_LABEL_SHARED_FONT, 60, MASK_FONT);
	append_key(pool, 300, KEY_LABEL);
	append_key(pool, 301, KEY_LABEL_SHARED_FONT);

	clientUnderTest.set_object_pool(0, &pool);
	clientUnderTest.set_object_pool_scaling(0, 200, 60);
	clientUnderTest.test_wrapper_set_supported_fonts(0xFF, 0xFF);
	// 62 px keys keep the soft key factor (62 / 60) inside remap_font_to_scale()'s 5 % fudge,
	// so the key font is expected to stay 8x8 whatever the font tables do above 1.05
	clientUnderTest.test_wrapper_set_screen(480, 62);
	ASSERT_TRUE(clientUnderTest.test_wrapper_scale_object_pools());

	const std::vector<std::uint8_t> &scaled = clientUnderTest.test_wrapper_get_scaled_pool(0);

	// Labels on keys: the soft key factor (62 / 60), so they still fit the 62 px key.
	EXPECT_EQ(62, width_of(scaled, KEY_LABEL, clientUnderTest));
	EXPECT_EQ(62, width_of(scaled, KEY_LABEL_SHARED_FONT, clientUnderTest));
	EXPECT_EQ(VirtualTerminalClient::FontSize::Size8x8, font_size_of(scaled, KEY_FONT, clientUnderTest));
	// The data mask label and its font: the data mask factor (480 / 200), as before.
	EXPECT_EQ(144, width_of(scaled, MASK_LABEL, clientUnderTest));
	EXPECT_NE(VirtualTerminalClient::FontSize::Size8x8, font_size_of(scaled, MASK_FONT, clientUnderTest));
}

// Input strings and numbers use a font too, and can't be on a key (ISO 11783-6 Table A.2), so a
// font a key label shares with one of them must keep the data mask factor, like a font shared
// with an output string on a mask.
TEST_F(VirtualTerminalTest, AutoscalingKeepsTheDataMaskFactorForFontsSharedWithInputFields)
{
	DerivedTestVTClient clientUnderTest(nullptr, nullptr);

	constexpr std::uint16_t STRING_FONT = 110;
	constexpr std::uint16_t NUMBER_FONT = 111;
	constexpr std::uint16_t KEY_LABEL_STRING_FONT = 210;
	constexpr std::uint16_t KEY_LABEL_NUMBER_FONT = 211;
	constexpr std::uint16_t MASK_INPUT_STRING = 220;
	constexpr std::uint16_t MASK_INPUT_NUMBER = 221;
	std::vector<std::uint8_t> pool;
	append_font_attributes(pool, STRING_FONT, VirtualTerminalClient::FontSize::Size8x8);
	append_font_attributes(pool, NUMBER_FONT, VirtualTerminalClient::FontSize::Size8x8);
	append_output_string(pool, KEY_LABEL_STRING_FONT, 60, STRING_FONT);
	append_output_string(pool, KEY_LABEL_NUMBER_FONT, 60, NUMBER_FONT);
	append_input_string(pool, MASK_INPUT_STRING, 60, STRING_FONT);
	append_input_number(pool, MASK_INPUT_NUMBER, 60, NUMBER_FONT);
	append_key(pool, 310, KEY_LABEL_STRING_FONT);
	append_key(pool, 311, KEY_LABEL_NUMBER_FONT);

	clientUnderTest.set_object_pool(0, &pool);
	clientUnderTest.set_object_pool_scaling(0, 200, 60);
	clientUnderTest.test_wrapper_set_supported_fonts(0xFF, 0xFF);
	clientUnderTest.test_wrapper_set_screen(480, 62);
	ASSERT_TRUE(clientUnderTest.test_wrapper_scale_object_pools());

	const std::vector<std::uint8_t> &scaled = clientUnderTest.test_wrapper_get_scaled_pool(0);

	// The key labels themselves still follow the key.
	EXPECT_EQ(62, width_of(scaled, KEY_LABEL_STRING_FONT, clientUnderTest));
	EXPECT_EQ(62, width_of(scaled, KEY_LABEL_NUMBER_FONT, clientUnderTest));
	// The input fields and the fonts they share with the labels: the data mask factor (480 / 200).
	EXPECT_EQ(144, width_of(scaled, MASK_INPUT_STRING, clientUnderTest));
	EXPECT_EQ(144, width_of(scaled, MASK_INPUT_NUMBER, clientUnderTest));
	EXPECT_NE(VirtualTerminalClient::FontSize::Size8x8, font_size_of(scaled, STRING_FONT, clientUnderTest));
	EXPECT_NE(VirtualTerminalClient::FontSize::Size8x8, font_size_of(scaled, NUMBER_FONT, clientUnderTest));
}

// An Object Pointer on a key (VT 2+) shows the object it points at on that key, so that object
// and its font follow the soft key factor too. A null pointer shows nothing.
TEST_F(VirtualTerminalTest, AutoscalingFollowsObjectPointersOnKeys)
{
	DerivedTestVTClient clientUnderTest(nullptr, nullptr);

	constexpr std::uint16_t POINTED_FONT = 120;
	constexpr std::uint16_t POINTED_LABEL = 230;
	std::vector<std::uint8_t> pool;
	append_font_attributes(pool, POINTED_FONT, VirtualTerminalClient::FontSize::Size8x8);
	append_output_string(pool, POINTED_LABEL, 60, POINTED_FONT);
	append_object_pointer(pool, 240, POINTED_LABEL);
	append_object_pointer(pool, 241, 0xFFFF);
	append_key(pool, 320, 240);
	append_key(pool, 321, 241);

	clientUnderTest.set_object_pool(0, &pool);
	clientUnderTest.set_object_pool_scaling(0, 200, 60);
	clientUnderTest.test_wrapper_set_supported_fonts(0xFF, 0xFF);
	clientUnderTest.test_wrapper_set_screen(480, 62);
	ASSERT_TRUE(clientUnderTest.test_wrapper_scale_object_pools());

	const std::vector<std::uint8_t> &scaled = clientUnderTest.test_wrapper_get_scaled_pool(0);
	EXPECT_EQ(62, width_of(scaled, POINTED_LABEL, clientUnderTest));
	EXPECT_EQ(VirtualTerminalClient::FontSize::Size8x8, font_size_of(scaled, POINTED_FONT, clientUnderTest));
}

// An Animation is scaled like the other objects that show children: with the data mask factor on
// a mask, and with the soft key factor, frames included, on a key.
TEST_F(VirtualTerminalTest, AutoscalingScalesAnimations)
{
	DerivedTestVTClient clientUnderTest(nullptr, nullptr);

	constexpr std::uint16_t MASK_FRAME = 230;
	constexpr std::uint16_t KEY_FRAME = 231;
	constexpr std::uint16_t MASK_ANIMATION = 240;
	constexpr std::uint16_t KEY_ANIMATION = 241;
	std::vector<std::uint8_t> pool;
	append_font_attributes(pool, 120, VirtualTerminalClient::FontSize::Size8x8);
	append_output_string(pool, MASK_FRAME, 60, 120);
	append_output_string(pool, KEY_FRAME, 60, 120);
	append_animation(pool, MASK_ANIMATION, MASK_FRAME);
	append_animation(pool, KEY_ANIMATION, KEY_FRAME);
	append_key(pool, 320, KEY_ANIMATION);

	clientUnderTest.set_object_pool(0, &pool);
	clientUnderTest.set_object_pool_scaling(0, 200, 60);
	clientUnderTest.test_wrapper_set_supported_fonts(0xFF, 0xFF);
	clientUnderTest.test_wrapper_set_screen(480, 90);
	ASSERT_TRUE(clientUnderTest.test_wrapper_scale_object_pools());

	const std::vector<std::uint8_t> &scaled = clientUnderTest.test_wrapper_get_scaled_pool(0);
	EXPECT_EQ(120, width_of(scaled, MASK_ANIMATION, clientUnderTest));
	EXPECT_EQ(144, width_of(scaled, MASK_FRAME, clientUnderTest));
	EXPECT_EQ(75, width_of(scaled, KEY_ANIMATION, clientUnderTest));
	EXPECT_EQ(90, width_of(scaled, KEY_FRAME, clientUnderTest));

	// The child list keeps its object IDs
	const int offset = find_object(scaled, KEY_ANIMATION, clientUnderTest);
	ASSERT_GE(offset, 0);
	EXPECT_EQ(KEY_FRAME, scaled[offset + 17] | (scaled[offset + 18] << 8));
}

// The pools of a working set are uploaded together, so a key in one pool can show a label from
// another, and a font in the keys' pool can also be used by a mask in another pool. The search
// for soft key objects has to look across all pools, or the label overflows its key and the
// mask text shrinks.
TEST_F(VirtualTerminalTest, AutoscalingSoftKeyObjectsAcrossPools)
{
	DerivedTestVTClient clientUnderTest(nullptr, nullptr);

	constexpr std::uint16_t SHARED_FONT = 130; // Pool 0, used by a key label in pool 0 and a mask label in pool 1
	constexpr std::uint16_t OTHER_POOL_KEY_FONT = 131; // Pool 1, used only by the label a pool 0 key shows
	constexpr std::uint16_t KEY_LABEL_SHARED_FONT = 250; // Pool 0
	constexpr std::uint16_t OTHER_POOL_KEY_LABEL = 251; // Pool 1, shown by a key in pool 0
	constexpr std::uint16_t OTHER_POOL_MASK_LABEL = 252; // Pool 1
	std::vector<std::uint8_t> keyPool;
	append_font_attributes(keyPool, SHARED_FONT, VirtualTerminalClient::FontSize::Size8x8);
	append_output_string(keyPool, KEY_LABEL_SHARED_FONT, 60, SHARED_FONT);
	append_key(keyPool, 330, KEY_LABEL_SHARED_FONT);
	append_key(keyPool, 331, OTHER_POOL_KEY_LABEL);
	std::vector<std::uint8_t> maskPool;
	append_font_attributes(maskPool, OTHER_POOL_KEY_FONT, VirtualTerminalClient::FontSize::Size8x8);
	append_output_string(maskPool, OTHER_POOL_KEY_LABEL, 60, OTHER_POOL_KEY_FONT);
	append_output_string(maskPool, OTHER_POOL_MASK_LABEL, 60, SHARED_FONT);

	clientUnderTest.set_object_pool(0, &keyPool);
	clientUnderTest.set_object_pool(1, &maskPool);
	clientUnderTest.set_object_pool_scaling(0, 200, 60);
	clientUnderTest.set_object_pool_scaling(1, 200, 60);
	clientUnderTest.test_wrapper_set_supported_fonts(0xFF, 0xFF);
	clientUnderTest.test_wrapper_set_screen(480, 62);
	ASSERT_TRUE(clientUnderTest.test_wrapper_scale_object_pools());

	const std::vector<std::uint8_t> &scaledKeyPool = clientUnderTest.test_wrapper_get_scaled_pool(0);
	const std::vector<std::uint8_t> &scaledMaskPool = clientUnderTest.test_wrapper_get_scaled_pool(1);

	// A label in pool 1 shown by a key in pool 0 follows the key, and so does the font only it uses.
	EXPECT_EQ(62, width_of(scaledMaskPool, OTHER_POOL_KEY_LABEL, clientUnderTest));
	EXPECT_EQ(VirtualTerminalClient::FontSize::Size8x8, font_size_of(scaledMaskPool, OTHER_POOL_KEY_FONT, clientUnderTest));
	// The key label in pool 0 follows its key.
	EXPECT_EQ(62, width_of(scaledKeyPool, KEY_LABEL_SHARED_FONT, clientUnderTest));
	// A font in pool 0 that a mask in pool 1 also uses keeps the data mask factor (480 / 200).
	EXPECT_EQ(144, width_of(scaledMaskPool, OTHER_POOL_MASK_LABEL, clientUnderTest));
	EXPECT_NE(VirtualTerminalClient::FontSize::Size8x8, font_size_of(scaledKeyPool, SHARED_FONT, clientUnderTest));
}

// A pool without auto-scaling is uploaded as given, so it must not be resized (it has no original
// dimensions to divide by), but its objects still count as font users outside the keys.
TEST_F(VirtualTerminalTest, AutoscalingLeavesPoolsWithoutScalingAloneButSeesTheirFontUsers)
{
	DerivedTestVTClient clientUnderTest(nullptr, nullptr);

	constexpr std::uint16_t SHARED_FONT = 140;
	constexpr std::uint16_t KEY_LABEL = 260;
	constexpr std::uint16_t UNSCALED_INPUT = 261;
	std::vector<std::uint8_t> scaledPool;
	append_font_attributes(scaledPool, SHARED_FONT, VirtualTerminalClient::FontSize::Size8x8);
	append_output_string(scaledPool, KEY_LABEL, 60, SHARED_FONT);
	append_key(scaledPool, 340, KEY_LABEL);
	std::vector<std::uint8_t> unscaledPool;
	append_input_string(unscaledPool, UNSCALED_INPUT, 60, SHARED_FONT);

	clientUnderTest.set_object_pool(0, &scaledPool);
	clientUnderTest.set_object_pool(1, &unscaledPool);
	clientUnderTest.set_object_pool_scaling(0, 200, 60);
	clientUnderTest.test_wrapper_set_supported_fonts(0xFF, 0xFF);
	clientUnderTest.test_wrapper_set_screen(480, 62);
	ASSERT_TRUE(clientUnderTest.test_wrapper_scale_object_pools());

	// The unscaled pool is uploaded from the original data, so no scaled copy is kept.
	EXPECT_TRUE(clientUnderTest.test_wrapper_get_scaled_pool(1).empty());

	const std::vector<std::uint8_t> &scaled = clientUnderTest.test_wrapper_get_scaled_pool(0);
	EXPECT_EQ(62, width_of(scaled, KEY_LABEL, clientUnderTest));
	// The input string in the unscaled pool uses the font too, so it keeps the data mask factor.
	EXPECT_NE(VirtualTerminalClient::FontSize::Size8x8, font_size_of(scaled, SHARED_FONT, clientUnderTest));
}

// IDs that are not objects in any pool, such as the null object ID on a key or in an object
// pointer, or a font a label references but no pool holds, are not reported.
TEST_F(VirtualTerminalTest, SoftKeyScaledObjectIdsOnlyHoldObjectsInThePools)
{
	constexpr std::uint16_t MISSING_FONT = 150;
	constexpr std::uint16_t KEY_LABEL = 270;
	constexpr std::uint16_t NULL_POINTER = 271;
	std::vector<std::uint8_t> pool;
	append_output_string(pool, KEY_LABEL, 60, MISSING_FONT);
	append_object_pointer(pool, NULL_POINTER, 0xFFFF);
	append_key(pool, 350, KEY_LABEL);
	append_key(pool, 351, NULL_POINTER);
	append_key(pool, 352, 0xFFFF);

	const std::vector<std::uint16_t> ids = DerivedTestVTClient::test_wrapper_get_soft_key_scaled_object_ids({ &pool });
	EXPECT_EQ((std::vector<std::uint16_t>{ KEY_LABEL, NULL_POINTER }), ids);
}

// A Container on a key shows its children on that key, so they and their fonts are found too.
TEST_F(VirtualTerminalTest, SoftKeyScaledObjectIdsFollowContainersOnKeys)
{
	constexpr std::uint16_t LABEL_FONT = 160;
	constexpr std::uint16_t CONTAINER_LABEL = 280;
	constexpr std::uint16_t CONTAINER = 290;
	std::vector<std::uint8_t> pool;
	append_font_attributes(pool, LABEL_FONT, VirtualTerminalClient::FontSize::Size8x8);
	append_output_string(pool, CONTAINER_LABEL, 60, LABEL_FONT);
	append_container(pool, CONTAINER, CONTAINER_LABEL);
	append_key(pool, 360, CONTAINER);

	const std::vector<std::uint16_t> ids = DerivedTestVTClient::test_wrapper_get_soft_key_scaled_object_ids({ &pool });
	EXPECT_EQ((std::vector<std::uint16_t>{ LABEL_FONT, CONTAINER_LABEL, CONTAINER }), ids);
}

// An Animation on a key is scaled with the soft key factor, so the frames it shows must be too
TEST_F(VirtualTerminalTest, SoftKeyScaledObjectIdsFollowAnimationsOnKeys)
{
	constexpr std::uint16_t LABEL_FONT = 160;
	constexpr std::uint16_t FRAME = 280;
	constexpr std::uint16_t ANIMATION = 290;
	std::vector<std::uint8_t> pool;
	append_font_attributes(pool, LABEL_FONT, VirtualTerminalClient::FontSize::Size8x8);
	append_output_string(pool, FRAME, 60, LABEL_FONT);
	append_animation(pool, ANIMATION, FRAME);
	append_key(pool, 360, ANIMATION);

	const std::vector<std::uint16_t> ids = DerivedTestVTClient::test_wrapper_get_soft_key_scaled_object_ids({ &pool });
	EXPECT_EQ((std::vector<std::uint16_t>{ LABEL_FONT, FRAME, ANIMATION }), ids);
}

TEST_F(VirtualTerminalTest, FullPoolAutoscalingWithPointer)
{
	NAME clientNAME(0);
	clientNAME.set_arbitrary_address_capable(true);
	clientNAME.set_industry_group(1);
	clientNAME.set_device_class(0);
	clientNAME.set_function_code(static_cast<std::uint8_t>(isobus::NAME::Function::OilSystemMonitor));
	clientNAME.set_identity_number(1);
	clientNAME.set_ecu_instance(1);
	clientNAME.set_function_instance(0);
	clientNAME.set_device_class_instance(0);
	clientNAME.set_manufacturer_code(69);

	auto internalECU = CANNetworkManager::CANNetwork.create_internal_control_function(clientNAME, 0, 0x26);

	std::vector<isobus::NAMEFilter> vtNameFilters;
	const isobus::NAMEFilter testFilter(isobus::NAME::NAMEParameters::FunctionCode, static_cast<std::uint8_t>(isobus::NAME::Function::VirtualTerminal));
	vtNameFilters.push_back(testFilter);

	auto vtPartner = CANNetworkManager::CANNetwork.create_partnered_control_function(0, vtNameFilters);

	DerivedTestVTClient clientUnderTest(vtPartner, internalECU);

	// Actual tests start here
	std::vector<std::uint8_t> testPool = test_helpers::read_vt3_test_pool();

	EXPECT_NE(0, testPool.size());

	clientUnderTest.set_object_pool(0, testPool.data(), testPool.size());

	EXPECT_EQ(false, clientUnderTest.test_wrapper_get_any_pool_needs_scaling());

	// Test invalid soft key width
	clientUnderTest.set_object_pool_scaling(0, 64, 0);

	EXPECT_EQ(false, clientUnderTest.test_wrapper_get_any_pool_needs_scaling());

	// Test invalid data mask key width
	clientUnderTest.set_object_pool_scaling(0, 0, 64);

	EXPECT_EQ(false, clientUnderTest.test_wrapper_get_any_pool_needs_scaling());

	clientUnderTest.set_object_pool_scaling(0, 240, 240);

	// Check functionality of get_any_pool_needs_scaling
	EXPECT_EQ(true, clientUnderTest.test_wrapper_get_any_pool_needs_scaling());

	// Full scaling test using the example pool
	EXPECT_EQ(true, clientUnderTest.test_wrapper_scale_object_pools());

	CANNetworkManager::CANNetwork.deactivate_control_function(vtPartner);
	CANNetworkManager::CANNetwork.deactivate_control_function(internalECU);
}

TEST_F(VirtualTerminalTest, ObjectMetadataTests)
{
	NAME clientNAME(0);
	auto internalECU = CANNetworkManager::CANNetwork.create_internal_control_function(clientNAME, 0, 0x26);

	std::vector<isobus::NAMEFilter> vtNameFilters;
	const isobus::NAMEFilter testFilter(isobus::NAME::NAMEParameters::FunctionCode, static_cast<std::uint8_t>(isobus::NAME::Function::VirtualTerminal));
	vtNameFilters.push_back(testFilter);

	auto vtPartner = CANNetworkManager::CANNetwork.create_partnered_control_function(0, vtNameFilters);

	DerivedTestVTClient clientUnderTest(vtPartner, internalECU);

	// These values come from the ISO standard directly
	EXPECT_EQ(10, clientUnderTest.test_wrapper_get_minimum_object_length(VirtualTerminalObjectType::WorkingSet));
	EXPECT_EQ(8, clientUnderTest.test_wrapper_get_minimum_object_length(VirtualTerminalObjectType::DataMask));
	EXPECT_EQ(10, clientUnderTest.test_wrapper_get_minimum_object_length(VirtualTerminalObjectType::AlarmMask));
	EXPECT_EQ(10, clientUnderTest.test_wrapper_get_minimum_object_length(VirtualTerminalObjectType::Container));
	EXPECT_EQ(6, clientUnderTest.test_wrapper_get_minimum_object_length(VirtualTerminalObjectType::SoftKeyMask));
	EXPECT_EQ(7, clientUnderTest.test_wrapper_get_minimum_object_length(VirtualTerminalObjectType::Key));
	EXPECT_EQ(13, clientUnderTest.test_wrapper_get_minimum_object_length(VirtualTerminalObjectType::Button));
	EXPECT_EQ(13, clientUnderTest.test_wrapper_get_minimum_object_length(VirtualTerminalObjectType::InputBoolean));
	EXPECT_EQ(19, clientUnderTest.test_wrapper_get_minimum_object_length(VirtualTerminalObjectType::InputString));
	EXPECT_EQ(38, clientUnderTest.test_wrapper_get_minimum_object_length(VirtualTerminalObjectType::InputNumber));
	EXPECT_EQ(13, clientUnderTest.test_wrapper_get_minimum_object_length(VirtualTerminalObjectType::InputList));
	EXPECT_EQ(17, clientUnderTest.test_wrapper_get_minimum_object_length(VirtualTerminalObjectType::OutputString));
	EXPECT_EQ(29, clientUnderTest.test_wrapper_get_minimum_object_length(VirtualTerminalObjectType::OutputNumber));
	EXPECT_EQ(12, clientUnderTest.test_wrapper_get_minimum_object_length(VirtualTerminalObjectType::OutputList));
	EXPECT_EQ(11, clientUnderTest.test_wrapper_get_minimum_object_length(VirtualTerminalObjectType::OutputLine));
	EXPECT_EQ(13, clientUnderTest.test_wrapper_get_minimum_object_length(VirtualTerminalObjectType::OutputRectangle));
	EXPECT_EQ(15, clientUnderTest.test_wrapper_get_minimum_object_length(VirtualTerminalObjectType::OutputEllipse));
	EXPECT_EQ(14, clientUnderTest.test_wrapper_get_minimum_object_length(VirtualTerminalObjectType::OutputPolygon));
	EXPECT_EQ(21, clientUnderTest.test_wrapper_get_minimum_object_length(VirtualTerminalObjectType::OutputMeter));
	EXPECT_EQ(24, clientUnderTest.test_wrapper_get_minimum_object_length(VirtualTerminalObjectType::OutputLinearBarGraph));
	EXPECT_EQ(27, clientUnderTest.test_wrapper_get_minimum_object_length(VirtualTerminalObjectType::OutputArchedBarGraph));
	EXPECT_EQ(17, clientUnderTest.test_wrapper_get_minimum_object_length(VirtualTerminalObjectType::PictureGraphic));
	EXPECT_EQ(7, clientUnderTest.test_wrapper_get_minimum_object_length(VirtualTerminalObjectType::NumberVariable));
	EXPECT_EQ(5, clientUnderTest.test_wrapper_get_minimum_object_length(VirtualTerminalObjectType::StringVariable));
	EXPECT_EQ(8, clientUnderTest.test_wrapper_get_minimum_object_length(VirtualTerminalObjectType::FontAttributes));
	EXPECT_EQ(8, clientUnderTest.test_wrapper_get_minimum_object_length(VirtualTerminalObjectType::LineAttributes));
	EXPECT_EQ(8, clientUnderTest.test_wrapper_get_minimum_object_length(VirtualTerminalObjectType::FillAttributes));
	EXPECT_EQ(6, clientUnderTest.test_wrapper_get_minimum_object_length(VirtualTerminalObjectType::InputAttributes));
	EXPECT_EQ(5, clientUnderTest.test_wrapper_get_minimum_object_length(VirtualTerminalObjectType::ExtendedInputAttributes));
	EXPECT_EQ(5, clientUnderTest.test_wrapper_get_minimum_object_length(VirtualTerminalObjectType::ObjectPointer));
	EXPECT_EQ(5, clientUnderTest.test_wrapper_get_minimum_object_length(VirtualTerminalObjectType::Macro));
	EXPECT_EQ(5, clientUnderTest.test_wrapper_get_minimum_object_length(VirtualTerminalObjectType::ColourMap));
	EXPECT_EQ(34, clientUnderTest.test_wrapper_get_minimum_object_length(VirtualTerminalObjectType::GraphicsContext));
	EXPECT_EQ(6, clientUnderTest.test_wrapper_get_minimum_object_length(VirtualTerminalObjectType::AuxiliaryControlDesignatorType2));
	EXPECT_EQ(8, clientUnderTest.test_wrapper_get_minimum_object_length(VirtualTerminalObjectType::GraphicData));
	EXPECT_EQ(5, clientUnderTest.test_wrapper_get_minimum_object_length(VirtualTerminalObjectType::WorkingSetSpecialControls));
	EXPECT_EQ(12, clientUnderTest.test_wrapper_get_minimum_object_length(VirtualTerminalObjectType::ScaledGraphic));
	EXPECT_EQ(17, clientUnderTest.test_wrapper_get_minimum_object_length(VirtualTerminalObjectType::WindowMask));
	EXPECT_EQ(10, clientUnderTest.test_wrapper_get_minimum_object_length(VirtualTerminalObjectType::KeyGroup));
	EXPECT_EQ(5, clientUnderTest.test_wrapper_get_minimum_object_length(VirtualTerminalObjectType::ObjectLabelRefrenceList));
	EXPECT_EQ(13, clientUnderTest.test_wrapper_get_minimum_object_length(VirtualTerminalObjectType::ExternalObjectDefinition));
	EXPECT_EQ(12, clientUnderTest.test_wrapper_get_minimum_object_length(VirtualTerminalObjectType::ExternalReferenceNAME));
	EXPECT_EQ(9, clientUnderTest.test_wrapper_get_minimum_object_length(VirtualTerminalObjectType::ExternalObjectPointer));
	EXPECT_EQ(17, clientUnderTest.test_wrapper_get_minimum_object_length(VirtualTerminalObjectType::Animation));

	// Don't support proprietary objects for autoscaling
	EXPECT_EQ(0, clientUnderTest.test_wrapper_get_minimum_object_length(VirtualTerminalObjectType::ManufacturerDefined11));

	CANNetworkManager::CANNetwork.deactivate_control_function(vtPartner);
	CANNetworkManager::CANNetwork.deactivate_control_function(internalECU);
}

TEST_F(VirtualTerminalTest, FontRemappingKeepsTheFontBetweenTheFudgeAndTheFirstTableEntry)
{
	using FontSize = VirtualTerminalClient::FontSize;
	DerivedTestVTClient clientUnderTest(nullptr, nullptr);

	for (int i = 0; i <= static_cast<int>(FontSize::Size128x192); i++)
	{
		const auto font = static_cast<FontSize>(i);

		// No table has an entry between the 1.05 fudge and 1.30, so the font keeps its size
		EXPECT_EQ(i, static_cast<int>(clientUnderTest.test_wrapper_remap_font_to_scale(font, 1.2f)));

		// Scaling up never gives a smaller font, scaling down never a larger one
		EXPECT_LE(i, static_cast<int>(clientUnderTest.test_wrapper_remap_font_to_scale(font, 1.5f)));
		EXPECT_GE(i, static_cast<int>(clientUnderTest.test_wrapper_remap_font_to_scale(font, 0.8f)));
	}

	// The fonts still grow once the factor reaches their first upscale entry
	EXPECT_EQ(FontSize::Size8x12, clientUnderTest.test_wrapper_remap_font_to_scale(FontSize::Size8x8, 1.5f));
	EXPECT_EQ(FontSize::Size16x16, clientUnderTest.test_wrapper_remap_font_to_scale(FontSize::Size12x16, 1.3f));
	EXPECT_EQ(FontSize::Size32x32, clientUnderTest.test_wrapper_remap_font_to_scale(FontSize::Size24x32, 1.3f));
}

// #221: commands that carry pixels can be scaled like the uploaded pool. The pool is drawn for
// 200 px masks and 60 px keys and shown on a 480 px mask (factor 2.4) with 90 px keys (1.5).
TEST_F(VirtualTerminalTest, AutoScaledCommandsUseTheFactorOfTheObject)
{
	DerivedTestVTClient clientUnderTest(nullptr, nullptr);

	constexpr std::uint16_t KEY_LABEL = 200;
	constexpr std::uint16_t KEY = 300;
	constexpr std::uint16_t RECTANGLE = 400;
	constexpr std::uint16_t LINE = 401;
	constexpr std::uint16_t POLYGON = 402;
	constexpr std::uint16_t MASK = 500;
	std::vector<std::uint8_t> pool;
	append_font_attributes(pool, 100, VirtualTerminalClient::FontSize::Size8x8);
	append_output_string(pool, KEY_LABEL, 60, 100);
	append_key(pool, KEY, KEY_LABEL);
	append_output_rectangle(pool, RECTANGLE);
	append_output_line(pool, LINE);
	append_output_polygon(pool, POLYGON);
	append_data_mask(pool, MASK, { RECTANGLE, LINE, POLYGON, KEY_LABEL });

	clientUnderTest.set_object_pool(0, &pool);
	clientUnderTest.set_object_pool_scaling(0, 200, 60);
	clientUnderTest.test_wrapper_set_supported_fonts(0xFF, 0xFF);
	clientUnderTest.test_wrapper_set_screen(480, 90, 100);

	// Before the pool is scaled, nothing is
	EXPECT_FLOAT_EQ(1.0f, clientUnderTest.get_object_scale_factor(RECTANGLE));
	ASSERT_TRUE(clientUnderTest.test_wrapper_scale_object_pools());

	EXPECT_FLOAT_EQ(2.4f, clientUnderTest.get_object_scale_factor(RECTANGLE));
	EXPECT_FLOAT_EQ(2.4f, clientUnderTest.get_object_scale_factor(MASK));
	EXPECT_FLOAT_EQ(1.5f, clientUnderTest.get_object_scale_factor(KEY));
	EXPECT_FLOAT_EQ(1.5f, clientUnderTest.get_object_scale_factor(KEY_LABEL));
	EXPECT_FLOAT_EQ(1.0f, clientUnderTest.get_object_scale_factor(999));

	// Without autoScale the values go out as given
	EXPECT_TRUE(clientUnderTest.send_change_size_command(RECTANGLE, 50, 20));
	EXPECT_EQ(ValuePair(50, 20), command_values(clientUnderTest.test_wrapper_take_queued_command(), 3));

	EXPECT_TRUE(clientUnderTest.send_change_size_command(RECTANGLE, 50, 20, true));
	EXPECT_EQ(ValuePair(120, 48), command_values(clientUnderTest.test_wrapper_take_queued_command(), 3));
	EXPECT_TRUE(clientUnderTest.send_change_size_command(KEY_LABEL, 60, 20, true));
	EXPECT_EQ(ValuePair(90, 30), command_values(clientUnderTest.test_wrapper_take_queued_command(), 3));
	EXPECT_TRUE(clientUnderTest.send_change_size_command(RECTANGLE, 60000, 1, true));
	EXPECT_EQ(ValuePair(0xFFFF, 2), command_values(clientUnderTest.test_wrapper_take_queued_command(), 3));

	EXPECT_TRUE(clientUnderTest.send_change_endpoint(LINE, 50, 20, VirtualTerminalClient::LineDirection::TopLeftToBottomRightOfEnclosingVirtualRectangle, true));
	EXPECT_EQ(ValuePair(120, 48), command_values(clientUnderTest.test_wrapper_take_queued_command(), 3));
	EXPECT_TRUE(clientUnderTest.send_change_polygon_scale(POLYGON, 50, 20, true));
	EXPECT_EQ(ValuePair(120, 48), command_values(clientUnderTest.test_wrapper_take_queued_command(), 3));
	EXPECT_TRUE(clientUnderTest.send_change_polygon_point(POLYGON, 1, 50, 20, true));
	EXPECT_EQ(ValuePair(120, 48), command_values(clientUnderTest.test_wrapper_take_queued_command(), 4));

	// Positions follow the parent, which positions its children: the mask, or the key
	EXPECT_TRUE(clientUnderTest.send_change_child_position(RECTANGLE, MASK, 10, 20, true));
	EXPECT_EQ(ValuePair(24, 48), command_values(clientUnderTest.test_wrapper_take_queued_command(), 5));
	EXPECT_TRUE(clientUnderTest.send_change_child_position(KEY_LABEL, KEY, 10, 20, true));
	EXPECT_EQ(ValuePair(15, 30), command_values(clientUnderTest.test_wrapper_take_queued_command(), 5));
	// The key label is also on the mask: it has the soft key factor, but the mask positions it
	EXPECT_TRUE(clientUnderTest.send_change_child_position(KEY_LABEL, MASK, 10, 20, true));
	EXPECT_EQ(ValuePair(24, 48), command_values(clientUnderTest.test_wrapper_take_queued_command(), 5));
	EXPECT_TRUE(clientUnderTest.send_change_child_position(RECTANGLE, MASK, static_cast<std::uint16_t>(-10), 0, true));
	EXPECT_EQ(ValuePair(static_cast<std::uint16_t>(-24), 0), command_values(clientUnderTest.test_wrapper_take_queued_command(), 5));

	// Relative moves carry an offset of 127, and stay within -127 to +128 px
	EXPECT_TRUE(clientUnderTest.send_change_child_location(RECTANGLE, MASK, 127 + 10, 127 - 10, true));
	std::vector<std::uint8_t> command = clientUnderTest.test_wrapper_take_queued_command();
	ASSERT_EQ(8u, command.size());
	EXPECT_EQ(127 + 24, command[5]);
	EXPECT_EQ(127 - 24, command[6]);
	EXPECT_TRUE(clientUnderTest.send_change_child_location(RECTANGLE, MASK, 127 + 100, 127 - 100, true));
	command = clientUnderTest.test_wrapper_take_queued_command();
	ASSERT_EQ(8u, command.size());
	EXPECT_EQ(255, command[5]);
	EXPECT_EQ(0, command[6]);
}

// With several pools, each object is scaled with the factors of its own pool, and objects in a
// pool without autoscaling are not scaled at all.
TEST_F(VirtualTerminalTest, AutoScaledCommandsUseTheFactorsOfTheObjectsPool)
{
	DerivedTestVTClient clientUnderTest(nullptr, nullptr);

	std::vector<std::uint8_t> firstPool;
	append_output_rectangle(firstPool, 410);
	std::vector<std::uint8_t> secondPool;
	append_output_rectangle(secondPool, 420);
	std::vector<std::uint8_t> unscaledPool;
	append_output_rectangle(unscaledPool, 430);

	clientUnderTest.set_object_pool(0, &firstPool);
	clientUnderTest.set_object_pool_scaling(0, 200, 60);
	clientUnderTest.set_object_pool(1, &secondPool);
	clientUnderTest.set_object_pool_scaling(1, 240, 60);
	clientUnderTest.set_object_pool(2, &unscaledPool);
	clientUnderTest.test_wrapper_set_supported_fonts(0xFF, 0xFF);
	clientUnderTest.test_wrapper_set_screen(480, 90);
	ASSERT_TRUE(clientUnderTest.test_wrapper_scale_object_pools());

	EXPECT_FLOAT_EQ(2.4f, clientUnderTest.get_object_scale_factor(410));
	EXPECT_FLOAT_EQ(2.0f, clientUnderTest.get_object_scale_factor(420));
	EXPECT_FLOAT_EQ(1.0f, clientUnderTest.get_object_scale_factor(430));

	EXPECT_TRUE(clientUnderTest.send_change_size_command(420, 50, 20, true));
	EXPECT_EQ(ValuePair(100, 40), command_values(clientUnderTest.test_wrapper_take_queued_command(), 3));
	EXPECT_TRUE(clientUnderTest.send_change_size_command(430, 50, 20, true));
	EXPECT_EQ(ValuePair(50, 20), command_values(clientUnderTest.test_wrapper_take_queued_command(), 3));
}

// Commands with autoScale are scaled when they are sent, with the factors of the VT they go to: one
// queued before the pools are scaled is still scaled, and the factors don't outlive a disconnect.
TEST_F(VirtualTerminalTest, AutoScaledCommandsAreScaledForTheVtTheyAreSentTo)
{
	DerivedTestVTClient clientUnderTest(nullptr, nullptr);

	std::vector<std::uint8_t> pool;
	append_output_rectangle(pool, 400);
	append_data_mask(pool, 500, { 400 });
	clientUnderTest.set_object_pool(0, &pool);
	clientUnderTest.set_object_pool_scaling(0, 200, 60);
	clientUnderTest.test_wrapper_set_supported_fonts(0xFF, 0xFF);

	// Queued at startup, before there is a VT
	EXPECT_TRUE(clientUnderTest.send_change_size_command(400, 50, 20, true));
	clientUnderTest.test_wrapper_set_screen(480, 90);
	ASSERT_TRUE(clientUnderTest.test_wrapper_scale_object_pools());
	EXPECT_EQ(ValuePair(120, 48), command_values(clientUnderTest.test_wrapper_take_queued_command(), 3));

	// Queued for the 480 px VT, which then goes away; the next VT is 200 px
	EXPECT_TRUE(clientUnderTest.send_change_size_command(400, 50, 20, true));
	clientUnderTest.test_wrapper_set_state(VirtualTerminalClient::StateMachineState::Disconnected);
	EXPECT_FLOAT_EQ(1.0f, clientUnderTest.get_object_scale_factor(400));
	clientUnderTest.test_wrapper_set_screen(200, 60);
	ASSERT_TRUE(clientUnderTest.test_wrapper_scale_object_pools());
	EXPECT_EQ(ValuePair(50, 20), command_values(clientUnderTest.test_wrapper_take_queued_command(), 3));
}

// A VT with a matching version label loads the pools from its memory, which skips the upload and
// with it the scaling: the factors are set all the same, and the copies of the pools are released.
TEST_F(VirtualTerminalTest, AutoScaledCommandsAfterTheVtLoadsTheVersion)
{
	AuxiliaryTestCAN can(time_source);
	DerivedTestVTClient client(can.partner, can.ecu);

	std::vector<std::uint8_t> pool;
	append_output_rectangle(pool, 400);
	append_data_mask(pool, 500, { 400 });
	client.set_object_pool(0, &pool, "TEST");
	client.set_object_pool_scaling(0, 200, 60);
	client.test_wrapper_set_supported_fonts(0xFF, 0xFF);
	client.test_wrapper_set_screen(480, 90);
	client.initialize(false);

	client.test_wrapper_set_state(VirtualTerminalClient::StateMachineState::SendLoadVersion);
	update_auxiliary_client(client);

	EXPECT_FLOAT_EQ(2.4f, client.get_object_scale_factor(400));
	EXPECT_TRUE(client.test_wrapper_get_scaled_pool(0).empty());
	EXPECT_TRUE(client.send_change_size_command(400, 50, 20, true));
	EXPECT_EQ(ValuePair(120, 48), command_values(client.test_wrapper_take_queued_command(), 3));
}

namespace
{
	std::vector<std::uint8_t> slowPool;
	test_helpers::TestTimeSource *slowPoolClock = nullptr;
	constexpr std::uint32_t SLOW_POOL_MS_PER_CALL = 200;

	// Serves the pool like a slow medium would
	bool read_slow_pool(std::uint32_t, std::uint32_t bytesOffset, std::uint32_t numberOfBytesNeeded, std::uint8_t *chunkBuffer, void *)
	{
		memcpy(chunkBuffer, &slowPool[bytesOffset], numberOfBytesNeeded);
		slowPoolClock->simulate_delay_ms(SLOW_POOL_MS_PER_CALL);
		return true;
	}
} // namespace

// Reading the pools for the factors can take longer than Send Load Version may wait for the VT,
// with a large pool served byte by byte through the data callback. That time doesn't count.
TEST_F(VirtualTerminalTest, AutoScaledCommandsAfterTheVtLoadsAPoolThatIsSlowToRead)
{
	AuxiliaryTestCAN can(time_source);
	DerivedTestVTClient client(can.partner, can.ecu);

	slowPool.clear();
	append_output_rectangle(slowPool, 400);
	append_data_mask(slowPool, 500, { 400 });
	slowPoolClock = &time_source;
	ASSERT_GT(slowPool.size() * SLOW_POOL_MS_PER_CALL, 3000u); // Longer than VT_STATUS_TIMEOUT_MS
	client.register_object_pool_data_chunk_callback(0, static_cast<std::uint32_t>(slowPool.size()), read_slow_pool, "TEST");
	client.set_object_pool_scaling(0, 200, 60);
	client.test_wrapper_set_supported_fonts(0xFF, 0xFF);
	client.test_wrapper_set_screen(480, 90);
	client.initialize(false);

	client.test_wrapper_set_state(VirtualTerminalClient::StateMachineState::SendLoadVersion);
	update_auxiliary_client(client);

	EXPECT_EQ(VirtualTerminalClient::StateMachineState::WaitForLoadVersionResponse, client.get_state());
	EXPECT_FLOAT_EQ(2.4f, client.get_object_scale_factor(400));
	slowPoolClock = nullptr;
}

// A pool whose last object claims more bytes than are left ends the search there, instead of
// reading past the end of the pool.
TEST_F(VirtualTerminalTest, AutoScaledCommandsAfterTheVtLoadsATruncatedPool)
{
	AuxiliaryTestCAN can(time_source);
	DerivedTestVTClient client(can.partner, can.ecu);

	std::vector<std::uint8_t> pool;
	append_output_rectangle(pool, 400);
	append_u16(pool, 500);
	pool.push_back(static_cast<std::uint8_t>(VirtualTerminalObjectType::DataMask));
	pool.push_back(0); // Background colour
	append_u16(pool, 0xFFFF); // No soft key mask
	pool.push_back(2); // Number of objects, which are missing
	pool.push_back(0); // Number of macros
	client.set_object_pool(0, &pool, "TEST");
	client.set_object_pool_scaling(0, 200, 60);
	client.test_wrapper_set_supported_fonts(0xFF, 0xFF);
	client.test_wrapper_set_screen(480, 90);
	client.initialize(false);

	client.test_wrapper_set_state(VirtualTerminalClient::StateMachineState::SendLoadVersion);
	update_auxiliary_client(client);

	EXPECT_FLOAT_EQ(2.4f, client.get_object_scale_factor(400));
	EXPECT_FLOAT_EQ(1.0f, client.get_object_scale_factor(500));
}

// Both ways a command reaches the bus scale it: from the queue once connected, and straight away
// when sent while connected.
TEST_F(VirtualTerminalTest, AutoScaledCommandsAreScaledOnTheBus)
{
	AuxiliaryTestCAN can(time_source);
	DerivedTestVTClient client(can.partner, can.ecu);

	std::vector<std::uint8_t> pool;
	append_output_rectangle(pool, 400);
	append_data_mask(pool, 500, { 400 });
	client.set_object_pool(0, &pool);
	client.set_object_pool_scaling(0, 200, 60);
	client.test_wrapper_set_supported_fonts(0xFF, 0xFF);
	client.test_wrapper_set_screen(480, 90);
	client.initialize(false);
	ASSERT_TRUE(client.test_wrapper_scale_object_pools());
	auxiliary_frames(can.vt);

	// The Change Size commands sent on the bus since the last call
	auto sent_change_sizes = [&can]() {
		std::vector<std::vector<std::uint8_t>> commands;
		for (const auto &frame : auxiliary_frames(can.vt))
		{
			if ((CANIdentifier(frame.identifier).get_parameter_group_number() == 0xE700) && (frame.data[0] == 0xA6))
			{
				commands.emplace_back(frame.data, frame.data + frame.dataLength);
			}
		}
		return commands;
	};

	// Queued while not connected, then sent from the queue
	EXPECT_TRUE(client.send_change_size_command(400, 50, 20, true));
	EXPECT_TRUE(sent_change_sizes().empty());
	client.test_wrapper_set_state(VirtualTerminalClient::StateMachineState::Connected);
	client.test_wrapper_process_command_queue();
	auto commands = sent_change_sizes();
	ASSERT_EQ(1u, commands.size());
	EXPECT_EQ(ValuePair(120, 48), command_values(commands.front(), 3));

	// Once the VT has answered, a command sent while connected goes out straight away
	CANNetworkManager::CANNetwork.process_receive_can_message_frame(test_helpers::create_message_frame(
	  6, 0xE600, can.ecu, can.partner, { 0xA6, 0x90, 0x01, 0, 0xFF, 0xFF, 0xFF, 0xFF }));
	CANNetworkManager::CANNetwork.update();
	EXPECT_TRUE(client.send_change_size_command(400, 60, 10, true));
	commands = sent_change_sizes();
	ASSERT_EQ(1u, commands.size());
	EXPECT_EQ(ValuePair(144, 24), command_values(commands.front(), 3));
}

// The shared rectangle has one size, but each parent positions it in its own coordinate system.
TEST_F(VirtualTerminalTest, AutoScaledCommandsUseTheWorkingSetFactorForSharedObjects)
{
	DerivedTestVTClient clientUnderTest(nullptr, nullptr);

	std::vector<std::uint8_t> pool;
	append_working_set(pool, 1, 500, 400);
	append_output_rectangle(pool, 400);
	append_animation(pool, 600, 400);
	append_data_mask(pool, 500, { 400, 600 });
	clientUnderTest.set_object_pool(0, &pool);
	clientUnderTest.set_object_pool_scaling(0, 200, 60);
	clientUnderTest.test_wrapper_set_supported_fonts(0xFF, 0xFF);
	clientUnderTest.test_wrapper_set_screen(480, 90);
	ASSERT_TRUE(clientUnderTest.test_wrapper_scale_object_pools());

	EXPECT_FLOAT_EQ(1.5f, clientUnderTest.get_object_scale_factor(1));
	EXPECT_FLOAT_EQ(2.4f, clientUnderTest.get_object_scale_factor(600));
	EXPECT_FLOAT_EQ(1.5f, clientUnderTest.get_object_scale_factor(400));

	EXPECT_TRUE(clientUnderTest.send_change_size_command(400, 50, 20, true));
	EXPECT_EQ(ValuePair(75, 30), command_values(clientUnderTest.test_wrapper_take_queued_command(), 3));
	EXPECT_TRUE(clientUnderTest.send_change_child_position(400, 1, 10, 20, true));
	EXPECT_EQ(ValuePair(15, 30), command_values(clientUnderTest.test_wrapper_take_queued_command(), 5));
	EXPECT_TRUE(clientUnderTest.send_change_size_command(600, 50, 20, true));
	EXPECT_EQ(ValuePair(120, 48), command_values(clientUnderTest.test_wrapper_take_queued_command(), 3));
	EXPECT_TRUE(clientUnderTest.send_change_child_position(400, 600, 10, 20, true));
	EXPECT_EQ(ValuePair(24, 48), command_values(clientUnderTest.test_wrapper_take_queued_command(), 5));
}

// Below a factor of 1, a size above 0 stays at least 1 px: 0 hides the object (F.18), and a Change
// Polygon Scale to 0 would collapse its points. 0 itself stays 0, and coordinates may become 0.
TEST_F(VirtualTerminalTest, AutoScaledCommandsKeepSizesAboveZero)
{
	DerivedTestVTClient clientUnderTest(nullptr, nullptr);

	std::vector<std::uint8_t> pool;
	append_output_rectangle(pool, 400);
	append_output_line(pool, 401);
	append_output_polygon(pool, 402);
	append_data_mask(pool, 500, { 400, 401, 402 });
	clientUnderTest.set_object_pool(0, &pool);
	clientUnderTest.set_object_pool_scaling(0, 480, 90);
	clientUnderTest.test_wrapper_set_supported_fonts(0xFF, 0xFF);
	clientUnderTest.test_wrapper_set_screen(200, 60); // Factor 0.4167
	ASSERT_TRUE(clientUnderTest.test_wrapper_scale_object_pools());

	EXPECT_TRUE(clientUnderTest.send_change_size_command(400, 2, 0, true));
	EXPECT_EQ(ValuePair(1, 0), command_values(clientUnderTest.test_wrapper_take_queued_command(), 3));
	EXPECT_TRUE(clientUnderTest.send_change_endpoint(401, 0, 2, VirtualTerminalClient::LineDirection::TopLeftToBottomRightOfEnclosingVirtualRectangle, true));
	EXPECT_EQ(ValuePair(0, 1), command_values(clientUnderTest.test_wrapper_take_queued_command(), 3));
	EXPECT_TRUE(clientUnderTest.send_change_polygon_scale(402, 1, 2, true));
	EXPECT_EQ(ValuePair(1, 1), command_values(clientUnderTest.test_wrapper_take_queued_command(), 3));
	EXPECT_TRUE(clientUnderTest.send_change_polygon_point(402, 1, 2, 24, true));
	EXPECT_EQ(ValuePair(0, 10), command_values(clientUnderTest.test_wrapper_take_queued_command(), 4));

	// A relative move of 1 px truncates to no move: send_change_child_location() says so
	EXPECT_TRUE(clientUnderTest.send_change_child_location(400, 500, 127 + 1, 127 - 10, true));
	const std::vector<std::uint8_t> command = clientUnderTest.test_wrapper_take_queued_command();
	ASSERT_EQ(8u, command.size());
	EXPECT_EQ(127, command[5]);
	EXPECT_EQ(127 - 4, command[6]);
}

// Autoscaling scales an Input Boolean's width (ResizeInputBoolean), so a Change Size on one is
// scaled too: otherwise a 30 px box uploaded at 72 px would shrink back to 30 px.
TEST_F(VirtualTerminalTest, AutoScaledCommandsScaleInputBooleansLikeTheUpload)
{
	DerivedTestVTClient clientUnderTest(nullptr, nullptr);

	std::vector<std::uint8_t> pool;
	append_u16(pool, 700);
	pool.push_back(static_cast<std::uint8_t>(VirtualTerminalObjectType::InputBoolean));
	pool.push_back(0); // Background colour
	append_u16(pool, 30); // Width
	append_u16(pool, 0xFFFF); // No foreground colour
	append_u16(pool, 0xFFFF); // No variable reference
	pool.push_back(0); // Value
	pool.push_back(1); // Enabled
	pool.push_back(0); // Number of macros
	append_data_mask(pool, 500, { 700 });
	clientUnderTest.set_object_pool(0, &pool);
	clientUnderTest.set_object_pool_scaling(0, 200, 60);
	clientUnderTest.test_wrapper_set_supported_fonts(0xFF, 0xFF);
	clientUnderTest.test_wrapper_set_screen(480, 90);
	ASSERT_TRUE(clientUnderTest.test_wrapper_scale_object_pools());

	const std::vector<std::uint8_t> &scaled = clientUnderTest.test_wrapper_get_scaled_pool(0);
	ASSERT_GE(scaled.size(), 6u);
	EXPECT_EQ(72, scaled[4] | (scaled[5] << 8));
	EXPECT_FLOAT_EQ(2.4f, clientUnderTest.get_object_scale_factor(700));
	EXPECT_TRUE(clientUnderTest.send_change_size_command(700, 30, 30, true));
	EXPECT_EQ(ValuePair(72, 72), command_values(clientUnderTest.test_wrapper_take_queued_command(), 3));
}

// When pools share an object ID, the VT keeps the object it got last (4.6.10.3), so its pool's factor applies
TEST_F(VirtualTerminalTest, AutoScaledCommandsUseTheLastPoolWithTheObject)
{
	DerivedTestVTClient clientUnderTest(nullptr, nullptr);

	std::vector<std::uint8_t> firstPool;
	append_output_rectangle(firstPool, 410);
	append_output_rectangle(firstPool, 411);
	std::vector<std::uint8_t> secondPool;
	append_output_rectangle(secondPool, 410);
	std::vector<std::uint8_t> unscaledPool;
	append_output_rectangle(unscaledPool, 411);

	clientUnderTest.set_object_pool(0, &firstPool);
	clientUnderTest.set_object_pool_scaling(0, 200, 60);
	clientUnderTest.set_object_pool(1, &secondPool);
	clientUnderTest.set_object_pool_scaling(1, 240, 60);
	clientUnderTest.set_object_pool(2, &unscaledPool);
	clientUnderTest.test_wrapper_set_supported_fonts(0xFF, 0xFF);
	clientUnderTest.test_wrapper_set_screen(480, 90);
	ASSERT_TRUE(clientUnderTest.test_wrapper_scale_object_pools());

	EXPECT_FLOAT_EQ(2.0f, clientUnderTest.get_object_scale_factor(410));
	EXPECT_FLOAT_EQ(1.0f, clientUnderTest.get_object_scale_factor(411));
}

TEST_F(VirtualTerminalTest, FontRemapping)
{
	DerivedTestVTClient clientUnderTest(nullptr, nullptr);

	// Check some easy 50% scaling cases
	EXPECT_EQ(clientUnderTest.test_wrapper_remap_font_to_scale(VirtualTerminalClient::FontSize::Size128x128, 0.5f), VirtualTerminalClient::FontSize::Size64x64);
	EXPECT_EQ(clientUnderTest.test_wrapper_remap_font_to_scale(VirtualTerminalClient::FontSize::Size64x64, 0.5f), VirtualTerminalClient::FontSize::Size32x32);
	EXPECT_EQ(clientUnderTest.test_wrapper_remap_font_to_scale(VirtualTerminalClient::FontSize::Size32x32, 0.5f), VirtualTerminalClient::FontSize::Size16x16);
	EXPECT_EQ(clientUnderTest.test_wrapper_remap_font_to_scale(VirtualTerminalClient::FontSize::Size16x16, 0.5f), VirtualTerminalClient::FontSize::Size8x8);

	// Ensure the floor of font sizes is 6x8
	EXPECT_EQ(clientUnderTest.test_wrapper_remap_font_to_scale(VirtualTerminalClient::FontSize::Size16x16, 0.00005f), VirtualTerminalClient::FontSize::Size6x8);
	EXPECT_EQ(clientUnderTest.test_wrapper_remap_font_to_scale(VirtualTerminalClient::FontSize::Size6x8, 0.00005f), VirtualTerminalClient::FontSize::Size6x8);

	// Check 75% scaling
	EXPECT_EQ(clientUnderTest.test_wrapper_remap_font_to_scale(VirtualTerminalClient::FontSize::Size128x192, 0.75f), VirtualTerminalClient::FontSize::Size96x128);

	// Check some easy 200% scaling cases
	EXPECT_EQ(clientUnderTest.test_wrapper_remap_font_to_scale(VirtualTerminalClient::FontSize::Size8x8, 2.0f), VirtualTerminalClient::FontSize::Size16x16);
	EXPECT_EQ(clientUnderTest.test_wrapper_remap_font_to_scale(VirtualTerminalClient::FontSize::Size16x16, 2.0f), VirtualTerminalClient::FontSize::Size32x32);
	EXPECT_EQ(clientUnderTest.test_wrapper_remap_font_to_scale(VirtualTerminalClient::FontSize::Size32x32, 2.0f), VirtualTerminalClient::FontSize::Size64x64);
	EXPECT_EQ(clientUnderTest.test_wrapper_remap_font_to_scale(VirtualTerminalClient::FontSize::Size64x64, 2.0f), VirtualTerminalClient::FontSize::Size128x128);

	// Ensure the size is capped at 196x128
	EXPECT_EQ(clientUnderTest.test_wrapper_remap_font_to_scale(VirtualTerminalClient::FontSize::Size32x32, 800.0f), VirtualTerminalClient::FontSize::Size128x192);

	// Check some partial upscaling
	EXPECT_EQ(clientUnderTest.test_wrapper_remap_font_to_scale(VirtualTerminalClient::FontSize::Size16x16, 1.5f), VirtualTerminalClient::FontSize::Size16x24);

	// Set and test supported Fonts
	clientUnderTest.test_wrapper_set_supported_fonts(0x55, 0x55); // 0x55 = 01010101

	// Small fonts
	EXPECT_EQ(true, clientUnderTest.get_font_size_supported(VirtualTerminalClient::FontSize::Size6x8));
	EXPECT_EQ(true, clientUnderTest.get_font_size_supported(VirtualTerminalClient::FontSize::Size8x8));
	EXPECT_EQ(false, clientUnderTest.get_font_size_supported(VirtualTerminalClient::FontSize::Size8x12));
	EXPECT_EQ(true, clientUnderTest.get_font_size_supported(VirtualTerminalClient::FontSize::Size12x16));
	EXPECT_EQ(false, clientUnderTest.get_font_size_supported(VirtualTerminalClient::FontSize::Size16x16));
	EXPECT_EQ(true, clientUnderTest.get_font_size_supported(VirtualTerminalClient::FontSize::Size16x24));
	EXPECT_EQ(false, clientUnderTest.get_font_size_supported(VirtualTerminalClient::FontSize::Size24x32));
	EXPECT_EQ(true, clientUnderTest.get_font_size_supported(VirtualTerminalClient::FontSize::Size32x32));

	// Large fonts
	EXPECT_EQ(true, clientUnderTest.get_font_size_supported(VirtualTerminalClient::FontSize::Size32x48));
	EXPECT_EQ(false, clientUnderTest.get_font_size_supported(VirtualTerminalClient::FontSize::Size48x64));
	EXPECT_EQ(true, clientUnderTest.get_font_size_supported(VirtualTerminalClient::FontSize::Size64x64));
	EXPECT_EQ(false, clientUnderTest.get_font_size_supported(VirtualTerminalClient::FontSize::Size64x96));
	EXPECT_EQ(true, clientUnderTest.get_font_size_supported(VirtualTerminalClient::FontSize::Size96x128));
	EXPECT_EQ(false, clientUnderTest.get_font_size_supported(VirtualTerminalClient::FontSize::Size128x128));
	EXPECT_EQ(true, clientUnderTest.get_font_size_supported(VirtualTerminalClient::FontSize::Size128x192));

	// Remapping to the available fonts
	EXPECT_EQ(VirtualTerminalClient::FontSize::Size6x8, clientUnderTest.test_wrapper_get_font_or_next_smallest_font((VirtualTerminalClient::FontSize::Size6x8)));
	EXPECT_EQ(VirtualTerminalClient::FontSize::Size8x8, clientUnderTest.test_wrapper_get_font_or_next_smallest_font((VirtualTerminalClient::FontSize::Size8x8)));
	EXPECT_EQ(VirtualTerminalClient::FontSize::Size8x8, clientUnderTest.test_wrapper_get_font_or_next_smallest_font((VirtualTerminalClient::FontSize::Size8x12)));
	EXPECT_EQ(VirtualTerminalClient::FontSize::Size12x16, clientUnderTest.test_wrapper_get_font_or_next_smallest_font((VirtualTerminalClient::FontSize::Size12x16)));
	EXPECT_EQ(VirtualTerminalClient::FontSize::Size12x16, clientUnderTest.test_wrapper_get_font_or_next_smallest_font((VirtualTerminalClient::FontSize::Size16x16)));
	EXPECT_EQ(VirtualTerminalClient::FontSize::Size16x24, clientUnderTest.test_wrapper_get_font_or_next_smallest_font((VirtualTerminalClient::FontSize::Size16x24)));
	EXPECT_EQ(VirtualTerminalClient::FontSize::Size16x24, clientUnderTest.test_wrapper_get_font_or_next_smallest_font((VirtualTerminalClient::FontSize::Size24x32)));
	EXPECT_EQ(VirtualTerminalClient::FontSize::Size32x32, clientUnderTest.test_wrapper_get_font_or_next_smallest_font((VirtualTerminalClient::FontSize::Size32x32)));
	EXPECT_EQ(VirtualTerminalClient::FontSize::Size32x48, clientUnderTest.test_wrapper_get_font_or_next_smallest_font(VirtualTerminalClient::FontSize::Size32x48));
	EXPECT_EQ(VirtualTerminalClient::FontSize::Size32x48, clientUnderTest.test_wrapper_get_font_or_next_smallest_font(VirtualTerminalClient::FontSize::Size48x64));
	EXPECT_EQ(VirtualTerminalClient::FontSize::Size64x64, clientUnderTest.test_wrapper_get_font_or_next_smallest_font(VirtualTerminalClient::FontSize::Size64x64));
	EXPECT_EQ(VirtualTerminalClient::FontSize::Size64x64, clientUnderTest.test_wrapper_get_font_or_next_smallest_font(VirtualTerminalClient::FontSize::Size64x96));
	EXPECT_EQ(VirtualTerminalClient::FontSize::Size96x128, clientUnderTest.test_wrapper_get_font_or_next_smallest_font(VirtualTerminalClient::FontSize::Size96x128));
	EXPECT_EQ(VirtualTerminalClient::FontSize::Size96x128, clientUnderTest.test_wrapper_get_font_or_next_smallest_font(VirtualTerminalClient::FontSize::Size128x128));
	EXPECT_EQ(VirtualTerminalClient::FontSize::Size128x192, clientUnderTest.test_wrapper_get_font_or_next_smallest_font(VirtualTerminalClient::FontSize::Size128x192));

	clientUnderTest.test_wrapper_set_supported_fonts(0xAA, 0xAA); // 0xAA = 10101010
	// Small fonts
	EXPECT_EQ(true, clientUnderTest.get_font_size_supported(VirtualTerminalClient::FontSize::Size6x8));
	EXPECT_EQ(false, clientUnderTest.get_font_size_supported(VirtualTerminalClient::FontSize::Size8x8));
	EXPECT_EQ(true, clientUnderTest.get_font_size_supported(VirtualTerminalClient::FontSize::Size8x12));
	EXPECT_EQ(false, clientUnderTest.get_font_size_supported(VirtualTerminalClient::FontSize::Size12x16));
	EXPECT_EQ(true, clientUnderTest.get_font_size_supported(VirtualTerminalClient::FontSize::Size16x16));
	EXPECT_EQ(false, clientUnderTest.get_font_size_supported(VirtualTerminalClient::FontSize::Size16x24));
	EXPECT_EQ(true, clientUnderTest.get_font_size_supported(VirtualTerminalClient::FontSize::Size24x32));
	EXPECT_EQ(false, clientUnderTest.get_font_size_supported(VirtualTerminalClient::FontSize::Size32x32));

	// Large fonts
	EXPECT_EQ(false, clientUnderTest.get_font_size_supported(VirtualTerminalClient::FontSize::Size32x48));
	EXPECT_EQ(true, clientUnderTest.get_font_size_supported(VirtualTerminalClient::FontSize::Size48x64));
	EXPECT_EQ(false, clientUnderTest.get_font_size_supported(VirtualTerminalClient::FontSize::Size64x64));
	EXPECT_EQ(true, clientUnderTest.get_font_size_supported(VirtualTerminalClient::FontSize::Size64x96));
	EXPECT_EQ(false, clientUnderTest.get_font_size_supported(VirtualTerminalClient::FontSize::Size96x128));
	EXPECT_EQ(true, clientUnderTest.get_font_size_supported(VirtualTerminalClient::FontSize::Size128x128));
	EXPECT_EQ(false, clientUnderTest.get_font_size_supported(VirtualTerminalClient::FontSize::Size128x192));

	// Remapping to the available fonts
	EXPECT_EQ(VirtualTerminalClient::FontSize::Size6x8, clientUnderTest.test_wrapper_get_font_or_next_smallest_font((VirtualTerminalClient::FontSize::Size6x8)));
	EXPECT_EQ(VirtualTerminalClient::FontSize::Size6x8, clientUnderTest.test_wrapper_get_font_or_next_smallest_font((VirtualTerminalClient::FontSize::Size8x8)));
	EXPECT_EQ(VirtualTerminalClient::FontSize::Size8x12, clientUnderTest.test_wrapper_get_font_or_next_smallest_font((VirtualTerminalClient::FontSize::Size8x12)));
	EXPECT_EQ(VirtualTerminalClient::FontSize::Size8x12, clientUnderTest.test_wrapper_get_font_or_next_smallest_font((VirtualTerminalClient::FontSize::Size12x16)));
	EXPECT_EQ(VirtualTerminalClient::FontSize::Size16x16, clientUnderTest.test_wrapper_get_font_or_next_smallest_font((VirtualTerminalClient::FontSize::Size16x16)));
	EXPECT_EQ(VirtualTerminalClient::FontSize::Size16x16, clientUnderTest.test_wrapper_get_font_or_next_smallest_font((VirtualTerminalClient::FontSize::Size16x24)));
	EXPECT_EQ(VirtualTerminalClient::FontSize::Size24x32, clientUnderTest.test_wrapper_get_font_or_next_smallest_font((VirtualTerminalClient::FontSize::Size24x32)));
	EXPECT_EQ(VirtualTerminalClient::FontSize::Size24x32, clientUnderTest.test_wrapper_get_font_or_next_smallest_font((VirtualTerminalClient::FontSize::Size32x32)));
	EXPECT_EQ(VirtualTerminalClient::FontSize::Size24x32, clientUnderTest.test_wrapper_get_font_or_next_smallest_font((VirtualTerminalClient::FontSize::Size32x48)));
	EXPECT_EQ(VirtualTerminalClient::FontSize::Size48x64, clientUnderTest.test_wrapper_get_font_or_next_smallest_font(VirtualTerminalClient::FontSize::Size48x64));
	EXPECT_EQ(VirtualTerminalClient::FontSize::Size48x64, clientUnderTest.test_wrapper_get_font_or_next_smallest_font(VirtualTerminalClient::FontSize::Size64x64));
	EXPECT_EQ(VirtualTerminalClient::FontSize::Size64x96, clientUnderTest.test_wrapper_get_font_or_next_smallest_font(VirtualTerminalClient::FontSize::Size64x96));
	EXPECT_EQ(VirtualTerminalClient::FontSize::Size64x96, clientUnderTest.test_wrapper_get_font_or_next_smallest_font(VirtualTerminalClient::FontSize::Size96x128));
	EXPECT_EQ(VirtualTerminalClient::FontSize::Size128x128, clientUnderTest.test_wrapper_get_font_or_next_smallest_font(VirtualTerminalClient::FontSize::Size128x128));
	EXPECT_EQ(VirtualTerminalClient::FontSize::Size128x128, clientUnderTest.test_wrapper_get_font_or_next_smallest_font(VirtualTerminalClient::FontSize::Size128x192));

	// It doesn't really make sense to test the hardcoded scales against the same arbitrary boundaries I made up, so just loop through all remappings.
	// If we discover good scale factors from real testing we can add them here instead.
	for (std::uint8_t i = 0; i <= static_cast<std::uint8_t>(VirtualTerminalClient::FontSize::Size128x192); i++)
	{
		for (float j = 0.0f; j <= 24.0f; j += 0.05f)
		{
			clientUnderTest.test_wrapper_remap_font_to_scale(static_cast<VirtualTerminalClient::FontSize>(i), j);
		}
	}
}

// Each font style is one bit of the font styles the VT reports. The check used to AND the style's
// number with the bitfield instead of its bit, so Bold was never supported and the rest were wrong.
TEST_F(VirtualTerminalTest, FontStyleSupport)
{
	DerivedTestVTClient clientUnderTest(nullptr, nullptr);

	clientUnderTest.test_wrapper_set_supported_font_styles(0x81); // Bold and proportional
	EXPECT_TRUE(clientUnderTest.get_font_style_supported(VirtualTerminalClient::FontStyleBits::Bold));
	EXPECT_TRUE(clientUnderTest.get_font_style_supported(VirtualTerminalClient::FontStyleBits::ProportionalFontRendering));
	EXPECT_FALSE(clientUnderTest.get_font_style_supported(VirtualTerminalClient::FontStyleBits::CrossedOut));
	EXPECT_FALSE(clientUnderTest.get_font_style_supported(VirtualTerminalClient::FontStyleBits::Underlined));
	EXPECT_FALSE(clientUnderTest.get_font_style_supported(VirtualTerminalClient::FontStyleBits::Italic));
	EXPECT_FALSE(clientUnderTest.get_font_style_supported(VirtualTerminalClient::FontStyleBits::FlashingHidden));

	clientUnderTest.test_wrapper_set_supported_font_styles(0x08); // Italic only
	EXPECT_TRUE(clientUnderTest.get_font_style_supported(VirtualTerminalClient::FontStyleBits::Italic));
	EXPECT_FALSE(clientUnderTest.get_font_style_supported(VirtualTerminalClient::FontStyleBits::Bold));
	EXPECT_FALSE(clientUnderTest.get_font_style_supported(VirtualTerminalClient::FontStyleBits::ProportionalFontRendering));
}

// The fallback keeps stepping down until it finds a font the VT has. It used to step down from
// the original font every time, so it never finished when neither that font nor the one below it was supported.
TEST_F(VirtualTerminalTest, FontFallbackSkipsSeveralUnsupportedFonts)
{
	DerivedTestVTClient clientUnderTest(nullptr, nullptr);

	clientUnderTest.test_wrapper_set_supported_fonts(0x00, 0x00); // Only 6x8, which has no bit
	EXPECT_EQ(VirtualTerminalClient::FontSize::Size6x8, clientUnderTest.test_wrapper_get_font_or_next_smallest_font(VirtualTerminalClient::FontSize::Size32x32));
	EXPECT_EQ(VirtualTerminalClient::FontSize::Size6x8, clientUnderTest.test_wrapper_get_font_or_next_smallest_font(VirtualTerminalClient::FontSize::Size128x192));

	clientUnderTest.test_wrapper_set_supported_fonts(0x20, 0x00); // 6x8 and 24x32
	EXPECT_EQ(VirtualTerminalClient::FontSize::Size24x32, clientUnderTest.test_wrapper_get_font_or_next_smallest_font(VirtualTerminalClient::FontSize::Size128x192));
	EXPECT_EQ(VirtualTerminalClient::FontSize::Size6x8, clientUnderTest.test_wrapper_get_font_or_next_smallest_font(VirtualTerminalClient::FontSize::Size16x24));
}

// With the proportional style bit set, the font size is a height in pixels from 8 up to the height
// of the VT's largest font, so it is scaled as a height instead of being looked up as a FontSize.
TEST_F(VirtualTerminalTest, ResizeProportionalFontAttributes)
{
	DerivedTestVTClient clientUnderTest(nullptr, nullptr);
	clientUnderTest.test_wrapper_set_supported_fonts(0xFF, 0x00); // Largest font is 32x32

	auto scaledHeight = [&](std::uint8_t height, float scaleFactor) {
		std::uint8_t testObject[] = { 0x01, 0x00, static_cast<std::uint8_t>(VirtualTerminalObjectType::FontAttributes), 0x00, height, 0x00, 0x80, 0x00 };
		EXPECT_TRUE(clientUnderTest.test_wrapper_resize_object(testObject, scaleFactor, VirtualTerminalObjectType::FontAttributes));
		return testObject[4];
	};

	EXPECT_EQ(30, scaledHeight(20, 1.5f));
	EXPECT_EQ(20, scaledHeight(20, 1.0f));
	EXPECT_EQ(10, scaledHeight(20, 0.5f));
	EXPECT_EQ(32, scaledHeight(20, 2.0f));
	EXPECT_EQ(8, scaledHeight(20, 0.25f));

	clientUnderTest.test_wrapper_set_supported_fonts(0x01, 0x40); // Largest font is 128x192
	EXPECT_EQ(192, scaledHeight(100, 4.0f));
}

TEST_F(VirtualTerminalTest, ResizeOutputArchedBarGraph)
{
	constexpr std::uint16_t testWidth = 200;
	constexpr std::uint16_t testHeight = 100;
	std::uint8_t testObject[] = {
		0x00,
		0x01,
		0x13,
		testWidth & 0xFF,
		(testWidth >> 8),
		testHeight & 0xFF,
		(testHeight >> 8),
		0x07,
		0x00,
		0x03,
		0x00,
		0xB4,
		0x30,
		0x00,
		0x00,
		0x00,
		0xFF,
		0x00,
		0xFF,
		0xFF,
		0x00,
		0x00,
		0xFF,
		0xFF,
		0x10,
		0x00,
		0x00
	};

	DerivedTestVTClient clientUnderTest(nullptr, nullptr);

	EXPECT_EQ(true, clientUnderTest.test_wrapper_resize_object(testObject, 0.5f, VirtualTerminalObjectType::OutputArchedBarGraph));
	EXPECT_EQ(testWidth / 2, static_cast<std::uint16_t>(testObject[3]) | (static_cast<std::uint16_t>(testObject[4]) << 8));
	EXPECT_EQ(testHeight / 2, static_cast<std::uint16_t>(testObject[5]) | (static_cast<std::uint16_t>(testObject[6]) << 8));

	EXPECT_EQ(true, clientUnderTest.test_wrapper_resize_object(testObject, 2.0f, VirtualTerminalObjectType::OutputArchedBarGraph));
	EXPECT_EQ(testWidth, static_cast<std::uint16_t>(testObject[3]) | (static_cast<std::uint16_t>(testObject[4]) << 8));
	EXPECT_EQ(testHeight, static_cast<std::uint16_t>(testObject[5]) | (static_cast<std::uint16_t>(testObject[6]) << 8));
}

TEST_F(VirtualTerminalTest, ResizeOutputLinearBarGraph)
{
	constexpr std::uint16_t testWidth = 200;
	constexpr std::uint16_t testHeight = 100;
	std::uint8_t testObject[] = {
		0x00,
		0x01,
		0x12,
		testWidth & 0xFF,
		(testWidth >> 8),
		testHeight & 0xFF,
		(testHeight >> 8),
		0x07,
		0x00,
		0x03,
		0x00,
		0xB4,
		0x30,
		0x00,
		0x00,
		0x00,
		0xFF,
		0x00,
		0xFF,
		0xFF,
		0x00,
		0x00,
		0xFF,
		0x00
	};

	DerivedTestVTClient clientUnderTest(nullptr, nullptr);

	EXPECT_EQ(true, clientUnderTest.test_wrapper_resize_object(testObject, 0.5f, VirtualTerminalObjectType::OutputLinearBarGraph));
	EXPECT_EQ(testWidth / 2, static_cast<std::uint16_t>(testObject[3]) | (static_cast<std::uint16_t>(testObject[4]) << 8));
	EXPECT_EQ(testHeight / 2, static_cast<std::uint16_t>(testObject[5]) | (static_cast<std::uint16_t>(testObject[6]) << 8));

	EXPECT_EQ(true, clientUnderTest.test_wrapper_resize_object(testObject, 2.0f, VirtualTerminalObjectType::OutputLinearBarGraph));
	EXPECT_EQ(testWidth, static_cast<std::uint16_t>(testObject[3]) | (static_cast<std::uint16_t>(testObject[4]) << 8));
	EXPECT_EQ(testHeight, static_cast<std::uint16_t>(testObject[5]) | (static_cast<std::uint16_t>(testObject[6]) << 8));
}

TEST_F(VirtualTerminalTest, ResizeOutputMeter)
{
	constexpr std::uint16_t testWidth = 200;
	std::uint8_t testObject[] = {
		0x00,
		0x01,
		0x11,
		testWidth & 0xFF,
		(testWidth >> 8),
		0x00,
		0x00,
		0x07,
		0x00,
		0x03,
		0x00,
		0xB4,
		0x30,
		0x00,
		0x00,
		0x00,
		0xFF,
		0x00,
		0xFF,
		0xFF,
		0x00
	};

	DerivedTestVTClient clientUnderTest(nullptr, nullptr);

	EXPECT_EQ(true, clientUnderTest.test_wrapper_resize_object(testObject, 0.5f, VirtualTerminalObjectType::OutputMeter));
	EXPECT_EQ(testWidth / 2, static_cast<std::uint16_t>(testObject[3]) | (static_cast<std::uint16_t>(testObject[4]) << 8));

	EXPECT_EQ(true, clientUnderTest.test_wrapper_resize_object(testObject, 2.0f, VirtualTerminalObjectType::OutputMeter));
	EXPECT_EQ(testWidth, static_cast<std::uint16_t>(testObject[3]) | (static_cast<std::uint16_t>(testObject[4]) << 8));
}

TEST_F(VirtualTerminalTest, ResizeOutputPolygon)
{
	constexpr std::uint16_t testWidth = 200;
	constexpr std::uint16_t testHeight = 100;
	std::uint8_t testObject[] = {
		0x00,
		0x01,
		0x10,
		testWidth & 0xFF,
		(testWidth >> 8),
		testHeight & 0xFF,
		(testHeight >> 8),
		0xFF,
		0xFF,
		0xFF,
		0xFF,
		0xFF,
		0x00,
		0x00
	};

	DerivedTestVTClient clientUnderTest(nullptr, nullptr);

	EXPECT_EQ(true, clientUnderTest.test_wrapper_resize_object(testObject, 0.5f, VirtualTerminalObjectType::OutputPolygon));
	EXPECT_EQ(testWidth / 2, static_cast<std::uint16_t>(testObject[3]) | (static_cast<std::uint16_t>(testObject[4]) << 8));
	EXPECT_EQ(testHeight / 2, static_cast<std::uint16_t>(testObject[5]) | (static_cast<std::uint16_t>(testObject[6]) << 8));

	EXPECT_EQ(true, clientUnderTest.test_wrapper_resize_object(testObject, 2.0f, VirtualTerminalObjectType::OutputPolygon));
	EXPECT_EQ(testWidth, static_cast<std::uint16_t>(testObject[3]) | (static_cast<std::uint16_t>(testObject[4]) << 8));
	EXPECT_EQ(testHeight, static_cast<std::uint16_t>(testObject[5]) | (static_cast<std::uint16_t>(testObject[6]) << 8));
}

TEST_F(VirtualTerminalTest, ResizeOutputEllipse)
{
	constexpr std::uint16_t testWidth = 200;
	constexpr std::uint16_t testHeight = 100;
	std::uint8_t testObject[] = {
		0x00,
		0x01,
		0x0F,
		0xFF,
		0xFF,
		testWidth & 0xFF,
		(testWidth >> 8),
		testHeight & 0xFF,
		(testHeight >> 8),
		0x00,
		0x00,
		0xFF,
		0xFF,
		0xFF,
		0x00
	};

	DerivedTestVTClient clientUnderTest(nullptr, nullptr);

	EXPECT_EQ(true, clientUnderTest.test_wrapper_resize_object(testObject, 0.5f, VirtualTerminalObjectType::OutputEllipse));
	EXPECT_EQ(testWidth / 2, static_cast<std::uint16_t>(testObject[5]) | (static_cast<std::uint16_t>(testObject[6]) << 8));
	EXPECT_EQ(testHeight / 2, static_cast<std::uint16_t>(testObject[7]) | (static_cast<std::uint16_t>(testObject[8]) << 8));

	EXPECT_EQ(true, clientUnderTest.test_wrapper_resize_object(testObject, 2.0f, VirtualTerminalObjectType::OutputEllipse));
	EXPECT_EQ(testWidth, static_cast<std::uint16_t>(testObject[5]) | (static_cast<std::uint16_t>(testObject[6]) << 8));
	EXPECT_EQ(testHeight, static_cast<std::uint16_t>(testObject[7]) | (static_cast<std::uint16_t>(testObject[8]) << 8));
}

TEST_F(VirtualTerminalTest, ResizeOutputLine)
{
	constexpr std::uint16_t testWidth = 200;
	constexpr std::uint16_t testHeight = 100;
	std::uint8_t testObject[] = {
		0x00,
		0x01,
		0x0D,
		0xFF,
		0xFF,
		testWidth & 0xFF,
		(testWidth >> 8),
		testHeight & 0xFF,
		(testHeight >> 8),
		0xFF,
		0xFF
	};

	DerivedTestVTClient clientUnderTest(nullptr, nullptr);

	EXPECT_EQ(true, clientUnderTest.test_wrapper_resize_object(testObject, 0.5f, VirtualTerminalObjectType::OutputLine));
	EXPECT_EQ(testWidth / 2, static_cast<std::uint16_t>(testObject[5]) | (static_cast<std::uint16_t>(testObject[6]) << 8));
	EXPECT_EQ(testHeight / 2, static_cast<std::uint16_t>(testObject[7]) | (static_cast<std::uint16_t>(testObject[8]) << 8));

	EXPECT_EQ(true, clientUnderTest.test_wrapper_resize_object(testObject, 2.0f, VirtualTerminalObjectType::OutputLine));
	EXPECT_EQ(testWidth, static_cast<std::uint16_t>(testObject[5]) | (static_cast<std::uint16_t>(testObject[6]) << 8));
	EXPECT_EQ(testHeight, static_cast<std::uint16_t>(testObject[7]) | (static_cast<std::uint16_t>(testObject[8]) << 8));
}

TEST_F(VirtualTerminalTest, ResizeOutputList)
{
	constexpr std::uint16_t testWidth = 200;
	constexpr std::uint16_t testHeight = 100;
	std::uint8_t testObject[] = {
		0x00,
		0x01,
		0x25,
		testWidth & 0xFF,
		(testWidth >> 8),
		testHeight & 0xFF,
		(testHeight >> 8),
		0xFF,
		0xFF,
		0xFF,
		0x00,
		0x00,
		0x00,
		0x00
	};

	DerivedTestVTClient clientUnderTest(nullptr, nullptr);

	// Check object length
	EXPECT_EQ(12, clientUnderTest.test_wrapper_get_number_bytes_in_object(testObject, sizeof(testObject)));

	// Add a macro and re-check the length
	testObject[11] = 1;
	EXPECT_EQ(14, clientUnderTest.test_wrapper_get_number_bytes_in_object(testObject, sizeof(testObject)));

	// A full list of child objects runs past the end of this buffer
	testObject[10] = 255;
	EXPECT_EQ(0, clientUnderTest.test_wrapper_get_number_bytes_in_object(testObject, sizeof(testObject)));
	EXPECT_EQ(524, clientUnderTest.test_wrapper_get_number_bytes_in_object(testObject, 524));

	EXPECT_EQ(true, clientUnderTest.test_wrapper_resize_object(testObject, 0.5f, VirtualTerminalObjectType::OutputList));
	EXPECT_EQ(testWidth / 2, static_cast<std::uint16_t>(testObject[3]) | (static_cast<std::uint16_t>(testObject[4]) << 8));
	EXPECT_EQ(testHeight / 2, static_cast<std::uint16_t>(testObject[5]) | (static_cast<std::uint16_t>(testObject[6]) << 8));

	EXPECT_EQ(true, clientUnderTest.test_wrapper_resize_object(testObject, 2.0f, VirtualTerminalObjectType::OutputList));
	EXPECT_EQ(testWidth, static_cast<std::uint16_t>(testObject[3]) | (static_cast<std::uint16_t>(testObject[4]) << 8));
	EXPECT_EQ(testHeight, static_cast<std::uint16_t>(testObject[5]) | (static_cast<std::uint16_t>(testObject[6]) << 8));
}

// The child list of an Animation starts at byte 17, after the number of objects (15) and of macros (16)
TEST_F(VirtualTerminalTest, ResizeAnimation)
{
	std::vector<std::uint8_t> testObject;
	append_u16(testObject, 1);
	testObject.push_back(static_cast<std::uint8_t>(VirtualTerminalObjectType::Animation));
	append_u16(testObject, 50); // Width
	append_u16(testObject, 20); // Height
	append_u16(testObject, 100); // Refresh interval
	testObject.push_back(0); // Value
	testObject.push_back(1); // Enabled
	testObject.push_back(0); // First child index
	testObject.push_back(1); // Last child index
	testObject.push_back(0); // Default child index
	testObject.push_back(0); // Options
	testObject.push_back(2); // Number of object references
	testObject.push_back(1); // Number of macros
	append_u16(testObject, 0x1234);
	append_u16(testObject, 10); // X
	append_u16(testObject, static_cast<std::uint16_t>(-20)); // Y
	append_u16(testObject, 0x5678);
	append_u16(testObject, 100); // X
	append_u16(testObject, 20000); // Y, which doubled is more than a position can hold
	testObject.push_back(1); // Macro event
	testObject.push_back(7); // Macro ID

	DerivedTestVTClient clientUnderTest(nullptr, nullptr);
	EXPECT_TRUE(clientUnderTest.test_wrapper_get_is_object_scalable(VirtualTerminalObjectType::Animation));
	ASSERT_EQ(31u, clientUnderTest.test_wrapper_get_number_bytes_in_object(testObject.data(), static_cast<std::uint32_t>(testObject.size())));

	const std::vector<std::uint8_t> original = testObject;
	ASSERT_TRUE(clientUnderTest.test_wrapper_resize_object(testObject.data(), 2.0f, VirtualTerminalObjectType::Animation));

	auto value_at = [&testObject](std::size_t offset) {
		return static_cast<std::uint16_t>(testObject[offset] | (testObject[offset + 1] << 8));
	};
	EXPECT_EQ(100, value_at(3));
	EXPECT_EQ(40, value_at(5));
	EXPECT_EQ(0x1234, value_at(17));
	EXPECT_EQ(20, value_at(19));
	EXPECT_EQ(static_cast<std::uint16_t>(-40), value_at(21));
	EXPECT_EQ(0x5678, value_at(23));
	EXPECT_EQ(200, value_at(25));
	EXPECT_EQ(32767, value_at(27));

	// Nothing else changes: the refresh interval, the indexes, the counts and the macro
	EXPECT_TRUE(std::equal(original.begin() + 7, original.begin() + 17, testObject.begin() + 7));
	EXPECT_TRUE(std::equal(original.begin() + 29, original.end(), testObject.begin() + 29));
}

TEST_F(VirtualTerminalTest, ResizeInputBoolean)
{
	constexpr std::uint16_t testWidth = 50;
	std::uint8_t testObject[] = {
		0x00,
		0x01,
		0x07,
		0x00,
		testWidth & 0xFF,
		(testWidth >> 8),
		0xFF,
		0xFF,
		0xFF,
		0xFF,
		0x00,
		0x00,
		0x00,
		0x00,
		0x00
	};

	DerivedTestVTClient clientUnderTest(nullptr, nullptr);

	// Check object length
	EXPECT_EQ(13, clientUnderTest.test_wrapper_get_number_bytes_in_object(testObject, sizeof(testObject)));

	// Add a macro and re-check the length
	testObject[12] = 1;
	EXPECT_EQ(15, clientUnderTest.test_wrapper_get_number_bytes_in_object(testObject, sizeof(testObject)));

	// The width is the box's maximum width and height, which scales like any other size
	const std::vector<std::uint8_t> original(testObject, testObject + sizeof(testObject));
	EXPECT_EQ(true, clientUnderTest.test_wrapper_resize_object(testObject, 0.5f, VirtualTerminalObjectType::InputBoolean));
	EXPECT_EQ(testWidth / 2, static_cast<std::uint16_t>(testObject[4]) | (static_cast<std::uint16_t>(testObject[5]) << 8));

	EXPECT_EQ(true, clientUnderTest.test_wrapper_resize_object(testObject, 2.0f, VirtualTerminalObjectType::InputBoolean));
	EXPECT_EQ(testWidth, static_cast<std::uint16_t>(testObject[4]) | (static_cast<std::uint16_t>(testObject[5]) << 8));

	// Nothing else changes
	EXPECT_TRUE(std::equal(original.begin(), original.begin() + 4, testObject));
	EXPECT_TRUE(std::equal(original.begin() + 6, original.end(), testObject + 6));
}

// A checkbox drawn 30 px wide for a 200 px mask is uploaded 72 px wide to a 480 px mask, like the
// objects around it, instead of staying 30 px.
TEST_F(VirtualTerminalTest, AutoscalingScalesInputBooleans)
{
	DerivedTestVTClient clientUnderTest(nullptr, nullptr);

	std::vector<std::uint8_t> pool;
	append_u16(pool, 700);
	pool.push_back(static_cast<std::uint8_t>(VirtualTerminalObjectType::InputBoolean));
	pool.push_back(0); // Background colour
	append_u16(pool, 30); // Width
	append_u16(pool, 0xFFFF); // No foreground colour
	append_u16(pool, 0xFFFF); // No variable reference
	pool.push_back(0); // Value
	pool.push_back(1); // Enabled
	pool.push_back(0); // Number of macros
	append_output_string(pool, 701, 60, 0xFFFF);

	clientUnderTest.set_object_pool(0, &pool);
	clientUnderTest.set_object_pool_scaling(0, 200, 60);
	clientUnderTest.test_wrapper_set_supported_fonts(0xFF, 0xFF);
	clientUnderTest.test_wrapper_set_screen(480, 90);
	ASSERT_TRUE(clientUnderTest.test_wrapper_scale_object_pools());

	const std::vector<std::uint8_t> &scaled = clientUnderTest.test_wrapper_get_scaled_pool(0);
	ASSERT_GE(scaled.size(), 6u);
	EXPECT_EQ(72, scaled[4] | (scaled[5] << 8));
	EXPECT_EQ(144, width_of(scaled, 701, clientUnderTest));
}

TEST_F(VirtualTerminalTest, NumberBytesInExtendedInputAttributes)
{
	// clang-format off
	std::uint8_t testPool[] = {
		0xD2, 0x04, // Object ID 1234
		0x26, // Extended Input Attributes
		0x00, // Valid characters are listed
		0x02, // 2 code planes
		0x00, // Code plane 0
		0x03, // 3 ranges
		0x30, 0x00, 0x39, 0x00, // '0'..'9'
		0x41, 0x00, 0x5A, 0x00, // 'A'..'Z'
		0x61, 0x00, 0x7A, 0x00, // 'a'..'z'
		0x01, // Code plane 1
		0x02, // 2 ranges
		0x00, 0x00, 0xFF, 0x00,
		0x00, 0x01, 0xFF, 0x01,
		0xD3, 0x04, // Object ID 1235
		0x0E, // Output Rectangle
		0x00, 0x00, 0x64, 0x00, 0x32, 0x00, 0x00, 0xFF, 0xFF, 0x00
	};
	// clang-format on

	DerivedTestVTClient clientUnderTest(nullptr, nullptr);

	const std::uint32_t extendedInputAttributesSize = clientUnderTest.test_wrapper_get_number_bytes_in_object(testPool, sizeof(testPool));
	ASSERT_EQ(29, extendedInputAttributesSize);
	EXPECT_EQ(1235, testPool[extendedInputAttributesSize] | (testPool[extendedInputAttributesSize + 1] << 8));
	EXPECT_EQ(static_cast<std::uint8_t>(VirtualTerminalObjectType::OutputRectangle), testPool[extendedInputAttributesSize + 2]);
	EXPECT_EQ(13, clientUnderTest.test_wrapper_get_number_bytes_in_object(&testPool[extendedInputAttributesSize], sizeof(testPool) - extendedInputAttributesSize));

	// Cut off inside the second code plane's ranges, then inside its header
	EXPECT_EQ(0, clientUnderTest.test_wrapper_get_number_bytes_in_object(testPool, 28));
	EXPECT_EQ(0, clientUnderTest.test_wrapper_get_number_bytes_in_object(testPool, 20));
}

TEST_F(VirtualTerminalTest, TestNumberBytesInVariableLengthObjects)
{
	DerivedTestVTClient clientUnderTest(nullptr, nullptr);

	// Colour Map with 2 indexes
	std::uint8_t colourMap[] = { 0x01, 0x00, static_cast<std::uint8_t>(VirtualTerminalObjectType::ColourMap), 0x02, 0x00, 0x00, 0x01 };
	EXPECT_EQ(7, clientUnderTest.test_wrapper_get_number_bytes_in_object(colourMap, sizeof(colourMap)));

	// Auxiliary Control Designator Type 2 Object Pointer
	std::uint8_t auxiliaryDesignator[] = { 0x01, 0x00, static_cast<std::uint8_t>(VirtualTerminalObjectType::AuxiliaryControlDesignatorType2), 0x00, 0x02, 0x00 };
	EXPECT_EQ(6, clientUnderTest.test_wrapper_get_number_bytes_in_object(auxiliaryDesignator, sizeof(auxiliaryDesignator)));

	// Graphic Data with 3 raw bytes
	std::uint8_t graphicData[] = { 0x01, 0x00, static_cast<std::uint8_t>(VirtualTerminalObjectType::GraphicData), 0x00, 0x03, 0x00, 0x00, 0x00, 0x89, 0x50, 0x4E };
	EXPECT_EQ(11, clientUnderTest.test_wrapper_get_number_bytes_in_object(graphicData, sizeof(graphicData)));
	graphicData[4] = graphicData[5] = graphicData[6] = graphicData[7] = 0xFF; // Runs past the end of the pool
	EXPECT_EQ(0, clientUnderTest.test_wrapper_get_number_bytes_in_object(graphicData, sizeof(graphicData)));

	// Working Set Special Controls with 1 language pair
	std::uint8_t specialControls[] = { 0x01, 0x00, static_cast<std::uint8_t>(VirtualTerminalObjectType::WorkingSetSpecialControls), 0x09, 0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0x01, 'e', 'n', 'U', 'S' };
	EXPECT_EQ(14, clientUnderTest.test_wrapper_get_number_bytes_in_object(specialControls, sizeof(specialControls)));

	// Scaled Graphic with 1 macro
	std::uint8_t scaledGraphic[] = { 0x01, 0x00, static_cast<std::uint8_t>(VirtualTerminalObjectType::ScaledGraphic), 0x64, 0x00, 0x32, 0x00, 0x03, 0x00, 0xFF, 0xFF, 0x01, 0x01, 0x01 };
	EXPECT_EQ(14, clientUnderTest.test_wrapper_get_number_bytes_in_object(scaledGraphic, sizeof(scaledGraphic)));

	// Object Label Reference List with 1 labelled object
	std::uint8_t labels[] = { 0x02, 0x00, static_cast<std::uint8_t>(VirtualTerminalObjectType::ObjectLabelRefrenceList), 0x01, 0x00, 0x01, 0x00, 0xFF, 0xFF, 0x00, 0xFF, 0xFF };
	EXPECT_EQ(12, clientUnderTest.test_wrapper_get_number_bytes_in_object(labels, sizeof(labels)));

	// Auxiliary Input Type 2 with 1 object. It has no input ID, so its object count is at buffer[5], not buffer[6] like Type 1
	std::uint8_t auxiliaryInput[] = { 0x03, 0x00, static_cast<std::uint8_t>(VirtualTerminalObjectType::AuxiliaryInputType2), 0x00, 0x00, 0x01, 0x10, 0x00, 0x00, 0x00, 0x00, 0x00 };
	EXPECT_EQ(12, clientUnderTest.test_wrapper_get_number_bytes_in_object(auxiliaryInput, sizeof(auxiliaryInput)));
}

TEST_F(VirtualTerminalTest, TestNumberBytesInTruncatedObjects)
{
	DerivedTestVTClient clientUnderTest(nullptr, nullptr);

	std::uint8_t header[] = { 0x01, 0x00, static_cast<std::uint8_t>(VirtualTerminalObjectType::OutputRectangle) };
	EXPECT_EQ(0, clientUnderTest.test_wrapper_get_number_bytes_in_object(header, 2));
	EXPECT_EQ(0, clientUnderTest.test_wrapper_get_number_bytes_in_object(header, sizeof(header)));

	// Input Attributes whose validation string claims 200 bytes, so its macro count is past the end
	std::uint8_t inputAttributes[] = { 0x02, 0x00, static_cast<std::uint8_t>(VirtualTerminalObjectType::InputAttributes), 0x00, 200, 'A' };
	EXPECT_EQ(0, clientUnderTest.test_wrapper_get_number_bytes_in_object(inputAttributes, sizeof(inputAttributes)));

	// Picture Graphic whose raw data length would wrap the size around to 5
	std::uint8_t pictureGraphic[17] = { 0x03, 0x00, static_cast<std::uint8_t>(VirtualTerminalObjectType::PictureGraphic) };
	pictureGraphic[12] = 0xF4;
	pictureGraphic[13] = 0xFF;
	pictureGraphic[14] = 0xFF;
	pictureGraphic[15] = 0xFF;
	EXPECT_EQ(0, clientUnderTest.test_wrapper_get_number_bytes_in_object(pictureGraphic, sizeof(pictureGraphic)));
}

TEST_F(VirtualTerminalTest, ScalingATruncatedPoolFails)
{
	DerivedTestVTClient clientUnderTest(nullptr, nullptr);
	std::vector<std::uint8_t> testPool = test_helpers::read_vt3_test_pool();
	ASSERT_FALSE(testPool.empty());
	testPool.pop_back();

	clientUnderTest.set_object_pool(0, &testPool);
	clientUnderTest.set_object_pool_scaling(0, 240, 240);
	EXPECT_FALSE(clientUnderTest.test_wrapper_scale_object_pools());
}

TEST_F(VirtualTerminalTest, TestNumberBytesInInvalidObjects)
{
	DerivedTestVTClient clientUnderTest(nullptr, nullptr);

	// Test some unsupported objects
	for (auto i = static_cast<std::uint8_t>(VirtualTerminalObjectType::ManufacturerDefined1); i < static_cast<std::uint8_t>(VirtualTerminalObjectType::Reserved); i++)
	{
		std::uint8_t testObject[] = {
			0x00,
			0x01,
			i
		};
		EXPECT_EQ(0, clientUnderTest.test_wrapper_get_number_bytes_in_object(testObject, sizeof(testObject)));
	}
}

TEST_F(VirtualTerminalTest, MessageConstruction)
{
	VirtualCANPlugin serverVT;
	serverVT.open();

	CANHardwareInterface::set_number_of_can_channels(1);
	CANHardwareInterface::assign_can_channel_frame_handler(0, std::make_shared<VirtualCANPlugin>());
	CANHardwareInterface::start(false);

	auto internalECU = test_helpers::claim_internal_control_function(0x37, 0, time_source);
	auto vtPartner = test_helpers::force_claim_partnered_control_function(0x26, 0);

	DerivedTestVTClient interfaceUnderTest(vtPartner, internalECU);
	interfaceUnderTest.initialize(false);

	time_source.update_for_ms(50);

	// Get the virtual CAN plugin back to a known state
	CANMessageFrame testFrame = {};
	while (!serverVT.get_queue_empty())
	{
		serverVT.read_frame(testFrame);
	}
	ASSERT_TRUE(serverVT.get_queue_empty());

	// Test send change active mask command while not connected queues the command
	ASSERT_TRUE(interfaceUnderTest.send_change_active_mask(123, 456));
	ASSERT_TRUE(serverVT.get_queue_empty());
	interfaceUnderTest.test_wrapper_set_state(VirtualTerminalClient::StateMachineState::Connected);
	interfaceUnderTest.test_wrapper_process_command_queue();
	time_source.update_for_ms(5);

	ASSERT_TRUE(serverVT.read_frame(testFrame));
	EXPECT_EQ(0, testFrame.channel);
	EXPECT_EQ(CAN_DATA_LENGTH, testFrame.dataLength);
	EXPECT_TRUE(testFrame.isExtendedFrame);
	EXPECT_EQ(0x14E72637, testFrame.identifier);

	EXPECT_EQ(173, testFrame.data[0]); // VT Function

	std::uint16_t workingSetObjectID = (static_cast<std::uint16_t>(testFrame.data[1]) | (static_cast<std::uint16_t>(testFrame.data[2]) << 8));
	EXPECT_EQ(123, workingSetObjectID);

	std::uint16_t newActiveMaskObjectID = (static_cast<std::uint16_t>(testFrame.data[3]) | (static_cast<std::uint16_t>(testFrame.data[4]) << 8));
	EXPECT_EQ(456, newActiveMaskObjectID);

	// Test send_hide_show_object, but since we have not yet sent a response to the change active mask command, it should queue the command
	ASSERT_TRUE(interfaceUnderTest.send_hide_show_object(1234, VirtualTerminalClient::HideShowObjectCommand::HideObject));
	ASSERT_TRUE(serverVT.get_queue_empty());
	interfaceUnderTest.test_wrapper_process_command_queue();
	time_source.update_for_ms(5);
	ASSERT_FALSE(serverVT.read_frame(testFrame));

	// Send a response to the change active mask command
	testFrame.identifier = 0x14E63726; // VT->ECU
	testFrame.data[0] = 173; // VT Function
	testFrame.data[1] = 123 & 0xFF;
	testFrame.data[2] = (123 >> 8) & 0xFF;
	testFrame.data[3] = 0; // Success
	testFrame.data[4] = 0xFF; // Reserved
	testFrame.data[5] = 0xFF; // Reserved
	testFrame.data[6] = 0xFF; // Reserved
	testFrame.data[7] = 0xFF; // Reserved
	CANNetworkManager::CANNetwork.process_receive_can_message_frame(testFrame);
	CANNetworkManager::CANNetwork.update();

	interfaceUnderTest.test_wrapper_process_command_queue();
	time_source.update_for_ms(5);

	ASSERT_TRUE(serverVT.read_frame(testFrame));
	EXPECT_EQ(0, testFrame.channel);
	EXPECT_EQ(CAN_DATA_LENGTH, testFrame.dataLength);
	EXPECT_TRUE(testFrame.isExtendedFrame);
	EXPECT_EQ(0x14E72637, testFrame.identifier);
	EXPECT_EQ(160, testFrame.data[0]); // VT function

	std::uint16_t objectID = (static_cast<std::uint16_t>(testFrame.data[1]) | (static_cast<std::uint16_t>(testFrame.data[2]) << 8));
	EXPECT_EQ(1234, objectID);
	EXPECT_EQ(0, testFrame.data[3]); // Hide
	EXPECT_EQ(0xFF, testFrame.data[4]); // Reserved
	EXPECT_EQ(0xFF, testFrame.data[5]); // Reserved
	EXPECT_EQ(0xFF, testFrame.data[6]); // Reserved
	EXPECT_EQ(0xFF, testFrame.data[7]); // Reserved

	// Send a response to the hide object command
	testFrame.identifier = 0x14E63726; // VT->ECU
	testFrame.data[0] = 160; // VT Function
	testFrame.data[1] = 1234 & 0xFF;
	testFrame.data[2] = (1234 >> 8) & 0xFF;
	testFrame.data[3] = 0; // Hide
	testFrame.data[4] = 0xFF; // Reserved
	testFrame.data[5] = 0xFF; // Reserved
	testFrame.data[6] = 0xFF; // Reserved
	testFrame.data[7] = 0xFF; // Reserved
	CANNetworkManager::CANNetwork.process_receive_can_message_frame(testFrame);
	CANNetworkManager::CANNetwork.update();

	ASSERT_TRUE(serverVT.get_queue_empty());
	ASSERT_TRUE(interfaceUnderTest.send_enable_disable_object(1234, VirtualTerminalClient::EnableDisableObjectCommand::DisableObject));
	time_source.update_for_ms(5);
	ASSERT_TRUE(serverVT.read_frame(testFrame));
	EXPECT_EQ(0, testFrame.channel);
	EXPECT_EQ(CAN_DATA_LENGTH, testFrame.dataLength);
	EXPECT_TRUE(testFrame.isExtendedFrame);
	EXPECT_EQ(0x14E72637, testFrame.identifier);
	EXPECT_EQ(161, testFrame.data[0]); // VT function
	objectID = (static_cast<std::uint16_t>(testFrame.data[1]) | (static_cast<std::uint16_t>(testFrame.data[2]) << 8));
	EXPECT_EQ(1234, objectID);
	EXPECT_EQ(0, testFrame.data[3]); // Disable

	// Send a response to the disable object command
	testFrame.identifier = 0x14E63726; // VT->ECU
	testFrame.data[0] = 161; // VT Function
	testFrame.data[1] = 1234 & 0xFF;
	testFrame.data[2] = (1234 >> 8) & 0xFF;
	testFrame.data[3] = 0; // Disable
	testFrame.data[4] = 0xFF; // Reserved
	testFrame.data[5] = 0xFF; // Reserved
	testFrame.data[6] = 0xFF; // Reserved
	testFrame.data[7] = 0xFF; // Reserved
	CANNetworkManager::CANNetwork.process_receive_can_message_frame(testFrame);
	CANNetworkManager::CANNetwork.update();

	// Test draw text
	const std::string testString = "a";
	ASSERT_TRUE(serverVT.get_queue_empty());
	ASSERT_TRUE(interfaceUnderTest.send_draw_text(123, true, 1, testString.data()));
	time_source.update_for_ms(5);
	ASSERT_TRUE(serverVT.read_frame(testFrame));
	EXPECT_EQ(0, testFrame.channel);
	EXPECT_EQ(CAN_DATA_LENGTH, testFrame.dataLength);
	EXPECT_TRUE(testFrame.isExtendedFrame);
	EXPECT_EQ(0x14E72637, testFrame.identifier);
	EXPECT_EQ(184, testFrame.data[0]); // VT function (graphics context command)
	objectID = (static_cast<std::uint16_t>(testFrame.data[1]) | (static_cast<std::uint16_t>(testFrame.data[2]) << 8));
	EXPECT_EQ(123, objectID);
	EXPECT_EQ(1, testFrame.data[4]); // Transparent
	EXPECT_EQ(1, testFrame.data[5]); // Length
	EXPECT_EQ('a', testFrame.data[6]);

	serverVT.close();
	CANHardwareInterface::stop();

	CANNetworkManager::CANNetwork.deactivate_control_function(vtPartner);
	CANNetworkManager::CANNetwork.deactivate_control_function(internalECU);
}

TEST_F(VirtualTerminalTest, ExtendedVersionResponsesDriveTheConnectStateMachine)
{
	NAME clientNAME(0);
	auto internalECU = CANNetworkManager::CANNetwork.create_internal_control_function(clientNAME, 0, 0x40);
	std::vector<isobus::NAMEFilter> vtNameFilters = { isobus::NAMEFilter(isobus::NAME::NAMEParameters::FunctionCode, static_cast<std::uint8_t>(isobus::NAME::Function::VirtualTerminal)) };
	auto vtPartner = CANNetworkManager::CANNetwork.create_partnered_control_function(0, vtNameFilters);

	DerivedTestVTClient clientUnderTest(vtPartner, internalECU);
	const std::vector<std::uint8_t> pool = { 0x00 };
	clientUnderTest.set_object_pool(0, &pool, "EXTENDED VERSION");

	const auto create_get_versions_response = [](const std::string &label) {
		std::vector<std::uint8_t> response = { 0xD3, 1 };
		response.insert(response.end(), label.begin(), label.end());
		response.resize(2 + 32, ' ');
		return create_vt_to_ecu_message(response);
	};

	// Only the 32 byte label tells these apart, the first 7 characters are the same
	clientUnderTest.test_wrapper_set_state(VirtualTerminalClient::StateMachineState::WaitForGetVersionsResponse);
	clientUnderTest.test_wrapper_process_rx_message(create_get_versions_response("EXTENDED OTHER"), &clientUnderTest);
	EXPECT_EQ(VirtualTerminalClient::StateMachineState::UploadObjectPool, clientUnderTest.state);

	clientUnderTest.test_wrapper_set_state(VirtualTerminalClient::StateMachineState::WaitForGetVersionsResponse);
	clientUnderTest.test_wrapper_process_rx_message(create_get_versions_response("EXTENDED VERSION"), &clientUnderTest);
	EXPECT_EQ(VirtualTerminalClient::StateMachineState::SendLoadVersion, clientUnderTest.state);

	clientUnderTest.test_wrapper_set_state(VirtualTerminalClient::StateMachineState::WaitForLoadVersionResponse);
	clientUnderTest.test_wrapper_process_rx_message(create_vt_to_ecu_message({ 0xD5, 0xFF, 0xFF, 0xFF, 0xFF, 0x02, 0xFF, 0xFF }), &clientUnderTest);
	EXPECT_EQ(VirtualTerminalClient::StateMachineState::UploadObjectPool, clientUnderTest.state);

	clientUnderTest.test_wrapper_set_state(VirtualTerminalClient::StateMachineState::WaitForLoadVersionResponse);
	clientUnderTest.test_wrapper_process_rx_message(create_vt_to_ecu_message({ 0xD5, 0xFF, 0xFF, 0xFF, 0xFF, 0x00, 0xFF, 0xFF }), &clientUnderTest);
	EXPECT_EQ(VirtualTerminalClient::StateMachineState::Connected, clientUnderTest.state);

	clientUnderTest.test_wrapper_set_state(VirtualTerminalClient::StateMachineState::WaitForStoreVersionResponse);
	clientUnderTest.test_wrapper_process_rx_message(create_vt_to_ecu_message({ 0xD4, 0xFF, 0xFF, 0xFF, 0xFF, 0x00, 0xFF, 0xFF }), &clientUnderTest);
	EXPECT_EQ(VirtualTerminalClient::StateMachineState::Connected, clientUnderTest.state);

	// A VT that could not store the pool (any other error) still has it loaded: stay connected
	clientUnderTest.test_wrapper_set_state(VirtualTerminalClient::StateMachineState::WaitForStoreVersionResponse);
	clientUnderTest.test_wrapper_process_rx_message(create_vt_to_ecu_message({ 0xD4, 0xFF, 0xFF, 0xFF, 0xFF, 0x08, 0xFF, 0xFF }), &clientUnderTest);
	EXPECT_EQ(VirtualTerminalClient::StateMachineState::Connected, clientUnderTest.state);

	// Insufficient memory, likewise
	clientUnderTest.test_wrapper_set_state(VirtualTerminalClient::StateMachineState::WaitForStoreVersionResponse);
	clientUnderTest.test_wrapper_process_rx_message(create_vt_to_ecu_message({ 0xD4, 0xFF, 0xFF, 0xFF, 0xFF, 0x04, 0xFF, 0xFF }), &clientUnderTest);
	EXPECT_EQ(VirtualTerminalClient::StateMachineState::Connected, clientUnderTest.state);

	CANNetworkManager::CANNetwork.deactivate_control_function(vtPartner);
	CANNetworkManager::CANNetwork.deactivate_control_function(internalECU);
}

TEST_F(VirtualTerminalTest, ExtendedVersionDeletesAreSentOneAtATime)
{
	VirtualCANPlugin serverVT;
	serverVT.open();

	CANHardwareInterface::set_number_of_can_channels(1);
	CANHardwareInterface::assign_can_channel_frame_handler(0, std::make_shared<VirtualCANPlugin>());
	CANHardwareInterface::start(false);

	auto internalECU = test_helpers::claim_internal_control_function(0x43, 0, time_source);
	auto vtPartner = test_helpers::force_claim_partnered_control_function(0x44, 0);

	DerivedTestVTClient clientUnderTest(vtPartner, internalECU);
	clientUnderTest.initialize(false);
	const std::vector<std::uint8_t> pool = { 0x00 };
	clientUnderTest.set_object_pool(0, &pool, "EXTENDED VERSION");
	clientUnderTest.connectedVTVersion = 5;

	std::vector<std::uint8_t> response = { 0xD3, 2 };
	for (const std::string label : { "OLD VERSION A", "OLD VERSION B" })
	{
		response.insert(response.end(), label.begin(), label.end());
		response.resize(response.size() + 32 - label.size(), ' ');
	}
	clientUnderTest.test_wrapper_set_state(VirtualTerminalClient::StateMachineState::WaitForGetVersionsResponse);
	clientUnderTest.test_wrapper_process_rx_message(create_vt_to_ecu_message(response), &clientUnderTest);
	const auto queuedDeletes = clientUnderTest.pendingExtendedVersionDeletes.size();

	// The first delete holds the only TP session to the VT until it completes, so the second has to wait
	clientUnderTest.update();
	const auto deletesAfterFirstUpdate = clientUnderTest.pendingExtendedVersionDeletes.size();
	clientUnderTest.update();
	const auto deletesAfterSecondUpdate = clientUnderTest.pendingExtendedVersionDeletes.size();

	CANHardwareInterface::stop();

	EXPECT_EQ(2U, queuedDeletes);
	EXPECT_EQ(1U, deletesAfterFirstUpdate);
	EXPECT_EQ(1U, deletesAfterSecondUpdate);

	CANNetworkManager::CANNetwork.deactivate_control_function(vtPartner);
	CANNetworkManager::CANNetwork.deactivate_control_function(internalECU);
}

TEST_F(VirtualTerminalTest, ExtendedVersionCommandsAreOnlySentForLongLabelsOnVersion5)
{
	VirtualCANPlugin serverVT;
	serverVT.open();

	CANHardwareInterface::set_number_of_can_channels(1);
	CANHardwareInterface::assign_can_channel_frame_handler(0, std::make_shared<VirtualCANPlugin>());
	CANHardwareInterface::start(false);

	auto internalECU = test_helpers::claim_internal_control_function(0x41, 0, time_source);
	auto vtPartner = test_helpers::force_claim_partnered_control_function(0x42, 0);

	DerivedTestVTClient clientUnderTest(vtPartner, internalECU);
	clientUnderTest.initialize(false);
	const std::vector<std::uint8_t> pool = { 0x00 };
	CANMessageFrame testFrame = {};

	const auto send_in_state = [&](std::uint8_t vtVersion, const std::string &label, VirtualTerminalClient::StateMachineState sendState) {
		clientUnderTest.set_object_pool(0, &pool, label);
		clientUnderTest.connectedVTVersion = vtVersion;
		time_source.update_for_ms(50);
		serverVT.clear_queue();
		clientUnderTest.test_wrapper_set_state(sendState);
		clientUnderTest.update();
		time_source.update_for_ms(5);
		testFrame = {};
		return serverVT.read_frame(testFrame);
	};

	ASSERT_TRUE(send_in_state(5, "EXTENDED VERSION", VirtualTerminalClient::StateMachineState::SendGetVersions));
	EXPECT_EQ(0xD3, testFrame.data[0]);

	ASSERT_TRUE(send_in_state(5, "VERSION", VirtualTerminalClient::StateMachineState::SendGetVersions));
	EXPECT_EQ(0xDF, testFrame.data[0]);

	ASSERT_TRUE(send_in_state(5, "EXTENDED VERSION", VirtualTerminalClient::StateMachineState::SendLoadVersion));
	EXPECT_EQ(0x10, testFrame.data[0]); // TP request to send
	EXPECT_EQ(33, testFrame.data[1]);

	ASSERT_TRUE(send_in_state(4, "EXTENDED VERSION", VirtualTerminalClient::StateMachineState::SendStoreVersion));
	EXPECT_EQ(0xD0, testFrame.data[0]);
	EXPECT_EQ(0, std::memcmp("EXTENDE", &testFrame.data[1], 7));

	CANHardwareInterface::stop();

	CANNetworkManager::CANNetwork.deactivate_control_function(vtPartner);
	CANNetworkManager::CANNetwork.deactivate_control_function(internalECU);
}

static std::vector<std::uint8_t> object_pool_transfer(const std::vector<std::uint8_t> &pool)
{
	std::vector<std::uint8_t> message = { static_cast<std::uint8_t>(VirtualTerminalClient::Function::ObjectPoolTransferMessage) };
	message.insert(message.end(), pool.begin(), pool.end());
	return message;
}

TEST_F(VirtualTerminalTest, ObjectPoolUploadRecoversAfterFailure)
{
	using State = VirtualTerminalClient::StateMachineState;
	constexpr std::uint32_t TP_CM_PGN = static_cast<std::uint32_t>(CANLibParameterGroupNumber::TransportProtocolConnectionManagement);
	constexpr std::uint8_t TP_RTS = 0x10;
	constexpr std::uint8_t TP_ABORT = 0xFF;
	constexpr std::uint32_t TP_PACKET_DATA_SIZE = CAN_DATA_LENGTH - 1;
	const std::vector<std::vector<std::uint8_t>> pools = {
		std::vector<std::uint8_t>(2 * TP_PACKET_DATA_SIZE - 1, 0xAA),
		std::vector<std::uint8_t>(3 * TP_PACKET_DATA_SIZE - 1, 0xBB)
	};
	AuxiliaryTestCAN can(time_source);
	DerivedTestVTClient clientUnderTest(can.partner, can.ecu);
	clientUnderTest.initialize(false);
	for (std::uint8_t i = 0; i < pools.size(); ++i)
	{
		clientUnderTest.set_object_pool(i, pools[i].data(), static_cast<std::uint32_t>(pools[i].size()));
	}

	for (const bool nack : { true, false })
	{
		SCOPED_TRACE(nack ? "NACK during upload" : "TP abort after the first pool");
		clientUnderTest.test_wrapper_set_state(State::Disconnected);
		clientUnderTest.test_wrapper_set_state(State::UploadObjectPool);
		clientUnderTest.update();
		if (!nack)
		{
			EXPECT_EQ(object_pool_transfer(pools.front()), receive_ecu_to_vt_payload(can, time_source));
			clientUnderTest.update();
		}
		time_source.update_for_ms(10);
		const auto rts = auxiliary_frames(can.vt);
		ASSERT_EQ(1, rts.size());
		ASSERT_EQ(TP_RTS, rts[0].data[0]);
		ASSERT_EQ((nack ? pools.front().size() : pools.back().size()) + 1, rts[0].data[1]);
		if (nack)
		{
			const auto message = test_helpers::create_message(6, static_cast<std::uint32_t>(CANLibParameterGroupNumber::Acknowledge), can.ecu, can.partner, { 1, 0xFF, 0xFF, 0xFF, 0xFF, 0x00, 0xE7, 0x00 });
			clientUnderTest.test_wrapper_process_rx_message(message, &clientUnderTest);
			ASSERT_EQ(State::Disconnected, clientUnderTest.state);
		}
		// After a NACK, the old TP completes outside the upload state and its callback is ignored.
		CANNetworkManager::CANNetwork.process_receive_can_message_frame(test_helpers::create_message_frame(6, TP_CM_PGN, can.ecu, can.partner, { TP_ABORT, 1, 0xFF, 0xFF, 0xFF, 0x00, 0xE7, 0x00 }));
		time_source.update_for_ms(10);
		if (!nack)
		{
			clientUnderTest.update();
		}
		ASSERT_EQ(State::Disconnected, clientUnderTest.state);
		time_source.update_for_ms(10);
		EXPECT_TRUE(auxiliary_frames(can.vt).empty());

		clientUnderTest.test_wrapper_set_state(State::UploadObjectPool);
		clientUnderTest.update();
		for (const auto &pool : pools)
		{
			EXPECT_EQ(object_pool_transfer(pool), receive_ecu_to_vt_payload(can, time_source));
			clientUnderTest.update();
		}
		clientUnderTest.update();
		EXPECT_EQ(State::SendEndOfObjectPool, clientUnderTest.state);
	}
}

TEST_F(VirtualTerminalTest, ObjectPoolSetAsAVectorIsUploaded)
{
	using State = VirtualTerminalClient::StateMachineState;
	AuxiliaryTestCAN can(time_source);
	DerivedTestVTClient clientUnderTest(can.partner, can.ecu);

	std::vector<std::uint8_t> pool;
	append_output_rectangle(pool, 410);
	clientUnderTest.set_object_pool(0, &pool);

	clientUnderTest.test_wrapper_set_state(State::UploadObjectPool);
	clientUnderTest.update();
	EXPECT_EQ(object_pool_transfer(pool), receive_ecu_to_vt_payload(can, time_source));
	clientUnderTest.update(); // Marks the pool as uploaded
	clientUnderTest.update();
	EXPECT_EQ(State::SendEndOfObjectPool, clientUnderTest.state);
}

TEST_F(VirtualTerminalTest, AutoScaledObjectPoolSetAsAVectorIsUploaded)
{
	using State = VirtualTerminalClient::StateMachineState;
	AuxiliaryTestCAN can(time_source);
	DerivedTestVTClient clientUnderTest(can.partner, can.ecu);

	std::vector<std::uint8_t> pool;
	append_output_rectangle(pool, 410);
	clientUnderTest.set_object_pool(0, &pool);
	clientUnderTest.set_object_pool_scaling(0, 200, 60);
	clientUnderTest.test_wrapper_set_supported_fonts(0xFF, 0xFF);
	clientUnderTest.test_wrapper_set_screen(480, 60);

	std::vector<std::uint8_t> scaledPool = pool;
	scaledPool[5] = 120; // Width 50 * 480 / 200
	scaledPool[7] = 48; // Height 20 * 480 / 200

	clientUnderTest.test_wrapper_set_state(State::UploadObjectPool);
	clientUnderTest.update();
	EXPECT_EQ(object_pool_transfer(scaledPool), receive_ecu_to_vt_payload(can, time_source));
	clientUnderTest.update(); // Marks the pool as uploaded
	clientUnderTest.update();
	EXPECT_EQ(State::SendEndOfObjectPool, clientUnderTest.state);
}

TEST_F(VirtualTerminalTest, WaitForPartnerVTStatusMessageTimesOutAndRetries)
{
	NAME clientNAME(0);
	auto internalECU = CANNetworkManager::CANNetwork.create_internal_control_function(clientNAME, 0, 0x26);

	std::vector<isobus::NAMEFilter> vtNameFilters;
	const isobus::NAMEFilter testFilter(isobus::NAME::NAMEParameters::FunctionCode, static_cast<std::uint8_t>(isobus::NAME::Function::VirtualTerminal));
	vtNameFilters.push_back(testFilter);

	auto vtPartner = CANNetworkManager::CANNetwork.create_partnered_control_function(0, vtNameFilters);

	DerivedTestVTClient clientUnderTest(vtPartner, internalECU);

	clientUnderTest.test_wrapper_set_state(VirtualTerminalClient::StateMachineState::WaitForPartnerVTStatusMessage);
	EXPECT_EQ(VirtualTerminalClient::StateMachineState::WaitForPartnerVTStatusMessage, clientUnderTest.state);

	// No VT Status message received yet, but still within the 3 s timeout
	time_source.simulate_delay_ms(2999);
	clientUnderTest.update();
	EXPECT_EQ(VirtualTerminalClient::StateMachineState::WaitForPartnerVTStatusMessage, clientUnderTest.state);

	time_source.simulate_delay_ms(2);
	clientUnderTest.update();
	EXPECT_EQ(VirtualTerminalClient::StateMachineState::Failed, clientUnderTest.state);

	// Failed retries back to Disconnected after its own timeout
	time_source.simulate_delay_ms(5001);
	clientUnderTest.update();
	EXPECT_EQ(VirtualTerminalClient::StateMachineState::Disconnected, clientUnderTest.state);

	CANNetworkManager::CANNetwork.deactivate_control_function(vtPartner);
	CANNetworkManager::CANNetwork.deactivate_control_function(internalECU);
}

/// @brief Appends a Graphics Context whose viewport is smaller than its canvas (ISO 11783-6 Table B.59)
static void append_graphics_context(std::vector<std::uint8_t> &pool, std::uint16_t id, std::uint16_t canvasWidth, std::uint16_t canvasHeight)
{
	std::vector<std::uint8_t> object(34, 0);
	const auto set_uint16 = [&object](std::size_t offset, std::uint16_t value) {
		object[offset] = static_cast<std::uint8_t>(value & 0xFF);
		object[offset + 1] = static_cast<std::uint8_t>(value >> 8);
	};
	set_uint16(0, id);
	object[2] = static_cast<std::uint8_t>(VirtualTerminalObjectType::GraphicsContext);
	set_uint16(3, 10); // Viewport width
	set_uint16(5, 10); // Viewport height
	set_uint16(11, canvasWidth);
	set_uint16(13, canvasHeight);
	set_uint16(25, 0xFFFF); // No font attributes
	set_uint16(27, 0xFFFF); // No line attributes
	set_uint16(29, 0xFFFF); // No fill attributes
	pool.insert(pool.end(), object.begin(), object.end());
}

/// @brief Returns the Memory Required values of the Get Memory messages the client sent
static std::vector<std::uint32_t> requested_memory(AuxiliaryTestCAN &can, test_helpers::TestTimeSource &clock)
{
	std::vector<std::uint32_t> retVal;
	CANNetworkManager::CANNetwork.update();
	clock.update_for_ms(10);
	for (const auto &frame : auxiliary_frames(can.vt))
	{
		if ((0xE700 == CANIdentifier(frame.identifier).get_parameter_group_number()) && (0xC0 == frame.data[0]))
		{
			retVal.push_back(static_cast<std::uint32_t>(frame.data[2]) |
			                 (static_cast<std::uint32_t>(frame.data[3]) << 8) |
			                 (static_cast<std::uint32_t>(frame.data[4]) << 16) |
			                 (static_cast<std::uint32_t>(frame.data[5]) << 24));
		}
	}
	return retVal;
}

// ISO 11783-6 D.2: from version 4, Memory Required includes the canvas of every Graphics Context
TEST_F(VirtualTerminalTest, GetMemoryIncludesGraphicsContexts)
{
	using State = VirtualTerminalClient::StateMachineState;
	AuxiliaryTestCAN can(time_source);

	std::vector<std::uint8_t> firstPool;
	append_output_rectangle(firstPool, 410);
	append_graphics_context(firstPool, 500, 101, 50);
	std::vector<std::uint8_t> secondPool;
	append_graphics_context(secondPool, 501, 300, 200);
	const std::uint32_t poolBytes = static_cast<std::uint32_t>(firstPool.size() + secondPool.size());

	struct Case
	{
		std::uint8_t graphicType;
		std::uint32_t canvasBytes;
	};
	// Each row of a canvas is rounded up to whole bytes
	for (const auto &testCase : { Case{ 0, 13 * 50 + 38 * 200 }, Case{ 1, 51 * 50 + 150 * 200 }, Case{ 2, 101 * 50 + 300 * 200 } })
	{
		SCOPED_TRACE(static_cast<int>(testCase.graphicType));
		DerivedTestVTClient client(can.partner, can.ecu);
		client.set_object_pool(0, firstPool.data(), static_cast<std::uint32_t>(firstPool.size()));
		client.set_object_pool(1, secondPool.data(), static_cast<std::uint32_t>(secondPool.size()));

		// The version and the graphic type are not known yet
		client.test_wrapper_set_state(State::SendGetMemory);
		client.update();
		EXPECT_EQ(std::vector<std::uint32_t>{ poolBytes }, requested_memory(can, time_source));
		client.test_wrapper_process_rx_message(create_vt_to_ecu_message({ 0xC0, 4, 0, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF }), &client);
		EXPECT_EQ(State::SendGetNumberSoftkeys, client.state);

		client.test_wrapper_set_state(State::WaitForGetHardwareResponse);
		client.test_wrapper_process_rx_message(create_vt_to_ecu_message({ 0xC7, 0xFF, testCase.graphicType, 0, 0xE0, 0x01, 0xE0, 0x01 }), &client);
		client.update();
		EXPECT_EQ(std::vector<std::uint32_t>{ poolBytes + testCase.canvasBytes }, requested_memory(can, time_source));

		client.test_wrapper_process_rx_message(create_vt_to_ecu_message({ 0xC0, 4, 0, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF }), &client);
		EXPECT_EQ(State::UploadObjectPool, client.state);
	}
}

TEST_F(VirtualTerminalTest, GetMemoryCountsGraphicsContextsBehindEveryObjectType)
{
	using State = VirtualTerminalClient::StateMachineState;
	AuxiliaryTestCAN can(time_source);
	const std::vector<std::vector<std::uint8_t>> objects = {
		{ 0x01, 0x00, static_cast<std::uint8_t>(VirtualTerminalObjectType::AuxiliaryControlDesignatorType2), 0x00, 0x02, 0x00 },
		{ 0x01, 0x00, static_cast<std::uint8_t>(VirtualTerminalObjectType::GraphicData), 0x00, 0x03, 0x00, 0x00, 0x00, 0x89, 0x50, 0x4E },
		{ 0x01, 0x00, static_cast<std::uint8_t>(VirtualTerminalObjectType::WorkingSetSpecialControls), 0x05, 0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0x00 },
		{ 0x01, 0x00, static_cast<std::uint8_t>(VirtualTerminalObjectType::ScaledGraphic), 0x64, 0x00, 0x32, 0x00, 0x03, 0x00, 0xFF, 0xFF, 0x01, 0x01, 0x01 }
	};

	for (const auto &object : objects)
	{
		SCOPED_TRACE(static_cast<int>(object[2]));
		std::vector<std::uint8_t> pool = object;
		append_graphics_context(pool, 500, 300, 200);
		DerivedTestVTClient client(can.partner, can.ecu);
		client.set_object_pool(0, pool.data(), static_cast<std::uint32_t>(pool.size()));
		client.test_wrapper_set_vt_version(4);
		client.test_wrapper_set_state(State::WaitForGetHardwareResponse);
		client.test_wrapper_process_rx_message(create_vt_to_ecu_message({ 0xC7, 0xFF, 2, 0, 0xE0, 0x01, 0xE0, 0x01 }), &client);
		client.update();
		EXPECT_EQ(std::vector<std::uint32_t>{ static_cast<std::uint32_t>(pool.size()) + (300 * 200) }, requested_memory(can, time_source));
	}
}

TEST_F(VirtualTerminalTest, ObjectPoolIsNotSentWhenItsGraphicsContextsDoNotFit)
{
	using State = VirtualTerminalClient::StateMachineState;
	AuxiliaryTestCAN can(time_source);
	std::vector<std::uint8_t> pool;
	append_graphics_context(pool, 500, 300, 200);

	for (const bool answered : { true, false })
	{
		SCOPED_TRACE(answered ? "Not enough memory" : "No response");
		DerivedTestVTClient client(can.partner, can.ecu);
		client.set_object_pool(0, pool.data(), static_cast<std::uint32_t>(pool.size()));
		client.test_wrapper_set_vt_version(4);
		client.test_wrapper_set_state(State::WaitForGetHardwareResponse);
		client.test_wrapper_process_rx_message(create_vt_to_ecu_message({ 0xC7, 0xFF, 2, 0, 0xE0, 0x01, 0xE0, 0x01 }), &client);
		client.update();
		if (answered)
		{
			client.test_wrapper_process_rx_message(create_vt_to_ecu_message({ 0xC0, 4, 1, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF }), &client);
		}
		else
		{
			time_source.simulate_delay_ms(3001);
			client.update();
		}
		EXPECT_EQ(State::Failed, client.state);
	}
}

TEST_F(VirtualTerminalTest, GetMemoryIsSentOnceWithoutGraphicsContextsOrBeforeVersion4)
{
	using State = VirtualTerminalClient::StateMachineState;
	AuxiliaryTestCAN can(time_source);
	std::vector<std::uint8_t> plainPool;
	append_output_rectangle(plainPool, 410);
	std::vector<std::uint8_t> graphicsPool;
	append_graphics_context(graphicsPool, 500, 300, 200);

	for (const bool version3 : { true, false })
	{
		SCOPED_TRACE(version3 ? "Graphics Context on a version 3 VT" : "No Graphics Context on a version 4 VT");
		const auto &pool = version3 ? graphicsPool : plainPool;
		DerivedTestVTClient client(can.partner, can.ecu);
		client.set_object_pool(0, pool.data(), static_cast<std::uint32_t>(pool.size()));
		client.test_wrapper_set_vt_version(version3 ? 3 : 4);
		client.test_wrapper_set_state(State::WaitForGetHardwareResponse);
		client.test_wrapper_process_rx_message(create_vt_to_ecu_message({ 0xC7, 0xFF, 2, 0, 0xE0, 0x01, 0xE0, 0x01 }), &client);
		EXPECT_EQ(State::UploadObjectPool, client.state);
	}
}

TEST_F(VirtualTerminalTest, GetStateReportsTheStateMachineState)
{
	NAME clientNAME(0);
	auto internalECU = CANNetworkManager::CANNetwork.create_internal_control_function(clientNAME, 0, 0x26);

	std::vector<isobus::NAMEFilter> vtNameFilters;
	const isobus::NAMEFilter testFilter(isobus::NAME::NAMEParameters::FunctionCode, static_cast<std::uint8_t>(isobus::NAME::Function::VirtualTerminal));
	vtNameFilters.push_back(testFilter);

	auto vtPartner = CANNetworkManager::CANNetwork.create_partnered_control_function(0, vtNameFilters);

	DerivedTestVTClient clientUnderTest(vtPartner, internalECU);
	EXPECT_EQ(VirtualTerminalClient::StateMachineState::Disconnected, clientUnderTest.get_state());

	clientUnderTest.test_wrapper_set_state(VirtualTerminalClient::StateMachineState::WaitForEndOfObjectPoolResponse);
	EXPECT_EQ(VirtualTerminalClient::StateMachineState::WaitForEndOfObjectPoolResponse, clientUnderTest.get_state());
	EXPECT_FALSE(clientUnderTest.get_is_connected());

	clientUnderTest.test_wrapper_set_state(VirtualTerminalClient::StateMachineState::WaitForPartnerVTStatusMessage);
	time_source.simulate_delay_ms(3001);
	clientUnderTest.update();
	EXPECT_EQ(VirtualTerminalClient::StateMachineState::Failed, clientUnderTest.get_state());

	CANNetworkManager::CANNetwork.deactivate_control_function(vtPartner);
	CANNetworkManager::CANNetwork.deactivate_control_function(internalECU);
}

class VirtualTerminalVersionQueryTest : public VirtualTerminalTest
  , public ::testing::WithParamInterface<std::uint8_t>
{
protected:
	using State = VirtualTerminalClient::StateMachineState;
	VirtualCANPlugin serverVT;
	std::shared_ptr<InternalControlFunction> internalECU;
	std::shared_ptr<PartneredControlFunction> vtPartner;
	std::unique_ptr<DerivedTestVTClient> client;
	const std::vector<std::uint8_t> pool = { 0 };

	void SetUp() override
	{
		VirtualTerminalTest::SetUp();
		serverVT.open();
		CANHardwareInterface::set_number_of_can_channels(1);
		CANHardwareInterface::assign_can_channel_frame_handler(0, std::make_shared<VirtualCANPlugin>());
		CANHardwareInterface::start(false);
		internalECU = test_helpers::claim_internal_control_function(0x41, 0, time_source);
		vtPartner = test_helpers::force_claim_partnered_control_function(0x42, 0);
		client.reset(new DerivedTestVTClient(vtPartner, internalECU));
		client->initialize(false);
		client->set_object_pool(0, &pool, "0123456789abcdef");
		client->connectedVTVersion = GetParam();
		client->test_wrapper_refresh_vt_status();
		serverVT.clear_queue();
		client->test_wrapper_set_state(State::SendGetVersions);
		client->update();
		ASSERT_EQ(State::WaitForGetVersionsResponse, client->state);
	}

	void TearDown() override
	{
		client.reset();
		CANHardwareInterface::stop();
		serverVT.close();
		CANNetworkManager::CANNetwork.deactivate_control_function(vtPartner);
		CANNetworkManager::CANNetwork.deactivate_control_function(internalECU);
		VirtualTerminalTest::TearDown();
	}

	void reject_query(std::uint8_t query)
	{
		client->test_wrapper_process_rx_message(create_vt_to_ecu_message({ 0xFD, query, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF }), client.get());
	}

	void finish_upload()
	{
		client->test_wrapper_set_state(State::WaitForEndOfObjectPoolResponse);
		client->test_wrapper_process_rx_message(create_vt_to_ecu_message({ 0x12, 0, 0xFF, 0xFF, 0xFF, 0xFF, 0, 0xFF }), client.get());
		EXPECT_EQ(State::SendStoreVersion, client->state);
	}

	/// @brief Delivers one frame from a VT with an unhandled function code and returns every Unsupported VT Function frame the client sent in answer
	std::vector<std::vector<std::uint8_t>> send_unknown_function_and_read_replies(const CANMessageFrame &frame)
	{
		std::vector<std::vector<std::uint8_t>> replies;
		CANMessageFrame reply = {};

		serverVT.clear_queue();
		CANNetworkManager::CANNetwork.process_receive_can_message_frame(frame);
		CANNetworkManager::CANNetwork.update();
		time_source.update_for_ms(5);
		while (serverVT.read_frame(reply, 10))
		{
			if ((0xE7 == static_cast<std::uint8_t>(reply.identifier >> 16)) && (0xFD == reply.data[0]))
			{
				replies.emplace_back(reply.data, reply.data + 8);
			}
		}
		return replies;
	}
};

TEST_P(VirtualTerminalVersionQueryTest, UnansweredQueryUploadsObjectPool)
{
	time_source.update_for_ms(5);
	CANMessageFrame frame = {};
	ASSERT_TRUE(serverVT.read_frame(frame));
	EXPECT_EQ((GetParam() >= 5 ? 0xD3 : 0xDF), frame.data[0]);

	// Older VT5/6 servers can ignore extended queries; silent standard queries recover too.
	time_source.simulate_delay_ms(2994);
	client->test_wrapper_refresh_vt_status();
	client->update();
	EXPECT_EQ(State::WaitForGetVersionsResponse, client->state);
	time_source.simulate_delay_ms(2);
	client->test_wrapper_refresh_vt_status();
	client->update();
	ASSERT_EQ(State::UploadObjectPool, client->state);

	std::vector<std::uint8_t> response = { static_cast<std::uint8_t>(GetParam() >= 5 ? 0xD3 : 0xE0), 1 };
	const std::string label = "0123456789abcdef";
	const std::size_t labelLength = GetParam() >= 5 ? 32 : 7;
	response.insert(response.end(), label.begin(), label.begin() + std::min(label.size(), labelLength));
	response.resize(2 + labelLength, ' ');
	client->test_wrapper_process_rx_message(create_vt_to_ecu_message(response), client.get());
	EXPECT_EQ(State::UploadObjectPool, client->state);
	finish_upload();
}

TEST_P(VirtualTerminalVersionQueryTest, UnsupportedQueryUploadsImmediately)
{
	reject_query(static_cast<std::uint8_t>(GetParam() >= 5 ? 0xDF : 0xD3));
	client->update();
	EXPECT_EQ(State::WaitForGetVersionsResponse, client->state);
	reject_query(static_cast<std::uint8_t>(GetParam() >= 5 ? 0xD3 : 0xDF));
	client->update();
	ASSERT_EQ(State::UploadObjectPool, client->state);
	finish_upload();
}

TEST_P(VirtualTerminalVersionQueryTest, LostTerminalStatusDoesNotStartAnUpload)
{
	reject_query(static_cast<std::uint8_t>(GetParam() >= 5 ? 0xD3 : 0xDF));
	time_source.simulate_delay_ms(3001);
	client->update();
	EXPECT_EQ(State::Disconnected, client->state);
}

TEST_P(VirtualTerminalVersionQueryTest, OnlyDirectedUnknownFunctionsAreAnsweredAndOnlyFromVersion5)
{
	constexpr auto PGN = static_cast<std::uint32_t>(CANLibParameterGroupNumber::VirtualTerminalToECU);
	const auto otherVT = test_helpers::force_claim_partnered_control_function(0xDB, 0);
	std::vector<std::vector<std::uint8_t>> expectedReplies;
	if (GetParam() >= 5)
	{
		expectedReplies.push_back({ 0xFD, 0x50, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
	}

	const auto broadcastReplies = send_unknown_function_and_read_replies(test_helpers::create_message_frame_broadcast(6, PGN, vtPartner, { 0x50, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF }));
	const auto otherBroadcastReplies = send_unknown_function_and_read_replies(test_helpers::create_message_frame_broadcast(6, PGN, otherVT, { 0x50, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF }));
	const auto directedReplies = send_unknown_function_and_read_replies(test_helpers::create_message_frame(6, PGN, internalECU, vtPartner, { 0x50, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF }));

	EXPECT_TRUE(broadcastReplies.empty());
	EXPECT_TRUE(otherBroadcastReplies.empty());
	EXPECT_EQ(expectedReplies, directedReplies);
}

INSTANTIATE_TEST_SUITE_P(StandardAndExtended, VirtualTerminalVersionQueryTest, ::testing::Values<std::uint8_t>(3, 4, 5, 6));

TEST_F(VirtualTerminalTest, UnsentVersionQueryRetainsTheSendFailure)
{
	using State = VirtualTerminalClient::StateMachineState;
	auto internalECU = CANNetworkManager::CANNetwork.create_internal_control_function(NAME(0), 0, 0x41);
	std::vector<NAMEFilter> vtNameFilters = { NAMEFilter(NAME::NAMEParameters::FunctionCode, static_cast<std::uint8_t>(NAME::Function::VirtualTerminal)) };
	auto vtPartner = CANNetworkManager::CANNetwork.create_partnered_control_function(0, vtNameFilters);
	DerivedTestVTClient client(vtPartner, internalECU);
	client.test_wrapper_set_state(State::SendGetVersions);
	time_source.simulate_delay_ms(3001);
	client.test_wrapper_refresh_vt_status();
	client.update();
	EXPECT_EQ(State::Failed, client.state);
	CANNetworkManager::CANNetwork.deactivate_control_function(vtPartner);
	CANNetworkManager::CANNetwork.deactivate_control_function(internalECU);
}

TEST_F(VirtualTerminalTest, ObjectPoolParsingWaitsForThreeConsecutiveIdleStatusMessages)
{
	using State = VirtualTerminalClient::StateMachineState;
	auto internalECU = CANNetworkManager::CANNetwork.create_internal_control_function(NAME(0), 0, 0x26);
	std::vector<NAMEFilter> vtNameFilters = { NAMEFilter(NAME::NAMEParameters::FunctionCode, static_cast<std::uint8_t>(NAME::Function::VirtualTerminal)) };
	auto vtPartner = CANNetworkManager::CANNetwork.create_partnered_control_function(0, vtNameFilters);
	DerivedTestVTClient clientUnderTest(vtPartner, internalECU);
	clientUnderTest.connectedVTVersion = 3;

	const auto receive_status = [&](bool parsing) {
		CANIdentifier identifier(CANIdentifier::Type::Extended, static_cast<std::uint32_t>(CANLibParameterGroupNumber::VirtualTerminalToECU), CANIdentifier::CANPriority::PriorityDefault6, 0xFF, 0x27);
		CANMessage message(CANMessage::Type::Receive,
		                   identifier,
		                   { 0xFE, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, static_cast<std::uint8_t>(parsing ? 0x10 : 0x00), 0xFF },
		                   vtPartner,
		                   nullptr,
		                   0);
		clientUnderTest.test_wrapper_process_rx_message(message, &clientUnderTest);
		clientUnderTest.update();
	};

	for (const auto waitState : { State::WaitForEndOfObjectPoolResponse, State::WaitForLoadVersionResponse })
	{
		SCOPED_TRACE(static_cast<int>(waitState));
		clientUnderTest.test_wrapper_set_state(waitState);

		// Parsing can exceed the old three-second response timeout while VT status stays fresh.
		for (int seconds = 0; seconds < 4; ++seconds)
		{
			time_source.simulate_delay_ms(1000);
			receive_status(true);
			EXPECT_EQ(waitState, clientUnderTest.state);
		}

		receive_status(false);
		receive_status(false);
		EXPECT_EQ(waitState, clientUnderTest.state);
		receive_status(true); // Parsing resumes, resetting the consecutive idle count.
		receive_status(false);
		receive_status(false);
		EXPECT_EQ(waitState, clientUnderTest.state);
		receive_status(false);
		EXPECT_EQ(State::Failed, clientUnderTest.state);
	}

	CANNetworkManager::CANNetwork.deactivate_control_function(vtPartner);
	CANNetworkManager::CANNetwork.deactivate_control_function(internalECU);
}

TEST_F(VirtualTerminalTest, ObjectPoolUploadWaitsForATransferFromAnEarlierConnection)
{
	using State = VirtualTerminalClient::StateMachineState;
	AuxiliaryTestCAN can(time_source);

	// The first part needs ETP, the second fits in TP
	DerivedTestVTClient clientUnderTest(can.partner, can.ecu);
	const std::vector<std::uint8_t> firstPart(2000, 0x00);
	const std::vector<std::uint8_t> secondPart(30, 0x00);
	clientUnderTest.set_object_pool(0, firstPart.data(), static_cast<std::uint32_t>(firstPart.size()));
	clientUnderTest.set_object_pool(1, secondPart.data(), static_cast<std::uint32_t>(secondPart.size()));

	clientUnderTest.test_wrapper_set_state(State::UploadObjectPool);
	clientUnderTest.update();
	auto sessions = CANNetworkManager::CANNetwork.get_active_transport_protocol_sessions(0);
	ASSERT_EQ(1u, sessions.size());
	const auto oldTransfer = sessions.front();
	EXPECT_EQ(2001u, oldTransfer->get_message_length());

	// The connection is reset and comes back while the first part's ETP still waits for a CTS
	clientUnderTest.test_wrapper_set_state(State::Disconnected);
	clientUnderTest.test_wrapper_set_state(State::UploadObjectPool);
	clientUnderTest.update();
	sessions = CANNetworkManager::CANNetwork.get_active_transport_protocol_sessions(0);
	ASSERT_EQ(1u, sessions.size());
	EXPECT_EQ(oldTransfer, sessions.front()); // Neither part is started next to it

	// The old ETP times out. Its failure isn't taken as the new upload's
	time_source.update_for_ms(1300);
	clientUnderTest.update();
	EXPECT_EQ(State::UploadObjectPool, clientUnderTest.state);
	sessions = CANNetworkManager::CANNetwork.get_active_transport_protocol_sessions(0);
	ASSERT_EQ(1u, sessions.size());
	EXPECT_NE(oldTransfer, sessions.front());
	EXPECT_EQ(2001u, sessions.front()->get_message_length());
}

TEST_F(VirtualTerminalTest, ObjectPoolUploadWaitsForALaterPartFromAnEarlierConnection)
{
	using State = VirtualTerminalClient::StateMachineState;
	AuxiliaryTestCAN can(time_source);

	// The first part fits in TP, the second needs ETP
	DerivedTestVTClient clientUnderTest(can.partner, can.ecu);
	const std::vector<std::uint8_t> firstPart(20, 0x00);
	const std::vector<std::uint8_t> secondPart(2000, 0x00);
	clientUnderTest.set_object_pool(0, firstPart.data(), static_cast<std::uint32_t>(firstPart.size()));
	clientUnderTest.set_object_pool(1, secondPart.data(), static_cast<std::uint32_t>(secondPart.size()));

	// The VT receives the first part, then the second part's ETP starts
	clientUnderTest.test_wrapper_set_state(State::UploadObjectPool);
	clientUnderTest.update();
	EXPECT_EQ(21u, receive_ecu_to_vt_payload(can, time_source).size());
	clientUnderTest.update();
	auto sessions = CANNetworkManager::CANNetwork.get_active_transport_protocol_sessions(0);
	ASSERT_EQ(1u, sessions.size());
	const auto oldTransfer = sessions.front();
	EXPECT_EQ(2001u, oldTransfer->get_message_length());

	// The connection is reset and comes back while the second part's ETP still waits for a CTS.
	// The first part fits in TP, which doesn't know about the ETP session.
	clientUnderTest.test_wrapper_set_state(State::Disconnected);
	clientUnderTest.test_wrapper_set_state(State::UploadObjectPool);
	clientUnderTest.update();
	sessions = CANNetworkManager::CANNetwork.get_active_transport_protocol_sessions(0);
	ASSERT_EQ(1u, sessions.size());
	EXPECT_EQ(oldTransfer, sessions.front());

	// The old ETP times out. Its failure isn't taken as the new upload's, which starts over with the first part
	time_source.update_for_ms(1300);
	clientUnderTest.update();
	EXPECT_EQ(State::UploadObjectPool, clientUnderTest.state);
	sessions = CANNetworkManager::CANNetwork.get_active_transport_protocol_sessions(0);
	ASSERT_EQ(1u, sessions.size());
	EXPECT_EQ(21u, sessions.front()->get_message_length());
}

TEST_F(VirtualTerminalTest, RejectedObjectPoolIsNotSentAgainUntilTheVTGoesAway)
{
	using State = VirtualTerminalClient::StateMachineState;
	auto internalECU = CANNetworkManager::CANNetwork.create_internal_control_function(NAME(0), 0, 0x26);
	std::vector<NAMEFilter> vtNameFilters = { NAMEFilter(NAME::NAMEParameters::FunctionCode, static_cast<std::uint8_t>(NAME::Function::VirtualTerminal)) };
	auto vtPartner = CANNetworkManager::CANNetwork.create_partnered_control_function(0, vtNameFilters);
	DerivedTestVTClient clientUnderTest(vtPartner, internalECU);

	const auto receive_status = [&]() {
		CANIdentifier identifier(CANIdentifier::Type::Extended, static_cast<std::uint32_t>(CANLibParameterGroupNumber::VirtualTerminalToECU), CANIdentifier::CANPriority::PriorityDefault6, 0xFF, 0x27);
		CANMessage message(CANMessage::Type::Receive, identifier, { 0xFE, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x00, 0xFF }, vtPartner, nullptr, 0);
		clientUnderTest.test_wrapper_process_rx_message(message, &clientUnderTest);
	};

	receive_status();
	clientUnderTest.test_wrapper_set_state(State::WaitForEndOfObjectPoolResponse);
	clientUnderTest.test_wrapper_process_rx_message(create_vt_to_ecu_message({ 0x12, 0x01, 0xE8, 0x03, 0xE9, 0x03, 0x02, 0xFF }), &clientUnderTest);
	EXPECT_EQ(State::Failed, clientUnderTest.state);

	// Well past the usual 5 s retry, but the VT that rejected the pool is still there
	for (int seconds = 0; seconds < 10; ++seconds)
	{
		time_source.simulate_delay_ms(1000);
		receive_status();
		clientUnderTest.update();
		EXPECT_EQ(State::Failed, clientUnderTest.state);
	}

	// The VT may NACK our auxiliary input maintenance now that it has dropped the working set
	CANIdentifier nackIdentifier(CANIdentifier::Type::Extended, static_cast<std::uint32_t>(CANLibParameterGroupNumber::Acknowledge), CANIdentifier::CANPriority::PriorityDefault6, 0x26, 0x27);
	clientUnderTest.test_wrapper_process_rx_message(CANMessage(CANMessage::Type::Receive, nackIdentifier, { 1, 0xFF, 0xFF, 0xFF, 0xFF, 0x00, 0xE7, 0x00 }, vtPartner, internalECU, 0), &clientUnderTest);
	clientUnderTest.update();
	EXPECT_EQ(State::Failed, clientUnderTest.state);

	time_source.simulate_delay_ms(3001);
	clientUnderTest.update();
	EXPECT_EQ(State::Disconnected, clientUnderTest.state);

	// A plain failure still retries after 5 s
	clientUnderTest.update();
	clientUnderTest.test_wrapper_set_state(State::Failed);
	time_source.simulate_delay_ms(5001);
	receive_status();
	clientUnderTest.update();
	EXPECT_EQ(State::Disconnected, clientUnderTest.state);

	CANNetworkManager::CANNetwork.deactivate_control_function(vtPartner);
	CANNetworkManager::CANNetwork.deactivate_control_function(internalECU);
}

TEST_F(VirtualTerminalTest, StoreVersionTimeoutKeepsTheUploadedPool)
{
	auto internalECU = CANNetworkManager::CANNetwork.create_internal_control_function(NAME(0), 0, 0x26);
	std::vector<NAMEFilter> vtNameFilters = { NAMEFilter(NAME::NAMEParameters::FunctionCode, static_cast<std::uint8_t>(NAME::Function::VirtualTerminal)) };
	auto vtPartner = CANNetworkManager::CANNetwork.create_partnered_control_function(0, vtNameFilters);
	DerivedTestVTClient clientUnderTest(vtPartner, internalECU);

	const auto receive_status = [&]() {
		CANIdentifier identifier(CANIdentifier::Type::Extended, static_cast<std::uint32_t>(CANLibParameterGroupNumber::VirtualTerminalToECU), CANIdentifier::CANPriority::PriorityDefault6, 0xFF, 0x27);
		CANMessage message(CANMessage::Type::Receive, identifier, { 0xFE, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x00, 0xFF }, vtPartner, nullptr, 0);
		clientUnderTest.test_wrapper_process_rx_message(message, &clientUnderTest);
	};

	clientUnderTest.test_wrapper_set_state(VirtualTerminalClient::StateMachineState::WaitForStoreVersionResponse);
	for (int seconds = 0; seconds < 6; ++seconds)
	{
		time_source.simulate_delay_ms(1000);
		receive_status();
		clientUnderTest.update();
	}
	EXPECT_EQ(VirtualTerminalClient::StateMachineState::Connected, clientUnderTest.state);

	// A late response is ignored, the pool stays in use
	clientUnderTest.test_wrapper_process_rx_message(create_vt_to_ecu_message({ 0xD4, 0xFF, 0xFF, 0xFF, 0xFF, 0x00, 0xFF, 0xFF }), &clientUnderTest);
	clientUnderTest.update();
	EXPECT_EQ(VirtualTerminalClient::StateMachineState::Connected, clientUnderTest.state);

	CANNetworkManager::CANNetwork.deactivate_control_function(vtPartner);
	CANNetworkManager::CANNetwork.deactivate_control_function(internalECU);
}
