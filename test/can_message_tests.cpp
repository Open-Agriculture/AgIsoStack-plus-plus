//
// Created by abyl on 14.02.24.
//

#include <gtest/gtest.h>
#include "isobus/hardware_integration/can_hardware_interface.hpp"
#include "isobus/hardware_integration/virtual_can_plugin.hpp"
#include "isobus/isobus/can_message.hpp"
#include "isobus/isobus/can_message_frame.hpp"
#include "isobus/isobus/can_network_manager.hpp"

#include "helpers/control_function_helpers.hpp"

using namespace isobus;

std::uint64_t value64;
std::uint32_t value32;
std::uint16_t value16;

constexpr std::uint64_t EXPECTED_TIMESTAMP = 1000000;

void callback(const CANMessage &message, void *)
{
	EXPECT_EQ(EXPECTED_TIMESTAMP, message.get_timestamp_us());
	value16 = message.get_int16_at(0);
	EXPECT_EQ(value16, 513);
	value16 = message.get_int16_at(0, CANMessage::ByteFormat::BigEndian);
	EXPECT_EQ(value16, 258);
	value32 = message.get_uint24_at(0);
	EXPECT_EQ(value32, 197121);
	value32 = message.get_uint24_at(0, CANMessage::ByteFormat::BigEndian);
	EXPECT_EQ(value32, 66051);
	value32 = message.get_int24_at(0);
	EXPECT_EQ(value32, 197121);
	value32 = message.get_int24_at(0, CANMessage::ByteFormat::BigEndian);
	EXPECT_EQ(value32, 66051);
	value32 = message.get_uint32_at(0);
	EXPECT_EQ(value32, 67305985);
	value32 = message.get_uint32_at(0, CANMessage::ByteFormat::BigEndian);
	EXPECT_EQ(value32, 16909060);
	value32 = message.get_int32_at(0);
	EXPECT_EQ(value32, 67305985);
	value32 = message.get_int32_at(0, CANMessage::ByteFormat::BigEndian);
	EXPECT_EQ(value32, 16909060);
	value64 = message.get_int64_at(0);
	EXPECT_EQ(value64, 578437695752307201);
	value64 = message.get_int64_at(0, CANMessage::ByteFormat::BigEndian);
	EXPECT_EQ(value64, 72623859790382856);
	value64 = message.get_data_custom_length(8, 16);
	EXPECT_EQ(value64, 770);
	value64 = message.get_data_custom_length(8, 16, CANMessage::ByteFormat::BigEndian);
	EXPECT_EQ(value64, 515);
	value64 = message.get_data_custom_length(8, 15);
	EXPECT_EQ(value64, 258);
	value64 = message.get_data_custom_length(8, 15, CANMessage::ByteFormat::BigEndian);
	EXPECT_EQ(value64, 513);
	value64 = message.get_data_custom_length(14, 3);
	EXPECT_EQ(value64, 4);
	value64 = message.get_data_custom_length(14, 3, CANMessage::ByteFormat::BigEndian);
	EXPECT_EQ(value64, 4);
	value64 = message.get_data_custom_length(63, 999999);
	EXPECT_EQ(value64, 0);
	value64 = message.get_data_custom_length(65748321, 1);
	EXPECT_EQ(value64, 0);
	value64 = message.get_data_custom_length(56, 8);
	EXPECT_EQ(value64, 8);
	value64 = message.get_data_custom_length(57, 8);
	EXPECT_EQ(value64, 0);
}

TEST(CAN_MESSAGE_TESTS, DataCorrectnessTest)
{
	CANHardwareInterface::set_number_of_can_channels(1);
	CANHardwareInterface::assign_can_channel_frame_handler(0, std::make_shared<VirtualCANPlugin>());
	CANHardwareInterface::start();
	CANNetworkManager::CANNetwork.update();
	CANNetworkManager::CANNetwork.add_global_parameter_group_number_callback(0xE100, callback, nullptr);

	CANMessageFrame testFrame = {};
	// First we are sending with EE00 PGN so manager could add to its control function list
	testFrame.identifier = 0x18EEFFAA;
	testFrame.isExtendedFrame = true;
	testFrame.dataLength = 8;
	testFrame.data[0] = 0x01;
	testFrame.data[1] = 0x02;
	testFrame.data[2] = 0x03;
	testFrame.data[3] = 0x04;
	testFrame.data[4] = 0x05;
	testFrame.data[5] = 0x06;
	testFrame.data[6] = 0x07;
	testFrame.data[7] = 0x08;
	CANNetworkManager::CANNetwork.process_receive_can_message_frame(testFrame);
	CANNetworkManager::CANNetwork.update();
	testFrame.identifier = 0x18E1FFAA;
	testFrame.timestamp_us = EXPECTED_TIMESTAMP;
	CANNetworkManager::CANNetwork.process_receive_can_message_frame(testFrame);
	CANNetworkManager::CANNetwork.update();
	CANNetworkManager::CANNetwork.remove_global_parameter_group_number_callback(0xE100, callback, nullptr);
	CANHardwareInterface::stop();
}

TEST(CAN_MESSAGE_TESTS, DefaultTimestampIsZero)
{
	{
		const std::uint8_t data[] = { 0x01, 0x02 };

		CANMessage message{
			CANMessage::Type::Receive,
			CANIdentifier{ 0x18E1FFAA },
			data,
			sizeof(data),
			nullptr,
			nullptr,
			0,
		};

		EXPECT_EQ(0, message.get_timestamp_us());
	}

	{
		const CANMessage message{
			CANMessage::Type::Receive,
			CANIdentifier{ 0x18E1FFAA },
			std::vector<std::uint8_t>{ 0x01, 0x02 },
			nullptr,
			nullptr,
			0,
		};

		EXPECT_EQ(0, message.get_timestamp_us());
	}
}

TEST(CAN_MESSAGE_TESTS, OnlyMessagesToTheGlobalAddressAreBroadcasts)
{
	const std::uint8_t data[] = { 0x01, 0x02 };
	auto is_broadcast = [&data](std::uint32_t identifier, std::shared_ptr<ControlFunction> destination) {
		return CANMessage(CANMessage::Type::Receive, CANIdentifier{ identifier }, data, sizeof(data), nullptr, destination, 0).is_broadcast();
	};

	EXPECT_TRUE(is_broadcast(0x18E1FFAA, nullptr));
	EXPECT_TRUE(is_broadcast(0x18FEEBAA, nullptr));
	EXPECT_FALSE(is_broadcast(0x18E177AA, nullptr)) << "address nobody has claimed";
	EXPECT_FALSE(is_broadcast(0x18E1FEAA, nullptr)) << "null address";
	EXPECT_FALSE(is_broadcast(0x18FEEBAA, test_helpers::create_mock_control_function(0x77))) << "as delivered by the transport protocol";
}

TEST(CAN_MESSAGE_TESTS, Signed24BitValuesKeepTheirSign)
{
	struct EncodedValue
	{
		std::int32_t value;
		std::vector<std::uint8_t> littleEndian;
		std::vector<std::uint8_t> bigEndian;
	};
	const std::vector<EncodedValue> encodedValues = {
		{ -1, { 0xFF, 0xFF, 0xFF }, { 0xFF, 0xFF, 0xFF } },
		{ -5000, { 0x78, 0xEC, 0xFF }, { 0xFF, 0xEC, 0x78 } },
		{ -8388608, { 0x00, 0x00, 0x80 }, { 0x80, 0x00, 0x00 } },
		{ 8388607, { 0xFF, 0xFF, 0x7F }, { 0x7F, 0xFF, 0xFF } },
		{ 0, { 0x00, 0x00, 0x00 }, { 0x00, 0x00, 0x00 } },
	};

	for (const auto &encoded : encodedValues)
	{
		const CANMessage littleEndianMessage(CANMessage::Type::Receive, CANIdentifier{ 0x18E1FFAA }, encoded.littleEndian, nullptr, nullptr, 0);
		const CANMessage bigEndianMessage(CANMessage::Type::Receive, CANIdentifier{ 0x18E1FFAA }, encoded.bigEndian, nullptr, nullptr, 0);

		EXPECT_EQ(encoded.value, littleEndianMessage.get_int24_at(0)) << encoded.value << " in little endian";
		EXPECT_EQ(encoded.value, bigEndianMessage.get_int24_at(0, CANMessage::ByteFormat::BigEndian)) << encoded.value << " in big endian";
	}
}

TEST(CAN_MESSAGE_TESTS, ExplicitTimestampIsPreserved)
{
	{
		const std::uint8_t data[] = { 0x01, 0x02 };

		CANMessage message{
			CANMessage::Type::Receive,
			CANIdentifier{ 0x18E1FFAA },
			data,
			sizeof(data),
			nullptr,
			nullptr,
			0,
			EXPECTED_TIMESTAMP,
		};

		EXPECT_EQ(EXPECTED_TIMESTAMP, message.get_timestamp_us());
	}

	{
		CANMessage message{
			CANMessage::Type::Receive,
			CANIdentifier{ 0x18FEFFFE },
			std::vector<std::uint8_t>{ 0x01, 0x02 },
			nullptr,
			nullptr,
			0,
			EXPECTED_TIMESTAMP,
		};

		EXPECT_EQ(EXPECTED_TIMESTAMP, message.get_timestamp_us());
	}
}
