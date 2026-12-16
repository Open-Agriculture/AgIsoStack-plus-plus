#include <gtest/gtest.h>

#include "isobus/isobus/can_extended_transport_protocol.hpp"

#include "helpers/control_function_helpers.hpp"
#include "helpers/messaging_helpers.hpp"
#include "helpers/test_fixture.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <map>
#include <mutex>
#include <thread>
#include <vector>

using namespace isobus;

class ExtendedTransportProtocolTest : public AgIsoStackTestFixture
{
	// Wrapper to give tests a more meaningful name - no content.
};

// A transmit started on one thread while update() runs on another, as an application thread does
// beside the stack's own: each session sends its RTS once, and the sessions list stays intact. Both
// threads used to run the first state of the new session's state machine (now and then both sent
// the RTS), and the session was added to the list with no lock while update() walked it.
TEST_F(ExtendedTransportProtocolTest, TransmitFromAnotherThreadSendsOneRequestToSend)
{
	constexpr std::uint8_t RECEIVERS = 200;
	std::vector<std::uint8_t> dataToSend(2000, 0x55);

	auto originator = test_helpers::create_mock_internal_control_function(0x01);
	std::vector<std::shared_ptr<ControlFunction>> receivers;
	for (std::uint8_t i = 0; i < RECEIVERS; i++)
	{
		receivers.push_back(test_helpers::create_mock_control_function(static_cast<std::uint8_t>(0x10 + i)));
	}

	std::mutex countsMutex;
	std::map<std::uint8_t, int> requestsToSend; // per receiver address
	auto sendFrameCallback = [&](std::uint32_t parameterGroupNumber,
	                             CANDataSpan data,
	                             std::shared_ptr<InternalControlFunction>,
	                             std::shared_ptr<ControlFunction> destinationControlFunction,
	                             CANIdentifier::CANPriority) {
		if ((parameterGroupNumber == 0xC800) && (data[0] == 20))
		{
			std::lock_guard<std::mutex> lock(countsMutex);
			requestsToSend[destinationControlFunction->get_address()]++;
		}
		return true;
	};

	CANNetworkConfiguration configuration;
	configuration.set_max_number_transport_protocol_sessions(RECEIVERS);
	ExtendedTransportProtocolManager manager(sendFrameCallback, nullptr, &configuration);

	std::atomic<bool> stop{ false };
	std::thread stackThread([&]() {
		while (!stop)
		{
			manager.update();
		}
	});
	for (auto &receiver : receivers)
	{
		auto data = std::unique_ptr<CANMessageData>(new CANMessageDataView(dataToSend.data(), dataToSend.size()));
		ASSERT_TRUE(manager.protocol_transmit_message(0xFEEB, data, originator, receiver, nullptr, nullptr));
	}
	stop = true;
	stackThread.join();

	EXPECT_EQ(manager.get_sessions().size(), RECEIVERS);
	ASSERT_EQ(requestsToSend.size(), RECEIVERS);
	for (const auto &entry : requestsToSend)
	{
		EXPECT_EQ(entry.second, 1) << "receiver 0x" << std::hex << static_cast<int>(entry.first);
	}
}

// Refused before the receive buffer is allocated, so one frame announcing 4 GiB cannot exhaust memory
TEST_F(ExtendedTransportProtocolTest, RequestToSendWithInvalidSizeIsAborted)
{
	auto originator = test_helpers::create_mock_control_function(0x01);
	auto receiver = test_helpers::create_mock_internal_control_function(0x0B);

	std::vector<std::uint8_t> abortReasons;
	auto sendFrameCallback = [&](std::uint32_t parameterGroupNumber,
	                             CANDataSpan data,
	                             std::shared_ptr<InternalControlFunction>,
	                             std::shared_ptr<ControlFunction> destinationControlFunction,
	                             CANIdentifier::CANPriority) {
		EXPECT_EQ(parameterGroupNumber, 0xC800);
		EXPECT_EQ(destinationControlFunction, originator);
		EXPECT_EQ(data[0], 255); // Abort control byte
		abortReasons.push_back(data[1]);
		return true;
	};

	CANNetworkConfiguration configuration;
	ExtendedTransportProtocolManager manager(sendFrameCallback, nullptr, &configuration);

	for (const std::uint32_t size : { 117440506u, 0xFFFFFFFFu })
	{
		manager.process_message(test_helpers::create_message(7,
		                                                     0xC800,
		                                                     receiver,
		                                                     originator,
		                                                     { 20, // RTS control byte
		                                                       static_cast<std::uint8_t>(size & 0xFF),
		                                                       static_cast<std::uint8_t>((size >> 8) & 0xFF),
		                                                       static_cast<std::uint8_t>((size >> 16) & 0xFF),
		                                                       static_cast<std::uint8_t>(size >> 24),
		                                                       0xEB,
		                                                       0xFE,
		                                                       0x00 }));
		EXPECT_FALSE(manager.has_session(originator, receiver)) << size;
	}
	EXPECT_EQ(abortReasons, std::vector<std::uint8_t>({ 250, 250 }));
}

TEST_F(ExtendedTransportProtocolTest, RequestToSendAboveTheConfiguredReceiveSizeIsAborted)
{
	auto originator = test_helpers::create_mock_control_function(0x01);
	auto receiver = test_helpers::create_mock_internal_control_function(0x0B);

	std::vector<std::uint8_t> sentControlBytes;
	auto sendFrameCallback = [&](std::uint32_t parameterGroupNumber,
	                             CANDataSpan data,
	                             std::shared_ptr<InternalControlFunction>,
	                             std::shared_ptr<ControlFunction>,
	                             CANIdentifier::CANPriority) {
		if (0xC800 == parameterGroupNumber)
		{
			sentControlBytes.push_back(data[0]);
			if (255 == data[0])
			{
				sentControlBytes.push_back(data[1]); // Abort reason
			}
		}
		return true;
	};

	CANNetworkConfiguration configuration;
	EXPECT_EQ(117440505U, configuration.get_max_extended_transport_protocol_receive_size()); // The protocol maximum by default
	configuration.set_max_extended_transport_protocol_receive_size(100000);
	EXPECT_EQ(100000U, configuration.get_max_extended_transport_protocol_receive_size());
	ExtendedTransportProtocolManager manager(sendFrameCallback, nullptr, &configuration);

	const auto request_to_send = [&](std::uint32_t size) {
		manager.process_message(test_helpers::create_message(7,
		                                                     0xC800,
		                                                     receiver,
		                                                     originator,
		                                                     { 20, // RTS control byte
		                                                       static_cast<std::uint8_t>(size & 0xFF),
		                                                       static_cast<std::uint8_t>((size >> 8) & 0xFF),
		                                                       static_cast<std::uint8_t>((size >> 16) & 0xFF),
		                                                       static_cast<std::uint8_t>(size >> 24),
		                                                       0xEB,
		                                                       0xFE,
		                                                       0x00 }));
	};

	// Above the limit: aborted before anything is allocated
	request_to_send(100001);
	EXPECT_FALSE(manager.has_session(originator, receiver));
	EXPECT_EQ(sentControlBytes, std::vector<std::uint8_t>({ 255, 250 }));

	// At the limit: accepted
	sentControlBytes.clear();
	request_to_send(100000);
	EXPECT_TRUE(manager.has_session(originator, receiver));
	EXPECT_EQ(std::vector<std::uint8_t>({ 21 }), sentControlBytes); // Answered with a CTS, not an abort

	// A limit above the protocol maximum is capped
	configuration.set_max_extended_transport_protocol_receive_size(0xFFFFFFFF);
	EXPECT_EQ(117440505U, configuration.get_max_extended_transport_protocol_receive_size());
}

// The DPO covers as many packets as the receiver's CTS allows, whatever that is. Some VTs reject
// an object pool sent with fewer packets per DPO than their CTS allowed, even though the
// transfer itself completes.
TEST_F(ExtendedTransportProtocolTest, DataPacketOffsetFollowsTheClearToSend)
{
	constexpr std::uint32_t MESSAGE_LENGTH = 3000; // 429 packets
	std::vector<std::uint8_t> dataToSend(MESSAGE_LENGTH, 0x55);

	auto originator = test_helpers::create_mock_internal_control_function(0x01);
	auto receiver = test_helpers::create_mock_control_function(0x02);

	std::vector<std::uint8_t> packetsPerDataPacketOffset;
	std::uint32_t dataPackets = 0;
	auto sendFrameCallback = [&](std::uint32_t parameterGroupNumber,
	                             CANDataSpan data,
	                             std::shared_ptr<InternalControlFunction>,
	                             std::shared_ptr<ControlFunction>,
	                             CANIdentifier::CANPriority) {
		if ((parameterGroupNumber == 0xC800) && (data[0] == 22))
		{
			packetsPerDataPacketOffset.push_back(data[1]);
		}
		else if (parameterGroupNumber == 0xC700)
		{
			dataPackets++;
		}
		return true;
	};

	CANNetworkConfiguration configuration;
	ExtendedTransportProtocolManager manager(sendFrameCallback, nullptr, &configuration);

	auto clearToSend = [&](std::uint8_t numberOfPackets, std::uint32_t nextPacket) {
		manager.process_message(test_helpers::create_message(7,
		                                                     0xC800,
		                                                     originator,
		                                                     receiver,
		                                                     { 21,
		                                                       numberOfPackets,
		                                                       static_cast<std::uint8_t>(nextPacket & 0xFF),
		                                                       static_cast<std::uint8_t>((nextPacket >> 8) & 0xFF),
		                                                       static_cast<std::uint8_t>((nextPacket >> 16) & 0xFF),
		                                                       0xEB,
		                                                       0xFE,
		                                                       0x00 }));
		manager.update(); // Sends the DPO
		manager.update(); // Sends the data packets
	};

	auto data = std::unique_ptr<CANMessageData>(new CANMessageDataView(dataToSend.data(), dataToSend.size()));
	ASSERT_TRUE(manager.protocol_transmit_message(0xFEEB, data, originator, receiver, nullptr, nullptr));
	manager.update();

	clearToSend(255, 1);
	clearToSend(30, 256);
	clearToSend(50, 286);
	clearToSend(255, 336);

	EXPECT_EQ(packetsPerDataPacketOffset, (std::vector<std::uint8_t>{ 255, 30, 50, 94 }));
	EXPECT_EQ(dataPackets, 429u);

	// A configured maximum still limits the DPO below the CTS
	configuration.set_number_of_packets_per_dpo_message(16);
	packetsPerDataPacketOffset.clear();
	auto otherReceiver = test_helpers::create_mock_control_function(0x03);
	data = std::unique_ptr<CANMessageData>(new CANMessageDataView(dataToSend.data(), dataToSend.size()));
	ASSERT_TRUE(manager.protocol_transmit_message(0xFEEB, data, originator, otherReceiver, nullptr, nullptr));
	manager.update();
	manager.process_message(test_helpers::create_message(7, 0xC800, originator, otherReceiver, { 21, 255, 1, 0, 0, 0xEB, 0xFE, 0x00 }));
	manager.update();
	EXPECT_EQ(packetsPerDataPacketOffset, (std::vector<std::uint8_t>{ 16 }));
}

// The CTS the stack sends when it receives ETP has its own limit, so letting the DPO follow the
// receiver's CTS on transmit doesn't make the stack ask for 255 packets at a time.
TEST_F(ExtendedTransportProtocolTest, ClearToSendUsesTheReceiveLimit)
{
	auto originator = test_helpers::create_mock_control_function(0x04);
	auto receiver = test_helpers::create_mock_internal_control_function(0x05);

	std::vector<std::uint8_t> packetsPerClearToSend;
	auto sendFrameCallback = [&](std::uint32_t parameterGroupNumber,
	                             CANDataSpan data,
	                             std::shared_ptr<InternalControlFunction>,
	                             std::shared_ptr<ControlFunction>,
	                             CANIdentifier::CANPriority) {
		if ((parameterGroupNumber == 0xC800) && (data[0] == 21))
		{
			packetsPerClearToSend.push_back(data[1]);
		}
		return true;
	};

	CANNetworkConfiguration configuration;
	ExtendedTransportProtocolManager manager(sendFrameCallback, nullptr, &configuration);

	// 3000 bytes: 0x00000BB8
	manager.process_message(test_helpers::create_message(7, 0xC800, receiver, originator, { 20, 0xB8, 0x0B, 0x00, 0x00, 0xEB, 0xFE, 0x00 }));
	manager.update();
	ASSERT_EQ(packetsPerClearToSend, (std::vector<std::uint8_t>{ 16 }));

	configuration.set_number_of_packets_per_etp_cts_message(50);
	auto otherOriginator = test_helpers::create_mock_control_function(0x06);
	packetsPerClearToSend.clear();
	manager.process_message(test_helpers::create_message(7, 0xC800, receiver, otherOriginator, { 20, 0xB8, 0x0B, 0x00, 0x00, 0xEB, 0xFE, 0x00 }));
	manager.update();
	EXPECT_EQ(packetsPerClearToSend, (std::vector<std::uint8_t>{ 50 }));
}

TEST_F(ExtendedTransportProtocolTest, RequestToSendForAnotherPgnIsRejected)
{
	auto originator = test_helpers::create_mock_control_function(0x01);
	auto receiver = test_helpers::create_mock_internal_control_function(0x0B);

	std::vector<std::array<std::uint8_t, 4>> aborts; // reason, PGN bytes
	auto sendFrameCallback = [&](std::uint32_t parameterGroupNumber,
	                             CANDataSpan data,
	                             std::shared_ptr<InternalControlFunction>,
	                             std::shared_ptr<ControlFunction>,
	                             CANIdentifier::CANPriority) {
		if ((0xC800 == parameterGroupNumber) && (255 == data[0]))
		{
			aborts.push_back({ data[1], data[5], data[6], data[7] });
		}
		return true;
	};

	CANNetworkConfiguration configuration;
	ExtendedTransportProtocolManager manager(sendFrameCallback, nullptr, &configuration);

	manager.process_message(test_helpers::create_message(7, 0xC800, receiver, originator, { 20, 0xB8, 0x0B, 0x00, 0x00, 0xEB, 0xFE, 0x00 }));
	manager.process_message(test_helpers::create_message(7, 0xC800, receiver, originator, { 20, 0xB8, 0x0B, 0x00, 0x00, 0xEC, 0xFE, 0x00 }));

	EXPECT_EQ(aborts, (std::vector<std::array<std::uint8_t, 4>>{ { 1, 0xEC, 0xFE, 0x00 } }));
	ASSERT_EQ(manager.get_sessions().size(), 1u);
	EXPECT_EQ(manager.get_sessions().front()->get_parameter_group_number(), 0xFEEBu);
}

class ExtendedTransportProtocolTransmitTest : public AgIsoStackTestFixture
{
public:
	void SetUp() override
	{
		AgIsoStackTestFixture::SetUp();
		for (std::size_t i = 0; i < message.size(); i++)
		{
			message[i] = static_cast<std::uint8_t>(i & 0xFF);
		}
		auto data = std::unique_ptr<CANMessageData>(new CANMessageDataView(message.data(), message.size()));
		ASSERT_TRUE(manager.protocol_transmit_message(0xFEEB, data, originator, receiver, nullptr, nullptr));
		manager.update(); // Request to send
	}

	bool record_frame(std::uint32_t parameterGroupNumber, CANDataSpan data)
	{
		if (0xC700 == parameterGroupNumber)
		{
			dataFrames.push_back({ data[0], data[1] });
		}
		else if (22 == data[0])
		{
			dataPacketOffsets.push_back(static_cast<std::uint32_t>(data[2]) | (static_cast<std::uint32_t>(data[3]) << 8) | (static_cast<std::uint32_t>(data[4]) << 16));
		}
		else if (255 == data[0])
		{
			abortReasons.push_back(data[1]);
		}
		return true;
	}

	void receive_clear_to_send(std::uint8_t packets, std::uint32_t nextPacket)
	{
		manager.process_message(test_helpers::create_message(7,
		                                                     0xC800,
		                                                     originator,
		                                                     receiver,
		                                                     { 21,
		                                                       packets,
		                                                       static_cast<std::uint8_t>(nextPacket & 0xFF),
		                                                       static_cast<std::uint8_t>((nextPacket >> 8) & 0xFF),
		                                                       static_cast<std::uint8_t>((nextPacket >> 16) & 0xFF),
		                                                       0xEB,
		                                                       0xFE,
		                                                       0x00 }));
	}

	void clear_to_send(std::uint8_t packets, std::uint32_t nextPacket)
	{
		receive_clear_to_send(packets, nextPacket);
		manager.update();
		manager.update();
	}

	void receive_end_of_message_acknowledge(std::uint32_t parameterGroupNumber)
	{
		manager.process_message(test_helpers::create_message(7,
		                                                     0xC800,
		                                                     originator,
		                                                     receiver,
		                                                     { 23,
		                                                       0xB8,
		                                                       0x0B,
		                                                       0x00,
		                                                       0x00,
		                                                       static_cast<std::uint8_t>(parameterGroupNumber & 0xFF),
		                                                       static_cast<std::uint8_t>((parameterGroupNumber >> 8) & 0xFF),
		                                                       static_cast<std::uint8_t>((parameterGroupNumber >> 16) & 0xFF) }));
	}

	std::vector<std::uint32_t> dataPacketOffsets;
	std::vector<std::uint8_t> abortReasons;
	std::vector<std::array<std::uint8_t, 2>> dataFrames; // sequence number, first data byte
	std::array<std::uint8_t, 3000> message{}; // 429 packets
	std::shared_ptr<InternalControlFunction> originator = test_helpers::create_mock_internal_control_function(0x01);
	std::shared_ptr<ControlFunction> receiver = test_helpers::create_mock_control_function(0x02);
	CANNetworkConfiguration configuration;
	ExtendedTransportProtocolManager manager{
		[this](std::uint32_t parameterGroupNumber,
		       CANDataSpan data,
		       std::shared_ptr<InternalControlFunction>,
		       std::shared_ptr<ControlFunction>,
		       CANIdentifier::CANPriority) { return record_frame(parameterGroupNumber, data); },
		nullptr,
		&configuration
	};
};

TEST_F(ExtendedTransportProtocolTransmitTest, ClearToSendRequestsRetransmission)
{
	clear_to_send(3, 1);
	clear_to_send(3, 2);

	ASSERT_EQ(dataPacketOffsets, (std::vector<std::uint32_t>{ 0, 1 }));
	ASSERT_EQ(dataFrames.size(), 6u);
	EXPECT_EQ(dataFrames[3][0], 1);
	EXPECT_EQ(dataFrames[3][1], message[7]);
	EXPECT_TRUE(abortReasons.empty());
}

TEST_F(ExtendedTransportProtocolTransmitTest, ClearToSendAfterLastPacketResendsPackets)
{
	clear_to_send(255, 1);
	clear_to_send(255, 256);
	ASSERT_EQ(dataFrames.size(), 429u);

	clear_to_send(2, 428);
	EXPECT_EQ(dataPacketOffsets, (std::vector<std::uint32_t>{ 0, 255, 427 }));
	EXPECT_EQ(dataFrames.size(), 431u);

	manager.process_message(test_helpers::create_message(7, 0xC800, originator, receiver, { 23, 0xB8, 0x0B, 0x00, 0x00, 0xEB, 0xFE, 0x00 }));
	EXPECT_FALSE(manager.has_session(originator, receiver));
	EXPECT_TRUE(abortReasons.empty());
}

TEST_F(ExtendedTransportProtocolTransmitTest, ClearToSendForUnsentPacketIsAborted)
{
	clear_to_send(1, 3); // Packets 1 and 2 weren't sent

	EXPECT_EQ(abortReasons, std::vector<std::uint8_t>({ 7 })); // Bad sequence number
	EXPECT_FALSE(manager.has_session(originator, receiver));
}

TEST_F(ExtendedTransportProtocolTransmitTest, ClearToSendHoldsTheConnection)
{
	clear_to_send(0, 0xFFFFFF);
	EXPECT_TRUE(abortReasons.empty());
	ASSERT_TRUE(manager.has_session(originator, receiver));

	clear_to_send(1, 1);
	EXPECT_EQ(dataPacketOffsets, std::vector<std::uint32_t>({ 0 }));
	EXPECT_TRUE(abortReasons.empty());
}

TEST_F(ExtendedTransportProtocolTransmitTest, ConnectionOnHoldTimesOutAfterT4)
{
	clear_to_send(0, 0xFFFFFF);

	time_source.simulate_delay_ms(1050);
	manager.update();
	EXPECT_TRUE(abortReasons.empty());

	time_source.simulate_delay_ms(1);
	manager.update();
	EXPECT_EQ(abortReasons, std::vector<std::uint8_t>({ 3 })); // Timeout
	EXPECT_FALSE(manager.has_session(originator, receiver));
}

TEST_F(ExtendedTransportProtocolTransmitTest, HoldAfterLastPacketStillAcceptsEndOfMessageAcknowledge)
{
	clear_to_send(255, 1);
	clear_to_send(255, 256);
	clear_to_send(0, 0xFFFFFF);

	manager.process_message(test_helpers::create_message(7, 0xC800, originator, receiver, { 23, 0xB8, 0x0B, 0x00, 0x00, 0xEB, 0xFE, 0x00 }));
	EXPECT_FALSE(manager.has_session(originator, receiver));
	EXPECT_TRUE(abortReasons.empty());
}

TEST_F(ExtendedTransportProtocolTransmitTest, PartialRepairAfterLastPacketStillAcceptsEndOfMessageAcknowledge)
{
	clear_to_send(255, 1);
	clear_to_send(255, 256);
	clear_to_send(1, 5);
	ASSERT_EQ(dataFrames.size(), 430u);

	receive_end_of_message_acknowledge(0xFEEB);
	EXPECT_FALSE(manager.has_session(originator, receiver));

	time_source.simulate_delay_ms(1251);
	manager.update();
	EXPECT_TRUE(abortReasons.empty());
}

TEST_F(ExtendedTransportProtocolTransmitTest, SecondRepairForALaterPacketIsNotAborted)
{
	clear_to_send(255, 1);
	clear_to_send(255, 256);
	clear_to_send(1, 5);
	clear_to_send(1, 100);

	EXPECT_EQ(dataPacketOffsets, (std::vector<std::uint32_t>{ 0, 255, 4, 99 }));
	EXPECT_EQ(dataFrames.size(), 431u);
	EXPECT_TRUE(abortReasons.empty());
}

TEST_F(ExtendedTransportProtocolTransmitTest, EndOfMessageAcknowledgeForAnotherPgnIsIgnored)
{
	clear_to_send(255, 1);
	clear_to_send(255, 256);

	receive_end_of_message_acknowledge(0xFEEC);
	EXPECT_TRUE(manager.has_session(originator, receiver));

	receive_end_of_message_acknowledge(0xFEEB);
	EXPECT_FALSE(manager.has_session(originator, receiver));
	EXPECT_TRUE(abortReasons.empty());
}

TEST_F(ExtendedTransportProtocolTransmitTest, HoldAfterLastPacketTimesOutAfterT4)
{
	clear_to_send(255, 1);
	clear_to_send(255, 256);
	clear_to_send(0, 0xFFFFFF);

	time_source.simulate_delay_ms(1050);
	manager.update();
	EXPECT_TRUE(abortReasons.empty());

	time_source.simulate_delay_ms(1);
	manager.update();
	EXPECT_EQ(abortReasons, std::vector<std::uint8_t>({ 3 })); // Timeout
	EXPECT_FALSE(manager.has_session(originator, receiver));
}

TEST_F(ExtendedTransportProtocolTransmitTest, ClearToSendWhileSendingIsAbortedWithReason4)
{
	receive_clear_to_send(10, 1);
	receive_clear_to_send(1, 200);

	EXPECT_EQ(abortReasons, std::vector<std::uint8_t>({ 4 })); // Clear to send received while transfer in progress
	EXPECT_FALSE(manager.has_session(originator, receiver));
}

TEST_F(ExtendedTransportProtocolTransmitTest, NoAbortWhenClearToSendNeverArrives)
{
	time_source.simulate_delay_ms(1251);
	manager.update();

	EXPECT_FALSE(manager.has_session(originator, receiver));
	EXPECT_TRUE(abortReasons.empty());
}

class ExtendedTransportProtocolReceiveTest : public AgIsoStackTestFixture
{
public:
	void SetUp() override
	{
		AgIsoStackTestFixture::SetUp();
		for (std::size_t i = 0; i < message.size(); i++)
		{
			message[i] = static_cast<std::uint8_t>(i & 0xFF);
		}
		receive_request_to_send();
		manager.update();
		ASSERT_EQ(clearToSends.size(), 1u);
	}

	void receive_request_to_send()
	{
		// 1792 bytes: 0x00000700
		manager.process_message(test_helpers::create_message(7, 0xC800, receiver, originator, { 20, 0x00, 0x07, 0x00, 0x00, 0xEB, 0xFE, 0x00 }));
	}

	bool record_frame(std::uint32_t parameterGroupNumber, CANDataSpan data)
	{
		if (!canSend)
		{
			return false;
		}
		if (0xC800 == parameterGroupNumber)
		{
			if (21 == data[0])
			{
				clearToSends.push_back({ data[1], static_cast<std::uint32_t>(data[2]) | (static_cast<std::uint32_t>(data[3]) << 8) | (static_cast<std::uint32_t>(data[4]) << 16) });
			}
			else if (23 == data[0])
			{
				endOfMessageAcknowledges.push_back({ data[0], data[1], data[2], data[3], data[4], data[5], data[6], data[7] });
			}
			else if (255 == data[0])
			{
				abortReasons.push_back(data[1]);
			}
		}
		return true;
	}

	void receive_message(const CANMessage &received)
	{
		receivedMessages.push_back(received.get_data());
		time_source.simulate_delay_ms(deliveryTime_ms);
	}

	void receive_segment()
	{
		const std::uint8_t packets = static_cast<std::uint8_t>(clearToSends.back()[0]);
		const std::uint32_t offset = clearToSends.back()[1] - 1;
		manager.process_message(test_helpers::create_message(7,
		                                                     0xC800,
		                                                     receiver,
		                                                     originator,
		                                                     { 22,
		                                                       packets,
		                                                       static_cast<std::uint8_t>(offset & 0xFF),
		                                                       static_cast<std::uint8_t>((offset >> 8) & 0xFF),
		                                                       static_cast<std::uint8_t>((offset >> 16) & 0xFF),
		                                                       0xEB,
		                                                       0xFE,
		                                                       0x00 }));
		for (std::uint8_t sequenceNumber = 1; sequenceNumber <= packets; sequenceNumber++)
		{
			std::array<std::uint8_t, 8> frame;
			frame[0] = sequenceNumber;
			std::copy_n(message.begin() + (static_cast<std::size_t>(offset + sequenceNumber - 1) * 7), 7, frame.begin() + 1);
			manager.process_message(test_helpers::create_message(7, 0xC700, receiver, originator, frame.data(), static_cast<std::uint32_t>(frame.size())));
		}
	}

	bool canSend = true;
	std::uint32_t deliveryTime_ms = 0;
	std::vector<std::array<std::uint32_t, 2>> clearToSends; // packets, next packet
	std::vector<std::array<std::uint8_t, 8>> endOfMessageAcknowledges;
	std::vector<std::vector<std::uint8_t>> receivedMessages;
	std::vector<std::uint8_t> abortReasons;
	std::array<std::uint8_t, 1792> message{}; // 256 packets
	std::shared_ptr<ControlFunction> originator = test_helpers::create_mock_control_function(0x01);
	std::shared_ptr<InternalControlFunction> receiver = test_helpers::create_mock_internal_control_function(0x02);
	CANNetworkConfiguration configuration;
	ExtendedTransportProtocolManager manager{
		[this](std::uint32_t parameterGroupNumber,
		       CANDataSpan data,
		       std::shared_ptr<InternalControlFunction>,
		       std::shared_ptr<ControlFunction>,
		       CANIdentifier::CANPriority) { return record_frame(parameterGroupNumber, data); },
		[this](const CANMessage &received) { receive_message(received); },
		&configuration
	};
};

TEST_F(ExtendedTransportProtocolReceiveTest, FailedEndOfMessageAcknowledgeIsSentAgain)
{
	for (std::size_t segment = 0; segment < 15; segment++)
	{
		receive_segment();
	}
	ASSERT_EQ(clearToSends.size(), 16u);
	EXPECT_EQ(clearToSends.back(), (std::array<std::uint32_t, 2>{ 16, 241 }));

	canSend = false;
	receive_segment();
	EXPECT_EQ(receivedMessages.size(), 1u);
	EXPECT_TRUE(manager.has_session(originator, receiver));
	EXPECT_TRUE(endOfMessageAcknowledges.empty());

	manager.update();
	EXPECT_EQ(receivedMessages.size(), 1u);
	EXPECT_TRUE(endOfMessageAcknowledges.empty());

	canSend = true;
	manager.update();
	ASSERT_EQ(endOfMessageAcknowledges.size(), 1u);
	EXPECT_EQ(endOfMessageAcknowledges[0], (std::array<std::uint8_t, 8>{ 23, 0x00, 0x07, 0x00, 0x00, 0xEB, 0xFE, 0x00 }));
	EXPECT_FALSE(manager.has_session(originator, receiver));
	ASSERT_EQ(receivedMessages.size(), 1u);
	EXPECT_EQ(receivedMessages[0], std::vector<std::uint8_t>(message.begin(), message.end()));

	manager.update();
	EXPECT_EQ(endOfMessageAcknowledges.size(), 1u);
}

TEST_F(ExtendedTransportProtocolReceiveTest, ClearToSendThatCannotBeSentTimesOut)
{
	canSend = false;
	receive_segment();
	time_source.simulate_delay_ms(1250);
	manager.update();
	EXPECT_TRUE(manager.has_session(originator, receiver));

	canSend = true;
	time_source.simulate_delay_ms(1);
	manager.update();
	EXPECT_FALSE(manager.has_session(originator, receiver));
	EXPECT_EQ(clearToSends.size(), 1u);
	EXPECT_EQ(abortReasons, (std::vector<std::uint8_t>{ 3 })); // Timeout
	EXPECT_TRUE(receivedMessages.empty());
}

TEST_F(ExtendedTransportProtocolReceiveTest, EndOfMessageAcknowledgeThatCannotBeSentTimesOut)
{
	for (std::size_t segment = 0; segment < 15; segment++)
	{
		receive_segment();
	}
	canSend = false;
	receive_segment();
	time_source.simulate_delay_ms(1250);
	manager.update();
	EXPECT_TRUE(manager.has_session(originator, receiver));

	canSend = true;
	time_source.simulate_delay_ms(1);
	manager.update();
	EXPECT_FALSE(manager.has_session(originator, receiver));
	EXPECT_TRUE(endOfMessageAcknowledges.empty());
	EXPECT_EQ(abortReasons, (std::vector<std::uint8_t>{ 3 })); // Timeout
	EXPECT_EQ(receivedMessages.size(), 1u);
}

TEST_F(ExtendedTransportProtocolReceiveTest, DeliveryTimeCountsTowardsTheAcknowledgeTimeout)
{
	for (std::size_t segment = 0; segment < 15; segment++)
	{
		receive_segment();
	}
	canSend = false;
	deliveryTime_ms = 1251;
	receive_segment();

	canSend = true;
	manager.update();
	EXPECT_FALSE(manager.has_session(originator, receiver));
	EXPECT_TRUE(endOfMessageAcknowledges.empty());
	EXPECT_EQ(abortReasons, (std::vector<std::uint8_t>{ 3 })); // Timeout
	EXPECT_EQ(receivedMessages.size(), 1u);
}

TEST_F(ExtendedTransportProtocolReceiveTest, RepeatedRequestToSendReplacesItsSessionAtTheSessionLimit)
{
	configuration.set_max_number_transport_protocol_sessions(1);
	for (std::size_t segment = 0; segment < 15; segment++)
	{
		receive_segment();
	}
	canSend = false;
	receive_segment();
	ASSERT_TRUE(manager.has_session(originator, receiver));

	canSend = true;
	clearToSends.clear();
	receive_request_to_send();
	manager.update();
	EXPECT_EQ(clearToSends.size(), 1u);
	EXPECT_TRUE(abortReasons.empty());
	EXPECT_TRUE(endOfMessageAcknowledges.empty());
	EXPECT_TRUE(manager.has_session(originator, receiver));
}
